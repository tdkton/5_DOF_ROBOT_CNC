"""LOI can chinh (dung boi calibration/calib.py): phien di tung diem W1..W4 cua quy dao thay dao tai 1 lo ga, co nhich X/Y/Z + read + luu diem,
tuy chon quay spindle (ALIGN / TURNS / nua vong) khi co Session.sp. Khong chay truc tiep: dung `calib` (xem calibration/calib.py).

Cac diem (z tinh tu mieng lo; quy dao thay doi qua config.yaml tool_change):
    W1 diem cho (mieng + 79,5; mui dai thi cao hon, tcy.standby_height)   PTP tu home
    W2 vi tri cho (mieng + approach_mm)   duong thang xuong      <- can tam lo X/Y o day
    W3 ep (mieng - press_mm)     duong thang xuong, can go XUONG
    W4 nang (mieng + lift_mm)    duong thang len
    ve: len thang toi z cua W1 roi PTP ve home (lenh VE HOME ra bat ky luc nao)
Moi diem dung lai nhan lenh (giu heartbeat; GUI KHONG dung chung duoc vi PLC chi 1 ket noi MC):
    x+2   y-0.5   z-1     nhich theo duong thang (0,2..50 mm; qua robot/jog.py: kiem IK, gioi han mem, z_min, jog.max_total_offset_mm)
    read                  in diem mui dao THAT (doc xung PLC -> FK), lech so voi diem ke hoach
    TIEP TUC (hoac TT)    luu diem hien tai cho W nay, di den W ke tiep (X/Y dang co duoc giu, chi doi z)
    XUONG                 nhu TIEP TUC nhung la lenh bat buoc de di tu W2 xuong W3 (vao lo)
    VE HOME               ve home (tu W3 se len thang truoc)
    STOP (hoac Esc)       dung het, KHONG tu ve home
Cuoi phien ghi PC_Code/calibration/results/calib_G<k>_<che do>_<gio>.json: lech tung diem, hole_offset_mm de xuat. KHONG tu sua config.yaml.
"""
import argparse
import json
import queue
import re
import sys
import threading
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import tool_cycle_run as tcr                                  # noqa: E402  (cung thu muc: make_fake, precheck, import path)
from robot.config import N_SLOT  # noqa: E402
from robot import jog as rjog, tool_cycle as tcy, yaml_cfg    # noqa: E402
from robot import config as rconfig, planner as pl            # noqa: E402
from robot.kinematics import Robot                            # noqa: E402
import plc_job as pj                                          # noqa: E402
import qd75_trajectory as qt                                  # noqa: E402
from spindle_link import _s16                                 # noqa: E402

REPO = Path(__file__).resolve().parents[2]
STOP_WORDS = ('STOP', 'S', 'HUY', 'THOAT', 'EXIT', 'Q')      # THOAT / EXIT / Q = dung ngay (spindle + truc), thoat script, KHONG gui RESET
JOG_RE = re.compile(r'^([xyz])\s*([+-]?)\s*(\d+(?:\.\d+)?)$', re.I)


class KeyLine:
    """Doc dong lenh o luong nen (khong chan heartbeat). STOP / Esc -> cancel. sim=True: doc stdin (dung khi gia lap / test)."""

    def __init__(self, sim, eof_cancel=False):
        self.sim = sim
        self.eof_cancel = eof_cancel                           # True (--stdin-keys): het stdin = cancel NGAY, ke ca dang chay move
        self.q = queue.Queue()
        self.cancel = threading.Event()

    def _push(self, line):
        line = line.strip()
        if line.upper() in STOP_WORDS:
            self.cancel.set()
        elif line:
            self.q.put(line)

    def start(self):
        if self.sim:
            def loop_sim():
                for line in sys.stdin:
                    print(f'> {line.strip()}')
                    self._push(line)
                if self.eof_cancel:
                    self.cancel.set()                          # GUI dong / chet -> dung ngay (link.check_cancel trong move)
                self.q.put(None)                               # het stdin = huy (sau khi xu ly het cac lenh truoc do)
            threading.Thread(target=loop_sim, daemon=True).start()
            return self
        import msvcrt

        def loop():
            buf = ''
            while True:
                if not msvcrt.kbhit():
                    time.sleep(0.02)
                    continue
                ch = msvcrt.getwch()
                if ch == '\x1b':
                    self.cancel.set()
                elif ch in ('\r', '\n'):
                    print()
                    self._push(buf)
                    buf = ''
                elif ch == '\x08':
                    if buf:
                        buf = buf[:-1]
                        print('\b \b', end='', flush=True)
                else:
                    buf += ch
                    print(ch, end='', flush=True)
        threading.Thread(target=loop, daemon=True).start()
        return self


TAG = 'DIEM: '                  # dong trang thai cho GUI (json)
KEYS = ('W1', 'W2', 'W3', 'W4')


def state_line(S, ask, pts, saved=(), stage='', log=print):
    """Bao GUI: dang CHO lenh o `ask` (W1..W4 | HOME_TEST | HOME_NEXT); GUI chi mo nut khi co dong nay."""
    _, p = S.tip_actual()
    r = lambda v: [round(float(c), 2) for c in v]
    log(TAG + json.dumps(dict(ask=ask, at=ask if ask in KEYS else None, tip=r(p), pts={k: r(v) for k, v in pts.items()}, saved=list(saved), stage=stage)))


class Session:
    def __init__(self, link, planner, keys, sim, sp=None, cfg_y=None):
        self.link, self.planner, self.keys, self.sim = link, planner, keys, sim
        self.sp, self.cfg_y = sp, cfg_y            # sp = Spindle (None: khong quay spindle)
        self.locked = False                        # D520 = 1 (cum ga dang khoa lien dong)
        self.approve = None                        # ham(moves, noi dung) -> True di / False o lai diem nay / None thoat (--gui-preview)
        self.check = None                          # robot.run_check.RunCheck: kiem va cham moi doan (F2); None = khong kiem
        self.held = None                           # mui dang gan sau cung: 0 trong, 1..4, None = khong biet chac

    def ok_to_go(self, moves, label):
        return True if self.approve is None else self.approve(moves, label)

    def spin_step(self, step):
        """Chay 1 buoc spindle / rack qua tcr.execute_guarded (loi / STOP: dung spindle + truc, in bao cao, KHONG nha D520). -> bool."""
        out = tcr.execute_guarded(self.link, self.sp, [step], self.keys, False, log=lambda *a: None)
        if not out['ok']:
            if out['cancelled']:
                print(f'\n=== DA DUNG theo lenh nguoi van hanh (buoc [{out["i"]}/{out["n"]}] {out["label"]}). Khong di chuyen them, KHONG gui RESET, KHONG ve home, KHONG nha D520 (D520 = {out["d520"]}).')
            else:
                tcr.report_failure(out)
        return out['ok']

    def set_rack(self, on):
        if self.sp is None or self.locked == on:
            return True
        if not self.spin_step(tcy.Step('rack', f'{"khoa" if on else "nha khoa"} lien dong cum ga (D520 = {int(on)})', args=dict(on=on))):
            return False
        self.locked = on
        return True

    def q_actual(self):
        """Khop THAT (rad) tu xung PLC."""
        return self.link.drive.to_rad(self.link.status()['pos'])

    def tip_actual(self):
        q = self.q_actual()
        return q, np.asarray(self.planner.tip(q), float)

    def go(self, move):
        """Chay 1 Move. Loi / STOP: dung 4 truc, in vi tri, tra False (KHONG ve home)."""
        try:
            self.link.run_move(move.tr, log=lambda *a: None)
            return True
        except BaseException as e:                              # noqa: BLE001  (ca Cancelled, Ctrl+C)
            print(f'\n=== DUNG: {type(e).__name__}: {e}')
            self.keys.cancel.clear()
            try:
                self.link.stop()
            except Exception as e2:                             # noqa: BLE001
                print(f'  ! KHONG gui duoc STOP robot: {type(e2).__name__}: {e2}')
            try:
                pos = self.link.settle()
                print('  vi tri khop sau STOP (do):', [round(float(x), 2) for x in np.degrees(self.link.drive.to_rad(pos))])
            except Exception as e2:                             # noqa: BLE001
                print(f'  ! khong doc duoc vi tri: {e2}')
            if isinstance(e, pj.Cancelled):
                print('  DA DUNG theo lenh nguoi van hanh: KHONG gui RESET, KHONG ve home, KHONG nha D520.')
            else:
                print('  KHONG tu ve home. Kiem tra robot, RESET (plc_reset.py) truoc khi chay lai.')
            return False

    def ask(self):
        """Cho 1 dong lenh, van giu heartbeat. Tra None neu huy."""
        while True:
            try:
                self.link.check_cancel()
            except pj.Cancelled:
                return None
            self.link.beat()
            try:
                item = self.keys.q.get_nowait()
                if item is None:
                    self.keys.cancel.set()
                return item
            except queue.Empty:
                self.link.sleep(0.05)
                if self.sim:
                    time.sleep(0.005)

    def plan(self, kind, q, P, name, held=None):
        try:
            m = self.planner.ptp(q, P, name) if kind == 'ptp' else self.planner.line(q, P, name)
        except ValueError as e:
            return None, [str(e)]
        return m, list(m.problems) + (self.collide([m], held, P) if not m.problems else [])

    def collide(self, moves, held, rack_xy=None):
        """F2: va cham theo mo hinh; tam lo = X/Y dang can (rack_xy). Tinh o luong phu, luong nay giu heartbeat (PLC mat nhip sau 1 s)."""
        if self.check is None:
            return []
        out = []

        def work():
            try:
                out.append(self.check.check([(m, held) for m in moves], rack_xy=rack_xy))
            except Exception as e:                              # noqa: BLE001  (khong kiem duoc = khong di)
                out.append([f'khong kiem duoc va cham: {type(e).__name__}: {e}'])
        th = threading.Thread(target=work, daemon=True)
        th.start()
        while th.is_alive():
            self.link.beat()
            self.link.sleep(0.05)
            th.join(0.05)
        return out[0] if out else ['khong kiem duoc va cham']


def fmt(p):
    return f'X {p[0]:8.2f}  Y {p[1]:8.2f}  Z {p[2]:8.2f} mm'


def plan_home(S, top_standby_z, log, held=None):
    """Tu vi tri THAT: len thang toi z cho (neu thap hon) roi PTP ve home. -> [Move, ...] (1 hoac 2) hoac None (da in ly do)."""
    q, p = S.tip_actual()
    moves = []
    if p[2] < top_standby_z - 1.0:
        m, bad = S.plan('line', q, np.array([p[0], p[1], top_standby_z]), 'V.1 len thang ra khoi ga', held)
        if m is None or bad:
            log('KHONG lap duoc duong len thang: ' + ' | '.join(bad))
            return None
        moves.append(m)
        q = m.tr.q[-1]
    m = S.planner.ptp_q(q, np.zeros(4), 'V.2 PTP ve home', vibration=False)
    if m.problems:
        log('KHONG lap duoc duong ve home: ' + ' | '.join(m.problems))
        return None
    bad = S.collide([m], held, p)
    if bad:
        log('KHONG ve home: ' + ' | '.join(bad))
        return None
    return moves + [m]


def go_home(S, moves, log):
    """Chay DUNG cac Move cua plan_home (da duoc duyet neu co --gui-preview)."""
    for m in moves[:-1]:
        if not S.go(m):
            return False
    if not S.set_rack(False):                                    # da ra khoi ga (z cho): nha khoa D520 truoc khi PTP
        return False
    if not S.go(moves[-1]):
        return False
    pos = S.link.status()['pos']
    log(f'Ve home xong, xung lech toi da {int(np.abs(pos).max())}')
    return True


def log_angle(S, label, log=print):
    """In goc spindle that (D507, 0..9999 = 1 vong) va sai so voi hex_offset (D506) - dung de kiem ALIGN."""
    if S.sp is None:
        return
    st = S.sp.status()
    err = _s16(st['err_units'])
    log(f'  [goc spindle {label}] D507 = {st["angle"]} ({st["angle"] * 360 / 10000:.1f} do) | sai so voi hex_offset (D506) = {err} don vi '
        f'({err * 360 / 10000:+.2f} do) | aligned = {st["aligned"]}')


def session(S, a, cfg_y, k, log=print, mode='load', xy_start=None, ask_first=False, z_start=None):
    """mode 'load': nap (xoay thuan `load_turns[k]` vong). mode 'unload': nha (xoay nguoc, y.thread(k)), cung cac diem W1..W4.
    xy_start: (x, y) bat dau thay cho tam mieng ke hoach (vd. X/Y da can o lan nap).
    z_start: {W2, W3, W4: z} da chinh o lan nap: chang nha di dung cac do cao do (khong co: theo config.yaml).
    ask_first: duyet ca doan toi W1 (chang thu 2 tro di; chang dau da duyet o cau 'yes' luc bat dau).
    TT / XUONG / VE HOME: lap doan ke TRUOC, duyet (S.approve), roi moi luu diem / quay / khoa ga va chay DUNG Move da duyet."""
    y = cfg_y.tool_change
    unload = mode == 'unload'
    n_load, extra, n_rel = y.thread(k)                             # extra = phan le (do): mui roi ga o goc base + extra; nha can lai dung goc do
    revs = n_rel if unload else n_load
    fwd = (y.load_direction == 'forward') != unload                # nha = nguoc chieu nap
    verb = 'nha ren' if unload else 'nap ren'
    base_deg = cfg_y.spindle.hex_offset_deg
    end_deg = (base_deg + extra) % 360.0
    rel = dict(release_k=k) if unload else {}                      # execute: dung goc da luu neu mui siet theo torque
    align_deg = end_deg if unload else None                        # goc ALIGN truoc khi vao lo (None = hex_offset_deg)
    P = tcy.hole_points(k, None, y)
    xy0 = P['mouth'][:2].copy()                                 # tam mieng ke hoach (da cong hole_offset_mm hien tai)
    top = mouth_top(a, y)
    z_st = top + tcy.standby_height(k, y)
    wps = [dict(key='W1', name='diem cho', z=z_st, how='ptp'),
           dict(key='W2', name='vi tri cho (app)', z=top + y.approach_mm, how='line'),
           dict(key='W3', name='ep (press)', z=top - y.press_mm, how='line', word='XUONG'),
           dict(key='W4', name='nang (lift)', z=top + y.lift_mm, how='line')]
    for w in wps:
        w['z0'] = w['z']                                         # ke hoach (config.yaml); z = do cao se di toi
        if w['key'] != 'W1':
            w['z'] = float((z_start or {}).get(w['key'], w['z']))
    log(f'G{k + 1}: mieng lo ke hoach X {xy0[0]:.2f} Y {xy0[1]:.2f} (hole_offset_mm hien tai {y.hole_offset_mm[k]}), z mieng {top:g} mm'
        f', z cho {z_st:g}, app {wps[1]["z"]:g}, press {wps[2]["z"]:g}, lift {wps[3]["z"]:g}'
        + (f' | CHE DO {mode.upper()}, CO quay spindle: {revs:g}{"+" + format(extra / 360, "g") if extra and not unload else ""} vong {"thuan" if fwd else "nguoc"} @ {y.rpm:g} v/ph' if S.sp is not None else ''))
    q = np.zeros(4)
    cur_xy = np.asarray(xy_start, float).copy() if xy_start is not None else xy0.copy()
    rec = []
    i = 0
    h_in = k + 1 if unload else 0                                # mui dang gan truoc / sau khi xoay ren (kiem va cham)
    h_out = h_in if S.sp is None else (0 if unload else k + 1)
    pending = home_moves = None                                  # doan ke da lap (va da duyet) luc TT / XUONG
    while i < len(wps):
        w = wps[i]
        tgt = np.array([cur_xy[0], cur_xy[1], w['z']])
        m, bad = (pending, []) if pending is not None else S.plan(w['how'], q, tgt, f'{w["key"]} {w["name"]}', h_out if w['key'] == 'W4' else h_in)
        pending = None
        if i == 0 and ask_first and m is not None and not bad:
            if not S.ok_to_go([m], f'PTP tu home toi W1 (G{k + 1}, bat dau {"NHA" if unload else "NAP"} mui).'):
                log('Khong di: robot dung o home.')
                return rec, False
        if S.sp is not None and w['key'] == 'W3' and m is not None and not bad:
            log('\n[spindle] CAN GOC (dung o hex_offset_deg, dau tron nen vo hai) roi KHOA cum ga (D520 = 1) truoc khi vao lo')
            sy = S.cfg_y.spindle
            if not S.spin_step(tcy.Step('spindle', 'can goc', op='align', args=dict(rpm=sy.align_rpm, offset_deg=align_deg, **rel))):
                return rec, False
            log_angle(S, 'sau ALIGN', log)
            if not S.set_rack(True):
                return rec, False
        if m is None or bad:
            log(f'KHONG lap duoc {w["key"]}: ' + ' | '.join(bad) + '  -> dung o day (khong chay).')
            go = False
        else:
            log(f'\n[{w["key"]}] {w["name"]}: toi ({tgt[0]:.2f}, {tgt[1]:.2f}, {tgt[2]:.2f}), T = {m.tr.T:.1f} s')
            go = S.go(m)
        if not go:
            return rec, False
        if S.sp is not None and w['key'] == 'W4':
            if not S.set_rack(False):                              # chuck da ra khoi lo: nha khoa D520
                return rec, False
        q, p = S.tip_actual()
        plan_pt = np.array([xy0[0], xy0[1], w['z0']])
        anchor = plan_pt.copy()
        log(f'  DEN {w["key"]}. THAT: {fmt(p)} | lech ke hoach: dX {p[0] - plan_pt[0]:+.2f} dY {p[1] - plan_pt[1]:+.2f} dZ {p[2] - plan_pt[2]:+.2f}')
        log('  lenh: x+2 | y-0.5 | z-1 | read | TIEP TUC' + (' (XUONG de vao lo)' if w.get('word') is None and i == 1 else '')
            + ' | VE HOME | STOP')
        nxt = None
        while nxt is None:
            q, p = S.tip_actual()
            done = {r['key']: r['measured'] for r in rec if r.get('saved')}
            state_line(S, w['key'], {v['key']: done.get(v['key'], p if v is w else (p[0], p[1], v['z'])) for v in wps}, done, mode, log)
            line = S.ask()
            if line is None:
                log('\nHUY (STOP / Esc). Robot dung nguyen cho, KHONG tu ve home.')
                return rec, False
            up = line.upper()
            wanted = wps[i + 1].get('word') if i + 1 < len(wps) else None
            if up == 'READ':
                q, p = S.tip_actual()
                log(f'  THAT: {fmt(p)} (q = {" ".join(f"{v:.2f}" for v in np.degrees(q))} do) | lech ke hoach dX {p[0] - plan_pt[0]:+.2f} '
                    f'dY {p[1] - plan_pt[1]:+.2f} dZ {p[2] - plan_pt[2]:+.2f}')
            elif JOG_RE.match(line):
                ax, sg, num = JOG_RE.match(line).groups()
                key = ('-' if sg == '-' else '+') + ax.upper()
                if w['key'] == 'W3' and ax.lower() == 'z' and key == '-Z':
                    log('  tai W3 (dang trong lo) khong cho nhich -Z; dung z+ hoac TIEP TUC / VE HOME')
                    continue
                q, p = S.tip_actual()
                r = rjog.plan_jog(S.planner, q, key, float(num), anchor=anchor)
                if not r.ok:
                    log('  TU CHOI: ' + r.reason)
                    continue
                if S.go(r.move):
                    q, p = S.tip_actual()
                    log(f'  nhich {key} {num} mm xong. THAT: {fmt(p)} | lech ke hoach dX {p[0] - plan_pt[0]:+.2f} dY {p[1] - plan_pt[1]:+.2f} dZ {p[2] - plan_pt[2]:+.2f}')
                else:
                    return rec, False
            elif up in ('VE HOME', 'VE'):
                hm = plan_home(S, z_st, log, h_out if w['key'] == 'W4' else h_in)
                if hm is None:
                    log(f'  o lai {w["key"]}: nhich lai (vd len cao hon) roi thu VE HOME, hoac STOP.')
                    continue
                go = S.ok_to_go(hm, f'Tu {w["key"]} VE HOME: ' + ' -> '.join(x.name for x in hm) + '.')
                if go is None:
                    log('\nHUY (STOP / Esc). Robot dung nguyen cho, KHONG tu ve home.')
                    return rec, False
                if not go:
                    log(f'  khong ve home: robot dung nguyen o {w["key"]}, cho lenh.')
                    continue
                q, p = S.tip_actual()
                rec.append(dict(key=w['key'], saved=False, planned=plan_pt.tolist(), measured=p.tolist()))
                return rec, go_home(S, hm, log)
            elif up in ('TIEP TUC', 'TT', 'XUONG'):
                if wanted == 'XUONG' and up != 'XUONG':
                    log('  buoc tiep theo di VAO LO: go dung XUONG (khong dung TIEP TUC) sau khi da can X/Y xong.')
                    continue
                if up == 'XUONG' and wanted != 'XUONG':
                    log('  XUONG chi dung o W2 (de vao lo).')
                    continue
                q, p = S.tip_actual()
                spin_txt = f'SIET toi {y.tighten_torque_pct:g} % torque roi ' if y.by_torque and not unload and S.sp is not None and w['key'] == 'W3' else f'XOAY {revs:g} vong {"thuan" if fwd else "nguoc"} ({verb}) roi ' if S.sp is not None and w['key'] == 'W3' else ''
                if i + 1 < len(wps):
                    wn = wps[i + 1]
                    nm, nbad = S.plan(wn['how'], q, np.array([p[0], p[1], wn['z']]), f'{wn["key"]} {wn["name"]}', h_out if wn['key'] == 'W4' else h_in)
                    if nm is None or nbad:
                        log(f'  KHONG lap duoc {wn["key"]}: ' + ' | '.join(nbad) + f'  -> o lai {w["key"]} (chua luu), nhich lai hoac VE HOME.')
                        continue
                    nxt_moves = [nm]
                    pre = 'CAN GOC + khoa ga (D520 = 1) roi ' if S.sp is not None and wn['key'] == 'W3' else ''
                    txt = f'{w["key"]} -> {wn["key"]} {wn["name"]}: {spin_txt}{pre}di thang toi z = {wn["z"]:g} mm.'
                else:
                    nxt_moves = plan_home(S, z_st, log, h_out)
                    if nxt_moves is None:
                        log(f'  o lai {w["key"]} (chua luu).')
                        continue
                    txt = f'{w["key"]} xong, VE HOME: ' + ' -> '.join(x.name for x in nxt_moves) + '.'
                go = S.ok_to_go(nxt_moves, txt)
                if go is None:
                    log('\nHUY (STOP / Esc). Robot dung nguyen cho, KHONG tu ve home.')
                    return rec, False
                if not go:
                    log(f'  khong di: robot dung nguyen o {w["key"]} (chua luu diem), cho lenh.')
                    continue
                if i + 1 < len(wps):
                    pending = nxt_moves[0]
                else:
                    home_moves = nxt_moves
                rec.append(dict(key=w['key'], saved=True, planned=plan_pt.tolist(), measured=p.tolist(), q_deg=np.degrees(q).tolist()))
                log(f'  LUU {w["key"]}: {fmt(p)}')
                cur_xy = p[:2].copy()                             # giu X/Y vua can, di tiep chi doi z
                if S.sp is not None and w['key'] == 'W3':
                    tq = y.by_torque and not unload
                    log(f'\n[spindle] ' + (f'SIET toi {y.tighten_torque_pct:g} % torque @ {y.rpm:g} v/ph. STOP + Enter / Esc = dung.' if tq else f'XOAY {revs:g} vong {"thuan" if fwd else "nguoc"} @ {y.rpm:g} v/ph ({verb}). STOP + Enter / Esc = dung.'))
                    step = (tcy.tighten_step(y, k) if tq else
                            tcy.Step('spindle', f'xoay {verb}', op='turns', args=dict(revs=revs, forward=fwd, rpm=y.rpm, offset_deg=align_deg, **(rel or dict(load_k=k)))))
                    if not S.spin_step(step):
                        return rec, False
                    S.link.wait(y.dwell_after_turn_s)
                    log('  xoay xong.')
                    log_angle(S, f'sau khi {verb}', log)
                    if tq:
                        r = S.sp.threads.get(k)
                        log(f'  da siet {r["turns"]:.2f} vong, dinh torque {r["peak_pct"]:.0f} % (gioi han {r["limit_pct"]:g} %), goc {S.sp.last_units * 0.036:.1f} do')
                    if not unload and extra and not tq:
                        log(f'[spindle] PHAN LE: ALIGN thuan them {extra:g} do, toi {end_deg:g} do (nap {revs + extra / 360:g} vong tong cong)')
                        if not S.spin_step(tcy.Step('spindle', 'phan le vong', op='align', args=dict(rpm=y.rpm, offset_deg=end_deg))):
                            return rec, False
                        log_angle(S, 'sau phan le vong', log)
                nxt = True
            else:
                log('  lenh la: x+2 | y-0.5 | z-1 | read | TIEP TUC | XUONG | VE HOME | STOP')
        i += 1
    log('\nHet W4. Ve home...')
    return rec, go_home(S, home_moves, log)


Z_MIN_OUT = 2.0                 # mm: W2 / W4 phai cao hon mieng lo it nhat chung nay (chua can goc / da nha khoa D520)
SNAP = 0.05                     # mm: lech nho hon = nhieu xung, coi nhu khong chinh (buoc nhich nho nhat 0,2)


def saved_z(rec, y, top, log=print):
    """z THAT da luu cua W2..W4 luc nap, de chang nha dung lai. Ngoai gioi han (W2 / W4 khong tren mieng; W3 khong nam trong lo hoac qua sau)
    -> bo, chang nha dung so config.yaml."""
    lim, out = y.chuck_len_mm - y.clearance_min_mm, {}
    for r in rec:
        if r.get('saved') and r['key'] != 'W1':
            z = float(r['measured'][2])
            h = z - top
            if (0 < -h <= lim + SNAP) if r['key'] == 'W3' else h >= Z_MIN_OUT:
                out[r['key']] = z
            else:
                log(f'  {r["key"]} da chinh toi z {z:.2f} (mieng lo {top:g}): ngoai gioi han, luc nha dung so config.yaml.')
    return out


def apply_values(rec, y, k, top, log=print):
    """Gia tri tuyet doi cho config.yaml tool_change (cung khoa voi diem.Points.apply_values) tu cac diem da LUU; diem chua luu giu so
    config. rec gom ca chang nap + nha: lan luu sau cung thang. -> dict hoac None (chua du de ap dung)."""
    sv = {r['key']: np.asarray(r['measured'], float) for r in rec if r.get('saved')}
    src = sv.get('W3', sv.get('W2'))
    if src is None:
        return None
    cur = np.array(y.hole_offset_mm[k], float)
    d = src[:2] - np.array(tcy.hole_points(k, None, y)['mouth'][:2], float)
    off = [round(float(c + (v if abs(v) > SNAP else 0.0)), 2) + 0.0 for c, v in zip(cur, d)]

    def z(key, conf, sign):
        v = sign * (sv[key][2] - top) if key in sv else conf
        return round(float(v if abs(v - conf) > SNAP else conf), 2)
    out = dict(slot=k + 1, hole_offset=off, mouth_z_mm=round(float(top), 2), approach_mm=z('W2', y.approach_mm, 1), press_mm=z('W3', y.press_mm, -1),
               lift_mm=z('W4', y.lift_mm, 1))
    lim = y.chuck_len_mm - y.clearance_min_mm
    if not 0 < out['press_mm'] <= lim or out['approach_mm'] < Z_MIN_OUT or out['lift_mm'] < Z_MIN_OUT:
        log(f'KHONG ap dung duoc: W3 phai duoi mieng 0..{lim:g} mm, W2 va W4 phai tren mieng >= {Z_MIN_OUT:g} mm ({out}).')
        return None
    return out


def summary(rec, cfg_y, k, a, log=print, mode='load', before=()):
    """before: cac diem cua chang truoc (nap) trong cung phien, de `apply` giu ca so da chinh o do."""
    y = cfg_y.tool_change
    saved = {r['key']: r for r in rec if r.get('saved')}
    real = bool(getattr(a, 'real', False))
    out = dict(slot=k + 1, mode=mode, real=real, mouth_z_arg=a.mouth_z, mouth_z_used=mouth_top(a, y), points=rec,
               time=time.strftime('%Y-%m-%d %H:%M:%S'),
               note='planned = ke hoach luc chay; hole_offset_mm hien tai ' + str(y.hole_offset_mm[k])
               + ('' if real else ' | GIA LAP: khong phai so do tren may'))
    allrec = list(before) + list(rec)
    ap = apply_values(allrec, y, k, out['mouth_z_used'], log)
    if ap:
        out['apply'] = ap
        out['visited'] = [w for w in KEYS if any(r.get('saved') and r['key'] == w for r in allrec)]
    ct = corrected_traj(rec)
    if ct:
        out['corrected_traj'] = ct
        log('\nQUY DAO DA CHINH (diem THAT da luu' + ('' if real else ', GIA LAP') + '):')
        for p in ct['points']:
            log(f'  {p["key"]}: {fmt(p["xyz"])}')
        if ct.get('seq'):
            log(f'  ptp_list --seq "{ct["seq"]}"')
    src = saved.get('W3') or saved.get('W2')
    if src:
        d_xy = np.array(src['measured'][:2]) - np.array(src['planned'][:2])
        cur = np.array(y.hole_offset_mm[k], float)
        out['suggest_hole_offset_mm'] = {f'G{k + 1}': [round(float(cur[0] + d_xy[0]), 2), round(float(cur[1] + d_xy[1]), 2)], 'from': src['key']}
        log(f'\nDE XUAT hole_offset_mm[G{k + 1}] = [{cur[0] + d_xy[0]:.2f}, {cur[1] + d_xy[1]:.2f}]  (hien tai {[float(c) for c in cur]}, them dX {d_xy[0]:+.2f} dY {d_xy[1]:+.2f}, tu {src["key"]})')
    for key in ('W2', 'W3', 'W4'):
        if key in saved:
            dz = saved[key]['measured'][2] - saved[key]['planned'][2]
            log(f'  {key}: z THAT {saved[key]["measured"][2]:.2f} so voi ke hoach {saved[key]["planned"][2]:.2f} (dZ {dz:+.2f} mm)')
    path = REPO / 'PC_Code' / 'calibration' / 'results' / f'calib_G{k + 1}_{mode}{"" if real else "_sim"}_{time.strftime("%Y%m%d_%H%M%S")}.json'
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(out, indent=1), encoding='utf-8')
        log(f'Da ghi {path}')
    except OSError as e:
        log(f'Khong ghi duoc file ket qua: {e}')
    log('Chua sua config.yaml. Ket qua chay THAT: bam "Ap dung vao config.yaml" trong tab CALIBRATION de ghi.')


def corrected_traj(rec):
    """Quy dao da chinh tu cac diem THAT da LUU (TT / XUONG): W1..W4 + chuoi --seq cho ptp_list (chi khi du 4 diem).
    z la vi tri da nhich toi (khong phai do cham). -> dict hoac None."""
    saved = {}
    for r in rec:
        if r.get('saved'):
            saved[r['key']] = r
    pts = [dict(key=kk, xyz=[round(float(v), 2) for v in saved[kk]['measured']],
                planned=[round(float(v), 2) for v in saved[kk]['planned']],
                q_deg=[round(float(v), 3) for v in saved[kk].get('q_deg', [])]) for kk in ('W1', 'W2', 'W3', 'W4') if kk in saved]
    if not pts:
        return None
    out = dict(points=pts, complete=len(pts) == 4)
    if out['complete']:
        w = {p['key']: p['xyz'] for p in pts}
        f = lambda p: ','.join(f'{v:.2f}' for v in p)
        exit_pt = [w['W4'][0], w['W4'][1], max(w['W1'][2], w['W4'][2])]
        out['seq'] = f'P {f(w["W1"])}; L {f(w["W2"])}; L {f(w["W3"])}; L {f(w["W4"])}; L {f(exit_pt)}'
    return out


def mouth_top(a, y):
    """Do cao mieng lo: --mouth-z, neu khong co thi config.yaml tool_change.mouth_z_mm, neu null thi 130."""
    if a.mouth_z is not None:
        return float(a.mouth_z)
    return float(y.mouth_z_mm) if y.mouth_z_mm is not None else 130.0


def nominal_moves(planner, cfg_y, k, mouth_z):
    """Quy dao KE HOACH (khong nhich): home -> W1 -> W2 -> W3 -> W4 -> len thang z cho -> PTP home. -> (moves, problems)."""
    y = cfg_y.tool_change
    P = tcy.hole_points(k, None, y)
    xy = P['mouth'][:2]
    z_st = mouth_z + tcy.standby_height(k, y)
    pts = [('ptp', z_st, 'W1 diem cho'), ('line', mouth_z + y.approach_mm, 'W2 vi tri cho'), ('line', mouth_z - y.press_mm, 'W3 ep'),
           ('line', mouth_z + y.lift_mm, 'W4 nang'), ('line', z_st, 'V.1 len thang ra khoi ga')]
    q, moves, problems = np.zeros(4), [], []
    for how, z, nm in pts:
        P3 = np.array([xy[0], xy[1], z])
        m = planner.ptp(q, P3, nm) if how == 'ptp' else planner.line(q, P3, nm)
        moves.append(m)
        problems += [f'{nm}: {p}' for p in m.problems]
        q = m.tr.q[-1]
    m = planner.ptp_q(q, np.zeros(4), 'V.2 PTP ve home', vibration=False)
    moves.append(m)
    problems += [f'{m.name}: {p}' for p in m.problems]
    return moves, problems


def publish(planner, cfg, drive, moves, a, tier, real):
    import ptp_list
    sim = ptp_list.simulate(drive, moves, log=lambda *x: None)
    return ptp_list.publish_preview(planner, cfg, moves, [], sim, a, tier, real=real)


def write_preview(planner, cfg, moves, a, tier, real, label):
    """Ghi quy dao cua VAI doan giua phien (khong tu home, nen khong qua ptp_list.simulate): lay thang t, q ke hoach cua Move.
    -> meta (co 'id'). Chi tinh + ghi file, khong dung toi ket noi PLC (goi o luong phu duoc)."""
    import preview_io
    drive = qt.load_drive()
    t, q, t0 = [], [], 0.0
    for m in moves:
        idx = np.unique(np.append(np.arange(0, len(m.tr.t), max(1, len(m.tr.t) // 150)), len(m.tr.t) - 1))
        t.append(np.asarray(m.tr.t)[idx] - m.tr.t[0] + t0)
        q.append(np.asarray(m.tr.q)[idx])
        t0 = float(t[-1][-1])
    t, q = np.concatenate(t), np.vstack(q)
    meta = dict(real=bool(real), override=float(a.override), tier=str(tier.get('name', 'A')), override_max=float(tier.get('override_max', 0.1)),
                soft_min_deg=[float(x) for x in np.degrees(cfg.soft_min)], soft_max_deg=[float(x) for x in np.degrees(cfg.soft_max)],
                q34_min_deg=float(np.degrees(cfg.q34_min)), z_min_mm=float(cfg.z_min), back_margin_mm=float(cfg.back_margin),
                n_moves=len(moves), T=t0, plan=[label] + [f'{m.name}: {m.kind}, {m.tr.T:.2f} s' for m in moves], skipped=[], cmd='', plan_time=True)
    sim = dict(t=t, q=q, pulses=np.array([drive.to_pulse(x) for x in q]))
    return preview_io.write(sim, planner.tip_path(q), meta, phases=preview_io.plan_phases(planner, moves))


def make_approver(S, planner, cfg, a, tier, log=print):
    """--gui-preview: truoc MOI lan doi diem, ghi quy dao cho tab XEM TRUOC roi cho dung 'yes' (giu heartbeat suot).
    'KHONG' = o lai diem nay; STOP / het stdin = None. Ghi hong -> van hoi nhung KHONG in id (GUI khoa nut yes)."""
    import run_confirm as rc

    def approve(moves, label):
        out = {}

        def work():
            try:
                out['meta'] = write_preview(planner, cfg, moves, a, tier, bool(a.real), label)
            except Exception as e:                              # noqa: BLE001
                out['err'] = f'{type(e).__name__}: {e}'
        th = threading.Thread(target=work, daemon=True)          # PLC mat heartbeat sau 1 s: tinh o luong phu, luong nay giu nhip
        th.start()
        while th.is_alive():
            S.link.beat()
            S.link.sleep(0.05)
            th.join(0.05)
        while not S.keys.q.empty():                              # lenh bam thua truoc khi hoi: bo, khong duoc thanh cau tra loi
            item = S.keys.q.get_nowait()
            if item is None:                                     # het stdin
                S.keys.cancel.set()
                return None
            log(f'  (bo lenh gui truoc cau hoi: {item})')
        if 'meta' in out:
            log(f'XEM TRUOC: id {out["meta"]["id"]} ({len(moves)} chuyen dong, ~{out["meta"]["T"]:.0f} s)')
        else:
            log(f'CANH BAO: khong ghi duoc quy dao xem truoc: {out.get("err")}')
        print(rc.prompt(label), end='', flush=True)
        while True:
            ans = S.ask()
            if ans is None:
                return None
            if rc.is_yes(ans):
                return True
            if ans.strip().upper() == 'KHONG':
                return False
            log(f'  dang cho yes / KHONG, bo qua lenh: {ans}')
    return approve


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--slot', type=int, default=2, choices=range(1, N_SLOT + 1), help='lo ga 1..3 (mac dinh 2)')
    ap.add_argument('--mouth-z', type=float, default=None, help='do cao mieng lo THAT (mm); mac dinh config.yaml tool_change.mouth_z_mm (130)')
    ap.add_argument('--override', type=float, default=0.35)
    ap.add_argument('--preview', action='store_true', help='chi lap quy dao ke hoach + ghi cho tab XEM TRUOC cua GUI roi THOAT (khong noi PLC, khong chay)')
    ap.add_argument('--real', action='store_true', help='noi PLC THAT (mac dinh: gia lap); tu ghi XEM TRUOC truoc khi hoi yes)')
    ap.add_argument('--confirm-home', action='store_true', help='--real: gui CONFIRM (nguoi van hanh xac nhan robot o goc); khong co: PLC phai SAN SANG (D325 = 3)')
    return ap.parse_args(argv)
