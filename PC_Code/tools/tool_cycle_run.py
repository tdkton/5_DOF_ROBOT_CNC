"""Quy trinh THAY MUI KHOAN (nap / thao / doi mui) qua PLC: mac dinh GIA LAP, them --real moi noi PLC THAT.

    python tools\\tool_cycle_run.py --mode load --slot 1 --override 0.35                      # chi lap + chay thu gia lap
    python tools\\tool_cycle_run.py --mode swap --from-slot 2 --slot 1 --override 0.35         # thao mui o lo 2 roi nap mui o lo 1
    python tools\\tool_cycle_run.py --mode load --slot 1 --override 0.35 --real --confirm-home --step --until 3   # THAT, tung buoc, dung som

Che do: load (nap mui lo --slot), unload (tra mui ve lo --slot), swap (unload lo --from-slot roi load lo --slot).
--drill them khoan sau khi nap (--holes, --dia, --ztop, --depth; z dau mui, planner cong protrusion_mm cua mui o ga, drill_materials.yaml). Moi tham so quy trinh
(approach_mm, press_mm, revs, rpm, chuck_len_mm ...) lay tu config.yaml; khong co tuy chon nang bac an toan / --allow-fast.

--real: (1) lap + kiem hinh hoc, (2) chay thu tren PLC gia (loi thi khong noi PLC), (3) noi PLC that va DOC trang thai (M139 = 0, M110 /
M111 / M116 = 1, Servo ON), (4) hoi 'yes' (goc + dung cu), (5) chay qua plc_job.Link + plc_link.spindle_link.Spindle.
--confirm-home: gui CONFIRM (khong co: PLC phai SAN SANG D325 = 3). --step: cho Enter truoc MOI buoc (van giu heartbeat). --until N: chi chay N buoc dau roi
ve home (khong cho N nam trong luc khoa cum ga D520 = 1). Go STOP + Enter hoac Esc = huy.

KHI LOI / HUY KHI DANG CHAY: dung spindle va dung 4 truc (buoc dang chay duoc dung truoc), in vi tri + D520 roi THOAT. KHONG tu ve home
(dau kep co the dang nam trong lo ga: PTP ve home se quet ngang vao ga) va KHONG nha khoa D520. Nguoi van hanh tu xu ly.

CHUA CHAY TREN MAY THAT: ALIGN / TURNS cua 08_P_SPINDLE, quay spindle that, cac dia chi Da.1..Da.4 (docs/22, docs/28).
"""
import argparse
import re
import sys
import threading
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
for _p in (REPO / 'PC_Code', REPO / 'PC_Code' / 'plc_link', REPO / 'Shared', REPO / 'PLC_Simulation'):
    sys.path.insert(0, str(_p))
from robot.config import N_SLOT  # noqa: E402
from robot import config as rconfig, planner as pl, tool_cycle as tcy, vision_tool, yaml_cfg   # noqa: E402
from robot.tool_change import LIFT_MARGIN                                       # noqa: E402
from robot.run_check import RunCheck                                             # noqa: E402  (kiem va cham chung, F2)
from robot.kinematics import Robot                                               # noqa: E402
import qd75_defs as d                                                            # noqa: E402
import qd75_trajectory as qt                                                     # noqa: E402
import plc_job as pj                                                             # noqa: E402
import robot_reset as rr                                                         # noqa: E402
import run_confirm as rc                                                         # noqa: E402  (cau hoi 'yes' dung chung)
from fake_plc import FakeLink                                                    # noqa: E402
from spindle_link import Spindle                                                 # noqa: E402
from thread_store import ThreadStore                                             # noqa: E402

MODES = ('load', 'unload', 'swap')
TIP_MARGIN = 5.0            # mm, kiem tra: moi PTP khi dang gan mui, dau mui >= mat ga (hoac mat phoi) + chung nay


# ------------------------------------------------------------------ lap ke hoach ----
def lift_out(planner, q, slot, protrusion, y):
    """Sau khi NAP: mui con nam trong lo ga (lift_mm < protrusion). Nang THANG dung truc lo toi khi dau mui cach mieng >= LIFT_MARGIN."""
    hp = tcy.hole_points(slot - 1, None, y)
    z = max(float(hp['standby'][2]), hp['top'] + protrusion + LIFT_MARGIN)
    p = np.asarray(planner.tip(q), float).copy()
    tip0 = p[2] - protrusion - hp['top']
    p[2] = z
    return planner.line(q, p, f'G{slot}.rut nang thang rut mui khoi lo (dau mui {tip0:+.0f} -> {z - protrusion - hp["top"]:+.0f} mm so voi mieng)')


def cycle_held(cyc, kind, slot):
    """Mui dang gan (0 / slot) trong tung buoc cua 1 chu ky nap / thao: doi SAU buoc xoay ren. -> (list, mui luc xong)."""
    held, out = (slot if kind == 'unload' else 0), []
    for s in cyc.steps:
        out.append(held)
        if tcy.is_thread(s):
            held = slot if kind == 'load' else 0
    return out, held


def collide(planner, cfg_y, steps, held_at, z_top=None, drill_xy=()):
    """F2: va cham ca ke hoach (mo hinh). -> [loi]."""
    return RunCheck(planner.robot, planner.cfg, cfg_y, z_top).check(
        [(s.move, abs(h)) for s, h in zip(steps, held_at) if s.move is not None], drill_xy)


def check_tips(planner, steps, held_at, y, ztop=None):
    """Moi PTP khi dang gan mui: dau mui >= mieng ga + TIP_MARGIN khi o tren ga, >= mat phoi + TIP_MARGIN khi co khoan. -> [loi]."""
    rc_, out = tcy.rack_cfg(y), []
    top = max(tcy.hole_points(k, None, y)['top'] for k in range(N_SLOT))
    for s, h in zip(steps, held_at):
        if not h or s.kind != 'move' or s.move is None or s.move.tr is None or 'PTP' not in s.move.name:
            continue
        prot = vision_tool.tool_bit(h - 1).protrusion_mm
        for p in planner.tip_path(s.move.tr.q[::3]):
            z = float(p[2]) - prot
            floor = top if np.isfinite(tcy.chuck_clearance(rc_, p, y)) else ztop
            if floor is not None and z < floor + TIP_MARGIN:
                out.append(f'{s.move.name}: dau mui G{h} o z {z:.1f} < {floor + TIP_MARGIN:.1f} mm khi di ngang (mui con trong lo ga / phoi)')
                break
    return out


def build_plan(planner, cfg_y, mode, slot, from_slot=None, drill=None, until=None):
    """-> (steps, problems, info). Bat dau o home (q = 0), ket thuc bang PTP ve home. drill = dict(holes, ztop, depth, dia) hoac None.
    Sau moi lan nap: nang thang rut mui khoi lo ga (lift_out) roi moi di ngang.
    until = N: chi giu N buoc dau (bo khoan) roi ve home; loi neu N roi vao luc khoa cum ga D520 = 1."""
    if mode not in MODES:
        raise ValueError(f'mode phai la {MODES}')
    if mode == 'swap' and from_slot is None:
        raise ValueError('mode swap can --from-slot')
    q0 = np.zeros(4)
    steps, problems, q, clear = [], [], q0, []
    held, held_at = 0, []                                        # mui dang gan (0 / 1..4) trong tung buoc
    plan = []                                                    # (loai, lo)
    if mode == 'unload':
        plan = [('unload', slot)]
    elif mode == 'swap':
        plan = [('unload', from_slot), ('load', slot)]
    else:
        plan = [('load', slot)]
    for kind, sl in plan:
        c = tcy.build_tool_cycle(planner, q, sl - 1, kind, cfg_y)
        ha, held = cycle_held(c, kind, sl)
        held_at += ha
        steps += c.steps
        problems += c.problems
        clear.append((f'{kind} G{sl}', c.clearance_mm))
        q = c.q_end
        if kind == 'load' and held:
            try:
                m = lift_out(planner, q, sl, vision_tool.tool_bit(sl - 1).protrusion_mm, cfg_y.tool_change)
                steps.append(tcy.Step('move', m.name, move=m))
                held_at.append(held)
                problems += [f'{m.name}: {p}' for p in m.problems]
                q = m.tr.q[-1]
            except ValueError as e:
                problems.append(f'G{sl}.rut: {e}')
        if kind == 'load' and drill:
            ds, q, pd = tcy.build_drill(planner, q, drill['holes'], drill['ztop'], drill['depth'], drill['dia'], cfg_y, slot=sl - 1)
            steps += ds
            held_at += [held] * len(ds)
            problems += pd
    if until is not None:
        if not 1 <= until <= len(steps):
            raise ValueError(f'--until phai trong 1..{len(steps)} (ke hoach co {len(steps)} buoc truoc buoc ve home)')
        rack = False
        for s in steps[:until]:
            if s.kind == 'rack':
                rack = s.args['on']
        if rack:
            problems.append(f'--until {until} dung luc cum ga dang KHOA (D520 = 1, dau kep co the dang trong lo ga): '
                            'khong tu ve home duoc, chon N khac (vd. sau buoc nha khoa .8)')
        cut = steps[until - 1]
        held = held_at[until - 1]
        if tcy.is_thread(cut):
            held = held_at[until] if until < len(held_at) else held
        steps, held_at = steps[:until], held_at[:until]
        q = q0
        for s in steps:
            if s.move is not None and s.move.tr is not None:
                q = s.move.tr.q[-1]
        if held and not rack:                                    # dung som khi mui con trong lo ga: rut thang len truoc khi ve home
            hp = tcy.hole_points(held - 1, None, cfg_y.tool_change)
            p = np.asarray(planner.tip(q), float)
            prot = vision_tool.tool_bit(held - 1).protrusion_mm
            if np.hypot(*(p[:2] - hp['standby'][:2])) < 1.0 and p[2] - prot < hp['top'] + TIP_MARGIN:
                m = lift_out(planner, q, held, prot, cfg_y.tool_change)
                steps.append(tcy.Step('move', m.name, move=m))
                held_at.append(held)
                problems += [f'{m.name}: {p}' for p in m.problems]
                q = m.tr.q[-1]
    home = planner.ptp_q(q, q0, 'V. PTP ve home', vibration=False)
    steps.append(tcy.Step('move', home.name, move=home))
    held_at.append(held)
    problems += [f'{home.name}: {p}' for p in home.problems]
    y = cfg_y.tool_change
    c_home = tcy._clear_moves(planner, [home], tcy.rack_cfg(y), y)       # duong ve home cung phai tranh dinh ga
    if c_home < y.clearance_min_mm:
        problems.append(f'{home.name}: khe ho than spindle - dinh ga = {c_home:.1f} mm < clearance_min_mm = {y.clearance_min_mm:g}')
    problems += check_tips(planner, steps, held_at, y, drill['ztop'] if drill else None)
    problems += collide(planner, cfg_y, steps, held_at, drill['ztop'] if drill else None, drill['holes'] if drill else ())
    return steps, problems, dict(clearance=clear, home_clearance=c_home, q_end=q, held_at=held_at)


# ------------------------------------------------------------------ chay thu gia lap ----
def make_fake(drive, p0):
    fl = FakeLink(drive, variant='st')
    link = pj.Link(fl.mc, drive, sleep=fl.sleep, now=lambda: fl.t)
    fl.set_pos(p0[drive.axis_order])
    return fl, link


def prepare_session(link, sp, p0, confirm=True, load=False):
    """Dau phien: heartbeat, RESET robot, cau hinh spindle. load=True: phien co nap mui (siet theo torque: PLC phai co lenh TIGHTEN). confirm=True: gui CONFIRM (nguoi van hanh xac nhan robot o
    goc p0; PLC gia luon True). confirm=False: KHONG gui CONFIRM, PLC phai SAN SANG (D325 = 3) sau RESET, khong thi dung.
    RESET khong xoa M104 (gen_plc: chi mat M100 moi xoa) nen xac nhan goc 1 lan moi lan cap dien la du."""
    if load and sp.cfg.tool_change.by_torque:
        sp.need_tighten()
    link.start()
    link.reset()
    if confirm:
        link.confirm_home(p0[link.drive.axis_order])
    else:
        sy = link.rd(d.D_SYS)[0]
        if sy != 3:
            raise pj.JobError(f'PLC chua SAN SANG (D325 = {sy}: {d.SYS.get(sy, "?")}): ' + NOT_READY)
    sp.configure()
    sp.reset()


def fake_prerun(steps, drive, cfg_y, p0, trace=None):
    """Chay het ke hoach tren PLC gia (ban ST). -> (ok, thong bao). trace = list: ghi vet (t, xung theo thu tu truc) moi chu ky."""
    fl, link = make_fake(drive, p0)
    if trace is not None:
        fl.trace = trace
    sp = Spindle(link, cfg_y)
    try:
        prepare_session(link, sp, p0)
        tcy.execute(steps, link, sp, lambda m: None)
        st = link.status()
        lech = int(np.abs(st['pos'] - p0).max())
        d520 = link.rd(d.SP_D_RACKREQ)[0]
    except Exception as e:                                    # noqa: BLE001
        return False, f'{type(e).__name__}: {e}'
    if lech > 2 or d520 != 0:
        return False, f'ket thuc khong sach: lech xung toi da {lech}, D520 = {d520}'
    return True, f'robot ve home (lech {lech} xung), D520 = 0, thoi gian PLC gia {fl.t:.0f} s'


def trace_sim(drive, trace):
    """Vet PLC gia (fake_prerun) -> dict nhu ptp_list.simulate (t, q rad thu tu KHOP, pulses thu tu khop, T, n)."""
    t = np.array([x[0] for x in trace])
    pos_axis = np.array([x[1] for x in trace])
    pulses = pos_axis[:, drive.axis - 1]
    keep = np.append(np.flatnonzero(np.any(np.diff(pulses, axis=0) != 0, axis=1)) + 1, [0])
    keep = np.unique(np.concatenate([keep, np.arange(0, len(t), 20), [len(t) - 1]]))
    t, pulses = t[keep], pulses[keep]
    return dict(n=0, T=float(t[-1] - t[0]), t=t, pulses=pulses.astype(np.int64), q=drive.to_rad(pulses))


def publish_sim(planner, cfg, drive, steps, trace, a, tier):
    """Ghi quy dao CHAY THU GIA LAP vua xong cho tab XEM TRUOC (va vet mui dao) cua GUI. Loi chi canh bao."""
    import ptp_list
    try:
        sim = trace_sim(drive, trace)
    except Exception as e:                                    # noqa: BLE001
        print(f'CANH BAO: khong lap duoc quy dao xem truoc: {type(e).__name__}: {e}')
        return None
    mv = [s.move for s in steps if s.move is not None]
    return ptp_list.publish_preview(planner, cfg, mv, [], sim, a, tier, real=False)


# ------------------------------------------------------------------ doc truoc khi chay that ----
NOT_READY = ('xac nhan goc truoc (nut "Xac nhan goc" tren GUI, hoac chay lai voi --confirm-home khi robot DANG O GOC)')


def precheck(mc, need_ready=False):
    """CHI DOC. -> (state, [ly do khong cho chay]). Khong gui RESET: neu M139 = 1 thi dung tools\\plc_reset.py roi chay lai.
    need_ready=True (chay khong --confirm-home): D325 phai = 3 (da xac nhan goc)."""
    s = rr.read_state(mc)
    bad = []
    if need_ready and s['d325'] != 3:
        bad.append(f'D325 = {s["d325"]} ({d.SYS.get(s["d325"], "?")}), chua SAN SANG: ' + NOT_READY)
    if s['m139']:
        bad.append('M139 = 1 (loi chot): chay tools\\plc_reset.py --check roi plc_reset.py, khong chay khi con loi')
    if not (s['m110'] and s['m111'] and s['m116']):
        bad.append('M110 / M111 / M116 chua = 1 (ep bang Device Test): PLC coi la mat an toan')
    if not s['m100']:
        bad.append('M100 = 0 (mat an toan)')
    if s['d210'] == 2:
        bad.append('D210 = 2: robot dang chay quy dao')
    if not s['y_servo_on'] or s['md26'] in (20, 21):
        bad.append(f'Servo spindle chua ON (Y021 = {s["y_servo_on"]}, Md.26 = {s["md26"]})')
    return s, bad


class SafeOut:
    """stdout bo qua loi ghi (ong dan GUI da dong): --stdin-keys, de print trong nhanh loi khong chan link.stop() / sp.stop()."""

    def __init__(self, f):
        self.f = f

    def write(self, s):
        try:
            return self.f.write(s)
        except (OSError, ValueError):
            return len(s)

    def flush(self):
        try:
            self.f.flush()
        except (OSError, ValueError):
            pass

    def __getattr__(self, k):
        return getattr(self.f, k)


# ------------------------------------------------------------------ ban phim: huy + tung buoc ----
class KeyWatch:
    """Luong nen doc ban phim (Windows, msvcrt): Esc hoac 'STOP' + Enter -> cancel; Enter tron -> proceed (cho --step).
    Chi la phan mem, KHONG thay nut E-stop that."""

    def __init__(self, stdin=False):
        self.cancel = threading.Event()
        self.proceed = threading.Event()
        self.stdin = stdin                                    # True: doc dong tu stdin (GUI tab VAN HANH); het stdin = huy

    def start(self):
        if self.stdin:
            def loop_stdin():
                for line in sys.stdin:
                    w = line.strip().upper()
                    print(f'> {w}', flush=True)
                    if w in ('STOP', 'S', 'HUY', 'THOAT'):
                        self.cancel.set()
                    else:
                        self.proceed.set()
                self.cancel.set()                              # GUI dong / mat ket noi -> huy (dung spindle + truc)
            threading.Thread(target=loop_stdin, daemon=True).start()
            return self
        try:
            import msvcrt
        except ImportError:
            return self

        def loop():
            buf = ''
            while True:
                if not msvcrt.kbhit():
                    threading.Event().wait(0.02)
                    continue
                ch = msvcrt.getwch()
                if ch == '\x1b':
                    self.cancel.set()
                elif ch in ('\r', '\n'):
                    if buf.strip().upper() in ('STOP', 'S', 'HUY'):
                        self.cancel.set()
                    else:
                        self.proceed.set()
                    buf = ''
                elif ch == '\x08':
                    buf = buf[:-1]
                else:
                    buf += ch
        threading.Thread(target=loop, daemon=True).start()
        return self


# ------------------------------------------------------------------ chay co bao ve ----
def execute_guarded(link, sp, steps, keys=None, step_mode=False, log=print):
    """Chay `steps` (plc_link da start / reset / confirm_home / configure). Loi hoac huy: dung spindle + 4 truc, KHONG ve home,
    KHONG nha D520. -> dict(ok, error, cancelled, i, n, label, kind, pos_deg, d520, notes)."""
    cur = dict(i=0, label='', kind='')

    def hook(msg):
        m = re.match(r'\[(\d+)/(\d+)\] (.*)', msg)
        log(msg)
        if m:
            i = int(m.group(1))
            cur.update(i=i, label=m.group(3), kind=steps[i - 1].kind)
            if step_mode and keys is not None:
                keys.proceed.clear()
                log('   >>> Enter = chay buoc nay | STOP + Enter hoac Esc = huy')
                while not keys.proceed.is_set():
                    link.check_cancel()
                    link.beat()
                    link.sleep(0.05)
    out = dict(ok=False, error='', cancelled=False, n=len(steps), notes=[], i=0, label='', kind='', pos_deg=None, d520=None)
    try:
        tcy.execute(steps, link, sp, hook)
        out.update(ok=True, i=len(steps))
        return out
    except pj.Cancelled:
        out['cancelled'] = True
        out['error'] = 'nguoi van hanh huy (STOP / Esc)'
    except BaseException as e:                                # noqa: BLE001  (ca Ctrl+C)
        out['error'] = f'{type(e).__name__}: {e}'
    out.update(i=cur['i'], label=cur['label'], kind=cur['kind'])
    if keys is not None:
        keys.cancel.clear()                                   # de cac lenh dung khong bi chan lai

    def stop_robot():
        try:
            link.stop()
        except Exception as e:                                # noqa: BLE001
            out['notes'].append(f'KHONG gui duoc STOP robot: {type(e).__name__}: {e}')

    def stop_spindle():
        try:
            sp.stop(wait=False)
        except Exception as e:                                # noqa: BLE001
            out['notes'].append(f'KHONG gui duoc STOP spindle: {type(e).__name__}: {e}')
    for f in ((stop_robot, stop_spindle) if cur['kind'] == 'move' else (stop_spindle, stop_robot)):
        f()
    try:
        pos = link.settle()
        out['pos_deg'] = [round(float(x), 2) for x in np.degrees(link.drive.to_rad(pos))]
    except Exception as e:                                    # noqa: BLE001
        out['notes'].append(f'khong doc duoc vi tri sau STOP: {type(e).__name__}: {e}')
    try:
        out['d520'] = link.rd(d.SP_D_RACKREQ)[0]
    except Exception as e:                                    # noqa: BLE001
        out['notes'].append(f'khong doc duoc D520: {e}')
    return out


def report_failure(out, log=print):
    log('\n=== DUNG: ' + out['error'])
    log(f'  buoc dang chay: [{out["i"]}/{out["n"]}] {out["label"]} ({out["kind"]})')
    log(f'  vi tri khop sau STOP (do): {out["pos_deg"]} | D520 = {out["d520"]} (1 = cum ga con KHOA)')
    for n in out['notes']:
        log('  ! ' + n)
    log('  KHONG tu ve home, KHONG nha D520. Dau kep co the dang trong lo ga: dua robot ra khoi ga bang tay / jog dung huong, '
        'kiem tra Md.20. Rut ra: tools/retract.py (GUI: nut "Rut an toan") hoac JOG.')


# ------------------------------------------------------------------ chuong trinh chinh ----
def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--mode', choices=MODES, default='load')
    ap.add_argument('--slot', type=int, default=1, choices=range(1, N_SLOT + 1), help='lo ga 1..3 (nap: lo chua mui can lay; unload: lo tra mui ve)')
    ap.add_argument('--from-slot', type=int, default=None, choices=range(1, N_SLOT + 1), help='swap: lo tra mui dang gan ve')
    ap.add_argument('--drill', action='store_true', help="khoan sau khi nap (cong protrusion_mm cua mui theo drill_materials.yaml)")
    ap.add_argument('--holes', action='append', metavar='X,Y')
    ap.add_argument('--dia', type=float, default=None, help='mac dinh = duong kinh mui cua ga --slot (drill_materials.yaml); khac -> loi')
    ap.add_argument('--ztop', type=float, default=100.0)
    ap.add_argument('--depth', type=float, default=8.0)
    ap.add_argument('--override', type=float, default=0.35)
    ap.add_argument('--until', type=int, default=None, help='chi chay N buoc dau roi ve home (khong dung luc khoa cum ga)')
    ap.add_argument('--step', action='store_true', help='--real: cho Enter truoc moi buoc')
    ap.add_argument('--real', action='store_true', help='noi PLC THAT (mac dinh: chi gia lap)')
    ap.add_argument('--confirm-home', action='store_true', help='--real: gui CONFIRM (nguoi van hanh xac nhan robot dang o goc); khong co: PLC phai SAN SANG (D325 = 3)')
    ap.add_argument('--preview', action='store_true', help='ghi quy dao cho tab XEM TRUOC (--real luon tu ghi)')
    ap.add_argument('--stdin-keys', action='store_true', help='--real: doc lenh tu stdin (GUI) thay ban phim; dong trong = Enter, STOP = huy')
    return ap.parse_args(argv)


def confirm_text(a, cfg_y, steps):
    y, sp = cfg_y.tool_change, cfg_y.spindle
    lines = [f'CHE DO {a.mode.upper()}  lo G{a.slot}' + (f' (tra mui ve G{a.from_slot})' if a.mode == 'swap' else '')
             + f'  override {a.override:g}  {len(steps)} buoc' + (f'  (chi N = {a.until} buoc dau)' if a.until else '')
             + ('  --step' if a.step else ''),
             f'config.yaml: approach {y.approach_mm:g} mm, ep {y.press_mm:g} mm, xoay @ {y.rpm:g} v/ph: '
             + ', '.join(f'{"NHA" if m == "unload" else "NAP"} G{g} {y.thread(g - 1)[2] if m == "unload" else y.load_turns[g - 1]:g} vong' + (f' (siet toi {y.tighten_torque_pct:g} % torque)' if m != "unload" and y.by_torque else '') for m, g in
                         ([('unload', a.from_slot), ('load', a.slot)] if a.mode == 'swap' else [(a.mode, a.slot)])) +
             f', '
             f'chuck_len_mm = {y.chuck_len_mm:g} (GIA DINH, da do chua?)',
             'Spindle SE QUAY THAT. ALIGN / TURNS chua tung chay tren may that. Tay canh nut dung khan, che chan, khong ai o gan ga.']
    if a.mode in ('load', 'swap'):
        lines.append(f'NAP: dau kep spindle phai TRONG, lo G{a.slot} dang chua mui can lay.')
    if a.mode in ('unload', 'swap'):
        sl = a.from_slot if a.mode == 'swap' else a.slot
        lines.append(f'THAO: spindle dang gan mui, lo G{sl} phai TRONG (thao la suy luan doi xung, chua kiem tren may).')
    if a.drill:
        lines.append('KHOAN: chieu dai mui khoan CHUA do, d_tool chua cong; phoi / ban kep phai da san sang.')
    lines.append('Robot DANG O GOC (cac khop ve 0)? ' + ('Se gui CONFIRM (xac nhan goc).' if a.confirm_home
                                                       else 'PLC da SAN SANG (D325 = 3), khong gui CONFIRM.'))
    return '\n'.join(lines)


def main(argv=None):
    if hasattr(sys.stdout, 'reconfigure'):
        sys.stdout.reconfigure(errors='replace')
    a = parse_args(argv)
    if a.stdin_keys:
        sys.stdout = SafeOut(sys.stdout)                       # GUI chet: ghi stdout loi khong duoc chan lenh STOP
    ini = rconfig.read_ini()
    tier = ini['safety_tier'] if ini.has_section('safety_tier') else {}
    ov_max = float(tier.get('override_max', 0.1))
    if a.real and a.override > ov_max + 1e-9:
        sys.exit(f'--real voi override {a.override:g} > {ov_max:g}: bac {tier.get("name", "A")} chi chay toi {ov_max:g} '
                 '(config.ini [safety_tier]). Khong co --allow-fast o tool nay.')
    if a.step and not a.real:
        print('(--step chi co tac dung voi --real)')
    cfg_y = yaml_cfg.load()
    cfg = rconfig.load()
    drive = qt.load_drive()
    planner = pl.Planner(cfg, Robot(cfg.params), override=a.override)
    drill = None
    if a.drill:
        holes = [tuple(float(t) for t in h.split(',')) for h in (a.holes or ['150,350', '-200,340'])]
        drill = dict(holes=holes, ztop=a.ztop, depth=a.depth, dia=a.dia)
    try:
        steps, problems, info = build_plan(planner, cfg_y, a.mode, a.slot, a.from_slot, drill, a.until)
    except ValueError as e:
        sys.exit(f'LOI tham so: {e}')
    print(tcy.describe(steps))
    T = sum(s.T for s in steps)
    print(f'\nTong thoi gian ke hoach: {T:.0f} s | khe ho than spindle - dinh ga: ' + ', '.join(f'{n} {c:.1f} mm' for n, c in info['clearance'])
          + f' | duong ve home {info["home_clearance"]:.1f} mm')
    if problems:
        print('VAN DE (khong chay):')
        for p in problems:
            print('  -', p)
        return 1
    p0 = drive.to_pulse(np.zeros(4))
    trace = [] if not a.real else None
    ok, msg = fake_prerun(steps, drive, cfg_y, p0, trace)
    print(('CHAY THU GIA LAP: DAT - ' if ok else 'CHAY THU GIA LAP: LOI - ') + msg)
    if not ok:
        return 1
    if not a.real:
        publish_sim(planner, cfg, drive, steps, trace, a, tier)
        print('Chua noi PLC that. Muon chay that: them --real (+ --confirm-home neu PLC chua xac nhan goc).')
        return 0

    import ptp_list
    mv = [s.move for s in steps if s.move is not None]
    sim = ptp_list.simulate(drive, mv, log=lambda *x: None)
    ptp_list.publish_preview(planner, cfg, mv, [], sim, a, tier, real=True)
    from plc_comm import QPlc
    with QPlc() as plc:
        s, bad = precheck(plc.plc, need_ready=not a.confirm_home)
        print('\n--- TRANG THAI PLC THAT (chi doc) ---\n' + rr.format_state(s))
        if bad:
            print('\nKHONG chay:')
            for b in bad:
                print('  -', b)
            return 2
        if not rc.ask_yes('\n' + confirm_text(a, cfg_y, steps)):
            print('Khong xac nhan - dung.')
            return 1
        link = pj.Link(plc.plc, drive)
        link.feed = pj.udp_feed()
        keys = KeyWatch(a.stdin_keys).start()
        link.cancel = keys.cancel
        sp = Spindle(link, cfg_y, ThreadStore(real=True))
        print('>>> DANG CHAY THAT. Go STOP + Enter hoac bam Esc de HUY (dung spindle + robot, KHONG tu ve home). E-stop that van la cach dung chinh.')
        try:
            prepare_session(link, sp, p0, confirm=a.confirm_home, load=any(s.op == 'tighten' for s in steps))
        except BaseException as e:                            # noqa: BLE001
            print(f'LOI luc chuan bi ({type(e).__name__}: {e}): chua chay buoc nao.')
            return 3
        out = execute_guarded(link, sp, steps, keys, a.step)
        if not out['ok']:
            report_failure(out)
            return 3
    print(f'XONG (PLC THAT): {len(steps)} buoc, robot ve home.')
    if a.until is None:                                       # --until dung som: khong biet chac mui con tren spindle hay khong
        print(rc.held_line(0 if a.mode == 'unload' else a.slot))
    return 0


if __name__ == '__main__':
    sys.exit(main())
