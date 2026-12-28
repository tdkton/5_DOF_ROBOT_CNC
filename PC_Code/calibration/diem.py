"""Phien CHINH DIEM W1..W4 (calib diem): di TU DO toi tung diem cua 1 lo ga, nhich X/Y/Z, luu ket qua. KHONG xoay ren (khong bao gio goi TURNS).
Khong chay truc tiep: `calib diem [--slot k] [--mounted]`; GUI: tab CALIBRATION > Chinh diem W1-W4 (gui/point_calib_panel.py).

Mo hinh diem (dung nhu config.yaml luu duoc): 1 cap X/Y CHUNG cho ca cot W1..W4 cua lo (hole_offset_mm), z rieng W2 / W3 / W4
(approach / press / lift, CHUNG 4 lo). z cua W1 tinh tu cong thuc (mieng + tcy.standby_height): khong luu duoc rieng.

Lenh:  DEN W1 | DEN W2 | DEN W3 | DEN W4     x+1 | y-0.5 | z+0.2     SAU -1 (ha z cua W3, chi khi dang o NGOAI lo)
       READ | LUU | VE HOME | KET THUC (chi o home) | THOAT / Esc
Luat:  tu home chi toi W1. Vao lo (W3) chi tu W2: ALIGN + D520 = 1 truoc. Trong lo: khong z-, X/Y toi da 1 mm / lan; ra = di thang dung.
       Moi doan (ca nhich) kiem IK, gioi han mem, va cham. Mui dang gan khong doi trong suot phien.
"""
import json
import re
import time

import numpy as np

import core as tpc
from robot import jog as rjog, tool_cycle as tcy
from robot.planner import Move

KEYS = ('W1', 'W2', 'W3', 'W4')
GAP = 2.0                       # mm tren mieng lo: thap hon = coi la VAO LO
IN_STEP = 1.0                   # mm: buoc X/Y toi da khi dau kep / mui dang trong lo
TAG = tpc.TAG                   # dong trang thai cho GUI (json)
SAU_RE = re.compile(r'^SAU\s*([+-]\d+(?:\.\d+)?)$', re.I)


def plan_steps(moves, y, sp, unload, k):
    """Chay thu PLC gia truoc khi noi PLC that: W1 -> W2 -> ALIGN -> khoa -> W3 -> W4 -> nha khoa -> home. Khong TURNS."""
    S = tcy.Step
    W1, W2, W3, W4, V1, V2 = moves
    return [S('move', W1.name, move=W1), S('move', W2.name, move=W2),
            S('spindle', 'can goc', op='align', args=dict(rpm=sp.align_rpm, offset_deg=align_deg(y, sp, unload, k), **(dict(release_k=k) if unload else {}))),
            S('rack', 'khoa D520 = 1', args=dict(on=True)), S('move', W3.name, move=W3),
            S('wait', 'cho', move=Move('cho', 'cho', wait=y.dwell_after_press_s)), S('move', W4.name, move=W4),
            S('rack', 'nha khoa D520 = 0', args=dict(on=False)), S('move', V1.name, move=V1), S('move', V2.name, move=V2)]


def align_deg(y, sp, unload, k):
    return (sp.hex_offset_deg + y.thread(k)[1]) % 360.0 if unload else None


class Points:
    """Trang thai diem: X/Y chung + z tung W, va gia tri config tuong ung."""

    def __init__(self, k, y, top):
        self.k, self.y, self.top = k, y, float(top)
        self.xy0 = np.array(tcy.hole_points(k, None, y)['mouth'][:2], float)       # da cong hole_offset_mm hien tai
        self.z0 = dict(W1=top + tcy.standby_height(k, y), W2=top + y.approach_mm, W3=top - y.press_mm, W4=top + y.lift_mm)
        self.xy, self.z = self.xy0.copy(), dict(self.z0)

    def at(self, w):
        return np.array([self.xy[0], self.xy[1], self.z[w]])

    def plan(self, w):
        return np.array([self.xy0[0], self.xy0[1], self.z0[w]])

    def apply_values(self):
        """Gia tri tuyet doi cho config.yaml tool_change (chua ghi)."""
        o = np.array(self.y.hole_offset_mm[self.k], float) + self.xy - self.xy0
        r = lambda v: round(float(v), 2) + 0.0
        return dict(slot=self.k + 1, hole_offset=[r(o[0]), r(o[1])], mouth_z_mm=r(self.top), approach_mm=r(self.z['W2'] - self.top),
                    press_mm=r(self.top - self.z['W3']), lift_mm=r(self.z['W4'] - self.top))


def save(S, pts, a, seen, mode, log=print):
    rec = [dict(key=w, saved=True, visited=w in seen, planned=pts.plan(w).round(3).tolist(), measured=pts.at(w).round(3).tolist()) for w in KEYS]
    v = pts.apply_values()
    out = dict(slot=pts.k + 1, mode=mode, real=bool(a.real), mouth_z_used=pts.top, points=rec, time=time.strftime('%Y-%m-%d %H:%M:%S'),
               visited=[w for w in KEYS if w in seen], apply=v, corrected_traj=tpc.corrected_traj(rec),
               suggest_hole_offset_mm={f'G{pts.k + 1}': v['hole_offset'], 'from': 'diem'},
               note='diem da chinh = vi tri lenh, khong phai do cham' + ('' if a.real else ' | GIA LAP: khong phai so do tren may'))
    d = tpc.REPO / 'PC_Code' / 'calibration' / 'results'
    if a.out:
        d = type(d)(a.out)
    p = d / f'calib_G{pts.k + 1}_diem{"" if a.real else "_sim"}_{time.strftime("%Y%m%d_%H%M%S")}.json'
    try:
        d.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(out, indent=1), encoding='utf-8')
    except OSError as e:
        log(f'KHONG ghi duoc ket qua: {e}')
        return False
    log(f'Da ghi {p}')
    return True


def session(S, a, cfg_y, k, top, log=print):
    """-> True neu ket thuc binh thuong (o home). S.held giu nguyen tu dau toi cuoi (khong xoay ren)."""
    from robot.run_check import SHIFT_MAX, bit_of
    y, sp = cfg_y.tool_change, cfg_y.spindle
    unload = bool(a.mounted)
    held = S.held
    prot = bit_of(held)[1]
    pts = Points(k, y, top)
    z_low = pts.top + GAP
    at, seen, dirty = None, set(), False                          # at = None: dang o home

    def state():
        _, p = S.tip_actual()
        log(TAG + json.dumps(dict(at=at, tip=[round(float(v), 2) for v in p], in_hole=bool(at == 'W3'),
                                  pts={w: [round(float(v), 2) for v in pts.at(w)] for w in KEYS}, seen=sorted(seen), dirty=dirty)))

    def stopped(msg):
        if dirty:
            save(S, pts, a, seen, 'diem', log)
        log(msg)
        return False

    log(f'G{k + 1}: chinh diem W1..W4, mieng lo z {pts.top:g} mm, ' + (f'mui G{k + 1} dang gan' if unload else 'dau kep TRONG') + '. KHONG xoay ren.')
    state()
    while True:
        line = S.ask()
        if line is None:
            return stopped('\nHUY (STOP / Esc). Robot dung nguyen cho, KHONG tu ve home, KHONG nha D520.')
        up = ' '.join(line.upper().split())
        q, p = S.tip_actual()
        m_sau = SAU_RE.match(up)
        if up == 'READ':
            log(f'  THAT: {tpc.fmt(p)}')
        elif up == 'LUU':
            if save(S, pts, a, seen, 'diem', log):
                dirty = False
        elif up == 'KET THUC':
            if at is not None:
                log('  TU CHOI: bam VE HOME truoc khi ket thuc.')
            else:
                if dirty:
                    save(S, pts, a, seen, 'diem', log)
                log('Ket thuc phien chinh diem.')
                return True
        elif up == 'VE HOME':
            if at is None:
                log('  robot dang o home.')
            else:
                hm = tpc.plan_home(S, max(pts.z['W1'], pts.z0['W1']), log, held)      # W1 bi nhich thap: van len du cao
                go = hm is not None and S.ok_to_go(hm, f'Tu {at} VE HOME: ' + ' -> '.join(x.name for x in hm) + '.')
                if go is None:
                    return stopped('\nHUY (STOP / Esc). Robot dung nguyen cho.')
                if go:
                    if not tpc.go_home(S, hm, log):
                        return stopped('Dung giua duong ve home.')
                    at = None
        elif m_sau:
            z = pts.z['W3'] + float(m_sau.group(1))
            press = pts.top - z
            if at == 'W3':
                log('  TU CHOI: dang trong lo. Len W2 roi moi doi do sau W3.')
            elif not 0 < press <= min(y.chuck_len_mm - y.clearance_min_mm, 40.0) + 1e-9:
                log(f'  TU CHOI: W3 duoi mieng {press:g} mm, chi cho 0..{min(y.chuck_len_mm - y.clearance_min_mm, 40.0):g} (chuck_len_mm - clearance_min_mm).')
            else:
                pts.z['W3'], dirty = z, True
                log(f'  W3 moi: z = {z:g} mm (duoi mieng {press:g} mm). Robot chua di chuyen.')
        elif up in ('DEN W1', 'DEN W2', 'DEN W3', 'DEN W4'):
            w = up[-2:]
            why = ('tu home chi di duoc toi W1 truoc.' if at is None and w != 'W1' else
                   'chi vao lo (W3) tu W2: toi W2, nhin cho thang tam lo roi moi xuong.' if w == 'W3' and at not in ('W2', 'W3') else '')
            if why:
                log('  TU CHOI: ' + why)
            else:
                tgt = pts.at(w)
                m, bad = S.plan('ptp' if at is None else 'line', q, tgt, f'{w}', held)
                if m is None or bad:
                    log(f'  TU CHOI {w}: ' + ' | '.join(bad))
                else:
                    pre = 'CAN GOC spindle + khoa ga (D520 = 1) roi ' if w == 'W3' else ''
                    go = S.ok_to_go([m], f'{at or "HOME"} -> {w}: {pre}di toi ({tgt[0]:.2f}, {tgt[1]:.2f}, {tgt[2]:.2f}). KHONG xoay ren.')
                    if go is None:
                        return stopped('\nHUY (STOP / Esc). Robot dung nguyen cho.')
                    if go:
                        if w == 'W3' and not S.locked:
                            if not S.spin_step(tcy.Step('spindle', 'can goc', op='align', args=dict(rpm=sp.align_rpm, offset_deg=align_deg(y, sp, unload, k), **(dict(release_k=k) if unload else {})))):
                                return stopped('Dung khi can goc spindle (robot van o tren mieng lo).')
                            if not S.set_rack(True):
                                return stopped('Khong khoa duoc cum ga.')
                        if not S.go(m):
                            return stopped(f'Dung giua duong toi {w}.')
                        at = w
                        seen.add(w)
                        if w != 'W3' and not S.set_rack(False):    # da ra khoi lo
                            return stopped('Khong nha duoc khoa D520.')
                    else:
                        log('  khong di: robot dung nguyen.')
        elif tpc.JOG_RE.match(line):
            ax, sg, num = tpc.JOG_RE.match(line).groups()
            ax, sg, num = ax.upper(), '-' if sg == '-' else '+', float(num)
            i = 'XYZ'.index(ax)
            d = np.zeros(3)
            d[i] = num if sg == '+' else -num
            deep = at == 'W3' or p[2] - prot < z_low                # dau kep hoac than mui dang nam trong lo
            why = ''
            if at is None:
                why = 'dang o home: bam DEN W1 truoc.'
            elif ax != 'Z' and deep and num > IN_STEP + 1e-9:
                why = f'dau kep / mui dang trong lo: X/Y toi da {IN_STEP:g} mm moi lan.'
            elif at == 'W3' and d[2] < 0:
                why = 'dang trong lo, khong cho Z-. Len W2, chinh "do sau W3" roi xuong lai.'
            elif at == 'W3' and pts.z['W3'] + d[2] > pts.top - 0.5:
                why = 'ra khoi mieng lo: dung DEN W2.'
            elif at != 'W3' and pts.z[at] + d[2] < z_low:
                why = f'thap hon mieng lo + {GAP:g} mm: muon vao lo dung DEN W3 (co can goc + khoa ga).'
            off = float(np.hypot(*(pts.xy + d[:2] - pts.xy0)))
            if not why and ax != 'Z' and off > SHIFT_MAX and off > float(np.hypot(*(pts.xy - pts.xy0))):
                why = f'X/Y cach tam lo ke hoach {off:.1f} mm > {SHIFT_MAX:g} mm: sai lo hoac ga bi dich, kiem tra lai ga.'
            if not why:
                r = rjog.plan_jog(S.planner, q, sg + ax, num, anchor=pts.plan(at))
                bad = [r.reason] if not r.ok else S.collide([r.move], held, r.p1)
                why = ' | '.join(bad)
            if why:
                log('  TU CHOI: ' + why)
            else:
                if not S.go(r.move):
                    return stopped('Dung khi dang nhich.')
                pts.xy = pts.xy + d[:2]
                pts.z[at] += d[2]
                dirty = True
        else:
            log('  lenh la: DEN W1..W4 | x+1 | y-0.5 | z+0.2 | SAU -1 | READ | LUU | VE HOME | KET THUC | THOAT')
        state()
