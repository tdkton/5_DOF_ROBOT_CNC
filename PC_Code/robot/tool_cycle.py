"""Quy trinh NAP / THAO mui khoan vao cum ga 4 lo (luc giac): lap tu config.yaml [tool_change], [drilling], [spindle].

Nap (load), cac buoc nguoi dung dinh nghia, MOI SO LA THAM SO trong config.yaml:
    0. robot o home -> PTP toi diem cho tren lo k (cao hon `approach_mm`, tren cung duong thang dung)
    1. xuong `approach_mm` tren mat ga (vi tri cho) -> CAN GOC ve hex_offset_deg (goc tham chieu, khong can day)
    2. khoa lien dong cum ga (D520 = 1) -> ha thang xuong `press_mm` DUOI mat ga (lo xo trong ga bi nen)
    3. xoay `load_turns[k]` vong (rieng tung lo) theo `load_direction`: vong nguyen bang TURNS + phan le bang ALIGN thuan;
       hoac `tighten_mode: torque`: 1 lenh TIGHTEN, dung khi cham gioi han torque, goc cuoi luu vao thread_store de lan thao can lai
    4. nang len `lift_mm` tren mat ga
Thao (unload): lam lai y het nhung xoay NGUOC (siet + 0,5, lam tron LEN vong nguyen: ToolChange.thread).
Truoc MOI lan vao ga (ca nap lan thao): dung spindle + can goc ve cung hex_offset_deg. Dau spindle ren ngoai tron; luc giac nam o MUI khoan.
Nap: can goc, TURNS, ALIGN phan le -> mui roi ga o goc hex_offset_deg + phan le cua lo do. Khoan xong spindle dung goc bat ky; thao: can goc thuan (<= 1 vong) ve DUNG goc do
-> luc giac cua mui khop lai lo ga. Khong doi hex_offset_deg giua nap va thao; mat goc (mat dien, servo OFF, ren truot) thi thao mui bang tay.

Chi kiem tren PC (IK, gioi han mem, z_min, khe ho giua than spindle va dinh ga tinh theo chuck_len_mm). KHONG kiem va cham mesh toan robot.
`execute()` chay danh sach buoc qua plc_job.Link + plc_link.spindle_link.Spindle (gia lap hoac that - that chi khi nguoi dung chu dong gate).
"""
from dataclasses import dataclass, field, replace

import numpy as np

from . import tool_rack, yaml_cfg
from .planner import Move
from .tool_change import ChangeCfg, SPINDLE_R, clear_height


@dataclass
class Step:
    kind: str                    # 'move' | 'wait' | 'spindle' | 'rack'
    label: str
    move: Move = None
    op: str = ''                 # spindle: 'run' | 'stop' | 'align' | 'turns' | 'tighten'
    args: dict = field(default_factory=dict)

    @property
    def T(self):
        return self.move.T if self.move is not None else 0.0


@dataclass
class Cycle:
    steps: list
    q_end: np.ndarray
    problems: list
    clearance_mm: float          # khe ho nho nhat giua day than spindle (cao hon dau kep chuck_len) va dinh ga doc cac duong thang
    z: dict                      # cac do cao thuc (mm): mat ga, cho, vi tri cho, ep, nang

    def moves(self):
        return [s.move for s in self.steps if s.move is not None]

    @property
    def T(self):
        return sum(s.T for s in self.steps)


def rack_cfg(y=None):
    """tool_rack.RackCfg (tu config.ini) ghi de bang config.yaml neu khai bao."""
    return tool_rack.load_cfg()                    # tool_rack.load_cfg da ap rack_* cua config.yaml


def standby_height(k, y):
    """Do cao W1 (diem cho) tren mieng lo k (0..3), mm: max(79,5; approach; lift; do nho cua mui lo do + 15). CONG THUC DUY NHAT:
    calib, Thay khoan, GUI deu goi ham nay. Mui con gan khi di ngang o do cao nay nen dau mui phai ra khoi lo (2026-12-26)."""
    return max(ChangeCfg.h_cho, y.approach_mm, y.lift_mm, clear_height(k))


def hole_points(k, rc=None, y=None):
    """-> dict diem THUC (mm) cua lo k (0..3): mouth (mat ga), cho (cao an toan), app (vi tri cho), press, lift, da cong hole_offset_mm."""
    y = y or yaml_cfg.load().tool_change
    rc = rc or rack_cfg(y)
    m = tool_rack.hole_mouths(rc)[k].copy()
    off = np.asarray(y.hole_offset_mm[k], float)
    m[:2] += off
    if y.mouth_z_mm is not None:
        m[2] = y.mouth_z_mm                                        # do cao mieng lo THAT (config.yaml), thay so cua mo hinh
    top = float(m[2])
    P = lambda dz: np.array([m[0], m[1], top + dz])
    return dict(mouth=m, top=top, standby=P(standby_height(k, y)), app=P(y.approach_mm), press=P(-y.press_mm), lift=P(y.lift_mm))


def chuck_clearance(rc, p, y):
    """Khe ho (mm) giua DAY THAN spindle (cao hon mui chuck_len_mm) va dinh ga (hop dung), khi than nam tren ga trong ban kinh SPINDLE_R.
    Dau kep chuck (nho hon lo) di vao lo nen khong tinh; +inf neu spindle o xa ga."""
    a = np.radians(rc.rot_deg)
    c = np.cos(a), np.sin(a)
    dd = np.asarray(p[:2], float) - np.array([rc.cx, rc.cy])
    u, v = dd[0] * c[0] + dd[1] * c[1], -dd[0] * c[1] + dd[1] * c[0]
    ex = np.maximum(np.abs(u) - tool_rack.RACK_SIZE[0] / 2, 0)
    ey = np.maximum(np.abs(v) - tool_rack.RACK_SIZE[1] / 2, 0)
    if float(np.hypot(ex, ey)) >= SPINDLE_R:
        return np.inf
    top = tool_rack.RACK_SIZE[2] if y.mouth_z_mm is None else y.mouth_z_mm
    return float(p[2] + y.chuck_len_mm - top)


def _clear_moves(planner, moves, rc, y):
    worst = np.inf
    for m in moves:
        if m.tr is None:
            continue
        for x in planner.tip_path(m.tr.q[::3]):
            worst = min(worst, chuck_clearance(rc, x, y))
    return worst


def tighten_step(y, k, pre=''):
    lo, hi = y.tighten_window(k)
    return Step('spindle', f'{pre}siet ren toi {y.tighten_torque_pct:g} % torque (cho phep {lo:g}..{hi:g} vong)', op='tighten', args=dict(k=k, rpm=y.rpm))


def is_thread(s):
    """Buoc lam mui doi cho (siet / nha ren)."""
    return s.kind == 'spindle' and s.op in ('turns', 'tighten')


def build_tool_cycle(planner, q0, k, mode='load', cfg=None, rc=None):
    """Quy trinh nap ('load') / thao ('unload') mui khoan o lo k (0..3 = G1..G4) tu goc khop q0 (rad). Khong nem loi: van de o Cycle.problems."""
    cfg = cfg or yaml_cfg.load()
    y, sp = cfg.tool_change, cfg.spindle
    rc = rc or rack_cfg(y)
    P = hole_points(k, rc, y)
    nm = f'G{k + 1}.{"nap" if mode == "load" else "thao"}'
    steps, problems, q = [], [], np.asarray(q0, float)
    n_load, extra, n_rel = y.thread(k)                              # nhu calib.nominal_steps: nap them phan le, thao can lai dung goc luc nap
    end_deg = (sp.hex_offset_deg + extra) % 360.0
    align_deg = None if mode == 'load' else end_deg
    rel_k = {} if mode == 'load' else dict(release_k=k)             # execute: thay goc / so vong danh nghia bang so luu luc siet torque

    def add_move(m):
        nonlocal q
        steps.append(Step('move', m.name, move=m))
        problems.extend(f'{m.name}: {p}' for p in m.problems)
        if m.tr is not None:
            q = m.tr.q[-1]

    def spin(op, label, **args):
        steps.append(Step('spindle', label, op=op, args=args))

    def wait(s, label):
        if s > 0:
            steps.append(Step('wait', label, move=Move(label, 'cho', wait=s)))

    try:
        add_move(planner.ptp(q, P['standby'], f'{nm}.1 PTP -> diem cho tren lo (cao {P["standby"][2] - P["top"]:.0f} mm)'))
        if P['app'][2] < P['standby'][2] - 1e-6:
            add_move(planner.line(q, P['app'], f'{nm}.2 xuong vi tri cho (tren mat ga {y.approach_mm:g} mm)'))
        if y.align_before_descent:
            spin('align', f'{nm}.3 can goc luc giac (bao dam spindle dung o boi so {sp.index_deg:g} do)', rpm=sp.align_rpm, offset_deg=align_deg, **rel_k)
        steps.append(Step('rack', f'{nm}.4 khoa lien dong cum ga (D520 = 1)', args=dict(on=True)))
        add_move(planner.line(q, P['press'], f'{nm}.5 ha xuong ep (duoi mat ga {y.press_mm:g} mm)'))
        wait(y.dwell_after_press_s, f'{nm}.5w cho lo xo on dinh')
        if mode == 'load':
            revs, fwd = n_load, (y.load_direction == 'forward')
        else:
            revs, fwd = n_rel, not (y.load_direction == 'forward')
        if mode == 'load' and y.by_torque:
            steps.append(tighten_step(y, k, f'{nm}.6 '))
        else:
            spin('turns', f'{nm}.6 xoay {revs:g} vong {"thuan" if fwd else "nguoc"} ({"siet" if mode == "load" else "nha"} ren)',
                 revs=revs, forward=fwd, rpm=y.rpm, offset_deg=align_deg, **(rel_k or dict(load_k=k)))
        wait(y.dwell_after_turn_s, f'{nm}.6w cho')
        if mode == 'load' and extra and not y.by_torque:
            spin('align', f'{nm}.6b xoay them {extra:g} do thuan (tong {revs + extra / 360:g} vong)', rpm=y.rpm, offset_deg=end_deg)
        add_move(planner.line(q, P['lift'], f'{nm}.7 nang len (tren mat ga {y.lift_mm:g} mm)'))
        steps.append(Step('rack', f'{nm}.8 nha khoa lien dong cum ga (D520 = 0)', args=dict(on=False)))
    except ValueError as e:
        problems.append(str(e))                                          # IK that bai: ngoai tam voi / gioi han mem
    mv = [s.move for s in steps if s.move is not None]
    clr = _clear_moves(planner, mv, rc, y)
    if clr < y.clearance_min_mm:
        problems.append(f'khe ho than spindle - dinh ga = {clr:.1f} mm < clearance_min_mm = {y.clearance_min_mm:g} '
                        f'(chuck_len_mm = {y.chuck_len_mm:g}, press_mm = {y.press_mm:g})')
    if y.press_mm > y.chuck_len_mm:
        problems.append(f'press_mm = {y.press_mm:g} > chuck_len_mm = {y.chuck_len_mm:g}: than spindle se cham dinh ga')
    z = dict(top=P['top'], standby=float(P['standby'][2]), app=float(P['app'][2]), press=float(P['press'][2]), lift=float(P['lift'][2]))
    return Cycle(steps, q, problems, clr, z)


def build_drill(planner, q0, holes, z_top, depth, diameter=None, cfg=None, slot=None):
    """Khoan cac lo [(x, y), ...] bang mui dang gan o ga `slot` (0..3 = G1..G4, BAT BUOC): quay spindle theo duong kinh (config.yaml),
    an dao theo feed_per_rev. z_top = mat phoi (cao do DAU MUI); planner dieu khien EEF = mat kep nen cong protrusion_mm cua mui
    (drill_materials.yaml). diameter None -> duong kinh cua mui o ga; khac duong kinh mui -> loi. -> (steps, q, problems)."""
    from . import vision_tool as vt
    if slot is None:
        raise ValueError('build_drill: can slot (ga cua mui dang gan) de biet chieu dai mui nho ra (protrusion_mm)')
    bit = vt.tool_bit(slot)
    if diameter is None:
        diameter = bit.diameter_mm
    elif abs(float(diameter) - bit.diameter_mm) > 1e-6:
        raise ValueError(f'build_drill: duong kinh {diameter:g} mm khac mui G{int(slot) + 1} ({bit.diameter_mm:g} mm, drill_materials.yaml)')
    z_eef = float(z_top) + bit.protrusion_mm
    cfg = cfg or yaml_cfg.load()
    rpm, feed = cfg.drill_params(diameter)
    pl0 = planner.plan
    if feed is not None:
        planner.plan = replace(pl0, feed=feed)
    steps, problems, q = [], [], np.asarray(q0, float)
    try:
        steps.append(Step('spindle', f'khoi dong spindle {rpm:g} v/ph (duong kinh {diameter:g} mm)', op='run', args=dict(rpm=rpm)))
        steps.append(Step('wait', 'cho spindle dat toc do', move=Move('cho spindle dat toc do', 'cho', wait=cfg.drilling.spin_up_s)))
        for i, (x, yy) in enumerate(holes, 1):
            moves, q = planner.hole(q, x, yy, z_eef, depth, i)                # z EEF = z mui + protrusion
            for m in moves:
                steps.append(Step('wait' if m.tr is None else 'move', m.name, move=m))
                problems.extend(f'{m.name}: {p}' for p in m.problems)
        steps.append(Step('spindle', 'dung spindle', op='stop'))
    except ValueError as e:
        problems.append(str(e))
    finally:
        planner.plan = pl0
    return steps, q, problems


def describe(steps):
    out = []
    for i, s in enumerate(steps, 1):
        if s.kind == 'move':
            info = s.move.info
            L = f' L={info["L"]:.1f} mm' if 'L' in info else ''
            out.append(f'{i:2d}. [robot] {s.label}  T={s.move.T:.2f}s{L}')
        elif s.kind == 'wait':
            out.append(f'{i:2d}. [cho]   {s.label}  {s.move.wait:g}s')
        elif s.kind == 'spindle':
            out.append(f'{i:2d}. [spindle {s.op}] {s.label}')
        else:
            out.append(f'{i:2d}. [PLC]   {s.label}')
    return '\n'.join(out)


def _offset(s, sp, log):
    """Goc can cua buoc: thao mui da siet theo torque -> goc luu luc siet; con lai -> goc danh nghia trong ke hoach."""
    k = s.args.get('release_k')
    a = None if k is None else sp.release_offset(k)
    if a is None:
        return s.args.get('offset_deg')
    if s.op == 'align':
        log(f'  goc luu luc siet G{k + 1}: {a:.1f} do')
    return a


def execute(steps, link, sp, log=print):
    """Chay tung buoc qua plc_job.Link `link` + plc_link.spindle_link.Spindle `sp` (cung 1 ket noi MC). Dung ngay neu 1 buoc loi.
    Gia dinh robot da home + da confirm_home (nguoi goi lo). Khong tu gate 'that': nguoi goi chiu trach nhiem."""
    cfg = sp.cfg
    if any(s.op == 'tighten' for s in steps):
        sp.need_tighten()                                            # PLC ban cu: dung TRUOC khi di chuyen
    for i, s in enumerate(steps, 1):
        link.check_cancel()
        log(f'[{i}/{len(steps)}] {s.label}')
        if s.kind == 'move':
            link.run_move(s.move.tr)
        elif s.kind == 'wait':
            link.wait(s.move.wait)
        elif s.kind == 'rack':
            sp.rack_mode(s.args['on'])
        elif s.op == 'run':
            sp.configure(pos_rpm=cfg.tool_change.rpm, run_rpm=s.args['rpm'])
            sp.wait_servo_on()
            sp.run(s.args['rpm'])
        elif s.op == 'stop':
            sp.stop()
        elif s.op == 'align':
            sp.configure(pos_rpm=s.args.get('rpm', cfg.spindle.align_rpm), offset_deg=_offset(s, sp, log))
            sp.wait_servo_on()
            sp.align()
        elif s.op == 'turns':
            rk, lk_ = s.args.get('release_k'), s.args.get('load_k')
            sp.configure(pos_rpm=s.args['rpm'], offset_deg=_offset(s, sp, log))
            sp.wait_servo_on()
            if lk_ is not None:
                sp.threads.clear()                                     # siet theo so vong: goc tinh tu config, bo goc torque cu
            sp.turns(s.args['revs'] if rk is None else sp.release_revs(rk, s.args['revs']), forward=s.args['forward'])
            if rk is not None:
                sp.threads.drop(rk)
        elif s.op == 'tighten':
            sp.configure(pos_rpm=s.args['rpm'])
            sp.wait_servo_on()
            sp.tighten(s.args['k'], log=log)
        else:
            raise ValueError(f'buoc la: {s}')
