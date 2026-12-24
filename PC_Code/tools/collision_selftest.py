"""Tu kiem robot/collision.py (GIA LAP, khong noi PLC). Chay: .venv\\Scripts\\python.exe tools\\collision_selftest.py (cwd = PC_Code).
In PASS / FAIL tung ca, kem so lieu khe ho. Chi in ASCII.
"""
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from robot import camera_check as cck            # noqa: E402
from robot import config as robot_config         # noqa: E402
from robot import tool_change, tool_rack, work_area   # noqa: E402
from robot.collision import CollisionWorld, format_hits   # noqa: E402
from robot.kinematics import Robot               # noqa: E402
from robot.planner import Move, Planner          # noqa: E402
from robot import vision_tool                    # noqa: E402

RESULTS = []


def report(case, ok, msg):
    RESULTS.append((case, ok))
    print(f'[{"PASS" if ok else "FAIL"}] {case}: {msg}')


def worst(hits_dict, pred=lambda h: True):
    hs = [h for v in hits_dict.values() for h in v if pred(h)]
    return min(hs, key=lambda h: h.clearance) if hs else None


def fmt(h):
    return 'none' if h is None else f'{h.move} t={h.t:.2f}s {h.part}/{h.obstacle} {h.clearance:.1f} mm'


def main():
    cfg = robot_config.load()
    robot = Robot(cfg.params)
    pl = Planner(cfg, robot, override=1.0)
    wc = work_area.load_cfg()
    zt = wc.fixture_h
    q_home = np.zeros(4)
    # 2026-12-24: Planner.tip = EEF = mat kep ER11; mui nho ra PROT mm (drill_materials.yaml) -> z EEF = z mui + PROT
    PROT = vision_tool.tool_bit(2).protrusion_mm      # mui G3
    zE = zt + PROT
    print(f'thanh khoan mo hinh: d = 3 mm, nho ra khoi mat kep PROT = {PROT:g} mm (G3)')

    t0 = time.perf_counter()
    parts = cck.robot_parts(robot, cfg, 1500)
    t_parts = time.perf_counter() - t0
    cw = CollisionWorld(robot, cfg, wc=wc, parts=parts, margin=3.0)
    print(f'robot_parts: {len(parts)} part ({", ".join(p[0] for p in parts)}), {t_parts:.1f} s')
    print(f'vat can: {len(cw.names)} hop; camera: {len(cw.cams)}; work_area shape={wc.shape} fixture_h={zt:g}; y_sign={cfg.y_sign:g}')
    print(f'khe ho tai home: {cw.min_clearance([Move("home", "x", SimpleNamespace(t=np.zeros(1), q=q_home[None, :]))])}')

    # ---- (a) khoan 1 lo tai (0, 420) sau 8 mm, phoi 150 x 100 x 50 ----
    HX, HY = 0.0, 420.0
    cw.set_workpiece(HX, HY, 0.0, 150.0, 100.0, 50.0, zt)
    moves_a, q_a = pl.hole(q_home, HX, HY, zE, 8.0, 1)
    holes_a = {m.name: (HX, HY) for m in moves_a}
    res_a = cw.check_moves(moves_a, holes_a, bit_d=3.0, protrusion=PROT)
    bit_hits = worst(res_a, lambda h: h.part == 'bit')
    report('a1 thanh khoan vao phoi tai lo (mien kiem)', bit_hits is None, f'hit cua bit: {fmt(bit_hits)}')
    wm = worst(res_a)
    report('a2 toan bo (mesh + bit) khong Hit', not res_a,
           f'{sum(len(v) for v in res_a.values())} Hit trong {len(res_a)}/{len(moves_a)} move; xau nhat: {fmt(wm)}')
    if res_a:
        print('    chi tiet a2:\n    ' + format_hits(res_a).replace('\n', '\n    '))
        print('    (mesh robot ket thuc tai Planner.tip = mat kep; mui nho PROT mm duoi do: day lo 8 mm -> mat kep cach mat phoi PROT - 8 mm)')
    # khe ho mesh tai buoc ha tiep can va xy lon nhat cua diem bit khi an dao
    m_app = [m for m in moves_a if m.tr is not None and 'tiep can' in m.name]
    if m_app:
        print(f'    min_clearance buoc tiep can ({m_app[0].name}): {cw.min_clearance(m_app, holes_a, protrusion=PROT)}')
    dev = 0.0
    from robot.collision import bit_points
    bl = bit_points(3.0, PROT)
    for m in moves_a:
        if m.tr is None:
            continue
        for q in m.tr.q[::5]:
            T = robot.frames(cfg.joint_to_dh(q))[-1]
            W = (bl @ T[:3, :3].T + T[:3, 3]) * np.array([1.0, cfg.y_sign, 1.0])
            low = W[:, 2] < zt + cw.margin + 1.0
            if low.any():
                dev = max(dev, float(np.hypot(W[low, 0] - HX, W[low, 1] - HY).max()))
    print(f'    xy lon nhat cua diem bit (d = 3) duoi z_top + margin + 1 so voi tam lo: {dev:.2f} mm (mien kiem < 2.0 mm)')
    cw.clear_workpiece()

    # ---- (b) PTP toi diem tren cot camera ----
    cam_hit = None
    tried = []
    # mui thang dung chi toi r ~ 490 mm; x = 600 chi toi duoc khi nghieng mui (pitch -60 do, da do bang IK)
    for p, pit in (([600.0, 0.0, 150.0], -90.0), ([600.0, 0.0, 150.0], -60.0), ([590.0, 0.0, 200.0], -60.0), ([480.0, 0.0, 150.0], -90.0)):
        try:
            mv = pl.ptp(q_home, p, f'B PTP -> {p} pitch {pit:g}', pitch=np.radians(pit))
        except ValueError as e:
            tried.append(f'{p} pitch {pit:g}: IK loi')
            mv = None
        if mv is None:
            # thu IK truc tiep (khong qua gioi han mem) va chen Move gia lap
            pc = cfg.from_world(np.array(p))
            for front in (True, False):
                for elbow in (-1, 1):
                    qd = robot.ik(pc, np.radians(pit), front, elbow)
                    if qd is not None:
                        q1 = cfg.dh_to_joint(qd)
                        s = np.linspace(0, 1, 101)[:, None]
                        mv = Move(f'B gia lap -> {p}', 'gia lap', SimpleNamespace(t=s[:, 0] * 2.0, q=q_home + s * (q1 - q_home)))
                        break
                if mv is not None:
                    break
        if mv is None:
            tried.append(f'{p}: IK truc tiep loi')
            continue
        tip_end = pl.tip(mv.tr.q[-1])
        res_b = cw.check_moves([mv])
        cam_hit = worst(res_b, lambda h: h.obstacle.startswith('cam'))
        print(f'    (b) {mv.name}: tip cuoi = {np.round(tip_end, 1)}; problems planner: {mv.problems}; '
              f'min_clearance {cw.min_clearance([mv])}')
        if cam_hit is not None:
            break
    report('b PTP vao cot camera -> Hit voi camera', cam_hit is not None and cam_hit.clearance < cw.margin,
           f'{fmt(cam_hit)}' + (f'; da thu: {tried}' if tried else ''))

    # ---- (c) ha mui xuong z_top - 5 cach lo 40 mm ----
    cw.set_workpiece(HX, HY, 0.0, 150.0, 100.0, 50.0, zt)
    PX, PY = HX + 40.0, HY
    try:
        m1 = pl.ptp(q_home, [PX, PY, zE + 30.0], 'C PTP tren diem lech')
        m2 = pl.line(m1.tr.q[-1], [PX, PY, zE - 5.0], 'C Ha xuong z_top-5')
        res_c = cw.check_moves([m1, m2], {m1.name: (HX, HY), m2.name: (HX, HY)}, protrusion=PROT)
        bh = worst(res_c, lambda h: h.part == 'bit' and h.obstacle in ('workpiece', 'fixture'))
        report('c bit ngoai truc lo -> Hit bit / gia-phoi', bh is not None, f'bit: {fmt(bh)}; xau nhat chung: {fmt(worst(res_c))}')
    except ValueError as e:
        report('c bit ngoai truc lo -> Hit bit / gia-phoi', False, f'IK loi: {e}')
    cw.clear_workpiece()

    # ---- (d) vao ga dao G2 ----
    try:
        moves_d, q_d = tool_change.enter_hole(pl, q_home, 1)
        res_d = cw.check_moves(moves_d)
        mc = cw.min_clearance(moves_d)
        report('d enter_hole G2 khong nem loi', True,
               f'{len(moves_d)} move, Hit: {sum(len(v) for v in res_d.values())}; khe ho nho nhat {mc[0]:.1f} mm ({mc[1]} / {mc[2]} / {mc[3]}, t={mc[4]:.2f}s)')
        if res_d:
            print('    chi tiet d:\n    ' + format_hits(res_d).replace('\n', '\n    '))
    except Exception as e:                                   # noqa: BLE001
        report('d enter_hole G2 khong nem loi', False, f'{type(e).__name__}: {e}')

    # ---- (e) thoi gian ~40 move ----
    cw.set_workpiece(HX, HY, 0.0, 150.0, 100.0, 50.0, zt)
    moves_e, holes_e, q = [], {}, q_home
    for i, (x, y) in enumerate([(0.0, 420.0), (40.0, 400.0), (-40.0, 400.0), (60.0, 450.0)], 1):
        try:
            ms, q = pl.hole(q, x, y, zE, 8.0, i)
        except ValueError as e:
            print(f'    (e) bo lo {(x, y)}: {e}')
            continue
        moves_e += ms
        holes_e.update({m.name: (x, y) for m in ms})
    moves_e.append(pl.ptp_q(q, q_home, 'V ve home', vibration=False))
    n_samp = sum(len(m.tr.t) for m in moves_e if m.tr is not None)
    t0 = time.perf_counter()
    res_e = cw.check_moves(moves_e, holes_e, protrusion=PROT)
    dt = time.perf_counter() - t0
    t0 = time.perf_counter()
    mc = cw.min_clearance(moves_e, holes_e, protrusion=PROT)
    dt2 = time.perf_counter() - t0
    report('e check_moves < 60 s', dt < 60.0,
           f'{len(moves_e)} move, {n_samp} mau quy dao (step 10), check_moves {dt:.1f} s, min_clearance {dt2:.1f} s, '
           f'{len(res_e)} move co Hit; min = {mc[0]:.1f} mm ({mc[1]} / {mc[2]} / {mc[3]}); robot_parts rieng {t_parts:.1f} s')

    n_ok = sum(ok for _, ok in RESULTS)
    print(f'\nTong: {n_ok}/{len(RESULTS)} PASS')


if __name__ == '__main__':
    main()
