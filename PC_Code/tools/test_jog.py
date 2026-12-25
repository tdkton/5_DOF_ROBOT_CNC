"""Kiem thu jog toa do (logic, khong GUI, khong PLC): chap nhan diem hop le, TU CHOI diem ngoai tam voi / duoi z_min / vuot goc jog.

    python tools\\test_jog.py
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot import config as rconfig, jog, planner as pl, yaml_cfg   # noqa: E402
from robot.kinematics import Robot                                  # noqa: E402

RES = []


def check(name, ok, detail=''):
    RES.append(bool(ok))
    print(('DAT  ' if ok else 'LOI  ') + name + (f': {detail}' if detail else ''))


def main():
    cfg = rconfig.load()
    planner = pl.Planner(cfg, Robot(cfg.params), override=0.25)
    # diem xuat phat hop le: mui dao o (150, 350, 200) gan giua vung lam viec
    q = tj_ik(planner, cfg, np.array([150.0, 350.0, 200.0]))
    pt = jog.read_point(planner, q)
    check('Doc diem = FK cua goc khop', np.allclose(pt['p'], planner.tip(q)) and np.allclose(pt['p'], [150, 350, 200], atol=0.5), jog.format_point(pt))
    for key in jog.DIRS:
        for step in yaml_cfg.load().jog.steps_mm:
            r = jog.plan_jog(planner, q, key, step)
            if key == '-Z' and step >= 50 and pt['p'][2] - 50 < cfg.z_min:
                continue
            if not r.ok:
                check(f'jog {key} {step} mm tu diem giua phai duoc chap nhan', False, r.reason)
    r = jog.plan_jog(planner, q, '+X', 20)
    check('jog +X 20 mm: chap nhan, dich dung, di thang', r.ok and np.allclose(r.p1 - r.p0, [20, 0, 0]) and r.move.info['straight'] < 0.5,
          f'lech thang {r.move.info["straight"]:.3f} mm' if r.ok else r.reason)
    check('Diem cuoi cua quy dao = diem dich', r.ok and np.allclose(planner.tip(r.q1), r.p1, atol=0.3))
    # z_min: ha xuong qua thap
    q_low = tj_ik(planner, cfg, np.array([150.0, 350.0, cfg.z_min + 10]))
    r = jog.plan_jog(planner, q_low, '-Z', 50)
    check('jog -Z 50 mm xuong duoi z_min bi TU CHOI, khong co Move', (not r.ok) and r.move is None and 'z' in r.reason.lower(), r.reason)
    # ngoai tam voi
    q_far = tj_ik(planner, cfg, np.array([150.0, 350.0, 200.0]))
    p = planner.tip(q_far)
    r = None
    for _ in range(200):
        r = jog.plan_jog(planner, q_far, '+Y', 50)
        if not r.ok:
            break
        q_far = r.q1
    check('Jog +Y lien tuc toi bien: bi TU CHOI truoc khi ra ngoai tam voi / gioi han mem', r is not None and not r.ok and r.move is None, r.reason[:140] if r else '')
    # goc jog
    r = jog.plan_jog(planner, q, '+X', 50, anchor=planner.tip(q) - np.array([180.0, 0, 0]))
    check('Vuot jog.max_total_offset_mm bi TU CHOI', not r.ok and 'max_total_offset' in r.reason, r.reason)
    r = jog.plan_jog(planner, q, '+X', 0.1)
    check('Buoc 0,1 mm ngoai pham vi bi tu choi', not r.ok)
    r = jog.plan_jog(planner, q, 'XX', 10)
    check('Huong la bi tu choi', not r.ok)
    n = sum(RES)
    print(f'\nKET LUAN: {n}/{len(RES)} dat')
    return 0 if n == len(RES) else 1


def tj_ik(planner, cfg, p):
    from robot import trajectory as tj
    q = tj.ik_solver(cfg, planner.robot, np.zeros(4))(np.asarray(p, float), pl.PITCH)
    assert q is not None, f'IK that bai tai {p}'
    return q


if __name__ == '__main__':
    sys.exit(main())
