"""Jog toa do (+X -X +Y -Y +Z -Z) theo DUONG THANG Descartes + doc diem hien tai. Chi la logic (khong co GUI, khong noi PLC).

    p0 = read_point(planner, q)                          # diem mui dao hien tai (mm, he the gioi) + goc khop
    r  = plan_jog(planner, q, '+X', 10.0, anchor=p0)     # r.ok False -> r.reason (khong co r.move: KHONG duoc nap / chay)

Mot lenh jog duoc CHAP NHAN chi khi ca duong thang (khong chi diem cuoi) qua het kiem tra cua planner:
IK co nghiem (trong tam voi), gioi han mem tung khop, q3 + q4, [reach_limit], z_min, lech duong thang <= straight_tol.
Them: tong do lech so voi diem goc `anchor` khong vuot jog.max_total_offset_mm (config.yaml).
Bi tu choi -> r.reason bang tieng Viet de GUI bao dong; khong tao Move nen khong the nap xuong PLC.
"""
from dataclasses import dataclass

import numpy as np

from . import yaml_cfg
from .planner import PITCH

DIRS = {'+X': (1, 0, 0), '-X': (-1, 0, 0), '+Y': (0, 1, 0), '-Y': (0, -1, 0), '+Z': (0, 0, 1), '-Z': (0, 0, -1)}


@dataclass
class JogPlan:
    ok: bool
    reason: str = ''
    move: object = None            # planner.Move (None neu bi tu choi)
    p0: np.ndarray = None
    p1: np.ndarray = None
    q1: np.ndarray = None


def read_point(planner, q):
    """-> dict(p = (x, y, z) mm he the gioi, q_deg = 4 goc khop do). Cung la diem moi buoc jog xuat phat."""
    q = np.asarray(q, float)
    return dict(p=np.asarray(planner.tip(q), float), q_deg=np.degrees(q))


def format_point(pt):
    x, y, z = pt['p']
    return f'X {x:8.2f}  Y {y:8.2f}  Z {z:8.2f} mm   (q1..q4 = {" ".join(f"{v:7.2f}" for v in pt["q_deg"])} do)'


def plan_jog(planner, q, key, step_mm, anchor=None, jog_cfg=None, name=None):
    """Lap 1 buoc jog theo duong thang. Khong nem loi: loi tra ve trong JogPlan.reason."""
    jc = jog_cfg or yaml_cfg.load().jog
    if key not in DIRS:
        return JogPlan(False, f'huong jog la: {key!r}')
    if not (0.2 <= step_mm <= 50.0 + 1e-9):
        return JogPlan(False, f'buoc {step_mm:g} mm ngoai 0,2..50 mm (0,02..5 cm)')
    q = np.asarray(q, float)
    p0 = np.asarray(planner.tip(q), float)
    p1 = p0 + step_mm * np.array(DIRS[key], float)
    if anchor is not None and jc.max_total_offset_mm and np.linalg.norm(p1 - np.asarray(anchor, float)) > jc.max_total_offset_mm + 1e-9:
        return JogPlan(False, f'diem dich cach goc jog {np.linalg.norm(p1 - np.asarray(anchor, float)):.0f} mm > '
                              f'jog.max_total_offset_mm = {jc.max_total_offset_mm:g} (dat lai goc jog neu muon di xa hon)', p0=p0, p1=p1)
    nm = name or f'JOG {key} {step_mm:g} mm'
    try:
        m = planner.line(q, p1, nm, pitch=PITCH)
    except Exception as e:                                           # noqa: BLE001  IK that bai / ngoai tam voi
        return JogPlan(False, f'diem dich ({p1[0]:.1f}, {p1[1]:.1f}, {p1[2]:.1f}) khong toi duoc: {e}', p0=p0, p1=p1)
    if m.problems:
        return JogPlan(False, 'vi pham: ' + ' | '.join(m.problems), p0=p0, p1=p1)
    return JogPlan(True, '', m, p0, p1, m.tr.q[-1])
