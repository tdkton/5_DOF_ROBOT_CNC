"""Quy dao toi tung lo thay dao (G1..G3) cua cum ga dao, ghep noi tiep duoc voi cac chuyen dong khac.

Moi lo co 2 diem tren cung 1 duong thang dung (X, Y cua mieng lo, xem tool_rack.py):
    cho (standby) : z_cho  = z mat ga + h_cho   -> DIEM NOI chung moi chuyen dong ra / vao ga
    cam  (insert) : z_cam  = z mat ga + gap     -> mui (dau spindle trong mo hinh) dung o day de lap / thao dao
Mot lan vao lo = PTP -> cho, thang xuong cam, (cho dwell), thang len cho. Ket thuc luon o diem cho,
nen chuyen dong tiep theo (PTP sang lo khac, ve home, khoan ...) bat dau tu mot tu the da biet va an toan.

Mui dao luon chi xuong (PITCH = -90 do). Chi kiem tren PC (IK, gioi han mem, z_min, bao spindle quanh ga);
KHONG kiem va cham mesh toan robot - xem docs/ga_dao.md. Khong noi PLC.
"""
from dataclasses import dataclass

import numpy as np

from . import tool_rack
from .config import N_SLOT
from .planner import Move

LIFT_MARGIN = 15.0          # mm, dau mui phai cao hon mieng lo ga it nhat chung nay truoc khi di ngang
SPINDLE_R = 32.5            # mm, ban kinh spindle HTNC (D65) trong mo hinh CAD (spindle that BS52 nho hon)


@dataclass
class ChangeCfg:
    h_cho: float = 79.5     # mm tren mat ga: do cao cho TOI THIEU (mui dai hon thi cao them, clear_height). 2026-12-14: 79,5 (cu 40) de diem cho o z = 200 mm (mieng lo 120,5)
    gap: float = 20.0       # mm tren mat ga: do cao mui khi lap / thao dao (GIA DINH, phai do lai tren may that)
    dwell: float = 0.0      # s dung o do cao cam (cho tay / co cau kep dao); 0 = khong dung


def clear_height(k):
    """EEF (mat kep) phai cao hon mieng lo chung nay (mm) de mui cua lo k (0..3) ra han khoi lo: do nho + LIFT_MARGIN."""
    from . import vision_tool
    return vision_tool.tool_bit(k).protrusion_mm + LIFT_MARGIN


def standby_insert(rc, cc):
    """-> (cho (N_SLOT,3), cam (N_SLOT,3)) toa do THUC mm."""
    m = tool_rack.hole_mouths(rc)
    top = m[:, 2]
    cho, cam = m.copy(), m.copy()
    cho[:, 2] = top + np.array([max(cc.h_cho, clear_height(k)) for k in range(N_SLOT)])     # mui dai: cho cao hon (2026-12-26)
    cam[:, 2] = top + cc.gap
    return cho, cam


def rack_clearance(rc, p, cc):
    """Khoang hep (mm) giua day spindle (hinh tru dung ban kinh SPINDLE_R, day tai z mui) va khoi ga (hop dung).
    < 0: spindle chui vao ga. Chi tinh khi mui o duoi dinh ga + h_cho; tra +inf neu o xa ngoai ga."""
    a = np.radians(rc.rot_deg)
    c = np.cos(a), np.sin(a)
    d = np.asarray(p[:2], float) - np.array([rc.cx, rc.cy])
    u, v = d[0] * c[0] + d[1] * c[1], -d[0] * c[1] + d[1] * c[0]           # toa do trong he cum ga
    ex, ey = np.maximum(np.abs(u) - tool_rack.RACK_SIZE[0] / 2, 0), np.maximum(np.abs(v) - tool_rack.RACK_SIZE[1] / 2, 0)
    horiz = float(np.hypot(ex, ey))                                          # khoang ngang tu tam mui toi hop
    top = tool_rack.RACK_SIZE[2]
    return p[2] - top if horiz < SPINDLE_R else np.inf


def enter_hole(planner, q0, k, rc=None, cc=None, name=None, line=False):
    """Chuyen dong vao lo k (0..2 = G1..G3) tu goc khop q0 (rad): toi diem cho, thang xuong cam, dwell, thang len cho.
    line=False: toi diem cho bang PTP (nhanh); line=True: bang DUONG THANG Descartes (mui di thang, cham hon ~2 lan).
    -> (moves, q_cuoi). Khong nem loi: van de nam trong move.problems."""
    rc, cc = rc or tool_rack.load_cfg(), cc or ChangeCfg()
    cho, cam = standby_insert(rc, cc)
    nm = name or f'G{k + 1}'
    moves, q = [], np.asarray(q0, float)

    def add(m):
        nonlocal q
        moves.append(m)
        if m.tr is not None:
            q = m.tr.q[-1]
    if line:
        add(planner.line(q, cho[k], f'{nm}.1 Thang -> cho'))
    else:
        add(planner.ptp(q, cho[k], f'{nm}.1 PTP -> cho'))
    add(planner.line(q, cam[k], f'{nm}.2 xuong cam'))
    if cc.dwell > 0:
        moves.append(Move(f'{nm}.2w dung {cc.dwell:g} s', 'cho', wait=cc.dwell))
    add(planner.line(q, cho[k], f'{nm}.3 len cho'))
    return moves, q


def path_clearance(planner, moves, rc, cc):
    """Khoang hep nho nhat (mm) giua spindle va ga doc cac moves (mau moi 4 diem), kem ten move xau nhat."""
    worst, who = np.inf, ''
    for m in moves:
        if m.tr is None:
            continue
        p = planner.tip_path(m.tr.q[::4])
        c = min(rack_clearance(rc, x, cc) for x in p)
        if c < worst:
            worst, who = c, m.name
    return worst, who
