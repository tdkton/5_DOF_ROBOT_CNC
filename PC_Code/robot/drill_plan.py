"""Ke hoach khoan tu danh sach lo (he phoi) + tu the phoi do bang camera 2: doi toa do, nhom theo mui, sap thu tu, noi cac Move.

Dau vao: job (JSON, xem jobs/sample_plate.json) + tu the phoi (x, y, theta) + dao dang gan tren spindle luc bat dau.
Quy trinh (chi tinh toan tren PC, KHONG noi PLC):
  1. Doi (u, v) -> (x, y) the gioi theo tu the phoi (vision_work.holes_to_world).
  2. Moi lo -> mui khoan phu hop trong bo dao [drill_set] (khong co -> bo qua + ly do). Kiem IK + gioi han mem tai diem tren lo va day lo.
     Planner dieu khien EEF = mat kep ER11; mui nho ra protrusion_mm (drill_materials.yaml, theo ga) -> moi cao do EEF = cao do mui + protrusion
     (2026-12-24; truoc do truyen z_top tho -> mui that thap hon ke hoach 40..55 mm).
  3. NHOM theo mui (moi lan thay dao ~ 66 s trong mo phong, nen lam it lan nhat). Thu moi hoan vi nhom (<= 4! = 24), chon tong thoi gian nho nhat.
  4. Trong nhom: duong di ngan nhat tu diem hien tai bang gan nhat + 2-opt (duong ho, diem dau co dinh); chi phi = thoi gian PTP uoc luong
     theo khop (max_k |dq_k| / v_k + v_k / a_k), khong phai khoang cach Descartes.
  5. Dung Move: thay dao (tool_change.enter_hole nha dao cu, nap dao moi), chu ky khoan planner.hole cho tung lo, ve home.
  6. (tuy chon) Kiem va cham (robot/collision.py): lo nao co va cham thi bo qua + bao.
Giai han: thoi gian uoc luong chi dung de CHON thu tu; thoi gian that la cua PLC gia lap. Chua kiem tren may.
"""
import itertools
import json
import os
import traceback
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .config import N_SLOT
from . import tool_change as tc
from . import tool_rack
from . import trajectory as tj
from . import vision_tool as vt
from . import vision_work as vw
from .planner import Move, PITCH

CHANGE_COST_S = 35.0            # s, uoc luong cho MOT lan enter_hole (nha hoac nap) khi chon thu tu nhom
JOBS_DIR = Path(__file__).resolve().parents[1] / 'jobs'


@dataclass
class Hole:
    idx: int
    u: float
    v: float
    d: float
    depth: float
    tool: int = -1
    xy: tuple = (0.0, 0.0)
    prot: float = 0.0           # mm, mui cua ga `tool` nho ra khoi mat kep (drill_materials.yaml)


@dataclass
class Job:
    name: str
    holes: list
    note: str = ''


@dataclass
class Plan:
    moves: list
    order: list                                  # [(chi so lo, ten)] theo thu tu khoan thuc te
    events: list                                 # diem dung camera 1: dict(stage, k, move_idx, held, occ, e_held, e_occ)
    skipped: list                                # [(ten, ly do)]
    tool_changes: int
    T: float
    groups: list                                 # [(chi so mui, [chi so lo])]
    hits: dict = field(default_factory=dict)     # {ten move: [Hit]} neu co kiem va cham
    est_s: float = 0.0                           # thoi gian uoc luong (mo hinh chon thu tu) cua phan di chuyen + thay dao
    naive_s: float = 0.0                         # cung mo hinh, neu khoan theo thu tu trong file (khong nhom, khong toi uu)
    notes: list = field(default_factory=list)


def load_job(path):
    p = Path(path)
    if not p.exists() and (JOBS_DIR / p.name).exists():
        p = JOBS_DIR / p.name
    raw = json.loads(p.read_text(encoding='utf-8'))
    holes = [Hole(i + 1, float(h['u']), float(h['v']), float(h['d']), float(h.get('depth', 8.0))) for i, h in enumerate(raw['holes'])]
    return Job(raw.get('name', p.stem), holes, raw.get('note', ''))


def tool_index(d, diameters, tol=0.05):
    i = int(np.argmin(np.abs(np.asarray(diameters) - d)))
    return i if abs(diameters[i] - d) <= tol else -1


# ------------------------------------------------------------------ chi phi + sap thu tu ----
class _Cost:
    def __init__(self):
        lim = tj.load_limits()
        self.v, self.a = np.asarray(lim.v, float), np.asarray(lim.a, float)

    def t(self, qa, qb):
        d = np.abs(np.asarray(qb) - np.asarray(qa))
        return float(np.max(np.where(d > 1e-9, d / self.v + self.v / self.a, 0.0)))


def _path_cost(cost, qs, start_q, order):
    t, prev = 0.0, start_q
    for i in order:
        t += cost.t(prev, qs[i])
        prev = qs[i]
    return t


def order_group(cost, qs, ids, start_q):
    """Duong ho ngan nhat qua cac lo `ids` (chi so vao qs) bat dau tu start_q: gan nhat + 2-opt. -> (thu tu, chi phi, q cuoi)."""
    rest, order, prev = list(ids), [], start_q
    while rest:
        j = min(rest, key=lambda i: cost.t(prev, qs[i]))
        order.append(j)
        rest.remove(j)
        prev = qs[j]
    best = _path_cost(cost, qs, start_q, order)
    improved = len(order) > 2
    while improved:
        improved = False
        for i in range(len(order) - 1):
            for j in range(i + 1, len(order)):
                cand = order[:i] + order[i:j + 1][::-1] + order[j + 1:]
                c = _path_cost(cost, qs, start_q, cand)
                if c < best - 1e-9:
                    order, best, improved = cand, c, True
    return order, best, (qs[order[-1]] if order else start_q)


def choose_group_order(cost, qs, groups, held0, start_q):
    """groups: {tool: [ids]}. Thu moi hoan vi -> (tong chi phi, thu tu mui)."""
    best = None
    for perm in itertools.permutations(groups.keys()):
        t, q, held = 0.0, start_q, held0
        for tool in perm:
            if tool != held:
                t += CHANGE_COST_S * (2 if held >= 0 else 1)
                held = tool
            _, c, q = order_group(cost, qs, groups[tool], q)
            t += c
        if best is None or t < best[0]:
            best = (t, perm)
    return best


# ------------------------------------------------------------------ ke hoach ----
def plan_job(job, pose, planner, held0=-1, collision=None, diameters=None, rc=None, cc=None, line_change=False):
    """pose: WorkResult hoac doi tuong co .x .y .theta_deg. -> Plan. Khong nem loi cho tung lo: ly do ghi vao plan.skipped."""
    cfg, robot, pl = planner.cfg, planner.robot, planner.plan
    diameters = tuple(diameters or vt.load_diameters())
    rc, cc = rc or tool_rack.load_cfg(), cc or tc.ChangeCfg()
    wc_ztop = _z_top()
    prot = tool_protrusions(diameters)
    xy = vw.holes_to_world(np.array([[h.u, h.v] for h in job.holes]), pose)
    skipped, ok = [], []
    for h, p in zip(job.holes, xy):
        h.xy = (float(p[0]), float(p[1]))
        h.tool = tool_index(h.d, diameters)
        name = f'Lỗ {h.idx} ({h.u:g}, {h.v:g}) Ø{h.d:g}'
        if h.tool < 0:
            skipped.append((name, f'đường kính {h.d:g} mm không có trong bộ mũi khoan {diameters}'))
            continue
        h.prot = prot[h.tool]
        ik = tj.ik_solver(cfg, robot, np.zeros(4))
        q_safe = ik(np.array([h.xy[0], h.xy[1], wc_ztop + h.prot + pl.h_safe]), PITCH)
        q_bot = ik(np.array([h.xy[0], h.xy[1], wc_ztop + h.prot - h.depth]), PITCH)
        if q_safe is None or q_bot is None:
            skipped.append((name, f'IK thất bại tại ({h.xy[0]:.1f}, {h.xy[1]:.1f}) ({"trên lỗ" if q_safe is None else "đáy lỗ"}): ngoài tầm với / giới hạn mềm'))
            continue
        h.q_safe = np.asarray(q_safe, float)
        ok.append(h)
    qs = {h.idx: h.q_safe for h in ok}
    groups = {}
    for h in ok:
        groups.setdefault(h.tool, []).append(h.idx)
    cost = _Cost()
    start_q = np.zeros(4)
    est, perm = choose_group_order(cost, qs, groups, held0, start_q) if groups else (0.0, ())
    by_idx = {h.idx: h for h in ok}

    moves, events, order, tchanges = [], [], [], 0
    q = start_q.copy()
    held, occ = held0, set(range(N_SLOT)) - ({held0} if held0 >= 0 else set())
    e_held, e_occ = held, set(occ)
    hits = {}

    def add(ms):
        nonlocal q
        for m in ms:
            moves.append(m)
            if m.tr is not None:
                q = m.tr.q[-1]

    def event(stage, k, idx):
        events.append(dict(stage=stage, k=k, move_idx=idx, held=held, occ=set(occ), e_held=e_held, e_occ=set(e_occ)))

    def change_to(tool):
        nonlocal held, occ, e_held, e_occ, tchanges
        if held == tool:
            return
        if held >= 0:                                            # nha dao cu vao lo cua no
            ms, _ = tc.enter_hole(planner, q, held, rc, cc, name=f'Nhả G{held + 1}', line=line_change)
            _check_moves(ms)
            add(ms)
            event('pre_release', held, len(moves) - len(ms))
            occ = occ | {held}
            e_held, e_occ = -1, e_occ | {held}
            held_old = held
            held = -1
            event('post_release', held_old, len(moves) - 1)
        ms, _ = tc.enter_hole(planner, q, tool, rc, cc, name=f'Nạp G{tool + 1}', line=line_change)
        _check_moves(ms)
        add(ms)
        event('pre_load', tool, len(moves) - len(ms))
        occ = occ - {tool}
        held = tool
        e_held, e_occ = tool, e_occ - {tool}
        event('post_load', tool, len(moves) - 1)
        tchanges += 1

    def _check_moves(ms, hole_xy=None, bit_d=3.0, protrusion=0.0):
        """protrusion = mui dang gan nho ra khoi mat kep (mm); 0 = khong mo hinh thanh khoan (buoc thay dao: chua co mien kiem lo ga)."""
        if collision is None:
            return []
        out = []
        collision.mesh_lift = 0.0                                # EEF = mat kep = cuoi mesh spindle (d_tool): khong nang mesh
        for m in ms:
            hs = collision.check_move(m, hole_xy=hole_xy, bit_d=bit_d, protrusion=protrusion)
            if hs:
                hits[m.name] = hs
                out += hs
        return out

    try:
        for tool in perm:
            ids, _, _ = order_group(cost, qs, groups[tool], q)
            change_to(tool)
            for i in ids:
                h = by_idx[i]
                name = f'Lỗ {h.idx} ({h.u:g}, {h.v:g}) Ø{h.d:g}'
                try:
                    ms, q_end = planner.hole(q, h.xy[0], h.xy[1], wc_ztop + h.prot, h.depth, idx=h.idx)   # z EEF = z mui + protrusion
                except Exception as e:                           # noqa: BLE001  (IK that bai, ...)
                    skipped.append((name, f'{type(e).__name__}: {e}'))
                    continue
                bad = [f'{m.name}: {", ".join(m.problems)}' for m in ms if m.problems]
                if bad:
                    skipped.append((name, '; '.join(bad)))
                    continue
                hh = _check_moves(ms, hole_xy=h.xy, bit_d=h.d, protrusion=h.prot)
                if hh:
                    for m in ms:
                        hits.pop(m.name, None)
                    skipped.append((name, f'va chạm: {hh[0].part} ↔ {hh[0].obstacle} khe hở {hh[0].clearance:.1f} mm ({hh[0].move})'))
                    continue
                add(ms)
                order.append((h.idx, name))
        if moves:
            m = planner.ptp_q(q, np.zeros(4), 'Về home', vibration=False)
            moves.append(m)
            _check_moves([m], protrusion=prot[held] if held >= 0 else 0.0)
    except Exception as e:                                       # noqa: BLE001  (thay dao that bai: dung ke hoach, bao ro)
        skipped.append(('Thay dao', f'{type(e).__name__}: {e}'))
        if os.environ.get('DRILL_DEBUG'):
            traceback.print_exc()
    T = float(sum(m.T for m in moves))
    return Plan(moves, order, events, skipped, tchanges, T, [(t, groups[t]) for t in perm], hits, est_s=est,
                naive_s=naive_cost(job, pose, planner, held0, diameters))


def _z_top():
    from . import work_area as wa
    return wa.load_cfg().fixture_h


def tool_protrusions(diameters=None):
    """-> tuple protrusion_mm (G1..G3) tu drill_materials.yaml; loi neu duong kinh lech [drill_set] / `diameters`."""
    out = tuple(vt.tool_bit(k).protrusion_mm for k in range(N_SLOT))
    if diameters is not None:
        for k in range(N_SLOT):
            if abs(vt.tool_bit(k).diameter_mm - float(diameters[k])) > 1e-6:
                raise ValueError(f'G{k + 1}: bo mui khoan {tuple(diameters)} lech drill_materials.yaml ({vt.tool_bit(k).diameter_mm:g} mm)')
    return out


def naive_cost(job, pose, planner, held0=-1, diameters=None):
    """So sanh: thoi gian uoc luong neu khoan theo thu tu cua file (khong nhom, khong toi uu), de bao cao muc tiet kiem."""
    diameters = tuple(diameters or vt.load_diameters())
    cost = _Cost()
    cfg, robot, pl = planner.cfg, planner.robot, planner.plan
    xy = vw.holes_to_world(np.array([[h.u, h.v] for h in job.holes]), pose)
    z = _z_top()
    prot = tool_protrusions()
    ik = tj.ik_solver(cfg, robot, np.zeros(4))
    t, q, held = 0.0, np.zeros(4), held0
    for h, p in zip(job.holes, xy):
        tool = tool_index(h.d, diameters)
        if tool < 0:
            continue
        qq = ik(np.array([p[0], p[1], z + prot[tool] + pl.h_safe]), PITCH)
        if tool < 0 or qq is None:
            continue
        if tool != held:
            t += CHANGE_COST_S * (2 if held >= 0 else 1)
            held = tool
        t += cost.t(q, qq)
        q = qq
    return t
