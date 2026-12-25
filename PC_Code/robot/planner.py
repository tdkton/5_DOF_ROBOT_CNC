"""Ke hoach chuyen dong tren PC: profile BAC 7 (da chot), chong rung T >= N / f_min, kiem tra duong di, chu ky khoan.

Hoan thien cac muc "cap bo sung" cua docs/QUY_HOACH_QUY_DAO_PC_PLC.md (C3, C4 buoc 3 va 4):
  * profile mac dinh lay tu config.ini [planning] (septic = bac 7); doan an dao dung profile rieng;
  * T_rob = N(A_tol / D) / f_min chon tu quang duong mui dao D (khong con nam rieng trong tools/);
  * toc do mui dao khi PTP bi gioi han ([planning] ptp_tool_v_mm_s): vuot thi gian thoi gian k (v/k);
  * kiem tra TAI MOI MAU: gioi han mem + q3 + q4, mui dao khong duoi z_min (hoac FloorCheck neu dua vao);
  * chu ky khoan 1 lo (PTP -> ha xuong -> an dao tung nhat -> thoat phoi -> rut len).

    python -m robot.planner --hole 150,350 --hole=-200,340 --override 0.2     (chay trong PC_Code)
"""
import argparse
import sys
from configparser import ConfigParser
from dataclasses import dataclass, field, replace

import numpy as np

from . import config as robot_config
from . import yaml_cfg
from . import trajectory as tj
from .kinematics import Robot, wrap

PITCH = np.radians(-90.0)                      # dao chi xuong


# ------------------------------------------------------------- chong rung (bac 7) ----
def _envelope(c=(0, 0, 0, 0, 35, -84, 70, -20)):
    """R(fT): duong bao tren cua rung du / quang duong mui dao cua profile da thuc (A5)."""
    tau = np.linspace(0, 1, 8001)
    s2 = np.polynomial.Polynomial(c).deriv(2)(tau)
    fT = np.linspace(0.3, 60, 3000)
    R = np.array([abs(np.trapezoid(s2 * np.exp(-2j * np.pi * x * tau), tau)) / (2 * np.pi * x) for x in fT])
    return fT, np.maximum.accumulate(R[::-1])[::-1]


FT, ENV = _envelope()


def n_robust(ratio):
    """f_min * T nho nhat de rung du <= ratio * D voi moi tan so f >= f_min."""
    ok = ENV <= ratio
    return float(FT[np.argmax(ok)]) if ok.any() else float(FT[-1])


def seg_dist(P, a, b):
    """Khoang cach tung diem P (n,3) toi DOAN a-b."""
    ab = b - a
    t = np.clip(((P - a) @ ab) / (ab @ ab), 0.0, 1.0)
    return np.linalg.norm(P - (a + t[:, None] * ab), axis=1)


def sync_error(tr, q0, q1):
    """PTP noi suy khop: moi khop phai di CUNG ti le s(t) = (q - q0) / (q1 - q0). Tra ve lech lon nhat giua cac khop (0..1)."""
    dq = np.asarray(q1) - np.asarray(q0)
    m = np.abs(dq) > 1e-9
    if m.sum() < 2:
        return 0.0
    prog = (tr.q[:, m] - np.asarray(q0)[m]) / dq[m]
    return float(np.abs(prog - prog.mean(axis=1, keepdims=True)).max())


# ------------------------------------------------------------------------ cau hinh ----
@dataclass
class PlanCfg:
    profile: str
    feed_profile: str
    f_min: float
    a_tol: float
    ptp_tool_v: float
    h_safe: float
    h_app: float
    peck: float
    feed: float
    feed_a: float
    feed_j: float
    settle: float
    straight_tol: float = 0.5          # mm, lech toi da cua mui dao so voi duong thang ly tuong


def load_plan(path=robot_config.CONFIG_FILE):
    cp = ConfigParser(inline_comment_prefixes=(';',))
    cp.read(path, encoding='utf-8')
    s = cp['planning']
    pc = PlanCfg(profile=s.get('profile', 'septic').strip(), feed_profile=s.get('feed_profile', 'scurve').strip(),
                   f_min=s.getfloat('f_min_hz'), a_tol=s.getfloat('a_tol_mm'), ptp_tool_v=s.getfloat('ptp_tool_v_mm_s'),
                   h_safe=s.getfloat('h_safe_mm'), h_app=s.getfloat('h_app_mm'), peck=s.getfloat('peck_mm'),
                   feed=s.getfloat('feed_mm_s'), feed_a=s.getfloat('feed_a_mm_s2'), feed_j=s.getfloat('feed_j_mm_s3'),
                   settle=s.getfloat('settle_s'), straight_tol=s.getfloat('straight_tol_mm', fallback=0.5))
    return yaml_cfg.overlay_plan(pc) if path == robot_config.CONFIG_FILE else pc      # config.yaml [trajectory] (tuy chon, null = giu ini)


@dataclass
class Move:
    name: str
    kind: str                       # ten profile, hoac 'cho' (cho tat rung)
    tr: tj.Trajectory = None        # None voi 'cho'
    wait: float = 0.0               # s (chi 'cho')
    info: dict = field(default_factory=dict)
    problems: list = field(default_factory=list)

    @property
    def T(self):
        return self.wait if self.tr is None else self.tr.T


# --------------------------------------------------------------------------- planner ----
class Planner:
    def __init__(self, cfg, robot, lim=None, plan=None, floor=None, override=1.0):
        self.cfg, self.robot = cfg, robot
        self.plan = plan or load_plan()
        self.override = float(override)
        self.lim_full = lim or tj.load_limits()
        self.lim = self.lim_full.scaled(self.override)
        self.floor = floor                                   # FloorCheck (tuy chon): kiem tra toan khau, khong chi mui

    # ---- hinh hoc ----
    def tip(self, q_joint):
        return self.cfg.to_world(self.robot.fk(self.cfg.joint_to_dh(q_joint))[0])

    def tip_path(self, qs):
        return np.array([self.tip(q) for q in qs])

    def tip_len(self, q0, q1, n=200):
        s = np.linspace(0, 1, n)
        p = self.tip_path([q0 + x * (q1 - q0) for x in s])
        return float(np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1)))

    def tip_speed(self, tr):
        p = self.tip_path(tr.q)
        return np.linalg.norm(np.gradient(p, tr.t, axis=0), axis=1), p

    # ---- kiem tra duong di ----
    def check_path(self, tr, step=4):
        """Moi `step` mau: gioi han mem + q3 + q4, mui dao khong thap hon z_min, san (neu co FloorCheck)."""
        bad = []
        idx = np.unique(np.append(np.arange(0, len(tr.t), step), len(tr.t) - 1))
        for i in idx:
            q = tr.q[i]
            if not self.cfg.within_limits(q, soft=True):
                bad.append(f't = {tr.t[i]:.2f} s: {self.cfg.why_not_soft(q)} ({np.round(np.degrees(q), 1)} do)')
                break
        z = np.array([self.tip(tr.q[i])[2] for i in idx])
        if z.min() < self.cfg.z_min - 1e-6:
            bad.append(f'mui khoan xuong z = {z.min():.1f} mm < z_min {self.cfg.z_min:g} mm')
        if self.floor is not None:
            zl = min(self.floor.lowest_q(self.cfg.joint_to_dh(tr.q[i])) for i in idx)
            if zl < self.cfg.z_min - 1e-6:
                bad.append(f'khau thap nhat z = {zl:.1f} mm < z_min {self.cfg.z_min:g} mm')
        return bad

    # ---- PTP ----
    def ptp_q(self, q0, q1, name, vibration=True):
        """PTP khop (q1 khop thuc, rad). T = max(T_gioi_han, T_chong_rung), roi gian them neu mui dao qua nhanh."""
        kind = self.plan.profile
        q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
        q1w = q0 + wrap(q1 - q0)                                  # huong quay ngan nhat
        out = (q1w < self.cfg.soft_min - 1e-9) | (q1w > self.cfg.soft_max + 1e-9)
        q1 = np.where(out, q1, q1w)                               # ngan nhat ra ngoai gioi han mem (vd de J1 > 170 do) -> quay huong con lai
        tr0 = tj.ptp(q0, q1, self.lim, kind)
        T_rob, N, D = 0.0, 0.0, self.tip_len(q0, q1)
        if vibration and D > 1e-6:
            N = n_robust(self.plan.a_tol / D)
            T_rob = N / self.plan.f_min
        tr = tj.ptp(q0, q1, self.lim, kind, T_min=T_rob) if T_rob > tr0.T else tr0
        v, _ = self.tip_speed(tr)
        v_lim = self.plan.ptp_tool_v * self.override
        k_tool = max(1.0, float(v.max()) / v_lim) * 1.002
        if k_tool > 1.002:
            tr = tj.ptp(q0, q1, self.lim, kind, T_min=tr.T * k_tool)
            v, _ = self.tip_speed(tr)
        m = Move(name, 'PTP ' + kind, tr, info=dict(D=D, N=N, T_lim=tr0.T, T_rob=T_rob, vtip=float(v.max()),
                                                      k=tj.check(tr, self.lim_full)['k'], k_tool=k_tool,
                                                      sync=sync_error(tr, q0, q1)))
        m.problems = self.check_path(tr)
        if m.info['sync'] > 1e-6:
            m.problems.append(f"PTP khong dong bo cac khop (lech ti le {m.info['sync']:.2g})")
        return m

    def ptp(self, q0, p, name, pitch=PITCH):
        ik = tj.ik_solver(self.cfg, self.robot, q0)
        q1 = ik(np.asarray(p, float), pitch)
        if q1 is None:
            raise ValueError(f'{name}: IK that bai tai {p} (ngoai tam voi / gioi han mem)')
        return self.ptp_q(q0, q1, name)

    # ---- duong thang ----
    def line(self, q0, p1, name, feed=False, pitch=PITCH):
        """Duong thang Descartes tu mui dao hien tai toi p1. feed=True: doan an dao (profile rieng, v = feed)."""
        pl = self.plan
        p0 = self.tip(q0)
        ik = tj.ik_solver(self.cfg, self.robot, q0)
        if feed:
            k = self.override
            lim = replace(self.lim_full, tool_v=pl.feed, tool_a=pl.feed_a, tool_j=pl.feed_j).scaled(k)
            kind = pl.feed_profile
        else:
            lim, kind = self.lim, pl.profile
        tr = tj.cartesian(tj.line_path(p0, np.asarray(p1, float), pitch), lim, ik, kind)
        v, tip = self.tip_speed(tr)
        p1 = np.asarray(p1, float)
        dev = float(seg_dist(tip, p0, p1).max())
        m = Move(name, 'Thang ' + kind, tr, info=dict(L=float(np.linalg.norm(p1 - p0)), vtip=float(v.max()), p0=p0, p1=p1,
                                                        k=tj.check(tr, self.lim_full)['k'], straight=dev))
        m.problems = self.check_path(tr)
        if dev > self.plan.straight_tol:
            m.problems.append(f'duong di lech duong thang ly tuong {dev:.2f} mm > {self.plan.straight_tol:g} mm')
        return m

    # ---- chu ky khoan 1 lo (C3) ----
    def hole(self, q0, x, y, z_top, depth, idx=1):
        """Danh sach chuyen dong khoan lo (x, y) sau `depth` mm, mat phoi z_top. Tra ve (moves, q_cuoi)."""
        pl, moves, q = self.plan, [], np.asarray(q0, float)

        def add(m):
            nonlocal q
            moves.append(m)
            if m.tr is not None:
                q = m.tr.q[-1]

        P_safe = np.array([x, y, z_top + pl.h_safe])
        P_app = np.array([x, y, z_top + pl.h_app])
        add(self.ptp(q, P_safe, f'L{idx}.1 PTP -> tren lo'))
        add(self.line(q, P_app, f'L{idx}.2 Ha xuong tiep can'))
        moves.append(Move(f'L{idx}.2w Cho tat rung', 'cho', wait=pl.settle))
        d, k = 0.0, 0
        while d < depth - 1e-9:
            k += 1
            d_new = min(d + pl.peck, depth)
            if d > 0:
                add(self.line(q, [x, y, z_top - d + 0.5], f'L{idx}.3.{k}a Ve lai day lo (-0.5)'))
            add(self.line(q, [x, y, z_top - d_new], f'L{idx}.3.{k}b An khoan toi {d_new:g} mm', feed=True))
            add(self.line(q, P_app, f'L{idx}.3.{k}c Rut thoat phoi'))
            d = d_new
        add(self.line(q, P_safe, f'L{idx}.4 Rut len mat an toan'))
        return moves, q


# --------------------------------------------------------------------------------- CLI ----
def main():
    ap = argparse.ArgumentParser(description='Ke hoach chu ky khoan (profile bac 7) + kiem chung xung QD75')
    ap.add_argument('--hole', action='append', metavar='X,Y', help='lo khoan x,y (mm, he the gioi), lap lai: --hole 150,350 --hole=-200,340 (mac dinh 2 lo nay)')
    ap.add_argument('--ztop', type=float, default=50.0, help='mat tren phoi (mm)')
    ap.add_argument('--depth', type=float, default=8.0)
    ap.add_argument('--override', type=float, default=1.0)
    ap.add_argument('--no-verify', action='store_true', help='bo qua QD75 gia lap')
    a = ap.parse_args()

    cfg = robot_config.load()
    robot = Robot(cfg.params)
    pl = Planner(cfg, robot, override=a.override)
    moves, q = [], np.zeros(4)
    for i, h in enumerate(a.hole or ['150,350', '-200,340'], 1):
        x, y = (float(t) for t in h.split(','))
        m, q = pl.hole(q, x, y, a.ztop, a.depth, i)
        moves += m
    moves.append(pl.ptp_q(q, np.zeros(4), 'V. PTP ve home', vibration=False))

    verify = None
    if not a.no_verify:
        from . import qd75_verify as qv
        mod = qv.plc_module()
        drive = mod.load_drive()
        verify = lambda tr, line=None: qv.verify(tr, drive, cfg, robot, line=line, line_tol=pl.plan.straight_tol)
    print(f'Profile {pl.plan.profile} (f_min {pl.plan.f_min:g} Hz, A_tol {pl.plan.a_tol:g} mm), override {a.override:g}')
    print(f'{"chuyen dong":38s} {"profile":15s} {"T(s)":>6s} {"k":>5s} {"v_tip":>6s}  {"kiem tra":10s} ghi chu')
    tot, bad = 0.0, 0
    for m in moves:
        tot += m.T
        if m.tr is None:
            print(f'{m.name:38s} {"cho":15s} {m.wait:6.2f}')
            continue
        flags = list(m.problems)
        if verify is not None:
            r = verify(m.tr, (m.info['p0'], m.info['p1']) if 'p0' in m.info else None)
            flags += [f'{c[0]}: {c[2][:70]}' for c in r.checks if not c[1] and not c[0].startswith('Thoi gian')]
        bad += bool(flags)
        i = m.info
        note = (f'D={i["D"]:.0f} mm N={i["N"]:.1f} T_lim={i["T_lim"]:.2f} T_rob={i["T_rob"]:.2f}'
                + (f' k_tool={i["k_tool"]:.2f}' if i['k_tool'] > 1.003 else '') + f' dong bo={i["sync"]:.0e}') if 'D' in i             else f'{i["L"]:.1f} mm, lech thang ke hoach {i["straight"]:.3f} mm'
        print(f'{m.name:38s} {m.kind:15s} {m.T:6.2f} {i["k"]:5.2f} {i["vtip"]:6.1f}  '
              f'{"DAT" if not flags else "LOI":10s} {note}')
        for f in flags:
            print(f'      ! {f}')
    print(f'Tong thoi gian chuyen dong: {tot:.1f} s, {sum(m.tr is not None for m in moves)} lan nap, '
          f'{"tat ca DAT" if not bad else f"{bad} chuyen dong co loi"}')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
