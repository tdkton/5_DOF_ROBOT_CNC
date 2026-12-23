"""Lap quy dao khop co gioi han van toc / gia toc / jerk tung khop (thay profile hinh thang).

Ba profile vo huong s(t): 0 -> 1 (dung yen -> dung yen):
  - QuinticProfile : da thuc bac 5 (minimum-jerk), v, a = 0 o hai dau, jerk huu han.
  - SepticProfile  : da thuc bac 7, v, a, jerk = 0 o hai dau (em nhat khi chua biet tan so rung).
  - DoubleS        : S-curve 7 doan (jerk hang so tung doan), dat dung gioi han v, a, j.

Cac ham dung:
  - ptp(q0, q1, lim, kind)        : di chuyen diem-diem trong khong gian khop, 4 khop DONG BO
                                    (cung bat dau / ket thuc, duong thang trong khong gian khop).
  - cartesian(path, lim, ...)     : quy dao Descartes (duong thang / cung tron cua mui dung cu)
                                    -> IK tung mau -> tu dong gian thoi gian de khong khop nao vuot gioi han.
  - check(t, q, lim)              : ti le dung gioi han lon nhat (<= 1 la dat).

Don vi: goc THUC (rad, theo config.ini [joint_zero]), thoi gian s, chieu dai mm.
"""
from dataclasses import dataclass
from configparser import ConfigParser
from pathlib import Path

import numpy as np

CONFIG_FILE = Path(__file__).resolve().parents[1] / 'config.ini'


# ------------------------------------------------------------------ gioi han ----
@dataclass
class Limits:
    v: np.ndarray            # rad/s   (4,)
    a: np.ndarray            # rad/s^2
    j: np.ndarray            # rad/s^3
    tool_v: float = 100.0    # mm/s    gioi han mui dung cu (quy dao Descartes)
    tool_a: float = 500.0    # mm/s^2
    tool_j: float = 5000.0   # mm/s^3

    def scaled(self, override):
        """Ti le toc do (0..1] nhu nut override tren may CNC: thoi gian gian ra 1/override."""
        k = float(override)
        return Limits(self.v * k, self.a * k**2, self.j * k**3,
                      self.tool_v * k, self.tool_a * k**2, self.tool_j * k**3)


def _vec(sec, key):
    return np.array([float(x) for x in sec[key].split(';')[0].split(',')])


def load_limits(path=CONFIG_FILE):
    """Doc [motion_limits] trong config.ini (do/s, do/s^2, do/s^3, mm/s...)."""
    cp = ConfigParser(inline_comment_prefixes=(';',))
    cp.read(path, encoding='utf-8')
    s = cp['motion_limits']
    lim = Limits(np.radians(_vec(s, 'v_max_deg_s')), np.radians(_vec(s, 'a_max_deg_s2')),
                 np.radians(_vec(s, 'j_max_deg_s3')),
                 s.getfloat('tool_v_mm_s'), s.getfloat('tool_a_mm_s2'), s.getfloat('tool_j_mm_s3'))
    from . import yaml_cfg                                    # import tre (tranh vong): config.yaml [trajectory], mac dinh chi GIAM
    return yaml_cfg.overlay_limits(lim) if path == CONFIG_FILE else lim


# ----------------------------------------------------------- profile vo huong ----
class QuinticProfile:
    """s(tau) = 10 tau^3 - 15 tau^4 + 6 tau^5, tau = t/T.
    Dinh: v = 1.875/T, a = 5.7735/T^2, j = 60/T^3 (j lon nhat o hai dau)."""
    KV, KA, KJ = 1.875, 10 / np.sqrt(3), 60.0

    def __init__(self, T):
        self.T = float(T)

    @classmethod
    def fit(cls, h, v, a, j):
        """Thoi gian ngan nhat de di quang h (>0) ma khong vuot v, a, j."""
        return cls(max(cls.KV * h / v, np.sqrt(cls.KA * h / a), np.cbrt(cls.KJ * h / j), 1e-6))

    def __call__(self, t):
        T = self.T
        x = np.clip(np.asarray(t, float) / T, 0, 1)
        s = x**3 * (10 - 15 * x + 6 * x**2)
        v = 30 * x**2 * (1 - x)**2 / T
        a = 60 * x * (1 - x) * (1 - 2 * x) / T**2
        j = 60 * (1 - 6 * x + 6 * x**2) / T**3 * ((x > 0) & (x < 1))
        return s, v, a, j


class SepticProfile(QuinticProfile):
    """s(tau) = 35 tau^4 - 84 tau^5 + 70 tau^6 - 20 tau^7 : v, a, jerk = 0 o hai dau.
    Dinh: v = 2.1875/T, a = 7.5132/T^2, j = 52.5/T^3. Em nhat khi KHONG biet tan so rung
    (docs/QUY_HOACH_QUY_DAO_PC_PLC.md)."""
    KV, KA, KJ = 2.1875, 7.5132, 52.5

    def __call__(self, t):
        T = self.T
        x = np.clip(np.asarray(t, float) / T, 0, 1)
        s = x**4 * (35 - 84 * x + 70 * x**2 - 20 * x**3)
        v = 140 * x**3 * (1 - x)**3 / T
        a = 420 * x**2 * (1 - x)**2 * (1 - 2 * x) / T**2
        j = 840 * x * (1 - x) * (1 - 5 * x + 5 * x**2) / T**3 * ((x > 0) & (x < 1))
        return s, v, a, j


class DoubleS:
    """S-curve 7 doan cho quang h, dung yen -> dung yen (Biagiotti & Melchiorri, 2008, muc 3.4).

    Pha:  [+j | a hang | -j | v hang | -j | -a hang | +j]
          Tj   Ta-2Tj   Tj    Tv     Tj   Ta-2Tj    Tj
    """

    def __init__(self, h, v, a, j):
        h, v, a, j = map(float, (h, v, a, j))
        if v * j >= a * a:                       # dat duoc a_max truoc khi dat v_max
            Tj, Ta = a / j, a / j + v / a
        else:
            Tj = np.sqrt(v / j)
            Ta = 2 * Tj
        Tv = h / v - Ta
        if Tv < 0:                               # quang ngan: khong dat v_max
            Tv = 0.0
            if h >= 2 * a**3 / j**2:
                Tj = a / j
                Ta = Tj / 2 + np.sqrt((Tj / 2)**2 + h / a)
            else:
                Tj = np.cbrt(h / (2 * j))
                Ta = 2 * Tj
        self.Tj, self.Ta, self.Tv, self.jerk = Tj, Ta, Tv, j
        self.T = 2 * Ta + Tv
        # cac pha (thoi gian, jerk) -> tich phan giai tich
        self._ph = [(Tj, j), (Ta - 2 * Tj, 0), (Tj, -j), (Tv, 0), (Tj, -j), (Ta - 2 * Tj, 0), (Tj, j)]
        st = [np.zeros(3)]                       # (s, v, a) dau moi pha
        for d, jj in self._ph:
            st.append(self._step(st[-1], jj, d))
        self._st = st
        self._h = st[-1][0]                      # ~ h (sai so so hoc) -> chuan hoa ve dung h
        self.h = h

    @staticmethod
    def _step(x, jj, d):
        s, v, a = x
        return np.array([s + v * d + a * d**2 / 2 + jj * d**3 / 6, v + a * d + jj * d**2 / 2, a + jj * d])

    @classmethod
    def fit(cls, h, v, a, j):
        return cls(h, v, a, j)

    def __call__(self, t):
        """-> s, v, a, j da chuan hoa ve s: 0 -> 1."""
        t = np.atleast_1d(np.asarray(t, float))
        out = np.zeros((4, t.size))
        edges = np.cumsum([0] + [d for d, _ in self._ph])
        for i, ti in enumerate(np.clip(t, 0, self.T)):
            k = min(np.searchsorted(edges, ti, side='right') - 1, 6)
            d, jj = self._ph[k]
            dt = ti - edges[k]
            s, v, a = self._step(self._st[k], jj, dt)
            out[:, i] = s, v, a, jj if 0 < ti < self.T else 0.0
        out /= self._h
        return out[0], out[1], out[2], out[3]


PROFILES = {'quintic': QuinticProfile, 'septic': SepticProfile, 'scurve': DoubleS}


def load_profile(path=CONFIG_FILE):
    """Profile mac dinh = config.ini [planning] profile (da chot: 'septic' = bac 7)."""
    cp = ConfigParser(inline_comment_prefixes=(';',))
    cp.read(path, encoding='utf-8')
    kind = cp.get('planning', 'profile', fallback='septic').strip()
    if kind not in PROFILES:
        raise ValueError(f'[planning] profile = {kind!r}: chon {sorted(PROFILES)}')
    return kind


# ---------------------------------------------------------------- quy dao ----
@dataclass
class Trajectory:
    t: np.ndarray            # (n,)   s
    q: np.ndarray            # (n,4)  rad (goc thuc)
    qd: np.ndarray
    qdd: np.ndarray
    qddd: np.ndarray

    @property
    def T(self):
        return float(self.t[-1])


def ptp(q0, q1, lim, kind=None, dt=0.002, T_min=0.0):
    """Diem-diem dong bo 4 khop: q(t) = q0 + (q1 - q0) s(t).

    Profile vo huong s co gioi han = min_i (gioi han khop i / |dq_i|) -> khop 'cham nhat' cham dung
    gioi han cua no, cac khop khac chay nhe hon, tat ca cung den dich mot luc.
    T_min: thoi gian toi thieu (s), vd. N / f_min de chong rung khi chua biet tan so rieng -> gian
    profile theo thoi gian (v/k, a/k^2, j/k^3), giu nguyen dang.
    """
    kind = kind or load_profile()
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    dq = q1 - q0
    m = np.abs(dq) > 1e-9
    if not m.any():
        z = np.zeros((1, len(q0)))
        return Trajectory(np.zeros(1), q0[None], z, z, z)
    sv = np.min(lim.v[m] / np.abs(dq[m]))
    sa = np.min(lim.a[m] / np.abs(dq[m]))
    sj = np.min(lim.j[m] / np.abs(dq[m]))
    prof = PROFILES[kind].fit(1.0, sv, sa, sj)
    if T_min > prof.T:
        k = T_min / prof.T
        prof = PROFILES[kind].fit(1.0, sv / k, sa / k**2, sj / k**3)
    t = np.linspace(0, prof.T, max(int(np.ceil(prof.T / dt)) + 1, 2))
    s, v, a, j = prof(t)
    return Trajectory(t, q0 + np.outer(s, dq), np.outer(v, dq), np.outer(a, dq), np.outer(j, dq))


# ---- duong di Descartes: ham sigma (mm, 0..L) -> (p (3,), pitch) ----
def line_path(p0, p1, pitch0, pitch1=None):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    pitch1 = pitch0 if pitch1 is None else pitch1
    L = float(np.linalg.norm(p1 - p0))
    return L, lambda sg: (p0 + (p1 - p0) * sg / L, pitch0 + (pitch1 - pitch0) * sg / L)


def circle_path(center, radius, pitch, start_deg=0.0, turns=1.0):
    """Cung tron nam ngang (mat phang z = center[2])."""
    c = np.asarray(center, float)
    L = 2 * np.pi * radius * turns
    a0 = np.radians(start_deg)

    def f(sg):
        th = a0 + sg / radius
        return c + radius * np.array([np.cos(th), np.sin(th), 0.0]), pitch
    return L, f


def _diff(t, y, n):
    out = [y]
    for _ in range(n):
        out.append(np.gradient(out[-1], t, axis=0))
    return out[1:]


def cartesian(path, lim, ik, kind=None, dt=0.002, max_iter=4):
    """Quy dao mui dung cu theo duong `path` = (L, f).

    1) Lap s-curve tren do dai cung sigma(t) voi gioi han mui dung cu (tool_v, tool_a, tool_j).
    2) IK tung mau -> q(t).  `ik(p, pitch)` -> q thuc (rad) hoac None.
    3) Neu khop nao vuot gioi han: gian thoi gian he so k (v/k, a/k^2, j/k^3) roi lap lai.
    """
    kind = kind or load_profile()
    L, f = path
    v, a, j = lim.tool_v, lim.tool_a, lim.tool_j
    for _ in range(max_iter):
        prof = PROFILES[kind].fit(L, v, a, j)
        t = np.linspace(0, prof.T, max(int(np.ceil(prof.T / dt)) + 1, 3))
        sg = prof(t)[0] * L
        q = []
        for x in sg:
            p, pitch = f(x)
            qi = ik(p, pitch)
            if qi is None:
                raise ValueError(f'IK that bai tai p = {np.round(p, 1)} mm (ngoai tam voi / gioi han mem)')
            if q:                                  # giu nhanh lien tuc (khong nhay 2*pi)
                qi = q[-1] + (qi - q[-1] + np.pi) % (2 * np.pi) - np.pi
            q.append(qi)
        q = np.array(q)
        qd, qdd, qddd = _diff(t, q, 3)
        k = check(Trajectory(t, q, qd, qdd, qddd), lim)['k']
        if k <= 1.0 + 1e-3:
            return Trajectory(t, q, qd, qdd, qddd)
        k *= 1.02                                  # du phong sai so dao ham so
        v, a, j = v / k, a / k**2, j / k**3
    return Trajectory(t, q, qd, qdd, qddd)


def check(tr, lim):
    """Ti le su dung gioi han tung khop + he so gian thoi gian k can thiet (k <= 1: dat)."""
    rv = np.max(np.abs(tr.qd), axis=0) / lim.v
    ra = np.max(np.abs(tr.qdd), axis=0) / lim.a
    rj = np.max(np.abs(tr.qddd), axis=0) / lim.j
    k = max(rv.max(), np.sqrt(ra.max()), np.cbrt(rj.max()))
    return dict(v=rv, a=ra, j=rj, k=float(k))


def trapezoid(h, v, a, dt=0.002):
    """Profile hinh thang (de so sanh): -> t, s, v, a (jerk = xung Dirac o 4 goc)."""
    ta = v / a
    if h < v * ta:
        ta = np.sqrt(h / a)
        v = a * ta
    tv = h / v - ta
    T = 2 * ta + tv
    t = np.linspace(0, T, int(np.ceil(T / dt)) + 1)
    acc = np.where(t < ta, a, np.where(t < ta + tv, 0.0, -a))
    vel = np.where(t < ta, a * t, np.where(t < ta + tv, v, v - a * (t - ta - tv)))
    vel = np.clip(vel, 0, None)
    pos = np.concatenate([[0], np.cumsum((vel[1:] + vel[:-1]) / 2 * np.diff(t))])
    return t, pos, vel, acc


def ik_solver(cfg, robot, q_start, soft=True):
    """-> ik(p_the_gioi_mm, pitch_rad) tra goc THUC (rad), chon nhanh gan nghiem truoc nhat,
    chi nhan nghiem trong gioi han mem (soft=True). q_start: goc thuc ban dau (rad)."""
    state = {'q': np.asarray(q_start, float)}

    def ik(p, pitch):
        best = None
        for s in robot.ik_all(cfg.from_world(p), pitch).values():
            if s is None:
                continue
            qj = cfg.dh_to_joint(s)
            if not cfg.within_limits(qj, soft):
                continue
            d = np.sum(((qj - state['q'] + np.pi) % (2 * np.pi) - np.pi)**2)
            if best is None or d < best[0]:
                best = (d, qj)
        if best is None:
            return None
        state['q'] = best[1]
        return best[1]
    return ik
