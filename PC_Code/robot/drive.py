"""Chuoi truyen dong: goc khop <-> lenh QD75 <-> xung ra driver <-> motor <-> hop so.

    xung ra driver  p   = q_deg / 360 * ppr * N * dir          (ppr: xung lenh / vong motor tai driver)
    lenh QD75       c   = p * AL * AM / AP                     (dien tu gear QD75: xung ra = lenh * AP / (AL * AM))
    vong motor          = p / ppr
    goc khop            = vong motor / N * 360
    tan so xung     f   = |q_dot_deg| / 360 * ppr * N          (pulse/s)
    toc do motor        = f / ppr * 60                         (v/ph)

Moi mang theo THU TU KHOP q1..q4. Truc QD75 (GX Works2) cua khop i la qd75_axis[i].
Chi tiet: Hardware/Truyen_Dong_QD75_Driver_HopSo.md
"""
from configparser import ConfigParser
from dataclasses import dataclass

import numpy as np

from .config import CONFIG_FILE


@dataclass
class Drive:
    ppr: np.ndarray          # xung lenh / vong motor (driver)
    ratio: np.ndarray        # ti so hop so N (vong motor / vong khop)
    sign: np.ndarray         # chieu
    axis: np.ndarray         # truc QD75 1..4 cua tung khop
    cabinet: list
    driver: list
    rated_rpm: np.ndarray
    max_rpm: np.ndarray
    ap: np.ndarray           # QD75 Pr.2
    al: np.ndarray           # QD75 Pr.3
    am: np.ndarray           # QD75 Pr.4
    vlim_pps: np.ndarray     # QD75 Pr.8 theo khop (don vi lenh / s)
    dt: float                # thoi gian 1 doan quy dao (s)

    # ---- he so ----
    @property
    def pulses_per_deg(self):
        """Xung ra driver / 1 do khop."""
        return self.ppr * self.ratio / 360.0

    def pulses_per_rad(self):
        return self.pulses_per_deg * self.sign * 180.0 / np.pi

    @property
    def qd75_gear(self):
        """Xung ra / 1 don vi lenh QD75 (= 1 khi Pr.3 * Pr.4 = Pr.2)."""
        return self.ap / (self.al * self.am)

    @property
    def gear_ok(self):
        return bool(np.allclose(self.qd75_gear, 1.0))

    @property
    def ref_joint(self):
        """Chi so khop dung truc QD75 so 1 (truc chuan cua noi suy nhieu truc)."""
        return int(np.where(self.axis == 1)[0][0])

    @property
    def axis_order(self):
        """perm: perm[k] = chi so khop cua truc QD75 so k+1 (doi mang theo khop -> theo truc)."""
        return np.argsort(self.axis)

    # ---- quy doi ----
    def to_pulse(self, q_rad):
        """Goc khop thuc (rad) -> xung ra driver (so nguyen, co dau), theo khop."""
        return np.rint(np.asarray(q_rad) * self.pulses_per_rad()).astype(np.int64)

    def to_rad(self, p):
        return np.asarray(p, float) / self.pulses_per_rad()

    def to_cmd(self, pulses):
        """Xung ra -> gia tri lenh QD75 (don vi Pr.1 = pulse, qua dien tu gear)."""
        return np.asarray(pulses, float) / self.qd75_gear

    def state(self, q_rad, qd_rad_s, qdd_rad_s2=None):
        """Bang thong so cho 1 tu the + van toc khop (theo khop)."""
        q_deg, qd_deg = np.degrees(q_rad), np.degrees(qd_rad_s)
        p = q_deg * self.pulses_per_deg * self.sign
        f = np.abs(qd_deg) * self.pulses_per_deg
        out = dict(q_deg=q_deg, motor_rev=p / self.ppr, pulse=p, cmd=self.to_cmd(p),
                   qd_deg=qd_deg, motor_rpm=qd_deg / 360.0 * self.ratio * 60.0 * self.sign,
                   pps=f, cmd_pps=self.to_cmd(f), pr8_pct=100.0 * self.to_cmd(f) / self.vlim_pps,
                   rated_pct=100.0 * np.abs(qd_deg) / 360.0 * self.ratio * 60.0 / self.rated_rpm)
        if qdd_rad_s2 is not None:
            out['qdd_deg'] = np.degrees(qdd_rad_s2)
        return out


def _arr(sec, key, default=None, cast=float):
    if key not in sec:
        return default
    return np.array([cast(x.strip()) for x in sec[key].split(',')])


def load(path=CONFIG_FILE):
    cp = ConfigParser(inline_comment_prefixes=(';',))
    cp.read(path, encoding='utf-8')
    s = cp['drive']
    one = np.ones(4)
    return Drive(ppr=_arr(s, 'pulse_per_rev'), ratio=_arr(s, 'gear_ratio'), sign=_arr(s, 'dir'),
                 axis=_arr(s, 'qd75_axis', np.arange(1, 5), int),
                 cabinet=list(_arr(s, 'cabinet', np.array(['-'] * 4), str)),
                 driver=list(_arr(s, 'driver', np.array(['-'] * 4), str)),
                 rated_rpm=_arr(s, 'motor_rated_rpm', 3000 * one), max_rpm=_arr(s, 'motor_max_rpm', 6000 * one),
                 ap=_arr(s, 'qd75_ap', _arr(s, 'pulse_per_rev')), al=_arr(s, 'qd75_al', _arr(s, 'pulse_per_rev')),
                 am=_arr(s, 'qd75_am', one), vlim_pps=_arr(s, 'speed_limit_pps'),
                 dt=s.getfloat('segment_dt_s'))
