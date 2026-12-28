"""Kiem va cham CHUNG cho moi duong chay THAT (F2, 2026-12-25): ptp_list, calib, tool_cycle_run, drill_run, JOG "Đi tới", rut an toan.
CHI HINH HOC tren mo hinh (robot/collision.py): phoi dat lech / camera sai / day dien van co the cham; nut dung khan that van la chinh.

Khac CollisionWorld mac dinh:
  - ga dao cao toi mieng lo THAT (config.yaml tool_change.mouth_z_mm), cac lo DANG DUNG (G1..G3) la LO: diem nam trong tru ban kinh HOLE_D_MOUTH / 2 quanh
    truc lo (tcy.hole_points, da cong hole_offset_mm) khong tinh la cham. Di ngang ra khoi tru khi mui con thap -> van bao.
  - lay mau theo quang duong khop (moi diem robot di <= ~STEP_MM giua 2 mau), khong theo thoi gian: cot camera chi rong 20 mm.
  - mui dang gan: 0 = trong, 1..3 = G1..G3, None = khong ro -> tinh theo mui DAI NHAT.
"""
import numpy as np

from . import collision, tool_cycle as tcy, tool_rack, vision_tool, work_area, yaml_cfg
from .config import N_SLOT

STEP_MM = 5.0
REACH_MM = 600.0              # canh tay don lon nhat cua 1 khop (tam voi ~ 490 mm): dich chuyen <= tong |dq| x REACH_MM
SHIFT_MAX = 8.0               # mm: chap nhan tam lo that lech tam ke hoach toi muc nay (calib dang nhich X/Y)
MARGIN = 3.0
UNKNOWN_BIT = (6.0, 75.0)    # khong ro mui dang gan: (duong kinh, do nho) mui dai nhat tung dung (bo cu G4, 2026-12-28 da bo). Giu de khong giam do cao an toan


def bit_of(held):
    """-> (duong kinh, do nho). held None = mui dai nhat; 0 = khong mui."""
    if held == 0:
        return 3.0, 0.0
    if held is None:
        L = [vision_tool.tool_bit(k) for k in range(N_SLOT)]
        return max([UNKNOWN_BIT[0]] + [float(b.diameter_mm) for b in L]), max([UNKNOWN_BIT[1]] + [float(b.protrusion_mm) for b in L])
    b = vision_tool.tool_bit(int(held) - 1)
    return float(b.diameter_mm), float(b.protrusion_mm)


class RunCheck:
    def __init__(self, robot, cfg, cfg_y=None, z_top=None, mouth_z=None, margin=MARGIN):
        self.y = (cfg_y or yaml_cfg.load()).tool_change
        P = [tcy.hole_points(k, None, self.y) for k in range(N_SLOT)]
        self.holes = np.array([p['mouth'][:2] for p in P], float)
        self.mouth = float(mouth_z) if mouth_z is not None else max(float(p['top']) for p in P)
        w = self.w = collision.CollisionWorld(robot, cfg, margin=margin)
        w._static = [(n, k, np.array([c[0], c[1], self.mouth / 2]), np.array([h[0], h[1], self.mouth / 2]), R) if k == 'rack' else (n, k, c, h, R)
                     for n, k, c, h, R in w._static]
        w.z_top = self.z_top = max(w.wc.fixture_h, float(work_area.FIX_PLATE_TOP), float(z_top or 0.0))
        w._build()
        w.set_free_columns(self.holes, tool_rack.HOLE_D_MOUTH / 2)

    @staticmethod
    def samples(tr):
        s = np.r_[0.0, np.cumsum(np.abs(np.diff(tr.q, axis=0)).sum(axis=1))] * REACH_MM
        n = max(2, int(np.ceil(s[-1] / STEP_MM)) + 1)
        return np.unique(np.r_[np.searchsorted(s, np.linspace(0, s[-1], n)).clip(0, len(s) - 1), len(s) - 1])

    def shift_for(self, xy):
        """Tam lo that = xy dang can (calib / rut an toan) neu gan 1 lo ke hoach; khong thi giu ke hoach."""
        H = self.holes.copy()
        if xy is not None:
            d = np.hypot(*(H - np.asarray(xy, float)[:2]).T)
            if d.min() <= SHIFT_MAX:
                H[d.argmin()] = np.asarray(xy, float)[:2]
        return H

    def check_move(self, move, held=None, prot=None, drill_xy=(), rack_xy=None):
        """-> [(part, vat can, khe ho, t)] xau nhat moi cap. prot: ghi de do nho (vd chot camera 2).
        drill_xy: cac lo khoan; chi doan di THANG DUNG tren 1 lo moi duoc mien kiem mui voi phoi quanh truc lo do."""
        tr = getattr(move, 'tr', None)
        if tr is None:
            return []
        d, L = bit_of(held)
        if prot is not None:
            L = float(prot)
        bl = collision.bit_points(d, L)
        idx = self.samples(tr)
        hole = None
        if len(drill_xy):
            tips = np.array([self._tip(tr.q[i])[:2] for i in idx])
            for h in drill_xy:
                if np.hypot(*(tips - np.asarray(h, float)[:2]).T).max() < 1.0:
                    hole = np.asarray(h, float)[:2]
                    break
        self.w.set_free_columns(self.shift_for(rack_xy), tool_rack.HOLE_D_MOUTH / 2)
        worst = {}
        for i in idx:
            for part, k, c in self.w._dists(tr.q[i], bl, hole, self.w.margin):
                key = (part, self.w.names[k])
                if c < self.w.margin and c < worst.get(key, (np.inf,))[0]:
                    worst[key] = (c, float(tr.t[i] - tr.t[0]))
        return sorted(((p, o, c, t) for (p, o), (c, t) in worst.items()), key=lambda x: x[2])

    def _tip(self, q):
        T = self.w.robot.frames(self.w.cfg.joint_to_dh(np.asarray(q, float)))[-1]
        return T[:3, 3] * self.w.flip

    def check(self, items, drill_xy=(), rack_xy=None, prot=None):
        """items: [(Move, held)]. -> [chuoi loi] (rong = khong cham), moi Move 1 dong."""
        out = []
        for m, held in items:
            h = self.check_move(m, held, prot, drill_xy, rack_xy)
            if h:
                p, o, c, t = h[0]
                out.append(f'{m.name}: VA CHAM (mo hinh) {part_name(p)} voi {obs_name(o)}, khe ho {c:.1f} mm < {self.w.margin:g} luc t = {t:.1f} s'
                           + (f' (+{len(h) - 1} cap khac)' if len(h) > 1 else ''))
        return out


def part_name(p):
    return {'bit': 'mui khoan', 'spindel': 'than spindle', 'ER11 Collect': 'dau kep'}.get(p, p)


def obs_name(o):
    if o.startswith('rack_'):
        return f'ga dao {o[5:]}'
    if o.startswith('cam'):
        return f'cot camera {o[3]}'
    return {'fixture': 'ga phoi / phoi', 'workpiece': 'phoi'}.get(o, o)
