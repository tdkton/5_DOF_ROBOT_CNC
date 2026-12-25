"""Kiem va cham giua cac KHAU MESH cua robot + thanh khoan voi cac vat can co dinh, doc theo quy dao (Move cua planner).

CHI TINH TOAN TREN PC (gia lap), khong noi PLC. Planner hien chi kiem gioi han khop + z_min; module nay bo sung:
    - cot + de + than cua TUNG camera (camera_check.obbs_world, moi CamCfg mot bo, ten cam1_*, cam2_* ...)
    - cum 4 ga dao (4 hop rack_G1..G4, ghep lai phu dung toan cum tool_rack.RACK_SIZE, xoay rot_deg)
    - gia khoan (work_area): ban khuyen -> N hop quat BAO NGOAI (conservative, rong hon thuc mot chut gan bien);
      rect -> 1 hop co huong bao hinh binh hanh
    - phoi (set_workpiece): hop dai L (truc u lech theta) x rong W x day thickness, mat tren o z_top

Quy uoc:
    - Moi tinh toan khoang cach lam trong he THUC (mm, mat ban z = 0). Diem mesh robot o he CAD duoc lat Y mot lan
      (cfg.to_world = nhan [1, y_sign, 1]); phep lat bao toan khoang cach nen ket qua giong het lam trong he CAD.
    - Khoang cach diem - hop la khoang cach CO DAU: > 0 ngoai hop, < 0 xuyen vao trong (do sau toi mat gan nhat).
    - Thanh khoan (2026-12-24): Planner.tip = EEF = MAT KEP ER11 (d_tool 217,27 do toi day), mesh robot ket thuc dung tai do
      (mesh_lift = 0). Thanh khoan = tru ban kinh bit_d / 2 tu EEF di RA theo truc dung cu `protrusion` mm (mui thang dung ->
      dau mui = EEF - [0, 0, protrusion]); protrusion lay theo ga tu drill_materials.yaml (vision_tool.tool_bit), noi goi truyen vao.
      protrusion = 0 (mac dinh) = KHONG mo hinh thanh khoan (chi 1 diem tai EEF): dung cho buoc thay dao, vi mui dang nam trong lo ga
      se bao Hit gia voi rack (chua co mien kiem lo ga). d_tool / protrusion chua doi chieu tren may.
    - Ngoai le khoan: diem cua THANH KHOAN (khong phai mesh) duoc mien kiem voi gia + phoi neu cach hole_xy < HOLE_TOL (2 mm) theo xy
      VA z < z_top + margin + 1 (yeu cau goc la z_top + 1; noi them margin de bo Hit gia o bien, xem _groups).
      Mesh robot khong bao gio duoc mien.
    - Do sau xuyen voi 'fixture' tinh rieng tung hop quat nen co the bao NONG hon thuc (diem gan mat chung 2 hop); van phat hien Hit
      dung, so do sau tin theo 'workpiece'. Hop quat phu ra ngoai vung that toi ~27 mm (y ~ 173 < y_min 200) - an toan.
    - Ga dao: 4 hop chia tai trung diem giua cac lo (50 / 50 / 50 / 53,3 mm theo Y), hop nhat = toan cum 45 x 203,3 x 120,5.
    - Khong co: mat ban z = 0 (planner da kiem z_min), tu va cham giua cac khau robot.
    - Hit.t: thoi gian tinh tu dau Move (tr.t - tr.t[0]), giong camera_check.move_clearance.
    - Lay mau be mat n_pts diem / part: khoang cach diem tren part lon co the vai mm, so voi margin 3 mm -> khe ho bao ra co the
      lon hon thuc mot it (khong bao thieu va cham sau, co the bo sot cham hon vai mm).
"""
from dataclasses import dataclass

import numpy as np

from . import camera_check as cck
from . import tool_rack
from . import work_area

HOLE_TOL = 2.0          # mm, ban kinh mien kiem TOI THIEU quanh tam lo khi khoan (theo xy); thuc te = max(HOLE_TOL, ban kinh mui + 0,5)
Z_TOL = 1.0             # mm, mien kiem chi ap cho diem co z < z_top + Z_TOL
LB_CAP = 1e3            # mm, nguong loc AABB cho min_clearance (khe ho > nguong nay coi la "rat xa")
N_FAN = 36              # so hop quat xap xi ban khuyen


@dataclass
class Hit:
    move: str
    t: float               # s, tinh tu dau Move
    part: str              # ten part mesh robot hoac 'bit'
    obstacle: str
    clearance: float       # mm; < margin la Hit, < 0 la xuyen


def _rz(deg):
    a = np.radians(deg)
    return np.array([[np.cos(a), -np.sin(a), 0.0], [np.sin(a), np.cos(a), 0.0], [0.0, 0.0, 1.0]])


def signed_box_dist(W, c, half, R):
    """Khoang cach CO DAU (mm) tu moi diem W (n,3) toi hop (tam c, nua canh half, R cot = truc hop). < 0: trong hop."""
    q = np.abs((W - c) @ R) - half
    out = np.linalg.norm(np.maximum(q, 0.0), axis=1)
    ins = np.minimum(q.max(axis=1), 0.0)
    return out + ins


def bit_points(d, protrusion=0.0, n_ring=12, n_len=None):
    """Diem lay mau thanh khoan trong he EEF (T0T, goc = mat kep ER11): truc z huong ra mui, than o 0 <= z <= protrusion,
    dau mui o z = protrusion. protrusion <= 0 -> 1 diem tai goc (khong co thanh khoan)."""
    L = float(protrusion)
    if L <= 0.0:
        return np.zeros((1, 3))
    r = d / 2.0
    n_len = n_len or max(15, int(np.ceil(L / 3.0)) + 1)          # buoc doc truc <= 3 mm
    a = np.linspace(0, 2 * np.pi, n_ring, endpoint=False)
    s = np.linspace(0.0, L, n_len)
    side = np.array([[r * np.cos(x), r * np.sin(x), z] for z in s for x in a])
    disk = np.array([[rr * np.cos(x), rr * np.sin(x), L] for rr in (r / 2,) for x in a])
    axis = np.column_stack([np.zeros(n_len), np.zeros(n_len), s])
    return np.vstack([side, disk, axis])


def fixture_boxes(wc, n=N_FAN, height=None):
    """Gia khoan -> [(ten, tam, nua canh, R)] he THUC. Ban khuyen: n hop quat bao ngoai tung manh (doc cung r_max, bo phan r < r_min).
    height None -> fixture_h; CollisionWorld dung max(fixture_h, z_top phoi) de 'gia + phoi' la mot khoi z <= z_top."""
    if not wc.enabled:
        return []
    zt = wc.fixture_h if height is None else float(height)
    out = []
    if wc.shape == 'annulus':
        r0, r1, y0 = wc.reach_rmin, wc.reach_rmax, wc.y_min
        to = np.arcsin(min(1.0, y0 / r1))
        ti = np.arcsin(min(1.0, y0 / r0))
        edges = np.linspace(to, np.pi - to, n + 1)
        for a0, a1 in zip(edges[:-1], edges[1:]):
            am = (a0 + a1) / 2
            u = np.array([np.cos(am), np.sin(am)])
            v = np.array([-np.sin(am), np.cos(am)])
            aa = np.linspace(a0, a1, 9)
            pts = [np.column_stack([r1 * np.cos(aa), r1 * np.sin(aa)])]
            # bien trong: cung r0 (phan co y >= y0) hoac duong y = y0
            for x in aa:
                rin = r0 if (ti <= x <= np.pi - ti) else y0 / max(np.sin(x), 1e-9)
                pts.append(np.array([[rin * np.cos(x), rin * np.sin(x)]]))
            P = np.vstack(pts)
            xl, xr = work_area.x_range(wc)
            if P[:, 0].min() > xr or P[:, 0].max() < xl:     # manh nam han ngoai x_min..x_max
                continue
            P = np.column_stack([np.clip(P[:, 0], xl, xr), P[:, 1]])
            lu, lv = P @ u, P @ v
            cu, cv = (lu.max() + lu.min()) / 2, (lv.max() + lv.min()) / 2
            c2 = cu * u + cv * v
            R = np.array([[u[0], v[0], 0.0], [u[1], v[1], 0.0], [0.0, 0.0, 1.0]])
            out.append(('fixture', np.array([c2[0], c2[1], zt / 2]),
                        np.array([(lu.max() - lu.min()) / 2, (lv.max() - lv.min()) / 2, zt / 2]), R))
        return out
    c4 = work_area.corners(wc)
    R = _rz(wc.rotate_deg)
    loc = (c4 - c4.mean(axis=0)) @ R[:2, :2]
    lo, hi = loc.min(axis=0), loc.max(axis=0)
    c2 = c4.mean(axis=0) + R[:2, :2] @ ((lo + hi) / 2)
    return [('fixture', np.array([c2[0], c2[1], zt / 2]), np.array([*((hi - lo) / 2), zt / 2]), R)]


def rack_boxes(rc):
    """4 hop ga dao (he THUC): chia cum theo trung diem giua cac lo, hop dau / cuoi keo toi mep cum -> hop nhat = toan cum."""
    if not rc.enabled:
        return []
    T = tool_rack._place(rc)
    ys = tool_rack.HOLE_STEP_Y
    cuts = [tool_rack.STEP_Y_RANGE[0]] + [(ys[i] + ys[i + 1]) / 2 for i in range(len(ys) - 1)] + [tool_rack.STEP_Y_RANGE[1]]
    hx, hz = tool_rack.RACK_SIZE[0] / 2, tool_rack.RACK_SIZE[2] / 2
    out = []
    for k in range(len(ys)):
        c_step = np.array([tool_rack.STEP_X_CENTER, (cuts[k] + cuts[k + 1]) / 2, tool_rack.STEP_Z_BOTTOM + hz, 1.0])
        out.append((f'rack_G{k + 1}', (T @ c_step)[:3], np.array([hx, (cuts[k + 1] - cuts[k]) / 2, hz]), T[:3, :3].copy()))
    return out


class CollisionWorld:
    def __init__(self, robot, cfg, cams=None, wc=None, rc=None, n_pts=1500, margin=3.0, parts=None, n_fan=N_FAN):
        """cams: list CamCfg (None -> [camera] + [camera_work] tu config.ini); wc: work_area.WorkCfg (None -> load_cfg());
        rc: tool_rack.RackCfg (None -> load_cfg()); parts: ket qua camera_check.robot_parts dung lai (None -> lay mau n_pts / part)."""
        self.robot, self.cfg, self.margin = robot, cfg, float(margin)
        self.flip = np.array([1.0, cfg.y_sign, 1.0])
        self.parts = parts if parts is not None else cck.robot_parts(robot, cfg, n_pts)
        if cams is None:
            cams = [c for c in (cck.load_cfg(), cck.load_work_cfg()) if c is not None]
        self.cams = [c for c in cams if c is not None and c.enabled]
        self.wc = wc or work_area.load_cfg()
        self.rc = rc or tool_rack.load_cfg()
        self.n_fan = n_fan
        self.mesh_lift = 0.0       # mm: nang mesh robot NGUOC huong truc dung cu. Quy uoc hien tai (EEF = mat kep, d_tool) -> de 0; chi giu cho thu nghiem
        self.z_top = self.wc.fixture_h
        self._static = []
        for i, cc in enumerate(self.cams):
            for name, c, h, R in cck.obbs_world(cc):
                self._static.append((f'cam{i + 1}_{name[4:]}', 'cam', c, h, R))
        for name, c, h, R in rack_boxes(self.rc):
            self._static.append((name, 'rack', c, h, R))
        self._wp = []
        self.free = None
        self._build()

    def set_free_columns(self, xy, r):
        """Lo ga dao: diem cach truc dung tai xy (n,2) < r khong tinh khoang cach toi hop 'rack' (None = tat, mac dinh). Dung boi run_check."""
        self.free = None if xy is None else (np.asarray(xy, float).reshape(-1, 2), float(r))

    # ---- vat can ----
    def set_workpiece(self, x, y, theta_deg, length, width, thickness, z_top=None):
        """Dat / doi phoi (he THUC). z_top None -> mat gia (fixture_h). z_top cung la cao do dung cho mien kiem lo khoan;
        gia duoc dung lai cao max(fixture_h, z_top) (gia + phoi = mot khoi z <= z_top)."""
        zt = self.wc.fixture_h if z_top is None else float(z_top)
        self.z_top = zt
        self._wp = [('workpiece', 'fix', np.array([x, y, zt - thickness / 2]),
                     np.array([length / 2, width / 2, thickness / 2]), _rz(theta_deg))]
        self._build()

    def clear_workpiece(self):
        self._wp, self.z_top = [], self.wc.fixture_h
        self._build()

    def obstacles(self):
        """[(ten, loai, tam, nua canh, R)] he THUC (loai: cam / rack / fix)."""
        fx = [(n, 'fix', c, h, R) for n, c, h, R in fixture_boxes(self.wc, self.n_fan, max(self.wc.fixture_h, self.z_top))]
        return list(self._static) + fx + list(self._wp)

    def _build(self):
        obs = self.obstacles()
        self.names = [o[0] for o in obs]
        self.is_rack = np.array([o[1] == 'rack' for o in obs], bool)
        self.is_fix = np.array([o[1] == 'fix' for o in obs], bool)
        self.C = np.array([o[2] for o in obs], float).reshape(-1, 3)
        self.H = np.array([o[3] for o in obs], float).reshape(-1, 3)
        self.R = np.array([o[4] for o in obs], float).reshape(-1, 3, 3)
        ha = np.einsum('kij,kj->ki', np.abs(self.R), self.H)          # nua canh AABB cua tung OBB
        self.lo, self.hi = self.C - ha, self.C + ha

    # ---- loi tinh ----
    def _groups(self, q, bit_local, hole_xy):
        Ts = self.robot.frames(self.cfg.joint_to_dh(q))
        out = []
        for name, fr, P in self.parts:
            out.append((name, (P @ Ts[fr][:3, :3].T + Ts[fr][:3, 3] - Ts[-1][:3, 2] * self.mesh_lift) * self.flip, None))
        Wb = (bit_local @ Ts[-1][:3, :3].T + Ts[-1][:3, 3]) * self.flip
        ex = None
        if hole_xy is not None:
            # mien kiem toi z_top + margin + Z_TOL (khong chi z_top + Z_TOL): diem bit nam ngay tren mieng lo, trong cot xy cua lo,
            # cach mat phoi < margin la ban than thanh khoan dang chui vao lo, khong phai va cham (neu chi mien toi z_top + 1 thi
            # moi nhat an dao deu bao Hit gia 1 mm o bien mien kiem).
            # ban kinh mien kiem: >= HOLE_TOL, va >= ban kinh mui + 0,5 mm (mui 4 / 5 mm: diem than nam dung / ngoai 2 mm)
            r_ex = max(HOLE_TOL, float(np.hypot(bit_local[:, 0], bit_local[:, 1]).max()) + 0.5)
            ex = (np.hypot(Wb[:, 0] - hole_xy[0], Wb[:, 1] - hole_xy[1]) < r_ex) & \
                 (Wb[:, 2] < self.z_top + self.margin + Z_TOL)
        out.append(('bit', Wb, ex))
        return out

    def _dists(self, q, bit_local, hole_xy, thresh):
        """-> [(part, chi so vat can, khe ho co dau nho nhat)] cho cac cap co can duoi AABB < thresh (khe ho chinh xac theo diem)."""
        res = []
        if len(self.names) == 0:
            return res
        for name, W, ex in self._groups(q, bit_local, hole_xy):
            lo, hi = W.min(axis=0), W.max(axis=0)
            lb = np.linalg.norm(np.maximum(np.maximum(self.lo - hi, lo - self.hi), 0.0), axis=1)
            for k in np.nonzero(lb <= max(thresh, 0.0))[0]:          # thresh < 0 (da xuyen) van phai tinh cap chong AABB
                P = W
                if ex is not None and self.is_fix[k] and ex.any():
                    P = W[~ex]
                    if len(P) == 0:
                        continue
                if self.free is not None and self.is_rack[k]:
                    H, r = self.free
                    P = P[(np.hypot(P[:, None, 0] - H[:, 0], P[:, None, 1] - H[:, 1]) >= r).all(axis=1)]
                    if len(P) == 0:
                        continue
                res.append((name, int(k), float(signed_box_dist(P, self.C[k], self.H[k], self.R[k]).min())))
        return res

    @staticmethod
    def _idx(tr, step):
        n = len(tr.t)
        return np.unique(np.append(np.arange(0, n, max(1, int(step))), n - 1))

    # ---- API ----
    def check_q(self, q, hole_xy=None, bit_d=3.0, thresh=None, protrusion=0.0):
        """Mot tu the khop THUC q (rad) -> [(part, vat can, khe ho)] co khe ho < thresh (mac dinh margin).
        protrusion: mm mui nho ra khoi mat kep (0 = khong mo hinh thanh khoan), xem bit_points."""
        th = self.margin if thresh is None else thresh
        return [(p, self.names[k], d) for p, k, d in self._dists(np.asarray(q, float), bit_points(bit_d, protrusion), hole_xy, th) if d < th]

    def check_move(self, move, hole_xy=None, bit_d=3.0, step=10, protrusion=0.0):
        """Doc 1 Move (tr None -> []). Moi cap (part, vat can) giu 1 Hit xau nhat. Sap theo khe ho tang dan."""
        tr = getattr(move, 'tr', None)
        if tr is None:
            return []
        bl = bit_points(bit_d, protrusion)
        worst = {}
        for i in self._idx(tr, step):
            t = float(tr.t[i] - tr.t[0])
            for part, k, d in self._dists(tr.q[i], bl, hole_xy, self.margin):
                if d < self.margin:
                    key = (part, self.names[k])
                    if key not in worst or d < worst[key][1]:
                        worst[key] = (t, d)
        hits = [Hit(move.name, t, p, o, d) for (p, o), (t, d) in worst.items()]
        return sorted(hits, key=lambda h: h.clearance)

    def check_moves(self, moves, holes=None, bit_d=3.0, step=10, protrusion=0.0):
        """holes: dict ten move -> (x, y) hoac None. -> {ten move: [Hit]} chi cac move co Hit."""
        holes = holes or {}
        out = {}
        for m in moves:
            h = self.check_move(m, holes.get(m.name), bit_d, step, protrusion)
            if h:
                out[m.name] = h
        return out

    def min_clearance(self, moves, holes=None, bit_d=3.0, step=10, protrusion=0.0):
        """Khe ho nho nhat tren ca danh sach: (khe ho, ten move, part, vat can, t tu dau move). Diem thanh khoan mien kiem bi bo qua.
        Khong co cap nao gan hon LB_CAP -> (inf, '', '', '', 0.0)."""
        holes = holes or {}
        bl = bit_points(bit_d, protrusion)
        best = (np.inf, '', '', '', 0.0)
        for m in moves:
            tr = getattr(m, 'tr', None)
            if tr is None:
                continue
            for i in self._idx(tr, step):
                for part, k, d in self._dists(tr.q[i], bl, holes.get(m.name), min(best[0], LB_CAP)):
                    if d < best[0]:
                        best = (d, m.name, part, self.names[k], float(tr.t[i] - tr.t[0]))
        return best


def format_hits(res):
    """dict check_moves -> chuoi ASCII de in."""
    lines = []
    for name, hs in res.items():
        for h in hs:
            lines.append(f'{name}: t={h.t:.2f}s {h.part} / {h.obstacle}: {h.clearance:.1f} mm')
    return '\n'.join(lines)
