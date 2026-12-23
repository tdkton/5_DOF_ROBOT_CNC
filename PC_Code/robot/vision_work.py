"""Thi giac camera 2 (vung khoan): tim phoi hinh chu nhat, tinh tu the (x, y, theta) trong he THUC cua robot, kiem phoi nam trong vung lam viec.

Chay tren ANH GIA LAP (robot/sim_camera.py); tham so camera la GIA DINH (xem sim_camera.py). Toa do THUC (mm, mat ban z = 0).

Thuat toan:
  1. Phan doan mat tren phoi (sang hon gia / san / robot) bang nguong, lay thanh phan lien thong lon nhat, trich duong bao.
  2. Moi diem bao -> tia nhin -> giao mat phang z = z_top (da biet: mat phoi sat mat gia) = diem tren mat phang ROBOT (hieu chinh phoi canh).
  3. minAreaRect tren cac diem mm do -> tam, goc, canh. (Lam o toa do mm, khong o toa do anh, nen chinh xac ca khi nhin xien.)
  4. Phan biet huong 180 do bang dau danh dau (cham den) o goc (-L/2 + 18, -W/2 + 18) cua phoi (chi hinh chu nhat khong du).
  5. Kiem tra tai chieu: IoU giua mat na du doan (tu the vua tim) voi mat na that; thap = bi che / tim sai.
  6. Kiem phoi nam trong vung khoan ([work_area], ban khuyen hoac chu nhat) bang luoi mau; de xuat dich phoi neu chua nam trong.
Gioi han: anh gia lap sach; camera that can chinh sang, hieu chuan noi tham (ban co) va ngoai tham (dau ArUco tren ban) truoc.
"""
from dataclasses import dataclass, field

import numpy as np

from . import camera_check as cck
from . import sim_camera as sc
from . import work_area as wa
from .config import read_ini

EDGE_MARGIN = 5.0          # mm, le giua phoi va mep vung khoan khi kiem "nam trong"
IOU_MIN = 0.90


@dataclass
class WorkpieceCfg:
    length: float = 150.0           # mm, canh dai (truc u). Nguoi dung 2026-12-10: tam thoi phoi 100 x 150 x 50 mm
    width: float = 100.0
    thickness: float = 50.0
    mark_off: float = 18.0          # mm, dau danh dau cach hai canh goc (-,-)


def load_workpiece():
    ini = read_ini()
    d = WorkpieceCfg()
    if not ini.has_section('workpiece'):
        return d
    s = ini['workpiece']
    return WorkpieceCfg(s.getfloat('length_mm', fallback=d.length), s.getfloat('width_mm', fallback=d.width),
                        s.getfloat('thickness_mm', fallback=d.thickness), s.getfloat('mark_off_mm', fallback=d.mark_off))


@dataclass
class WorkResult:
    found: bool
    x: float = 0.0
    y: float = 0.0
    theta_deg: float = 0.0
    corners: np.ndarray = None           # (4, 2) mm THUC, thu tu (-,-), (+,-), (+,+), (-,+) trong he phoi
    size_mm: tuple = (0.0, 0.0)
    iou: float = 0.0
    marker_ok: bool = False
    inside: bool = False
    inside_frac: float = 0.0
    shift_hint: tuple = None             # (dx, dy) mm de phoi nam tron trong vung, neu co
    in_view: bool = True
    notes: list = field(default_factory=list)
    image: np.ndarray = None

    def summary(self):
        if not self.found:
            return 'không thấy phôi: ' + '; '.join(self.notes)
        s = (f'phôi tại ({self.x:.1f}, {self.y:.1f}) mm, góc {self.theta_deg:.2f}°, cạnh {self.size_mm[0]:.1f} x {self.size_mm[1]:.1f} mm; '
             f'khớp mặt nạ IoU {self.iou:.3f}; ' + ('NẰM TRONG vùng khoan' if self.inside else f'CHƯA nằm trong vùng khoan ({self.inside_frac * 100:.0f}% diện tích trong)'))
        if self.shift_hint:
            s += f'; đề xuất dịch phôi ({self.shift_hint[0]:+.0f}, {self.shift_hint[1]:+.0f}) mm'
        return s + ('' if not self.notes else ' [' + '; '.join(self.notes) + ']')


# ------------------------------------------------------------------ vung khoan ----
def in_region(P, wc=None, margin=EDGE_MARGIN):
    """P (n, 2) mm THUC -> bool (n,): nam trong vung khoan, cach bien it nhat `margin` mm."""
    wc = wc or wa.load_cfg()
    P = np.atleast_2d(np.asarray(P, float))
    if wc.shape == 'annulus':
        r = np.hypot(P[:, 0], P[:, 1])
        xl, xr = wa.x_range(wc)
        return ((r >= wc.reach_rmin + margin) & (r <= wc.reach_rmax - margin) & (P[:, 1] >= wc.y_min + margin)
                & (P[:, 0] >= xl + margin) & (P[:, 0] <= xr - margin))
    c = wa.corners(wc)
    u, v = c[1] - c[0], c[3] - c[0]
    a = np.linalg.solve(np.column_stack([u, v]), (P - c[0]).T).T
    mu, mv = margin / np.linalg.norm(u), margin / np.linalg.norm(v)
    return (a[:, 0] >= mu) & (a[:, 0] <= 1 - mu) & (a[:, 1] >= mv) & (a[:, 1] <= 1 - mv)


def rect_samples(x, y, theta_deg, L, W, n=21):
    """Luoi diem tren phoi (bien + ben trong), mm THUC, (n*n, 2)."""
    uu, vv = np.meshgrid(np.linspace(-L / 2, L / 2, n), np.linspace(-W / 2, W / 2, n))
    R = sc.workpiece_frame(x, y, theta_deg)
    return (R @ np.column_stack([uu.ravel(), vv.ravel()]).T).T + np.array([x, y])


def check_inside(x, y, theta_deg, L, W, wc=None, search=100.0, step=5.0):
    """-> (nam tron trong?, ti le diem trong, de xuat dich (dx, dy) nho nhat de nam tron trong, hoac None)."""
    wc = wc or wa.load_cfg()
    ok = in_region(rect_samples(x, y, theta_deg, L, W), wc)
    if ok.all():
        return True, 1.0, None
    best = None
    for dx in np.arange(-search, search + 1e-6, step):
        for dy in np.arange(-search, search + 1e-6, step):
            if in_region(rect_samples(x + dx, y + dy, theta_deg, L, W, n=13), wc).all():
                d = np.hypot(dx, dy)
                if best is None or d < best[0]:
                    best = (d, dx, dy)
    return False, float(ok.mean()), None if best is None else (float(best[1]), float(best[2]))


# ------------------------------------------------------------------ thi giac ----
class WorkVision:
    """Camera 2 nhin vung khoan. Phoi duoc coi la co mat tren o z_top (= chieu cao gia [work_area] fixture_height_mm)."""

    def __init__(self, cc=None, wp=None, wc=None, icfg=None):
        self.cc = cc or cck.load_work_cfg()
        if self.cc is None:
            raise RuntimeError('config.ini khong co muc [camera_work] (camera 2 tat)')
        self.cam = sc.Camera(self.cc, icfg)
        self.wp = wp or load_workpiece()
        self.wc = wc or wa.load_cfg()
        self.z_top = self.wc.fixture_h

    def render(self, x, y, theta_deg, robot=None, cfg=None, q=None, extra=()):
        """Anh gia lap voi phoi that o (x, y, theta). robot / cfg / q tuy chon (ve robot o goc khop q, mac dinh khong ve)."""
        items = sc.scene_floor() + sc.scene_poles([cck.load_cfg(), self.cc]) + sc.scene_fixture(self.wc)
        if robot is not None:
            items += sc.scene_robot(robot, cfg, np.zeros(4) if q is None else q)
        items += sc.scene_workpiece(x, y, theta_deg, (self.wp.length, self.wp.width, self.wp.thickness), self.z_top, mark_off=self.wp.mark_off)
        return sc.render(items + list(extra), self.cam)

    def _plane_points(self, uv):
        """Pixel (n,2: u, v theo chi so pixel, tam = so nguyen) -> diem (n,2) tren mat phang z_top, mm THUC."""
        K, cam = self.cam.K, self.cam
        uu, vv = uv[:, 0] + 0.5, uv[:, 1] + 0.5                 # ve he "goc pixel" cua Camera.project
        d = (cam.f[None, :] + ((uu - K.cx) / K.fx)[:, None] * cam.right[None, :] - ((vv - K.cy) / K.fy)[:, None] * cam.up[None, :])
        t = (self.z_top - cam.O[2]) / d[:, 2]
        return (cam.O[None, :] + t[:, None] * d)[:, :2]

    def detect(self, img):
        import cv2
        res = WorkResult(False, image=img)
        mask = (img > 175).astype(np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        n, lab, st, _ = cv2.connectedComponentsWithStats(mask)
        if n < 2:
            res.notes.append('khong co vung sang (mat phoi)')
            return res
        i = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
        comp = (lab == i).astype(np.uint8)
        if st[i, cv2.CC_STAT_AREA] < 400:
            res.notes.append('vung sang qua nho')
            return res
        H, W = comp.shape
        x0, y0, w, h = st[i, 0], st[i, 1], st[i, 2], st[i, 3]
        if x0 <= 1 or y0 <= 1 or x0 + w >= W - 1 or y0 + h >= H - 1:
            res.in_view = False
            res.notes.append('phoi cham mep anh (co the nam ngoai tam nhin)')
        cnts, _ = cv2.findContours(comp, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        c = max(cnts, key=cv2.contourArea)[:, 0, :].astype(float)
        P = self._plane_points(c)
        (cx, cy), (rw, rh), ang = cv2.minAreaRect(P.astype(np.float32))
        # truc dai la u
        if rw >= rh:
            Lm, Wm, phi = rw, rh, ang
        else:
            Lm, Wm, phi = rh, rw, ang + 90.0
        # dau danh dau: vung toi nam TRONG mat nap phoi (lap day lo), vi tri tren mat phang z_top
        filled = np.zeros_like(comp)
        cv2.drawContours(filled, [c.astype(np.int32).reshape(-1, 1, 2)], -1, 1, -1)
        dark = ((img < 90) & (filled > 0)).astype(np.uint8)
        nd, ld, sd, cd = cv2.connectedComponentsWithStats(dark)
        mk = None
        if nd >= 2:
            j = 1 + int(np.argmax(sd[1:, cv2.CC_STAT_AREA]))
            if sd[j, cv2.CC_STAT_AREA] >= 10:
                mk = self._plane_points(cd[j:j + 1])[0]
        theta = phi
        res.marker_ok = mk is not None
        if mk is not None:
            best = None
            for cand in (phi, phi + 180.0):
                R = sc.workpiece_frame(0, 0, cand)
                uv = R.T @ (mk - np.array([cx, cy]))
                sc_ = (uv[0] < 0) + (uv[1] < 0)
                if best is None or sc_ > best[0]:
                    best = (sc_, cand)
            theta = best[1]
        else:
            res.notes.append('khong thay dau danh dau: huong co the lech 180 do')
        theta = (theta + 180.0) % 360.0 - 180.0
        R = sc.workpiece_frame(0, 0, theta)
        corners = (R @ np.array([[-Lm / 2, -Wm / 2], [Lm / 2, -Wm / 2], [Lm / 2, Wm / 2], [-Lm / 2, Wm / 2]]).T).T + np.array([cx, cy])
        res.found, res.x, res.y, res.theta_deg, res.corners, res.size_mm = True, float(cx), float(cy), float(theta), corners, (float(Lm), float(Wm))
        # kiem tra tai chieu: mat na du doan voi tu the vua tim (kich thuoc BIET truoc) vs mat na that
        pred = np.zeros_like(comp)
        Ls, Ws = self.wp.length, self.wp.width
        cr = (sc.workpiece_frame(0, 0, theta) @ np.array([[-Ls / 2, -Ws / 2], [Ls / 2, -Ws / 2], [Ls / 2, Ws / 2], [-Ls / 2, Ws / 2]]).T).T + np.array([cx, cy])
        u, v, _ = self.cam.project(np.column_stack([cr, np.full(4, self.z_top)]))
        cv2.fillConvexPoly(pred, np.round(np.column_stack([u - 0.5, v - 0.5])).astype(np.int32), 1)
        inter, union = int((pred & comp).sum()), int((pred | comp).sum())
        res.iou = inter / max(union, 1)
        if res.iou < IOU_MIN:
            res.notes.append(f'mat na khop kem (IoU {res.iou:.2f} < {IOU_MIN}): phoi bi che / sai kich thuoc / tim sai')
        if abs(Lm - Ls) > 4.0 or abs(Wm - Ws) > 4.0:
            res.notes.append(f'canh do {Lm:.1f} x {Wm:.1f} khac kich thuoc khai bao {Ls:g} x {Ws:g} (> 4 mm)')
        res.inside, res.inside_frac, res.shift_hint = check_inside(cx, cy, theta, Ls, Ws, self.wc)
        if not res.in_view and res.inside:                     # phoi bi cat boi mep anh: tu the do khong tin cay, khong duoc ket luan "trong vung"
            res.inside = False
            res.notes.append('phoi bi cat boi mep anh: khong ket luan trong vung')
        return res

    def observe(self, x, y, theta_deg, robot=None, cfg=None, q=None):
        img = self.render(x, y, theta_deg, robot, cfg, q)
        return self.detect(img)


# ------------------------------------------------------------------ doi toa do lo khoan ----
def holes_to_world(holes_uv, res):
    """holes_uv (n, 2) toa do lo trong he phoi (u, v) mm -> (n, 2) toa do THUC theo tu the da do."""
    R = sc.workpiece_frame(0, 0, res.theta_deg)
    return (R @ np.asarray(holes_uv, float).T).T + np.array([res.x, res.y])
