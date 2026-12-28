"""Camera GIA LAP: ve anh tu mo hinh 3D (pyvista, off-screen) de cac module thi giac (vision_tool, vision_work) xu ly nhu anh that.

KHONG noi camera that. Tat ca so lieu camera (do phan giai, FOV, nhieu) la GIA DINH theo webcam Rapoo C260 (nguoi dung dong y
2026-12-10: tam thoi lay nhu C260, chua do thong so that); xem config.ini [camera_image]. Toa do THUC (mm, mat ban z = 0).

Mo hinh phang (don gian hoa, flat shading de do duoc do rong chinh xac):
  - mui khoan: truc dung, thanh khoan duong kinh d dai BIT_LEN, DAI KEP (collet nut, duong kinh NUT_D, GIA DINH) tren no,
    than spindle (SPINDLE_R) tren cung. Dai kep luon co (ca khi spindle trong) nen dung lam tham chieu ti le.
  - dao nam trong ga: chi ve THAN dao (hinh tru duong kinh STORED_D, cao STORED_H tren mieng lo); lo trong = dia den.
Anh tra ve la mang uint8 (H, W) xam (anh mau khong can cho cac thuat toan o day).
"""
from dataclasses import dataclass

import numpy as np
import pyvista as pv

from . import camera_check as cck
from . import tool_rack
from .config import read_ini

BIT_LEN = 35.0          # mm, phan thanh khoan nhin thay duoi dai kep (GIA DINH)
NUT_D = 24.0            # mm, duong kinh dai kep (collet nut) dung lam tham chieu ti le (GIA DINH)
NUT_H = 30.0            # mm, chieu cao dai kep (GIA DINH)
SPINDLE_R = 32.5        # mm, ban kinh than spindle (cung tool_change.SPINDLE_R)
STORED_D = 10.0         # mm, duong kinh than dao dang nam trong ga (GIA DINH)
STORED_H = 22.0         # mm, phan than dao nhin thay tren mieng lo (GIA DINH)

GRAY = dict(floor=0.20, rack=0.35, hole=0.02, pole=0.30, tool=0.95, nut=0.65, spindle=0.50, fixture=0.45, wp=0.78, robot=0.55, mark=0.05)


@dataclass
class ImageCfg:
    width: int = 1280           # px (GIA DINH, kieu C260; chua kiem thong so that)
    ssaa: int = 2               # ve phong to roi thu nho (INTER_AREA) de duoc do rong cap duoi-pixel
    noise_sigma: float = 1.5    # muc xam (0..255), nhieu cam bien
    blur_sigma: float = 0.6     # px, mo quang hoc
    seed: int = 0


def load_image_cfg():
    ini = read_ini()
    d = ImageCfg()
    if not ini.has_section('camera_image'):
        return d
    s = ini['camera_image']
    return ImageCfg(s.getint('width_px', fallback=d.width), s.getint('ssaa', fallback=d.ssaa),
                    s.getfloat('noise_sigma', fallback=d.noise_sigma), s.getfloat('blur_sigma_px', fallback=d.blur_sigma),
                    s.getint('seed', fallback=d.seed))


class Intrinsics:
    """Pinhole: fx = fy, diem anh chinh o giua. Chieu cao suy tu ti le tan(fov_v/2) / tan(fov_h/2)."""

    def __init__(self, cc, width):
        self.W = int(width)
        th, tv = np.tan(np.radians(cc.fov_h_deg / 2)), np.tan(np.radians(cc.fov_v_deg / 2))
        self.H = int(round(self.W * tv / th))
        self.fx = self.fy = (self.W / 2) / th
        self.cx, self.cy = self.W / 2, self.H / 2
        self.vfov_deg = float(np.degrees(2 * np.arctan((self.H / 2) / self.fy)))


class Camera:
    """Tu the + noi tham cua mot camera (CamCfg) -> chieu diem THUC <-> pixel, tia tu pixel."""

    def __init__(self, cc, icfg=None):
        self.cc = cc
        self.icfg = icfg or load_image_cfg()
        self.K = Intrinsics(cc, self.icfg.width)
        self.O = cck.lens_point(cc)
        R = cck.cam_frame(cc)
        self.f, self.up = R[:, 0], R[:, 2]
        self.right = np.cross(self.f, self.up)

    def project(self, P):
        """P (n,3) hoac (3,) THUC -> (u, v, do sau along truc quang) (cung hinh dang); sau <= 0 -> u,v = nan."""
        P = np.atleast_2d(np.asarray(P, float))
        d = P - self.O
        z = d @ self.f
        with np.errstate(divide='ignore', invalid='ignore'):
            u = self.K.cx + self.K.fx * (d @ self.right) / z
            v = self.K.cy - self.K.fy * (d @ self.up) / z
        bad = z <= 1e-6
        u[bad], v[bad] = np.nan, np.nan
        return u, v, z

    def ray(self, u, v):
        """Pixel (u, v) -> (goc O, huong don vi) THUC."""
        d = self.f + ((u - self.K.cx) / self.K.fx) * self.right - ((v - self.K.cy) / self.K.fy) * self.up
        return self.O, d / np.linalg.norm(d)

    def pixel_to_plane(self, u, v, z0):
        """Giao tia pixel voi mat phang z = z0 -> diem THUC (3,) hoac None neu tia khong cat phia truoc."""
        o, d = self.ray(u, v)
        if abs(d[2]) < 1e-9:
            return None
        t = (z0 - o[2]) / d[2]
        return None if t <= 0 else o + t * d

    def mm_per_px(self, depth):
        return depth / self.K.fx


# ------------------------------------------------------------------ dung canh (THUC) ----
def _cyl(p_bottom, r, h, res=48):
    return pv.Cylinder(center=(p_bottom[0], p_bottom[1], p_bottom[2] + h / 2), direction=(0, 0, 1), radius=r, height=h, resolution=res)


def _box(c, half, R=None):
    m = pv.Cube(center=(0, 0, 0), x_length=2 * half[0], y_length=2 * half[1], z_length=2 * half[2])
    M = np.eye(4)
    M[:3, :3] = np.eye(3) if R is None else R
    M[:3, 3] = c
    m.transform(M, inplace=True)
    return m


def scene_floor():
    return [('floor', pv.Plane(center=(0, 0, -0.5), direction=(0, 0, 1), i_size=3000, j_size=3000), GRAY['floor'])]


def scene_poles(cams):
    out = []
    for cc in cams:
        for name, c, half, R in cck.obbs_world(cc):
            out.append((f'{name}_{cc.cam_x:.0f}', _box(c, half, R), GRAY['pole']))
    return out


def scene_rack(occupied=(), rc=None):
    """4 khoi ga + dia den tai mieng lo + than dao o cac lo trong `occupied` (chi so 0..3)."""
    rc = rc or tool_rack.load_cfg()
    a = np.radians(rc.rot_deg)
    R = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1.0]])
    mouths = tool_rack.hole_mouths(rc, all_holes=True)       # hinh khoi ga that: van ve lo thu 4 (trong)
    sx, sy, sz = tool_rack.RACK_SIZE[0], tool_rack.RACK_SIZE[1] / 4.0, tool_rack.RACK_SIZE[2]
    out = []
    for k, m in enumerate(mouths):
        out.append((f'rack{k}', _box((m[0], m[1], sz / 2), (sx / 2, sy / 2, sz / 2), R), GRAY['rack']))
        out.append((f'hole{k}', pv.Disc(center=(m[0], m[1], m[2] + 0.2), inner=0.0, outer=tool_rack.HOLE_D_MOUTH / 2, normal=(0, 0, 1), c_res=48), GRAY['hole']))
        if k in set(occupied):
            out.append((f'stored{k}', _cyl((m[0], m[1], m[2] - 5.0), STORED_D / 2, STORED_H + 5.0), GRAY['tool']))
    return out


def scene_spindle(tip, diameter=None, bit_len=BIT_LEN):
    """Spindle voi mui tai `tip` (diem THUC cuoi cung cua thanh khoan, z thap nhat). diameter None = khong co dao (chi dai kep)."""
    tip = np.asarray(tip, float)
    z_nut = tip[2] + bit_len
    out = []
    if diameter is not None:
        out.append(('bit', _cyl((tip[0], tip[1], tip[2]), diameter / 2, bit_len, res=24), GRAY['tool']))
    out.append(('nut', _cyl((tip[0], tip[1], z_nut), NUT_D / 2, NUT_H), GRAY['nut']))
    out.append(('spindle', _cyl((tip[0], tip[1], z_nut + NUT_H), SPINDLE_R, 90.0), GRAY['spindle']))
    return out


# ------------------------------------------------------------------ ve anh ----
def render(items, cam, background=0.20, extra_points=()):
    """items = [(ten, mesh THUC, muc xam 0..1)] -> anh xam uint8 (H, W) da thu nho INTER_AREA, them mo + nhieu theo ImageCfg."""
    import cv2
    ic, K = cam.icfg, cam.K
    s = max(1, ic.ssaa)
    pl = pv.Plotter(off_screen=True, window_size=(K.W * s, K.H * s))
    pl.set_background([background] * 3)
    for name, mesh, g in items:
        pl.add_mesh(mesh, color=[g, g, g], lighting=False, smooth_shading=False, show_edges=False)
    pl.camera.position = tuple(cam.O)
    pl.camera.focal_point = tuple(cam.O + cam.f * 500.0)
    pl.camera.up = tuple(cam.up)
    pl.camera.view_angle = K.vfov_deg
    pl.camera.clipping_range = (5.0, 6000.0)
    img = pl.screenshot(return_img=True)
    pl.close()
    g = img[..., :3].astype(np.float32).mean(axis=2)
    if s > 1:
        g = cv2.resize(g, (K.W, K.H), interpolation=cv2.INTER_AREA)
    if ic.blur_sigma > 0:
        g = cv2.GaussianBlur(g, (0, 0), ic.blur_sigma)
    if ic.noise_sigma > 0:
        g = g + np.random.default_rng(ic.seed).normal(0.0, ic.noise_sigma, g.shape).astype(np.float32)
    return np.clip(g, 0, 255).astype(np.uint8)


# ------------------------------------------------------------------ robot, gia, phoi (camera 2) ----
_ROBOT_CACHE = {}


def scene_robot(robot, cfg, q_joint):
    """Mesh CAD robot (bo de / ban) o goc khop THUC q_joint (rad), doi sang he THUC (lat Y theo cfg.y_sign). Mau xam phang."""
    from .cad_model import load_link_meshes
    key = id(robot)
    if key not in _ROBOT_CACHE:
        _ROBOT_CACHE[key] = load_link_meshes(robot, cfg.cad_pose)
    Ts = robot.frames(cfg.joint_to_dh(np.asarray(q_joint, float)))
    F = np.array([1.0, cfg.y_sign, 1.0])
    out = []
    for name, fr, _, _, m in _ROBOT_CACHE[key]:
        if fr < 1 and name in ('bottom', 'BASE'):
            continue                                                 # ban ve rieng (scene_floor)
        mm = m.copy().transform(Ts[fr], inplace=False)
        mm.points = np.asarray(mm.points) * F
        out.append((f'robot_{name}', mm, GRAY['robot']))
    return out


def scene_fixture(wc=None):
    """Gia khoan (ban khuyen hoac hinh chu nhat theo [work_area]) cao fixture_h, mat tren xam, o he THUC."""
    from . import work_area as wa
    wc = wc or wa.load_cfg()
    poly = wa._sector_pts(wc)[1] if wc.shape == 'annulus' else wa.corners(wc)
    n = len(poly)
    pts = np.column_stack([poly, np.zeros(n)])
    m = pv.PolyData(pts, np.hstack([[n], np.arange(n)])).extrude((0.0, 0.0, wc.fixture_h - 0.6), capping=True).clean()
    return [('fixture', m, GRAY['fixture'])]


def workpiece_frame(x, y, theta_deg):
    a = np.radians(theta_deg)
    return np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])


def scene_workpiece(x, y, theta_deg, size, z_top, marker=True, mark_r=8.0, mark_off=18.0):
    """Phoi hinh chu nhat size = (dai L theo u, rong W theo v, cao) co mat tren o z_top (sat mat gia), tam (x, y), truc u lech theta so voi +x.
    Mat tren sang, thanh ben toi hon, dau danh dau (cham den) o goc (u, v) = (-L/2 + mark_off, -W/2 + mark_off) de phan biet huong."""
    L, W, Hh = size
    R = workpiece_frame(x, y, theta_deg)
    out = []

    def world(u, v, z):
        p = R @ np.array([u, v]) + np.array([x, y])
        return [p[0], p[1], z]
    top = pv.PolyData(np.array([world(-L / 2, -W / 2, z_top), world(L / 2, -W / 2, z_top), world(L / 2, W / 2, z_top), world(-L / 2, W / 2, z_top)]),
                      np.array([4, 0, 1, 2, 3]))
    sid = []
    for (u0, v0), (u1, v1) in (((-L / 2, -W / 2), (L / 2, -W / 2)), ((L / 2, -W / 2), (L / 2, W / 2)),
                               ((L / 2, W / 2), (-L / 2, W / 2)), ((-L / 2, W / 2), (-L / 2, -W / 2))):
        pp = np.array([world(u0, v0, z_top - Hh), world(u1, v1, z_top - Hh), world(u1, v1, z_top - 0.2), world(u0, v0, z_top - 0.2)])
        sid.append(pv.PolyData(pp, np.array([4, 0, 1, 2, 3])))
    out.append(('wp_top', top, GRAY['wp']))
    for i, s in enumerate(sid):
        out.append((f'wp_side{i}', s, 0.60))
    if marker:
        c = world(-L / 2 + mark_off, -W / 2 + mark_off, z_top + 0.3)
        out.append(('wp_mark', pv.Disc(center=tuple(c), inner=0.0, outer=mark_r, normal=(0, 0, 1), c_res=32), GRAY['mark']))
    return out
