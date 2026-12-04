"""Vung lam viec khoan: gia hinh binh hanh (cao fixture_height) + khoi lam viec phia tren (z >= mat gia), y duong.

Toa do THUC (mm, Z len, mat ban z = 0). Mesh tra ve o he CAD cua GUI (cfg.from_world).
Muc [work_area] trong config.ini (khong co thi dung mac dinh):
  center_x_mm, center_y_mm : tam hinh binh hanh tren mat ban
  length_mm                : canh dai (huong rotate_deg so voi truc X)
  rotate_deg               : goc canh dai so voi truc X (do)
  width_mm                 : canh ngan, nghieng shear_deg so voi canh dai (90 = hinh chu nhat)
  shear_deg                : goc giua hai canh
  fixture_height_mm        : do cao gia (mat tren gia = mat phoi, z_top)
  volume_height_mm         : chieu cao khoi lam viec phia tren mat gia (mui khoan, cao an toan)
  reach_rmin_mm, reach_rmax_mm : vanh khuyen (tam = truc J1) ma mui dao thang dung toi duoc o z_top (ve de doi chieu)
  shape                    : rect (hinh binh hanh, mac dinh cu) hoac annulus (ban khuyen r_min..r_max, y >= y_min_mm, tam = truc J1)
  y_min_mm                 : (annulus) can duoi y cua ban khuyen
Che do annulus (2026-12-01): ban khuyen r 345..495, y >= 200: 1353 cm2; kiem IK + khoang cach mesh >= 20 mm luoi cực toa do: 0 / 495 loi (K2-K4 nho nhat 23,5 mm).
Kich thuoc mac dinh (394 x 88 = 347 cm2, tam (0, 399), trong vanh r 345..495) dung rang buoc khoang cach mesh >= 20 mm 2026-12-01 (q3 >= -36 + bang q4_floor): docs/vung_lam_viec.md.
Da kiem IK + khoang cach mesh >= 30 mm cac cap khong ke (K2-K4 nho nhat 23,5 mm) tai z_top + 30, z_top, z_top - 10, le 10 mm; chua kiem va cham voi gia, tren may.
"""
from dataclasses import dataclass

import numpy as np

from .config import read_ini

COLOR_FIXTURE = '#8d99a8'
COLOR_VOLUME = '#2ca02c'
COLOR_EDGE = '#1b6f1b'


@dataclass
class WorkCfg:
    enabled: bool = True
    cx: float = 0.0
    cy: float = 399.0
    length: float = 394.0
    width: float = 88.0
    shear_deg: float = 90.0
    rotate_deg: float = 0.0
    fixture_h: float = 100.0
    volume_h: float = 30.0
    reach_rmin: float = 345.0
    reach_rmax: float = 495.0
    shape: str = 'rect'
    y_min: float = 200.0


def load_cfg():
    ini = read_ini()
    if not ini.has_section('work_area'):
        return WorkCfg()
    s, d = ini['work_area'], WorkCfg()
    return WorkCfg(s.getboolean('enabled', fallback=d.enabled), s.getfloat('center_x_mm', fallback=d.cx),
                   s.getfloat('center_y_mm', fallback=d.cy), s.getfloat('length_mm', fallback=d.length),
                   s.getfloat('width_mm', fallback=d.width), s.getfloat('shear_deg', fallback=d.shear_deg), s.getfloat('rotate_deg', fallback=d.rotate_deg),
                   s.getfloat('fixture_height_mm', fallback=d.fixture_h), s.getfloat('volume_height_mm', fallback=d.volume_h),
                   s.getfloat('reach_rmin_mm', fallback=d.reach_rmin), s.getfloat('reach_rmax_mm', fallback=d.reach_rmax),
                   s.get('shape', fallback=d.shape).strip().lower(), s.getfloat('y_min_mm', fallback=d.y_min))


def _sector_pts(wc, n=48):
    """Ban khuyen y >= y_min: (4 dinh A, B, C, D, polygon (m, 2) nguoc chieu kim dong ho)."""
    ti, to = np.arcsin(min(1.0, wc.y_min / wc.reach_rmin)), np.arcsin(min(1.0, wc.y_min / wc.reach_rmax))
    A = np.array([wc.reach_rmin * np.cos(ti), wc.y_min])
    B = np.array([wc.reach_rmax * np.cos(to), wc.y_min])
    C = np.array([-B[0], wc.y_min])
    D = np.array([-A[0], wc.y_min])
    ao = np.linspace(to, np.pi - to, n)
    ai = np.linspace(np.pi - ti, ti, n)
    poly = np.vstack([A, B, np.column_stack([wc.reach_rmax * np.cos(ao), wc.reach_rmax * np.sin(ao)]), C, D,
                      np.column_stack([wc.reach_rmin * np.cos(ai), wc.reach_rmin * np.sin(ai)])])
    return np.array([A, B, C, D]), poly


def area_cm2(wc=None):
    """Dien tich vung khoan (cm2)."""
    wc = wc or load_cfg()
    if wc.shape == 'annulus':
        r0, r1, y0 = wc.reach_rmin, wc.reach_rmax, wc.y_min
        rs = np.linspace(r0, r1, 3001)
        r = (rs[:-1] + rs[1:]) / 2
        th = np.arcsin(np.minimum(1.0, y0 / r))
        return float(np.sum(np.where(r > y0, np.pi - 2 * th, np.pi) * r * np.diff(rs)) / 100.0)
    return wc.length * wc.width * np.sin(np.radians(wc.shear_deg)) / 100.0


def corners(wc=None):
    """-> (4, 2) toa do THUC 4 dinh (hinh binh hanh, nguoc chieu kim dong ho nhin tu tren; ban khuyen: A, B, C, D)."""
    wc = wc or load_cfg()
    if wc.shape == 'annulus':
        return _sector_pts(wc)[0]
    t = np.radians(wc.rotate_deg)
    u = np.array([np.cos(t), np.sin(t)])
    v = np.array([np.cos(t + np.radians(wc.shear_deg)), np.sin(t + np.radians(wc.shear_deg))])
    c = np.array([wc.cx, wc.cy])
    a, b = wc.length / 2 * u, wc.width / 2 * v
    return np.array([c - a - b, c + a - b, c + a + b, c - a + b])


def _prism(pts2, z0, z1):
    import pyvista as pv
    pts = np.vstack([np.column_stack([pts2, np.full(4, z0)]), np.column_stack([pts2, np.full(4, z1)])])
    g = pv.UnstructuredGrid(np.hstack([[8], np.arange(8)]), np.array([12]), pts)    # 12 = VTK_HEXAHEDRON
    return g.extract_surface(algorithm='dataset_surface').clean()


def _outline(pts2, z):
    import pyvista as pv
    p = np.column_stack([pts2, np.full(4, z)])
    return pv.lines_from_points(np.vstack([p, p[:1]]))


def _reach_ring(wc, n=91):
    """Vanh khuyen y >= 0 (nua tren), r trong [reach_rmin, reach_rmax], dat o z = fixture_height (mat phoi)."""
    import pyvista as pv
    a = np.linspace(0.0, np.pi, n)
    ring = lambda r: np.column_stack([r * np.cos(a), r * np.sin(a), np.full(n, wc.fixture_h)])
    pts = np.vstack([ring(wc.reach_rmin), ring(wc.reach_rmax)])
    faces = []
    for i in range(n - 1):
        faces += [4, i, i + 1, n + i + 1, n + i]
    return pv.PolyData(pts, np.array(faces))


def cad_(cfg, m):
    m = m.copy()
    m.points = cfg.from_world(np.asarray(m.points))
    return m


def _prism_poly(poly, z0, z1):
    import pyvista as pv
    n = len(poly)
    pts = np.column_stack([poly, np.full(n, z0)])
    face = np.hstack([[n], np.arange(n)])
    return pv.PolyData(pts, face).extrude((0.0, 0.0, z1 - z0), capping=True).clean()


def _outline_poly(poly, z):
    import pyvista as pv
    p = np.column_stack([poly, np.full(len(poly), z)])
    return pv.lines_from_points(np.vstack([p, p[:1]]))


def meshes_cad(cfg, wc=None):
    """-> [(ten, mesh he CAD, mau, do dac, la_duong)]: gia (khoi xam), khoi lam viec (xanh, mo) va vien, 4 diem goc."""
    import pyvista as pv
    wc = wc or load_cfg()
    c2 = corners(wc)
    zt, zv = wc.fixture_h, wc.fixture_h + wc.volume_h
    if wc.shape == 'annulus':
        poly = _sector_pts(wc)[1]
        out = [('wa_fixture', cad_(cfg, _prism_poly(poly, 0.0, zt)), COLOR_FIXTURE, 0.55, False),
               ('wa_volume', cad_(cfg, _prism_poly(poly, zt, zv)), COLOR_VOLUME, 0.18, False),
               ('wa_top_edge', cad_(cfg, _outline_poly(poly, zt)), COLOR_EDGE, 1.0, True),
               ('wa_vol_edge', cad_(cfg, _outline_poly(poly, zv)), COLOR_EDGE, 1.0, True)]
        for k in range(4):
            out.append((f'wa_post{k}', cad_(cfg, pv.Line((*c2[k], zt), (*c2[k], zv))), COLOR_EDGE, 1.0, True))
        return out

    def cad(m):
        m = m.copy()
        m.points = cfg.from_world(np.asarray(m.points))
        return m
    out = [('wa_fixture', cad(_prism(c2, 0.0, zt)), COLOR_FIXTURE, 0.55, False),
           ('wa_volume', cad(_prism(c2, zt, zv)), COLOR_VOLUME, 0.18, False),
           ('wa_top_edge', cad(_outline(c2, zt)), COLOR_EDGE, 1.0, True),
           ('wa_vol_edge', cad(_outline(c2, zv)), COLOR_EDGE, 1.0, True)]
    out.insert(0, ('wa_reach', cad(_reach_ring(wc)), '#1f77b4', 0.28, False))
    for k in range(4):
        out.append((f'wa_post{k}', cad(pv.Line((*c2[k], zt), (*c2[k], zv))), COLOR_EDGE, 1.0, True))
    return out
