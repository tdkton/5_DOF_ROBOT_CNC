"""Ga dao 4 lo (man (1)/Ga_dao.STEP, 1 khoi) dat tren ban: mesh + toa do mieng 4 lo dao.

Toa do THUC (mm, Z len, mat ban z = 0, truc Y theo config.ini [coordinate_frame] flip_y). Mesh tra ve o he CAD cua GUI
(cfg.from_world). Ga dai theo Y, mat duoi nam tren mat ban. Do tu mesh STEP 2026-12-22 (thay cum cu Assem_Ga_Dao_4c):
  - bao 41 (X) x 203 (Y) x 125,5 (Z); 4 lo buoc 50 mm theo Y, tam lo X = 0 (bao X -20..21);
  - mieng lo o mat tren (cao 125,5 so voi mat duoi; cu 120,5), mieng d ~ 24, co hep d ~ 20,5.
  - XY giu nhu ga cu (tam bao cum dat tai center); lo lech <= 0,15 mm so voi vi tri lo cu.
Ga cu: CAD_Design/Assem_Ga_Dao_4c.STEP (45 x 203,3 x 120,5; mieng d 28,2). Ban code cu: _backup/truoc_doi_ga_2026-12-22/.
Tuy chon [tool_rack] trong config.ini (neu co): center_x_mm, center_y_mm, rotate_deg, enabled. Mac dinh: tam (450, 0), khong quay.
"""
from dataclasses import dataclass

import numpy as np

from .config import N_SLOT, ROOT, read_ini

STEP_FILE = ROOT.parent / 'man (1)' / 'Ga_dao.STEP'
CACHE = ROOT / 'assets' / 'cache' / 'Ga_dao.glb'
COLOR = '#c98a3b'

# --- do tu mesh STEP (he cua file STEP, mm) ---
STEP_X_CENTER = 0.0               # tam lo theo X (bao X -20..21)
STEP_Y_RANGE = (-175.0, 28.0)     # Y nho nhat / lon nhat cua ca ga
STEP_Z_BOTTOM = -80.5             # mat duoi ga
HOLE_STEP_Y = (-150.0, -100.0, -50.0, 0.0)      # Y tam lo theo STEP (Y tang): 4 lo cua KHOI GA THAT (hinh, va cham); chi N_SLOT lo dau duoc dung
HOLE_Z_LOCAL = 125.5              # mieng lo (mat tren) cao hon mat duoi (mm)
HOLE_D_MOUTH, HOLE_D_NECK = 24.0, 20.5
RACK_SIZE = (42.0, 203.0, 125.5)  # X, Y, Z (truoc khi quay); X 42 = bao 41 + 2 x 0,5 lech tam (hop va cham phu kin)


@dataclass
class RackCfg:
    enabled: bool = True
    cx: float = 450.0             # tam cum (X thuc, mm)
    cy: float = 0.0               # tam cum (Y thuc, mm)
    rot_deg: float = 0.0          # quay quanh Z (do), 0 = dai theo Y


def load_cfg():
    ini = read_ini()
    if not ini.has_section('tool_rack'):
        rc = RackCfg()
    else:
        s = ini['tool_rack']
        rc = RackCfg(s.getboolean('enabled', fallback=True), s.getfloat('center_x_mm', fallback=450.0),
                     s.getfloat('center_y_mm', fallback=0.0), s.getfloat('rotate_deg', fallback=0.0))
    from . import yaml_cfg                                   # config.yaml [tool_change] rack_* (null = giu config.ini)
    y = yaml_cfg.load().tool_change
    if y.rack_center_x_mm is not None:
        rc.cx = float(y.rack_center_x_mm)
    if y.rack_center_y_mm is not None:
        rc.cy = float(y.rack_center_y_mm)
    if y.rack_rotate_deg is not None:
        rc.rot_deg = float(y.rack_rotate_deg)
    return rc


def _place(rc):
    """Ma tran 4x4: toa do STEP -> toa do THUC (mm)."""
    a = np.radians(rc.rot_deg)
    R = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1.0]])
    yc = (STEP_Y_RANGE[0] + STEP_Y_RANGE[1]) / 2
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.array([rc.cx, rc.cy, 0.0]) - R @ np.array([STEP_X_CENTER, yc, STEP_Z_BOTTOM])
    return T


def hole_mouths(rc=None, all_holes=False):
    """-> (N_SLOT, 3) toa do THUC tam mieng cac lo DANG DUNG G1..G3 (voi quay 0: lo 1 co Y thuc nho nhat).
    all_holes=True: ca lo thu 4 khong dung (khoi ga that van co lo do) - chi de VE hinh."""
    rc = rc or load_cfg()
    T = _place(rc)
    pts = np.array([[STEP_X_CENTER, y, STEP_Z_BOTTOM + HOLE_Z_LOCAL, 1.0] for y in (HOLE_STEP_Y if all_holes else HOLE_STEP_Y[:N_SLOT])])
    return (pts @ T.T)[:, :3]


def load_meshes(cfg, rc=None):
    """-> [(ten, pyvista mesh he CAD)] moi node STEP 1 mesh (Ga_dao: 1 node -> rack_1). Chuyen STEP -> GLB lan dau (cache assets/cache)."""
    import cascadio
    import pyvista as pv
    import trimesh

    rc = rc or load_cfg()
    CACHE.parent.mkdir(parents=True, exist_ok=True)
    if not CACHE.exists() or CACHE.stat().st_mtime < STEP_FILE.stat().st_mtime:
        cascadio.step_to_glb(str(STEP_FILE), str(CACHE), tol_linear=0.05, tol_angular=0.3)
    sc = trimesh.load(CACHE)
    T = _place(rc)
    F = np.diag([1.0, cfg.y_sign, 1.0, 1.0])                  # he thuc -> he CAD (lat Y)
    out = []
    for k, node in enumerate(sorted(sc.graph.nodes_geometry, key=lambda n: n[-1])):
        M, g = sc.graph[node]
        m = sc.geometry[g].copy()
        m.apply_transform(M)
        m.apply_scale(1000.0)                                  # m -> mm
        m.apply_transform(F @ T)
        out.append((f'rack_{k + 1}', pv.wrap(m)))
    return out
