"""Cum 4 ga dao (CAD_Design/Assem_Ga_Dao_4c.STEP) dat tren ban: mesh + toa do mieng 4 lo dao.

Toa do THUC (mm, Z len, mat ban z = 0, truc Y theo config.ini [coordinate_frame] flip_y). Mesh tra ve o he CAD cua GUI
(cfg.from_world). Cum ga dai theo Y, mat duoi nam tren mat ban. Do tu mesh STEP (xem docs/ga_dao.md muc 2):
  - 4 ga giong het nhau, moi ga 45 (X) x 53,3 (Y) x 120,5 (Z), buoc 50 mm theo Y;
  - mieng lo nam o mat tren ga (cao 120,5), tam giua theo X, cach mep Y nho 25,0 mm; mieng loe d ~ 28, co cho hep d ~ 20.
Tuy chon [tool_rack] trong config.ini (neu co): center_x_mm, center_y_mm, rotate_deg, enabled. Mac dinh: tam (450, 0), khong quay.
"""
from dataclasses import dataclass

import numpy as np

from .config import ROOT, read_ini

STEP_FILE = ROOT.parent / 'CAD_Design' / 'Assem_Ga_Dao_4c.STEP'
CACHE = ROOT / 'assets' / 'cache' / 'Assem_Ga_Dao_4c.glb'
COLOR = '#c98a3b'

# --- do tu mesh STEP (he cua file STEP, mm) ---
STEP_X_CENTER = -69.23            # tam ga theo X = tam lo
STEP_Y_RANGE = (31.67, 234.97)    # Y nho nhat / lon nhat cua ca cum
STEP_Z_BOTTOM = 37.74             # mat duoi ga
HOLE_STEP_Y = (56.67, 106.67, 156.67, 206.67)   # Y tam lo theo STEP (4 ga, Y tang)
HOLE_Z_LOCAL = 120.5              # mieng lo cao hon mat duoi (mm)
HOLE_D_MOUTH, HOLE_D_NECK = 28.2, 19.96
RACK_SIZE = (45.0, 203.3, 120.5)  # X, Y, Z (cum, truoc khi quay)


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


def hole_mouths(rc=None):
    """-> (4, 3) toa do THUC tam mieng lo 1..4 (voi quay 0: lo 1 co Y thuc nho nhat, lo 4 lon nhat)."""
    rc = rc or load_cfg()
    T = _place(rc)
    pts = np.array([[STEP_X_CENTER, y, STEP_Z_BOTTOM + HOLE_Z_LOCAL, 1.0] for y in HOLE_STEP_Y])
    return (pts @ T.T)[:, :3]


def load_meshes(cfg, rc=None):
    """-> [(ten, pyvista mesh he CAD)] cho 4 ga. Chuyen STEP -> GLB lan dau (cache trong assets/cache)."""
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
