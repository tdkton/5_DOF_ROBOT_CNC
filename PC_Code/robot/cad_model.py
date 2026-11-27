"""Mesh CAD tung part, gan vao he toa do DH cua khau chua no.

Mesh luu o toa do the gioi (tu the lap rap). Doi sang he khau i mot lan:
    v_khau = inv(T0i(q_cad)) * v_the_gioi
Moi buoc mo phong chi can dat ma tran T0i(q) cho actor (GPU tu bien doi dinh).
Danh sach part + he khau + mau doc tu assets/cad_report.json (do tools/build_cad_assets.py tao).
"""
import json

import numpy as np
import pyvista as pv

from .config import REPORT_FILE, ROOT

MESH_DIR = ROOT / 'assets' / 'meshes'


def load_link_meshes(robot, cad_pose):
    """-> [(ten part, chi so he, mau, do mo, mesh trong he khau)]."""
    parts = json.loads(REPORT_FILE.read_text(encoding='utf-8'))['parts']
    Ts = robot.frames(cad_pose)
    out = []
    for p in parts:
        m = pv.read(MESH_DIR / p['file'])
        m.transform(np.linalg.inv(Ts[p['frame']]), inplace=True)
        out.append((p['part'], p['frame'], p['color'], p['opacity'], m))
    return out


TABLE_PART = 'bottom'                # ten part ban trong CAD (config.ini [cad_model] attached: bottom > BASE)
TABLE_COLOR = '#d8c7a6'


def apply_table(meshes, cfg):
    """Thay part ban trong CAD bang hop theo config.ini [table] (mat tren z = 0, tam theo toa do thuc).
    Khau 0 = he the gioi (T00 = I) nen hop dung toa do CAD truc tiep. cfg.table None -> giu nguyen."""
    if not cfg.table:
        return meshes
    sx, sy, th, cx, cy = cfg.table
    c = cfg.from_world([cx, cy, 0.0])
    box = pv.Box(bounds=(c[0] - sx / 2, c[0] + sx / 2, c[1] - sy / 2, c[1] + sy / 2, -th, 0.0))
    out = [m for m in meshes if m[0] != TABLE_PART]
    out.append(('table', 0, TABLE_COLOR, 1.0, box))
    return out
