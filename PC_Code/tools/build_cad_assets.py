"""STEP lap rap SolidWorks -> mesh tung khau + do truc khop -> tham so DH -> ghi vao config.ini.

main.py tu chay buoc nay khi doi [cad_model] step_file hoac file STEP thay doi. Chay tay:
    .venv\\Scripts\\python.exe tools\\build_cad_assets.py

Ten part trong STEP khai bao o config.ini [cad_model]:
    joint_parts : 5 part noi tiep qua J1..J4 (de, khau 1..4)
    attached    : part gan cung vao mot part khac  (ten_part > part_goc)
    tool_part   : part dung cu = spindle (truc dai nhat cua no = truc dung cu, gan cung khau 4)
Ket qua:
    assets/meshes/*.vtp        mesh tung part, toa do the gioi (mm, Z len, goc = truc de tai day de)
    assets/cad_report.json     truc khop, tham so DH, tu the CAD, file STEP da dung
"""
import json
import re
import sys
from pathlib import Path

import cascadio
import numpy as np
import pyvista as pv
import trimesh
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from robot import config as rconfig  # noqa: E402
from robot.kinematics import Robot  # noqa: E402

ASSETS = ROOT / 'assets'
REPORT = ASSETS / 'cad_report.json'
COLORS = ['#8a8f98', '#e8a33d', '#3f6fd8', '#3fa45b', '#d64545', '#8e5bc8', '#e8c43d', '#5bb5c8']


# ------------------------------------------------------------- doc STEP ----
def occurrence_names(step_text):
    """NAUOxx -> ten part con (bang NEXT_ASSEMBLY_USAGE_OCCURRENCE cua STEP)."""
    ent = dict(re.findall(r'(#\d+)\s*=\s*([A-Z_]+\s*\([^;]*);', step_text))

    def name(pd):
        form = re.findall(r'#\d+', ent[pd])[0]
        prod = re.findall(r'#\d+', ent[form])[0]
        return re.findall(r"'([^']*)'", ent[prod])[0]

    pat = r"NEXT_ASSEMBLY_USAGE_OCCURRENCE\s*\(\s*'(NAUO\d+)'[^#]*(#\d+),\s*(#\d+)"
    return {n: name(child) for n, _, child in re.findall(pat, step_text)}


def load_parts(step):
    """-> {ten part cap 1 cua lap rap: trimesh (mm, toa do CAD)}."""
    glb = ASSETS / 'cache' / (step.stem + '.glb')
    glb.parent.mkdir(parents=True, exist_ok=True)
    if not glb.exists() or glb.stat().st_mtime < step.stat().st_mtime:
        print('  chuyen STEP -> GLB ...', flush=True)
        cascadio.step_to_glb(str(step), str(glb), tol_linear=0.05, tol_angular=0.3)
    names = occurrence_names(step.read_text(encoding='latin-1'))
    sc = trimesh.load(glb)
    par = sc.graph.transforms.parents
    root = next(c for c, p in par.items() if p == sc.graph.base_frame)   # nut lap rap goc
    parts = {}
    for node in sc.graph.nodes_geometry:
        top = node
        while par.get(top) != root:
            top = par[top]
        T, g = sc.graph[node]
        m = sc.geometry[g].copy()
        m.apply_transform(T)
        m.apply_scale(1000.0)                                   # m -> mm
        parts.setdefault(names[top.split('_')[0]], []).append(m)
    return {k: trimesh.util.concatenate(v) for k, v in parts.items()}


# ------------------------------------------------------------ do truc khop ----
def fit_ring(c, axis=None):
    """Mat phang + duong tron qua vung tiep xuc -> (huong truc, tam)."""
    mu = c.mean(0)
    if axis is None:
        axis = np.linalg.eigh(np.cov((c - mu).T))[1][:, 0]
    axis = axis / np.linalg.norm(axis)
    u = np.cross(axis, [1, 0, 0] if abs(axis[0]) < 0.9 else [0, 1, 0])
    u /= np.linalg.norm(u)
    v = np.cross(axis, u)
    x, y = (c - mu) @ u, (c - mu) @ v
    s = np.linalg.lstsq(np.c_[2 * x, 2 * y, np.ones_like(x)], x**2 + y**2, rcond=None)[0]
    return axis, mu + s[0] * u + s[1] * v


def axis_center(mesh, n, guess, radius=80.0, cell=0.5):
    """Tam truc quay (huong n) gan 'guess', tim tu cac mat tru (lo, bac, truc) quanh khop.

    Moi mat co phap tuyen vuong goc n la mot duong thang di qua tam cua mat tru chua no ->
    bo phieu (Hough) tim diem co nhieu duong di qua nhat, roi tinh chinh bang binh phuong toi thieu.
    Chinh xac hon fit_ring khi vung tiep xuc giua 2 khau khong phai mot vanh tron phang.
    """
    n = n / np.linalg.norm(n)
    u = np.cross(n, [1, 0, 0] if abs(n[0]) < 0.9 else [0, 1, 0])
    u /= np.linalg.norm(u)
    v = np.cross(n, u)
    c, N, A = mesh.triangles_center, mesh.face_normals, mesh.area_faces
    P, D = np.c_[(c - guess) @ u, (c - guess) @ v], np.c_[N @ u, N @ v]
    dn = np.linalg.norm(D, axis=1)
    keep = (np.abs(N @ n) < 0.05) & (dn > 0.5) & (np.linalg.norm(P, axis=1) < radius)
    P, D, A = P[keep], D[keep] / dn[keep, None], A[keep]
    s = np.arange(-radius, radius, cell / 2)
    pts = (P[:, None, :] + s[None, :, None] * D[:, None, :]).reshape(-1, 2)
    w = np.repeat(A, len(s))
    ok = np.all(np.abs(pts) < radius, axis=1)
    H, xe, ye = np.histogram2d(pts[ok, 0], pts[ok, 1], bins=int(2 * radius / cell),
                               range=[[-radius, radius]] * 2, weights=w[ok])
    i, j = np.unravel_index(H.argmax(), H.shape)
    c0 = np.array([(xe[i] + xe[i + 1]) / 2, (ye[j] + ye[j + 1]) / 2])
    for tol in (2.0, 0.5, 0.2):
        m = np.abs(D[:, 0] * (c0[1] - P[:, 1]) - D[:, 1] * (c0[0] - P[:, 0])) < tol
        Nl, wt = np.c_[-D[m, 1], D[m, 0]], np.sqrt(A[m])[:, None]
        c0 = np.linalg.lstsq(Nl * wt, (Nl * P[m]).sum(1, keepdims=True) * wt, rcond=None)[0].ravel()
    return guess + c0[0] * u + c0[1] * v


def rot_to_z(a):
    """Ma tran quay nho nhat dua vector don vi a ve +Z."""
    z = np.array([0, 0, 1.0])
    v, c = np.cross(a, z), a @ z
    if np.linalg.norm(v) < 1e-9:
        return np.eye(3) if c > 0 else np.diag([1.0, -1, -1])
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K / (1 + c)


def measure(parts, chain, tool):
    need = set(chain) | {tool}
    pts = {k: trimesh.sample.sample_surface(parts[k], 300000, seed=0)[0] for k in need}   # co dinh -> lan nao cung ra cung so

    def contact(a, b, tol=0.4):
        d, _ = cKDTree(pts[b]).query(pts[a], distance_upper_bound=tol)
        c = pts[a][d < tol]
        if len(c) < 20:
            raise SystemExit(f'{a} va {b} khong tiep xuc - kiem tra joint_parts trong config.ini')
        return c

    up, J1 = fit_ring(contact(chain[0], chain[1]))
    if (parts[chain[1]].centroid - parts[chain[0]].centroid) @ up < 0:
        up = -up                                                 # truc J1 huong tu de len khau 1
    n, J3 = fit_ring(contact(chain[2], chain[3]))                # J2, J3, J4 song song
    _, J2 = fit_ring(contact(chain[1], chain[2]), n)
    _, J4 = fit_ring(contact(chain[3], chain[4]), n)
    # tinh chinh tam truc bang mat tru cua ca 2 khau quanh khop (vong tiep xuc co the lech tam)
    Js = []
    for k, (J, a, b) in enumerate(((J2, 1, 2), (J3, 2, 3), (J4, 3, 4)), start=2):
        both = trimesh.util.concatenate([parts[chain[a]], parts[chain[b]]])
        c = axis_center(both, n, axis_center(both, n, J, radius=90.0), radius=60.0)
        off = np.linalg.norm((c - J) - n * ((c - J) @ n))
        print(f'  J{k}: tam truc tinh chinh lech {off:.2f} mm so voi vong tiep xuc')
        Js.append(c)
    J2, J3, J4 = Js
    v = parts[tool].vertices
    mu = v.mean(0)
    t = np.linalg.eigh(np.cov((v - mu).T))[1][:, 2]             # truc dai nhat cua dung cu
    if (mu - J4) @ t < 0:
        t = -t
    tip = mu + t * ((v - mu) @ t).max()                          # dau mut, nam tren truc dung cu
    # he the gioi: Z = truc J1 (len), goc = truc J1 tai day de, X/Y giu huong CAD nhieu nhat co the
    R = rot_to_z(up)
    origin = J1 + up * ((parts[chain[0]].vertices - J1) @ up).min()
    W = lambda p: (np.asarray(p) - origin) @ R.T
    return dict(R=R, origin=origin, n=n @ R.T, t=t @ R.T,
                J=[W(J1), W(J2), W(J3), W(J4)], tip=W(tip))


def derive(m):
    """Truc khop (he the gioi) -> tham so DH (mm) + tu the CAD q_cad (do)."""
    _, J2, J3, J4 = m['J']
    tip, t, n = m['tip'], m['t'], m['n']
    z = np.array([0, 0, 1.0])
    x1 = np.cross(z, n)
    x1 /= np.linalg.norm(x1)
    if J2 @ x1 < 0 or (abs(J2 @ x1) < 1 and (tip - J2) @ x1 < 0):
        x1 = -x1                                                 # x1: tu truc de huong ve vai
    z1 = np.cross(x1, z)
    rad = lambda p: np.array([p @ x1, p[2]])                     # toa do trong mat phang tay
    ang = lambda v: np.degrees(np.arctan2(v[1], v[0]))
    t2 = np.array([t @ x1, t[2]])
    d, u = rad(tip) - rad(J4), t2 / np.linalg.norm(t2)
    e4 = abs(d[0] * u[1] - d[1] * u[0])                          # lech truc dung cu - truc J4
    P = dict(d1=J2[2], a1=J2 @ x1, a2=np.linalg.norm(rad(J3) - rad(J2)), d2=tip @ z1,
             a3=np.linalg.norm(rad(J4) - rad(J3)), d_tool=(tip - J4) @ t)
    q2, q23, psi = ang(rad(J3) - rad(J2)), ang(rad(J4) - rad(J3)), ang(t2)
    q_cad = [np.degrees(np.arctan2(x1[1], x1[0])), q2, q23 - q2, psi - q23]
    return P, q_cad, e4


# ----------------------------------------------------------------- chinh ----
def build(cfg_path=rconfig.CONFIG_FILE):
    cad = rconfig.read_ini(cfg_path)['cad_model']
    step = (ROOT / cad['step_file']).resolve()
    if not step.exists():
        raise SystemExit(f'khong tim thay {step}')
    chain = [s.strip() for s in cad['joint_parts'].split(',')]
    attached = dict(tuple(s.strip() for s in a.split('>')) for a in cad.get('attached', '').split(',') if '>' in a)
    tool = cad['tool_part'].strip()
    print('doc', step, flush=True)
    parts = load_parts(step)
    missing = [k for k in chain + list(attached) + [tool] if k not in parts]
    if missing:
        raise SystemExit(f'khong co part {missing} trong STEP. Cac part co: {sorted(parts)}')

    m = measure(parts, chain, tool)
    P, q_cad, e4 = derive(m)
    frame_of = {k: i for i, k in enumerate(chain)}
    for k, base in attached.items():
        frame_of[k] = frame_of[base]
    # luu mesh (toa do the gioi)
    out = ASSETS / 'meshes'
    out.mkdir(parents=True, exist_ok=True)
    for f in out.glob('*.vtp'):
        f.unlink()
    manifest = []
    for k, i in frame_of.items():
        mesh = parts[k].copy()
        mesh.apply_translation(-m['origin'])
        mesh.apply_transform(np.r_[np.c_[m['R'], np.zeros(3)], [[0, 0, 0, 1]]])
        fname = re.sub(r'[^\w-]+', '_', k) + '.vtp'
        pv.wrap(mesh).clean().save(out / fname)
        manifest.append(dict(part=k, file=fname, frame=i, color=COLORS[len(manifest) % len(COLORS)],
                             opacity=0.35 if k in attached and attached[k] == chain[0] else 1.0))
        print(f'  {k:28s} -> he {i}  ({len(mesh.faces)} tam giac)')

    # kiem chung: FK(q_cad) trung mui dung cu + huong dung cu do tu CAD
    rob = Robot(P)
    T = rob.frames(np.radians(q_cad))[5]                         # he mui dung cu
    err_tip = np.linalg.norm(T[:3, 3] - m['tip'])
    err_dir = np.degrees(np.arccos(np.clip(T[:3, 2] @ m['t'], -1, 1)))
    print('\nTham so DH do tu CAD (mm):', ', '.join(f'{k}={v:.2f}' for k, v in P.items()))
    print('Tu the CAD (deg):', ', '.join(f'{v:.2f}' for v in q_cad))
    print(f'Kiem chung FK(q_cad): mui dung cu lech {err_tip:.2f} mm, huong lech {err_dir:.2f} deg; '
          f'truc dung cu cach truc J4 {e4:.2f} mm (mo hinh coi = 0)')

    rconfig.write_values(cfg_path, 'hardware_configuration', {k: f'{v:.2f}' for k, v in P.items()})
    rconfig.write_values(cfg_path, 'cad_model', {'cad_pose_deg': ', '.join(f'{v:.2f}' for v in q_cad)})
    REPORT.write_text(json.dumps(dict(step_file=str(step), step_mtime=step.stat().st_mtime, params_mm=P,
                                      cad_pose_deg=q_cad, parts=manifest, joints_world=[j.tolist() for j in m['J']],
                                      tool_tip=m['tip'].tolist(), tool_dir=m['t'].tolist(),
                                      check=dict(tip_mm=err_tip, dir_deg=err_dir, tool_axis_offset_mm=e4)),
                                 indent=2), encoding='utf-8')
    print('da cap nhat config.ini va', out)


if __name__ == '__main__':
    build()
