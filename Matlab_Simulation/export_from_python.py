"""Xuat du lieu robot tu PC_Code sang Matlab_Simulation (chay lai moi khi doi CAD / config.ini).

Chay (dung venv cua PC_Code):
    ..\\PC_Code\\.venv\\Scripts\\python.exe export_from_python.py

Tao ra:
    meshes/*.stl        mesh tung part, DA DOI SANG HE TOA DO DH CUA KHAU CHUA NO (mm)
                        -> File Solid trong Simscape gan thang vao frame khau, khong can bien doi them
    robot_data.m        tham so DH, home offset, gioi han khop, khoi luong / tam khoi / quan tinh tung part
                        (chi dung cho phan dong luc hoc tuy chon run_dynamics.m)
                        (sinh tu dong - dung sua tay, sua config.ini roi chay lai script nay)
"""
import json
import re
import sys
from pathlib import Path

import numpy as np
import pyvista as pv
import trimesh

HERE = Path(__file__).resolve().parent
SIM = HERE.parent / 'PC_Code'
sys.path.insert(0, str(SIM))
from robot import config as rconfig  # noqa: E402
from robot.kinematics import Robot  # noqa: E402

# Khoi luong rieng (kg/m^3) theo part; part khong co ten dung DEFAULT. Sua tai day neu biet vat lieu that.
DENSITY = {'HTNC 800W-1500W': 7000.0}      # spindle: vo nhom + loi thep/dong -> ~4.6 kg
DEFAULT_DENSITY = 2700.0                   # nhom
VISUAL_ONLY = {'bottom'}                   # mat ban: chi de hien thi, khong tinh khoi luong


def to_trimesh(path):
    m = pv.read(path).triangulate().extract_surface(algorithm='dataset_surface')
    return trimesh.Trimesh(m.points, m.faces.reshape(-1, 4)[:, 1:], process=True)


def mass_props(mesh, rho):
    """-> (m kg, tam khoi mm, ten-xo quan tinh tai tam khoi kg*m^2) trong he cua mesh (mm)."""
    t = mesh.copy()
    t.fix_normals()
    t.apply_scale(1e-3)                                    # mm -> m
    t.density = rho
    hull = t.convex_hull
    if not (0 < t.volume <= hull.volume * 1.01):           # mesh ho qua nhieu -> tich phan sai: dung bao loi
        print('    (mesh ho - xap xi khoi luong bang bao loi)')
        t = hull
        t.density = rho
    m = t.mass
    I = t.moment_inertia                                   # tai tam khoi, truc song song he mesh
    if m < 0:
        m, I = -m, -I
    return m, t.center_mass * 1e3, I


def mat(v):
    v = np.atleast_2d(v)
    return '[' + '; '.join(' '.join(f'{x:.6g}' for x in r) for r in v) + ']'


def main():
    cfg = rconfig.load()
    if cfg.assets_stale():
        raise SystemExit('Mesh trong PC_Code/assets chua khop file STEP - chay main.py hoac '
                         'tools/build_cad_assets.py truoc.')
    rep = json.loads(rconfig.REPORT_FILE.read_text(encoding='utf-8'))
    rob = Robot(cfg.params)
    Ts = rob.frames(cfg.cad_pose)

    out = HERE / 'meshes'
    out.mkdir(exist_ok=True)
    for f in out.glob('*.stl'):
        f.unlink()

    parts = []
    for p in rep['parts']:
        mesh = to_trimesh(SIM / 'assets' / 'meshes' / p['file'])
        mesh.apply_transform(np.linalg.inv(Ts[p['frame']]))   # the gioi (tu the CAD) -> he khau
        fname = re.sub(r'[^\w-]+', '_', p['part']) + '.stl'
        mesh.export(out / fname)
        if p['part'] in VISUAL_ONLY:
            m, com, I = 0.0, np.zeros(3), np.zeros((3, 3))
        else:
            m, com, I = mass_props(mesh, DENSITY.get(p['part'], DEFAULT_DENSITY))
        rgb = [int(p['color'][i:i + 2], 16) / 255 for i in (1, 3, 5)]
        parts.append(dict(name=p['part'], file=fname, frame=p['frame'], color=rgb, opacity=p['opacity'],
                          mass=m, com=com, inertia=I))
        print(f'  {p["part"]:20s} he {p["frame"]}  m = {m:6.3f} kg  -> meshes/{fname}')

    P = cfg.params
    deg = np.degrees
    L = ['% robot_data.m - SINH TU DONG boi export_from_python.py tu PC_Code/config.ini',
         '% + assets/cad_report.json. Dung sua tay: sua config.ini roi chay lai export_from_python.py.',
         '% Don vi: chieu dai mm, goc do. khoi luong kg, quan tinh kg*m^2 (tai tam khoi, truc song song he khau).',
         '% Robot 4 bac tu do (4 dong co q1..q4); spindle BS52 400 W - 48 VDC gan cung khau 4, chay rieng.',
         'function R = robot_data()',
         '% Bang DH classic: theta = q_DH(i) + theta_off(i), d, a, alpha (i = 1..4)',
         f'R.dh.d     = {mat([P["d1"], P["d2"], 0, 0])};',
         f'R.dh.a     = {mat([P["a1"], P["a2"], P["a3"], 0])};',
         f'R.dh.alpha = {mat([90, 0, 0, 90])};',
         f'R.dh.theta_off = {mat([0, 0, 0, 90])};',
         f'R.d_tool   = {P["d_tool"]:.6g};   % he mui dao = T04 * Tz(d_tool), doc truc spindle (z4)',
         '% Goc khop thuc q -> goc DH:  q_DH = direction .* q + home_offset',
         f'R.home_offset = {mat(deg(cfg.home_offset))};',
         f'R.direction   = {mat(cfg.direction)};',
         f'R.cad_pose_dh = {mat(deg(cfg.cad_pose))};   % goc DH cua tu the trong file lap rap',
         f'R.q_min = {mat(deg(cfg.q_min))};   % gioi han khop thuc (do)',
         f'R.q_max = {mat(deg(cfg.q_max))};',
         f'R.soft_min = {mat(deg(cfg.soft_min))};   % gioi han mem chong va cham (do)',
         f'R.soft_max = {mat(deg(cfg.soft_max))};',
         f'R.q34_min  = {deg(cfg.q34_min):.6g};   % rang buoc q3 + q4 >= q34_min (do)',
         f'R.z_min    = {cfg.z_min:.6g};   % mm',
         f'R.y_sign   = {cfg.y_sign:.0f};   % -1: truc Y thuc te nguoc truc Y cua CAD / Simscape',
         f'R.step_file = \'{cfg.step_file.as_posix()}\';',
         '% Part CAD: frame = chi so he DH chua part (0 = de co dinh, 1..4 = khau 1..4; spindle thuoc khau 4)',
         'R.parts = struct([]);']
    for i, p in enumerate(parts, start=1):
        L.append(f"R.parts({i}).name = '{p['name']}'; R.parts({i}).file = '{p['file']}'; "
                 f"R.parts({i}).frame = {p['frame']};")
        L.append(f"R.parts({i}).color = {mat(p['color'])}; R.parts({i}).opacity = {p['opacity']:.3g}; "
                 f"R.parts({i}).mass = {p['mass']:.6g};")
        L.append(f"R.parts({i}).com = {mat(p['com'])}; R.parts({i}).inertia = {mat(p['inertia'])};")
    L.append('end')
    (HERE / 'robot_data.m').write_text('\n'.join(L) + '\n', encoding='utf-8')
    print('da ghi', HERE / 'robot_data.m')


if __name__ == '__main__':
    main()
