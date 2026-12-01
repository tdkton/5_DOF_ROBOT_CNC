"""Kiem va cham MESH toan robot (khau 1..4, gia kep, spindle) voi cum ga dao doc quy dao toi 4 lo (GIA LAP, khong noi PLC).

    python tools\\gadao_collision.py                 # PTP toi diem cho
    python tools\\gadao_collision.py --line          # duong thang toi diem cho
    python tools\\gadao_collision.py --gap 15 --h-cho 50

Cach lam: lay mau be mat mesh tung part (khau i dat theo FK tai tung mau quy dao, moi --step mau 2 ms) va be mat mesh ga;
khoang cach nho nhat = khoang cach ngan nhat giua hai dam diem (KD-tree). Do la KHOANG HO XAP XI (sai so ~ khoang cach lay mau,
vai mm), khong phai khoang cach chinh xac; mesh khong co dao / collet / day cap; khong tinh do vong, do rơ.
< --warn mm: bao dong; < --hit mm: coi nhu CHAM.
"""
import argparse
import sys
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot import config as rconfig, planner as pl, tool_change as tc, tool_rack  # noqa: E402
from robot.cad_model import load_link_meshes  # noqa: E402
from robot.kinematics import Robot  # noqa: E402


def surface_points(pvmesh, n, seed=0):
    f = pvmesh.faces.reshape(-1, 4)[:, 1:]
    tm = trimesh.Trimesh(np.asarray(pvmesh.points), f, process=False)
    return trimesh.sample.sample_surface(tm, n, seed=seed)[0]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--override', type=float, default=0.25)
    ap.add_argument('--h-cho', type=float, default=40.0)
    ap.add_argument('--gap', type=float, default=20.0)
    ap.add_argument('--line', action='store_true')
    ap.add_argument('--order', default='4,3,2,1')
    ap.add_argument('--step', type=int, default=20, help='lay 1 mau moi N mau quy dao (mac dinh 20 = 40 ms)')
    ap.add_argument('--warn', type=float, default=15.0)
    ap.add_argument('--hit', type=float, default=3.0)
    ap.add_argument('--return-home', action='store_true')
    a = ap.parse_args()

    cfg = rconfig.load()
    robot = Robot(cfg.params)
    planner = pl.Planner(cfg, robot, override=a.override)
    rc, cc = tool_rack.load_cfg(), tc.ChangeCfg(a.h_cho, a.gap)

    rack = [m for _, m in tool_rack.load_meshes(cfg, rc)]
    rack_pts = np.vstack([surface_points(m, 60000, k) for k, m in enumerate(rack)])
    tree = cKDTree(rack_pts)
    lo, hi = rack_pts.min(0) - 400, rack_pts.max(0) + 400          # chi xet diem robot trong hop nay (nhanh)

    parts = [(name, fr, surface_points(m, 5000)) for name, fr, _, _, m in load_link_meshes(robot, cfg.cad_pose) if fr >= 1]
    print('part robot kiem:', ', '.join(f'{n}(khau {f})' for n, f, _ in parts))
    print(f'ga: {len(rack)} gá, {len(rack_pts)} diem be mat; robot: {sum(len(p) for _, _, p in parts)} diem')

    order = [int(x) - 1 for x in a.order.split(',')]
    q, moves = np.zeros(4), []
    for k in order:
        ms, q = tc.enter_hole(planner, q, k, rc, cc, line=a.line)
        moves += ms
    if a.return_home:
        moves.append(planner.ptp_q(q, np.zeros(4), 've home', vibration=False))

    print(f'\n{"chuyen dong":24s} {"khoang ho min":>13s}  part gan nhat    @t (s)')
    worst = (np.inf, '', '', 0.0)
    for m in moves:
        if m.tr is None:
            continue
        idx = np.unique(np.append(np.arange(0, len(m.tr.t), a.step), len(m.tr.t) - 1))
        best = (np.inf, '', 0.0)
        for i in idx:
            Ts = robot.frames(cfg.joint_to_dh(m.tr.q[i]))
            for name, fr, P in parts:
                W = P @ Ts[fr][:3, :3].T + Ts[fr][:3, 3]
                near = np.all((W > lo) & (W < hi), axis=1)
                if not near.any():
                    continue
                d = tree.query(W[near])[0].min()
                if d < best[0]:
                    best = (d, name, m.tr.t[i])
        flag = 'CHAM' if best[0] < a.hit else ('GAN' if best[0] < a.warn else '')
        print(f'{m.name:24s} {best[0]:10.1f} mm  {best[1]:16s} {best[2]:6.2f}  {flag}')
        if best[0] < worst[0]:
            worst = (best[0], m.name, best[1], best[2])
    print(f'\nNHO NHAT: {worst[0]:.1f} mm  ({worst[1]}, part {worst[2]}, t = {worst[3]:.2f} s)  '
          f'[{"CHAM" if worst[0] < a.hit else "GAN" if worst[0] < a.warn else "du ho"}; xap xi theo lay mau be mat]')


if __name__ == '__main__':
    main()
