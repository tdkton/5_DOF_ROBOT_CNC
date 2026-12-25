"""Quy dao toi 4 lo thay dao G1..G4: chon thu tu toi uu, kiem tra, in chuoi --seq cho plc_link/ptp_list.py (GIA LAP, khong noi PLC).

    python tools\\gadao_traj.py                       # mac dinh override 0.35, h_cho 79,5 (z cho 200), gap 20
    python tools\\gadao_traj.py --h-cho 79.5 --gap 15 --order 4,3,2,1
"""
import argparse
import itertools
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot import config as rconfig, tool_change as tc, tool_rack  # noqa: E402
from robot import planner as pl, trajectory as tj  # noqa: E402
from robot.kinematics import Robot  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--override', type=float, default=0.35)
    ap.add_argument('--h-cho', type=float, default=79.5, help='mm tren mat ga: do cao cho (79,5 -> z cho = 200)')
    ap.add_argument('--gap', type=float, default=20.0, help='mm tren mat ga: do cao mui khi lap / thao dao')
    ap.add_argument('--dwell', type=float, default=0.0)
    ap.add_argument('--order', default='', help='thu tu lo, vd 4,3,2,1 (mac dinh: tim thu tu toi uu)')
    ap.add_argument('--line', action='store_true', help='toi MOI diem cho (tu home va giua cac lo) bang DUONG THANG thay vi PTP')
    ap.add_argument('--return-home', action='store_true', help='tinh them PTP ve home o cuoi (mac dinh: khong, vi con chuyen dong tiep theo)')
    a = ap.parse_args()

    cfg = rconfig.load()
    planner = pl.Planner(cfg, Robot(cfg.params), override=a.override)
    rc, cc = tool_rack.load_cfg(), tc.ChangeCfg(a.h_cho, a.gap, a.dwell)
    cho, cam = tc.standby_insert(rc, cc)
    print(f'ga: tam ({rc.cx:g}, {rc.cy:g}), quay {rc.rot_deg:g} do | h_cho {cc.h_cho:g}, gap {cc.gap:g} mm tren mat ga '
          f'| override {a.override:g}')
    for k in range(4):
        print(f'  G{k + 1}: cho ({cho[k][0]:.2f}, {cho[k][1]:.2f}, {cho[k][2]:.1f})  cam z = {cam[k][2]:.1f}')

    home = np.zeros(4)
    q_cho = []
    for k in range(4):                                                   # tu the o diem cho (nghiem gan home nhat)
        q = tj.ik_solver(cfg, planner.robot, home)(cho[k], pl.PITCH)
        if q is None:
            sys.exit(f'G{k + 1}: IK khong toi duoc diem cho')
        q_cho.append(q)

    # ma tran thoi gian PTP: nut 0 = home, 1..4 = cho G1..G4
    Q = [home] + q_cho
    T = np.full((5, 5), np.inf)
    worst = (np.inf, '')
    bad = []
    for i in range(5):
        for j in range(5):
            if i == j:
                continue
            m = planner.line(Q[i], cho[j - 1], f'{i}->{j}') if (a.line and j) else planner.ptp_q(Q[i], Q[j], f'{i}->{j}')
            T[i, j] = m.T
            if m.problems:
                bad.append((i, j, m.problems))
            c, _ = tc.path_clearance(planner, [m], rc, cc) if j and i else (np.inf, '')
            if c < worst[0]:
                worst = (c, f'{i}->{j}')
    print('\nThoi gian PTP (s) giua cac diem cho (0 = home):')
    print('      ' + ' '.join(f'{j:6d}' for j in range(5)))
    for i in range(5):
        print(f'{i:5d} ' + ' '.join(f'{T[i, j]:6.2f}' if i != j else '     -' for j in range(5)))
    if bad:
        print('PTP co van de:', bad)
    print(f'khoang hep spindle - ga nho nhat tren cac PTP giua cac diem cho: {worst[0]:.1f} mm ({worst[1]})')

    # thoi gian vao 1 lo (xuong + len) do bang planner
    mv, _ = tc.enter_hole(planner, home, 0, rc, cc)
    t_in = sum(m.T for m in mv[1:])
    print(f'thoi gian 1 lan cam (xuong + len + dwell): {t_in:.2f} s (nhu nhau cho cac lo, gan dung)')

    def cost(order):
        seq = [0] + [k + 1 for k in order]
        t = sum(T[seq[i], seq[i + 1]] for i in range(len(seq) - 1))
        return t + (T[seq[-1], 0] if a.return_home else 0)
    if a.order:
        order = [int(x) - 1 for x in a.order.split(',')]
    else:
        res = sorted((cost(o), o) for o in itertools.permutations(range(4)))
        print('\n5 thu tu tot nhat (chi tinh PTP; thoi gian cam nhu nhau):')
        for c, o in res[:5]:
            print(f'  {c:6.2f} s : ' + ' -> '.join(f'G{k + 1}' for k in o))
        print(f'  ... te nhat {res[-1][0]:.2f} s : ' + ' -> '.join(f'G{k + 1}' for k in res[-1][1]))
        order = list(res[0][1])
        for mono in ((3, 2, 1, 0), (0, 1, 2, 3)):               # hoa nhau (<= 0,1 s): chon thu tu lien tiep cho gon
            if cost(mono) <= res[0][0] + 0.1:
                order = list(mono)
                break
    print('\nTHU TU CHON: ' + ' -> '.join(f'G{k + 1}' for k in order) + f'  (PTP tong {cost(order):.2f} s)')

    # dung day du bang planner, kiem tra
    q, allm = home, []
    for k in order:
        ms, q = tc.enter_hole(planner, q, k, rc, cc, line=a.line)
        allm += ms
    if a.return_home:
        allm.append(planner.ptp_q(q, home, 've home', vibration=False))
    probs = [(m.name, m.problems) for m in allm if m.problems]
    c, who = tc.path_clearance(planner, allm, rc, cc)
    tot = sum(m.T for m in allm)
    print(f'{len(allm)} chuyen dong, {tot:.1f} s, van de: {probs or "khong"}; khoang hep spindle - ga nho nhat {c:.1f} mm ({who})')
    for m in allm:
        print(f'  {m.name:24s} {m.kind:14s} {m.T:5.2f} s')
    qs = np.degrees(np.array([m.tr.q[-1] for m in allm if m.tr is not None]))
    print(f'goc khop cuc tri khi chay (do): min {np.round(np.degrees(np.min([m.tr.q.min(0) for m in allm if m.tr is not None], axis=0)), 1)} '
          f'max {np.round(np.degrees(np.max([m.tr.q.max(0) for m in allm if m.tr is not None], axis=0)), 1)}')

    seq = []
    for k in order:
        seq += [f'{"L" if a.line else "P"} {cho[k][0]:.2f},{cho[k][1]:.2f},{cho[k][2]:.2f}', f'L {cam[k][0]:.2f},{cam[k][1]:.2f},{cam[k][2]:.2f}',
                f'L {cho[k][0]:.2f},{cho[k][1]:.2f},{cho[k][2]:.2f}']
    print('\nChuoi cho plc_link/ptp_list.py (GIA LAP; ptp_list tu them PTP ve goc o cuoi):')
    print('  --seq "' + '; '.join(seq) + '"')


if __name__ == '__main__':
    main()
