"""Chay THU (GIA LAP, KHONG noi PLC that) mot chu trinh day du: home -> NAP mui khoan -> KHOAN -> dung + can goc -> THAO mui -> ve home.

    python tools\\demo_tool_cycle.py                  # lo G1, 2 lo khoan, duong kinh = mui G1 (drill_materials.yaml)
    python tools\\demo_tool_cycle.py --slot 3 --dia 5 --holes 150,350 --holes=-200,340

Chuong trinh PLC chay la CHINH Mitsubishi_Code/st/*.st (PLC gia lap + QD75D4 / QD75MH4 gia lap). Ket qua = kiem logic + hinh hoc,
KHONG phai thu tren servo that. Moi so lay tu config.yaml (docs/23).
"""
import argparse
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
for p in (REPO / 'PC_Code', REPO / 'PC_Code' / 'plc_link', REPO / 'Shared', REPO / 'PLC_Simulation'):
    sys.path.insert(0, str(p))
from robot import config as rconfig, planner as pl, tool_cycle as tcy, yaml_cfg   # noqa: E402
from robot.kinematics import Robot                                               # noqa: E402
import qd75_defs as d                                                            # noqa: E402
import qd75_trajectory as qt                                                     # noqa: E402
from fake_plc import FakeLink                                                    # noqa: E402
from plc_job import Link                                                         # noqa: E402
from spindle_link import Spindle                                                 # noqa: E402


def ang_err(sp_fake, off, upr=d.SP_UPR):
    e = (sp_fake.angle - off) % upr
    return e - upr if e > upr // 2 else e


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--slot', type=int, default=1, choices=(1, 2, 3), help='lo ga 1..3')
    ap.add_argument('--dia', type=float, default=None, help='duong kinh mui khoan (mm) -> toc do quay + feed theo config.yaml; mac dinh = mui cua ga --slot')
    ap.add_argument('--holes', action='append', metavar='X,Y')
    ap.add_argument('--ztop', type=float, default=100.0, help='mat phoi (mm) = [work_area] fixture_height_mm')
    ap.add_argument('--depth', type=float, default=8.0)
    ap.add_argument('--override', type=float, default=0.35)
    ap.add_argument('--plan-only', action='store_true', help='chi lap + kiem, khong chay PLC gia lap')
    a = ap.parse_args(argv)

    cfg_y = yaml_cfg.load()
    cfg = rconfig.load()
    drive = qt.load_drive()
    planner = pl.Planner(cfg, Robot(cfg.params), override=a.override)
    k = a.slot - 1
    holes = [tuple(float(t) for t in h.split(',')) for h in (a.holes or ['150,350', '-200,340'])]
    q0 = np.zeros(4)

    load = tcy.build_tool_cycle(planner, q0, k, 'load', cfg_y)
    drill, q_d, prob_d = tcy.build_drill(planner, load.q_end, holes, a.ztop, a.depth, a.dia, cfg_y, slot=k)
    unload = tcy.build_tool_cycle(planner, q_d, k, 'unload', cfg_y)
    home = planner.ptp_q(unload.q_end, q0, 'V. PTP ve home', vibration=False)
    steps = load.steps + drill + unload.steps + [tcy.Step('move', home.name, move=home)]    # build_drill da co buoc dung spindle; can goc nam trong build_tool_cycle
    problems = load.problems + prob_d + unload.problems + [f'{home.name}: {p}' for p in home.problems]
    print(tcy.describe(steps))
    T = sum(s.T for s in steps)
    print(f'\nTong thoi gian ke hoach: {T:.0f} s | khe ho than spindle - dinh ga: nap {load.clearance_mm:.1f} mm, thao {unload.clearance_mm:.1f} mm')
    print('VAN DE:' if problems else 'Khong co van de (IK, gioi han mem, z_min, khe ho).')
    for p in problems:
        print('  -', p)
    if problems or a.plan_only:
        return 1 if problems else 0

    # ---- chay tren PLC gia lap (ban ST) ----
    fl = FakeLink(drive, variant='st')
    link = Link(fl.mc, drive, sleep=fl.sleep, now=lambda: fl.t)
    p0 = drive.to_pulse(q0)
    fl.set_pos(p0[drive.axis_order])
    link.start()
    link.reset()
    link.confirm_home(p0[drive.axis_order])
    sp = Spindle(link, cfg_y)
    sp.configure()
    sp.reset()
    ev = []
    pos_log = []

    def log(m):
        print(m)
        ev.append((fl.t, m, fl.sp.pos))
    tcy.execute(steps, link, sp, log)
    st = link.status()
    spst = sp.status()
    print('\n--- KET QUA (PLC gia lap) ---')
    turns_total = fl.sp.pos / cfg_y.spindle.units_per_rev
    print(f'robot ve home: xung lech toi da {np.abs(st["pos"] - p0).max():.0f} | D520 = {link.rd(d.SP_D_RACKREQ)[0]} | spindle trang thai {spst["state"]} aligned={spst["aligned"]}')
    print(f'spindle: sai so goc cuoi {ang_err(fl.sp, cfg_y.spindle.offset_units)} don vi (dung sai {cfg_y.spindle.tol_units}); tong quang duong hien tai {turns_total:.2f} vong')
    return 0


if __name__ == '__main__':
    sys.exit(main())
