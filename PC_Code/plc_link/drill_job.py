"""Chay QUY TRINH KHOAN TU DONG tren mo phong: camera 2 tim phoi -> ke hoach khoan -> camera 1 kiem dao -> dua ke hoach qua PLC GIA LAP.

    python drill_job.py --job sample_plate.json --wp 20,400,10 --held0 2 --override 0.35 --preview
    python drill_job.py --job sample_plate.json --fault wrong_tool           # chen loi: camera 1 phai dung quy trinh

KHONG co --real: lenh nay chi chay GIA LAP (anh gia lap, PLC gia lap). Muon chay may that phai di qua ptp_list.py --real --confirm-home
theo quy trinh cua docs/05, khong qua file nay. --preview ghi quy dao cho tab XEM TRUOC cua GUI (giong ptp_list.py --preview).
Anh va nhat ky luu o PC_Code/logs/<thoi gian>_auto/.
"""
import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ptp_list as pt                                           # noqa: E402  (them PC_Code, Shared, PLC_Simulation vao sys.path)
import qd75_trajectory as qt                                    # noqa: E402
from robot import auto_job, config as robot_config, drill_plan as dp, planner as pl, vision_log as vlog   # noqa: E402
from robot.kinematics import Robot                              # noqa: E402


def main():
    ap = argparse.ArgumentParser(description='Quy trinh khoan tu dong (camera 2 -> ke hoach -> camera 1 -> PLC gia lap)')
    ap.add_argument('--job', default='sample_plate.json', help='file job (JSON) trong PC_Code/jobs hoac duong dan')
    ap.add_argument('--wp', default='20,400,10', help='tu the THAT cua phoi trong mo phong: x,y,theta_do (camera 2 phai tim lai)')
    ap.add_argument('--held0', type=int, default=-1, help='mui dang gan luc dau: -1 trong, 0..3 = G1..G4')
    ap.add_argument('--fault', default='none', choices=['none', 'release_fail', 'load_fail', 'new_empty', 'wrong_tool'],
                    help='chen loi gia lap vao lan thay khoan dau tien phu hop')
    ap.add_argument('--override', type=float, default=0.35)
    ap.add_argument('--variant', choices=['il', 'st'], default='st')
    ap.add_argument('--no-collision', action='store_true')
    ap.add_argument('--no-tools', action='store_true', help='bo qua camera 1')
    ap.add_argument('--no-plc', action='store_true', help='chi lap ke hoach + camera, khong chay PLC gia lap')
    ap.add_argument('--preview', action='store_true', help='ghi quy dao cho tab XEM TRUOC cua GUI')
    a = ap.parse_args()
    x, y, th = (float(s) for s in a.wp.split(','))

    cfg = robot_config.load()
    planner = pl.Planner(cfg, Robot(cfg.params), override=a.override)
    job = dp.load_job(a.job)
    log = vlog.RunLog('auto')
    print(f'Job {job.name}: {len(job.holes)} lo. Nhat ky + anh: {log.dir}')
    res = auto_job.run(job, auto_job.SimState(x, y, th, a.held0, a.fault), planner, log, use_collision=not a.no_collision,
                       check_tools=not a.no_tools, cfg=cfg)
    for name, why in (res.plan.skipped if res.plan else []):
        print(f'BO QUA {name}: {why}')
    if res.status != 'ok':
        print(f'\nDUNG TAI "{res.stage}": {res.reason}')
        for i, p in enumerate(res.proposals, 1):
            print(f'  De xuat {i}) {p}')
        sys.exit(2)
    if a.no_plc:
        return
    print('Dua ke hoach qua PLC GIA LAP ...')
    drive = qt.load_drive()
    sim = pt.simulate(drive, res.plan.moves, a.variant, log=lambda *s: None)
    log.event('plc_sim', n=sim['n'], T=sim['T'], end_pulses=sim['pulses'][-1])
    print(f'XONG: {sim["n"]} chuyen dong qua PLC gia lap, {sim["T"]:.0f} s, ve goc xung cuoi = {sim["pulses"][-1].tolist()}')
    if a.preview:
        tier = robot_config.read_ini()['safety_tier'] if robot_config.read_ini().has_section('safety_tier') else {}
        pt.publish_preview(planner, cfg, res.plan.moves, res.plan.skipped, sim, a, tier, real=False)


if __name__ == '__main__':
    main()
