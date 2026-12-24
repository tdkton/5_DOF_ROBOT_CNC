"""Chup MOT anh camera GIA LAP va nhan dang, luu anh + nhat ky (logs/). Chay duoc doc lap hoac do GUI (tab CAMERA) goi.

    python tools/camera_shot.py --cam 1 --slot 2 --held 2 --occ 0,1,3        # camera 1 tai diem cho tren G3, dao G3 tren spindle
    python tools/camera_shot.py --cam 2 --wp 20,410,10 --job sample_plate.json

Khong noi PLC, khong noi camera that. Dong cuoi in "RESULT {json}" de GUI doc.
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np                                             # noqa: E402

from robot import camera_check as cck, config as robot_config, drill_plan as dp, tool_change as tc, tool_rack, vision_log as vlog   # noqa: E402
from robot import vision_tool as vt, vision_work as vw         # noqa: E402
from robot.kinematics import Robot                             # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cam', type=int, choices=[1, 2], required=True)
    ap.add_argument('--slot', type=int, default=0, help='camera 1: lo cho 0..3 (G1..G4)')
    ap.add_argument('--held', type=int, default=-1, help='camera 1: dao tren spindle -1 / 0..3')
    ap.add_argument('--occ', default='', help='camera 1: cac lo co dao, vi du 0,1,3 (mac dinh: tat ca tru lo dang cam tren spindle)')
    ap.add_argument('--wp', default='20,410,10', help='camera 2: tu the that cua phoi x,y,theta')
    ap.add_argument('--job', default='sample_plate.json', help='camera 2: ve them cac lo cua job len anh')
    ap.add_argument('--log-dir', default=None, help='thu muc nhat ky co san (de gop nhieu anh vao mot lan chay)')
    a = ap.parse_args()
    log = vlog.RunLog('shot') if not a.log_dir else vlog.RunLog('shot', root=a.log_dir)
    out = {}
    if a.cam == 1:
        rc, cc = tool_rack.load_cfg(), tc.ChangeCfg()
        cho, _ = tc.standby_insert(rc, cc)
        mouths = tool_rack.hole_mouths(rc)
        occ = {int(x) for x in a.occ.split(',') if x.strip() != ''} if a.occ else ({0, 1, 2, 3} - ({a.held} if a.held >= 0 else set()))
        tv = vt.ToolVision()
        obs = tv.observe(cho[a.slot], mouths, a.held, occ)
        title = f'camera 1, cho G{a.slot + 1}'
        log.event('camera1_shot', image=vlog.annotate_tool(obs.image, tv.cam, cho[a.slot], obs, title, tv.diameters),
                  slot=a.slot, held_true=a.held, occ_true=sorted(occ), seen_held=obs.seen_held, seen_occ=sorted(obs.seen_occ),
                  diameter_mm=obs.bit.diameter_mm, width_px=obs.bit.width_px, summary=obs.summary())
        out = dict(summary=obs.summary(), seen_held=obs.seen_held, diameter_mm=obs.bit.diameter_mm, image=log.read()[-1]['image'])
    else:
        x, y, th = (float(s) for s in a.wp.split(','))
        cfg = robot_config.load()
        wv = vw.WorkVision()
        img = wv.render(x, y, th, Robot(cfg.params), cfg, np.zeros(4))
        res = wv.detect(img)
        holes = []
        if a.job:
            job = dp.load_job(a.job)
            holes = vw.holes_to_world([[h.u, h.v] for h in job.holes], res) if res.found else []
        log.event('camera2_shot', image=vlog.annotate_work(img, wv.cam, res, wv.z_top, holes, 'camera 2 @ home'),
                  found=res.found, x=res.x, y=res.y, theta=res.theta_deg, inside=res.inside, iou=res.iou, summary=res.summary(),
                  true=dict(x=x, y=y, theta=th))
        out = dict(summary=res.summary(), found=res.found, x=res.x, y=res.y, theta=res.theta_deg, inside=res.inside, image=log.read()[-1]['image'])
    out['log_dir'] = str(log.dir)
    print(out['summary'])
    print('RESULT ' + json.dumps(out, ensure_ascii=False))


if __name__ == '__main__':
    main()
