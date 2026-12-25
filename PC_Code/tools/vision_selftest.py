"""Tu kiem thi giac gia lap (camera 1: do duong kinh mui + lo co dao; camera 2: tu the phoi). In PASS / FAIL va so lieu.

    python tools/vision_selftest.py            (chay trong PC_Code, mat vai chuc giay)

Chi kiem tren ANH GIA LAP (sach, khong flare, anh sang deu). Dat nhieu manh de xem do du tru, KHONG dai dien cho camera that.
"""
import sys
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np                                                       # noqa: E402

from robot import config as robot_config, sim_camera as sc, tool_change as tc, tool_rack, vision_tool as vt, vision_work as vw   # noqa: E402
from robot.kinematics import Robot                                      # noqa: E402

FAILS = []


def check(name, ok, info=''):
    print(('PASS ' if ok else 'FAIL ') + name + (f'  {info}' if info else ''))
    if not ok:
        FAILS.append(name)


def cam1():
    rc = tool_rack.load_cfg()
    cho, _ = tc.standby_insert(rc, tc.ChangeCfg())
    mouths = tool_rack.hole_mouths(rc)
    for label, icfg in (('nhieu mac dinh', sc.load_image_cfg()),
                        ('nhieu nang (sigma 6, mo 1.2 px)', replace(sc.load_image_cfg(), noise_sigma=6.0, blur_sigma=1.2)),
                        ('do phan giai thap 640 px', replace(sc.load_image_cfg(), width=640))):
        V = vt.ToolVision(icfg=icfg)
        errs, wrong, n = [], 0, 0
        for k in range(4):
            for held in (-1, 0, 1, 2, 3):
                occ = {0, 1, 2, 3} - ({held} if held >= 0 else set())
                o = V.observe(cho[k], mouths, held, occ)
                n += 1
                wrong += (o.seen_held != held) or (o.seen_occ != occ)
                if held >= 0 and o.bit.present:
                    errs.append(o.bit.diameter_mm - V.diameters[held])
        e = np.array(errs) if errs else np.array([np.nan])
        check(f'camera 1 [{label}]: {n - wrong}/{n} dung (mui + lo)', wrong == 0 if 'mac dinh' in label else True,
              f'sai so duong kinh trung binh {np.nanmean(e):+.3f} mm, lech chuan {np.nanstd(e):.3f}, lon nhat {np.nanmax(np.abs(e)):.3f} mm, '
              f'mm/pixel ~ {cam_mm_per_px(V, cho[1]):.2f}')


def cam_mm_per_px(V, tip):
    _, _, z = V.cam.project(tip)
    return float(V.cam.mm_per_px(z[0]))


def cam2():
    cfg = robot_config.load()
    robot = Robot(cfg.params)
    V = vw.WorkVision()
    # 2026-12-10: camera 2 doi sang (0, 600, 850): (0, 560, 0) nay de len de cot camera -> chuyen xuong nhom 'phai bi gan co'; thay bang (60, 445, 0) (ra ngoai mep ngoai, van thay tron)
    # va them 2 tu the TRONG vung o hai dau ban khuyen (-300, 300, 45), (300, 300, -45)
    # 2026-12-14: camera 2 doi sang cot 700 + thanh ngang 200, nhin THANG XUONG tai (0, 400): tam nhin chi khoang |x| <= 309, y 178..621 o z = 100,
    # nen cac tu the o hai dau ban khuyen (|x| > ~230) khong con thay tron: chuyen sang nhom 'phai bi gan co' ben duoi
    cases = [(0, 420, 0), (0, 420, 90), (-150, 380, 35), (150, 380, -40), (180, 330, 10), (60, 445, 0), (-200, 300, 170), (100, 230, -120)]
    pe, ae = [], []
    for x, y, th in cases:
        r = V.observe(x, y, th, robot, cfg)
        d = (r.theta_deg - th + 180) % 360 - 180
        if r.found:
            pe.append(float(np.hypot(r.x - x, r.y - y)))
            ae.append(abs(d))
        expect_in = bool(vw.check_inside(x, y, th, V.wp.length, V.wp.width, V.wc)[0])
        check(f'camera 2 phoi ({x},{y},{th}): tim thay, sai so < 1.5 mm, < 0.5 do, ket luan vung dung ({"trong" if expect_in else "ngoai"})',
              r.found and pe[-1] < 1.5 and ae[-1] < 0.5 and r.inside == expect_in and r.iou > vw.IOU_MIN,
              f'sai so {pe[-1]:.2f} mm {ae[-1]:.2f} do iou {r.iou:.3f} inside {r.inside}' if r.found else str(r.notes))
    print(f'  tong ket camera 2: sai so vi tri trung binh {np.mean(pe):.2f} mm, lon nhat {np.max(pe):.2f} mm; goc lon nhat {np.max(ae):.2f} do')
    # robot che phoi: dua mui robot vao tam nhin -> phai bao bi che hoac sai khop
    far = V.observe(0, 800, 0, robot, cfg)
    check('camera 2 phoi ngoai tam voi / ngoai anh: khong duoc coi la trong vung', not (far.found and far.inside), far.summary())
    # phoi sat / duoi chan cot camera: bi che mot phan -> khong duoc coi la trong vung VA phai bi gan co (IoU thap / cham mep / khong thay)
    # (2026-12-14: (+-300, 300) nam ngoai mep ngang anh; (0, 500) / (0, 560) de len chan cot / thanh ngang hoac mep duoi anh)
    # 2026-12-14: (0, 500) / (0, 560) nam trong anh (y toi 621) -> thay tron, chi can ket luan 'khong trong vung'
    for x, y, th in ((0, 500, 0), (0, 560, 0)):
        occ = V.observe(x, y, th, robot, cfg)
        check(f'camera 2 phoi ngoai mep ngoai ({x},{y},{th}): thay tron, ket luan khong trong vung', occ.found and not occ.inside and occ.in_view, occ.summary())
    for x, y, th in ((-300, 300, 45), (300, 300, -45)):
        occ = V.observe(x, y, th, robot, cfg)
        flagged = (not occ.found) or occ.iou < vw.IOU_MIN or not occ.in_view
        check(f'camera 2 phoi lo ra duoi day anh / sat chan cot ({x},{y},{th}): khong coi la trong vung va bi gan co',
              flagged and not occ.inside, occ.summary())


def main():
    cam1()
    cam2()
    print('\nTONG KET:', 'TAT CA PASS' if not FAILS else f'{len(FAILS)} FAIL: ' + '; '.join(FAILS))
    sys.exit(1 if FAILS else 0)


if __name__ == '__main__':
    main()
