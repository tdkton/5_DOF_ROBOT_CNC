"""Tu kiem camera 2 tren du lieu GIA LAP / TONG HOP (khong mo camera, khong noi PLC).

    python tools\\cam2_selftest.py            # in bang ket qua; ma thoat 0 = dat het

Kiem: (1) noi tham ChArUco tu anh tong hop, (2) ngoai tham tu diem cham co nhieu so voi mo hinh gia lap (dap an), sai so tren mat
phoi z = 118, thi sai neu dung nham mat ga, (3) tim tam marker tren anh nhin xien, (4) trim xoay / dich, (5) troi camera,
(6) nhan dien vat lieu tren van TONG HOP (chi kiem duong ong, KHONG chung minh duoc tren anh that), (7) thong so khoan.
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cv2  # noqa: E402

from robot.cam2 import calibrate as cal, drill as dr, markers as mk, material as mt  # noqa: E402
from robot.cam2.config import Trim, load_cam2, load_drill  # noqa: E402
from robot.cam2.model import CameraModel, apply_trim, undo_trim  # noqa: E402

RES = []


def check(name, ok, info):
    RES.append((name, bool(ok), info))
    print(f'[{"DAT " if ok else "LOI "}] {name}: {info}')


def warp_sheet(gt, sheet, px_per_mm, origin_xy, z):
    """Dan anh `sheet` (to in, px_per_mm, goc tren-trai tai origin_xy, truc x sang phai, y XUONG theo -y robot) len mat z, chup bang gt."""
    h, w = sheet.shape[:2]
    src = np.array([[0, 0], [w, 0], [w, h], [0, h]], np.float32)
    P = np.array([[origin_xy[0] + u / px_per_mm, origin_xy[1] - v / px_per_mm, z] for u, v in src])
    dst = gt.project(P).astype(np.float32)                 # warpPerspective dung quy uoc TAM pixel ca 2 phia
    H = cv2.getPerspectiveTransform(src - 0.5, dst)
    img = cv2.warpPerspective(sheet, H, (gt.W, gt.H), flags=cv2.INTER_AREA, borderValue=90)
    return img, H


def t_intrinsics(gt, cc, rng):
    ch = cc.charuco
    s = 4.0                                                 # px / mm tren anh bang
    board = mk.charuco_board(ch, cc.dictionary)
    bw, bh = int(ch['squares_x'] * ch['square_mm'] * s), int(ch['squares_y'] * ch['square_mm'] * s)
    bimg = board.generateImage((bw, bh), marginSize=0)
    A = np.array([[1 / s, 0, 0], [0, 1 / s, 0], [0, 0, 1]])
    imgs = []
    for _ in range(18):
        rv = rng.normal(0, 0.35, 3)
        R = cv2.Rodrigues(rv)[0]
        t = np.array([rng.uniform(-60, 60) - bw / s / 2, rng.uniform(-40, 40) - bh / s / 2, rng.uniform(420, 620)])
        H = gt.K @ np.column_stack([R[:, 0], R[:, 1], t]) @ A
        im = cv2.warpPerspective(bimg, H, (gt.W, gt.H), flags=cv2.INTER_AREA, borderValue=200)
        im = np.clip(im + rng.normal(0, 2, im.shape), 0, 255).astype(np.uint8)
        imgs.append(im)
    K, dist, rms, n, _ = cal.intrinsics_charuco(imgs, cc)
    e = abs(K[0, 0] - gt.K[0, 0]) / gt.K[0, 0] * 100
    check('noi tham ChArUco (18 anh tong hop)', n >= 12 and e < 1.0 and rms < 1.0,
          f'{n} anh dung, rms {rms:.2f} px, fx {K[0, 0]:.1f} vs {gt.K[0, 0]:.1f} ({e:.2f}%), cx {K[0, 2]:.1f} vs {gt.K[0, 2]:.1f}')


def t_extrinsics(gt, cc, rng, plate=103.0, top=118.0):
    xs, ys = np.meshgrid(np.linspace(-150, 150, 4), np.linspace(355, 470, 3))
    pairs = []
    for k, (x, y) in enumerate(zip(xs.ravel(), ys.ravel())):
        P = np.array([x, y, plate]) + rng.normal(0, [0.15, 0.15, 0.1])       # sai so robot doc diem cham
        uv = gt.project([[x, y, plate]])[0] + rng.normal(0, 0.3, 2)         # sai so tim tam marker
        pairs.append(dict(id=k, u=float(uv[0]), v=float(uv[1]), x=float(P[0]), y=float(P[1]), z=float(P[2])))
    m, rep = cal.solve_extrinsics(pairs, gt.K, None, gt.W, gt.H, cc, plate_z=plate)
    gx, gy = np.meshgrid(np.linspace(-200, 200, 15), np.linspace(350, 480, 8))
    P = np.column_stack([gx.ravel(), gy.ravel()])
    uv = gt.project(np.column_stack([P, np.full(len(P), top)]))
    e = np.hypot(*(m.to_robot(uv, top, trim=False) - P).T)
    e_wrong = np.hypot(*(m.to_robot(uv, plate, trim=False) - P).T)
    hm = rep['holdout_mm']
    check('ngoai tham (12 diem cham, nhieu 0,15 mm / 0,3 px)', rep['pass'] and e.max() < 0.6,
          f'reproj {rep["reproj_px"]:.2f} px, kiem tra {len(rep["holdout"])} diem max {hm["max"]:.2f} mm, '
          f'mat phoi z {top:g}: max {e.max():.2f} mm rms {np.sqrt((e ** 2).mean()):.2f} mm, affine {rep["affine"]}, '
          f'{rep["mm_per_px"]:.2f} mm/px')
    check('thi sai: tinh nham tren mat ga thay vi mat phoi', e_wrong.max() > 5 * e.max(),
          f'sai toi {e_wrong.max():.1f} mm (lech 15 mm chieu cao) -> phai dung dung z mat phoi')
    return m


def t_markers(gt, cc):
    ids = list(range(8))
    sheet = mk.make_sheet(ids, cc.marker_mm, dpi=150, cols=4, gap_mm=25.0, dict_name=cc.dictionary)
    pxmm = 150 / 25.4
    org = (-120.0, 455.0)
    img, H = warp_sheet(gt, sheet, pxmm, org, 103.0)
    found = mk.detect(img, cc.dictionary)
    m = int(round(cc.marker_mm * pxmm))
    g = int(round(25.0 * pxmm))
    errs = []
    for k in ids:
        r, c = divmod(k, 4)
        cx, cy = g + c * (m + g) + m / 2, g + r * (m + g + int(8 * pxmm)) + m / 2
        P = [org[0] + cx / pxmm, org[1] - cy / pxmm, 103.0]
        if k in found:
            errs.append(np.hypot(*(np.array(found[k]) - gt.project([P])[0])))
    check('tim tam marker tren anh (to in 30 mm dan mat ga)', len(errs) == len(ids) and max(errs) < 0.6,
          f'thay {len(errs)}/{len(ids)}, sai tam max {max(errs) if errs else float("nan"):.2f} px')
    return img


def t_trim():
    tr = Trim(offset_x_mm=0.4, offset_y_mm=-0.3, rot_z_deg=0.5, pivot_x_mm=0, pivot_y_mm=390)
    P = np.array([[0, 390], [100, 450], [-150, 360]], float)
    Q = apply_trim(P, tr)
    rt = np.abs(undo_trim(Q, tr) - P).max()
    a = np.radians(0.5)
    exp = np.array([100 * np.cos(a) - 60 * np.sin(a), 100 * np.sin(a) + 60 * np.cos(a)]) + [0.4, 390 - 0.3]
    check('trim xoay z + dich x y', rt < 1e-9 and np.allclose(Q[0], [0.4, 389.7]) and np.allclose(Q[1], exp),
          f'tam xoay dung yen + dich (0,4, -0,3); diem (100, 450) -> ({Q[1, 0]:.3f}, {Q[1, 1]:.3f}); nguoc lai sai {rt:.1e}')


def t_drift(m, img, cc):
    cc.fixed_ids = list(range(8))
    cal.drift_reference(m, img, cc)
    d0, _, _ = cal.drift_check(m, img, cc)
    shifted = cv2.warpAffine(img, np.float32([[1, 0, 3], [0, 1, 0]]), (img.shape[1], img.shape[0]), borderValue=90)
    d1, _, miss = cal.drift_check(m, shifted, cc)
    exp = 3 * m.mm_per_px(103.0)
    check('troi camera (anh dich 3 px)', d0 < 0.05 and abs(d1 - exp) < 0.3 and d1 > cc.drift_max_mm,
          f'khong dich {d0:.3f} mm; dich 3 px -> {d1:.2f} mm (ky vong ~{exp:.2f}) > nguong {cc.drift_max_mm:g} -> bao hieu chuan lai')


def synth_texture(kind, rng, n=96, gain=1.0, tint=(1, 1, 1)):
    y, x = np.mgrid[0:n, 0:n].astype(float)
    if kind == 'plywood':
        ang = rng.uniform(-0.2, 0.2)
        s = np.sin((x * np.cos(ang) + y * np.sin(ang)) * 0.5 + 3 * np.sin(y * 0.05)) * 18
        base = np.array([95, 160, 205.0]) + s[..., None] * np.array([0.6, 0.8, 1.0])
    elif kind == 'bakelite':
        base = np.array([40, 60, 95.0]) + rng.normal(0, 3, (n, n, 1))
    elif kind == 'pom':
        base = np.array([228, 230, 232.0]) + rng.normal(0, 1.5, (n, n, 1))
    else:
        base = np.array([235, 235, 235.0]) + (rng.random((n, n, 1)) < 0.05) * -45 + rng.normal(0, 4, (n, n, 1))
    img = base * gain * np.array(tint)
    return np.clip(img + rng.normal(0, 2, img.shape), 0, 255).astype(np.uint8)


def t_material(rng):
    kinds = ['plywood', 'bakelite', 'pom', 'pvc_foam']
    roi, ref = (8, 8, 80, 60), (8, 70, 80, 20)

    def sample(k):
        g = rng.uniform(0.8, 1.15)
        tint = rng.uniform(0.93, 1.07, 3)
        im = synth_texture(k, rng, gain=g, tint=tint)
        im[70:90, 8:88] = np.clip(np.array([200, 200, 200.0]) * g * tint, 0, 255)   # o xam tham chieu cung chiu den
        return im
    train = [(k, mt.features(sample(k), roi, ref)) for k in kinds for _ in range(15)]
    mdl = mt.MaterialModel().train(train)
    ok = tot = 0
    for k in kinds:
        for _ in range(25):
            p, _ = mdl.predict(mt.features(sample(k), roi, ref))
            ok += p == k
            tot += 1
    check('vat lieu: van TONG HOP, sang +-20 %, lech mau +-7 %', ok / tot > 0.95,
          f'dung {ok}/{tot} ({100 * ok / tot:.0f}%). Anh that CHUA thu: can mau that tung vat lieu')


def t_drill():
    t = load_drill()
    j = dr.Job(material='pvc_foam', points=[dr.DrillPoint(4, 0, 400, 12), dr.DrillPoint(1, 50, 400, 13), dr.DrillPoint(2, 0, 200, 8)])
    rows, probs = dr.check_job(j, t)
    b4 = t.bit(4)                                               # so ky vong lay tu bang (2026-12-24: khong ghi cung 745 / 55 nua)
    ok = (not rows[0]['problems'] and rows[0]['rpm'] == t.materials['pvc_foam'].rpm[b4.diameter_mm]
          and abs(rows[0]['eef_bottom'] - (118 - 12 + b4.protrusion_mm)) < 1e-9
          and any('do sau' in s for s in rows[1]['problems']) and any('vung khoan' in s for s in rows[2]['problems'])
          and max(r['rpm'] for m in t.materials.values() for r in [dict(rpm=v) for v in m.rpm.values()]) <= t.max_rpm)
    check('thong so khoan (G4 sau 12 / G1 sau 13 / ngoai vung)', ok,
          f'G4: n {rows[0]["rpm"]:.0f}, F {rows[0]["feed_mm_min"]:g} mm/ph, day z {rows[0]["z_bottom"]:g}, EEF z {rows[0]["eef_bottom"]:g}, '
          f'khe kep {rows[0]["clamp_gap"]:g} mm; loi bat duoc: {len(probs)}')


def main():
    rng = np.random.default_rng(7)
    cc = load_cam2()
    gt = CameraModel.from_sim(trim=Trim())
    print(f'Mo hinh gia lap camera 2: {gt.W}x{gt.H}, fx {gt.K[0, 0]:.1f}, tam camera {np.round(gt.center, 1)}')
    t_intrinsics(gt, cc, rng)
    m = t_extrinsics(gt, cc, rng)
    img = t_markers(gt, cc)
    t_trim()
    t_drift(m, img, cc)
    t_material(rng)
    t_drill()
    n_ok = sum(r[1] for r in RES)
    print(f'\n{n_ok}/{len(RES)} DAT')
    return 0 if n_ok == len(RES) else 1


if __name__ == '__main__':
    sys.exit(main())
