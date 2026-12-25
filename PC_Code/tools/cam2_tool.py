"""Cong cu hieu chuan camera 2 (dong lenh). Huong dan tung buoc: docs/vision/camera2_huong_dan.md.

    python tools\\cam2_tool.py sheet                          # in: to marker cham, to marker co dinh, bang ChArUco (PNG 300 dpi)
    python tools\\cam2_tool.py list                           # MO thu camera 0..5, in chi so + do phan giai
    python tools\\cam2_tool.py find [--save]                  # MO camera 0..5, tim camera thay marker cham/co dinh; --save ghi camera.index
    python tools\\cam2_tool.py lock [--save]                  # do exposure tu dong + quet focus net nhat; --save khoa vao cam2_config.yaml
    python tools\\cam2_tool.py unlock                         # tra focus / exposure ve tu dong (null)
    python tools\\cam2_tool.py grab --out anh.png             # chup 1 anh camera 2 (cam2_config.yaml camera.index)
    python tools\\cam2_tool.py intrinsics --images "calibration\\cam2\\charuco\\*.png"
    python tools\\cam2_tool.py detect --image anh.png         # tim tam marker -> calibration\\cam2\\detected.json
    python tools\\cam2_tool.py touch --id 3 --x 12.3 --y 401.2 --z 151.4 --pin 48   # z doc o JOG = MAT KEP; pin = chot nho ra (mm)
    python tools\\cam2_tool.py pairs                          # xem / xoa (--drop ID) cac cap da nhap
    python tools\\cam2_tool.py extrinsics                     # tinh -> calibration\\cam2\\cam2_calib.json + bao cao
    python tools\\cam2_tool.py drift-ref --image anh.png      # luu moc marker co dinh (ngay sau hieu chuan)
    python tools\\cam2_tool.py drift --image anh.png          # dau ca: camera co bi xe dich khong
    python tools\\cam2_tool.py px2robot --u 640 --v 460 [--z 118]

Khong noi PLC. Chi 'list' / 'find' / 'lock' / 'grab' / --grab mo camera that.
"""
import argparse
import glob
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot.cam2 import calibrate as cal, markers as mk, source as src  # noqa: E402
from robot.cam2.config import CALIB_DIR, CALIB_JSON, load_cam2, save_camera_keys  # noqa: E402
from robot.cam2.model import CameraModel, load_model  # noqa: E402

INTR = CALIB_DIR / 'cam2_intrinsics.json'
DETECTED = CALIB_DIR / 'detected.json'
PAIRS = CALIB_DIR / 'pairs.json'


def _img(a):
    return src.grab_real() if getattr(a, 'grab', False) else src.read_file(a.image)


def _save_png(path, img):
    import cv2
    path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imencode('.png', img)[1].tofile(str(path))
    print('ghi', path)


def _load_json(p, default):
    return json.loads(Path(p).read_text(encoding='utf-8')) if Path(p).exists() else default


def _dump(p, d):
    Path(p).parent.mkdir(parents=True, exist_ok=True)
    Path(p).write_text(json.dumps(d, indent=1, ensure_ascii=False), encoding='utf-8')


def cmd_sheet(a, cc):
    out = CALIB_DIR / 'print'
    _save_png(out / 'markers_cham.png', mk.make_sheet(cc.touch_ids, cc.marker_mm, dict_name=cc.dictionary))
    _save_png(out / 'markers_co_dinh.png', mk.make_sheet(cc.fixed_ids, cc.marker_mm, dict_name=cc.dictionary))
    _save_png(out / 'charuco.png', mk.charuco_image(cc.charuco, dict_name=cc.dictionary))
    print('In 100% (tat "fit to page"), do lai canh marker / o vuong bang thuoc; sai thi sua marker_mm / square_mm trong cam2_config.yaml.')


def cmd_list(a, cc):
    for i, w, h in src.list_cameras():
        print(f'camera {i}: {w}x{h}')


def cmd_find(a, cc):
    best, rows = src.find_camera(cc)
    if best is None:
        print('KHONG camera nao thay marker cham / co dinh: dat to marker vao khung hinh roi chay lai')
        return 1
    print(f'camera 2 = chi so {best}')
    if a.save:
        save_camera_keys({'index': best})
        print('da ghi camera.index vao cam2_config.yaml')


def cmd_lock(a, cc):
    r = src.auto_lock(cc)
    print(f"focus {r['focus']} (net {r['sharp']:.0f}, tu dong {r['sharp_auto']:.0f}), exposure {r['exposure']}")
    if a.save:
        save_camera_keys({'focus': r['focus'], 'exposure': r['exposure']})
        print('da khoa focus / exposure vao cam2_config.yaml (doi anh sang / cam lai camera: chay lai lock)')


def cmd_unlock(a, cc):
    save_camera_keys({'focus': None, 'exposure': None})
    print('focus / exposure = null (tu dong)')


def cmd_grab(a, cc):
    _save_png(Path(a.out), src.grab_real(cc))


def cmd_intrinsics(a, cc):
    files = sorted(glob.glob(a.images))
    K, dist, rms, n, size = cal.intrinsics_charuco([src.read_file(f) for f in files], cc)
    _dump(INTR, dict(K=K.tolist(), dist=dist.tolist(), rms=rms, n=n, W=size[0], H=size[1], files=len(files)))
    print(f'{n}/{len(files)} anh dung, rms {rms:.3f} px (tot < 0,5), fx {K[0, 0]:.1f} fy {K[1, 1]:.1f} cx {K[0, 2]:.1f} cy {K[1, 2]:.1f} -> {INTR}')


def cmd_detect(a, cc):
    img = _img(a)
    found = mk.detect(img, cc.dictionary)
    _dump(DETECTED, {str(k): v for k, v in sorted(found.items())})
    for k, (u, v) in sorted(found.items()):
        tag = 'cham' if k in cc.touch_ids else ('co dinh' if k in cc.fixed_ids else '?')
        print(f'id {k:3d} ({tag}): u {u:8.2f}  v {v:8.2f}')
    miss = [i for i in cc.touch_ids + cc.fixed_ids if i not in found]
    print(f'{len(found)} marker -> {DETECTED}' + (f' | KHONG thay: {miss}' if miss else ''))


def cmd_touch(a, cc):
    det = _load_json(DETECTED, {})
    if str(a.id) not in det:
        sys.exit(f'id {a.id} chua co trong {DETECTED.name}: chay "detect" truoc (robot ve home, khong che marker)')
    u, v = det[str(a.id)]
    pairs = [p for p in _load_json(PAIRS, []) if p['id'] != a.id]
    p = dict(id=a.id, u=u, v=v, x=a.x, y=a.y, z=a.z - a.pin, z_read=a.z, pin=a.pin)
    pairs.append(p)
    _dump(PAIRS, sorted(pairs, key=lambda q: q['id']))
    print(f'cap id {a.id}: pixel ({u:.2f}, {v:.2f}) <-> dau chot ({a.x:.2f}, {a.y:.2f}, {p["z"]:.2f}) mm | tong {len(pairs)} cap')


def cmd_pairs(a, cc):
    pairs = _load_json(PAIRS, [])
    if a.drop is not None:
        pairs = [p for p in pairs if p['id'] != a.drop]
        _dump(PAIRS, pairs)
    for p in pairs:
        print(f'id {p["id"]:3d}: px ({p["u"]:8.2f}, {p["v"]:8.2f})  robot ({p["x"]:8.2f}, {p["y"]:8.2f}, {p["z"]:7.2f})')
    print(f'{len(pairs)} cap ({PAIRS})')


def cmd_extrinsics(a, cc):
    pairs = _load_json(PAIRS, [])
    if INTR.exists():
        it = _load_json(INTR, {})
        K, dist, W, H = it['K'], it['dist'], it['W'], it['H']
    else:
        print('CANH BAO: chua co noi tham (cam2_intrinsics.json): dung mo hinh gia lap, sai so se lon. Lam buoc noi tham truoc.')
        s = CameraModel.from_sim()
        K, dist, W, H = s.K, None, s.W, s.H
    m, rep = cal.solve_extrinsics(pairs, K, dist, W, H, cc)
    if CALIB_JSON.exists():
        old = _load_json(CALIB_JSON, {})
        CALIB_JSON.with_name('cam2_calib_truoc.json').write_text(json.dumps(old, indent=1, ensure_ascii=False), encoding='utf-8')
    m.save()
    hm = rep['holdout_mm']
    print(f'{rep["n"]} cap: dung {len(rep["fit"])} tinh, loai {rep["outliers"]}, giu kiem tra {rep["holdout"]}')
    print(f'reproj {rep["reproj_px"]:.2f} px | fit max {rep["fit_mm"]["max"]:.2f} mm | '
          + (f'KIEM TRA rms {hm["rms"]:.2f} max {hm["max"]:.2f} mm' if hm else 'khong co diem kiem tra (can >= 9 cap)')
          + f' | bu affine {rep["affine"]} | mat ga z {rep["plate_z"]:.2f} | {rep["mm_per_px"]:.2f} mm/px')
    print(('DAT' if rep['pass'] else f'KHONG DAT (> {cc.max_error_mm:g} mm): kiem lai diem cham / marker / chot') + f' -> {CALIB_JSON}')
    print('Tiep: drift-ref --image <anh vua chup> ; roi cham thu 1 diem moi de doi chieu.')


def cmd_drift_ref(a, cc):
    m = load_model(allow_sim=False)
    ref = cal.drift_reference(m, _img(a), cc)
    m.save()
    print(f'moc troi: {len(ref)}/{len(cc.fixed_ids)} marker co dinh {sorted(int(k) for k in ref)} -> {CALIB_JSON.name}')


def cmd_drift(a, cc):
    m = load_model(allow_sim=False)
    dmax, per, miss = cal.drift_check(m, _img(a), cc)
    for k, d in sorted(per.items()):
        print(f'id {k}: lech {d:.2f} mm')
    if miss:
        print('khong thay:', miss)
    ok = dmax <= cc.drift_max_mm
    print(('OK' if ok else 'CAMERA BI XE DICH -> hieu chuan lai ngoai tham') + f' (max {dmax:.2f} mm, nguong {cc.drift_max_mm:g})')
    return 0 if ok else 4


def cmd_px2robot(a, cc):
    m = load_model()
    z = a.z if a.z is not None else m.plate_z + 15.0
    x, y = m.to_robot(np.array([[a.u, a.v]]), z)[0]
    print(f'({a.u}, {a.v}) px -> X {x:.2f}  Y {y:.2f} mm tren z {z:g} | mo hinh: {m.source}')


def cmd_plate(a, cc):
    from robot.cam2 import plate as pl
    img = _img(a)
    res = pl.find_plate(img)
    out, msg = pl.draw(img, res)
    print(('OK  ' if res.ok else 'KHONG DAT  ') + msg)
    if res.ok:
        print('4 goc (px, TL TR BR BL): ' + ' '.join(f'({u:.1f},{v:.1f})' for u, v in res.corners_px))
    if a.out:
        _save_png(Path(a.out), out)
        print(f'-> {a.out}')
    return 0 if res.ok else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    sub.add_parser('sheet')
    sub.add_parser('list')
    for n in ('find', 'lock'):
        sub.add_parser(n).add_argument('--save', action='store_true')
    sub.add_parser('unlock')
    s = sub.add_parser('grab')
    s.add_argument('--out', required=True)
    s = sub.add_parser('intrinsics')
    s.add_argument('--images', required=True)
    for n in ('detect', 'drift-ref', 'drift', 'plate'):
        s = sub.add_parser(n)
        s.add_argument('--image')
        s.add_argument('--grab', action='store_true', help='chup luon tu camera 2')
    s.add_argument('--out', help='plate: luu anh da ve vung lam viec')
    s = sub.add_parser('touch')
    s.add_argument('--id', type=int, required=True)
    for k in ('x', 'y', 'z'):
        s.add_argument(f'--{k}', type=float, required=True)
    s.add_argument('--pin', type=float, required=True, help='chieu dai chot nhon nho ra khoi mat kep (mm)')
    s = sub.add_parser('pairs')
    s.add_argument('--drop', type=int)
    sub.add_parser('extrinsics')
    s = sub.add_parser('px2robot')
    s.add_argument('--u', type=float, required=True)
    s.add_argument('--v', type=float, required=True)
    s.add_argument('--z', type=float)
    a = ap.parse_args()
    if a.cmd in ('detect', 'drift-ref', 'drift', 'plate') and not (a.image or a.grab):
        sys.exit('can --image FILE hoac --grab')
    cc = load_cam2()
    return globals()['cmd_' + a.cmd.replace('-', '_')](a, cc) or 0


if __name__ == '__main__':
    sys.exit(main())
