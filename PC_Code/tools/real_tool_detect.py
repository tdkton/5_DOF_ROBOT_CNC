"""Nhan dien mui khoan tren ANH THAT (camera USB hoac file anh). Chi nhan dien, KHONG noi PLC, khong dieu khien robot.

    python tools/real_tool_detect.py --image anh.png                 # xu ly file anh
    python tools/real_tool_detect.py --cam 3                         # chup 1 khung tu camera chi so 3 (DSHOW), nhan dien, luu anh
    python tools/real_tool_detect.py --cam 3 --watch                 # xem truc tiep, q / Esc de thoat
    python tools/real_tool_detect.py --list                          # chup thu moi chi so camera, luu anh de biet chi so nao la camera nao

Thuat toan (ANH THAT, nen dua tren mau + hinh dang, khong dung anh ve mo phong):
  1. Mui khoan la thep xanh xam tren nen go cam: pixel co (R - B) nho va khong toi.
  2. Giu cau truc thep MANH, DAI, thang (bo cac mang phan chieu rong), mot dau phai co dai kep toi => do la mui khoan, tim goc va mui.
  3. Do rong mui o 25..65% chieu dai nhin thay (doan than, tranh phan sat dai kep va rang xoan o mui), lay trung vi -> pixel.
  4. Ti le: lay be rong dai kep (vung toi) vuong goc truc mui = NUT_D (24 mm, GIA DINH) -> duong kinh mui (mm) uoc tinh,
     phan loai ve mui gan nhat trong bo [drill_set] (config.ini, hien 3,0 / 3,5 / 5,0 / 6,0), kem do tin cay.
GIOI HAN: chua hieu chuan ong kinh (meo, FOV), ti le dua tren dai kep co the lech neu dai kep khac co / nhin xien;
anh sang phan chieu tren go co the lam hong mat na (da loc theo hinh dang); do chinh xac ~ +-1 pixel tren be rong mui.
"""
import argparse
import os
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

DEBUG_VT = False                    # True: in cac ung vien mui thang dung
HILITE_MIN = 190                    # V (HSV) phan vi 90 cua pixel mui phai >= gia tri nay (chinh tren 1 anh: mui 207..227, day cap 164, cot 148)
NUT_D_MM = 24.0                     # GIA DINH (cung gia tri robot/sim_camera.NUT_D)
try:                                 # mm, theo [drill_set] trong config.ini (truoc 2026-12-24 ghi cung bo cu 2,0..3,5)
    from robot.vision_tool import load_diameters
    DRILL_SET = tuple(load_diameters())
except Exception:                    # noqa: BLE001
    DRILL_SET = (3.0, 3.5, 5.0, 6.0)
OUT_DIR = os.path.join(os.path.dirname(HERE), 'logs')


def _drill_set():
    try:
        from robot import config as rc
        ini = rc.read_ini()
        if ini.has_section('drill_set'):
            return tuple(float(x) for x in ini['drill_set']['diameters_mm'].split(','))
    except Exception:                                       # noqa: BLE001
        pass
    return DRILL_SET


def steel_mask(img):
    """Pixel thep xanh xam: (R - B) nho, khong toi. (go cam co R - B lon; vet phan chieu cung nho: loc bang hinh dang o buoc sau)."""
    b, g, r = [x.astype(np.float32) for x in cv2.split(cv2.GaussianBlur(img, (3, 3), 0))]
    return (((r - b) < 22) & (np.maximum(np.maximum(r, g), b) > 45)).astype(np.uint8)


def find_bits(img, steel):
    """Mui khoan = cau truc thep MANH (rong < ~20 px), DAI, thang; mot dau co dai kep toi. -> list dict(axis, root, tip, ...)."""
    big = cv2.morphologyEx(steel, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (23, 23)))
    thin = cv2.subtract(steel, cv2.dilate(big, np.ones((5, 5), np.uint8)))
    thin = cv2.morphologyEx(thin, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    thin = cv2.morphologyEx(thin, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(thin)
    V = cv2.cvtColor(cv2.GaussianBlur(img, (5, 5), 0), cv2.COLOR_BGR2HSV)[..., 2]
    dark = (V < 90).astype(np.uint8)
    H, W = steel.shape
    out = []
    for i in range(1, n):
        if st[i, 4] < 600:
            continue
        ys, xs = np.nonzero(lab == i)
        P = np.column_stack([xs, ys]).astype(np.float32)
        inl = np.ones(len(P), bool)
        for _ in range(4):                                  # khop duong thang ben vung, bo diem lech (mang dai kep / phan chieu dinh kem)
            vx, vy, x0, y0 = cv2.fitLine(P[inl], cv2.DIST_HUBER, 0, 0.01, 0.01).ravel()
            d = np.array([vx, vy])
            c0 = np.array([x0, y0])
            nrm = np.array([-d[1], d[0]])
            inl = np.abs((P - c0) @ nrm) < 9.0
            if inl.sum() < 150:
                break
        if inl.sum() < 150:
            continue
        t = (P[inl] - c0) @ d
        L = float(t.max() - t.min())
        spread = float(np.percentile(np.abs((P[inl] - c0) @ nrm), 90))
        if L < 110 or L / max(2 * spread, 1) < 6 or inl.sum() < 0.35 * L * 6:
            continue
        ends = [c0 + d * t.min(), c0 + d * t.max()]
        score = []
        for k_, e in enumerate(ends):                       # dau co dai kep toi: vung tron 40 px, lui ra ngoai dau 45 px doc truc
            outward = -d if k_ == 0 else d
            ctr = e + outward * 45
            m = np.zeros_like(dark)
            cv2.circle(m, (int(ctr[0]), int(ctr[1])), 40, 1, -1)
            score.append(float((dark & m).sum()) / max(float(m.sum()), 1.0))
        k = int(np.argmax(score))
        if score[k] < 0.25:
            continue
        vv = V[ys[inl], xs[inl]]
        if np.percentile(vv, 90) < HILITE_MIN:              # mui thep co vet sang (phan chieu ranh xoan); day cap den / cot trang tron khong co
            continue
        root, tip = ends[k], ends[1 - k]
        ax = (tip - root) / np.linalg.norm(tip - root)
        comp = np.zeros_like(steel)
        comp[ys[inl], xs[inl]] = 1
        out.append(dict(root=root, tip=tip, axis=ax, length_px=float(np.linalg.norm(tip - root)), nut_score=score[k], comp=comp))
    return out


def _runs(row):
    """Cac chuoi True lien tuc cua mang bool 1 chieu -> [(trai, phai)]."""
    d = np.diff(np.concatenate([[0], row.astype(np.int8), [0]]))
    return list(zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1) - 1))


def find_vertical_tool(img, roi):
    """Che do SPINDLE (camera xa): neo vao DAI KEP, sau do tim mui ngay duoi no.
    1. Dai kep = khoi toi (V < 100) rong 45..100 px, co CANH DAY phang: tren day (12 hang) van rong >= 40 px, duoi day (4..10 hang) gan nhu khong toi.
    2. Mui = net dung hep ngay duoi dai kep, tai cot gan tam dai kep (+-10 px): tuong phan hai phia |g(x) - median(g(x +- 10..16))| >= 15,
       co the SANG hon hoac TOI hon nen (thep phan chieu). Can >= 20 hang lien tiep => ket qua; be rong = be rong tuong duong (px).
    Day cap / vat khac khong co dai kep rong o dau tren nen bi loai. -> dict hoac None."""
    x0, y0, x1, y1 = [int(v) for v in roi]
    H, W = img.shape[:2]
    x0, y0, x1, y1 = max(x0, 20), max(y0, 14), min(x1, W - 20), min(y1, H - 12)
    g = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (3, 3), 0).astype(np.float32)
    V = cv2.cvtColor(cv2.GaussianBlur(img, (3, 3), 0), cv2.COLOR_BGR2HSV)[..., 2]
    D = V < 100
    cands = []
    for y in range(y0 + 14, y1 - 10):
        for l, r in _runs(D[y, x0:x1]):
            wid = r - l + 1
            if not (45 <= wid <= 100):
                continue
            l, r = l + x0, r + x0
            xc = 0.5 * (l + r)
            above = [(_w := [rr - ll + 1 for ll, rr in _runs(D[yy, l - 12:r + 13]) if ll + l - 12 <= xc <= rr + l - 12]) for yy in range(y - 12, y - 1)]
            if sum(1 for w_ in above if w_ and max(w_) >= 40) < 9:
                continue
            below = D[y + 4:y + 11, l + 5:r - 4]
            if below.size and below.mean() > 0.25:
                continue
            cands.append((y, xc, wid))
    if not cands:
        return None
    # chon dai kep co day thap nhat trong cum rong nhat (nhieu hang lien tiep thoa)
    cands.sort(key=lambda c: -c[0])
    seen, picks = [], []
    for c in cands:                                          # bo trung (cung dai kep o nhieu hang sat nhau)
        if all(abs(c[0] - q[0]) > 6 or abs(c[1] - q[1]) > 15 for q in seen):
            seen.append(c)
            picks.append(c)
    found = []
    for y_b, xc, wid in picks[:12]:
        rows = []
        for y in range(y_b + 3, min(y_b + 110, H - 10)):
            best = None
            for k in range(int(xc) - 10, int(xc) + 11):
                sl, sr = float(np.median(g[y, k - 16:k - 9])), float(np.median(g[y, k + 10:k + 17]))
                if abs(sl - sr) > 30:                       # hai ben nen khac nhau (mep vat lon, khong phai net manh tren nen dong nhat)
                    continue
                side = 0.5 * (sl + sr)
                d = g[y, k] - side
                if best is None or abs(d) > abs(best[1]):
                    best = (k, d, side)
            if best is None or abs(best[1]) < 15:
                rows.append(None)
                continue
            k, d, side = best
            sgn = 1.0 if d > 0 else -1.0
            lo, hi = k - 7, k + 8
            ew = float(np.clip(sgn * (g[y, lo:hi] - side), 0, None).sum() / abs(d))
            rows.append((y, k, ew))
        ok = [r for r in rows if r is not None]
        if len(ok) < 20 or ok[0][0] > y_b + 3 + 14:
            continue
        xs = np.array([r[1] for r in ok], float)
        xm = float(np.median(xs))
        sel = [r for r in ok if abs(r[1] - xm) <= 2.5]
        if len(sel) < 20:
            continue
        wmed = float(np.median([r[2] for r in sel]))
        if wmed > 8.5:                                      # mui 2..3.5 mm o khoang cach nay chi ~4..9 px; rong hon = day cap / than may
            continue
        found.append(dict(nut_center=(xc, y_b - 20), nut_bottom=int(y_b), nut_w_px=float(wid), bit_x=xm, y_top=int(y_b), y_bot=int(max(r[0] for r in sel)),
                          n_rows=len(sel), width_px=float(np.median([r[2] for r in sel])), contrast=0.0))
    if not found:
        return None
    return max(found, key=lambda f: f['n_rows'])             # mui that: net dung dai va lien tuc nhat duoi dai kep


def measure_bit(img, steel, bit):
    """Be rong mui (px) = trung vi do rong mat na thep vuong goc truc o 25..65% chieu dai; be rong dai kep (px) vuong goc truc."""
    H, W = steel.shape
    root, ax = bit['root'], bit['axis']
    nrm = np.array([-ax[1], ax[0]])
    L = bit['length_px']
    sm = cv2.morphologyEx(steel, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    widths = []
    for s in np.arange(0.25 * L, 0.65 * L, 1.0):
        centre = root + ax * s
        w = 0
        for sign in (1, -1):
            k = 0
            while k < 16:
                x, y = int(round(centre[0] + sign * nrm[0] * k)), int(round(centre[1] + sign * nrm[1] * k))
                if not (0 <= x < W and 0 <= y < H) or not sm[y, x]:
                    break
                k += 1
            w += k
        widths.append(w)
    w_px = float(np.median(widths))
    # dai kep: pixel toi quanh goc mui, trong hop doc truc [-95, +5] x vuong goc +-48 (khong lan sang dai kep ben canh)
    V = cv2.cvtColor(cv2.GaussianBlur(img, (5, 5), 0), cv2.COLOR_BGR2HSV)[..., 2]
    ys, xs = np.nonzero(V < 95)
    P = np.column_stack([xs, ys]).astype(float) - root
    a_ = P @ ax
    p_ = P @ nrm
    sel = (a_ > -100) & (a_ < 6) & (np.abs(p_) < 55)
    if sel.sum() < 300:
        nut_w = float('nan')
    else:
        pp = p_[sel]
        nut_w = float(np.percentile(pp, 98) - np.percentile(pp, 2))
    return dict(width_px=w_px, nut_w_px=nut_w, widths=np.array(widths))


def classify(res, dset):
    est = res['width_px'] / res['nut_w_px'] * NUT_D_MM
    diffs = [abs(est - d) for d in dset]
    k = int(np.argmin(diffs))
    srt = sorted(diffs)
    margin = (srt[1] - srt[0]) if len(srt) > 1 else 0.5
    return est, k, dset[k], float(min(1.0, margin / 0.5))


ROI_FILE = os.path.join(OUT_DIR, 'real_tool_roi.json')


def default_roi(shape):
    """Mac dinh khi chua chon: dai giua anh phia tren giá dao (x 20..85 %, y 0..78 %). Nen chon lai bang chuot (keo trong cua so --watch)."""
    h, w = shape[:2]
    return (int(0.20 * w), 0, int(0.85 * w), int(0.78 * h))


def load_roi(shape):
    import json
    try:
        with open(ROI_FILE, encoding='utf-8') as f:
            r = json.load(f)
        return tuple(int(v) for v in r['roi'])
    except Exception:                                       # noqa: BLE001
        return default_roi(shape)


def save_roi(roi):
    import json
    os.makedirs(OUT_DIR, exist_ok=True)
    with open(ROI_FILE, 'w', encoding='utf-8') as f:
        json.dump({'roi': [int(v) for v in roi]}, f)


def process(img, annotate=True, roi=None):
    """roi = (x0, y0, x1, y1) pixel: chi xet mui trong vung nay (vung spindle). None -> doc file ROI hoac mac dinh."""
    dset = _drill_set()
    roi = roi or load_roi(img.shape)
    steel = steel_mask(img)
    zm = np.zeros_like(steel)
    zm[max(roi[1], 0):roi[3], max(roi[0], 0):roi[2]] = 1
    steel = steel * zm
    bits = find_bits(img, steel)
    out = img.copy()
    if annotate:
        cv2.rectangle(out, (roi[0], roi[1]), (roi[2], roi[3]), (255, 200, 0), 2)
        cv2.putText(out, 'vung spindle (keo chuot de chon lai)', (roi[0] + 6, roi[1] + 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 200, 0), 1)
    results = []
    vt = find_vertical_tool(img, roi)
    if vt is not None and not bits:
        est = vt['width_px'] / vt['nut_w_px'] * NUT_D_MM
        k = int(np.argmin([abs(est - d_) for d_ in dset]))
        srt = sorted(abs(est - d_) for d_ in dset)
        results.append(dict(i=0, found=True, mode='spindle', center=vt['nut_center'], width_px=vt['width_px'], nut_w_px=vt['nut_w_px'],
                            length_px=float(vt['y_bot'] - vt['nut_bottom']), est_mm=est, nearest_mm=dset[k],
                            conf=float(min(1.0, (srt[1] - srt[0]) / 0.5))))
        if annotate:
            cv2.line(out, (int(vt['bit_x']), vt['y_top']), (int(vt['bit_x']), vt['y_bot']), (0, 255, 0), 2)
            cv2.rectangle(out, (int(vt['nut_center'][0] - vt['nut_w_px'] / 2), int(vt['nut_bottom'] - 40)),
                          (int(vt['nut_center'][0] + vt['nut_w_px'] / 2), int(vt['nut_bottom'])), (0, 255, 255), 1)
            cv2.putText(out, f'MUI tren spindle: ~{dset[k]:g} mm (uoc {est:.2f}, rong {vt["width_px"]:.1f}px)',
                        (int(vt['nut_center'][0]) + 30, int(vt['nut_bottom']) + 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
    for i, bit in enumerate(sorted(bits, key=lambda b: b['root'][1])):
        m = measure_bit(img, steel, bit)
        res = dict(width_px=m['width_px'], nut_w_px=m['nut_w_px'])
        ok_scale = np.isfinite(m['nut_w_px']) and m['nut_w_px'] > 20
        if ok_scale:
            est, k, d_nom, conf = classify(res, dset)
        else:
            est, k, d_nom, conf = float('nan'), -1, float('nan'), 0.0
        results.append(dict(i=i, found=True, center=tuple(bit['root']), width_px=m['width_px'], nut_w_px=m['nut_w_px'],
                            length_px=bit['length_px'], est_mm=est, nearest_mm=d_nom, conf=conf))
        if annotate:
            r0, t0 = bit['root'], bit['tip']
            cv2.line(out, (int(r0[0]), int(r0[1])), (int(t0[0]), int(t0[1])), (0, 255, 0), 1)
            cv2.circle(out, (int(t0[0]), int(t0[1])), 5, (0, 255, 0), -1)
            cnts, _ = cv2.findContours(bit['comp'].astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(out, cnts, -1, (0, 255, 255), 1)
            txt = f'#{i + 1}: {d_nom:g} mm (est {est:.2f})' if ok_scale else f'#{i + 1}: w {m["width_px"]:.1f}px, khong co ti le'
            cv2.putText(out, txt, (int(min(r0[0], t0[0])), int(min(r0[1], t0[1])) - 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    return results, out


def print_results(results):
    if not results:
        print('KHONG thay mui khoan nao (cau truc thep manh + dai kep toi). Kiem tra anh sang / goc camera.')
    for r in results:
        if not r['found']:
            print(f'  dai kep #{r["i"] + 1} tai ({r["center"][0]:.0f}, {r["center"][1]:.0f}): khong thay mui khoan')
        else:
            print(f'  [{r.get("mode", "ngang")}] mui #{r["i"] + 1}, goc tai ({r["center"][0]:.0f}, {r["center"][1]:.0f}): be rong mui {r["width_px"]:.1f} px, '
                  f'dai kep {r["nut_w_px"]:.0f} px, dai {r["length_px"]:.0f} px -> uoc tinh {r["est_mm"]:.2f} mm, '
                  f'gan nhat {r["nearest_mm"]:g} mm (tin cay {r["conf"]:.2f})')


def open_cam(idx, width=1280, height=720):
    cap = cv2.VideoCapture(idx, cv2.CAP_DSHOW)
    if not cap.isOpened():
        return None
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    return cap


def grab(cap, skip=10):
    f = None
    for _ in range(skip):
        ok, f2 = cap.read()
        if ok:
            f = f2
        time.sleep(0.03)
    return f


def watch_qt(cap, idx):
    """Cua so truc tiep bang Qt (opencv-python-headless trong .venv khong co cv2.imshow). Phim: Q / Esc thoat, S luu khung."""
    from qtpy import QtCore, QtGui, QtWidgets
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    lab = QtWidgets.QLabel()
    lab.setWindowTitle(f'Nhan dien mui khoan - camera {idx} (keo chuot chon vung spindle; Q/Esc thoat, S luu khung)')
    lab.setMinimumSize(960, 540)
    lab.setScaledContents(True)
    state = dict(out=None, n=0, t0=time.time(), fps=0.0, roi=None, drag=None, img_wh=(1280, 720))

    def tick():
        ok, f = cap.read()
        if not ok:
            return
        res, out = process(f, roi=state['roi'] if state['roi'] else None)
        state['out'] = out
        state['n'] += 1
        if state['n'] % 10 == 0:
            state['fps'] = 10 / max(time.time() - state['t0'], 1e-6)
            state['t0'] = time.time()
        cv2.putText(out, f'{len(res)} mui | {state["fps"]:.1f} fps', (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
        rgb = cv2.cvtColor(out, cv2.COLOR_BGR2RGB)
        h, w = rgb.shape[:2]
        state['img_wh'] = (w, h)
        if state['roi'] is None:
            state['roi'] = load_roi(rgb.shape)
        lab.setPixmap(QtGui.QPixmap.fromImage(QtGui.QImage(rgb.data, w, h, 3 * w, QtGui.QImage.Format_RGB888).copy()))

    def keypress(ev):
        if ev.key() in (QtCore.Qt.Key_Q, QtCore.Qt.Key_Escape):
            lab.close()
        elif ev.key() == QtCore.Qt.Key_S and state['out'] is not None:
            p = os.path.join(OUT_DIR, f'real_tool_{time.strftime("%H%M%S")}.png')
            cv2.imwrite(p, state['out'])
            print('luu', p, flush=True)

    def to_img(ev):
        w, h = state['img_wh']
        pt = ev.position() if hasattr(ev, 'position') else ev.pos()
        return int(min(max(pt.x() * w / max(lab.width(), 1), 0), w - 1)), int(min(max(pt.y() * h / max(lab.height(), 1), 0), h - 1))

    def mpress(ev):
        state['drag'] = to_img(ev)

    def mmove(ev):
        if state['drag'] is not None:
            x0, y0 = state['drag']
            x1, y1 = to_img(ev)
            state['roi'] = (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))

    def mrelease(ev):
        if state['drag'] is not None:
            mmove(ev)
            r = state['roi']
            state['drag'] = None
            if r[2] - r[0] > 40 and r[3] - r[1] > 40:
                save_roi(r)
                print('luu vung spindle', r, flush=True)

    lab.mousePressEvent, lab.mouseMoveEvent, lab.mouseReleaseEvent = mpress, mmove, mrelease
    lab.keyPressEvent = keypress
    timer = QtCore.QTimer()
    timer.timeout.connect(tick)
    timer.start(30)
    lab.show()
    print('Cua so truc tiep dang mo. Dong cua so hoac Q / Esc de thoat.', flush=True)
    app.exec()


def main():
    ap = argparse.ArgumentParser(description='Nhan dien mui khoan tren anh that (khong noi PLC)')
    ap.add_argument('--image')
    ap.add_argument('--cam', type=int)
    ap.add_argument('--watch', action='store_true')
    ap.add_argument('--list', action='store_true')
    ap.add_argument('--roi', default=None, help='x0,y0,x1,y1 pixel: vung spindle (luu lai), mac dinh doc logs/real_tool_roi.json')
    ap.add_argument('--out', default=None, help='file anh ket qua (mac dinh logs/real_tool_*.png)')
    a = ap.parse_args()
    os.makedirs(OUT_DIR, exist_ok=True)
    if a.roi:
        save_roi([int(v) for v in a.roi.split(',')])
    stamp = time.strftime('%Y%m%d_%H%M%S')

    if a.list:
        for i in range(6):
            cap = open_cam(i)
            if cap is None:
                print(f'chi so {i}: khong mo duoc')
                continue
            f = grab(cap)
            cap.release()
            if f is None:
                print(f'chi so {i}: mo duoc nhung khong doc khung')
                continue
            p = os.path.join(OUT_DIR, f'cam_index_{i}_{stamp}.png')
            cv2.imwrite(p, f)
            print(f'chi so {i}: {f.shape[1]}x{f.shape[0]}, sang trung binh {f.mean():.1f}, luu {p}')
        return

    if a.image:
        img = cv2.imread(a.image)
        if img is None:
            print('khong doc duoc anh', a.image)
            sys.exit(1)
        res, out = process(img)
        print_results(res)
        p = a.out or os.path.join(OUT_DIR, f'real_tool_{stamp}.png')
        cv2.imwrite(p, out)
        print('luu', p)
        return

    if a.cam is None:
        ap.error('can --image, --cam hoac --list')
    cap = open_cam(a.cam)
    if cap is None:
        print('khong mo duoc camera chi so', a.cam, '(thu --list)')
        sys.exit(1)
    if a.watch:
        watch_qt(cap, a.cam)
        cap.release()
        return
    f = grab(cap)
    cap.release()
    if f is None:
        print('khong doc duoc khung')
        sys.exit(1)
    raw = os.path.join(OUT_DIR, f'real_raw_{stamp}.png')
    cv2.imwrite(raw, f)
    res, out = process(f)
    print_results(res)
    p = a.out or os.path.join(OUT_DIR, f'real_tool_{stamp}.png')
    cv2.imwrite(p, out)
    print('luu anh goc', raw, '| anh ket qua', p)


if __name__ == '__main__':
    main()
