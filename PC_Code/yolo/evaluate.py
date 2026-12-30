"""Danh gia model tren tap test (phien 5); khong co test thi dung valid.

    .venv_yolo\\Scripts\\python.exe yolo\\evaluate.py [--model yolo\\models\\phoi.pt] [--conf 0.5]

In: chi so cua ultralytics, bang nham lan go <-> foam, so phoi sot / bao thua, va do lech vien (mm, uoc theo --mm-per-px).
"""
import argparse

import cv2
import numpy as np

import common as C


def mask(poly, shape):
    m = np.zeros(shape, np.uint8)
    cv2.fillPoly(m, [np.asarray(poly).round().astype(np.int32)], 1)
    return m


def edge_error(a, b):
    """Khoang cach (px) tu vien du doan a den vien nhan b, lay phan vi 95."""
    ca, _ = cv2.findContours(a, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    cb = np.zeros_like(b)
    cv2.drawContours(cb, cv2.findContours(b, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], -1, 1, 1)
    dist = cv2.distanceTransform(1 - cb, cv2.DIST_L2, 3)
    p = np.vstack(ca)[:, 0]
    return float(np.percentile(dist[p[:, 1], p[:, 0]], 95))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--data', default=None)
    ap.add_argument('--model', default=str(C.BEST))
    ap.add_argument('--imgsz', type=int, default=640)
    ap.add_argument('--conf', type=float, default=0.5)
    ap.add_argument('--mm-per-px', type=float, default=0.47, help='ti le anh GOC 1920x1080')
    a = ap.parse_args()
    from ultralytics import YOLO
    path, d = C.read_data(a.data)
    split = 'test' if d.get('test') else 'val'
    if split == 'val':
        print('CANH BAO: khong co tap test, danh gia tren valid (so lieu lac quan hon thuc te).')
    if d[split] == d['train']:
        print('!!! KHONG CO TAP KIEM: dang cham tren CHINH ANH DA HOC, so lieu KHONG CO NGHIA. Them phien 4 / 5.')
    onnx = a.model.lower().endswith('.onnx')                      # .onnx: cham dung bo doc ma chuong trinh khoan dung
    model = None if onnx else YOLO(a.model)
    if not onnx:
        model.val(data=str(path), split=split, imgsz=a.imgsz, workers=0, project=str(C.RUNS), name='val', plots=True)
    names = [d['names'][i] for i in sorted(d['names'])]
    img_dir = C.Path(d['path']) / d[split if split == 'test' else 'val']
    cols = names + ['SOT']
    table = {n: dict.fromkeys(cols, 0) for n in names}
    extra, errs, files = dict.fromkeys(names, 0), [], sorted(img_dir.glob('*'))
    for f in files:
        if onnx:
            from robot.cam2 import yolo
            im = cv2.imdecode(np.fromfile(str(f), np.uint8), cv2.IMREAD_COLOR)
            h, w = im.shape[:2]
            preds = [(n, m.astype(np.uint8)) for n, _, m in yolo.infer(im, C.Path(a.model).resolve(), a.conf)]
        else:
            r = model.predict(str(f), imgsz=a.imgsz, conf=a.conf, verbose=False)[0]
            h, w = r.orig_shape
            preds = [(model.names[int(c)], mask(p, (h, w))) for p, c in zip(r.masks.xy, r.boxes.cls)] if r.masks is not None else []
        lab = img_dir.parent / 'labels' / f'{f.stem}.txt'
        for row in (lab.read_text(encoding='utf-8').split('\n') if lab.exists() else []):
            v = row.split()
            if not v:
                continue
            gt_name, gt = names[int(v[0])], mask(np.array(v[1:], float).reshape(-1, 2) * (w, h), (h, w))
            iou = [(gt & m).sum() / max((gt | m).sum(), 1) for _, m in preds]
            if iou and max(iou) >= 0.5:
                got, m = preds.pop(int(np.argmax(iou)))
                table[gt_name][got] += 1
                errs.append(edge_error(m, gt))
            else:
                table[gt_name]['SOT'] += 1
        for n, _ in preds:
            extra[n] += 1
    print(f'\n=== {len(files)} anh ({split}), conf >= {a.conf} ===')
    print('that \\ doan ' + ''.join(f'{c:>10s}' for c in cols))
    for n in names:
        print(f'{n:12s}' + ''.join(f'{table[n][c]:10d}' for c in cols))
    print(f'Bao thua (khong co trong nhan): {extra}')
    total = sum(sum(t.values()) for t in table.values())
    ok = sum(table[n][n] for n in names)
    print(f'Dung vat lieu + tim thay: {ok}/{total}')
    if errs:
        k = a.mm_per_px * (1920 / w if w != 1920 else 1)
        print(f'Do lech vien (phan vi 95 moi phoi): trung vi {np.median(errs) * k:.1f} mm, xau nhat {max(errs) * k:.1f} mm. '
              'Vung an toan cach mep hien la 10 mm: lech lon hon vai mm thi KHONG dung vien YOLO de kiem mep.')


if __name__ == '__main__':
    main()
