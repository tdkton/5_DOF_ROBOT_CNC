"""Xuat anh mau phoi camera 2 (calibration/cam2/material_samples) ra COCO JSON de tai len Roboflow (Instance Segmentation).
Chi doc mau + ghi file tren may nay: KHONG tu gui gi len mang. Khong noi PLC / camera.

    python tools/cam2_roboflow.py            # xuat cac anh CHUA xuat -> dataset/cam2_roboflow/dot_<thoi gian>/
    python tools/cam2_roboflow.py --all      # xuat lai tat ca

  da_du/     vien + ten da xac nhan luc chup: tai len, luot nhanh roi duyet
  can_sua/   da tich "Vien chua sat hoac con sot phoi": tai len roi sua vien tren Roboflow
  valid_da_du/, valid_can_sua/  anh phien 4 cua GUI_camera2: tai len va chon tap Valid
  test_da_du/, test_can_sua/    anh phien 5: tai len va chon tap Test
2 lop: plywood, pvc_foam. Nhan 'khac' (vat lieu khac) khong xuat -> la nen, day may khong nham vat la.
"""
import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from robot.cam2.workpiece import SAMPLE_DIR  # noqa: E402

OUT = ROOT / 'dataset' / 'cam2_roboflow'
CLASSES = ('plywood', 'pvc_foam')


def _area(p):
    x, y = p[:, 0], p[:, 1]
    return float(abs(np.dot(x, np.roll(y, 1)) - np.dot(y, np.roll(x, 1))) / 2)


def export(src=SAMPLE_DIR, out=OUT, every=False, log=print):
    done = set() if every else {p.stem for p in Path(out).glob('dot_*/*/*.jpg')}
    coco, skip = {}, []
    batch = Path(out) / time.strftime('dot_%Y%m%d_%H%M%S')
    for fp in sorted(Path(src).glob('*.png')):
        if fp.stem in done:
            continue
        try:
            d = json.loads(fp.with_suffix('.json').read_text(encoding='utf-8'))
            shapes = d['shapes']
        except (OSError, ValueError, KeyError):
            skip.append(f'{fp.name}: thieu / hong file nhan .json')
            continue
        im = cv2.imdecode(np.fromfile(str(fp), np.uint8), cv2.IMREAD_COLOR)
        if im is None:
            skip.append(f'{fp.name}: anh hong')
            continue
        h, w = im.shape[:2]
        part = 'can_sua' if d.get('flags', {}).get('can_sua') else 'da_du'
        part = {4: 'valid_', 5: 'test_'}.get((d.get('meta') or {}).get('phien'), '') + part   # tach rieng de chon dung tap
        c = coco.setdefault(part, dict(info={'description': 'Phoi camera 2'}, licenses=[], images=[], annotations=[],
                                       categories=[dict(id=i + 1, name=n, supercategory='phoi') for i, n in enumerate(CLASSES)]))
        (batch / part).mkdir(parents=True, exist_ok=True)
        (batch / part / f'{fp.stem}.jpg').write_bytes(cv2.imencode('.jpg', im, [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tobytes())
        iid = len(c['images']) + 1
        c['images'].append(dict(id=iid, file_name=f'{fp.stem}.jpg', width=w, height=h))
        for s in shapes:
            p = np.clip(np.asarray(s['points'], float).reshape(-1, 2), 0, [w, h])
            if s['label'] not in CLASSES or len(p) < 3:
                continue
            x0, y0 = p.min(0)
            bw, bh = p.max(0) - p.min(0)
            c['annotations'].append(dict(id=len(c['annotations']) + 1, image_id=iid, category_id=CLASSES.index(s['label']) + 1, iscrowd=0,
                                         segmentation=[p.round(2).ravel().tolist()], area=round(_area(p), 1),
                                         bbox=[round(float(v), 2) for v in (x0, y0, bw, bh)]))
    for part, c in coco.items():
        (batch / part / '_annotations.coco.json').write_text(json.dumps(c, ensure_ascii=False), encoding='utf-8')
        n = [sum(a['category_id'] == i + 1 for a in c['annotations']) for i in range(2)]
        log(f'{part}: {len(c["images"])} anh, {n[0]} go ep, {n[1]} PVC foam')
    for s in skip:
        log('BO QUA ' + s)
    log(f'Thu muc: {batch}' if coco else 'Khong co anh moi de xuat (xuat lai tat ca: --all).')
    return batch if coco else None


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--all', action='store_true', help='xuat lai ca anh da xuat')
    b = export(every=ap.parse_args().all)
    if b and sys.platform == 'win32':
        import os
        os.startfile(b)
