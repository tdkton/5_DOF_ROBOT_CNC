"""Chuan bi + kiem tra du lieu train.

    .venv_yolo\\Scripts\\python.exe yolo\\prepare.py <file.zip tai tu Roboflow (YOLO26 segmentation)>
    .venv_yolo\\Scripts\\python.exe yolo\\prepare.py --local     # thu nhanh: lay thang mau da luu "vien sat", khong qua Roboflow

Ket qua: yolo/data/phoi/{train,valid,test}/{images,labels} + data.yaml.
"""
import argparse
import json
import shutil
import sys
import zipfile
from collections import Counter

import yaml

import common as C

SPLITS = ('train', 'valid', 'test')
EXT = ('.jpg', '.jpeg', '.png')


def from_zip(src):
    if C.DATA.exists():
        shutil.rmtree(C.DATA)                                    # chi xoa thu muc du lieu do chinh script nay tao
    C.DATA.mkdir(parents=True)
    with zipfile.ZipFile(src) as z:
        z.extractall(C.DATA)                                     # zipfile tu bo duong dan thoat ra ngoai thu muc
    y = C.DATA / 'data.yaml'
    if not y.exists():
        sys.exit('Zip khong co data.yaml: khi Export tren Roboflow hay chon dinh dang YOLO26 (segmentation).')
    names = yaml.safe_load(y.read_text(encoding='utf-8'))['names']
    return list(names.values()) if isinstance(names, dict) else list(names)


def from_local(samples):
    """Mau LabelMe (GUI_camera2): phien 1-3 -> train, 4 -> valid, 5 -> test; mau khong co phien -> train."""
    names = ['plywood', 'pvc_foam']
    if C.DATA.exists():
        shutil.rmtree(C.DATA)
    skip = 0
    for j in sorted(samples.glob('*.json')):
        d, img = json.loads(j.read_text(encoding='utf-8')), j.with_suffix('.png')
        if d.get('flags', {}).get('can_sua') or not img.exists() or any(s['label'] == 'khac' for s in d['shapes']):
            skip += 1                                            # 'khac': phai quyet dinh tren Roboflow (anh nen)
            continue
        ses = (d.get('meta') or {}).get('phien')
        part = 'test' if ses == 5 else 'valid' if ses == 4 else 'train'
        for sub in ('images', 'labels'):
            (C.DATA / part / sub).mkdir(parents=True, exist_ok=True)
        shutil.copy2(img, C.DATA / part / 'images' / img.name)
        w, h = d['imageWidth'], d['imageHeight']
        rows = [f'{names.index(s["label"])} ' + ' '.join(f'{min(max(x / w, 0), 1):.6f} {min(max(y / h, 0), 1):.6f}' for x, y in s['points'])
                for s in d['shapes'] if s['label'] in names]
        (C.DATA / part / 'labels' / f'{j.stem}.txt').write_text('\n'.join(rows), encoding='utf-8')
    if not (C.DATA / 'train').exists():
        sys.exit(f'Khong co mau dung duoc trong {samples}')
    print(f'Bo qua {skip} mau (can sua vien / co vat lieu khac): dua len Roboflow de dung chung.')
    return names


def check(names):
    """Dem + bat nhan hong. -> (so loi, {split: so anh})."""
    bad, n_img = 0, {}
    for part in SPLITS:
        imgs = [p for p in (C.DATA / part / 'images').glob('*') if p.suffix.lower() in EXT]
        n_img[part] = len(imgs)
        cnt, empty = Counter(), 0
        for p in imgs:
            lab = C.DATA / part / 'labels' / f'{p.stem}.txt'
            rows = lab.read_text(encoding='utf-8').split('\n') if lab.exists() else []
            rows = [r.split() for r in rows if r.strip()]
            empty += not rows
            for r in rows:
                xy = [float(v) for v in r[1:]]
                if not (0 <= int(r[0]) < len(names)) or len(xy) < 6 or len(xy) % 2 or min(xy) < 0 or max(xy) > 1:
                    print(f'  NHAN HONG: {lab.name}: {" ".join(r[:7])}... (khung chu nhat thay vi da giac?)')
                    bad += 1
                    continue
                cnt[names[int(r[0])]] += 1
        print(f'{part:5s}: {len(imgs):4d} anh, {empty:3d} anh khong co phoi, so phoi: {dict(cnt)}')
    return bad, n_img


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('zip', nargs='?')
    ap.add_argument('--local', action='store_true')
    ap.add_argument('--samples', default=str(C.ROOT / 'calibration' / 'cam2' / 'material_samples'))
    a = ap.parse_args()
    if a.local:
        names = from_local(C.Path(a.samples))
    elif a.zip:
        names = from_zip(a.zip)
    else:
        sys.exit(__doc__)
    if sorted(names) != ['plywood', 'pvc_foam']:
        sys.exit(f'Lop phai dung la plywood, pvc_foam; dang la {names}. Sua ten lop tren Roboflow roi export lai.')
    bad, n = check(names)
    if not n['train']:
        sys.exit('Khong co anh train.')
    d = dict(path=C.DATA.as_posix(), train='train/images', val='valid/images', names=dict(enumerate(names)))
    if not n['valid']:
        d['val'] = 'train/images'
        print('CANH BAO: khong co tap valid -> tam kiem tra ngay tren tap train: CHI de thu quy trinh, so lieu khong co nghia.')
    if n['test']:
        d['test'] = 'test/images'
    else:
        print('CANH BAO: khong co tap test (phien 5) -> chua danh gia that duoc.')
    (C.DATA / 'data.yaml').write_text(yaml.safe_dump(d, sort_keys=False), encoding='utf-8')
    print(f'Ghi {C.DATA / "data.yaml"}' + (f'  -  CON {bad} NHAN HONG, sua roi chay lai.' if bad else '  -  san sang train.'))
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
