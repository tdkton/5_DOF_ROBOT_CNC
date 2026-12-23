"""Nhan dien vat lieu phoi tren anh camera 2 (van ep / bakelite / POM / PVC foam).

Dac trung (vung chon tren mat phoi, ROI):
  - mau: trung binh + do lech L*a*b* sau khi CAN BANG TRANG bang o the xam / giay trang co dinh trong khung (ref ROI) neu co;
  - van: histogram LBP 8 lan can (10 bin), do 'co huong' cua gradient (van go co huong ro, POM / PVC thi khong), do nhieu L.
Phan loai: Gauss tung lop (trung binh + phuong sai duong cheo, co san tran) -> khoang cach Mahalanobis; xa moi lop -> 'khong ro'.
Mau huan luyen: 10-20 anh moi vat lieu, chup o nhieu luc trong ngay. CHUA kiem tren anh that: chi kiem duong ong (cam2_selftest).
"""
import json
from pathlib import Path

import numpy as np

from .config import CALIB_DIR

MODEL_JSON = CALIB_DIR / 'material_model.json'
REJECT = 4.0               # khoang cach Mahalanobis chuan hoa (theo so chieu) lon hon -> khong ro


def _crop(img, roi):
    x, y, w, h = [int(round(a)) for a in roi]
    return img[max(0, y):y + h, max(0, x):x + w]


def features(img, roi, ref_roi=None):
    import cv2
    a = _crop(img, roi).astype(np.float32)
    if ref_roi is not None:                                  # can bang trang theo vung tham chieu (trang / xam)
        r = _crop(img, ref_roi).reshape(-1, 3).astype(np.float32).mean(0)
        a = np.clip(a * (r.mean() / np.maximum(r, 1.0)), 0, 255)
    lab = cv2.cvtColor(a.astype(np.uint8), cv2.COLOR_BGR2LAB).reshape(-1, 3).astype(np.float32)
    col = np.concatenate([lab.mean(0), lab.std(0)])
    col[0] = 0.0 if ref_roi is None else col[0]              # khong co tham chieu: bo do sang tuyet doi (doi theo den)
    g = cv2.cvtColor(a.astype(np.uint8), cv2.COLOR_BGR2GRAY).astype(np.float32)
    g = cv2.GaussianBlur(g, (3, 3), 0)
    c = g[1:-1, 1:-1]
    code = np.zeros(c.shape, np.int32)
    nb = [g[:-2, :-2], g[:-2, 1:-1], g[:-2, 2:], g[1:-1, 2:], g[2:, 2:], g[2:, 1:-1], g[2:, :-2], g[1:-1, :-2]]
    bits = np.stack([(n >= c) for n in nb], 0).astype(np.int32)
    trans = np.abs(np.diff(np.concatenate([bits, bits[:1]], 0), axis=0)).sum(0)
    ones = bits.sum(0)
    code = np.where(trans <= 2, ones, 9)                      # LBP 'uniform' xoay bat bien: 0..8 + 9 (khong deu)
    lbp = np.bincount(code.ravel(), minlength=10).astype(np.float32)
    lbp /= max(lbp.sum(), 1.0)
    gx, gy = cv2.Sobel(g, cv2.CV_32F, 1, 0), cv2.Sobel(g, cv2.CV_32F, 0, 1)
    jxx, jyy, jxy = (gx * gx).mean(), (gy * gy).mean(), (gx * gy).mean()
    coh = np.sqrt((jxx - jyy) ** 2 + 4 * jxy ** 2) / max(jxx + jyy, 1e-6)
    return np.concatenate([col, lbp, [coh, np.log1p(g.std())]]).astype(float)


class MaterialModel:
    def __init__(self, classes=None):
        self.classes = classes or {}                         # key -> dict(mean, var, n)

    def train(self, samples):
        """samples: list (key, vecto dac trung)."""
        by = {}
        for k, f in samples:
            by.setdefault(k, []).append(np.asarray(f, float))
        allf = np.vstack([f for v in by.values() for f in v])
        floor = allf.var(0) * 0.05 + 1e-6
        self.classes = {k: dict(mean=np.mean(v, 0).tolist(), var=(np.var(v, 0) + floor).tolist(), n=len(v)) for k, v in by.items()}
        return self

    def predict(self, f):
        """-> (key hoac None neu khong ro, {key: khoang cach})."""
        if not self.classes:
            return None, {}
        f = np.asarray(f, float)
        d = {k: float(np.sqrt(np.mean((f - np.array(c['mean'])) ** 2 / np.array(c['var'])))) for k, c in self.classes.items()}
        k = min(d, key=d.get)
        return (k if d[k] <= REJECT else None), d

    def save(self, path=MODEL_JSON):
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        Path(path).write_text(json.dumps(self.classes, indent=1), encoding='utf-8')

    @classmethod
    def load(cls, path=MODEL_JSON):
        p = Path(path)
        return cls(json.loads(p.read_text(encoding='utf-8')) if p.exists() else {})
