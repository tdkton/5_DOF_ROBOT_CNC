"""Luu anh va nhat ky (JSONL) cua camera trong luc van hanh: logs/<thoi gian>_<ten>/events.jsonl + anh PNG (co ve chu thich).

Moi su kien: mot dong JSON {t, kind, cam, ...}. `listeners` la danh sach ham f(kind, data, image_path) de GUI console nhan tin hieu ngay.
Chu thich ve len anh dung chu ASCII (font cua OpenCV khong co dau tieng Viet).
"""
import json
import time
from pathlib import Path

import numpy as np

LOGS = Path(__file__).resolve().parents[1] / 'logs'


class RunLog:
    def __init__(self, name='run', root=None):
        self.dir = Path(root or LOGS) / f'{time.strftime("%Y%m%d_%H%M%S")}_{name}'
        self.dir.mkdir(parents=True, exist_ok=True)
        self.path = self.dir / 'events.jsonl'
        self.n_img = 0
        self.listeners = []
        self.t0 = time.time()

    def event(self, kind, image=None, **data):
        rec = dict(t=round(time.time() - self.t0, 3), kind=kind, **{k: _jsonable(v) for k, v in data.items()})
        p = None
        if image is not None:
            self.n_img += 1
            p = self.dir / f'{self.n_img:03d}_{kind}.png'
            _imwrite(p, image)
            rec['image'] = p.name
        with open(self.path, 'a', encoding='utf-8') as f:
            f.write(json.dumps(rec, ensure_ascii=False) + '\n')
        for fn in list(self.listeners):
            try:
                fn(kind, rec, p)
            except Exception:                                   # noqa: BLE001  (GUI loi khong duoc lam hong nhat ky)
                pass
        return rec

    def read(self):
        if not self.path.exists():
            return []
        return [json.loads(x) for x in self.path.read_text(encoding='utf-8').splitlines() if x.strip()]


def _jsonable(v):
    if isinstance(v, (np.integer,)):
        return int(v)
    if isinstance(v, (np.floating,)):
        return float(v)
    if isinstance(v, np.ndarray):
        return v.tolist()
    if isinstance(v, (set, tuple)):
        return [_jsonable(x) for x in v]
    if isinstance(v, dict):
        return {str(k): _jsonable(x) for k, x in v.items()}
    if isinstance(v, (list,)):
        return [_jsonable(x) for x in v]
    if isinstance(v, (str, int, float, bool)) or v is None:
        return v
    return str(v)


def _imwrite(p, img):
    import cv2
    cv2.imwrite(str(p), img)


def to_bgr(img):
    import cv2
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR) if img.ndim == 2 else img


def annotate_tool(img, cam, tip, obs, title, diameters):
    """Anh camera 1 co khung vung do thanh khoan, nhan ket qua do, khung 4 lo (xanh = co dao, do = trong)."""
    import cv2
    from . import sim_camera as sc
    out = to_bgr(img).copy()
    (u0, v0, _), (u1, v1, _) = (cam.project(np.asarray(tip, float) + np.array([0, 0, sc.BIT_LEN * t]))[0:3] for t in (0.0, 1.0))
    x0, x1 = int(min(u0[0], u1[0]) - 30), int(max(u0[0], u1[0]) + 30)
    y0, y1 = int(min(v0[0], v1[0]) - 10), int(max(v0[0], v1[0]) + 10)
    cv2.rectangle(out, (x0, y0), (x1, y1), (0, 200, 255), 1)
    txt = (f'd={obs.bit.diameter_mm:.2f}mm w={obs.bit.width_px:.1f}px -> mui {obs.diam_idx + 1} conf {obs.confidence:.2f}'
           if obs.bit.present else 'no tool on spindle')
    cv2.putText(out, txt, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2, cv2.LINE_AA)
    cv2.putText(out, title, (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(out, 'sim camera, assumed C260 params', (10, out.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (160, 160, 160), 1, cv2.LINE_AA)
    return out


def annotate_work(img, cam, res, z_top, holes_world=None, title=''):
    """Anh camera 2: duong vien phoi tim duoc (xanh), goc phoi, lo khoan du kien (do)."""
    import cv2
    out = to_bgr(img).copy()
    if res.found:
        P = np.column_stack([res.corners, np.full(4, z_top)])
        u, v, _ = cam.project(P)
        pts = np.round(np.column_stack([u - 0.5, v - 0.5])).astype(np.int32)
        cv2.polylines(out, [pts], True, (0, 255, 0) if res.inside else (0, 0, 255), 2, cv2.LINE_AA)
        for i, p in enumerate(pts):
            cv2.circle(out, tuple(int(x) for x in p), 4, (0, 255, 255), -1)
        if holes_world is not None and len(holes_world):
            H = np.column_stack([np.asarray(holes_world, float), np.full(len(holes_world), z_top)])
            u, v, _ = cam.project(H)
            for a, b in zip(u, v):
                cv2.circle(out, (int(a - 0.5), int(b - 0.5)), 5, (0, 0, 255), 1, cv2.LINE_AA)
        txt = f'wp ({res.x:.1f},{res.y:.1f}) th {res.theta_deg:.1f}deg iou {res.iou:.2f} ' + ('INSIDE' if res.inside else 'OUTSIDE')
    else:
        txt = 'workpiece not found'
    cv2.putText(out, txt, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2, cv2.LINE_AA)
    cv2.putText(out, title, (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
    return out
