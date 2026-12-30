"""Chay model YOLO26-seg (ONNX, xuat bang yolo/export.py) de quyet dinh VAT LIEU phoi. Can onnxruntime; KHONG can torch.

Bat bang cam2_config.yaml: workpiece.yolo_model (mac dinh tat). Vien phoi va kiem mep van do workpiece.py do bang anh ga trong;
YOLO chi thay vat lieu cua tung vien. Khong khop / loi -> vat lieu '' (khong ro), KHONG tu quay ve cach cu.
Huong dan: docs/vision/huan_luyen_yolo.md.
"""
import ast
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]                       # PC_Code
_CACHE = {}


def _session(path):
    p = Path(path) if Path(path).is_absolute() else ROOT / path
    key = (str(p), p.stat().st_mtime)                            # export lai -> nap lai
    if key not in _CACHE:
        import onnxruntime as ort
        s = ort.InferenceSession(str(p), providers=['CPUExecutionProvider'])
        names = ast.literal_eval(s.get_modelmeta().custom_metadata_map['names'])
        _CACHE.clear()
        _CACHE[key] = (s, names)
    return _CACHE[key]


def infer(img, path, conf=0.5, iou=0.7):
    """Anh BGR -> list (ten lop, do tin, mask bool cung co anh), do tin cao truoc."""
    import cv2
    s, names = _session(path)
    size = s.get_inputs()[0].shape[2]
    h, w = img.shape[:2]
    k = min(size / h, size / w)
    nh, nw = round(h * k), round(w * k)
    top, left = (size - nh) // 2, (size - nw) // 2
    box = np.full((size, size, 3), 114, np.uint8)                # letterbox giong luc train
    box[top:top + nh, left:left + nw] = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    x = box[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0
    det, proto = s.run(None, {s.get_inputs()[0].name: x})
    nc, nm = len(names), proto.shape[1]
    if det.ndim != 3 or det.shape[1] != 4 + nc + nm:             # chi ho tro dau ra tho [1, 4+nc+32, n] (da kiem voi ultralytics 8.4.264)
        raise RuntimeError(f'dau ra ONNX la {det.shape}, can (1, {4 + nc + nm}, n)')
    d = det[0].T
    cls = d[:, 4:4 + nc].argmax(1)
    sc = d[np.arange(len(d)), 4 + cls]
    keep = sc >= conf
    d, cls, sc = d[keep], cls[keep], sc[keep]
    if not len(d):
        return []
    xywh = np.column_stack([d[:, 0] - d[:, 2] / 2, d[:, 1] - d[:, 3] / 2, d[:, 2], d[:, 3]])
    idx = np.array(cv2.dnn.NMSBoxes(xywh.tolist(), sc.tolist(), conf, iou)).reshape(-1)   # chung cho moi lop: 1 phoi chi 1 vat lieu
    ph, pw = proto.shape[2:]
    out = []
    for i in sorted(idx, key=lambda i: -sc[i]):
        m = 1.0 / (1.0 + np.exp(-np.tensordot(d[i, 4 + nc:], proto[0], 1)))
        m = cv2.resize(m.astype(np.float32), (size, size), interpolation=cv2.INTER_LINEAR)
        bx, by, bw, bh = xywh[i]
        clip = np.zeros(m.shape, bool)
        clip[max(int(by), 0):int(by + bh) + 1, max(int(bx), 0):int(bx + bw) + 1] = True
        m = ((m > 0.5) & clip)[top:top + nh, left:left + nw]
        out.append((names[int(cls[i])], float(sc[i]), cv2.resize(m.astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST) > 0))
    return out


def apply(img, rs, cfg):
    """Thay vat lieu / do tin cua cac WpResult (vien do bang cach cu) bang ket qua YOLO."""
    import cv2
    from .workpiece import LABELS
    ok = [r for r in rs if r.ok]
    if not ok:
        return rs
    try:
        dets = [(n, c, m) for n, c, m in infer(img, cfg.yolo_model, cfg.yolo_conf) if n in ('plywood', 'pvc_foam')]
        err = ''
    except Exception as e:                                       # noqa: BLE001
        dets, err = [], f'YOLO lỗi: {type(e).__name__}: {e}'
    for r in ok:
        a = np.zeros(img.shape[:2], np.uint8)
        cv2.fillPoly(a, [np.asarray(r.contour_px).round().astype(np.int32)], 1)
        a = a > 0
        iou = [(a & m).sum() / max((a | m).sum(), 1) for _, _, m in dets]
        if iou and max(iou) >= 0.5:
            r.material, r.conf, _ = dets.pop(int(np.argmax(iou)))
            why = f'YOLO {r.conf * 100:.0f}%'
            r.feats['p_ply'] = r.conf if r.material == 'plywood' else 1.0 - r.conf
        else:
            r.material, r.conf, why = '', 0.0, err or 'YOLO không xác nhận viền này'
        r.feats['agree'] = 1.0
        r.feats.pop('tiles', None)
        r.msg = f'{r.msg.split(" · ")[0]} · {LABELS[r.material]} ({why})'
    if dets:
        ok[0].note = (ok[0].note + ' · ' if ok[0].note else '') + f'YOLO thấy thêm {len(dets)} phôi mà đo viền không thấy'
    return rs
