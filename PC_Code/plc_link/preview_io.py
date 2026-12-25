"""Trao doi "quy dao xem truoc" giua ptp_list.py (CLI) va GUI (tab XEM TRUOC) qua MOT FILE TAM.

ptp_list.py ghi file nay NGAY TRUOC khi hoi yes o CLI; GUI chi DOC. Khong dung mang, khong nhan lenh ngc lai: viec
cho chay hay khong van chi do nguoi van hanh go o CLI. File nam o thu muc tam he dieu hanh (ngoai repo).
Noi dung: t (s), q (rad, thu tu KHOP, nx4), pulses (xung, thu tu khop), tip (mm, he THE GIOI, nx3), meta (json).
Tuy chon (GD2 2026-12-24): ph_tip (mx3, mm the gioi) + ph (m, khoa giai doan robot/path_phase.PHASES) = duong di KE HOACH
theo tung giai doan (khong theo thoi gian PLC gia lap) de GUI to mau; file cu khong co thi GUI ve 1 mau.
Thoi gian la cua PLC GIA LAP (hinh hoc dang tin < 1 mm, thoi gian co the lech vai chuc %).
"""
import json
import os
import tempfile
import time
import uuid
from pathlib import Path

import numpy as np

PATH = Path(tempfile.gettempdir()) / "thuanman_robotcnc_preview.npz"


def write(sim, tips, meta, path=PATH, phases=None):
    """sim: ket qua ptp_list.simulate; tips: (n,3) mui dao the gioi. Ghi nguyen tu (ghi ten tam roi doi ten). -> meta da them id."""
    meta = dict(meta)
    meta.setdefault("id", time.strftime("%H%M%S") + "-" + uuid.uuid4().hex[:4])
    meta.setdefault("created", time.time())
    meta["n_samples"] = int(len(sim["t"]))
    path = Path(path)
    tmp = path.with_name(path.stem + ".tmp.npz")
    extra = {}
    if phases is not None and len(phases[0]) >= 2:                # (ph_tip (m,3), ph (m,))
        extra = dict(ph_tip=np.asarray(phases[0], float), ph=np.asarray([str(p) for p in phases[1]], dtype='<U12'))
    np.savez(tmp, t=np.asarray(sim["t"], float), q=np.asarray(sim["q"], float),
             pulses=np.asarray(sim["pulses"], np.int64), tip=np.asarray(tips, float),
             meta=json.dumps(meta, ensure_ascii=False), **extra)
    for k in range(40):                                     # Windows: GUI dang doc / quet virus giu file -> thu lai toi ~2 s
        try:
            os.replace(tmp, path)
            break
        except PermissionError:
            if k == 39:
                raise
            time.sleep(0.05)
    return meta


def read(path=PATH):
    """-> dict(t, q, pulses, tip, meta). Nem ngoai le neu file chua co / dang ghi do."""
    with np.load(Path(path), allow_pickle=False) as d:
        out = dict(t=d["t"], q=d["q"], pulses=d["pulses"], tip=d["tip"], meta=json.loads(str(d["meta"])))
        if "ph_tip" in d.files and "ph" in d.files:
            out["ph_tip"], out["ph"] = d["ph_tip"], [str(x) for x in d["ph"]]
        return out


def plan_phases(planner, moves, every=5):
    """Duong di ke hoach cua mui (mm the gioi) + khoa giai doan moi diem, tu danh sach planner.Move. -> (pts, ph)."""
    from robot import path_phase
    pts, ph = [], []
    for m in moves:
        if m.tr is None:
            key = 'dwell'
            if pts:
                pts.append(pts[-1])
                ph.append(key)
            continue
        key = getattr(m, 'phase', None) or path_phase.classify(m.name, m.kind)
        q = m.tr.q
        idx = list(range(0, len(q), every)) + [len(q) - 1]
        for p in planner.tip_path(q[idx]):
            pts.append(p)
            ph.append(key)
    return np.asarray(pts, float).reshape(-1, 3), ph


def mtime_ns(path=PATH):
    try:
        return Path(path).stat().st_mtime_ns
    except OSError:
        return None
