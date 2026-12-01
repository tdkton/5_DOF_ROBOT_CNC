"""Trao doi "quy dao xem truoc" giua ptp_list.py (CLI) va GUI (tab XEM TRUOC) qua MOT FILE TAM.

ptp_list.py ghi file nay NGAY TRUOC khi hoi XAC NHAN o CLI; GUI chi DOC. Khong dung mang, khong nhan lenh ngc lai: viec
cho chay hay khong van chi do nguoi van hanh go o CLI. File nam o thu muc tam he dieu hanh (ngoai repo).
Noi dung: t (s), q (rad, thu tu KHOP, nx4), pulses (xung, thu tu khop), tip (mm, he THE GIOI, nx3), meta (json).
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


def write(sim, tips, meta, path=PATH):
    """sim: ket qua ptp_list.simulate; tips: (n,3) mui dao the gioi. Ghi nguyen tu (ghi ten tam roi doi ten). -> meta da them id."""
    meta = dict(meta)
    meta.setdefault("id", time.strftime("%H%M%S") + "-" + uuid.uuid4().hex[:4])
    meta.setdefault("created", time.time())
    meta["n_samples"] = int(len(sim["t"]))
    path = Path(path)
    tmp = path.with_name(path.stem + ".tmp.npz")
    np.savez(tmp, t=np.asarray(sim["t"], float), q=np.asarray(sim["q"], float),
             pulses=np.asarray(sim["pulses"], np.int64), tip=np.asarray(tips, float),
             meta=json.dumps(meta, ensure_ascii=False))
    os.replace(tmp, path)
    return meta


def read(path=PATH):
    """-> dict(t, q, pulses, tip, meta). Nem ngoai le neu file chua co / dang ghi do."""
    with np.load(Path(path), allow_pickle=False) as d:
        return dict(t=d["t"], q=d["q"], pulses=d["pulses"], tip=d["tip"], meta=json.loads(str(d["meta"])))


def mtime_ns(path=PATH):
    try:
        return Path(path).stat().st_mtime_ns
    except OSError:
        return None
