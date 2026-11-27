"""Gia lap xung do QD75D4 phat ra khi chay quy dao noi suy 4 truc (continuous path).

Dau vao la CHINH cac word bang tam ma PC gui xuong PLC (qd75_trajectory.stage_words) nen mo phong dung thu
that su toi duoc QD75, ke ca hoan vi truc (Axis1 = J2 ...) va cach tach 32 bit thap / cao:

    words -> decode_stage() -> doan (ident, toc do tong hop, dich 4 truc theo THU TU TRUC)
          -> emulate()      -> xung tich luy tung truc theo thoi gian (buoc 1 ms)
          -> to_joint()     -> xung theo thu tu khop -> Drive.to_rad() -> goc khop

Mo hinh (gan dung, KHONG phai bit-chinh-xac voi QD75):
  * Noi suy tuyen tinh 4 truc BAT BUOC toc do TRUC CHUAN (Pr.20 = 1): s = quang duong xung cua truc chuan,
    cac truc con lai di theo ti le (cung dich, cung luc) -> moi truc toi dich cung thoi diem.
  * Toc do muc tieu = toc do truc chuan cua doan dang chay (Da.8); doi toc theo gia toc a = Pr.8 truc chuan /
    thoi gian tang toc (Pr.25) - dang hinh thang, QD75 that dung S-curve (Pr.34) nen doi toc muot hon.
  * Giam toc ve 0 o cuoi quy dao theo cung gia toc.
  * Xung tung truc lam tron so nguyen; diem cuoi chinh xac bang dich cua doan cuoi.
"""
import struct
from dataclasses import dataclass

import numpy as np

STAGE_WORDS = 16


@dataclass
class Stage:
    ident: np.ndarray        # (n,)    positioning identifier
    speed: np.ndarray        # (n,)    toc do truc chuan (xung/s)
    addr: np.ndarray         # (n, 4)  dich tuyet doi, THEO THU TU TRUC QD75 (Axis 1..4)


@dataclass
class Emulation:
    t: np.ndarray            # (m,)    s
    p_axis: np.ndarray       # (m, 4)  xung tich luy theo truc QD75 (int)
    p_joint: np.ndarray      # (m, 4)  cung xung do theo thu tu khop
    s: np.ndarray            # (m,)    quang duong tong hop (xung)
    v: np.ndarray            # (m,)    toc do tong hop (xung/s)
    seg_no: np.ndarray       # (m,)    doan dang chay (1..n)


def _i32(lo, hi):
    return struct.unpack('<i', struct.pack('<HH', int(lo) & 0xFFFF, int(hi) & 0xFFFF))[0]


def decode_stage(words, n_seg):
    """Word bang tam (16 word / doan) -> Stage. Giai ma giong het PLC: speed = +4/+5, dich truc k = +6+2(k-1)."""
    w = np.asarray(words, dtype=np.int64).reshape(-1, STAGE_WORDS)[:n_seg]
    ident = w[:, 0] & 0xFFFF
    speed = np.array([_i32(r[4], r[5]) for r in w], dtype=np.int64)
    addr = np.array([[_i32(r[6 + 2 * k], r[7 + 2 * k]) for k in range(4)] for r in w], dtype=np.int64)
    return Stage(ident, speed, addr)


def emulate(stage, p0_axis, vref_lim, acc_s, dt=1e-3, t_max=3600.0, ref=0):
    """Chay QD75: xung tich luy theo thoi gian.

    p0_axis: xung ban dau 4 truc (Md.20 truoc khi start); vref_lim: Pr.8 truc chuan (xung/s); ref: truc chuan (0..3, theo truc QD75);
    acc_s: thoi gian tang toc 0 -> Pr.8 (s). Tra ve (t, p_axis, s, v, seg_no) o buoc dt.
    """
    pts = np.vstack([np.asarray(p0_axis, np.int64)[None], stage.addr]).astype(float)
    d = np.abs(np.diff(pts[:, ref]))                               # quang duong cua TRUC CHUAN
    S = np.concatenate([[0.0], np.cumsum(d)])
    if S[-1] <= 0:
        z = np.zeros(1)
        return np.zeros(1), pts[:1].astype(np.int64), z, z, np.ones(1, int)
    a = vref_lim / acc_s
    ts, ps, ss, vs, ks = [0.0], [pts[0]], [0.0], [0.0], [1]
    s = v = t = 0.0
    while s < S[-1] - 1e-9 and t < t_max:
        k = min(int(np.searchsorted(S, s, side='right')) - 1, len(d) - 1)
        v_tgt = min(float(stage.speed[k]), vref_lim)
        v_stop = np.sqrt(2.0 * a * max(S[-1] - s, 0.0))          # con kip giam ve 0 o cuoi quy dao
        v_tgt = min(v_tgt, v_stop)
        v = min(v + a * dt, v_tgt) if v < v_tgt else max(v - a * dt, v_tgt)
        v = max(v, min(a * dt, v_stop))                           # tranh ket o v = 0 truoc khi toi dich
        s = min(s + v * dt, S[-1])
        t += dt
        k = min(int(np.searchsorted(S, s, side='right')) - 1, len(d) - 1)
        u = (s - S[k]) / d[k] if d[k] > 0 else 1.0
        ts.append(t)
        ps.append(pts[k] + (pts[k + 1] - pts[k]) * u)
        ss.append(s)
        vs.append(v)
        ks.append(k + 1)
    p = np.rint(np.array(ps)).astype(np.int64)
    p[-1] = stage.addr[-1]                                       # diem cuoi dung tung xung
    return np.array(ts), p, np.array(ss), np.array(vs), np.array(ks)


def run(words, n_seg, drive, p0_joint=None, acc_ms=1000.0, dt=1e-3, ref_joint=None):
    """Doc bang tam, chay QD75 gia lap, tra ve Emulation (xung theo truc va theo khop)."""
    st = decode_stage(words, n_seg)
    perm = drive.axis_order                    # perm[k] = khop cua Axis k+1
    p0_joint = np.zeros(4, np.int64) if p0_joint is None else np.asarray(p0_joint, np.int64)
    p0_axis = p0_joint[perm]
    rj = drive.ref_joint if ref_joint is None else int(ref_joint)
    vref = float(drive.vlim_pps[rj])
    t, p_axis, s, v, k = emulate(st, p0_axis, vref, acc_ms / 1000.0, dt, ref=int(np.where(perm == rj)[0][0]))
    p_joint = np.empty_like(p_axis)
    p_joint[:, perm] = p_axis
    gear = np.asarray(drive.qd75_gear, float)          # dien tu gear QD75: xung ra = lenh * AP / (AL * AM)
    if not np.allclose(gear, 1.0):
        p_joint = np.rint(p_joint * gear).astype(np.int64)
        p_axis = p_joint[:, perm]
    return Emulation(t, p_axis, p_joint, s, v, k)


def to_joint_rad(emu, drive):
    """Xung theo khop -> goc khop thuc (rad), (m, 4)."""
    return drive.to_rad(emu.p_joint)
