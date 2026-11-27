"""
Chia quy dao (lap tren PC) thanh doan QD75D4 va kiem tra truoc khi gui. Gui xuong PLC V2 (giao thuc D320: LOAD / RUN /
STOP) do plc_job.py lam. Toc do trong bang tam la toc do TRUC CHUAN (Pr.20 = 1), khong phai toc do tong hop.

Luong du lieu:
    robot/trajectory.py (PC)  -> q(t) 4 khop, da gioi han v / a / jerk tung khop
    segment()                 -> chia thanh N doan dt (mac dinh 50 ms), doi ra xung, chon truc chuan
    check_segments()          -> kiem tra Pr.8 tung truc, chuyen toc giua 2 doan
    stage_words()             -> bang tam D1000 + 16k (ghi theo thu tu truc QD75)
    plc_job.py                -> LOAD (nap) / RUN / STOP qua D320; PLC chep vao positioning data No.1..N

Chay thu KHONG can PLC (chi in bang doan va kiem tra):
    python qd75_trajectory.py --demo ptp
    python qd75_trajectory.py --demo line
Chay that: python plc_job.py --demo ptp --real   (xem plc_job.py)
"""

import argparse
import functools
import struct
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

PC = Path(__file__).resolve().parents[1]               # PC_Code
REPO = PC.parent
sys.path.insert(0, str(PC))
sys.path.insert(0, str(REPO / "Shared"))              # qd75_defs.py
from robot import config as robot_config            # noqa: E402
from robot import drive as robot_drive              # noqa: E402
from robot import trajectory as tj                  # noqa: E402
from robot.kinematics import Robot                  # noqa: E402

# ------------------------------------------------------------ thiet bi PLC ----
# Mot nguon duy nhat: Shared/qd75_defs.py (I/O 0A0, thiet bi D / M, ma identifier).
import qd75_defs as defs                           # noqa: E402
from qd75_defs import (D_STAGE, STAGE_WORDS, D_COUNT, D_STATUS,   # noqa: E402
                       MAX_SEG, ACC_NO, DEC_NO, CTRL_ABS4, PAT_END, PAT_PATH)

MC_MAX_WORDS = 960      # MC protocol 3E: toi da 960 word / lenh ghi
STATE = {0: "rong", 1: "da nap", 2: "dang chay", 3: "xong", 9: "LOI"}
ACC1_MS = 1000          # Pr.25 / Pr.28: thoi gian tang / giam toc No.1 (0 -> Pr.8 truc 1), dat trong GX Works2


def identifier(last):
    return defs.identifier(CTRL_ABS4, PAT_END if last else PAT_PATH, ACC_NO, DEC_NO)


# --------------------------------------------------------------- quy doi ----
# Quy doi goc <-> xung, thu tu truc QD75, dien tu gear: PC_Code/robot/drive.py
# (MOI MANG THEO THU TU KHOP; chi khi ghi / doc PLC moi doi sang thu tu truc GX Works2 qua drive.qd75_axis).
Drive = robot_drive.Drive


def load_drive(path=PC / "config.ini"):
    return robot_drive.load(path)


@functools.lru_cache(maxsize=1)
def _default_drive():
    return load_drive()


@dataclass
class Segment:
    ident: int
    speed: int               # pulse/s cua TRUC CHUAN (Pr.20 = 1): QD75 tu tinh toc do 3 truc con lai
    addr: np.ndarray         # (4,) xung tuyet doi, THEO THU TU KHOP
    dt: float
    ref: int = 0             # truc chuan = chi so KHOP (0..3); Axis chuan cua QD75 = ref_axis(segs, drive)


MIN_REF_PULSE = 3            # moi doan phai dich truc chuan it nhat chung nay (chia cho 0 / lam tron toc do)


def ref_axis(segs, drive):
    """Truc QD75 (1..4) cua khop chuan: bang tam doan, Cd.3 va start deu thuc hien tren truc nay."""
    return int(np.where(drive.axis_order == segs[0].ref)[0][0]) + 1


def _segments(tk, pk, ref):
    """Doan theo truc chuan `ref`: gop mau lien tiep cho den khi truc chuan dich >= MIN_REF_PULSE."""
    segs, starts, t_prev, prev = [], [], tk[0], pk[0]
    for i in range(1, len(tk)):
        d = pk[i] - prev
        last = i == len(tk) - 1
        if abs(d[ref]) < MIN_REF_PULSE:
            if not last or not np.any(d):
                continue
            if not segs:
                return None                                    # ca chuyen dong khong dich truc chuan
            s = segs[-1]                                       # mau cuoi qua ngan: keo dai doan truoc toi diem cuoi
            s.addr, s.dt = pk[i], s.dt + (tk[i] - t_prev)
            s.speed = max(1, int(round(abs(pk[i][ref] - starts[-1][ref]) / s.dt)))
            return segs
        dti = tk[i] - t_prev
        segs.append(Segment(0, max(1, int(round(abs(d[ref]) / dti))), pk[i], dti, ref))
        starts.append(prev)
        t_prev, prev = tk[i], pk[i]
    return segs or None


def segment(tr, drive, ref=None):
    """Quy dao -> danh sach doan QD75 (moi doan: dich tuyet doi 4 truc + toc do TRUC CHUAN).

    QD75D4 BAT BUOC chi dinh toc do truc chuan (Pr.20 = 1) khi noi suy tuyen tinh 4 truc (toc do tong hop -> loi 523).
    Truc chuan = khop di nhieu nhat trong chuyen dong (hoac `ref` neu ep). Doan nao truc chuan dich < MIN_REF_PULSE
    thi gop; khong truc nao dung duoc thi tang dt."""
    dt0 = max(drive.dt, tr.T / MAX_SEG)
    for mult in (1, 1.5, 2, 3, 5):
        dt = dt0 * mult
        tk = np.append(np.arange(0, tr.T, dt), tr.T)
        if tk[-1] - tk[-2] < 1e-6:
            tk = tk[:-1]
        qk = np.array([np.interp(tk, tr.t, tr.q[:, i]) for i in range(tr.q.shape[1])]).T
        pk = drive.to_pulse(qk)
        travel = np.abs(np.diff(pk, axis=0)).sum(axis=0)
        for r in ([ref] if ref is not None else [int(x) for x in np.argsort(-travel)]):
            segs = _segments(tk, pk, r)
            if segs:
                for k, s in enumerate(segs):
                    s.ident = identifier(k == len(segs) - 1)
                return segs
    raise ValueError("Khong chon duoc truc chuan: chuyen dong qua ngan / khong truc nao dich du xung")


def check_segments(segs, drive, p_start, v_max_rad=None):
    """Kiem tra: so doan, toc do tung khop <= Pr.8 va <= v_max khop (+10 %), toc do truc chuan <= Pr.8 truc do,
    buoc doi toc giua 2 doan chuyen kip trong 1 doan, dien tu gear QD75 = 1.
    v_max_rad: v_max tung khop (rad/s); None -> doc config.ini [motion_limits]."""
    msg = []
    if not drive.gear_ok:
        msg.append(f"Dien tu gear QD75 != 1 (Pr.2/(Pr.3*Pr.4) = {np.round(drive.qd75_gear, 3)}) - "
                   "dat Pr.3 = Pr.2 trong GX Works2 roi sua qd75_al trong config.ini")
    if len(segs) > MAX_SEG:
        msg.append(f"QUA {MAX_SEG} doan ({len(segs)}) - tang segment_dt_s hoac chia quy dao")
    prev = np.asarray(p_start)
    v_axis = np.zeros(4)
    for s in segs:
        v_axis = np.maximum(v_axis, np.abs(s.addr - prev) / s.dt)
        prev = s.addr
    over = v_axis > drive.vlim_pps
    if over.any():
        msg.append(f"Toc do vuot Pr.8: {np.round(v_axis[over])} pps (khop {np.where(over)[0] + 1}) "
                   "(truc doi tac co the chay nhanh hon toc do truc chuan - Pr.20 = 1)")
    if v_max_rad is None:
        v_max_rad = tj.load_limits().v
    v_lim = 1.1 * np.abs(np.asarray(v_max_rad) * drive.pulses_per_rad())
    over = v_axis > v_lim
    if over.any():
        msg.append(f"Toc do vuot v_max khop (+10 %): {np.round(v_axis[over])} > {np.round(v_lim[over])} pps "
                   f"(khop {np.where(over)[0] + 1}) - co the nhay nhanh IK / quan goc")
    ref = segs[0].ref
    vref = drive.vlim_pps[ref]
    sp = np.array([0] + [s.speed for s in segs] + [0])
    if sp.max() > vref:
        msg.append(f"Toc do truc chuan {sp.max()} pps > Pr.8 truc chuan (khop {ref + 1}, {vref:.0f}) "
                   "- QD75 se cat toc do")
    dv = np.abs(np.diff(sp)).max()
    # QD75 doi toc giua 2 doan theo Acc No.1 (tinh tu 0 -> Pr.8 truc chuan): thoi gian chuyen = dv / Vlim * ACC1
    t_tr = dv / vref * ACC1_MS / 1000
    if t_tr > drive.dt:
        msg.append(f"Buoc doi toc {dv} pps can {t_tr * 1000:.0f} ms > 1 doan - giam ACC1_MS (Pr.25/Pr.28)")
    return msg, v_axis, t_tr


# ---------------------------------------------------------- doc / ghi PLC ----
def _dint_words(x):
    return list(struct.unpack("<hh", struct.pack("<i", int(x))))


def _words_dint(lo, hi):
    return struct.unpack("<i", struct.pack("<HH", lo & 0xFFFF, hi & 0xFFFF))[0]


def stage_words(segs, drive=None):
    """Doan -> word bang tam. Dich ghi THEO THU TU TRUC QD75 (Axis 1..4), khong theo thu tu khop."""
    drive = drive or _default_drive()
    perm = drive.axis_order                     # perm[k] = khop cua Axis k+1
    out = []
    for s in segs:
        w = [s.ident, 0, 0, 0] + _dint_words(s.speed)
        for a in np.asarray(s.addr)[perm]:
            w += _dint_words(a)
        out += w + [0] * (STAGE_WORDS - len(w))
    return out


def read_status(plc, drive=None):
    """D210..D227 -> trang thai; vi tri tra ve THEO THU TU KHOP (D220.. la Axis 1..4)."""
    drive = drive or _default_drive()
    w = plc.plc.batchread_wordunits(headdevice=D_STATUS, readsize=18)
    pos_axis = np.array([_words_dint(w[10 + 2 * i], w[11 + 2 * i]) for i in range(4)])
    err_axis = list(w[2:6])
    return dict(state=w[0], no=w[1], err=[err_axis[a - 1] for a in drive.axis],
                pos=pos_axis[drive.axis - 1])



# ------------------------------------------------------------------- demo ----
def demo_trajectory(name, override):
    cfg = robot_config.load()
    robot = Robot(cfg.params)
    lim = tj.load_limits().scaled(override)
    q_home = np.zeros(4)
    if name == "ptp":
        return tj.ptp(q_home, np.radians([60, -30, 45, -30]), lim)     # q2 < 0: tay tren nghieng ve truoc (khong vuon ra sau)
    if name == "line":                           # duong thang 120 mm, dung cu chi xuong
        q0 = q_home
        ik = tj.ik_solver(cfg, robot, q0)
        p0, p1 = np.array([-60.0, 350, 150]), np.array([60.0, 350, 150])
        pitch = np.radians(-90)
        q_a = ik(p0, pitch)                      # tiep can diem dau bang PTP roi chay thang
        app = tj.ptp(q0, q_a, lim)
        cut = tj.cartesian(tj.line_path(p0, p1, pitch), lim, ik)
        return tj.Trajectory(np.concatenate([app.t, app.T + cut.t[1:]]),
                             *(np.vstack([x, y[1:]]) for x, y in
                               ((app.q, cut.q), (app.qd, cut.qd), (app.qdd, cut.qdd), (app.qddd, cut.qddd))))
    raise ValueError(name)


def main():
    ap = argparse.ArgumentParser(description="Quy dao S-curve -> QD75D4")
    ap.add_argument("--demo", choices=["ptp", "line"], default="ptp")
    ap.add_argument("--override", type=float, default=1.0, help="ti le toc do 0..1 (0.2 khi chay thu)")
    a = ap.parse_args()

    drive = load_drive()
    tr = demo_trajectory(a.demo, a.override)
    lim = tj.load_limits().scaled(a.override)
    c = tj.check(tr, lim)
    print(f"Quy dao '{a.demo}': T = {tr.T:.2f} s, he so k = {c['k']:.3f} (<= 1 dat)")
    for n in ("v", "a", "j"):
        print(f"  ti le dung gioi han {n}: " + "  ".join(f"J{i + 1} {x:4.2f}" for i, x in enumerate(c[n])))
    segs = segment(tr, drive)
    p_start = drive.to_pulse(tr.q[0])
    msg, v_axis, t_tr = check_segments(segs, drive, p_start)
    print(f"{len(segs)} doan QD75, dt = {max(drive.dt, tr.T / MAX_SEG) * 1000:.0f} ms; "
          f"toc do truc lon nhat {np.round(v_axis)} pps")
    print(f"Chuyen toc giua 2 doan lau nhat {t_tr * 1000:.0f} ms (Pr.25 = Pr.28 = {ACC1_MS} ms, S-curve Pr.34 = 1)")
    for s in segs[:3] + [None] + segs[-2:]:
        print("   ..." if s is None else f"   id {s.ident:04X}  v {s.speed:>7} pps  addr {s.addr}")
    for m in msg:
        print("CANH BAO:", m)
    print("(chi kiem tra; chay that: python plc_job.py --demo ptp --real)")


if __name__ == "__main__":
    main()
