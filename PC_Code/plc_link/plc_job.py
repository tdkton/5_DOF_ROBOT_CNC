"""Chay chuoi chuyen dong (PTP noi suy + duong thang + cho) qua PLC bang giao thuc lenh D320 (ladder PLC V2).

    python plc_job.py --slot 1 --hole 150,350 --hole=-200,340 --override 0.2   # CHAY THU voi PLC gia lap (mac dinh, an toan)
    python plc_job.py --slot 1 --hole 150,350 --override 0.1 --real      # PLC that (can ladder V2 da nap, robot o goc)

Moi chuyen dong: quy dao -> doan (truc chuan, Pr.20 = 1) -> kiem tra -> nap -> kiem vi tri dau -> chay -> doi xong ->
so xung cuoi voi ke hoach. Giao thuc: PC ghi [D320 ma lenh, D321 so thu tu], PLC chap nhan / tu choi co ly do
(D322 ack, D323 ket qua, D324 ly do). Mat heartbeat D330 thi PLC khong nhan lenh RUN moi.
"""
import argparse
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent                 # PC_Code/plc_link
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(REPO / "Shared"))              # qd75_defs.py
import qd75_defs as d                                   # noqa: E402
import qd75_trajectory as qt                            # noqa: E402
import run_confirm as rc                                # noqa: E402  (cau hoi 'yes' dung chung)


class Rejected(RuntimeError):
    def __init__(self, cmd, why):
        super().__init__(f"PLC tu choi lenh {cmd}: ly do {why} - {d.WHY.get(why, '?')}")
        self.why = why


class JobError(RuntimeError):
    pass


class Cancelled(RuntimeError):
    """Nguoi van hanh go STOP (Link.cancel duoc dat): ben goi phai gui STOP roi quyet dinh ve home."""


def _w32(x):
    return qt._dint_words(x)


FEED_PORT = 5599                                      # GUI "Nhan tu ptp_list" nghe cong UDP nay (127.0.0.1)


def udp_feed(port=FEED_PORT):
    """-> ham(status) gui xung hien tai sang GUI mo phong cung may. PLC chi cho 1 ket noi MC protocol, nen GUI khong
    tu doc PLC duoc khi ptp_list dang chay: ptp_list doc va chuyen tiep."""
    import json
    import socket
    sk = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def feed(st):
        try:
            sk.sendto(json.dumps(dict(pos=[int(x) for x in st["pos"]], state=int(st["state"]), seg=int(st["seg"]),
                                      err=[int(x) for x in st["err"]],
                                      sys=int(st["sys"]) if st.get("sys") is not None else None)).encode(),
                      ("127.0.0.1", port))                  # sys = D325: den GOC tren GUI khi tien trinh giu ket noi MC
        except OSError:
            pass
    return feed


class Link:
    """Giao thuc lenh PLC V2. `mc`: doi tuong co batchread_wordunits / batchwrite_wordunits (pymcprotocol.Type3E hoac MC gia lap)."""

    def __init__(self, mc, drive=None, sleep=time.sleep, now=time.monotonic, poll=0.05):
        self.mc, self.drive = mc, drive or qt.load_drive()
        self.sleep, self.now, self.poll = sleep, now, poll
        self.hb = 0
        self.feed = None            # ham(status) goi moi lan doc trang thai (vd. day xung sang GUI qua UDP)
        self.cancel = None          # threading.Event: duoc dat khi nguoi van hanh go STOP -> raise Cancelled o cac vong cho

    def check_cancel(self):
        if self.cancel is not None and self.cancel.is_set():
            raise Cancelled("nguoi van hanh go STOP")

    # ---- co ban ----
    def rd(self, dev, n=1):
        return self.mc.batchread_wordunits(headdevice=f"D{dev}", readsize=n)

    def wr(self, dev, vals):
        self.mc.batchwrite_wordunits(headdevice=f"D{dev}", values=[int(v) for v in vals])

    def beat(self):
        self.hb = self.hb % 30000 + 1
        self.wr(d.D_HB, [self.hb])

    def wait(self, s):
        """Cho s giay, van giu heartbeat."""
        t_end = self.now() + s
        while self.now() < t_end:
            self.check_cancel()
            self.beat()
            self.sleep(min(self.poll, max(t_end - self.now(), 0.001)))

    def start(self):
        self.beat()
        self.sleep(0.1)
        self.beat()

    # ---- lenh ----
    def command(self, code, name="", timeout=2.0):
        ack = self.rd(d.D_ACK)[0]
        seq = ack % 30000 + 1
        self.wr(d.D_CMD, [code, seq])
        t_end = self.now() + timeout
        while self.now() < t_end:
            self.beat()
            if self.rd(d.D_ACK)[0] == seq:
                res, why = self.rd(d.D_RES, 2)
                if res != d.RES_OK:
                    raise Rejected(name or code, why)
                return
            self.sleep(self.poll)
        raise TimeoutError(f"PLC khong ack lenh {name or code} (D322 != {seq}): ladder V2 da nap va dang RUN chua?")

    def status(self):
        w = self.rd(d.D_STATUS[1:], 18)
        pos_axis = np.array([qt._words_dint(w[10 + 2 * i], w[11 + 2 * i]) for i in range(4)])
        st = dict(state=w[0], seg=w[1], err=list(w[2:6]), pos_axis=pos_axis,
                  pos=pos_axis[self.drive.axis - 1], sys=self.rd(d.D_SYS)[0])
        if self.feed is not None:
            self.feed(st)
        return st

    def stop(self):
        self.command(d.CMD["STOP"], "STOP")

    def reset(self):
        self.command(d.CMD["RESET"], "RESET")

    def set_expected(self, p_axis, tol):
        self.wr(d.D_POSEXP, sum((_w32(x) for x in p_axis), []) + _w32(tol))

    def confirm_home(self, p_axis, tol=50):
        """Robot dang o p_axis (xung, theo truc QD75) +- tol -> PLC dat M104 (da xac nhan goc)."""
        self.set_expected(p_axis, tol)
        self.command(d.CMD["CONFIRM"], "CONFIRM")

    # ---- mot chuyen dong ----
    def load(self, segs, p_start_joint, tol=50, t_run_s=0.0):
        words = qt.stage_words(segs, self.drive)
        for k in range(0, len(words), qt.MC_MAX_WORDS):
            self.wr(d.D_STAGE + k, words[k:k + qt.MC_MAX_WORDS])
        self.wr(int(d.D_COUNT[1:]), [len(segs)])
        self.wr(d.D_REFAX, [qt.ref_axis(segs, self.drive)])
        self.wr(d.D_TMO, [int(np.ceil(t_run_s * 10)) if t_run_s else 0])
        self.set_expected(np.asarray(p_start_joint)[self.drive.axis_order], tol)
        self.command(d.CMD["LOAD"], "LOAD")
        t_end = self.now() + 5.0 + len(segs) * 0.02
        while self.now() < t_end:
            self.check_cancel()
            self.beat()
            st = self.rd(d.D_STATUS[1:])[0]
            if st == 1:
                return
            if st == 9:
                raise JobError(f"PLC bao loi khi nap: {self.status()}")
            self.sleep(self.poll)
        raise TimeoutError("nap quy dao qua thoi gian (D210 != 1)")

    def run_move(self, tr, tol=50, margin=1.3, log=print):
        """Quy dao `tr` (Trajectory, cac khop) -> chay xong, tra ve dict ket qua."""
        drive = self.drive
        segs = qt.segment(tr, drive)
        p_start = drive.to_pulse(tr.q[0])
        msg, _, _ = qt.check_segments(segs, drive, p_start)
        if msg:
            raise JobError("Khong gui vi: " + " | ".join(msg))
        t_exp = sum(s.dt for s in segs)
        self.load(segs, p_start, tol, t_run_s=t_exp * margin + 3.0)
        self.beat()
        self.sleep(0.1)
        self.check_cancel()
        self.command(d.CMD["RUN"], "RUN")
        t0 = self.now()
        t_end = t0 + t_exp * margin + 5.0
        while self.now() < t_end:
            self.check_cancel()
            self.beat()
            st = self.status()
            if st["state"] == 3:
                break
            if st["state"] in (9, 0):
                raise JobError(f"PLC dung giua chung (D210 = {st['state']}), ma loi truc {st['err']}, sys {st['sys']}")
            self.sleep(self.poll)
        else:
            self.stop()
            raise TimeoutError("het thoi gian cho quy dao chay xong - da gui STOP")
        end = qt.np.asarray(segs[-1].addr)
        err = np.abs(st["pos"] - end)
        if err.max() > 2:
            raise JobError(f"Xung cuoi lech ke hoach: PLC {st['pos']} / ke hoach {end} (xung)")
        return dict(T=self.now() - t0, T_plan=tr.T, segs=len(segs), ref=qt.ref_axis(segs, drive), pos=st["pos"], err=err)

    # ---- sau STOP: cho dung han, ve home ----
    def settle(self, quiet=0.6, timeout=15.0):
        """Cho 4 truc dung han (xung khong doi quiet giay). -> xung theo khop. Giu heartbeat. Khong kiem cancel."""
        t_end, last, t_last = self.now() + timeout, None, self.now()
        while self.now() < t_end:
            self.beat()
            pos = self.status()["pos"]
            if last is not None and np.array_equal(pos, last):
                if self.now() - t_last >= quiet:
                    return pos
            else:
                last, t_last = pos.copy(), self.now()
            self.sleep(self.poll)
        raise TimeoutError("4 truc khong dung han sau STOP (xung van doi)")

    def go_home(self, planner, tol=50, log=print):
        """Sau STOP: doc vi tri that (Md.20), lap PTP tu do ve 0 (override cua planner), chay. Co the bi go STOP lan nua
        (raise Cancelled). -> True neu da ve home, False neu da o home san."""
        pos = self.settle()
        log(f"  Vi tri sau STOP (xung, theo khop J1..J4): {[int(x) for x in pos]}, "
            f"(do) {[round(float(x), 2) for x in np.degrees(self.drive.to_rad(pos))]}")
        if np.abs(pos).max() <= tol:
            log("  Da o home (trong dung sai), khong can chay ve.")
            return False
        m = planner.ptp_q(self.drive.to_rad(pos), np.zeros(4), "Ve home sau STOP", vibration=False)
        if m.problems:
            raise JobError("Khong lap duoc duong ve home an toan: " + " | ".join(m.problems))
        self.reset()
        r = self.run_move(m.tr, log=log)
        log(f"  Ve home xong: {r['T']:.1f} s, lech xung cuoi {r['err'].max():.0f}")
        return True


def run_moves(link, moves, p0_joint, confirm_home=False, log=print):
    """Chay danh sach Move (planner.Move). Tra ve (so chuyen dong, tong thoi gian PLC).

    confirm_home=False (mac dinh): KHONG tu xac nhan goc. Khong co OPR thi Md.20 = 0 sau khi cap dien o bat ky dau,
    nen PLC se "dong y" robot o goc du no o cho khac. Chi nguoi van hanh moi xac nhan (--confirm-home); neu khong PLC
    phai o trang thai SAN SANG (D325 = 3, M104) tu truoc, khong thi dung."""
    link.start()
    link.reset()
    if confirm_home:
        link.confirm_home(np.asarray(p0_joint)[link.drive.axis_order])
    elif link.rd(d.D_SYS)[0] != 3:
        raise JobError(f"PLC chua SAN SANG (D325 = {link.rd(d.D_SYS)[0]}: {d.SYS.get(link.rd(d.D_SYS)[0], '?')}): "
                       "dua robot ve goc roi chay lai voi --confirm-home (nguoi van hanh xac nhan robot dang o goc)")
    total, n = 0.0, 0
    for m in moves:
        if m.tr is None:
            log(f"  {m.name:38s} cho {m.wait:.2f} s")
            link.wait(m.wait)
            total += m.wait
            continue
        r = link.run_move(m.tr, log=log)
        n += 1
        total += r["T"]
        log(f"  {m.name:38s} {r['segs']:4d} doan, truc chuan = Axis{r['ref']}, {r['T']:6.2f} s (ke hoach {r['T_plan']:.2f}), "
            f"lech xung cuoi {r['err'].max():.0f}")
    return n, total


def main():
    ap = argparse.ArgumentParser(description="Chay chu ky khoan / chuyen dong qua PLC V2")
    ap.add_argument("--hole", action="append", default=[], metavar="X,Y", help="lo khoan x,y (mm, he the gioi); lap lai cho nhieu lo, vd --hole 150,350 --hole=-200,340")
    ap.add_argument("--demo", choices=["ptp", "line"], help="quy dao mau thay cho --holes")
    ap.add_argument("--ztop", type=float, default=50.0, help="mat phoi = cao do DAU MUI (mm); planner cong protrusion_mm cua mui --slot")
    ap.add_argument("--slot", type=int, choices=[1, 2, 3, 4],
                    help="ga cua mui dang gan G1..G4 (BAT BUOC khi --hole): lay chieu dai mui nho ra khoi mat kep tu drill_materials.yaml")
    ap.add_argument("--depth", type=float, default=8.0)
    ap.add_argument("--override", type=float, default=0.2)
    ap.add_argument("--real", action="store_true", help="noi PLC THAT (mac dinh: PLC gia lap)")
    ap.add_argument("--confirm-home", action="store_true",
                    help="NGUOI VAN HANH xac nhan robot dang o goc (xung = 0); PLC that se hoi lai bang tay")
    a = ap.parse_args()

    from robot import config as robot_config
    from robot.kinematics import Robot
    from robot import planner as pl
    cfg = robot_config.load()
    robot = Robot(cfg.params)
    drive = qt.load_drive()
    if a.demo:
        tr = qt.demo_trajectory(a.demo, a.override)
        moves, q0 = [pl.Move(f"demo {a.demo}", "demo", tr)], tr.q[0]
    else:
        if a.slot is None:
            sys.exit("Khoan can --slot 1..4 (ga cua mui dang gan) de cong chieu dai mui nho ra (drill_materials.yaml); khong chay.")
        from robot import vision_tool as vt
        bit = vt.tool_bit(a.slot - 1)
        z_eef = a.ztop + bit.protrusion_mm                            # planner dieu khien EEF = mat kep ER11
        print(f"Mui G{a.slot}: {bit.diameter_mm:g} mm, nho {bit.protrusion_mm:g} mm -> z EEF tren mat phoi = {z_eef:g}")
        planner = pl.Planner(cfg, robot, override=a.override)
        moves, q = [], np.zeros(4)
        for i, h in enumerate(a.hole or ["150,350"], 1):
            x, y = (float(t) for t in h.split(","))
            m, q = planner.hole(q, x, y, z_eef, a.depth, i)
            moves += m
        moves.append(planner.ptp_q(q, np.zeros(4), "V. PTP ve home", vibration=False))
        q0 = np.zeros(4)
        bad = [(m.name, m.problems) for m in moves if m.problems]
        if bad:
            sys.exit(f"Ke hoach co loi duong di, khong chay: {bad}")
    p0 = drive.to_pulse(q0)
    print(f"{len(moves)} chuyen dong, override {a.override:g}, {'PLC THAT' if a.real else 'PLC GIA LAP'}")
    if a.real:
        from plc_comm import QPlc
        with QPlc() as plc:
            link = Link(plc.plc, drive)
            ok = a.confirm_home                         # chi quyet dinh co gui CONFIRM; cau hoi 'yes' LUON co khi --real
            if not rc.ask_yes(f"Chay THAT {len(moves)} chuyen dong. " + (
                    "Se gui CONFIRM: robot DANG O GOC (cac khop ve vi tri 0, mui khoan o tren phoi)?" if ok else
                    "Khong --confirm-home: PLC phai SAN SANG (D325 = 3) tu truoc. Tay canh nut dung khan?")):
                sys.exit("Khong xac nhan - dung.")
            n, T = run_moves(link, moves, p0, confirm_home=ok)
    else:
        sys.path.insert(0, str(REPO / "PLC_Simulation"))              # PLC gia lap (chi dung o che do thu)
        from fake_plc import FakeLink
        fl = FakeLink(drive)
        fl.set_pos(p0[drive.axis_order])
        link = Link(fl.mc, drive, sleep=fl.sleep, now=lambda: fl.t)
        n, T = run_moves(link, moves, p0, confirm_home=True)          # PLC gia lap: dat san robot o goc
    print(f"Xong: {n} lan nap / chay, {T:.1f} s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
