"""Kiem 3 nut cung START / STOP / RESET (QD75D4 DOG) tren PLC GIA, ban ST. Khong mo mang, khong --real.

    python tools\\test_buttons.py
"""
import sys
import threading
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import retract as rt                                         # noqa: E402  (them cac duong dan)
import plc_job as pj                                         # noqa: E402
import qd75_trajectory as qt                                 # noqa: E402
import robot_reset as rr                                     # noqa: E402
import tool_cycle_run as tcr                                 # noqa: E402
from fake_plc import FakeLink                                # noqa: E402
from robot import planner as pl                              # noqa: E402
from spindle_link import Spindle, SpindleRejected               # noqa: E402

d, RES, DRIVE = tcr.d, [], qt.load_drive()


def check(name, ok, detail=""):
    RES.append(bool(ok))
    print(("DAT  " if ok else "LOI  ") + name + (f": {detail}" if str(detail) else ""))


def new(bench=True, home=True):
    fl = FakeLink(DRIVE, variant="st", bench_inputs=bench)
    link = pj.Link(fl.mc, DRIVE, sleep=fl.sleep, now=lambda: fl.t)
    link.start()
    fl.sleep(1.0)
    if home:
        link.start()
        link.reset()
        link.confirm_home(np.zeros(4))
    return fl, link


def M(fl, n):
    return bool(fl.plc.bit.get(f"M{n}", False))


def W(fl, n):
    return fl.dev_w(f"D{n}")


def tap(fl, key, s=0.1):
    fl.press(key)
    fl.sleep(s)
    fl.press(key, False)
    fl.sleep(0.05)


def demo(k=0.5):
    tr = qt.demo_trajectory("ptp", k)
    return tr


def at(fl, t0, fn):
    """Goi fn mot lan khi dong ho gia qua t0 (gan vao sleep cua link)."""
    old, done = fl.tick, []

    def tick(ms):
        old(ms)
        if not done and fl.t >= t0:
            done.append(1)
            fn()
    fl.tick = tick


def why(fn):
    try:
        fn()
        return 0
    except pj.Rejected as e:
        return e.why
    except SpindleRejected as e:
        return e.why


def start_tests():
    fl, link = new(bench=False, home=False)
    check("Bat nguon: M110 / M111 / M116 = 0, M100 = 0, co chot E-stop / cua", not (M(fl, 110) or M(fl, 111) or M(fl, 116) or M(fl, 100)) and M(fl, 120) and M(fl, 121))
    tap(fl, "START")
    fl.sleep(0.2)
    check("START: M110 / M111 / M116 = 1, M100 = 1, het chot, D325 = 1 (chua goc), robot khong BUSY",
          M(fl, 110) and M(fl, 111) and M(fl, 116) and M(fl, 100) and not M(fl, 139) and W(fl, 325) == 1 and not M(fl, 216))
    fl = FakeLink(DRIVE, variant="st", bench_inputs=False)
    fl.press("START"); fl.press("RESET")
    fl.sleep(5)
    check("START / RESET ket san tu luc bat nguon: khong tac dung", not M(fl, 110) and W(fl, d.D_BTNHOME) == 0)
    fl, link = new()
    fl.plc.bit["M126"] = True
    fl.sleep(0.05); tap(fl, "START")
    check("START khong xoa loi truc M126", M(fl, 126))
    fl, link = new()
    tr = demo()
    at(fl, fl.t + 2.0, lambda: fl.press("START"))
    r = link.run_move(tr)
    check("START luc dang chay: quy dao chay het binh thuong", r["err"].max() <= 2)
    fl, link = new(bench=False, home=False)
    fl.press("STOP")
    fl.sleep(1); tap(fl, "START")
    check("START khi STOP dang nhan / dut day: bi bo qua", not M(fl, 110) and M(fl, 323))


def stop_tests():
    keep = lambda fl: M(fl, 104) and M(fl, 110) and fl.plc.bit.get(d.sp_sig()["servo_on"])      # noqa: E731
    # dang chay
    fl, link = new()
    at(fl, fl.t + 2.0, lambda: fl.press("STOP"))
    err = ""
    try:
        link.run_move(demo())
    except pj.JobError as e:
        err = str(e)
    fl.press("STOP", False)
    fl.sleep(1.5)
    p = fl.qd.pos.copy(); fl.sleep(1)
    check("STOP luc dang chay: PC bao JobError, truc dung, giu goc + servo spindle", err and np.array_equal(p, fl.qd.pos) and not M(fl, 216) and keep(fl), err[:60])
    check("Nha STOP: van chot, LOAD bi tu choi 15", M(fl, 323) and why(lambda: link.command(d.CMD["LOAD"])) == 15)
    s = rr.read_state(link.mc)
    check("motion_block bao nut STOP", any("nut STOP" in b for b in rr.motion_block(s)))
    # giua hai chuyen dong: nhan nhanh roi nha, ca START
    fl, link = new()
    tap(fl, "STOP"); fl.sleep(0.6); link.wait(0.3); tap(fl, "START"); link.wait(0.1)
    check("STOP nhanh giua 2 chuyen dong, START luc PC con heartbeat: job van bi chan", why(lambda: link.run_move(demo())) == 15 and keep(fl))
    fl.sleep(1.6); tap(fl, "START")
    check("START sau khi PC im: nha chot STOP", not M(fl, 323))
    link.start(); link.reset()
    check("Sau do chay lai duoc", link.run_move(demo())["err"].max() <= 2)
    # dang LOAD
    fl, link = new()
    old = link.command
    def cmd(code, *a, **k):                                  # noqa: ANN001, E306
        r = old(code, *a, **k)
        if code == d.CMD["LOAD"]:
            fl.press("STOP"); fl.sleep(0.03)
        return r
    link.command = cmd
    t0 = fl.t
    try:
        link.run_move(demo()); ok = False
    except (pj.JobError, pj.Rejected):
        ok = True
    check("STOP ngay sau LOAD: dung lien, khong RUN", ok and not M(fl, 216) and W(fl, 210) == 9 and fl.t - t0 < 2)
    # PC RESET khi STOP con nhan
    fl, link = new()
    fl.press("STOP"); fl.sleep(0.1)
    out = rr.reset_robot(link, 0.3)
    check("RESET tu PC khi STOP con nhan: chot giu, bao chua xong", M(fl, 323) and not out["ok"], out["msg"][:70])
    fl.press("STOP", False); fl.sleep(0.1)
    check("RESET tu PC khi da nha: het chot", rr.reset_robot(link, 0.3)["ok"] and not M(fl, 323))
    # JOG tay
    fl, link = new()
    jog = d.sig(2)["jog_f"]
    fl.plc.bit[d.dev(2)["m_jogf"]] = True
    fl.sleep(0.1); on = fl.plc.bit.get(jog)
    fl.press("STOP"); fl.sleep(0.1)
    check("STOP khi dang JOG tay: Y JOG tat", on and not fl.plc.bit.get(jog))
    # word co b15 va cac bit khac
    fl, link = new()
    fl.plc.g[816] = 0xFFFF; fl.sleep(0.1); a = M(fl, 320)
    fl.plc.g[816] = 0xFFBF; fl.sleep(0.1)
    check("Tach bit 6 dung khi cac bit khac deu bat", not a and M(fl, 320))


def spindle_tests():
    for name, state in (("quay", 1), ("TURNS", 4), ("TIGHTEN", 4)):
        fl, link = new()
        sp = Spindle(link)
        sp.wait_servo_on(); sp.reset(); sp.configure(); sp.align()
        at(fl, fl.t + 1.5, lambda: fl.press("STOP"))
        res = "khong loi"
        try:
            if name == "quay":
                sp.run(300); link.wait(3); res = f"D505 = {sp.status()['state']}"
            elif name == "TURNS":
                sp.turns(6)
            else:
                sp.tighten(0)
        except Exception as e:                               # noqa: BLE001
            res = f"{type(e).__name__}: {str(e)[:70]}"
        fl.sleep(1)
        st = sp.status()["state"]
        good = st == 0 and "D505" in res if name == "quay" else st == 9 and res != "khong loi"
        check(f"STOP khi spindle {name}: dung, giu goc, servo con ON", good and not fl.plc.bit.get(d.sp_sig()["busy"]) and M(fl, 104) and fl.plc.bit.get(d.sp_sig()["servo_on"]), res)
        fl.press("STOP", False); fl.sleep(2.0)
        link.start()
        w = why(lambda: sp.run(300))
        check("  ... nha STOP, lenh quay van bi tu choi (17 chot STOP, 5 trang thai 9)", w == (17 if name == "quay" else 5), w)
        fl.sleep(1.5); tap(fl, "RESET", 2.3); fl.sleep(0.5)
        check("  ... sau RESET: D505 = 0, het chot STOP", W(fl, d.SP_D_STATE) == 0 and not M(fl, 323) and W(fl, d.D_BTNHOME) == 1)


def reset_tests():
    H = d.D_BTNHOME
    fl, link = new(); fl.sleep(1.5)
    tap(fl, "RESET", 1.7); a = W(fl, H)
    tap(fl, "RESET", 2.3); b = W(fl, H)
    fl.press("RESET"); fl.sleep(8); c = W(fl, H)
    check("RESET: giu 1,7 s khong nhan; 2,3 s nhan 1 lan; giu mai chi 1 lan", (a, b, c) == (0, 1, 2), (a, b, c))
    fl, link = new()
    at(fl, fl.t + 1.0, lambda: fl.press("RESET"))
    r = link.run_move(demo())
    check("RESET luc dang chay: bo qua, khong xep hang", r["err"].max() <= 2 and W(fl, H) == 0)
    fl, link = new()
    fl.plc.bit["M126"] = True; fl.sleep(1.5); tap(fl, "RESET", 2.3); fl.sleep(0.3)
    check("RESET xoa loi truc da het nguyen nhan, giu goc", not M(fl, 139) and M(fl, 104) and W(fl, H) == 1)
    fl, link = new()
    fl.plc.bit["M112"] = True; fl.sleep(1.5); tap(fl, "RESET", 2.3); fl.sleep(0.8)
    s = rt.read(link)
    check("Loi con nguyen nhan (alarm driver): van chot, rut an toan tu choi", M(fl, 139) and rt.refuse(s))
    fl, link = new()
    fl.sleep(1.5); fl.press("STOP"); fl.sleep(0.2); tap(fl, "RESET", 2.3)
    check("RESET khi STOP dang nhan: bo qua", W(fl, H) == 0 and M(fl, 323))


def home_test():
    """STOP giua job -> RESET -> rut thang -> HOME (logic cua GUI: 2 buoc retract)."""
    from types import SimpleNamespace
    from robot import config as rconfig, yaml_cfg
    from robot.kinematics import Robot
    cfg, cy = rconfig.load(), yaml_cfg.load()
    P = pl.Planner(cfg, Robot(cfg.params), override=0.25)
    q1 = P.ptp(np.zeros(4), np.array([150.0, 380.0, 200.0]), "q")
    fl, link = new()
    link.cancel = threading.Event()
    at(fl, fl.t + q1.tr.T * 0.6, lambda: fl.press("STOP"))
    try:
        link.run_move(q1.tr); stopped = False
    except pj.JobError:
        stopped = True
    fl.press("STOP", False)
    a = lambda st: SimpleNamespace(step=st, ztop=123.0, override=0.25)       # noqa: E731
    log = []
    fl.sleep(2)
    c0 = rt.run_step(link, P, cy, a("lift"), 2, lambda t: True, log=log.append)
    fl.sleep(1.5)
    tap(fl, "RESET", 2.3); fl.sleep(0.5)
    req = W(fl, d.D_BTNHOME)
    c1 = rt.run_step(link, P, cy, a("lift"), 2, lambda t: True, log=log.append)
    c2 = rt.run_step(link, P, cy, a("home"), 2, lambda t: True, log=log.append)
    check("STOP giua job -> rut bi tu choi khi con chot; RESET -> rut thang -> HOME (0 xung)",
          stopped and c0 == 2 and req == 1 and c1 == 0 and c2 == 0 and np.abs(fl.qd.pos).max() <= 2, (stopped, c0, req, c1, c2, fl.qd.pos.tolist(), log[-1]))
    fl, link = new(home=False)
    fl.sleep(1.5); tap(fl, "RESET", 2.3)
    check("Chua xac nhan goc (D325 = 1): RESET khong duoc ve HOME", rt.run_step(link, P, cy, a("home"), 2, lambda t: True, log=log.append) == 2)
    fl, link = new()
    link.wr(d.SP_D_RACKREQ, [1]); fl.sleep(1.5); tap(fl, "RESET", 2.3)
    check("D520 = 1 (trong cum ga): khong duoc ve HOME", rt.run_step(link, P, cy, a("lift"), 2, lambda t: True, log=log.append) == 2)


if __name__ == "__main__":
    sys.stdout.reconfigure(errors="replace")
    parts = dict(start=start_tests, stop=stop_tests, spindle=spindle_tests, reset=reset_tests, home=home_test)
    for k in sys.argv[1:] or parts:
        parts[k]()
    print(f"{sum(RES)}/{len(RES)} dat")
    sys.exit(0 if all(RES) else 1)
