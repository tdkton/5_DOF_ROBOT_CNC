"""Kiem chung chuong trinh PLC 08_P_SPINDLE (ban ST) tren PLC gia lap + QD75MH4 gia lap (FakeQD75MH).

    python sp_test.py

Kiem LOGIC: quay JOG, dung, can goc (chi chieu thuan), xoay N vong (thuan / nguoc), tu choi co ly do, khoa lien dong cum ga (D520),
tran Md.20 32 bit, sai so dung sai, qua thoi gian. KHONG kiem cu phap GX Works2 va khong thay QD75MH4 / servo that.
"""
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
for _p in (REPO / "Shared", REPO / "PC_Code", REPO / "PC_Code" / "plc_link", HERE):
    sys.path.insert(0, str(_p))
import qd75_defs as d                                   # noqa: E402
import qd75_trajectory as qt                            # noqa: E402
from fake_plc import FakeLink                           # noqa: E402
from plc_job import Link, Rejected                      # noqa: E402
from spindle_link import Spindle, SpindleRejected, SpindleError   # noqa: E402

RESULTS = []
UPR = d.SP_UPR


def check(name, ok, detail=""):
    RESULTS.append((name, bool(ok)))
    print(f"{'DAT ' if ok else 'LOI '} {name}{(': ' + str(detail)) if str(detail) else ''}")


def new(sp_kw=None, offset_deg=0.0, tol_deg=1.0, index=360):
    drive = qt.load_drive()
    fl = FakeLink(drive, variant="st", sp_kw=sp_kw)
    link = Link(fl.mc, drive, sleep=fl.sleep, now=lambda: fl.t)
    from robot import yaml_cfg
    cfg = yaml_cfg.load()
    cfg.spindle.hex_offset_deg, cfg.spindle.align_tol_deg, cfg.spindle.index_deg = offset_deg, tol_deg, index
    link.start()
    sp = Spindle(link, cfg)
    sp.configure()
    link.sleep(0.2)
    return fl, link, sp


def rej(fn):
    try:
        fn()
        return 0
    except SpindleRejected as e:
        return e.why


def ang_err(fl, off):
    """sai so that (don vi, co dau, quanh 0) giua goc that cua truc gia lap va goc luc giac"""
    e = (fl.sp.angle - off) % UPR
    return e - UPR if e > UPR // 2 else e


def test_tighten():
    """14. TIGHTEN (lenh 7): siet ren toi khi cham gioi han torque. So torque / do cung trong PLC gia la GIA DINH: chi kiem logic."""
    def mk(turns=6.8, pct=40, load=6.5, over=5.0, **kw):
        fl, link, sp = new(sp_kw=dict(thread_turns=turns, **kw))
        tc = sp.cfg.tool_change
        tc.load_turns, tc.tighten_mode, tc.tighten_torque_pct, tc.tighten_early_turns, tc.tighten_over_turns, tc.tighten_relax_deg = [load] * 4, "torque", pct, 3.0, over, 5.0
        sp.threads.rec, sp.threads.err = {}, ""
        sp.align()
        sp.rack_mode(True)
        return fl, link, sp

    def run(sp, k=1):
        try:
            return sp.tighten(k), ""
        except (SpindleError, SpindleRejected, TimeoutError) as e:
            return None, str(e)
    U = d.SP_UNIT_KEY + d.sp_buf()["cd101_torque"]
    drv = qt.load_drive()

    fl, link, sp = mk()
    r, e = run(sp)
    st = sp.status()
    check("TIGHTEN cham vai 6,8 vong: dung, bao dung so vong", r and abs(r["turns"] - 6.8) < 0.06, r or e)
    check("TIGHTEN xong: het lech, M463 = 1, D514 = goc that, Cd.101 tra ve 0",
          r and st["aligned"] and st["state"] == 0 and abs(fl.sp.pos - fl.sp.real) < 5 and abs(fl.sp.real % UPR - r["units"]) < 5 and fl.plc.g.get(U) == 0,
          f"lech {fl.sp.pos - fl.sp.real:.1f}, goc {r and r['units']}")
    check("TIGHTEN: torque khong vuot gioi han 40 %", r and 30 <= r["peak"] <= 40, r and r["peak"])
    check("TIGHTEN: buoc giu goc khong quay them (ALIGN khong chay)", r and fl.sp.pos < 7.0 * UPR, f"{fl.sp.pos / UPR:.3f} vong")
    p0 = fl.sp.pos
    sp.rack_mode(False)
    sp.run(600); link.wait(0.7); sp.stop()
    sp.configure(offset_deg=sp.release_offset(1))
    sp.align()
    check("Sau khi khoan (goc bat ky): ALIGN ve dung goc luc siet", abs((fl.sp.pos - p0 + UPR / 2) % UPR - UPR / 2) <= sp.cfg.spindle.tol_units, f"{(fl.sp.pos - p0) % UPR:.0f}")
    p0 = fl.sp.pos
    sp.turns(sp.release_revs(1, 7), forward=False)
    check("Siet that 6,8 vong: nha 8 vong nguoc (that + 0,5 tron len), torque Pr.17", abs(p0 - fl.sp.pos - 8 * UPR) < 1 and fl.sp.limit == 300 and sp.status()["aligned"])

    for turns, load, name, word in ((2.0, 6.5, "cham som (2 vong < 3,5)", "SOM"), (99, 6.5, "khong cham trong 11,5 vong", "CHUA CHAT"), (0.0, 6.5, "ket ngay tu dau", "SOM")):
        fl, link, sp = mk(turns=turns)
        r, e = run(sp)
        st = sp.status()
        check(f"TIGHTEN {name}: bao loi, M463 = 0", r is None and word in e and not st["aligned"] and sp.threads.get(1)["state"] == "loi", e[:110] or r)
        why = 0
        p = drv.to_pulse(np.zeros(4))
        link.reset(); link.confirm_home(p[drv.axis_order])
        tr = qt.demo_trajectory("ptp", 0.5)
        fl.set_pos(drv.to_pulse(tr.q[0])[drv.axis_order])
        link.reset(); link.confirm_home(drv.to_pulse(tr.q[0])[drv.axis_order])
        link.load(qt.segment(tr, drv), drv.to_pulse(tr.q[0]))
        try:
            link.command(d.CMD["RUN"], "RUN")
        except Rejected as ex:
            why = ex.why
        check(f"   {name}: PLC khong cho robot nhac (WHY 14)", why == 14, why)
        try:
            sp.release_offset(1); ok = False
        except SpindleError:
            ok = True
        n = sp.unscrew_here(1, lambda m: None)
        check(f"   {name}: khong nha tu dong; nha ren tai cho xong, M463 = 1", ok and sp.status()["aligned"] and sp.threads.get(1) is None and n >= 7 and fl.sp.real < UPR, f"{n} vong, truc that o {fl.sp.real / UPR:.2f} vong")

    for t_, want in ((3.4, None), (3.7, 7), (6.5, 7), (11.0, 12), (11.3, 12)):    # bien duoi / tren cua khoang 3,5 .. 11,5
        fl, link, sp = mk(turns=t_)
        r, e = run(sp)
        n = sp.release_revs(1, 7) if r else None
        p0 = fl.sp.pos
        if r:
            sp.turns(n, forward=False)
        check(f"Khoang 3,5..11,5 vong: cham o {t_:g} -> {'loi' if want is None else f'dat, nha {want}'}", n == want and (want or 'SOM' in e), r or e[:60])
    fl, link, sp = mk(turns=6.9995, over=0.5)                                    # cham dung luc het quang duong toi da 7 vong
    r, e = run(sp)
    check("TIGHTEN cham sat cuoi quang duong: khong treo, ket thuc ro", r is not None or "CHUA CHAT" in e, r or e[:60])
    fl, link, sp = mk(jam_back=True)
    r, e = run(sp)
    check("TIGHTEN khong lui duoc: trang thai 9, khong bao xong", r is None and sp.status()["state"] == 9 and not sp.status()["aligned"], e[:90])
    sp.reset()
    check("   RESET xong M463 van 0 (M466)", not sp.status()["aligned"])
    fl, link, sp = mk(pct=10)                                          # nguong thap hon torque tu do 15 %
    r, e = run(sp)
    check("TIGHTEN nguong thap hon torque tu do: bao cham SOM, khong siet mu", r is None and "SOM" in e, e[:70])

    for name, act in (("STOP", lambda fl, sp: sp.stop(wait=False)), ("mat an toan", lambda fl, sp: fl.plc.bit.__setitem__("M%d" % d.M_IN_ESTOP, False))):
        fl, link, sp = mk()
        t0, f = fl.t, link.check_cancel
        done = []

        def hook():
            f()
            if fl.t - t0 > 8 and not done:
                done.append(1)
                act(fl, sp)
        link.check_cancel = hook
        r, e = run(sp)
        p1 = fl.sp.pos
        link.sleep(1.0)
        check(f"TIGHTEN bi {name} giua chung: dung han, khong tu lui, M463 = 0", r is None and done and fl.sp.pos == p1 and not sp.status()["aligned"] and fl.dev_w("D%d" % d.SP_D_TPH) == 0, e[:80])

    fl, link, sp = mk()
    for pos in (4 * UPR + 0.0, 32767 - 5000.0, 2147400000.0, -30000.0):     # word thap / cao doi dau trong luc siet
        fl.sp.shoulder = None                                          # nhay vi tri: bo vai ren cua lan truoc
        fl.sp.pos = fl.sp.real = float(pos)
        link.wait(0.1)
        sp.configure(offset_deg=0.0)
        sp.align()
        r, e = run(sp)
        check(f"TIGHTEN tu Md.20 = {pos:.0f}: dung so vong", r and abs(r["turns"] - 6.8) < 0.06 and sp.status()["aligned"], r or e)

    fl, link, sp = mk()
    chk = {}
    for name, dist, par, want in (("nguoc", -UPR, [40, 2, 0], 10), ("torque 101 %", UPR, [101, 2, 0], 16), ("torque 0", UPR, [0, 2, 0], 16), ("giu 0", UPR, [40, 0, 0], 16)):
        link.wr(d.SP_D_DIST, qt._dint_words(dist))
        link.wr(d.SP_D_TLIM, par)
        chk[name] = (rej(lambda: sp._cmd(d.SP_CMD["TIGHTEN"], "TIGHTEN")), want)
    check("TIGHTEN tham so sai bi tu choi dung ly do", all(a == b for a, b in chk.values()), chk)
    fl.sp.thread_turns = 6.8
    sp.has_tighten = lambda: False                                     # PLC ban cu: D559 = 0
    p0 = fl.sp.pos
    r, e = run(sp)
    check("PLC ban cu: bao ro, khong gui lenh", r is None and "nap 08_P_SPINDLE" in e and fl.sp.pos == p0, e[:80])


def main():
    # 1. quay + dung
    fl, link, sp = new()
    sp.run(600)
    link.wait(1.0)
    st = sp.status()
    check("RUN thuan: trang thai 1, truc quay (vi tri tang)", st["state"] == 1 and fl.sp.v > 0 and fl.sp.pos > 0, f"v={fl.sp.v:.0f} don vi/s")
    check("Khong cho tu do doi chieu khi dang quay (WHY 7)", rej(lambda: sp.run(600, forward=False)) == 7)
    check("ALIGN khi dang quay bi tu choi (WHY 11)", rej(sp.align) == 11)
    sp.stop()
    check("STOP: dung han, trang thai 0, BUSY tat", sp.status()["state"] == 0 and fl.sp.v == 0 and not fl.plc.bit.get(d.sp_sig()["busy"]))

    # 2. can goc ve 0 deg sau khi dung o goc le
    off_deg = 0.0
    fl, link, sp = new(offset_deg=off_deg)
    sp.run(300)
    link.wait(0.8)
    sp.stop()
    a_before = fl.sp.angle
    p_before = fl.sp.pos
    st = sp.align()
    e = ang_err(fl, 0)
    check("ALIGN ve 0 deg: sai so that trong dung sai", abs(e) <= sp.cfg.spindle.tol_units and st["aligned"], f"truoc={a_before} sai so={e} don vi (dung sai {sp.cfg.spindle.tol_units})")
    pos_after = fl.sp.pos
    check("ALIGN chi di chieu THUAN (khong lui), toi da 1 vong", 0 <= pos_after - p_before < UPR, f"di {pos_after - p_before:.0f} don vi")

    # 3. can goc ve goc luc giac khac 0 (45 deg), nhieu goc dung
    ok = True
    worst = 0
    for pre in (0.0, 0.3, 0.7, 1.9, 2.5, 3.14):                       # tu vai thoi diem dung khac nhau
        fl, link, sp = new(offset_deg=45.0)
        sp.run(300)
        link.wait(pre) if pre > 0 else None
        sp.stop()
        sp.align()
        e = ang_err(fl, sp.cfg.spindle.offset_units)
        worst = max(worst, abs(e))
        ok &= abs(e) <= sp.cfg.spindle.tol_units
    check("ALIGN ve 45 deg tu 6 goc dung khac nhau", ok, f"sai so lon nhat {worst} don vi")

    # 4. xoay 5 vong thuan: giu nguyen goc, dung 5*UPR
    fl, link, sp = new(offset_deg=0.0)
    sp.align()
    p0 = fl.sp.pos
    st = sp.turns(5)
    dp = fl.sp.pos - p0
    check(f"TURNS 5 vong thuan: di dung 5 x {UPR}, van can goc", abs(dp - 5 * UPR) < 1 and st["aligned"], f"dp={dp:.0f}")
    p0 = fl.sp.pos
    sp.turns(5, forward=False)
    dp = fl.sp.pos - p0
    check(f"TURNS 5 vong nguoc (nha): -5 x {UPR}, van can goc", abs(dp + 5 * UPR) < 1 and sp.status()["aligned"], f"dp={dp:.0f}")
    p0 = fl.sp.pos
    st = sp.turns(7)
    dp = fl.sp.pos - p0
    check(f"TURNS 7 vong (7 x {UPR} = {7 * UPR} co word cao khac 0): dung va van can goc", abs(dp - 7 * UPR) < 1 and st["aligned"], f"dp={dp:.0f}")

    # 5. tu choi
    check("TURNS quang duong khong nguyen vong (WHY 10)", rej(lambda: (link.wr(d.SP_D_DIST, qt._dint_words(UPR // 2)), sp._cmd(d.SP_CMD["TURNS"], "TURNS"))) == 10)
    check("RUN toc do 0 (WHY 6)", rej(lambda: (link.wr(d.SP_D_SPEED, [0, 0]), sp._cmd(d.SP_CMD["RUN_F"], "RUN_F"))) == 6)
    link.wr(d.SP_D_OFFSET, [0, 4096, 46])
    check("ALIGN chu ky khong hop le 4096 (WHY 13)", rej(lambda: sp._cmd(d.SP_CMD["ALIGN"], "ALIGN")) == 13)
    sp.configure()
    link.wr(d.D_STATUS[1:], [2])                                       # gia lap robot dang chay (D210 = 2)
    check("ALIGN khi robot dang chay quy dao (WHY 9)", rej(sp.align) == 9)
    link.wr(d.D_STATUS[1:], [0])
    fl.plc.bit["M%d" % d.M_IN_ESTOP] = False
    link.sleep(0.2)
    check("Mat an toan: RUN bi tu choi (WHY 1)", rej(lambda: sp.run(300)) == 1)
    fl.plc.bit["M%d" % d.M_IN_ESTOP] = True
    link.sleep(0.2)

    # 6. khoa lien dong cum ga (robot RUN bi tu choi WHY 14 khi D520 = 1 ma spindle lech goc)
    fl, link, sp = new(offset_deg=0.0)
    drive = qt.load_drive()
    tr = qt.demo_trajectory("ptp", 0.5)
    segs = qt.segment(tr, drive)
    p0 = drive.to_pulse(tr.q[0])
    fl.set_pos(p0[drive.axis_order])
    link.reset()
    link.confirm_home(p0[drive.axis_order])
    link.load(segs, p0)
    sp.run(300)
    link.wait(0.5)
    sp.stop()
    sp.rack_mode(True)
    link.wait(0.2)
    check("D520 = 1, spindle dung nhung CHUA can goc: M463 = 0", not sp.status()["aligned"])
    check("D520 = 1: RUN spindle bi tu choi (WHY 14)", rej(lambda: sp.run(300)) == 14)
    why = 0
    try:
        link.command(d.CMD["RUN"], "RUN")
    except Rejected as e:
        why = e.why
    check("Robot RUN khi cum ga + spindle lech goc bi tu choi WHY 14", why == 14, f"why={why}")
    sp.align()
    why = 0
    try:
        link.command(d.CMD["RUN"], "RUN")
    except Rejected as e:
        why = e.why
    check("Sau ALIGN: robot RUN duoc chap nhan", why == 0, f"why={why}")
    link.wait(2.0)
    link.stop()
    sp.rack_mode(False)

    # 6b. mat heartbeat khi dang quay -> dung
    fl, link, sp = new()
    sp.run(600)
    link.wait(0.5)
    link.sleep(2.0)                                                    # khong beat 2 s
    link.sleep(0.2)
    check("Mat heartbeat PC khi dang quay: spindle tu giam toc dung", sp.status()["state"] == 0 and fl.sp.v < 1e-6)

    # 7. Md.20 co word cao != 0 (|Md.20| > 32767): goc D507 va kiem TURNS phai dung (UPR khong phai luy thua 2 -> phai doc CA HAI word)
    fl, link, sp = new(offset_deg=0.0)
    bad = []
    for pos in (123456, 196731, 400000, 2147483000, -50001, -123456, -2147480000, 32767, 32768, 65535, 65536):
        fl.sp.pos = float(pos)
        link.wait(0.2)
        got = sp.status()["angle"]
        if got != pos % UPR:
            bad.append(f"pos {pos}: PLC {got} != {pos % UPR}")
    check("Goc D507 = Md.20 mod %d dung o 11 vi tri (word cao != 0, am, quanh 32767 / 65536)" % UPR, not bad, "; ".join(bad))
    sp.align()                                                         # S3: sau servo ON phai ALIGN thi M463 moi = 1
    bad = []
    for pos in (70000, 400000, -50000, 2147000000):                    # boi nguyen vong -> dang can goc; TURNS 5 phai chap nhan va van can goc
        fl.sp.pos = float(pos)
        link.wait(0.2)
        p0 = fl.sp.pos
        try:
            st = sp.turns(5)
            if abs(fl.sp.pos - p0 - 5 * UPR) >= 1 or not st["aligned"]:
                bad.append(f"pos {pos}: dp={fl.sp.pos - p0:.0f} aligned={st['aligned']}")
        except (SpindleRejected, SpindleError) as e:
            bad.append(f"pos {pos}: {e}")
    check("TURNS 5 vong tu vi tri co word cao != 0 (70000, 400000, -50000, 2147000000): chap nhan, dung 5 vong, van can goc", not bad, "; ".join(bad))

    # 7b. Md.20 TRAN 32 bit (2^32 mod UPR != 0 nen goc nhay khi tran): TURNS di qua diem tran PHAI bi PLC phat hien (trang thai 9), KHONG duoc bao "da can"
    fl, link, sp = new(offset_deg=0.0)
    p_wrap = (2 ** 31 // UPR) * UPR                                    # boi nguyen vong lon nhat < 2^31; + 5 vong se vuot 2^31 (Md.20 dao dau)
    sp.align()                                                         # S3: sau servo ON phai ALIGN thi M463 moi = 1
    fl.sp.pos = float(p_wrap)
    link.wait(0.2)
    pre = sp.status()
    try:
        sp.turns(5)
        res = "khong loi"
    except SpindleError:
        res = "loi"
    st = sp.status()
    check("Md.20 tran 32 bit khi TURNS: PLC phat hien goc lech (trang thai 9), khong bao 'da can'",
          pre["aligned"] and res == "loi" and st["state"] == 9 and not st["aligned"],
          f"truoc: aligned={pre['aligned']}; sau: state={st['state']} sai so {st['err_units']} don vi (2^32 mod {UPR} = {2 ** 32 % UPR})")
    sp.reset()

    # 8. dung sai: servo dung lech 200 don vi -> PLC bao loi (D505 = 9)
    fl, link, sp = new(sp_kw=dict(settle_err_units=200.0))
    try:
        sp.turns(1)
        res = "khong loi"
    except SpindleError as e:
        res = "loi"
    check("Dung lech 200 don vi (> dung sai): PLC chuyen trang thai LOI 9", res == "loi" and sp.status()["state"] == 9, res)
    sp.link.sleep(0.1)
    fl.sp.settle_err = 0.0
    sp.reset()
    check("RESET dua ve trang thai 0", sp.status()["state"] == 0)

    # 9. qua thoi gian: toc do dinh vi cuc cham, timeout 2 s
    fl, link, sp = new()
    link.wr(d.SP_D_POSSPD, qt._dint_words(200))                        # 200 don vi/s = 0,7 v/ph -> 5 vong rat lau
    link.wr(d.SP_D_TIMEOUT, [20])
    try:
        sp.turns(5, timeout=10)
        res = "khong loi"
    except (SpindleError, TimeoutError) as e:
        res = "loi"
    check("Qua thoi gian D521: dung ngay + trang thai 9", res == "loi" and sp.status()["state"] == 9)

    # 10. Servo ON (so tay QD75MH: Y1 All axis servo ON + Cd.100 = 0; Md.26 = 21 khi Servo OFF). Gia lap, chua thu tren may
    fl, link, sp = new()
    s = d.sp_sig()
    st = sp.status()
    check("Servo tu ON khi an toan OK + QD75MH4 READY: Y021 ON, Md.26 = 0, D523 = 0",
          fl.plc.bit.get(s["servo_on"]) and fl.sp.servo_on and st["servo"] == 0, f"Y1={fl.plc.bit.get(s['servo_on'])} servo={st['servo']}")
    sp.run(300)
    link.wait(0.8)
    check("RUN khi servo ON: Md.26 = 3 (JOG), D523 = 3", sp.status()["servo"] == 3 and fl.sp.v > 0, f"servo={sp.status()['servo']}")
    fl.plc.bit["M%d" % d.M_IN_ESTOP] = False
    link.sleep(0.3)
    st = sp.status()
    check("Mat an toan khi dang quay: Y021 tat, servo OFF (Md.26 = 21), truc dung, trang thai 9",
          not fl.plc.bit.get(s["servo_on"]) and not fl.sp.servo_on and st["servo"] == 21 and fl.sp.v == 0 and st["state"] == 9,
          f"Y1={fl.plc.bit.get(s['servo_on'])} servo={st['servo']} v={fl.sp.v:.0f} state={st['state']}")
    fl, link, sp = new(sp_kw=dict(servo_delay=5.0))
    st = sp.status()
    check("Servo chua ON (cho 5 s): Md.26 = 21, D523 = 21", st["servo"] == 21, f"servo={st['servo']}")
    check("RUN khi servo chua ON bi tu choi (WHY 15)", rej(lambda: sp.run(300)) == 15)
    check("ALIGN khi servo chua ON bi tu choi (WHY 15)", rej(sp.align) == 15)
    check("TURNS khi servo chua ON bi tu choi (WHY 15)", rej(lambda: sp.turns(1)) == 15)
    check("Servo chua ON: khong co lenh nao lam truc quay", fl.sp.v == 0 and fl.sp.pos == 0)
    link.wait(5.5)
    check("Sau khi servo ON (het cho): RUN duoc chap nhan", rej(lambda: sp.run(300)) == 0 and sp.status()["servo"] in (0, 3))
    sp.stop()

    # 11. S1: khoa lien dong cum ga M463 phai xet servo ON (phanh luon nha: servo OFF = truc khong duoc giu)
    fl, link, sp = new(sp_kw=dict(servo_delay=5.0), offset_deg=0.0)
    sp.rack_mode(True)
    link.sleep(0.3)
    st = sp.status()
    check("S1: servo chua ON (Md.26 = 21), goc dung nhung M463 = 0 (khong bao 'da can')", st["servo"] == 21 and abs(st["err_units"]) <= 28 and not st["aligned"],
          f"servo={st['servo']} sai so={st['err_units']} aligned={st['aligned']}")
    link.wait(5.5)
    check("S1 + S3: servo ON roi, cung goc do nhung CHUA ALIGN sau khi servo ON: M463 = 0, need_align = 1",
          sp.status()["servo"] in (0, 3) and not sp.status()["aligned"] and sp.status()["need_align"])
    sp.align()
    check("S1 + S3: sau ALIGN (dang trong dung sai, chap nhan ngay): M463 = 1, need_align = 0", sp.status()["aligned"] and not sp.status()["need_align"])
    fl.plc.bit["M%d" % d.M_IN_ESTOP] = False
    link.sleep(0.3)
    st = sp.status()
    check("S1: mat an toan khi dang dung dung goc: servo OFF -> M463 = 0", st["servo"] == 21 and not st["aligned"], f"servo={st['servo']} aligned={st['aligned']}")

    # 12. S2: PC cho servo ON truoc lenh dau (wait_servo_on, tool_cycle.execute)
    fl, link, sp = new(sp_kw=dict(servo_delay=1.0))
    check("S2: servo_delay 1 s: ngay sau configure servo chua ON", not sp.servo_on())
    sv = sp.wait_servo_on(timeout=5.0)
    check("S2: wait_servo_on cho toi khi servo ON roi tra ve (Md.26 = 0)", sp.servo_on() and sv == 0, f"servo={sv}")
    check("S2: sau khi cho, RUN duoc chap nhan", rej(lambda: sp.run(300)) == 0)
    sp.stop()
    fl, link, sp = new(sp_kw=dict(servo_delay=5.0))
    try:
        sp.wait_servo_on(timeout=1.0)
        res = "khong loi"
    except SpindleError as e:
        res = "SpindleError"
    check("S2: servo khong ON trong han: wait_servo_on bao SpindleError (khong gui lenh)", res == "SpindleError" and fl.sp.v == 0, res)
    from robot import tool_cycle as tc
    fl, link, sp = new(sp_kw=dict(servo_delay=1.0))
    steps = [tc.Step('spindle', 'quay thu', op='run', args=dict(rpm=300)), tc.Step('spindle', 'dung', op='stop')]
    try:
        tc.execute(steps, link, sp, log=lambda m: None)
        res = "chay het"
    except Exception as e:                                             # noqa: BLE001
        res = f"loi {e}"
    check("S2: tool_cycle.execute(run, stop) khi servo ON cham 1 s: khong bi tu choi WHY 15, chay het", res == "chay het" and sp.status()["state"] == 0, res)

    # 13. S3: sau moi lan servo OFF -> ON phai ALIGN lai (M466); chi ALIGN xong (servo ON) moi xoa, TURNS thi khong
    fl, link, sp = new(offset_deg=0.0)
    st = sp.status()
    check("S3: moi cap dien / servo vua ON: need_align = 1, M463 = 0 du goc dang dung", st["need_align"] and not st["aligned"] and abs(st["err_units"]) <= 28,
          f"need_align={st['need_align']} aligned={st['aligned']} sai so={st['err_units']}")
    sp.run(300)
    link.wait(0.5)
    sp.stop()
    check("S3: quay JOG roi dung khong xoa need_align (chi ALIGN moi xoa)", sp.status()["need_align"])
    sp.align()
    st = sp.status()
    check("S3: ALIGN co di chuyen (tu goc le) xong: need_align = 0, M463 = 1", not st["need_align"] and st["aligned"], f"need_align={st['need_align']} aligned={st['aligned']}")
    sp.turns(2)
    check("S3: TURNS khong lam need_align quay lai 1 khi servo van ON", not sp.status()["need_align"] and sp.status()["aligned"])
    fl.plc.bit["M%d" % d.M_IN_ESTOP] = False                           # servo OFF (mat an toan)
    link.sleep(0.3)
    st = sp.status()
    check("S3: servo OFF: need_align = 1, M463 = 0", st["servo"] == 21 and st["need_align"] and not st["aligned"], f"servo={st['servo']} need_align={st['need_align']}")
    fl.plc.bit["M%d" % d.M_IN_ESTOP] = True                            # an toan tro lai; loi chot M139 phai RESET moi bat lai servo
    link.reset()
    sp.reset()
    link.sleep(0.5)
    st = sp.status()
    check("S3: servo ON lai: van need_align = 1, M463 = 0 cho toi khi ALIGN (goc Md.20 khong con dang tin)", st["servo"] in (0, 3) and st["need_align"] and not st["aligned"],
          f"servo={st['servo']} need_align={st['need_align']} aligned={st['aligned']}")
    sp.align()
    check("S3: ALIGN lai sau servo OFF -> ON: need_align = 0, M463 = 1", not sp.status()["need_align"] and sp.status()["aligned"])

    test_tighten()

    n_ok = sum(ok for _, ok in RESULTS)
    print(f"\nKET LUAN: {n_ok}/{len(RESULTS)} dat")
    return 0 if n_ok == len(RESULTS) else 1


if __name__ == "__main__":
    sys.exit(main())
