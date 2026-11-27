"""Kiem chung logic ladder PLC V2 bang PLC gia lap (chay cac file ladder/*.txt that su). Khong can PLC / GX Works2.

    python il_test.py

Kiem: nap tung mieng dung noi dung bo nho dem, truc chuan, tu choi co ly do, mat an toan giua chung, dung, qua thoi gian,
lenh cu khong tu chay lai, heartbeat, vi tri dau, chay tay. KHONG kiem cu phap GX Works2 va khong thay QD75 that.
"""
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent                 # PLC_Simulation
REPO = HERE.parent
# Kiem thu tich hop: chay code PC (plc_job / qd75_trajectory) voi chuong trinh PLC that qua PLC gia lap
for _p in (REPO / "Shared", REPO / "PC_Code", REPO / "PC_Code" / "plc_link", HERE):
    sys.path.insert(0, str(_p))
import qd75_defs as d                                   # noqa: E402
import qd75_trajectory as qt                            # noqa: E402
from fake_plc import FakeLink                           # noqa: E402
from il_sim import i32                                  # noqa: E402
from plc_job import Link, Rejected                      # noqa: E402

RESULTS = []
VARIANT = "il"


def check(name, ok, detail=""):
    RESULTS.append((name, bool(ok)))
    print(f"{'DAT ' if ok else 'LOI '} {name}{(": " + str(detail)) if str(detail) else ""}")


def new(bench=True, **kw):
    drive = qt.load_drive()
    fl = FakeLink(drive, bench_inputs=bench, variant=VARIANT, **kw)
    link = Link(fl.mc, drive, sleep=fl.sleep, now=lambda: fl.t)
    return fl, link, drive


def reason(fn):
    try:
        fn()
        return 0
    except Rejected as e:
        return e.why


def small_move(drive, k=0.5):
    tr = qt.demo_trajectory("ptp", k)
    segs = qt.segment(tr, drive)
    return tr, segs, drive.to_pulse(tr.q[0])


def prime(fl, link, drive, p0):
    fl.set_pos(p0[drive.axis_order])
    link.start()
    link.reset()
    link.confirm_home(p0[drive.axis_order])


def main():
    drive = qt.load_drive()
    tr, segs, p0 = small_move(drive)

    # 1. nap dung noi dung bo nho dem, chia mieng, truc chuan
    fl, link, _ = new()
    prime(fl, link, drive, p0)
    max_steps = 0
    link.wr(d.D_STAGE, [0])
    scans0 = fl.plc.scans
    link.load(segs, p0)
    words = qt.stage_words(segs, drive)
    ref = qt.ref_axis(segs, drive)
    g = fl.plc.g
    ok_tab, bad = True, []
    perm = drive.axis_order
    for k, s in enumerate(segs, 1):
        for ax in range(1, 5):
            a = d.data_addr(ax, k)
            addr = i32(g.get(a + 6, 0), g.get(a + 7, 0))
            if addr != int(np.asarray(s.addr)[perm][ax - 1]):
                ok_tab = False
                bad.append((k, ax))
        ar = d.data_addr(ref, k)
        ident = g.get(ar, 0)
        spd = i32(g.get(ar + 4, 0), g.get(ar + 5, 0))
        if ident != (s.ident & 0xFFFF) or spd != s.speed:
            ok_tab = False
            bad.append((k, "ref"))
    check("Nap quy dao: dich 4 truc + identifier + toc do truc chuan dung o moi doan", ok_tab,
          f"{len(segs)} doan, truc chuan Axis{ref}" + ("" if ok_tab else f", sai {bad[:3]}"))
    other = [a for a in range(1, 5) if a != ref]
    leak = any(g.get(d.data_addr(a, 1) + d.OFF_SPEED, 0) for a in other)
    check("Truc doi tac khong nhan toc do / identifier", not leak)
    n_scan = fl.plc.scans - scans0
    check("Nap theo mieng (khong chep 1 lan het)", n_scan >= len(segs) // d.CHUNK, f"{n_scan} chu ky quet cho {len(segs)} doan")

    # 2. chay den het, so xung cuoi
    link.command(d.CMD["RUN"], "RUN")
    link.wait(0.3)
    check("RUN chap nhan, D210 = 2 / he thong DANG CHAY", link.status()["state"] == 2 and link.status()["sys"] == 4)
    while link.status()["state"] == 2:
        link.wait(0.2)
    st = link.status()
    check("Chay xong: D210 = 3, xung cuoi dung tung xung", st["state"] == 3 and not np.abs(st["pos"] - segs[-1].addr).any(), st["pos"])

    # 3. tu choi co ly do
    fl, link, drive = new()
    link.start()
    check("Chua nap -> RUN tu choi ly do 8 hoac 9", reason(lambda: link.command(d.CMD["RUN"])) in (8, 9))
    fl.set_pos(p0[drive.axis_order])
    link.reset()
    link.load(segs, p0)
    check("Chua xac nhan goc -> RUN tu choi ly do 9", reason(lambda: link.command(d.CMD["RUN"])) == 9)
    link.set_expected(p0[drive.axis_order] + 5000, 50)
    check("CONFIRM khi vi tri lech -> ly do 11", reason(lambda: link.command(d.CMD["CONFIRM"])) == 11)
    link.confirm_home(p0[drive.axis_order])
    link.wr(d.D_HB, [link.hb])
    fl.sleep(1.5)                                        # dung heartbeat > 1 s
    check("Mat heartbeat -> RUN tu choi ly do 3", reason(lambda: _no_beat_run(link)) == 3)
    link.beat()
    fl.sleep(0.1)
    link.wr(d.D_REFAX, [5])
    check("Truc chuan sai -> LOAD tu choi ly do 7", reason(lambda: link.command(d.CMD["LOAD"])) == 7)
    link.wr(d.D_REFAX, [1])
    link.wr(int(d.D_COUNT[1:]), [d.MAX_SEG + 1])
    check("So doan > MAX_SEG -> LOAD tu choi ly do 6", reason(lambda: link.command(d.CMD["LOAD"])) == 6)
    check("Ma lenh la -> ly do 13", reason(lambda: link.command(9)) == 13)

    # 4. lenh cu con trong D321 khi PLC vao RUN khong duoc tu chay
    fl, link, drive = new()
    fl.plc.w[d.D_CMD], fl.plc.w[d.D_SEQ] = d.CMD["RESET"], 7
    fl.plc.bit["M110"] = fl.plc.bit["M111"] = fl.plc.bit["M116"] = True
    fl.sleep(0.2)
    check("Lenh cu luc khoi dong bi bo qua (ack khop, khong chay)", fl.dev_w("D322") == 7 and fl.dev_w("D323") == 0)

    # 5. mat an toan giua chung -> dung, chot loi, chi RESET moi nha
    fl, link, drive = new()
    prime(fl, link, drive, p0)
    link.load(segs, p0, t_run_s=30)
    link.command(d.CMD["RUN"], "RUN")
    link.wait(2.0)
    pre = link.status()
    check("(tien de) dang chay giua quy dao khi bam E-stop", pre["state"] == 2 and fl.plc.bit.get(d.sig(1)["busy"]), pre["pos"])
    fl.plc.bit["M110"] = False                           # E-stop
    link.wait(0.5)
    st = link.status()
    p_mid = st["pos"].copy()
    busy = any(fl.plc.bit.get(d.sig(i)["busy"]) for i in range(1, 5))
    link.wait(1.0)
    p_late = link.status()["pos"]
    check("Mat E-stop giua chung: dung truc, D210 = 9, he thong LOI", not busy and st["state"] == 9 and link.status()["sys"] == 9,
          f"D210 = {st['state']}, sys {link.status()['sys']}")
    check("Sau khi dung truc khong chay tiep, chua toi dich", np.array_equal(p_mid, p_late) and np.abs(p_late - segs[-1].addr).any())
    fl.plc.bit["M110"] = True
    link.wait(0.2)
    check("E-stop nha nhung chua RESET: loi van chot", fl.plc.bit.get(f"M{d.M_F_ESTOP}") is True)
    link.reset()
    link.wait(0.2)
    check("RESET xoa loi chot, mat xac nhan goc (can CONFIRM lai)", not fl.plc.bit.get(f"M{d.M_F_ANY}") and not fl.plc.bit.get(f"M{d.M_HOMED}"))

    # 6. STOP
    fl, link, drive = new()
    prime(fl, link, drive, p0)
    link.load(segs, p0, t_run_s=30)
    link.command(d.CMD["RUN"], "RUN")
    link.wait(1.5)
    link.stop()
    link.wait(0.5)
    check("STOP: truc dung, D210 = 0 (can nap lai)", not any(fl.plc.bit.get(d.sig(i)["busy"]) for i in range(1, 5)) and link.status()["state"] == 0)

    # 7. qua thoi gian
    fl, link, drive = new()
    prime(fl, link, drive, p0)
    link.load(segs, p0, t_run_s=1.0)
    link.command(d.CMD["RUN"], "RUN")
    link.wait(2.5)
    check("Qua thoi gian D328: chot loi M128, dung truc", fl.plc.bit.get(f"M{d.M_F_TMO}") and not any(fl.plc.bit.get(d.sig(i)["busy"]) for i in range(1, 5)))

    # 8. heartbeat mat luc dang chay: chay het doan (khong dung giua chung)
    fl, link, drive = new()
    prime(fl, link, drive, p0)
    link.load(segs, p0, t_run_s=30)
    link.command(d.CMD["RUN"], "RUN")
    fl.sleep(3.0)                                        # khong beat
    while fl.plc.bit.get(d.sig(1)["busy"]) or fl.plc.bit.get(d.sig(2)["busy"]):
        fl.sleep(0.2)
    check("Mat heartbeat luc dang chay: chay het quy dao roi moi dung", link.status()["state"] == 3, f"D210 = {link.status()['state']}")

    # 9. chay tay 1 truc + JOG
    fl, link, drive = new()
    prime(fl, link, drive, p0)
    a = 2
    v = d.dev(a)
    link.wr(int(v["d_target"][1:]), qt._dint_words(12000) + qt._dint_words(20000))
    fl.plc.bit[v["m_move"]] = True
    fl.sleep(0.05)
    fl.plc.bit[v["m_move"]] = False
    fl.sleep(2.0)
    pos = i32(fl.plc.g.get(d.buf(a)["md20_pos"], 0), fl.plc.g.get(d.buf(a)["md20_pos"] + 1, 0))
    check("Chay tay ABS truc 2 toi dich", pos == 12000 and not fl.plc.bit.get(d.sig(a)["busy"]), f"Md.20 = {pos}")
    fl.plc.bit[v["m_jogf"]] = True
    link.wr(int(v["d_jog"][1:]), qt._dint_words(3000))
    fl.sleep(1.0)
    check("JOG+ ra Y jog, nha thi dung", fl.plc.bit.get(d.sig(a)["jog_f"]) is True)
    fl.plc.bit[v["m_jogf"]] = False
    fl.sleep(0.1)
    check("Nha nut JOG -> Y jog tat", not fl.plc.bit.get(d.sig(a)["jog_f"]))

    # 9b. loi truc QD75: mot RESET phai du de xoa chot, nap lai va RUN duoc
    fl, link, drive = new()
    prime(fl, link, drive, p0)
    fl.qd._err(fl.plc, 1, 777)                           # loi Axis 2 (vd sai identifier / vuot gioi han mem)
    link.wait(0.3)
    check("Loi truc: chot M126 / M139, D210 = 9", fl.plc.bit.get("M126") and fl.plc.bit.get("M139") and link.status()["state"] == 9)
    link.reset()
    link.wait(1.0)
    check("Mot RESET xoa loi truc (M126, M139, D210 = 0, Cd.5 het ghi)",
          not fl.plc.bit.get("M126") and not fl.plc.bit.get("M139") and link.status()["state"] == 0
          and not fl.plc.bit.get(f"M{d.M_RSTPEND}"), f"M139 = {fl.plc.bit.get('M139')}, D210 = {link.status()['state']}")
    link.confirm_home(p0[drive.axis_order])
    link.load(segs, p0, t_run_s=30)
    check("Sau RESET: nap + RUN duoc chap nhan", reason(lambda: link.command(d.CMD["RUN"])) == 0)
    check("RESET khi dang chay bi tu choi (ly do 4)", reason(lambda: link.command(d.CMD["RESET"])) == 4)
    link.stop()

    # 10. chua gan dau vao an toan (bench_inputs = False): M100 = 0, khong cho chay
    fl, link, drive = new(bench=False)
    link.start()
    link.reset()
    check("Chua gan dau vao an toan: M100 = 0, RUN / CONFIRM bi tu choi", reason(lambda: link.confirm_home(p0[drive.axis_order])) == 1)

    n_ok = sum(ok for _, ok in RESULTS)
    print(f"\nKET LUAN: {n_ok}/{len(RESULTS)} dat")
    return 0 if n_ok == len(RESULTS) else 1


def _no_beat_run(link):
    """Gui RUN ma khong beat (command() tu beat -> goi truc tiep)."""
    ack = link.rd(d.D_ACK)[0]
    seq = ack % 30000 + 1
    link.wr(d.D_CMD, [d.CMD["RUN"], seq])
    link.sleep(0.1)
    res, why = link.rd(d.D_RES, 2)
    if res != d.RES_OK:
        raise Rejected("RUN", why)


if __name__ == "__main__":
    rc = 0
    for VARIANT in (sys.argv[1:] or ["il", "st"]):          # il = toan List; st = ladder + ST
        RESULTS.clear()
        print(f"\n======== BAN '{VARIANT}' ========")
        rc |= main()
    sys.exit(rc)
