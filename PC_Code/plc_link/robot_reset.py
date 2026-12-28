"""Doc trang thai loi chot + gui RESET robot (D320 = 4) toi PLC V2. Dung chung cho tools/plc_reset.py va nut 'Reset robot' trong GUI.

Vi sao can: bit M120 (E-stop) / M121 (cua mo) CHOT khi M110 / M111 tung = 0 (IO_MAP chua gan nen luc cap dien chung = 0), dung ep M110 / M111 len 1 cung
khong xoa chot. Chot chi xoa bang lenh RESET robot khi nguyen nhan da het (06_P_FAULT). Khi M139 = 1 thi Y021 (Servo ON spindle) tat va PLC tu choi
lenh quay spindle (WHY 2).

reset_robot() CHI gui 1 lenh RESET (xung), KHONG gui lenh chuyen dong. Tu choi gui (khong ghi gi) neu M110 / M111 chua = 1 hoac robot dang chay quy dao.
Chua thu tren PLC that ngoai 1 lan chay tay 2026-12-17 (xem docs/20); tren PLC gia da kiem: tools/test_plc_reset.py.
"""
import sys
from pathlib import Path

_SHARED = Path(__file__).resolve().parents[2] / "Shared"
if str(_SHARED) not in sys.path:
    sys.path.insert(0, str(_SHARED))
import qd75_defs as d                                       # noqa: E402
from plc_job import Rejected                                # noqa: E402

LATCH_NAMES = {120: "E-stop", 121: "cua mo", 122: "alarm driver 1", 123: "alarm driver 2", 124: "alarm driver 3",
               125: "alarm driver 4", 126: "loi truc QD75", 128: "qua thoi gian chay",
               d.M_STOPLATCH: "nut STOP cung"}      # M323: khong vao M139; chuong trinh PLC cu khong co -> luon 0
MD26_TXT = {0: "cho (standby)", 1: "dung", 3: "JOG", 8: "dinh vi", 20: "servo chua noi / mat nguon", 21: "Servo OFF", -1: "loi"}


def _s16(x):
    x = int(x) & 0xFFFF
    return x - 0x10000 if x >= 0x8000 else x


def read_state(mc):
    """Chi DOC. Tra dict: bit M, trang thai D, X / Y cua QD75MH4. mc: pymcprotocol.Type3E hoac MC gia lap."""
    bit = lambda dev: int(mc.batchread_bitunits(dev, 1)[0])                 # noqa: E731
    word = lambda dev, n=1: [int(v) for v in mc.batchread_wordunits(dev, n)]  # noqa: E731
    sig = d.sp_sig()
    latch = {m: bit(f"M{m}") for m in LATCH_NAMES}
    st = word(d.D_STATUS, 6)                                              # D210 trang thai, D211 doan, D212..D215 loi truc 1..4
    return dict(
        latch=latch,
        m100=bit(f"M{d.M_SAFE}"), m103=bit(f"M{d.M_HBLOST}"), m110=bit(f"M{d.M_IN_ESTOP}"), m111=bit(f"M{d.M_IN_DOOR}"),
        m116=bit(f"M{d.M_IO_OK}"), m139=bit(f"M{d.M_F_ANY}"), m217=bit("M217"),
        d210=st[0], axis_err=st[2:6], d324=word(f"D{d.D_WHY}")[0], d325=word(f"D{d.D_SYS}")[0],
        md26=_s16(word(f"D{d.SP_D_SVST}")[0]), x_ready=bit(sig["ready"]), y_plc_ready=bit(sig["plc_ready"]), y_servo_on=bit(sig["servo_on"]))


def format_state(s):
    lat = ", ".join(f"M{m} {LATCH_NAMES[m]}" for m, v in s["latch"].items() if v) or "khong chot nao"
    return (f"M139 (loi chot) = {s['m139']}   [chot dang ON: {lat}]\n"
            f"M100 = {s['m100']}  M110 (E-stop OK) = {s['m110']}  M111 (cua dong) = {s['m111']}  M116 = {s['m116']}  M103 (mat heartbeat) = {s['m103']}\n"
            f"D210 = {s['d210']}  D212..D215 = {s['axis_err']}  M217 = {s['m217']}  D324 = {s['d324']}  D325 = {s['d325']}\n"
            f"QD75MH4: X020 READY = {s['x_ready']}  Y020 PLC READY = {s['y_plc_ready']}  Y021 Servo ON = {s['y_servo_on']}  "
            f"Md.26 (D{d.SP_D_SVST}) = {s['md26']} ({MD26_TXT.get(s['md26'], '?')})")


def check_before(s):
    """Tra ve None neu duoc phep gui RESET, nguoc lai chuoi ly do (KHONG ghi gi)."""
    if s["d210"] == 2:
        return "robot dang chay quy dao (D210 = 2): khong RESET luc dang chay"
    if not (s["m110"] and s["m111"]):
        return ("M110 (E-stop OK) hoac M111 (cua dong) dang = 0: ep chung len 1 (Device Test) roi moi RESET; "
                "neu khong chot E-stop / cua se bi dat lai ngay")
    return None


def motion_block(s):
    """[ly do] KHONG duoc cho robot chuyen dong (rong = duoc), tu read_state. Dung TRUOC khi chay ma khong gui RESET (JOG, rut an toan):
    RESET xoa chot loi, phai do nguoi van hanh lam rieng sau khi biet nguyen nhan."""
    bad = []
    lat = [f"M{m} {LATCH_NAMES[m]}" for m, v in s["latch"].items() if v]
    if s["m139"] or lat:
        bad.append("dang co loi chot (" + (", ".join(lat) or "M139") + "): tim nguyen nhan, xu ly, tu RESET robot roi moi chay")
    if any(s["axis_err"]):
        bad.append(f"QD75 bao loi truc D212..D215 = {s['axis_err']}: xu ly truoc")
    if not (s["m100"] and s["m110"] and s["m111"]):
        bad.append("mat an toan (M100 / M110 / M111 = 0)")
    if s["d325"] != 3:
        bad.append(f"D325 = {s['d325']} ({d.SYS.get(s['d325'], '?')}), can 3. Mat xac nhan goc khi robot KHONG o goc: khong xac nhan bua, "
                   "dua robot ve goc bang tay")
    if s["d210"] == 2:
        bad.append("robot dang chay quy dao (D210 = 2)")
    return bad


def reset_robot(link, wait_s=1.5):
    """Gui 1 lenh RESET robot qua plc_job.Link `link` roi doc lai. Tra dict(sent, ok, msg, before, after).
    ok = M139 = 0 sau RESET. Khong nem ngoai le khi PLC tu choi: ghi vao msg."""
    mc = link.mc
    before = read_state(mc)
    out = dict(sent=False, ok=False, msg="", before=before, after=None)
    why = check_before(before)
    if why:
        out["msg"] = "KHONG gui RESET: " + why
        return out
    link.start()                                            # giu heartbeat (PLC tu choi lenh khi mat heartbeat)
    try:
        link.reset()
        out["sent"] = True
    except Rejected as e:
        out["msg"] = f"PLC TU CHOI RESET: ly do {e.why} - {d.WHY.get(e.why, '?')}"
    except TimeoutError as e:
        out["msg"] = f"PLC khong ack RESET: {e}"
    if out["sent"]:
        link.wait(wait_s)                                    # chot xoa trong ~5 xung 0,1 s; giu heartbeat
    after = read_state(mc)
    out["after"] = after
    if out["sent"]:
        if after["m139"] == 0 and not after["latch"][d.M_STOPLATCH]:
            sv = "Servo ON" if (after["y_servo_on"] and after["md26"] not in (20, 21)) else "Servo CHUA ON"
            out["ok"] = True
            out["msg"] = f"RESET xong: M139 = 0, Y021 = {after['y_servo_on']}, Md.26 = {after['md26']} ({sv})"
        else:
            still = ", ".join(f"M{m} {LATCH_NAMES[m]}" for m, v in after["latch"].items() if v) or "khong ro"
            out["msg"] = f"RESET da gui nhung con chot (M139 = {after['m139']}) (nguyen nhan con: {still}). Xu ly nguyen nhan roi RESET lai"
    return out
