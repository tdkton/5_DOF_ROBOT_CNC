"""Kiem thu robot_reset (doc trang thai + RESET robot) tren PLC GIA. Khong noi PLC that.

    python tools\\test_plc_reset.py
"""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
for _p in (HERE.parents[1] / "Shared", HERE.parent, HERE.parent / "plc_link", HERE.parents[1] / "PLC_Simulation"):
    sys.path.insert(0, str(_p))
import qd75_defs as d                                       # noqa: E402
import qd75_trajectory as qt                                # noqa: E402
import robot_reset as rr                                    # noqa: E402
from fake_plc import FakeLink                               # noqa: E402
from plc_job import Link                                    # noqa: E402

RES = []


def check(name, ok, detail=""):
    RES.append(bool(ok))
    print(("DAT  " if ok else "LOI  ") + name + (f": {detail}" if detail else ""))


def new():
    drive = qt.load_drive()
    fl = FakeLink(drive, variant="st")
    link = Link(fl.mc, drive, sleep=fl.sleep, now=lambda: fl.t)
    link.start()
    link.sleep(0.3)
    return fl, link


def main():
    sys.stdout.reconfigure(errors="replace")
    # 1. khong co loi: read_state doc dung, RESET van chap nhan, M139 = 0
    fl, link = new()
    s = rr.read_state(link.mc)
    check("read_state: M110 = M111 = M116 = 1 (ep ban thu), M139 = 0, servo ON, Md.26 khac 21 / 20",
          s["m110"] and s["m111"] and s["m116"] and not s["m139"] and s["y_servo_on"] and s["md26"] not in (20, 21), rr.format_state(s).splitlines()[0])
    # 2. chot E-stop + cua roi ep lai 1: M139 = 1, servo OFF, RESET xoa
    fl.plc.bit["M110"] = False
    fl.plc.bit["M111"] = False
    link.wait(0.3)
    fl.plc.bit["M110"] = True
    fl.plc.bit["M111"] = True
    link.wait(0.3)
    s = rr.read_state(link.mc)
    check("Chot M120 / M121 giu sau khi ep M110 / M111 lai len 1: M139 = 1, Y021 = 0, Md.26 = 21",
          s["latch"][120] and s["latch"][121] and s["m139"] and not s["y_servo_on"] and s["md26"] == 21, f"M120={s['latch'][120]} M121={s['latch'][121]} Y021={s['y_servo_on']} Md26={s['md26']}")
    out = rr.reset_robot(link, wait_s=1.0)
    a = out["after"]
    check("reset_robot: gui RESET, M120 / M121 / M139 = 0, Y021 = 1, Md.26 khac 21 / 20", out["sent"] and out["ok"] and not a["m139"] and a["y_servo_on"] and a["md26"] not in (20, 21), out["msg"])
    # 3. M110 / M111 = 0: khong gui, khong ghi D320
    fl, link = new()
    fl.plc.bit["M110"] = False
    link.wait(0.3)
    d320 = fl.plc.w.get(d.D_CMD, 0)
    out = rr.reset_robot(link, wait_s=0.5)
    check("M110 = 0: KHONG gui RESET (khong ghi D320), thong bao ly do", not out["sent"] and not out["ok"] and "M110" in out["msg"] and fl.plc.w.get(d.D_CMD, 0) == d320, out["msg"])
    # 4. robot dang chay quy dao (D210 = 2): khong gui
    fl, link = new()
    link.wr(d.D_STATUS[1:], [2])
    out = rr.reset_robot(link, wait_s=0.5)
    check("D210 = 2 (robot dang chay): KHONG gui RESET", not out["sent"] and "dang chay" in out["msg"], out["msg"])
    # 5. nguyen nhan con (M110 van 0 sau khi da chot ma ep ON roi lai OFF luc RESET) khong test o day; kiem nguyen nhan con la alarm driver
    fl, link = new()
    fl.plc.bit["M112"] = True                                       # alarm driver truc 1 (con nguyen nhan)
    link.wait(0.3)
    out = rr.reset_robot(link, wait_s=1.0)
    check("Alarm driver truc 1 con ON: RESET da gui nhung M139 van = 1, thong bao nguyen nhan M122", out["sent"] and not out["ok"] and "M122" in out["msg"], out["msg"])
    n = sum(RES)
    print(f"\nKET LUAN: {n}/{len(RES)} dat")
    return 0 if n == len(RES) else 1


if __name__ == "__main__":
    sys.exit(main())
