"""Doc trang thai loi chot va gui RESET robot toi PLC (xoa M120..M128 / M139 khi nguyen nhan da het).

    python tools\\plc_reset.py --check          chi DOC (khong ghi gi): M120..M128, M139, D210, D212..D215, D324, D325, Y021, Md.26
    python tools\\plc_reset.py                  hoi 'yes' roi gui 1 lenh RESET robot toi PLC THAT, doc lai
    python tools\\plc_reset.py --sim            tu kiem tren PLC gia (khong noi thiet bi)

PLC chi cho 1 ket noi MC: dong GX Works2 monitor / GUI 'PLC that' truoc. Tool CHI gui RESET (khong chuyen dong). Tu choi gui neu M110 / M111 chua = 1
(ep bang Device Test truoc) hoac robot dang chay quy dao. Logic o plc_link/robot_reset.py.
"""
import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "plc_link"))
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "PLC_Simulation"))
import robot_reset as rr                                    # noqa: E402
from plc_job import Link                                    # noqa: E402
import run_confirm as rc                                    # noqa: E402  (cau hoi 'yes' dung chung)


def open_sim():
    import qd75_trajectory as qt
    from fake_plc import FakeLink
    drive = qt.load_drive()
    fl = FakeLink(drive, variant="st")
    return Link(fl.mc, drive, sleep=fl.sleep, now=lambda: fl.t), fl, (lambda: None)


def open_real(ip, port):
    from plc_comm import QPlc
    plc = QPlc(ip, port)
    plc.connect()
    return Link(plc.plc), plc, plc.close


def main(argv=None):
    sys.stdout.reconfigure(errors="replace")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--check", action="store_true", help="chi doc, khong gui RESET")
    ap.add_argument("--sim", action="store_true", help="dung PLC gia (tu kiem)")
    ap.add_argument("--ip", default=None)
    ap.add_argument("--port", type=int, default=None)
    ap.add_argument("--yes", action="store_true", help="bo qua cau hoi 'yes' (chi dung khi tu dong hoa)")
    a = ap.parse_args(argv)

    if a.sim:
        link, fl, close = open_sim()
        fl.plc.bit["M110"] = False                                  # tao tinh huong chot: E-stop / cua mat roi ep lai
        fl.plc.bit["M111"] = False
        link.sleep(0.2)
        fl.plc.bit["M110"] = True
        fl.plc.bit["M111"] = True
        link.sleep(0.2)
        print("[PLC GIA] da tao chot E-stop / cua roi ep M110, M111 = 1")
    else:
        import plc_comm
        link, _plc, close = open_real(a.ip or plc_comm.PLC_IP, a.port or plc_comm.PLC_PORT)
        print("[PLC THAT] da noi")
    try:
        s = rr.read_state(link.mc)
        print("--- TRUOC ---\n" + rr.format_state(s))
        if a.check:
            return 0
        why = rr.check_before(s)
        if why:
            print("\nKHONG gui RESET: " + why)
            return 2
        if not a.sim and not a.yes:
            if not rc.ask_yes("\nGui RESET robot toi PLC THAT (chi xoa chot loi, khong chuyen dong)."):
                print("Da huy.")
                return 1
        out = rr.reset_robot(link)
        print("\n--- SAU ---\n" + rr.format_state(out["after"]))
        print("\n" + out["msg"])
        return 0 if out["ok"] else 3
    finally:
        close()


if __name__ == "__main__":
    sys.exit(main())
