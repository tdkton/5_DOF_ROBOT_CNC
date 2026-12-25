"""Phia PC cua truc spindle (servo MR-J3-10B qua QD75MH4, chuong trinh PLC 08_P_SPINDLE, D500..D533).

    sp = Spindle(link)             # link = plc_job.Link (that) hoac Link(FakeLink.mc) (gia lap)
    sp.configure()                 # ghi toc do, goc luc giac, chu ky, dung sai... tu config.yaml vao D510..D521
    sp.run(3000)                   # quay thuan 3000 v/ph (JOG)
    sp.stop()                      # dung han (cho BUSY tat)
    sp.align()                     # ve dung goc luc giac (chi chieu thuan), cho xong
    sp.turns(5)                    # xoay dung 5 vong thuan o toc do dinh vi (tool_change.rpm)

Moi so (don vi / vong, goc, dung sai, toc do) lay tu robot/yaml_cfg.py -> config.yaml. Khong tu y dat hang so o day.
Chua kiem tren thiet bi that: xem docs/22. Lop nay chi noi chuyen qua cung ket noi MC cua Link (PLC chi cho 1 ket noi).
"""
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "Shared"))
sys.path.insert(0, str(REPO / "PC_Code"))
import qd75_defs as d                                   # noqa: E402
import qd75_trajectory as qt                            # noqa: E402
from robot import yaml_cfg                              # noqa: E402


class SpindleRejected(RuntimeError):
    def __init__(self, cmd, why):
        super().__init__(f"PLC tu choi lenh spindle {cmd}: ly do {why} - {d.SP_WHY.get(why, '?')}")
        self.why = why


class SpindleError(RuntimeError):
    pass


def _s16(x):
    x = int(x) & 0xFFFF
    return x - 0x10000 if x >= 0x8000 else x


def _w32(x):
    return qt._dint_words(int(x))


class Spindle:
    def __init__(self, link, cfg=None):
        self.link = link
        self.cfg = cfg or yaml_cfg.load()

    # ---- co ban ----
    def _cmd(self, code, name, timeout=2.0):
        lk = self.link
        ack = lk.rd(d.SP_D_ACK)[0]
        seq = ack % 30000 + 1
        lk.wr(d.SP_D_CMD, [code, seq])
        t_end = lk.now() + timeout
        while lk.now() < t_end:
            lk.beat()
            if lk.rd(d.SP_D_ACK)[0] == seq:
                res, why = lk.rd(d.SP_D_RES, 2)
                if res != d.RES_OK:
                    raise SpindleRejected(name, why)
                return
            lk.sleep(lk.poll)
        raise TimeoutError(f"PLC khong ack lenh spindle {name} (D{d.SP_D_ACK} != {seq}): 08_P_SPINDLE da nap va dang RUN chua?")

    def status(self):
        # servo = Md.26 do PLC chep sang D523 (21 = Servo OFF, 20 = servo chua noi / mat nguon, -1 = loi)
        lk = self.link
        w = lk.rd(d.SP_D_STATE, 3)
        return dict(state=w[0], err_units=w[1], angle=w[2] & 0xFFFF,
                    aligned=bool(lk.mc.batchread_bitunits(f"M{d.M_SP_ALIGNED}", 1)[0]),
                    why=lk.rd(d.SP_D_WHY)[0], servo=_s16(lk.rd(d.SP_D_SVST)[0]),
                    need_align=bool(lk.mc.batchread_bitunits(f"M{d.M_SP_NEEDAL}", 1)[0]))

    def servo_on(self):
        """True neu servo spindle da ON (Md.26 do PLC chep sang D523 khac 21 = Servo OFF va 20 = servo chua noi / mat nguon)."""
        return self.status()["servo"] not in (20, 21)

    def wait_servo_on(self, timeout=10.0):
        """Cho servo ON truoc lenh dau (PLC tu bat Y1 + Cd.100 = 0 sau khi RUN; tren may that can thoi gian). Het gio -> SpindleError.
        Khong cho khi servo bao loi (-1): de lenh sau bi PLC tu choi co ly do (WHY 5)."""
        lk = self.link
        t_end = lk.now() + timeout
        while True:
            lk.check_cancel()
            lk.beat()
            sv = self.status()["servo"]
            if sv not in (20, 21):
                return sv
            if lk.now() >= t_end:
                raise SpindleError(f"spindle: servo chua ON sau {timeout:g} s (Md.26 = {sv}: {d.SP_MD26.get(sv, '?')}). "
                                   f"Kiem M100 / X020 / nguon servo / Y021 (docs/22 muc 6.3, docs/28 buoc 3)")
            lk.sleep(lk.poll)

    def _wait_state(self, want, timeout, name):
        lk = self.link
        t_end = lk.now() + timeout
        while lk.now() < t_end:
            lk.check_cancel()
            lk.beat()
            st = self.status()
            if st["state"] == 9:
                raise SpindleError(f"spindle bao LOI (D{d.SP_D_STATE} = 9) khi {name}; sai so can {st['err_units']} don vi. Can RESET.")
            if st["state"] == want:
                return st
            lk.sleep(lk.poll)
        raise TimeoutError(f"spindle: qua {timeout:g} s cho {name}")

    # ---- cau hinh ----
    def configure(self, pos_rpm=None, run_rpm=None, timeout_s=None, offset_deg=None):
        """Ghi tham so tu config.yaml. pos_rpm: toc do dinh vi (can goc / xoay N vong); run_rpm: toc do JOG.
        offset_deg: goc can (D514) thay cho spindle.hex_offset_deg (vd. goc luc rut mui khi nap 5,5 vong)."""
        sp, tc = self.cfg.spindle, self.cfg.tool_change
        if sp.units_per_rev != d.SP_UPR:
            raise SpindleError(f"config.yaml spindle.units_per_rev = {sp.units_per_rev} khac Shared/qd75_defs.py SP_UPR = {d.SP_UPR} "
                               f"(PLC da sinh theo SP_UPR; Pr.2 / Pr.3 trong GX Works2 cung phai khop)")
        if pos_rpm is None:
            pos_rpm = tc.rpm
        if run_rpm is None:
            run_rpm = self.cfg.drilling.default_rpm
        if timeout_s is None:
            timeout_s = 60.0
        lk = self.link
        lk.wr(d.SP_D_SPEED, _w32(sp.rpm_to_units_s(run_rpm)))
        off = sp.offset_units if offset_deg is None else int(round(sp.deg_to_units(offset_deg % sp.index_deg))) % sp.period_units
        lk.wr(d.SP_D_OFFSET, [off, sp.period_units, sp.tol_units])
        lk.wr(d.SP_D_POSSPD, _w32(sp.rpm_to_units_s(pos_rpm)))
        lk.wr(d.SP_D_TIMEOUT, [int(round(timeout_s * 10))])

    # ---- lenh ----
    def run(self, rpm, forward=True):
        """Quay JOG. rpm bi gioi han boi spindle.max_rpm (config.yaml)."""
        sp = self.cfg.spindle
        if rpm > sp.max_rpm:
            raise SpindleError(f"{rpm:g} v/ph vuot spindle.max_rpm = {sp.max_rpm:g} (config.yaml)")
        self.link.wr(d.SP_D_SPEED, _w32(sp.rpm_to_units_s(rpm)))
        fwd = forward == sp.forward_is_positive
        self._cmd(d.SP_CMD["RUN_F"] if fwd else d.SP_CMD["RUN_R"], "RUN_F" if fwd else "RUN_R")

    def stop(self, wait=True, timeout=10.0):
        self._cmd(d.SP_CMD["STOP"], "STOP")
        if wait:
            return self._wait_state(0, timeout, "dung")

    def align(self, timeout=30.0):
        """Ve goc luc giac (chi chieu thuan). Chi goi khi spindle da dung."""
        self._cmd(d.SP_CMD["ALIGN"], "ALIGN")
        st = self._wait_state(0, timeout, "can goc")
        if not st["aligned"]:
            raise SpindleError(f"sau ALIGN spindle chua vao dung sai (sai so {st['err_units']} don vi)")
        return st

    def turns(self, revs, forward=True, timeout=60.0):
        """Xoay dung `revs` vong (so nguyen). forward=True: chieu THUAN (siet)."""
        n = int(round(revs))
        if abs(revs - n) > 1e-9 or n < 1:
            raise SpindleError(f"so vong phai nguyen duong, nhan {revs}")
        sp = self.cfg.spindle
        sign = 1 if (forward == sp.forward_is_positive) else -1
        self.link.wr(d.SP_D_DIST, _w32(sign * n * sp.units_per_rev))
        self._cmd(d.SP_CMD["TURNS"], "TURNS")
        st = self._wait_state(0, timeout, f"xoay {n} vong")
        if not st["aligned"]:
            raise SpindleError(f"sau xoay {n} vong goc luc giac lech (sai so {st['err_units']} don vi)")
        return st

    def reset(self):
        self._cmd(d.SP_CMD["RESET"], "RESET")
        return self._wait_state(0, 5.0, "reset")

    def rack_mode(self, on):
        """D520 = 1 khi robot sap vao cum ga: PLC chi cho robot RUN khi spindle dung + can goc (WHY 14)."""
        self.link.wr(d.SP_D_RACKREQ, [1 if on else 0])
