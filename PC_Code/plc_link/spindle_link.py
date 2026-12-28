"""Phia PC cua truc spindle (servo MR-J3-10B qua QD75MH4, chuong trinh PLC 08_P_SPINDLE, D500..D533).

    sp = Spindle(link)             # link = plc_job.Link (that) hoac Link(FakeLink.mc) (gia lap)
    sp.configure()                 # ghi toc do, goc luc giac, chu ky, dung sai... tu config.yaml vao D510..D521
    sp.run(3000)                   # quay thuan 3000 v/ph (JOG)
    sp.stop()                      # dung han (cho BUSY tat)
    sp.align()                     # ve dung goc luc giac (chi chieu thuan), cho xong
    sp.turns(5)                    # xoay dung 5 vong thuan o toc do dinh vi (tool_change.rpm)
    sp.tighten(1)                  # siet ren lo G2 toi khi cham gioi han torque (can PLC ban moi, D559 >= 2)

Moi so (don vi / vong, goc, dung sai, toc do) lay tu robot/yaml_cfg.py -> config.yaml. Khong tu y dat hang so o day.
Chua kiem tren thiet bi that: xem docs/22. Lop nay chi noi chuyen qua cung ket noi MC cua Link (PLC chi cho 1 ket noi).
"""
import csv
import math
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "Shared"))
sys.path.insert(0, str(REPO / "PC_Code"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import qd75_defs as d                                   # noqa: E402
import qd75_trajectory as qt                            # noqa: E402
from robot import yaml_cfg                              # noqa: E402
from thread_store import ThreadStore                    # noqa: E402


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
    def __init__(self, link, cfg=None, threads=None):
        """threads: ThreadStore(real=True) khi noi PLC THAT; mac dinh ban trong bo nho (gia lap khong ghi de goc that)."""
        self.link = link
        self.cfg = cfg or yaml_cfg.load()
        self.threads = threads or ThreadStore()
        self.last_units = None                           # goc (don vi) cua lan siet theo torque gan nhat trong phien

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

    # ---- siet ren theo torque ----
    def has_tighten(self):
        return self.link.rd(d.SP_D_VER)[0] >= 2

    def need_tighten(self):
        """Goi TRUOC khi robot chay: PLC ban cu khong co lenh TIGHTEN thi dung ngay, khong de hong giua chung trong lo ga."""
        if not self.has_tighten():
            raise SpindleError(f"PLC chua co lenh siet theo torque (D{d.SP_D_VER} = 0): nap 08_P_SPINDLE.st ban moi vao GX Works2, "
                               "hoac dat tool_change.tighten_mode = turns (siet theo so vong)")

    def _tq(self):
        """-> dict torque (%), dinh (%), pha, ket qua, vong that tu luc bat dau siet."""
        w = self.link.rd(d.SP_D_TPH, d.SP_D_TPOS1 + 2 - d.SP_D_TPH)
        g = lambda a: w[a - d.SP_D_TPH]                                              # noqa: E731
        i32 = lambda a: (g(a) & 0xFFFF) | (_s16(g(a + 1)) << 16)                     # noqa: E731
        return dict(phase=g(d.SP_D_TPH), res=g(d.SP_D_TRES), tq=_s16(g(d.SP_D_TQ)) / 10.0, peak=_s16(g(d.SP_D_TPEAK)) / 10.0,
                    droop=_s16(g(d.SP_D_TDROOP)), turns=(i32(d.SP_D_TPOS1) - i32(d.SP_D_TPOS0)) / d.SP_UPR)

    def tighten(self, k, timeout=60.0, log=None):
        """Siet ren mui lo k (0..3) toi khi cham gioi han torque; PLC tu dung, lui het luc ep. Xong: D514 = goc moi, M463 = 1 (robot duoc nhac).
        Cham som / het vong ma chua cham / con ket -> SpindleError, M463 van 0 (PLC khong cho robot nhac). -> dict(units, turns, peak)."""
        tc, lk = self.cfg.tool_change, self.link
        lo, hi = tc.tighten_window(k)
        self.need_tighten()
        lk.wr(d.SP_D_DIST, _w32(int(round(hi * d.SP_UPR))))
        lk.wr(d.SP_D_TLIM, [int(tc.tighten_torque_pct), tc.TIGHTEN_HOLD, int(round(tc.tighten_relax_deg * d.SP_UPR / 360.0))])
        self.threads.start(k)
        rows, t0 = [], lk.now()
        try:
            self._cmd(d.SP_CMD["TIGHTEN"], "TIGHTEN")
        except SpindleRejected:
            self.threads.drop(k)                                 # PLC khong nhan: truc chua quay
            raise
        try:
            while True:
                lk.check_cancel()
                lk.beat()
                st, m = self.status(), self._tq()
                rows.append((round(lk.now() - t0, 3), round(m['turns'], 3), m['tq'], m['droop']))
                if st["state"] in (0, 9):
                    break
                if lk.now() - t0 > timeout:
                    raise TimeoutError(f"spindle: qua {timeout:g} s cho siet ren")
                lk.sleep(lk.poll)
            m = self._tq()                                       # doc lai sau khi PLC bao xong
            info = f"{m['turns']:.2f} vong that, dinh torque {m['peak']:.0f} % (gioi han {tc.tighten_torque_pct:g} %)"
            if log:
                log(f"  [siet ren G{k + 1}] {info}; ket qua PLC: {d.SP_TRES.get(m['res'], m['res'])}")
            tail = f" ({info}). Mui con trong lo ga, robot khong nhac: dung \"Rut an toan\" > \"Nha ren tai cho\", roi kiem ren / nguong torque."
            if st["state"] == 9 or m['res'] not in (1, 2):
                raise SpindleError(f"siet ren G{k + 1}: {d.SP_TRES.get(m['res'], '?') if m['res'] else 'dung giua chung'}, D505 = {st['state']}" + tail)
            if m['res'] == 2:
                raise SpindleError(f"siet ren G{k + 1}: het {hi:g} vong ma CHUA CHAT (khong bat ren, tuot, hoac so vong dat thap)" + tail)
            if m['turns'] < lo:
                raise SpindleError(f"siet ren G{k + 1}: cham torque SOM, truoc {lo:g} vong (cheo ren, ep qua sau, ket, hoac nguong torque qua thap)" + tail)
            units = lk.rd(d.SP_D_TANG)[0]
            self._hold_angle(units)
        except BaseException:
            try:
                self.threads.put(k, state='loi', turns=round(self._tq()['turns'], 3))
            except Exception:                                    # noqa: BLE001  (mat ket noi: con 'dang_siet', cung chan nha tu dong)
                pass
            raise
        finally:
            self._save_trace(k, rows, log)
        self.last_units = units
        self.threads.put(k, state='ok', units=units, turns=round(m['turns'], 3), peak_pct=m['peak'], limit_pct=tc.tighten_torque_pct)
        return dict(units=units, turns=m['turns'], peak=m['peak'])

    def _hold_angle(self, units):
        """Nhan goc dang dung lam goc can (D514, chu ky 1 vong) roi ALIGN de xoa M466. ALIGN chi quay thuan: lech qua dung sai se siet them
        gan 1 vong, nen kiem D506 TRUOC khi gui."""
        lk, tol = self.link, self.cfg.spindle.tol_units
        lk.wr(d.SP_D_OFFSET, [int(units), d.SP_UPR, tol])
        lk.sleep(0.1)
        e = _s16(self.status()["err_units"])
        if abs(e) > tol // 2:
            raise SpindleError(f"goc spindle troi {e} don vi sau khi dung: KHONG gui ALIGN (se quay them gan 1 vong)")
        self.align()

    def _save_trace(self, k, rows, log=None):
        """Vet torque theo thoi gian de chon nguong. Chi ghi khi noi PLC that; loi ghi khong anh huong viec chay."""
        if not self.threads.real or not rows:
            return
        try:
            p = REPO / "PC_Code" / "logs" / "siet_ren"
            p.mkdir(parents=True, exist_ok=True)
            f = p / f"G{k + 1}_{time.strftime('%Y%m%d_%H%M%S')}.csv"
            with open(f, "w", newline="", encoding="utf-8") as h:
                w = csv.writer(h)
                w.writerow(("t_s", "vong_that", "torque_pct", "do_lech_don_vi"))
                w.writerows(rows)
            if log:
                log(f"  vet torque: {f}")
        except OSError:
            pass

    def release_offset(self, k):
        """Goc can (do) de nha mui lo k: goc da luu neu siet theo torque, None = tinh tu config (siet theo so vong). Khong chac -> SpindleError."""
        if self.threads.err:
            raise SpindleError(self.threads.err + ": thao mui bang tay, roi xoa file do")
        r = self.threads.get(k)
        if r is None:
            return None
        if r.get('state') != 'ok':
            raise SpindleError(f"lan siet ren G{k + 1} gan nhat chua xong / loi ({r.get('time', '?')}): khong chac goc spindle, KHONG nha tu dong. "
                               "Dung \"Nha ren tai cho\" neu mui con trong lo ga, hoac thao mui bang tay")
        return r['units'] * 360.0 / d.SP_UPR

    def release_revs(self, k, revs):
        """So vong nha: nhu config; siet theo torque ma quay nhieu hon thi = vong that + 0,5 lam tron LEN (cung quy tac ToolChange.thread)."""
        r = self.threads.get(k) or {}
        t = float(r.get('turns') or 0)
        return max(int(revs), math.ceil(t + 0.5 - 0.02)) if t > 0 else int(revs)      # 0,02: sai so doc vi tri + goc noi

    def unscrew_here(self, k, log=print):
        """Sau khi siet loi: robot dung yen o diem ep, nha ren nguoc so vong nguyen tai cho (khong doi goc cuoi)."""
        revs = self.release_revs(k, self.cfg.tool_change.thread(k)[2])
        if self.status()["state"] == 9:
            self.reset()
        self.configure()                                         # toc do, dung sai, thoi gian
        self._hold_angle(self.status()["angle"])
        self.threads.put(k, state='loi', turns=(self.threads.get(k) or {}).get('turns', 0))
        log(f"  nha ren G{k + 1}: {revs} vong nguoc tai cho")
        self.turns(revs, forward=False)
        self.threads.drop(k)
        return revs

    def reset(self):
        self._cmd(d.SP_CMD["RESET"], "RESET")
        return self._wait_state(0, 5.0, "reset")

    def rack_mode(self, on):
        """D520 = 1 khi robot sap vao cum ga: PLC chi cho robot RUN khi spindle dung + can goc (WHY 14)."""
        self.link.wr(d.SP_D_RACKREQ, [1 if on else 0])
