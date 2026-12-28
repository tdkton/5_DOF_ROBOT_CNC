"""PLC gia lap day du: ladder that (il_sim chay cac file gen_plc.py sinh) + QD75D4 gia lap + giao dien MC protocol.

  link = FakeLink()             # nap ladder/01..07, QD75 gia lap (xung theo qd75_sim), dau vao an toan ep ON (che do ban thu)
  link.mc                       # co batchread/batchwrite_wordunits/bitunits giong pymcprotocol -> dung duoc voi plc_job.py
  link.sleep(s)                 # tien dong ho mo phong s giay (quet PLC + QD75), thay cho time.sleep

QD75 gia lap CHI mo hinh phan can cho kiem chung logic: start -> doc positioning data -> chay -> BUSY / Md.20 / loi.
Khong mo hinh S-curve that, OPR, M code, ... Xem Mitsubishi_Code/QD75D4_Cau_Hinh.md.
"""
import struct
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent                 # PLC_Simulation
REPO = HERE.parent
sys.path.insert(0, str(REPO / "Shared"))              # qd75_defs.py
sys.path.insert(0, str(HERE))
import qd75_defs as d                                  # noqa: E402
from il_sim import PLC, i16, i32                       # noqa: E402
import qd75_sim                                        # noqa: E402

PLC_CODE = REPO / "Mitsubishi_Code"                         # chuong trinh PLC that (ladder/, st/)
LADDER = PLC_CODE / "ladder"
FILES = ["01_P_IN", "02_P_SAFE", "03_P_CMD", "04_P_TRAJ", "05_P_MANUAL", "06_P_FAULT", "07_P_OUT"]


def load_programs(variant="il"):
    """variant 'il' = ladder/*.txt (toan List); 'st' = ladder_st/ (ladder + ST, theo thu tu ten file)."""
    folder = PLC_CODE / ("ladder" if variant == "il" else "st")
    progs = []
    for f in sorted(folder.iterdir()):
        if f.suffix == ".txt":
            progs.append(f.read_text(encoding="utf-8"))
        elif f.suffix == ".st":
            progs.append(("ST", f.read_text(encoding="utf-8")))
    return progs


class FakeQD75:
    def __init__(self, pr8_axis, acc_ms=1000.0, strict_ref_speed=True):
        self.pr8 = np.asarray(pr8_axis, float)
        self.acc_s = acc_ms / 1000.0
        self.pos = np.zeros(4)
        self.run = None                       # dict(axes, p, i, ms)
        self.prev_start = [False] * 4
        self.prev_stop = [False] * 4
        self.log = []

    # --- bo nho dem ---
    @staticmethod
    def _g32(g, a):
        return i32(g.get(a, 0), g.get(a + 1, 0))

    @staticmethod
    def _put32(g, a, v):
        lo, hi = struct.unpack("<HH", struct.pack("<i", int(v)))
        g[a], g[a + 1] = lo, hi

    def _err(self, plc, i, code):
        plc.bit[d.sig(i + 1)["err"]] = True
        plc.g[d.buf(i + 1)["md23_err"]] = code
        self.log.append(f"loi truc {i + 1}: {code}")

    def _begin(self, plc, i):
        g, b = plc.g, d.buf(i + 1)
        n = i16(g.get(b["cd3_start_no"], 0))
        if not 1 <= n <= 600:
            return self._err(plc, i, 501)
        rows, k, axes = [], n, {i}
        while k <= 600:
            ba = d.data_addr(i + 1, k)
            ident = g.get(ba, 0)
            ctrl, pat = (ident >> 8) & 0xFF, ident & 3
            spd = self._g32(g, ba + d.OFF_SPEED)
            if spd <= 0:
                return self._err(plc, i, 502)
            tgt = self.pos.copy() if not rows else np.array(rows[-1][2], float)
            if ctrl == d.CTRL_ABS1:
                tgt[i] = self._g32(g, ba + d.OFF_ADDR)
            elif ctrl == d.CTRL_ABS4:
                axes = {0, 1, 2, 3}
                tgt = np.array([self._g32(g, d.data_addr(j + 1, k) + d.OFF_ADDR) for j in range(4)], float)
            else:
                return self._err(plc, i, 503)
            rows.append((ident, spd, tgt))
            if pat == 0:
                break
            k += 1
        st = qd75_sim.Stage(np.array([r[0] for r in rows]), np.array([r[1] for r in rows]),
                            np.array([r[2] for r in rows]).astype(np.int64))
        t, p, *_ = qd75_sim.emulate(st, self.pos.astype(np.int64), self.pr8[i], self.acc_s, 1e-3, ref=i)
        self.run = dict(axes=axes, p=p, ms=0.0, n=len(p), ref=i)
        for j in axes:
            plc.bit[d.sig(j + 1)["busy"]] = True

    def step(self, plc, ms):
        g, bit = plc.g, plc.bit
        bit[d.sig(1)["ready"]] = bool(bit.get(d.sig(1)["plc_ready"], False))
        for i in range(4):
            s, b = d.sig(i + 1), d.buf(i + 1)
            y = bool(bit.get(s["start"], False))
            if y and not self.prev_start[i]:
                if not bit.get(s["ready"]):
                    pass
                elif self.run is not None or bit.get(s["err"]):
                    self._err(plc, i, 100)
                else:
                    self._begin(plc, i)
            bit[s["start_done"]] = y
            self.prev_start[i] = y
            if i16(g.get(b["cd5_err_reset"], 0)) == 1:                       # Cd.5 reset loi
                bit[s["err"]] = False
                g[b["md23_err"]] = 0
                g[b["cd5_err_reset"]] = 0
            stop = bool(bit.get(s["stop"], False))
            if stop and not self.prev_stop[i] and self.run is not None and i in self.run["axes"]:
                self.pos = self.run["p"][min(int(self.run["ms"]), self.run["n"] - 1)].astype(float)
                for j in self.run["axes"]:
                    bit[d.sig(j + 1)["busy"]] = False
                self.run = None
                self.log.append("dung")
            self.prev_stop[i] = stop
            for key, sg in (("jog_f", 1), ("jog_r", -1)):
                if bit.get(s[key]) and self.run is None and not bit.get(s["err"]):
                    self.pos[i] += sg * self._g32(g, b["cd17_jog_speed"]) * ms / 1000.0
        if self.run is not None:
            self.run["ms"] += ms
            k = int(self.run["ms"])
            if k >= self.run["n"] - 1:
                self.pos = self.run["p"][-1].astype(float)
                for j in self.run["axes"]:
                    bit[d.sig(j + 1)["busy"]] = False
                    bit[d.sig(j + 1)["pos_done"]] = True
                self.run = None
            else:
                self.pos = self.run["p"][k].astype(float)
        else:
            for j in range(4):
                bit[d.sig(j + 1)["pos_done"]] = False
        for j in range(4):
            self._put32(g, d.buf(j + 1)["md20_pos"], np.rint(self.pos[j]))


class FakeQD75MH:
    """QD75MH4 gia lap CHO TRUC SPINDLE (Axis 1, module U02, X/Y 020..). Mo hinh toi thieu: JOG co tang/giam toc,
    INC 1 truc (hinh thang), dung, Md.20 32 bit co tran, loi gia lap 5xx. KHONG phai QD75MH4 that.
    Cac gia thuyet chua kiem tren thiet bi: bo cuc X/Y + bo nho dem nhu QD75D4; BUSY bat khi JOG; Md.20 cap nhat khi JOG.
    settle_err_units: sai so dung INC (don vi) de thu kiem tra dung sai o PLC."""

    def __init__(self, acc_ms=1000.0, settle_err_units=0.0, speed_limit=750000.0, jog_limit=600000.0, servo_delay=0.1, thread_turns=None, free_pct=15.0,
                 jam_back=False):
        self.servo_delay = float(servo_delay)   # tu luc Y1 (All axis servo ON) bat + Cd.100 = 0 den khi servo ON (s). Gia lap, khong do tren may
        self.servo_on, self.servo_t = False, 0.0
        self.acc_s = acc_ms / 1000.0           # = Acceleration / Deceleration time 0 trong GX Works2 (ngay 2026-12-17: 1000 ms)
        self.speed_limit, self.jog_limit = float(speed_limit), float(jog_limit)   # Pr.8 / JOG speed limit; thoi gian tang toc tinh theo gioi han (gia thiet, chua kiem)
        self.acc = 1.0e9
        self.pos = 0.0            # don vi lenh (float, khong gioi han; Md.20 = 32 bit co tran)
        self.v = 0.0              # don vi / s
        self.mode = None          # None | 'jog' | 'inc' | 'stop'
        self.target = 0.0
        self.vmax = 0.0
        self.sgn = 1
        self.prev_start = False
        self.prev_stop = False
        self.settle_err = float(settle_err_units)
        self.log = []
        # ren gia (chi khi chay voi Cd.101 > 0, tuc lenh TIGHTEN): cham vai sau thread_turns vong (None = truoc quang duong toi da over_turns vong, tuc dung so vong dat), torque tu do free_pct %.
        # Mo hinh THO, so torque KHONG phai so do tren may.
        self.thread_turns, self.free_pct, self.jam_back = thread_turns, float(free_pct), bool(jam_back)
        self.over_turns = 0.5                  # FakeLink lay tighten_over_turns cua config.yaml
        self.real, self.shoulder, self.limit = 0.0, None, 300.0
        self.k_sh = 0.2                        # % torque / don vi qua vai (cung: 100 % = 500 don vi = 18 do)

    def _g(self, plc, a):
        return plc.g.get(d.SP_UNIT_KEY + a, 0)

    def _g32(self, plc, a):
        return i32(plc.g.get(d.SP_UNIT_KEY + a, 0), plc.g.get(d.SP_UNIT_KEY + a + 1, 0))

    def _err(self, plc, code):
        plc.bit[d.sp_sig()["err"]] = True
        plc.g[d.SP_UNIT_KEY + d.sp_buf()["md23_err"]] = code
        self.log.append(f"loi spindle: {code}")
        self.mode, self.v = None, 0.0

    def step(self, plc, ms):
        s, b, bit = d.sp_sig(), d.sp_buf(), plc.bit
        dt = ms / 1000.0
        bit[s["ready"]] = bool(bit.get(s["plc_ready"], False))
        want = bool(bit.get(s["servo_on"], False)) and bit[s["ready"]] and i16(plc.g.get(d.SP_UNIT_KEY + b["cd100_servo_off"], 0)) == 0
        self.servo_t = min(self.servo_t + dt, self.servo_delay) if want else 0.0
        was_on, self.servo_on = self.servo_on, bool(want and self.servo_t >= self.servo_delay)
        if was_on and not self.servo_on:                          # servo OFF: truc quay tu do / phanh dong, dung ngay
            self.mode, self.v = None, 0.0
        if i16(plc.g.get(d.SP_UNIT_KEY + b["cd5_err_reset"], 0)) == 1:
            bit[s["err"]] = False
            plc.g[d.SP_UNIT_KEY + b["md23_err"]] = 0
            plc.g[d.SP_UNIT_KEY + b["cd5_err_reset"]] = 0
        y = bool(bit.get(s["start"], False))
        if y and not self.prev_start and bit.get(s["ready"]):
            if bit.get(s["err"]) or self.mode in ("jog", "inc"):
                self._err(plc, 590)                                   # (ma gia lap, khong phai ma that)
            elif not self.servo_on:
                self._err(plc, 108)                                   # "Impossible to start" (so tay): bat dau khi servo OFF
            else:
                n = i16(self._g(plc, b["cd3_start_no"]))
                ba = d.data_addr(1, n)
                ctrl = (self._g(plc, ba) >> 8) & 0xFF
                spd = self._g32(plc, ba + d.OFF_SPEED)
                if ctrl != d.CTRL_INC1:
                    self._err(plc, 591)
                elif spd <= 0:
                    self._err(plc, 592)
                else:
                    self.target = self.pos + self._g32(plc, ba + d.OFF_ADDR)
                    self.vmax, self.mode = float(spd), "inc"
                    self.acc = self.speed_limit / self.acc_s
                    self.sgn = 1 if self.target >= self.pos else -1
                    lim = i16(self._g(plc, b["cd101_torque"]))
                    self.limit = float(lim) if lim > 0 else 300.0
                    if lim <= 0:
                        self.shoulder = None
                    elif self.sgn > 0:
                        dist = self.target - self.pos
                        self.shoulder = self.real + (max(dist - self.over_turns * d.SP_UPR, 0.5 * dist) if self.thread_turns is None else self.thread_turns * d.SP_UPR)
        bit[s["start_done"]] = y
        self.prev_start = y
        stop = bool(bit.get(s["stop"], False))
        if stop and self.mode in ("jog", "inc"):
            self.mode = "stop"
        self.prev_stop = stop
        jf, jr = bool(bit.get(s["jog_f"], False)), bool(bit.get(s["jog_r"], False))
        if (jf or jr) and self.mode is None and not self.servo_on and not bit.get(s["err"]) and not stop:
            self._err(plc, 108)
        elif (jf or jr) and self.mode in (None, "jog") and not bit.get(s["err"]) and not stop:
            self.mode, self.sgn = "jog", (1 if jf and not jr else -1)
            self.shoulder, self.limit = None, 300.0
            self.vmax = float(self._g32(plc, b["cd17_jog_speed"]))
            self.acc = self.jog_limit / self.acc_s
        elif self.mode == "jog":
            self.mode = "stop"
        a = self.acc
        if self.mode == "jog":
            self.v = min(self.v + a * dt, self.vmax)
            self.pos += self.sgn * self.v * dt
        elif self.mode == "inc":
            rem = (self.target - self.pos) * self.sgn
            vstop = (2.0 * a * max(rem, 0.0)) ** 0.5               # van toc con phep dung kip
            self.v = min(self.v + a * dt, self.vmax, vstop)
            step = max(self.v * dt, 0.0)
            if rem <= max(step, 0.5):
                self.pos = self.target + self.settle_err
                self.v, self.mode = 0.0, None
                bit[s["pos_done"]] = True
            else:
                self.pos += self.sgn * step
                bit[s["pos_done"]] = False
        elif self.mode == "stop":
            self.v = max(self.v - a * dt, 0.0)
            self.pos += self.sgn * self.v * dt
            if self.v <= 0.0:
                self.mode = None
        else:
            bit[s["pos_done"]] = False
        bit[s["busy"]] = self.mode is not None
        md26 = -1 if bit.get(s["err"]) else (21 if not self.servo_on else {"jog": 3, "inc": 8, "stop": 3}.get(self.mode, 0))
        plc.g[d.SP_UNIT_KEY + b["md26_status"]] = md26 & 0xFFFF      # Md.26 (21 = Servo OFF)
        plc.g[d.SP_UNIT_KEY + b["md108_servo"]] = (1 if bit[s["ready"]] else 0) | (2 if self.servo_on else 0)   # Md.108: b0 READY ON, b1 Servo ON
        self._real(plc, dt)
        w = int(round(self.pos)) & 0xFFFFFFFF
        plc.g[d.SP_UNIT_KEY + b["md20_pos"]], plc.g[d.SP_UNIT_KEY + b["md20_pos"] + 1] = w & 0xFFFF, (w >> 16) & 0xFFFF

    def _real(self, plc, dt):
        """Truc that bam vi tri lenh; dang co vai ren thi dung khi torque cham gioi han -> do lech tang, b13 = 1."""
        b, old = d.sp_buf(), self.real
        if abs(self.pos - self.real) > 20000 and self.shoulder is None:      # phep thu dat pos truc tiep
            self.real = old = self.pos
        goal, tlim = self.pos, False
        if self.shoulder is not None:
            top = self.shoulder + (self.limit - self.free_pct) / self.k_sh if self.limit > self.free_pct else old
            if goal > top + 0.5:
                goal, tlim = top, True
            if self.jam_back and old > self.shoulder:                         # ket cung: khong lui duoc
                goal, tlim = old, abs(self.pos - old) > 20
        if self.servo_on or self.mode is not None:
            self.real += (goal - self.real) * min(1.0, 40.0 * dt)
            if abs(goal - self.real) < 1.0:
                self.real = goal
        sp = (self.real - old) / dt if dt > 0 else 0.0
        load = max(0.0, (self.real - self.shoulder) * self.k_sh) if self.shoulder is not None else 0.0
        tq = self.limit if tlim else min(self.limit, load + (self.free_pct if abs(sp) > 1.0 else 0.0))
        k = d.SP_UNIT_KEY
        for a, v in ((b["md101_real"], int(round(self.real))), (b["md103_speed"], int(round(sp * 600.0 / d.SP_UPR)))):
            plc.g[k + a], plc.g[k + a + 1] = v & 0xFFFF, (v >> 16) & 0xFFFF
        plc.g[k + b["md104_current"]] = int(round(tq * 10)) & 0xFFFF
        inpos = abs(self.pos - self.real) < 4
        plc.g[k + b["md108_status"]] = (1 | (2 if self.servo_on else 0) | (0x1000 if inpos else 0) | (0x2000 if tlim else 0) | 0x8000) & 0xFFFF   # b15 = canh bao: thu tach bit khi so am

    @property
    def angle(self):
        """goc that (don vi, 0..UPR-1) de doi chieu voi D507 cua PLC"""
        return int(round(self.pos)) % d.SP_UPR


class _Both:
    """ghep nhieu module gia lap vao 1 PLC (PLC chi goi qd75.step)"""

    def __init__(self, *parts):
        self.parts = parts

    def step(self, plc, ms):
        for p in self.parts:
            p.step(plc, ms)


class MC:
    """Giao dien giong pymcprotocol.Type3E (chi phan PC dung): word signed, bit 0/1."""

    def __init__(self, link):
        self.l = link

    def _dev(self, head):
        h = head.upper()
        return h[0], int(h[1:])

    def batchread_wordunits(self, headdevice, readsize):
        self.l.tick(5)
        k, a = self._dev(headdevice)
        if k != "D":
            raise ValueError(headdevice)
        return [i16(self.l.plc.w.get(a + j, 0)) for j in range(readsize)]

    def batchwrite_wordunits(self, headdevice, values):
        k, a = self._dev(headdevice)
        for j, v in enumerate(values):
            self.l.plc.w[a + j] = int(v) & 0xFFFF
        self.l.tick(5)

    def batchread_bitunits(self, headdevice, readsize):
        self.l.tick(5)
        return [int(bool(self.l.plc.bit.get(headdevice.upper(), False))) for _ in range(readsize)]

    def batchwrite_bitunits(self, headdevice, values):
        self.l.plc.bit[headdevice.upper()] = bool(values[0])
        self.l.tick(5)


class FakeLink:
    def __init__(self, drive=None, scan_ms=10.0, bench_inputs=True, files=None, variant="il", sp_kw=None):
        for _p in (REPO / "PC_Code", REPO / "PC_Code" / "plc_link"):      # chi de lay Drive (load_drive) cua PC
            sys.path.insert(0, str(_p))
        import qd75_trajectory as qt
        self.drive = drive or qt.load_drive()
        pr8_axis = np.asarray(self.drive.vlim_pps, float)[self.drive.axis_order]
        self.qd = FakeQD75(pr8_axis)
        self.sp = FakeQD75MH(**(sp_kw or {}))                              # spindle: QD75MH4 U02 (chi co tac dung o ban ST co 08_P_SPINDLE)
        try:
            from robot import yaml_cfg
            self.sp.over_turns = yaml_cfg.load().tool_change.tighten_over_turns
        except Exception:                                                  # noqa: BLE001  (config hong: PC tu bao loi rieng)
            pass
        progs = [(LADDER / f"{f}.txt").read_text(encoding="utf-8") for f in files] if files else load_programs(variant)
        self.plc = PLC(progs, scan_ms=scan_ms, qd75=_Both(self.qd, self.sp))
        self.scan_ms = scan_ms
        self.plc.g[d.buf(d.BTN_AXIS["STOP"])["md30_ext"]] = 0x40          # nut STOP (NC) dang nha
        self.plc.bit[d.sig(1)["plc_ready"]] = True                        # Y0A0: chuong trinh co san cua ban
        if bench_inputs:                                                   # ep ON bang Device Test (chi o che do thu tren ban)
            for m in (d.M_IN_ESTOP, d.M_IN_DOOR, d.M_IO_OK):
                self.plc.bit[f"M{m}"] = True
        self.mc = MC(self)
        self.t = 0.0
        self.trace = None                                   # list (t, xung 4 truc theo THU TU TRUC QD75) neu bat ghi vet

    def set_pos(self, pulses_axis):
        self.qd.pos = np.asarray(pulses_axis, float)

    def tick(self, ms):
        n = max(1, int(round(ms / self.scan_ms)))
        for k in range(n):
            self.plc.scan()
            if self.trace is not None:
                self.trace.append((self.t + (k + 1) * self.scan_ms / 1000.0, self.qd.pos.copy()))
        self.t += n * self.scan_ms / 1000.0

    def sleep(self, s):
        self.tick(s * 1000.0)

    def press(self, key, on=True):
        """Nut cung START / STOP / RESET (Md.30 bit 6). STOP thuong dong: nhan / dut day = 0. Giu nguyen cac bit khac."""
        a = d.buf(d.BTN_AXIS[key])["md30_ext"]
        lvl = (not on) if key == "STOP" else on
        w = self.plc.g.get(a, 0) & 0xFFFF
        self.plc.g[a] = (w | 0x40) if lvl else (w & ~0x40 & 0xFFFF)

    def dev_w(self, name):                                  # doc nhanh 1 word co dau
        return i16(self.plc.w.get(int(name.lstrip("D")), 0))
