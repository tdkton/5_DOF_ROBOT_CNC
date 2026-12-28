"""Kiem thu F1..F4 (tu choi ke hoach loi, va cham, rut an toan, khong tu ve home) tren PLC GIA. Khong dung --real, khong mo mang.

    python tools\\test_run_safety.py
"""
import io
import sys
import threading
from concurrent.futures import ProcessPoolExecutor
from contextlib import redirect_stdout
from pathlib import Path
from types import SimpleNamespace

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import retract as rt                                         # noqa: E402  (them cac duong dan)
import ptp_list as ptl                                       # noqa: E402
import qd75_trajectory as qt                                 # noqa: E402
import tool_cycle_run as tcr                                 # noqa: E402
from robot import config as rconfig, planner as pl, tool_cycle as tcy, yaml_cfg   # noqa: E402
from robot.kinematics import Robot                           # noqa: E402
from robot.run_check import RunCheck, bit_of                         # noqa: E402

CFG, CFG_Y, DRIVE = rconfig.load(), yaml_cfg.load(), qt.load_drive()
P = pl.Planner(CFG, Robot(CFG.params), override=0.25)
D = tcr.d
HP = [tcy.hole_points(k, None, CFG_Y.tool_change) for k in range(4)]


def quiet(*_a, **_k):
    pass


def link_at(q):
    """PLC gia, robot dung o q (rad), da xac nhan goc (D325 = 3). Ghi moi lenh D320 va moi lan ghi PLC tu sau day."""
    fl, link = tcr.make_fake(DRIVE, DRIVE.to_pulse(np.asarray(q, float)))
    link.start()
    link.reset()
    link.confirm_home(link.status()['pos_axis'])
    link.cancel = threading.Event()
    log = SimpleNamespace(cmd=[], wr=0)
    wr = link.wr

    def spy(dev, vals):
        log.wr += dev != D.D_HB
        if dev == D.D_CMD:
            log.cmd.append(int(vals[0]))
        return wr(dev, vals)
    link.wr = spy
    return fl, link, log


def q_at(xyz):
    return P.ptp(np.zeros(4), np.asarray(xyz, float), 'q').tr.q[-1]


def step(link, st, held=2, ask=lambda t: True):
    out = []
    code = rt.run_step(link, P, CFG_Y, SimpleNamespace(step=st, ztop=118.0, override=0.25), held, ask, log=out.append)
    return code, '\n'.join(out)


def moved(link, q):
    return int(np.abs(link.status()['pos'] - DRIVE.to_pulse(q)).max())


# ---------------------------------------------------------------- tung ca (chay song song) ----
def c_f1():
    r = []
    t = ptl.make_targets(CFG, P, seq='J 5,-5,5,0; P 0,900,250; P 0,400,250')
    mv, sk = ptl.build_moves(P, t)
    r.append(('F1 1 diem ngoai tam voi -> tu choi ca ke hoach', len(sk) == 1 and bool(ptl.refusal(sk, [])), ptl.refusal(sk, [])))
    mv, sk = ptl.build_moves(P, ptl.make_targets(CFG, P, seq='J 5,-5,5,0; P 0,400,250'))
    h = RunCheck(P.robot, CFG, CFG_Y).check([(m, None) for m in mv])
    r.append(('F1 ke hoach sach -> khong tu choi', ptl.refusal(sk, h) == '', (sk, h)))
    r.append(('F1 co va cham -> tu choi', bool(ptl.refusal([], ['x'])), ''))
    return r


def c_f4():
    q0 = np.zeros(4)
    fl, link, log = link_at(q0)
    mv, _ = ptl.build_moves(P, ptl.make_targets(CFG, P, seq='P 0,400,250'))
    n = [0]
    st = link.status

    def status():
        s = st()
        n[0] += s['state'] == 2
        if n[0] == 60:
            n[0] += 1                                         # chi go STOP 1 lan
            link.cancel.set()
        return s
    link.status = status
    buf, msg = io.StringIO(), ''
    try:
        with redirect_stdout(buf):
            ptl.run_guarded(link, DRIVE, mv, True)
    except SystemExit as e:
        msg = str(e.code)
    last = log.cmd[-1]
    p1 = link.status()['pos']
    link.wait(2.0)
    p2 = link.status()['pos']
    return [('F4 ptp_list STOP: lenh cuoi la STOP, dung tai cho, khong ve home',
             last == D.CMD['STOP'] and 'KHONG tu ve home' in msg and np.array_equal(p1, p2) and np.abs(p1).max() > 1000, (log.cmd, msg[:60]))] \
        + after_stop(link, log)


def after_stop(link, log):
    """Sau STOP giua duong: rut duoc, khong gui RESET / CONFIRM."""
    log.cmd.clear()
    out = []
    for st in ('lift', 'home'):
        out.append(step(link, st, held=None))
    return [('F3 sau STOP cua nguoi van hanh: rut + ve home dat, khong RESET / CONFIRM',
             out[0][0] == 0 and out[1][0] == 0 and np.abs(link.status()['pos']).max() <= 2
             and not {D.CMD['RESET'], D.CMD['CONFIRM']} & set(log.cmd), (log.cmd, [o[1][-160:] for o in out]))]


def c_retract():
    r = []
    q = q_at(HP[2]['lift'])                                   # G3 vua nap: mui con trong lo
    fl, link, log = link_at(q)
    code, txt = step(link, 'home', 3)
    r.append(('F3 ve home khi mui con trong lo: tu choi, khong ghi PLC', code == 2 and log.wr == 0, txt[-120:]))
    code, txt = step(link, 'lift', 3, ask=lambda t: False)
    r.append(('F3 khong bam yes: khong chay, khong ghi PLC', code == 1 and log.wr == 0, ''))
    code, txt = step(link, 'lift', 3)
    z = P.tip(DRIVE.to_rad(link.status()['pos']))
    r.append(('F3 rut thang: X/Y giu nguyen, dau mui >= mieng + 15 mm', code == 0 and np.hypot(*(z[:2] - HP[2]['lift'][:2])) < 0.5
              and z[2] - bit_of(3)[1] - HP[2]['top'] > 14.5, np.round(z, 1)))
    code, _ = step(link, 'home', 3)
    r.append(('F3 roi ve home', code == 0 and np.abs(link.status()['pos']).max() <= 2 and D.CMD['RESET'] not in log.cmd, log.cmd))
    r.append(('F3 khong ro mui -> tinh theo mui dai nhat (G4)', rt.safe_z(CFG_Y, None, 118) == rt.safe_z(CFG_Y, 4, 118) > rt.safe_z(CFG_Y, 1, 118),
              rt.safe_z(CFG_Y, None, 118)))
    return r


def c_refuse():
    r = []
    q = q_at(HP[2]['lift'])
    fl, link, log = link_at(q)
    fl.plc.bit['M110'] = False                                # E-stop roi tha ra: chot M120 / M139 con ON, mat xac nhan goc
    link.wait(0.3)
    fl.plc.bit['M110'] = True
    link.wait(0.3)
    for st in ('check', 'lift', 'home'):
        code, txt = step(link, st, 3)
        r.append((f'F3 {st} khi co chot loi: tu choi, KHONG gui RESET, khong ghi gi', code == 2 and log.wr == 0 and 'M139' in txt + 'M139' * ('chot' in txt)
                  and moved(link, q) <= 2, txt[-150:]))
    fl, link, log = link_at(q)
    link.wr(D.SP_D_RACKREQ, [1])
    link.wait(0.2)
    log.wr = 0
    code, txt = step(link, 'lift', 3)
    r.append(('F3 D520 = 1: tu choi, khong tu nha khoa', code == 2 and log.wr == 0 and link.rd(D.SP_D_RACKREQ)[0] == 1 and 'D520 = 1' in txt, ''))
    fl, link, log = link_at(q)

    def ask(_t):                                              # chot loi xuat hien trong luc cho yes
        fl.plc.bit['M110'] = False
        link.sleep(0.3)
        fl.plc.bit['M110'] = True
        link.sleep(0.3)
        return True
    code, txt = step(link, 'lift', 3, ask=ask)
    r.append(('F3 loi xuat hien luc cho yes: kiem lai, khong chay', code == 2 and log.wr == 0 and moved(link, q) <= 2, txt[-100:]))
    qt_ = np.radians([77, -68, 25, 3])
    m, bad, _ = rt.plan_step(P, CFG_Y, 'lift', qt_, 3, 118.0)
    r.append(('F3 mui nghieng 40 do, dang thap: khong tu rut', m is None and any('nghieng' in b for b in bad) and P.tip(qt_)[2] < 210, bad))
    return r


def c_unlock():
    """TURNS bi ngat giua chung (nhu qua torque): D520 = 1 + spindle lech goc -> chi nut nha khoa moi rut duoc."""
    from plc_link.spindle_link import Spindle
    r, out = [], []
    fl, link, log = link_at(q_at(HP[3]['press']))
    sp = Spindle(link, CFG_Y)
    sp.configure()
    sp.reset()
    sp.wait_servo_on()
    sp.align()
    sp.rack_mode(True)
    link.wr(D.SP_D_DIST, [60000 - 65536, 0])                  # 6 vong thuan
    sp._cmd(D.SP_CMD['TURNS'], 'TURNS')
    link.wait(1.7)
    log.wr, log.cmd = 0, []
    p0 = link.status()['pos'].copy()
    ask = lambda t: True                                      # noqa: E731
    code = rt.unlock(link, ask, out.append)
    r.append(('Nha khoa khi spindle con xoay: tu choi, khong ghi gi', code == 2 and log.wr == 0 and 'D505 = 4' in out[-1], out[-1]))
    sp.stop()
    st = sp.status()
    log.wr = 0
    r.append(('Rut khi D520 = 1 sau TURNS bi ngat: tu choi (spindle lech goc)', step(link, 'lift', 4)[0] == 2 and log.wr == 0 and not st['aligned'], st))
    code = rt.unlock(link, lambda t: False, out.append)
    r.append(('Nha khoa, khong bam yes: khong ghi gi', code == 1 and log.wr == 0 and link.rd(D.SP_D_RACKREQ)[0] == 1, code))
    code = rt.unlock(link, ask, out.append)
    r.append(('Nha khoa, yes: dung 1 lan ghi, D520 = 0, khong lenh robot, khong di chuyen', code == 0 and log.wr == 1 and log.cmd == []
              and link.rd(D.SP_D_RACKREQ)[0] == 0 and np.array_equal(p0, link.status()['pos']), (code, log.wr, log.cmd)))
    r.append(('Nha khoa lan nua: khong ghi them', rt.unlock(link, ask, out.append) == 0 and log.wr == 1, log.wr))
    a, b_ = step(link, 'lift', 4), step(link, 'home', 4)
    r.append(('Sau nha khoa: rut thang + ve home duoc, khong RESET', a[0] == 0 and b_[0] == 0 and np.abs(link.status()['pos']).max() <= 2
              and D.CMD['RESET'] not in log.cmd, (a[1][-150:], b_[1][-150:])))
    fl, link, log = link_at(q_at(HP[3]['press']))             # co chot loi: van nha khoa duoc, bao viec con lai
    link.wr(D.SP_D_RACKREQ, [1])
    fl.plc.bit['M110'] = False
    link.wait(0.3)
    out.clear()
    code = rt.unlock(link, ask, out.append)
    r.append(('Nha khoa khi co chot loi: duoc, van bao con phai xu ly', code == 0 and link.rd(D.SP_D_RACKREQ)[0] == 0 and any('Con phai' in x for x in out), out[-1]))
    return r


def c_jog():
    """JOG that: co loi chot -> tu choi, khong RESET; binh thuong / sau STOP -> chay duoc, khong RESET."""
    from gui.jog_panel import run_checked
    r = []
    q = q_at([0, 400, 250])
    m = P.line(q, [0, 400, 260], 'jog +Z 10')
    fl, link, log = link_at(q)
    fl.plc.bit['M110'] = False
    link.wait(0.3)
    fl.plc.bit['M110'] = True
    link.wait(0.3)
    try:
        run_checked(link, [m], q, lambda: False)
        r.append(('JOG khi co chot loi: phai tu choi', False, ''))
    except RuntimeError as e:
        r.append(('JOG khi co chot loi: tu choi, KHONG RESET, khong ghi gi', log.wr == 0 and moved(link, q) <= 2 and 'chot' in str(e), str(e)[:120]))
    fl, link, log = link_at(q)
    n = [0]

    def stop_req():
        n[0] += 1
        return n[0] == 12
    try:
        run_checked(link, [m], q, stop_req)
        r.append(('JOG STOP giua chung', False, 'khong dung'))
    except RuntimeError as e:
        link.settle()
        q1 = DRIVE.to_rad(link.status()['pos'])
        r.append(('JOG STOP giua chung: dung, lenh cuoi STOP', 'STOP' in str(e) and log.cmd[-1] == D.CMD['STOP'], list(log.cmd)))
    log.cmd.clear()
    for k in (1, 2):                                          # 2 lenh lien tiep ngay sau STOP
        m = P.line(q1, P.tip(q1) + [0, 0, 5], 'jog +Z 5')
        q2, sysv = run_checked(link, [m], q1, lambda: False)
        r.append((f'JOG lenh {k} sau STOP: chay duoc, khong RESET / CONFIRM', abs(P.tip(q2)[2] - P.tip(q1)[2] - 5) < 0.1 and sysv == 3
                  and set(log.cmd) == {D.CMD['LOAD'], D.CMD['RUN']}, list(log.cmd)))
        q1 = q2
    return r


def c_f2():
    r = []
    c = RunCheck(P.robot, CFG, CFG_Y)
    for sl in (1, 2, 3, 4):
        hp = HP[sl - 1]
        q = q_at(hp['standby'])
        low = P.line(q, hp['lift'], 'W4')
        home = P.ptp_q(low.tr.q[-1], np.zeros(4), 'PTP ve home', vibration=False)
        r.append((f'F2 G{sl}: ve home khi mui con trong lo -> bao', bool(c.check([(home, sl)])), ''))
        r.append((f'F2 G{sl}: len / xuong dung tam lo -> khong bao', not c.check([(low, sl), (P.line(q, hp['press'], 'W3'), 0)]), ''))
    hp = HP[1]
    m = P.line(q_at(hp['standby'] + [3, 0, 0]), hp['press'] + [3, 0, 0], 'W3 nhich 3 mm')
    r.append(('F2 calib nhich 3 mm: tam lo theo X/Y dang can -> khong bao; khong theo -> bao',
              not c.check([(m, 0)], rack_xy=hp['press'] + [3, 0, 0]) and bool(c.check([(m, 0)])), ''))
    m = P.line(q_at([0, 400, 150]), [0, 400, 110], 'xuong phoi')
    r.append(('F2 mui dam xuong phoi / ga -> bao', bool(c.check([(m, 2)])), c.check([(m, 2)])))
    return r


def c_cam():
    """Than robot cham camera 2 (dau camera treo tren vung khoan) va cot camera 1 (dat lai cot vao tam voi)."""
    r = []
    c = RunCheck(P.robot, CFG, CFG_Y)
    q = q_at([0, 400, 250])
    m = pl.Move('nang cao duoi camera 2', 'thu', P.line(q, [0, 400, 270], 'x').tr)
    r.append(('F2 duoi camera 2, z 270: khong bao', not c.check([(m, 0)]), c.check([(m, 0)])))
    w = c.w
    k = w.names.index('cam1_pole')
    w.C[k] = [400.0, 60.0, 77.5]
    w.lo[k], w.hi[k] = w.C[k] - w.H[k], w.C[k] + w.H[k]
    a, b = q_at([400, 0, 150]), q_at([380, 120, 150])
    m = P.ptp_q(a, b, 'quet qua cot', vibration=False)
    hit = c.check_move(m, held=4)
    r.append(('F2 mui quet qua cot camera (cot 20 mm) -> bao', any(x[1] == 'cam1_pole' for x in hit), hit[:2]))
    return r


def main():
    sys.stdout.reconfigure(errors='replace')
    cases = (c_f1, c_f4, c_retract, c_refuse, c_unlock, c_jog, c_f2, c_cam)
    n = bad = 0
    with ProcessPoolExecutor(len(cases)) as ex:
        for f, fut in [(f, ex.submit(f)) for f in cases]:
            try:
                res = fut.result()
            except Exception as e:                            # noqa: BLE001
                res = [(f'{f.__name__}: {type(e).__name__}: {e}', False, '')]
            for name, ok, info in res:
                n, bad = n + 1, bad + (not ok)
                print(('DAT  ' if ok else 'LOI  ') + name + (f': {info}' if str(info) else ''))
    print(f'\nKET LUAN: {n - bad}/{n} dat')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
