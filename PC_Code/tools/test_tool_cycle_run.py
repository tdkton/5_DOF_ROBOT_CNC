"""Kiem thu tools/tool_cycle_run.py tren PLC GIA (khong noi PLC that, khong bao gio goi QPlc).

    python tools\\test_tool_cycle_run.py
"""
import io
import sys
import threading
import time
from concurrent.futures import ProcessPoolExecutor
from contextlib import redirect_stdout
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import tool_cycle_run as tr                                  # noqa: E402  (them cac duong dan vao sys.path)
import qd75_defs as d                                        # noqa: E402
from robot import config as rconfig, planner as pl, yaml_cfg  # noqa: E402
from robot.kinematics import Robot                           # noqa: E402
import qd75_trajectory as qt                                 # noqa: E402
import plc_job as pj                                         # noqa: E402
from spindle_link import Spindle                             # noqa: E402

RES = []


def check(name, ok, detail=''):
    RES.append(bool(ok))
    print(('DAT  ' if ok else 'LOI  ') + name + (f': {detail}' if detail else ''))


def quiet(*a, **k):
    pass


def new_session(steps_needed=None):
    fl, link = tr.make_fake(DRIVE, P0)
    keys = tr.KeyWatch()
    link.cancel = keys.cancel
    sp = Spindle(link, CFG_Y)
    tr.prepare_session(link, sp, P0)
    calls = []
    for obj, nm, tag in ((link, 'stop', 'robot_stop'), (sp, 'stop', 'sp_stop'), (link, 'run_move', 'run_move')):
        f = getattr(obj, nm)
        setattr(obj, nm, (lambda f=f, tag=tag: lambda *a, **k: (calls.append(tag), f(*a, **k))[1])())
    return fl, link, sp, keys, calls


CFG_Y = yaml_cfg.load()
CFG = rconfig.load()
DRIVE = qt.load_drive()
P0 = DRIVE.to_pulse(np.zeros(4))
PLANNER = pl.Planner(CFG, Robot(CFG.params), override=0.25)


def lift_case(case):
    """1 ca: truoc PTP ve home phai co buoc .rut thang dung, dau mui cao hon mieng ga. -> (ten, dat, chi tiet)."""
    sl, nm, kw = case
    prot = tr.vision_tool.tool_bit(sl - 1).protrusion_mm
    hp = tr.tcy.hole_points(sl - 1, None, CFG_Y.tool_change)
    steps, prob, _ = tr.build_plan(PLANNER, CFG_Y, **kw)
    k = max(i for i, s in enumerate(steps[:-1]) if s.move is not None and s.move.tr is not None)
    p = PLANNER.tip(steps[k].move.tr.q[-1])
    ok, msg = tr.fake_prerun(steps, DRIVE, CFG_Y, P0)
    tip = float(p[2] - prot - hp['top'])
    return (f'G{sl} {nm}: rut thang, dau mui >= mieng + {tr.LIFT_MARGIN:g} mm roi moi ve home',
            bool(not prob and ok and '.rut ' in steps[k].label and tip > tr.LIFT_MARGIN - 0.1 and np.hypot(*(p[:2] - hp['standby'][:2])) < 0.5),
            (round(tip, 1), prob or msg))


def mode_case(mode, kw):
    steps, prob, _ = tr.build_plan(PLANNER, CFG_Y, mode, **kw)
    ok, msg = tr.fake_prerun(steps, DRIVE, CFG_Y, P0)
    return f'Ke hoach + chay thu gia lap mode {mode}: khong van de, ve home, D520 = 0', bool(not prob and ok and steps[-1].label.startswith('V.')), msg or prob


def until_lock_case(n):
    _, prob, _ = tr.build_plan(PLANNER, CFG_Y, 'load', 1, until=n)
    return '--until nam trong luc khoa cum ga (D520 = 1): bi tu choi', any('KHOA' in p for p in prob), prob


def until_2_case():
    s2, prob, _ = tr.build_plan(PLANNER, CFG_Y, 'load', 1, until=2)
    ok, msg = tr.fake_prerun(s2, DRIVE, CFG_Y, P0)
    return ('--until 2 (xuong vi tri cho, chua khoa): hop le, them buoc ve home, chay thu dat',
            not prob and len(s2) == 3 and s2[-1].label.startswith('V.') and ok, msg or prob)


def until_unlock_case(n):
    _, prob, _ = tr.build_plan(PLANNER, CFG_Y, 'load', 1, until=n)
    return '--until sau buoc nha khoa .8 (truoc ve home): hop le', not prob, prob


def old_plan_case():
    hp = tr.tcy.hole_points(2, None, CFG_Y.tool_change)
    q = PLANNER.ptp(np.zeros(4), hp['lift'], 'x').tr.q[-1]
    m = PLANNER.ptp_q(q, np.zeros(4), 'V. PTP ve home', vibration=False)
    bad = tr.check_tips(PLANNER, [tr.tcy.Step('move', m.name, move=m)], [3], CFG_Y.tool_change)
    return 'check_tips bat duoc ke hoach CU (ve home khi mui con trong lo)', bool(bad), bad


def drill_case():
    drl = dict(holes=[(100, 390)], ztop=100.0, depth=8.0, dia=None)
    st_, prob, _ = tr.build_plan(PLANNER, CFG_Y, 'load', 2, drill=drl)
    i_r = next(i for i, s in enumerate(st_) if '.rut ' in s.label)
    i_d = next(i for i, s in enumerate(st_) if s.kind == 'spindle' and s.op == 'run')
    return 'load + khoan: rut mui TRUOC khi quay spindle / di toi lo, khong van de', not prob and i_r < i_d, prob


def main():
    sys.stdout.reconfigure(errors='replace')
    steps_l, _, _ = tr.build_plan(PLANNER, CFG_Y, 'load', 1)
    labels = [s.label for s in steps_l]
    i_lock = next(i for i, s in enumerate(labels, 1) if '.4 khoa' in s)
    i_unlock = next(i for i, s in enumerate(labels, 1) if '.8 nha khoa' in s)
    # ---- rut mui khoi lo ga truoc khi di ngang ----
    cases = [(sl, nm, kw) for sl in (1, 2, 3, 4) for nm, kw in (
        ('load', dict(mode='load', slot=sl)), ('swap', dict(mode='swap', slot=sl, from_slot=sl % 4 + 1)),
        ('load --until .8', dict(mode='load', slot=sl, until=i_unlock)), ('unload --until 2', dict(mode='unload', slot=sl, until=2)))]
    ex = ProcessPoolExecutor(8)                               # moi ca 1 PLC gia rieng: chay song song voi phan con lai, lay ket qua o cuoi
    futs = [ex.submit(until_lock_case, i_lock + 1), ex.submit(until_2_case), ex.submit(until_unlock_case, i_unlock), ex.submit(old_plan_case)]
    futs += [ex.submit(lift_case, c) for c in cases] + [ex.submit(drill_case)] + [
        ex.submit(mode_case, m, kw) for m, kw in (('load', dict(slot=1)), ('unload', dict(slot=1)), ('swap', dict(slot=1, from_slot=2)))]

    # ---- lap ke hoach ----
    try:
        tr.build_plan(PLANNER, CFG_Y, 'swap', 1)
        check('swap thieu --from-slot: bi tu choi', False)
    except ValueError as e:
        check('swap thieu --from-slot: bi tu choi', True, e)

    y = CFG_Y.tool_change

    # ---- chay co bao ve: binh thuong ----
    fl, link, sp, keys, calls = new_session()
    out = tr.execute_guarded(link, sp, steps_l, keys, False, quiet)
    st = link.status()
    check('Chay binh thuong (load): ok, ve home, D520 = 0, khong gui STOP', out['ok'] and int(np.abs(st['pos'] - P0).max()) <= 2
          and link.rd(d.SP_D_RACKREQ)[0] == 0 and 'robot_stop' not in calls and 'sp_stop' not in calls, (out['ok'], calls.count('run_move')))

    # ---- --step: cho Enter truoc moi buoc, van giu heartbeat ----
    fl, link, sp, keys, calls = new_session()
    stop_flag = threading.Event()

    def presser():
        while not stop_flag.is_set():
            keys.proceed.set()
            time.sleep(0.002)
    th = threading.Thread(target=presser, daemon=True)
    th.start()
    logs = []
    s_short, _, _ = tr.build_plan(PLANNER, CFG_Y, 'load', 1, until=2)
    out = tr.execute_guarded(link, sp, s_short, keys, True, logs.append)
    stop_flag.set()
    check('--step: chay du 3 buoc, moi buoc co dong hoi Enter', out['ok'] and sum('Enter = chay' in x for x in logs) == 3, (out['ok'], len(logs)))

    # ---- huy khi dang chay buoc ep (move) ----
    i_press = next(i for i, s in enumerate(labels, 1) if '.5 ha xuong ep' in s)
    fl, link, sp, keys, calls = new_session()
    n_before = {}

    def log_cancel(m):
        if '.5 ha xuong ep' in m:
            n_before['run_move'] = calls.count('run_move')
            keys.cancel.set()
    out = tr.execute_guarded(link, sp, steps_l, keys, False, log_cancel)
    st = link.status()
    check('Huy luc dang ha ep: cancelled, dung buoc ep, gui STOP robot + spindle (robot truoc vi buoc la move)',
          out['cancelled'] and out['i'] == i_press and out['kind'] == 'move' and calls.count('robot_stop') >= 1 and calls.count('sp_stop') >= 1
          and [c for c in calls if c.endswith('stop')][:2] == ['robot_stop', 'sp_stop'], (out['cancelled'], out['i'], calls[-5:]))
    check('Huy: KHONG chay them chuyen dong nao (khong tu ve home), D520 van = 1',
          calls.count('run_move') <= n_before['run_move'] + 1 and link.rd(d.SP_D_RACKREQ)[0] == 1 and out['d520'] == 1 and int(np.abs(st['pos'] - P0).max()) > 100,
          (calls.count('run_move'), n_before, out['d520']))

    # ---- huy khi dang xoay (spindle) ----
    i_turn = next(i for i, s in enumerate(labels, 1) if '.6 xoay' in s)
    fl, link, sp, keys, calls = new_session()
    n_before = {}

    def log_cancel2(m):
        if '.6 xoay' in m:
            n_before['run_move'] = calls.count('run_move')
            keys.cancel.set()
    out = tr.execute_guarded(link, sp, steps_l, keys, False, log_cancel2)
    check('Huy luc xoay: dung buoc xoay, STOP spindle truoc roi robot, khong chuyen dong them, D520 = 1',
          out['cancelled'] and out['i'] == i_turn and out['kind'] == 'spindle' and [c for c in calls if c.endswith('stop')][:2] == ['sp_stop', 'robot_stop']
          and calls.count('run_move') == n_before['run_move'] and out['d520'] == 1, (out['i'], calls[-4:], out['d520']))
    buf = io.StringIO()
    tr.report_failure(out, log=lambda m: buf.write(m + '\n'))
    check('report_failure noi ro KHONG tu ve home va D520', 'KHONG tu ve home' in buf.getvalue() and 'D520 = 1' in buf.getvalue())

    # ---- loi giua chung (khong phai huy): spindle bi PLC tu choi ----
    fl, link, sp, keys, calls = new_session()
    orig = sp.align
    sp.align = lambda *a, **k: (_ for _ in ()).throw(RuntimeError('gia lap: ALIGN loi'))
    out = tr.execute_guarded(link, sp, steps_l, keys, False, quiet)
    check('Loi giua chung (ALIGN loi): ok = False, co STOP, khong ve home', not out['ok'] and not out['cancelled'] and 'ALIGN loi' in out['error']
          and calls.count('robot_stop') >= 1 and calls.count('sp_stop') >= 1, out['error'])
    sp.align = orig

    # ---- precheck ----
    fl, link = tr.make_fake(DRIVE, P0)
    link.start()
    link.reset()
    link.wait(0.3)
    s, bad = tr.precheck(fl.mc)
    check('Precheck: PLC sach (ep ban thu, Servo ON): khong co ly do chan', not bad, bad)
    fl.plc.bit['M110'] = False
    link.wait(0.3)
    fl.plc.bit['M110'] = True
    link.wait(0.3)
    s, bad = tr.precheck(fl.mc)
    check('Precheck: M139 = 1 (chot E-stop): chan, goi y plc_reset', any('M139' in b and 'plc_reset' in b for b in bad), bad)
    fl, link = tr.make_fake(DRIVE, P0)
    link.start()
    link.reset()
    fl.plc.bit['M110'] = False
    link.wait(0.3)
    s, bad = tr.precheck(fl.mc)
    check('Precheck: M110 = 0 (mat an toan): chan', any('M110' in b for b in bad) and any('Servo' in b for b in bad), bad)

    # ---- tham so / cong an toan cua main (KHONG BAO GIO ra mang: chan pymcprotocol + plc_comm gia) ----
    import pymcprotocol

    def _no_net(*_a, **_k):
        raise RuntimeError('test: cam noi mang toi PLC')
    pymcprotocol.Type3E.connect = _no_net

    class _FakeQPlc:                                          # thay plc_comm.QPlc: PLC gia, chi dung cho phan CHI DOC
        def __init__(self, *_a, **_k):
            self.fl, _ = tr.make_fake(DRIVE, P0)
            self.plc = self.fl.mc

        def __enter__(self):
            return self

        def __exit__(self, *_e):
            return False
    import types
    sys.modules['plc_comm'] = types.SimpleNamespace(QPlc=_FakeQPlc)
    import builtins
    asked = []
    real_input = builtins.input
    builtins.input = lambda p='': asked.append(p) or ''
    try:
        try:
            with redirect_stdout(io.StringIO()):
                tr.main(['--real', '--confirm-home', '--override', '5'])
            check('main --real override 5: bi chan truoc khi noi PLC', False, 'khong thoat')
        except SystemExit as e:
            check('main --real override 5: bi chan truoc khi noi PLC', 'override' in str(e.code), e.code)
        base = ['--mode', 'load', '--slot', '1', '--override', '0.25', '--real']
        buf = io.StringIO()
        with redirect_stdout(buf):
            rc_ = tr.main(base)
        check('main --real KHONG --confirm-home, PLC gia D325 != 3: precheck chan (D325), khong hoi yes',
              rc_ == 2 and 'D325 =' in buf.getvalue() and 'chua SAN SANG' in buf.getvalue() and not asked, (rc_, asked))
        import run_confirm as rcf0
        for ans in ('', 'XAC NHAN'):                          # chi tra loi khac 'yes': khong bao gio toi buoc noi Link / ghi PLC
            asked.clear()
            builtins.input = lambda p='', a=ans: asked.append(p) or a
            buf = io.StringIO()
            with redirect_stdout(buf):
                rc_ = tr.main(base + ['--confirm-home'])
            check(f'main --real --confirm-home, tra loi {ans!r}: hoi yes dung 1 lan, khong chay (tra 1)',
                  rc_ == 1 and len(asked) == 1 and asked[0].rstrip().endswith(rcf0.PROMPT_TAG.rstrip())
                  and 'Se gui CONFIRM' in asked[0] and 'Khong xac nhan' in buf.getvalue(), (rc_, asked))
    finally:
        builtins.input = real_input
        sys.modules.pop('plc_comm', None)

    # ---- cau hoi 'yes' dung chung ----
    import run_confirm as rcf
    for ans, want in (('yes', True), (' yes \n', True), ('XAC NHAN', False), ('', False), ('YES', False), ('y', False)):
        check(f"run_confirm.ask_yes({ans!r}) = {want}", rcf.ask_yes('x', _input=lambda p, a=ans: a) is want)

    def _eof(_p):
        raise EOFError
    check('run_confirm.ask_yes: het stdin -> False', rcf.ask_yes('x', _input=_eof) is False)
    check('run_confirm.is_prompt nhan cau hoi', rcf.is_prompt(rcf.prompt('Chay?')) and not rcf.is_prompt('Chay?'))
    buf = io.StringIO()
    with redirect_stdout(buf):
        rc = tr.main(['--mode', 'load', '--slot', '1', '--override', '0.25'])
    check('main khong --real: chay thu gia lap dat, KHONG noi PLC that, tra 0', rc == 0 and 'CHAY THU GIA LAP: DAT' in buf.getvalue() and 'Chua noi PLC that' in buf.getvalue())
    for f in futs:
        check(*f.result())
    ex.shutdown()
    n = sum(RES)
    print(f'\nKET LUAN: {n}/{len(RES)} dat')
    return 0 if n == len(RES) else 1


if __name__ == '__main__':
    sys.exit(main())
