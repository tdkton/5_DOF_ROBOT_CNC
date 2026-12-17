"""Kiem thu phien test toc do spindle (plc_link/spindle_session.py) tren PLC gia lap + QD75MH4 gia lap. KHONG noi PLC that.

    python tools\\test_spindle_session.py

Kiem LOGIC: chay N v/ph -> D510/511 dung, doi toc do (dung roi chay lai), 0 / vuot max bi PC chan, STOP -> state 0 + ngat ket noi,
PLC tu choi co ly do van giu ket noi, loi giua chung van DUNG spindle, mat heartbeat. Khong kiem GUI that, khong kiem thiet bi.
"""
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
for _p in (REPO / 'Shared', REPO / 'PC_Code', REPO / 'PC_Code' / 'plc_link', REPO / 'PLC_Simulation'):
    sys.path.insert(0, str(_p))
import qd75_defs as d                                   # noqa: E402
import qd75_trajectory as qt                            # noqa: E402
from fake_plc import FakeLink                           # noqa: E402
from plc_job import Link                                # noqa: E402
from robot import yaml_cfg                              # noqa: E402
from spindle_session import SpindleSession              # noqa: E402

RES = []


def check(name, ok, detail=''):
    RES.append(bool(ok))
    print(('DAT  ' if ok else 'LOI  ') + name + (f': {detail}' if detail else ''))


def make():
    drive = qt.load_drive()
    fl = FakeLink(drive, variant='st')
    closed = []
    s = SpindleSession(lambda: (Link(fl.mc, drive, sleep=fl.sleep, now=lambda: fl.t), lambda: closed.append(1)), yaml_cfg.load(), tick=0.1)
    return fl, s, closed


def wait(s, cond, timeout=20.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        sn = s.snapshot()
        if cond(sn):
            return sn
        time.sleep(0.005)
    return s.snapshot()


def main():
    sys.stdout.reconfigure(errors='replace')            # thong bao loi cua phien co dau tieng Viet; console cp1252 khong in duoc
    cfg = yaml_cfg.load()
    mx = cfg.spindle.max_rpm
    # 1. chay 1500 v/ph
    fl, s, closed = make()
    s.start()
    s.request_run(1500)
    sn = wait(s, lambda x: x['state'] == 1)
    check('Chay 1500 v/ph: state = 1 (quay thuan), PLC giu %d don vi/s' % cfg.spindle.rpm_to_units_s(1500),
          sn['state'] == 1 and sn['plc_units_s'] == cfg.spindle.rpm_to_units_s(1500), f"state={sn['state']} units={sn['plc_units_s']} err={sn['error']}")
    check('Dang quay: connected = True, chua done', sn['connected'] and not sn['done'])
    # 2. doi toc do khi dang quay -> dung roi chay lai
    s.request_run(600)
    sn = wait(s, lambda x: x['plc_units_s'] == cfg.spindle.rpm_to_units_s(600) and x['state'] == 1)
    check('Doi 1500 -> 600 v/ph khi dang quay: state 1, D510 = %d' % cfg.spindle.rpm_to_units_s(600),
          sn['state'] == 1 and sn['plc_units_s'] == cfg.spindle.rpm_to_units_s(600), f"state={sn['state']} units={sn['plc_units_s']} err={sn['error']}")
    # 3. 0 va vuot max: PC chan, khong doi gi
    for bad, name in ((0.0, 'rpm = 0'), (mx + 1, f'rpm = max + 1 ({mx + 1:g})'), (-100.0, 'rpm am')):
        s.request_run(bad)
        sn = wait(s, lambda x: x['rejected'] == -1)
        check(f'{name}: PC chan (rejected = -1), toc do van 600', sn['rejected'] == -1 and sn['plc_units_s'] == cfg.spindle.rpm_to_units_s(600) and sn['state'] == 1, sn['error'])
        s.q.put(('run', 600.0))                         # xoa co rejected bang 1 lenh hop le (cung toc do)
        wait(s, lambda x: x['rejected'] is None and x['state'] == 1)
    s.request_run(mx)
    sn = wait(s, lambda x: x['plc_units_s'] == cfg.spindle.rpm_to_units_s(mx) and x['state'] == 1)
    check(f'Chay dung max_rpm = {mx:g}: nhan', sn['plc_units_s'] == cfg.spindle.rpm_to_units_s(mx) and sn['state'] == 1, f"units={sn['plc_units_s']} err={sn['error']}")
    # 4. STOP -> state 0 + ngat ket noi
    s.request_stop()
    sn = wait(s, lambda x: x['done'])
    check('STOP: done, stopped_ok, spindle dung (fake.mode != jog, v ~ 0), da dong ket noi',
          sn['done'] and sn['stopped_ok'] is True and closed == [1] and fl.sp.v < 1.0 and sn['state'] == 0,
          f"stopped_ok={sn['stopped_ok']} state={sn['state']} v={fl.sp.v:.1f} closed={closed}")
    s.join(5)
    check('Thread da thoat', not s.is_alive())

    # 5. PLC tu choi co ly do (che do cum ga D520 = 1 -> WHY 14): van noi, khong quay, bao ly do
    fl, s, closed = make()
    s.start()
    wait(s, lambda x: x['connected'])
    fl.mc.batchwrite_wordunits(headdevice=f'D{d.SP_D_RACKREQ}', values=[1])
    s.request_run(300)
    sn = wait(s, lambda x: x['rejected'] is not None)
    check('PLC tu choi (WHY 14): rejected = 14, van connected, spindle dung', sn['rejected'] == 14 and sn['connected'] and fl.sp.v < 1.0, f"rej={sn['rejected']} why_txt={sn['why_txt']}")
    s.request_stop()
    sn = wait(s, lambda x: x['done'])
    check('Sau tu choi: STOP van ngat sach', sn['done'] and sn['stopped_ok'] is True and closed == [1])
    s.join(5)

    # 6. loi giua chung (status nem TimeoutError) -> van DUNG spindle roi ngat
    fl, s, closed = make()
    s.start()
    s.request_run(1000)
    wait(s, lambda x: x['state'] == 1)
    from spindle_link import Spindle
    orig = Spindle.status
    calls = {'n': 0}

    def boom(self):
        calls['n'] += 1
        if calls['n'] == 3:
            raise TimeoutError('gia lap mat ket noi')
        return orig(self)
    Spindle.status = boom
    try:
        sn = wait(s, lambda x: x['done'])
    finally:
        Spindle.status = orig
    check('Loi giua chung: phien ket thuc, spindle DUOC dung, bao loi', sn['done'] and sn['stopped_ok'] is True and fl.sp.v < 1.0 and sn['error'],
          f"stopped_ok={sn['stopped_ok']} v={fl.sp.v:.1f} error={sn['error']}")
    s.join(5)

    # 7. mo ket noi that bai
    def bad_open():
        raise OSError('khong nối được 192.168.250.52 (gia lap)')
    s = SpindleSession(bad_open, cfg)
    s.start()
    sn = wait(s, lambda x: x['done'])
    check('open_link loi: done + bao loi, khong treo', sn['done'] and sn['error'] and not sn['connected'], sn['error'])

    # 8. mat heartbeat: ngung beat sau khi quay -> PLC phai khong de spindle quay mai (kiem hanh vi PLC, khong phai ma phien)
    drive = qt.load_drive()
    fl = FakeLink(drive, variant='st')
    link = Link(fl.mc, drive, sleep=fl.sleep, now=lambda: fl.t)
    from spindle_link import Spindle
    sp = Spindle(link, cfg)
    link.start()
    sp.configure()
    link.wait(0.2)
    sp.run(1000)
    link.wait(1.0)
    check('(truoc khi mat beat) dang quay state 1', sp.status()['state'] == 1)
    fl.sleep(5.0)                                       # 5 s khong beat
    st = sp.status()
    check('Mat heartbeat 5 s: PLC giam / dung spindle (state != 1 hoac vao LOI)', st['state'] != 1 or fl.sp.v < 1.0, f"state={st['state']} why={st['why']} v={fl.sp.v:.1f}")

    ok = sum(RES)
    print(f'\nKET LUAN: {ok}/{len(RES)} dat')
    sys.exit(0 if ok == len(RES) else 1)


if __name__ == '__main__':
    main()
