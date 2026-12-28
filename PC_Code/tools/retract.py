"""RUT AN TOAN ban tu dong sau khi DUNG / loi (F3, 2026-12-25). Moi lan chay = 1 buoc, moi buoc deu hoi 'yes', robot khong tu ve home.

    python tools\\retract.py --step check                              # chi doc trang thai (mac dinh PLC GIA, --sim-q = tu the gia)
    python tools\\retract.py --step lift --held 2 --sim-q "77,-68,25,43"   # gia lap buoc 1
    (PLC THAT: them --real; GUI: nut "Rút an toàn…" dau tab CALIBRATION / VAN HANH)

  lift: rut THANG doc truc spindle toi khi dau mui cao hon max(mieng lo ga, mat phoi) + LIFT_MARGIN. IK khong toi -> TU CHOI (khong rut ngan hon).
  home: PTP ve home, chi khi da o do cao an toan.
  unscrew: siet ren theo torque bi loi: robot dung yen, spindle nha ren nguoc tai cho, D520 giu nguyen = 1.
  unlock: CHI ghi D520 = 0 (nha khoa cum ga) sau khi nguoi van hanh da nhin ren; robot / spindle phai dung han. Khong chay gi.
Vi tri xuat phat = Md.20 THAT. Va cham theo mo hinh (robot/run_check.py). Khong biet mui dang gan -> tinh theo mui DAI NHAT.

TU CHOI, KHONG ghi gi xuong PLC, khi: M139 / chot loi (E-stop, cua, alarm driver, loi truc), D212..D215 khac 0, D325 khac 3, robot con chay,
hoac D520 = 1 (cum ga dang KHOA: lift / home khong tu nha, phai lam buoc unlock rieng). Kiem lai lan nua ngay sau 'yes'.
KHONG BAO GIO gui RESET / CONFIRM: RESET xoa chot loi, phai do nguoi van hanh lam rieng sau khi biet nguyen nhan.
"""
import argparse
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT / 'tools', ROOT / 'calibration'):
    sys.path.insert(0, str(_p))
import tool_cycle_run as tcr                                                     # noqa: E402  (them cac duong dan)
from robot.config import N_SLOT  # noqa: E402
from robot import config as rconfig, planner as pl, tool_cycle as tcy, yaml_cfg  # noqa: E402
from robot.kinematics import Robot                                               # noqa: E402
from robot.run_check import RunCheck, bit_of                                     # noqa: E402
import plc_job as pj                                                             # noqa: E402
import qd75_trajectory as qt                                                     # noqa: E402
import robot_reset as rr                                                         # noqa: E402
import run_confirm as rc                                                         # noqa: E402
from spindle_link import Spindle                                                 # noqa: E402
from thread_store import ThreadStore                                             # noqa: E402

LIFT_MARGIN = tcr.LIFT_MARGIN       # mm dau mui cao hon mieng lo / mat phoi
TILT_MAX = 30.0                     # do: mui nghieng hon muc nay so voi phuong dung -> khong tu rut
HOME_TOL = 50                       # xung


def read(link):
    """CHI DOC. -> dict trang thai (robot_reset.read_state) + d520, pos (xung, khop), moving."""
    s = rr.read_state(link.mc)
    s['d520'] = int(link.rd(tcr.d.SP_D_RACKREQ)[0])
    s['d505'] = int(link.rd(tcr.d.SP_D_STATE)[0])
    p1 = link.status()['pos']
    link.sleep(0.3)
    p2 = link.status()['pos']
    s['pos'], s['moving'] = p2, bool(np.any(p1 != p2))
    return s


def refuse(s):
    """[ly do] khong duoc rut (rong = duoc)."""
    bad = rr.motion_block(s)
    if s['moving']:
        bad.append('robot con dang chuyen dong')
    if s['d520']:
        bad.append('D520 = 1: cum ga dang KHOA, dau kep co the con an ren voi mui trong lo. Nhin ren tan noi, '
                   'roi moi dung nut "Nha khoa ga (D520)" (--step unlock)')
    return bad


def safe_z(cfg_y, held, z_top):
    """z mat kep an toan de di ngang."""
    y = cfg_y.tool_change
    top = max([float(tcy.hole_points(k, None, y)['top']) for k in range(N_SLOT)] + [float(z_top)])
    return top + bit_of(held)[1] + LIFT_MARGIN


def plan_step(planner, cfg_y, step, q, held, z_top):
    """-> (Move hoac None, [loi], ghi chu). None + khong loi = khong can chay."""
    q = np.asarray(q, float)
    p = np.asarray(planner.tip(q), float)
    zs = safe_z(cfg_y, held, z_top)
    chk = RunCheck(planner.robot, planner.cfg, cfg_y, z_top)
    if step == 'lift':
        if p[2] >= zs - 0.5:
            return None, [], f'z mat kep {p[2]:.1f} da >= {zs:.1f} mm: khong can rut, lam buoc 2 (ve HOME).'
        pitch = float(planner.robot.fk(planner.cfg.joint_to_dh(q))[1])
        tilt = abs(np.degrees(pitch) + 90.0)
        if tilt > TILT_MAX:
            return None, [f'mui nghieng {tilt:.0f} do so voi phuong dung (> {TILT_MAX:g}): rut bang JOG'], ''
        T = planner.robot.frames(planner.cfg.joint_to_dh(q))[-1]
        ax = T[:3, 2] * np.array([1.0, planner.cfg.y_sign, 1.0])                 # huong ra dau mui
        p1 = p - ax * (zs - p[2]) / -ax[2]
        try:
            m = planner.line(q, p1, 'Rut 1: thang doc truc spindle', pitch=pitch)
        except ValueError as e:
            return None, [f'khong rut thang toi z = {zs:.0f} mm duoc ({e}): rut bang JOG'], ''
        bad = list(m.problems) or chk.check([(m, held)], drill_xy=[p[:2]], rack_xy=p)
        return m, bad, f'z mat kep {p[2]:.1f} -> {zs:.1f} mm, nghieng {tilt:.1f} do'
    if np.abs(q).max() < np.radians(0.02):
        return None, [], 'Robot da o HOME.'
    if p[2] < zs - 1.0:
        return None, [f'z mat kep {p[2]:.1f} < {zs:.1f} mm (do cao an toan): lam buoc 1 (rut thang) truoc'], ''
    m = planner.ptp_q(q, np.zeros(4), 'Rut 2: PTP ve HOME', vibration=False)
    return m, list(m.problems) or chk.check([(m, held)]), f'tu z mat kep {p[2]:.1f} mm'


def run_step(link, planner, cfg_y, a, held, ask, preview=lambda m, label: None, log=print):
    """Doc -> tu choi / lap -> hoi yes -> doc lai -> chay 1 Move (KHONG RESET). -> ma thoat."""
    s = read(link)
    q = link.drive.to_rad(s['pos'])
    p = planner.tip(q)
    log(f'Vi tri that: X {p[0]:.1f} Y {p[1]:.1f} Z {p[2]:.1f} mm (mat kep) | khop {[round(float(x), 2) for x in np.degrees(q)]} do')
    log(f'D325 = {s["d325"]} | M139 = {s["m139"]} | D520 = {s["d520"]} | mui: '
        + ('KHONG RO -> tinh theo mui dai nhat' if held is None else ('trong' if held == 0 else f'G{held}')))
    bad = refuse(s)
    if bad:
        log('KHONG duoc rut (khong ghi gi xuong PLC):')
        for b in bad:
            log('  - ' + b)
        return 2
    if a.step == 'check':
        zs = safe_z(cfg_y, held, a.ztop)
        log('Duoc phep rut. ' + ('Buoc tiep: 2 (ve HOME).' if p[2] >= zs - 1.0 else f'Buoc tiep: 1 (rut thang toi z mat kep {zs:.0f} mm).'))
        return 0
    m, bad, note = plan_step(planner, cfg_y, a.step, q, held, a.ztop)
    if bad:
        log('TU CHOI:')
        for b in bad:
            log('  - ' + b)
        return 2
    if m is None:
        log(note)
        return 0
    label = f'{m.name}: {note}, {m.tr.T:.1f} s, override {a.override:g}.'
    log(label)
    preview([m], label)
    if not ask(label + ' Da biet vi sao robot dung, KHONG phai do va cham?'):
        log('Khong xac nhan - dung.')
        return 1
    s2 = read(link)
    bad = refuse(s2)
    if np.abs(s2['pos'] - s['pos']).max() > HOME_TOL:
        bad.append('vi tri robot da doi so voi luc lap ke hoach')
    if bad:
        log('Trang thai da doi, KHONG chay: ' + ' | '.join(bad))
        return 2
    try:
        link.start()                                           # chi heartbeat; LOAD bi PLC tu choi neu co loi chot
        link.run_move(m.tr)
    except BaseException as e:                                 # noqa: BLE001  (ca Cancelled, Ctrl+C)
        log(f'DUNG: {type(e).__name__}: {e} - gui STOP, robot dung TAI CHO')
        if link.cancel is not None:
            link.cancel.clear()
        try:
            link.stop()
            link.settle()
        except Exception as e2:                                # noqa: BLE001
            log(f'KHONG chac robot da dung ({type(e2).__name__}: {e2}): dung nut dung khan')
        return 3
    p = planner.tip(link.drive.to_rad(link.status()['pos']))
    log(f'XONG {m.name}: X {p[0]:.1f} Y {p[1]:.1f} Z {p[2]:.1f} mm.' + (' Lam tiep buoc 2 (ve HOME).' if a.step == 'lift' else ''))
    return 0


def unlock_block(s):
    """[ly do] khong duoc nha khoa D520. Loi chot KHONG chan (khong co chuyen dong, khong RESET)."""
    bad = []
    if s['moving'] or s['d210'] == 2:
        bad.append('robot con dang chay')
    if s['d505'] not in (0, 9):
        bad.append(f'spindle chua dung han (D505 = {s["d505"]}: {tcr.d.SP_STATE.get(s["d505"], "?")})')
    return bad


def unlock(link, ask, log=print):
    """Chi ghi D520 = 0: doc -> tu choi -> hoi yes -> doc lai -> ghi -> doc lai. -> ma thoat (0 xong, 1 khong yes, 2 tu choi, 3 ghi khong an)."""
    s = read(link)
    log(f'D520 = {s["d520"]} | D505 = {s["d505"]} ({tcr.d.SP_STATE.get(s["d505"], "?")}) | D325 = {s["d325"]} | M139 = {s["m139"]}')
    if not s['d520']:
        log('D520 da = 0: cum ga khong khoa, khong can lam gi.')
        return 0
    bad = unlock_block(s)
    if bad:
        log('KHONG nha khoa (khong ghi gi xuong PLC): ' + ' | '.join(bad))
        return 2
    if not ask('NHA KHOA CUM GA: chi ghi D520 = 0. Robot va spindle KHONG chay, ren KHONG duoc nha. Sau buoc nay PLC cho robot chay du spindle '
               'chua can goc: ren phai da roi HAN, hoac da an CHAC de mui di len cung spindle.'):
        log('Khong xac nhan - D520 giu nguyen.')
        return 1
    bad = unlock_block(read(link))
    if bad:
        log('Trang thai da doi, KHONG nha khoa: ' + ' | '.join(bad))
        return 2
    link.wr(tcr.d.SP_D_RACKREQ, [0])
    s = read(link)
    if s['d520']:
        log('LOI: da ghi nhung D520 van = 1 (co chuong trinh khac dang ghi?).')
        return 3
    log('XONG: D520 = 0, cum ga da nha khoa. Robot chua di chuyen.')
    bad = refuse(s)
    if bad:
        log('Con phai xu ly truoc khi rut:')
        for b in bad:
            log('  - ' + b)
    else:
        log('Lam tiep buoc 1 (rut thang ra).')
    return 0


def unscrew(link, cfg_y, store, held, ask, log=print, keys=None):
    """Nha ren tai cho sau khi TIGHTEN loi (mui con trong lo ga). Robot khong chay, khong RESET robot, khong nha D520. -> ma thoat."""
    bad_k = [i for i in range(4) if (store.get(i) or {}).get('state') in ('dang_siet', 'loi')]
    if len(bad_k) != 1:
        log('KHONG nha ren: ' + ('khong co lan siet theo torque nao bi loi.' if not bad_k else 'nhieu mui cung bao loi: ') + ' '.join(f'G{i + 1}' for i in bad_k)
            + ' Nut nay chi dung sau khi siet theo torque bao loi.')
        return 2
    k = bad_k[0]

    def block():
        s = read(link)
        bad = unlock_block(s)
        if s['m139'] or not s['m100']:
            bad.append('PLC co loi chot / mat an toan: xu ly va RESET truoc')
        if not s['d520']:
            bad.append('D520 = 0: khong con o trong cum ga')
        if s['md26'] in (20, 21):
            bad.append('servo spindle chua ON')
        return bad
    bad = block()
    if bad:
        log('KHONG nha ren (khong ghi gi xuong PLC): ' + ' | '.join(bad))
        return 2
    sp = Spindle(link, cfg_y, store)
    n = sp.release_revs(k, cfg_y.tool_change.thread(k)[2])
    if not ask(f'NHA REN TAI CHO G{k + 1}: SPINDLE QUAY NGUOC {n} vong @ {cfg_y.tool_change.rpm:g} v/ph, robot dung yen. '
               'Dau kep phai dang ep trong dung lo ga, khong lech, khong ai cham vao spindle.'):
        log('Khong xac nhan - khong chay.')
        return 1
    try:
        link.beat()
        link.sleep(0.3)                                        # PLC nhan lai heartbeat
        link.beat()
        bad = block()
        if bad:
            log('Trang thai da doi, KHONG nha ren: ' + ' | '.join(bad))
            return 2
        link.beat()
        link.sleep(0.2)
        sp.unscrew_here(k, log)
    except BaseException as e:                                 # noqa: BLE001
        log(f'=== DUNG: {type(e).__name__}: {e}')
        link.cancel = None
        try:
            sp.stop(wait=False)
        except Exception as e2:                                # noqa: BLE001
            log(f'KHONG gui duoc STOP spindle: {e2}: dung nut dung khan')
        return 3
    log(f'XONG: da nha ren G{k + 1}. D520 van = 1. Nhin ren da roi HAN roi bam "Nha khoa ga", sau do rut thang ra (dau kep TRONG).')
    return 0


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--step', choices=('check', 'unscrew', 'unlock', 'lift', 'home'), required=True)
    ap.add_argument('--held', type=int, choices=[0, 1, 2, 3, 4], default=None, help='mui dang gan (0 = trong); khong co = khong ro, tinh theo mui dai nhat')
    ap.add_argument('--ztop', type=float, default=123.0, help='mat phoi (mm); mac dinh mat ga 103 + phoi day nhat 20')
    ap.add_argument('--override', type=float, default=0.2)
    ap.add_argument('--real', action='store_true', help='noi PLC THAT (mac dinh: PLC gia)')
    ap.add_argument('--sim-q', default='0,0,0,0', help='PLC gia: tu the ban dau (do) j1,j2,j3,j4')
    ap.add_argument('--sim-lock', action='store_true', help='PLC gia: dat san D520 = 1')
    ap.add_argument('--stdin-keys', action='store_true', help='doc lenh STOP tu stdin (GUI)')
    return ap.parse_args(argv)


def main(argv=None):
    if hasattr(sys.stdout, 'reconfigure'):
        sys.stdout.reconfigure(errors='replace')
    a = parse_args(argv)
    if a.stdin_keys:
        sys.stdout = tcr.SafeOut(sys.stdout)
    ini = rconfig.read_ini()
    tier = ini['safety_tier'] if ini.has_section('safety_tier') else {}
    ov_max = float(tier.get('override_max', 0.1))
    if a.override > ov_max + 1e-9:
        sys.exit(f'override {a.override:g} > {ov_max:g} (config.ini [safety_tier])')
    cfg, cfg_y, drive = rconfig.load(), yaml_cfg.load(), qt.load_drive()
    planner = pl.Planner(cfg, Robot(cfg.params), override=a.override)

    def preview(moves, label):
        import core as tpc                                     # calibration/core.py: ghi quy dao cho tab XEM TRUOC
        try:
            meta = tpc.write_preview(planner, cfg, moves, a, tier, bool(a.real), label)
            print(f'XEM TRUOC: id {meta["id"]}')
        except Exception as e:                                 # noqa: BLE001
            print(f'CANH BAO: khong ghi duoc quy dao xem truoc: {type(e).__name__}: {e}')

    if not a.real:
        fl, link = tcr.make_fake(drive, drive.to_pulse(np.radians([float(v) for v in a.sim_q.split(',')])))
        link.start()                                           # PLC gia: dua ve trang thai "da dung giua duong, con xac nhan goc"
        link.reset()
        link.confirm_home(link.status()['pos_axis'])
        if a.sim_lock:
            link.wr(tcr.d.SP_D_RACKREQ, [1])
        print('[PLC GIA]')
        if a.step == 'unlock':
            return unlock(link, lambda t: True)
        if a.step == 'unscrew':
            return unscrew(link, cfg_y, ThreadStore(), a.held, lambda t: True)
        return run_step(link, planner, cfg_y, a, a.held, lambda t: True, preview)
    from plc_comm import QPlc
    with QPlc() as plc:
        link = pj.Link(plc.plc, drive)
        if a.step == 'unlock':
            return unlock(link, rc.ask_yes)
        link.feed = pj.udp_feed()

        def ask(text):
            if not rc.ask_yes(text):
                return False
            keys = tcr.KeyWatch(a.stdin_keys).start()          # sau cau hoi: tu day stdin / ban phim la STOP
            link.cancel = keys.cancel
            print('>>> DANG RUT THAT. STOP + Enter / Esc = dung tai cho. E-stop that van la cach dung chinh.')
            return True
        if a.step == 'unscrew':
            code = unscrew(link, cfg_y, ThreadStore(real=True), a.held, ask)
            if code == 0:
                print(rc.held_line(0))
            return code
        code = run_step(link, planner, cfg_y, a, a.held, ask, preview)
    if code == 0 and a.held is not None:
        print(rc.held_line(a.held))
    return code


if __name__ == '__main__':
    sys.exit(main())
