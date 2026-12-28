"""calib - LENH DUY NHAT cho nap / nha / test mui khoan tai 1 lo ga (mac dinh lo G2). Mac dinh GIA LAP; --real moi noi PLC THAT.

    calib <quy_dao> <che_do> [tuy chon]          (PC_Code\\calib.bat  hoac  python calibration\\calib.py)

  quy_dao:  nap            : chi NAP mui khoan (xoay `load_turns` vong cua lo do: vong nguyen + phan le ALIGN, config.yaml tool_change)
            nha            : chi NHA mui khoan (ALIGN ve goc luc nap, xoay nguoc siet + 0,5, tron len vong nguyen)
            nap_nha        : NAP roi NHA (khong quay thu)
            nap_test_nha   : NAP -> QUAY THU tai home (JOG thuan, mac dinh 100 v/ph, 50 vong, dung o goc BAT KY) -> NHA
                             (kiem ALIGN luc nha dua spindle ve dung goc luc nap)
            diem           : CHINH DIEM: di TU DO toi W1..W4, nhich X/Y/Z, luu; KHONG xoay ren (xem calibration/diem.py; --mounted = mui dang gan)
  che_do:   confirm        : dung o TUNG DIEM W1..W4, cho lenh; cho phep nhich x+2 y-0.5 z-1, read, luu diem, can chinh
            no_confirm     : chay LIEN TUC het quy dao, khong dung o tung diem, KHONG cho nhich (chi dung / thoat)
  tuy chon: --slot 2 (1..3)  --override 0.35  --mouth-z 130  --preview  --real --confirm-home
            --gui-preview (confirm: moi lan doi diem ghi XEM TRUOC roi cho yes / KHONG; GUI tu them khi bat "Xem truoc")
            --yes (bo cau 'yes' luc bat dau, ca hai che do)  --spin-rpm 100  --spin-revs 50

LENH KHI CHAY (che do confirm, tai moi diem):
    x+2 | y-0.5 | z-1     nhich mm theo duong thang (0,2..50 mm; kiem IK / gioi han mem / z_min / jog.max_total_offset_mm)
    read                  in diem THAT + lech so voi ke hoach
    TIEP TUC (TT)         LUU diem hien tai cho W nay, di tiep (giu X/Y vua can, chi doi z)
    XUONG                 bat buoc de di tu W2 vao lo (W3)
    VE HOME               len thang ra khoi ga roi PTP ve home
THOAT NGAY (ca hai che do, bat ky luc nao, ke ca luc dang chay):
    go  THOAT  (hoac EXIT, Q, STOP, S, HUY) + Enter, hoac bam Esc
    -> gui STOP cho spindle + 4 truc, KHONG di chuyen them, KHONG gui RESET, KHONG ve home, KHONG nha D520. E-stop that van la cach dung chinh.
Ket qua can chinh (che do confirm) ghi PC_Code/calibration/results/calib_G<k>_<nap|nha>_<gio>.json, de xuat hole_offset_mm. KHONG tu sua config.yaml.
Thu tu quay: forward = chieu thuan = siet ren (CHUA kiem tren may that). ALIGN / TURNS / JOG, tier D tai G2, chuck_len_mm (gia dinh 30) chua kiem.
"""
import argparse
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import core as tpc                                            # noqa: E402  (phien can chinh)
import diem as dm                                             # noqa: E402  (chinh diem W1..W4, khong xoay ren)
import tool_cycle_run as tcr                                  # noqa: E402  (core them thu muc tools vao sys.path)
from robot.config import N_SLOT  # noqa: E402
from robot import tool_cycle as tcy, yaml_cfg                 # noqa: E402
from robot import config as rconfig, planner as pl            # noqa: E402
from robot.kinematics import Robot                            # noqa: E402
from robot.planner import Move                                # noqa: E402
import plc_job as pj                                          # noqa: E402
import run_confirm as rc                                      # noqa: E402  (cau hoi 'yes' dung chung)
import qd75_trajectory as qt                                  # noqa: E402
from spindle_link import Spindle                              # noqa: E402
from thread_store import ThreadStore                          # noqa: E402

TRAJS = ('nap', 'nha', 'nap_nha', 'nap_test_nha', 'diem')
MODES = ('confirm', 'no_confirm')
STAGES = {'nap': ('load',), 'nha': ('unload',), 'nap_nha': ('load', 'unload'), 'nap_test_nha': ('load', 'test', 'unload'), 'diem': ()}
CHECK_OPS = ('align', 'turns', 'tighten', 'stop')
SPIN_RPM, SPIN_REVS = 100.0, 50.0


# ------------------------------------------------------------------ ke hoach danh nghia ----
def nominal_steps(moves, y, sp, k, mode='load'):
    """Ke hoach danh nghia (khong nhich) dang Step, cho chay thu tren PLC gia va cho che do no_confirm.
    load: ALIGN -> khoa D520 -> W3 -> vong nguyen thuan -> phan le ALIGN -> W4; unload: ALIGN ve goc luc nap, xoay nguoc (y.thread(k), lo k 0..3)."""
    W1, W2, W3, W4, V1, V2 = moves
    unload = mode == 'unload'
    n_load, extra, n_rel = y.thread(k)
    revs = n_rel if unload else n_load
    fwd = (y.load_direction == 'forward') != unload
    S = tcy.Step
    end_deg = (sp.hex_offset_deg + extra) % 360.0
    align_deg = end_deg if unload else None
    rel = dict(release_k=k) if unload else {}
    half = [] if (unload or not extra or y.by_torque) else [S('spindle', f'them {extra:g} do', op='align', args=dict(rpm=y.rpm, offset_deg=end_deg))]
    turn = (tcy.tighten_step(y, k) if y.by_torque and not unload else
            S('spindle', f'xoay {revs:g} vong {"thuan" if fwd else "nguoc"}', op='turns',
              args=dict(revs=revs, forward=fwd, rpm=y.rpm, offset_deg=align_deg, **(rel or dict(load_k=k)))))
    return [S('move', W1.name, move=W1), S('move', W2.name, move=W2),
            S('spindle', 'can goc', op='align', args=dict(rpm=sp.align_rpm, offset_deg=align_deg, **rel)),
            S('rack', 'khoa D520 = 1', args=dict(on=True)),
            S('move', W3.name, move=W3),
            S('wait', 'cho lo xo', move=Move('cho lo xo', 'cho', wait=y.dwell_after_press_s)),
            turn,
            S('wait', 'cho', move=Move('cho', 'cho', wait=y.dwell_after_turn_s))] + half + [
            S('move', W4.name, move=W4),
            S('rack', 'nha khoa D520 = 0', args=dict(on=False)),
            S('move', V1.name, move=V1), S('move', V2.name, move=V2)]


def spin_steps(rpm, revs):
    return [tcy.Step('spindle', f'quay thu {rpm:g} v/ph', op='run', args=dict(rpm=rpm)),
            tcy.Step('wait', 'quay thu', move=Move('quay thu', 'cho', wait=revs * 60.0 / rpm)),
            tcy.Step('spindle', 'dung', op='stop')]


def build_steps(traj, moves, y, sy, rpm, revs, k):
    out = []
    for st in STAGES[traj]:
        out += spin_steps(rpm, revs) if st == 'test' else nominal_steps(moves, y, sy, k, st)
    return out


# ------------------------------------------------------------------ che do no_confirm ----
def chunks(steps):
    """Cat danh sach buoc: moi doan ket thuc o 1 buoc spindle align / turns / stop (de doc goc sau do)."""
    out, cur = [], []
    for s in steps:
        cur.append(s)
        if s.kind == 'spindle' and s.op in CHECK_OPS:
            out.append(cur)
            cur = []
    if cur:
        out.append(cur)
    return out


def run_auto(S, steps, log=print):
    """Chay het `steps` lien tuc, in goc spindle sau moi buoc spindle. -> (ok, [(nhan, goc do, aligned)])."""
    marks = []
    for seg in chunks(steps):
        out = tcr.execute_guarded(S.link, S.sp, seg, S.keys, False, log=log)
        if not out['ok']:
            if out['cancelled']:
                log(f'\n=== DA DUNG theo lenh nguoi van hanh (buoc [{out["i"]}/{out["n"]}] {out["label"]}). Khong di chuyen them, '
                    f'KHONG gui RESET, KHONG ve home, KHONG nha D520 (D520 = {out["d520"]}).')
            else:
                tcr.report_failure(out)
            return False, marks
        last = seg[-1]
        if last.kind == 'spindle' and last.op in CHECK_OPS:
            tpc.log_angle(S, f'sau "{last.label}"', log)
            st = S.sp.status()
            marks.append((last.label, st['angle'] * 360 / 10000.0, bool(st['aligned'])))
    return True, marks


def verdict(marks, cfg_y, k, log=print, units=None):
    sy, y = cfg_y.spindle, cfg_y.tool_change
    tol = max(sy.align_tol_deg, 1.0)
    end_deg = (sy.hex_offset_deg + y.thread(k)[1]) % 360.0 if units is None else units * 360.0 / 10000.0   # units: goc luc siet theo torque
    aligns = [m for m in marks if m[0].startswith('can goc')]
    log('\n=== TONG KET GOC SPINDLE ===')
    for lab, ang, al in marks:
        log(f'  {lab:28s} {ang:7.1f} do  aligned = {al}')
    good = True
    if len(aligns) >= 2:
        d = abs((aligns[1][1] - end_deg + 180) % 360 - 180)
        log(f'  ALIGN luc NHA = {aligns[1][1]:.1f} do, mong doi {end_deg:.1f} do (lech {d:.2f} do, dung sai {tol:g} do)')
        good = d <= tol and aligns[1][2]
        log('  KET QUA: ' + ('DAT (ALIGN luc nha dua spindle ve dung goc luc nap)' if good else 'KHONG DAT - kiem tra truoc khi chay tiep'))
    return good


# ------------------------------------------------------------------ che do confirm ----
def saved_xy(rec):
    """X/Y da can o buoc nap (W3 luu, neu khong thi W2) -> diem bat dau buoc nha."""
    for key in ('W3', 'W2', 'W1'):
        for r in rec:
            if r['key'] == key and r.get('saved'):
                return np.array(r['measured'][:2], float)
    return None


def spin_test(S, a, log=print):
    """Quay thu tai home: JOG thuan ~spin_revs vong @ spin_rpm roi STOP -> goc spindle BAT KY."""
    sp, cfg = S.sp, S.cfg_y
    rpm = min(a.spin_rpm, cfg.spindle.max_rpm)
    secs = a.spin_revs * 60.0 / rpm
    tpc.log_angle(S, 'truoc quay thu', log)
    log(f'\n[QUAY THU tai home] JOG thuan {rpm:g} v/ph trong {secs:.1f} s (~{a.spin_revs:g} vong, chua tinh tang/giam toc), roi STOP. THOAT/Esc = dung ngay.')
    try:
        sp.configure(pos_rpm=cfg.tool_change.rpm, run_rpm=rpm)
        sp.wait_servo_on()
        sp.run(rpm, forward=True)
        S.link.wait(secs)
        sp.stop()
    except BaseException as e:                                  # noqa: BLE001
        S.keys.cancel.clear()
        if isinstance(e, pj.Cancelled):
            print('\n=== DA DUNG theo lenh nguoi van hanh khi quay thu: gui STOP spindle, KHONG gui RESET.')
        else:
            print(f'\n=== DUNG: {type(e).__name__}: {e}')
        try:
            sp.stop(wait=False)
        except Exception as e2:                                 # noqa: BLE001
            print(f'  ! KHONG gui duoc STOP spindle: {e2}')
        return False
    tpc.log_angle(S, 'sau quay thu (goc bat ky)', log)
    return True


def confirm_session(S, a, cfg_y, k, traj, log=print):
    rec_all, xy, zs = [], None, None

    def wait_state(ask):
        tpc.state_line(S, ask, {r['key']: r['measured'] for r in rec_all if r.get('saved')}, (), 'load', log)
    stages = STAGES[traj]
    for n, st in enumerate(stages):
        if st == 'test':
            while True:
                S.link.beat()
                log(f'\nDA NAP xong, robot o HOME. Go TIEP TUC (quay thu {a.spin_revs:g} vong @ {a.spin_rpm:g} v/ph) | QUAY <so vong> | BO QUA | THOAT')
                wait_state('HOME_TEST')
                line = S.ask()
                if line is None:
                    log('DA DUNG. Robot o home, mui con tren spindle.')
                    return rec_all, False
                up = line.upper().split()
                if up[:1] == ['QUAY'] and len(up) == 2:
                    try:
                        a.spin_revs = max(0.2, min(float(up[1]), 200.0))
                    except ValueError:
                        log('  so vong khong hop le')
                    continue
                if up in (['TIEP', 'TUC'], ['TT']):
                    if not spin_test(S, a, log):
                        return rec_all, False
                    break
                if up in (['BO', 'QUA'], ['BOQUA']):
                    log('  bo qua quay thu (goc luc nha = goc luc nap, KHONG kiem duoc ALIGN).')
                    break
                log('  lenh la: TIEP TUC | QUAY <so vong> | BO QUA | THOAT')
            continue
        if n > 0 and stages[n - 1] != 'test':
            log('\nGo TIEP TUC de bat dau buoc tiep theo (' + ('NHA' if st == 'unload' else 'NAP') + ') | THOAT de dung o home.')
            wait_state('HOME_NEXT')
            line = S.ask()
            if line is None or line.upper() not in ('TIEP TUC', 'TT'):
                log('Dung o home.')
                return rec_all, False
        elif n > 0:
            log('\nGo TIEP TUC de bat dau NHA mui (cung cac diem W1..W4, xoay nguoc) | THOAT de dung o home.')
            wait_state('HOME_NEXT')
            line = S.ask()
            if line is None or line.upper() not in ('TIEP TUC', 'TT'):
                log('Khong nha mui. Robot o home.')
                return rec_all, False
        rec, ok = tpc.session(S, a, cfg_y, k, log, mode=st, xy_start=xy if st == 'unload' else None, ask_first=n > 0, z_start=zs if st == 'unload' else None)
        tpc.summary(rec, cfg_y, k, a, log, mode=st, before=rec_all)
        rec_all += rec
        turned = any(r['key'] == 'W3' and r.get('saved') for r in rec)    # W3 da luu = da xoay ren (VE HOME som: chua xoay)
        if not ok:
            S.held = None if turned else S.held                       # dung khi / sau khi xoay ren: khong biet chac mui o dau
            return rec_all, False
        if turned and S.sp is not None:
            S.held = k + 1 if st == 'load' else 0
        if st == 'load' and not turned and n + 1 < len(stages):       # VE HOME som: mui con trong lo, khong co gi de quay thu / nha
            log('\nChua xoay ren: mui van o trong lo ga, dau kep trong. Ket thuc phien o home (khong sang buoc nha).')
            return rec_all, True
        if st == 'load':
            xy, zs = saved_xy(rec), tpc.saved_z(rec, cfg_y.tool_change, tpc.mouth_top(a, cfg_y.tool_change), log)
    return rec_all, True


# ------------------------------------------------------------------ chuong trinh chinh ----
def parse_args(argv=None):
    ap = argparse.ArgumentParser(prog='calib', description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('traj', choices=TRAJS, help='nap | nha | nap_nha | nap_test_nha | diem')
    ap.add_argument('mode', nargs='?', choices=MODES, default='confirm', help='confirm (mac dinh) | no_confirm')
    ap.add_argument('--slot', type=int, default=2, help='lo ga 1..3 (mac dinh 2)')
    ap.add_argument('--mouth-z', type=float, default=None, help='do cao mieng lo THAT (mm); mac dinh config.yaml tool_change.mouth_z_mm (130)')
    ap.add_argument('--override', type=float, default=0.35)
    ap.add_argument('--preview', action='store_true', help='chi lap quy dao + ghi cho tab XEM TRUOC cua GUI roi THOAT')
    ap.add_argument('--real', action='store_true', help='noi PLC THAT (mac dinh: gia lap)')
    ap.add_argument('--confirm-home', action='store_true', help='--real: gui CONFIRM (nguoi van hanh xac nhan robot o goc); khong co: PLC phai SAN SANG (D325 = 3)')
    ap.add_argument('--yes', action='store_true', help="bo cau 'yes' luc bat dau (--real)")
    ap.add_argument('--gui-preview', action='store_true', help='confirm: moi lan doi diem (W ke, XUONG, VE HOME) ghi XEM TRUOC roi cho yes / KHONG')
    ap.add_argument('--stdin-keys', action='store_true', help='--real: doc lenh tu stdin (GUI tab CALIBRATION) thay ban phim; het stdin = THOAT')
    ap.add_argument('--mounted', action='store_true', help='diem: mui cua lo --slot DANG GAN tren spindle, lo trong (khong co: dau kep trong)')
    ap.add_argument('--out', default=None, help='diem: thu muc ghi ket qua (mac dinh calibration/results)')
    ap.add_argument('--spin-rpm', type=float, default=SPIN_RPM, help='nap_test_nha: toc do quay thu (v/ph, mac dinh 100)')
    ap.add_argument('--spin-revs', type=float, default=SPIN_REVS, help='nap_test_nha: so vong quay thu (mac dinh 50, khong can nguyen)')
    return ap.parse_args(argv)


def confirm_prompt(a, cfg_y, top, T):
    y, sy = cfg_y.tool_change, cfg_y.spindle
    if a.traj == 'diem':
        return (f'\nCHINH DIEM W1..W4 tai G{a.slot}, override {a.override:g}, mieng lo {top:g} mm. Chua di chuyen: robot chi di khi bam tung diem / nhich. '
                f'Khi vao lo (W3) SPINDLE SE QUAY THAT de can goc @ {sy.align_rpm:g} v/ph, KHONG xoay ren. Robot tu HOME, '
                + (f'mui G{a.slot} dang gan tren spindle, lo G{a.slot} trong' if a.mounted else 'dau kep TRONG')
                + ', tay canh E-stop, che chan, khong ai o gan ga. Dung ngay: THOAT + Enter hoac Esc.')
    parts = []
    if 'load' in STAGES[a.traj]:
        parts.append((f'NAP toi {y.tighten_torque_pct:g} % torque (~{y.load_turns[a.slot - 1]:g} vong)' if y.by_torque else f'NAP {y.load_turns[a.slot - 1]:g} vong')
                     + f' thuan @ {y.rpm:g} v/ph')
    if 'test' in STAGES[a.traj]:
        parts.append(f'QUAY THU ~{a.spin_revs:g} vong @ {a.spin_rpm:g} v/ph (JOG)')
    if 'unload' in STAGES[a.traj]:
        parts.append(f'NHA {y.thread(a.slot - 1)[2]:g} vong nguoc @ {y.rpm:g} v/ph')
    return (f'\n{a.traj.upper()} ({a.mode}) G{a.slot}, override {a.override:g}, mieng lo {top:g} mm, ke hoach ~{T:.0f} s. SPINDLE SE QUAY THAT: ALIGN @ {sy.align_rpm:g}, '
            + ', '.join(parts) + '. ALIGN / TURNS / JOG va chieu "thuan" CHUA TUNG CHAY tren may that; G2 o tier D (Pr.12/13 chua xac nhan); '
            f'chuck_len_mm = {y.chuck_len_mm:g} chua do. Robot tu HOME, ' + ('dau kep TRONG, lo dang giu mui can nap' if a.traj in ('nap', 'nap_nha', 'nap_test_nha')
                                                                         else 'mui dang gan tren spindle, lo G trong')
            + ', tay canh E-stop, che chan, khong ai o gan ga. Dung ngay: THOAT + Enter hoac Esc.')


def main(argv=None):
    if hasattr(sys.stdout, 'reconfigure'):
        sys.stdout.reconfigure(errors='replace')
    a = parse_args(argv)
    if a.stdin_keys:
        sys.stdout = tcr.SafeOut(sys.stdout)                   # GUI chet: ghi stdout loi khong duoc chan lenh STOP
    if not 1 <= a.slot <= N_SLOT:
        sys.exit(f'--slot phai 1..{N_SLOT} (G4 da bo 2026-12-28)')
    if not 0.2 <= a.spin_revs <= 200 or not 5 <= a.spin_rpm <= 3000:
        sys.exit('--spin-revs phai 0,2..200 vong, --spin-rpm 5..3000 v/ph')
    ini = rconfig.read_ini()
    tier = ini['safety_tier'] if ini.has_section('safety_tier') else {}
    ov_max = float(tier.get('override_max', 0.1))
    if a.real and a.override > ov_max + 1e-9:
        sys.exit(f'--real voi override {a.override:g} > {ov_max:g} (config.ini [safety_tier]).')
    cfg_y = yaml_cfg.load()
    y, sy = cfg_y.tool_change, cfg_y.spindle
    cfg = rconfig.load()
    drive = qt.load_drive()
    planner = pl.Planner(cfg, Robot(cfg.params), override=a.override)
    k = a.slot - 1
    top = tpc.mouth_top(a, y)
    p0 = drive.to_pulse(np.zeros(4))

    moves, problems = tpc.nominal_moves(planner, cfg_y, k, top)
    clr = tcy._clear_moves(planner, moves, tcy.rack_cfg(y), y)
    if clr < y.clearance_min_mm:
        problems.append(f'khe ho than spindle - dinh ga = {clr:.1f} mm < clearance_min_mm = {y.clearance_min_mm:g} (chuck_len_mm = {y.chuck_len_mm:g})')
    if y.press_mm > y.chuck_len_mm:
        problems.append(f'press_mm = {y.press_mm:g} > chuck_len_mm = {y.chuck_len_mm:g}: than spindle se cham dinh ga')
    from robot.run_check import RunCheck
    checker = RunCheck(planner.robot, cfg, cfg_y, mouth_z=top)          # F2: dung truoc khi noi PLC (lay mau mesh)
    for st in STAGES[a.traj]:
        if st in ('load', 'unload'):                                    # W1..W3 truoc khi xoay ren, W4.. sau khi xoay
            h0, h1 = (0, a.slot) if st == 'load' else (a.slot, 0)
            problems += checker.check([(m, h0 if i < 3 else h1) for i, m in enumerate(moves)])
    if a.traj == 'diem':
        problems += checker.check([(m, a.slot if a.mounted else 0) for m in moves])
    steps = dm.plan_steps(moves, y, sy, a.mounted, k) if a.traj == 'diem' else build_steps(a.traj, moves, y, sy, a.spin_rpm, a.spin_revs, k)
    T = sum(s.T for s in steps)
    print(tcy.describe(steps))
    print(f'\nTong thoi gian ke hoach (robot + cho): {T:.0f} s | mieng lo {top:g} mm | khe ho than spindle - dinh ga {clr:.1f} mm '
          f'(chuck_len_mm = {y.chuck_len_mm:g}, GIA DINH, chua do)')
    if problems:
        print('VAN DE (khong chay):')
        for p in problems:
            print('  -', p)
        return 1
    ok, msg = tcr.fake_prerun(steps, drive, cfg_y, p0)
    print(('CHAY THU GIA LAP: DAT - ' if ok else 'CHAY THU GIA LAP: LOI - ') + msg)
    if not ok:
        return 1
    tpc.publish(planner, cfg, drive, moves, a, tier, a.real)
    if a.preview:
        print('Chi xem truoc: khong noi PLC, khong chay.')
        return 0

    def go(S):
        S.check = checker
        S.held = (a.slot if a.mounted else 0) if a.traj == 'diem' else 0 if STAGES[a.traj][0] == 'load' else a.slot       # dung cu luc bat dau (nguoi van hanh da tick)
        if a.gui_preview:
            S.approve = tpc.make_approver(S, planner, cfg, a, tier)
        if a.traj == 'diem':
            return dm.session(S, a, cfg_y, k, top)
        if a.mode == 'confirm':
            rec, ok = confirm_session(S, a, cfg_y, k, a.traj)
            return ok
        ok, marks = run_auto(S, steps)
        S.held = (a.slot if STAGES[a.traj][-1] == 'load' else 0) if ok else None
        if ok and a.traj in ('nap_nha', 'nap_test_nha'):
            ok = verdict(marks, cfg_y, k, units=S.sp.last_units)
        return ok

    if not a.real:
        print(f'\nGIA LAP (PLC gia + spindle gia), {a.traj} / {a.mode}.' + (' Lenh doc tu stdin.' if a.mode == 'confirm' or a.traj == 'diem' else ''))
        fl, link = tcr.make_fake(drive, p0)
        sp = Spindle(link, cfg_y)
        keys = tpc.KeyLine(True).start()
        link.cancel = keys.cancel
        try:
            tcr.prepare_session(link, sp, p0)
        except BaseException as e:                              # noqa: BLE001
            print(f'DA DUNG / LOI luc chuan bi ({type(e).__name__}: {e}): chua chay buoc nao.')
            return 3
        S = tpc.Session(link, planner, keys, True, sp, cfg_y)
        ok = go(S)
        if S.held is not None:
            print(rc.held_line(S.held))
        return 0 if ok else 1

    from plc_comm import QPlc
    with QPlc() as plc:
        s, bad = tcr.precheck(plc.plc, need_ready=not a.confirm_home)
        print('\n--- TRANG THAI PLC THAT (chi doc) ---\n' + tcr.rr.format_state(s))
        if bad:
            print('\nKHONG chay:')
            for b in bad:
                print('  -', b)
            return 2
        if not a.yes and not rc.ask_yes(confirm_prompt(a, cfg_y, top, T)):
            print('Khong xac nhan - dung.')
            return 1
        link = pj.Link(plc.plc, drive)
        link.feed = pj.udp_feed()
        keys = tpc.KeyLine(a.stdin_keys, eof_cancel=a.stdin_keys).start()   # stdin (GUI) hoac ban phim msvcrt (mac dinh)
        link.cancel = keys.cancel
        sp = Spindle(link, cfg_y, ThreadStore(real=True))
        print('>>> THAT. THOAT + Enter (hoac Esc) = dung ngay, KHONG RESET / ve home / nha D520. E-stop that la cach dung chinh.')
        try:
            tcr.prepare_session(link, sp, p0, confirm=a.confirm_home, load='load' in STAGES[a.traj])
        except BaseException as e:                              # noqa: BLE001
            print(f'LOI luc chuan bi ({type(e).__name__}: {e}): chua chay buoc nao.')
            return 3
        S = tpc.Session(link, planner, keys, False, sp, cfg_y)
        ok = go(S)
        if S.held is not None:
            print(rc.held_line(S.held))
        if ok:
            pos = link.status()['pos']
            print(f'Robot o home, xung lech toi da {int(np.abs(pos - p0).max())}; D520 = {link.rd(tcr.d.SP_D_RACKREQ)[0]}')
    return 0 if ok else 3


if __name__ == '__main__':
    sys.exit(main())
