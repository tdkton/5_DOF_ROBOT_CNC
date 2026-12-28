"""KHOAN theo file job (diem chon tren anh camera 2, moi diem 1 mui G1..G3 + do sau) qua PLC: mac dinh GIA LAP, --real moi noi PLC THAT.

    python tools\\drill_run.py --job jobs\\cam2_job.json --override 0.35                          # lap + chay thu PLC gia, ghi XEM TRUOC
    python tools\\drill_run.py --job jobs\\cam2_job.json --override 0.35 --real --confirm-home --step   # THAT, tung buoc

Ke hoach: nhom diem theo mui (mui dang gan truoc, roi G1 -> G3). Moi nhom: (tra mui dang gan ve lo cua no) -> nap mui Gk -> PTP ve HOME -> tu home sang lo dau ->
spindle n (v/ph, bang vat lieu, chan max_drill_rpm) -> moi lo cung vat lieu (doi vat lieu: DUNG spindle, PTP sang lo moi, quay lai voi n + F moi): PTP tren lo, ha, an dao feed F/60 mm/s (peck theo config.ini [plan])
-> dung spindle. Khoan xong 1 mui: PTP ve HOME roi moi ve ga tra mui. Het: tra mui ve ga (tru khi job.keep_tool) -> PTP ve home.
Toa do z: planner dieu khien EEF = mat dau kep; EEF = dau mui + protrusion_mm (drill_materials.yaml). Xem robot/cam2/drill.py.

An toan dung lai tools/tool_cycle_run.py: override_max (config.ini), --confirm-home tuy chon (khong co: D325 = 3), chay thu PLC gia truoc, precheck PLC CHI DOC,
cau 'yes', STOP / Esc / stdin STOP -> dung spindle + 4 truc, KHONG tu ve home, KHONG nha D520.
CHUA CHAY TREN MAY THAT. d_tool toi mat kep va protrusion chua doi chieu tren may (cham thu 1 diem truoc khi khoan).
"""
import argparse
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
for _p in (REPO / 'PC_Code', REPO / 'PC_Code' / 'plc_link', REPO / 'PC_Code' / 'tools', REPO / 'Shared', REPO / 'PLC_Simulation'):
    sys.path.insert(0, str(_p))
from robot.config import N_SLOT  # noqa: E402
from robot import config as rconfig, planner as pl, tool_cycle as tcy, yaml_cfg   # noqa: E402
from robot.kinematics import Robot                                               # noqa: E402
from robot.cam2 import drill as dr                                               # noqa: E402
from robot.cam2.config import load_drill                                         # noqa: E402
import qd75_trajectory as qt                                                     # noqa: E402
import tool_cycle_run as tcr                                                     # noqa: E402


def drill_group(planner, q, slot, pts, job, table, cfg_y, idx0=0):
    """Khoan cac diem cung mui, cung vat lieu. -> (steps, q, problems)."""
    rows = [dr.point_params(p, job, table) for p in pts]
    if len({(r['rpm'], r['feed_mm_s']) for r in rows}) != 1:
        return [], q, [f'G{slot}: cac lo trong 1 nhom khac n / F (loi chia nhom vat lieu)']
    rpm, feed = rows[0]['rpm'], rows[0]['feed_mm_s']
    b = table.bit(slot)
    pl0 = planner.plan
    planner.plan = replace(pl0, feed=feed)
    steps, problems = [], []
    try:
        for i, (p, r) in enumerate(zip(pts, rows), idx0 + 1):
            moves, q = planner.hole(q, p.x, p.y, r['eef_top'], p.depth, i)
            for k, m in enumerate(moves):
                steps.append(tcy.Step('wait' if m.tr is None else 'move', m.name, move=m))
                problems.extend(f'{m.name}: {s}' for s in m.problems)
                if i == idx0 + 1 and k == 0:          # chi quay spindle khi da o mat an toan tren lo dau tien (khong quay gan ga)
                    steps.append(tcy.Step('spindle', f'G{slot} (D{b.diameter_mm:g}): khoi dong spindle {rpm:g} v/ph, '
                                          f'an khoan {rows[0]["feed_mm_min"]:g} mm/ph ({rows[0]["material"]})', op='run', args=dict(rpm=rpm)))
                    steps.append(tcy.Step('wait', 'cho spindle dat toc do',
                                          move=pl.Move('cho spindle dat toc do', 'cho', wait=cfg_y.drilling.spin_up_s)))
        steps.append(tcy.Step('spindle', 'dung spindle', op='stop'))
    except ValueError as e:
        problems.append(str(e))
    finally:
        planner.plan = pl0
    return steps, q, problems


TIP_MARGIN = tcr.TIP_MARGIN     # mm, kiem tra: moi PTP khi dang gan mui, dau mui >= max(mieng ga, mat phoi) + chung nay


def build_job_plan(planner, cfg_y, job, table):
    q0 = np.zeros(4)
    q, steps, problems, clear, held, n = q0, [], [], [], job.held, 0
    held_at = []                # mui dang gan o moi buoc (cung chi so voi steps) -> check_tip_heights

    def via_home(slot, when):
        """Mui G<slot> dang gan: PTP ve home (nguoi dung 2026-12-27: ga -> home -> vung khoan -> home -> ga)."""
        nonlocal q
        m = planner.ptp_q(q, q0, f'G{slot}.home PTP ve home {when}', vibration=False)
        steps.append(tcy.Step('move', m.name, move=m))
        held_at.append(slot)
        problems.extend(f'{m.name}: {s}' for s in m.problems)
        y = cfg_y.tool_change
        c_h = tcy._clear_moves(planner, [m], tcy.rack_cfg(y), y)
        if c_h < y.clearance_min_mm:
            problems.append(f'{m.name}: khe ho than spindle - dinh ga = {c_h:.1f} mm < clearance_min_mm = {y.clearance_min_mm:g}')
        q = m.tr.q[-1]

    def cycle(kind, slot):
        nonlocal q, steps, problems
        if kind == 'unload' and np.abs(q - q0).max() > 1e-6:                     # vua khoan xong (dau job da o home: bo qua)
            via_home(slot, 'truoc khi tra mui')
        c = tcy.build_tool_cycle(planner, q, slot - 1, kind, cfg_y)
        steps += c.steps
        held_at.extend(tcr.cycle_held(c, kind, slot)[0])
        problems += c.problems
        clear.append((f'{kind} G{slot}', c.clearance_mm))
        q = c.q_end
        if kind == 'load':
            m = tcr.lift_out(planner, q, slot, table.bit(slot).protrusion_mm, cfg_y.tool_change)
            steps.append(tcy.Step('move', m.name, move=m))
            held_at.append(-slot)                   # am = buoc rut mui co chu dich (khong kiem do cao)
            problems.extend(f'{m.name}: {s}' for s in m.problems)
            q = m.tr.q[-1]
            via_home(slot, 'sau khi nap')
    for slot, pts in dr.groups(job):
        if held != slot:
            if held:
                cycle('unload', held)
                held = 0
            cycle('load', slot)
            held = slot
        for _, sub in dr.by_material(job, pts):
            ds, q, pd = drill_group(planner, q, slot, sub, job, table, cfg_y, n)
            n += len(sub)
            steps += ds
            held_at.extend([held] * len(ds))
            problems += pd
    if held and not job.keep_tool:
        cycle('unload', held)
        held = 0
    home = planner.ptp_q(q, q0, 'V. PTP ve home', vibration=False)
    steps.append(tcy.Step('move', home.name, move=home))
    held_at.append(held)
    problems += check_tip_heights(planner, steps, held_at, job, table, cfg_y)
    problems += [f'{home.name}: {p}' for p in home.problems]
    y = cfg_y.tool_change
    c_home = tcy._clear_moves(planner, [home], tcy.rack_cfg(y), y)
    if c_home < y.clearance_min_mm:
        problems.append(f'{home.name}: khe ho than spindle - dinh ga = {c_home:.1f} mm < clearance_min_mm = {y.clearance_min_mm:g}')
    problems += tcr.collide(planner, cfg_y, steps, held_at, job.z_max, [(p.x, p.y) for p in job.points])
    return steps, problems, dict(clearance=clear, home_clearance=c_home, held_end=held, held_at=held_at)


def check_tip_heights(planner, steps, held_at, job, table, cfg_y):
    """Kiem bang chuong trinh: moi chuyen dong PTP khi dang gan mui -> dau mui (EEF z - protrusion) phai >= max(mieng ga, mat phoi)
    + TIP_MARGIN tren suot quy dao. (Doan ha / an dao / rut cua lo khoan va buoc rut mui khoi ga khong kiem: chu dich di thap.)"""
    y = cfg_y.tool_change
    mouth = max(tcy.hole_points(k, None, y)['top'] for k in range(N_SLOT))
    floor = max(mouth, job.z_max) + TIP_MARGIN
    out = []
    for s, h in zip(steps, held_at):
        if h <= 0 or s.kind != 'move' or s.move is None or s.move.tr is None or 'PTP' not in s.move.name:
            continue
        z = planner.tip_path(s.move.tr.q[::5])[:, 2].min() - table.bit(h).protrusion_mm
        if z < floor:
            out.append(f'{s.move.name}: dau mui G{h} xuong z {z:.1f} < {floor:.1f} (mieng ga {mouth:g} / mat phoi {job.z_max:g} + {TIP_MARGIN:g})')
    return out


def tip_report(planner, steps, held_at, table):
    """(ten, z dau mui thap nhat) cho moi PTP khi dang gan mui: in ra de nguoi van hanh xem."""
    rows = []
    for s, h in zip(steps, held_at):
        if h > 0 and s.kind == 'move' and s.move is not None and s.move.tr is not None and 'PTP' in s.move.name:
            rows.append((s.move.name, planner.tip_path(s.move.tr.q[::5])[:, 2].min() - table.bit(h).protrusion_mm))
    return rows


def job_table(job, rows):
    out = [f'Vat lieu {" + ".join(job.mats()) or job.material} | mat ga z {job.plate_z:g} + phoi ({job.thick_text()}) | '
           f'mui dang gan luc dau: {"G%d" % job.held if job.held else "trong"} | camera: {job.camera or "?"}',
           ' #  mui  D     nho   x        y        sau   mat_z   day_z   EEF_z   khe_kep  n     F    vat_lieu']
    for i, (p, r) in enumerate(zip(job.points, rows), 1):
        out.append(f'{i:2d}  G{p.slot}  {r["diameter"]:<4g}  {r["protrusion"]:<4g}  {p.x:7.2f}  {p.y:7.2f}  {p.depth:4.1f}  {r["z_top"]:6.1f}  '
                   f'{r["z_bottom"]:6.1f}  {r["eef_bottom"]:6.1f}  {r["clamp_gap"]:6.1f}  {r["rpm"]:4.0f}  {r["feed_mm_min"]:<4g} {r["material"]}')
    out += ['CANH BAO do day: ' + s for s in job.thick_notes(load_drill())]
    return '\n'.join(out)


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--job', required=True, help='file job JSON (GUI VAN HANH > Khoan ghi ra)')
    ap.add_argument('--override', type=float, default=0.35)
    ap.add_argument('--step', action='store_true', help='--real: cho Enter truoc moi buoc')
    ap.add_argument('--real', action='store_true', help='noi PLC THAT (mac dinh: chi gia lap)')
    ap.add_argument('--confirm-home', action='store_true', help='--real: gui CONFIRM (nguoi van hanh xac nhan robot dang o goc); khong co: PLC phai SAN SANG (D325 = 3)')
    ap.add_argument('--preview', action='store_true', help='(luon ghi XEM TRUOC; giu de tuong thich)')
    ap.add_argument('--stdin-keys', action='store_true', help='--real: doc lenh tu stdin (GUI); dong trong = Enter, STOP = huy')
    ap.add_argument('--no-prerun', action='store_true', help='chi lap ke hoach, khong chay thu PLC gia (khong dung voi --real)')
    return ap.parse_args(argv)


def confirm_text(a, job, steps, cfg_y):
    slots = sorted({p.slot for p in job.points})
    return '\n'.join([
        f'KHOAN {len(job.points)} lo, vat lieu {" + ".join(f"{m} ({sum(job.mat(p) == m for p in job.points)} lo)" for m in job.mats())}, mui {", ".join("G%d" % s for s in slots)}, override {a.override:g}, '
        f'{len(steps)} buoc' + ('  --step' if a.step else ''),
        f'Do day phoi: {job.thick_text()} (tren mat ga z {job.plate_z:g}; cao nhat z {job.z_max:g} mm). Phoi da kep chat, dung vi tri anh camera 2.',
        f'Spindle luc dau: {"dang gan G%d" % job.held if job.held else "TRONG"}; cac lo ga chua dung mui G1..G3 tuong ung.',
        'd_tool toi mat kep + protrusion mui CHUA doi chieu tren may: da cham thu 1 diem chua?',
        'Spindle SE QUAY THAT. Tay canh nut dung khan, che chan, kinh bao ho.',
        'Robot DANG O GOC (cac khop ve 0)? ' + ('Se gui CONFIRM (xac nhan goc).' if a.confirm_home
                                               else 'PLC da SAN SANG (D325 = 3), khong gui CONFIRM.')])


def main(argv=None):
    if hasattr(sys.stdout, 'reconfigure'):
        sys.stdout.reconfigure(errors='replace')
    a = parse_args(argv)
    if a.stdin_keys:
        sys.stdout = tcr.SafeOut(sys.stdout)
    ini = rconfig.read_ini()
    tier = ini['safety_tier'] if ini.has_section('safety_tier') else {}
    ov_max = float(tier.get('override_max', 0.1))
    if a.real and a.override > ov_max + 1e-9:
        sys.exit(f'--real voi override {a.override:g} > {ov_max:g} (config.ini [safety_tier]). Khong co --allow-fast o tool nay.')
    if a.real and a.no_prerun:
        sys.exit('--real khong dung duoc voi --no-prerun.')
    job = dr.Job.load(a.job)
    table = load_drill()
    rows, probs = dr.check_job(job, table)
    print(job_table(job, rows))
    if probs:
        print('VAN DE JOB (khong chay):')
        for p in probs:
            print('  -', p)
        return 1
    cfg_y, cfg = yaml_cfg.load(), rconfig.load()
    drive = qt.load_drive()
    planner = pl.Planner(cfg, Robot(cfg.params), override=a.override)
    steps, problems, info = build_job_plan(planner, cfg_y, job, table)
    print(tcy.describe(steps))
    tr = tip_report(planner, steps, info['held_at'], table)
    if tr:
        print('Dau mui thap nhat tren cac PTP khi dang gan mui: ' + ', '.join(f'{n.split()[0]} {z:.0f}' for n, z in tr) + ' mm')
    T = sum(s.T for s in steps)
    print(f'\nTong thoi gian ke hoach: {T:.0f} s | khe ho ga: ' + ', '.join(f'{n} {c:.1f} mm' for n, c in info['clearance'])
          + f' | ve home {info["home_clearance"]:.1f} mm | mui tren spindle luc xong: '
          + ('G%d' % info['held_end'] if info['held_end'] else 'trong'))
    if problems:
        print('VAN DE (khong chay):')
        for p in problems:
            print('  -', p)
        return 1
    p0 = drive.to_pulse(np.zeros(4))
    if a.no_prerun:
        return 0
    trace = [] if not a.real else None
    ok, msg = tcr.fake_prerun(steps, drive, cfg_y, p0, trace)
    print(('CHAY THU GIA LAP: DAT - ' if ok else 'CHAY THU GIA LAP: LOI - ') + msg)
    if not ok:
        return 1
    if not a.real:
        tcr.publish_sim(planner, cfg, drive, steps, trace, a, tier)
        print('Chua noi PLC that. Muon chay that: them --real (+ --confirm-home neu PLC chua xac nhan goc).')
        return 0

    import ptp_list
    mv = [s.move for s in steps if s.move is not None]
    sim = ptp_list.simulate(drive, mv, log=lambda *x: None)
    ptp_list.publish_preview(planner, cfg, mv, [], sim, a, tier, real=True)
    import plc_job as pj
    import run_confirm as rc
    from plc_comm import QPlc
    from spindle_link import Spindle
    from thread_store import ThreadStore
    import robot_reset as rr
    with QPlc() as plc:
        s, bad = tcr.precheck(plc.plc, need_ready=not a.confirm_home)
        print('\n--- TRANG THAI PLC THAT (chi doc) ---\n' + rr.format_state(s))
        if bad:
            print('\nKHONG chay:')
            for b in bad:
                print('  -', b)
            return 2
        if not rc.ask_yes('\n' + confirm_text(a, job, steps, cfg_y)):
            print('Khong xac nhan - dung.')
            return 1
        link = pj.Link(plc.plc, drive)
        link.feed = pj.udp_feed()
        keys = tcr.KeyWatch(a.stdin_keys).start()
        link.cancel = keys.cancel
        sp = Spindle(link, cfg_y, ThreadStore(real=True))
        print('>>> DANG CHAY THAT. Go STOP + Enter hoac Esc de HUY (dung spindle + robot, KHONG tu ve home). E-stop that van la cach dung chinh.')
        try:
            tcr.prepare_session(link, sp, p0, confirm=a.confirm_home, load=any(s.op == 'tighten' for s in steps))
        except BaseException as e:                            # noqa: BLE001
            print(f'LOI luc chuan bi ({type(e).__name__}: {e}): chua chay buoc nao.')
            return 3
        out = tcr.execute_guarded(link, sp, steps, keys, a.step)
        if not out['ok']:
            tcr.report_failure(out)
            return 3
    print(f'XONG (PLC THAT): {len(steps)} buoc, {len(job.points)} lo, robot ve home.')
    print(rc.held_line(info['held_end']))
    return 0


if __name__ == '__main__':
    sys.exit(main())
