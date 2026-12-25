"""Quy trinh TU DONG (mo phong, khong noi PLC): camera 2 tim phoi -> kiem trong vung -> ke hoach khoan toi uu + kiem va cham ->
camera 1 kiem dao tai moi diem thay dao -> (goi ben ngoai: dua ke hoach qua PLC gia lap). Moi buoc luu anh + nhat ky (vision_log.RunLog).

Tat ca la MO PHONG: phoi that, trang thai dao that va loi cam bien deu do chuong trinh dat ra (SimState), anh la anh ve (sim_camera).
Dung som voi ly do + de xuat khi: khong thay phoi, phoi ra ngoai tam nhin / ngoai vung khoan, camera 1 bao sai dao.
"""
from dataclasses import dataclass, field

import numpy as np

from . import camera_check as cck
from . import drill_plan as dp
from . import tool_change as tc
from . import tool_rack
from . import vision_log as vlog
from . import vision_tool as vt
from . import vision_work as vw
from . import work_area as wa


@dataclass
class SimState:
    """Trang thai THAT cua the gioi mo phong (khac voi trang thai mong doi cua ke hoach)."""
    wp_x: float = 20.0
    wp_y: float = 400.0
    wp_theta: float = 10.0
    held0: int = -1                       # dao dang gan luc bat dau (-1 trong, 0..3 = G1..G4)
    fault: str = 'none'                   # xem camera_check.FAULTS; chi ap vao lan thay dao dau tien phu hop


@dataclass
class AutoResult:
    status: str                           # 'ok' | 'stopped'
    stage: str = ''
    reason: str = ''
    proposals: list = field(default_factory=list)
    work: object = None
    plan: object = None
    log: object = None
    checks: list = field(default_factory=list)


def _stop(log, res, stage, reason, proposals=()):
    log.event('stop', stage=stage, reason=reason, proposals=list(proposals))
    res.status, res.stage, res.reason, res.proposals = 'stopped', stage, reason, list(proposals)
    return res


def run(job, state, planner, log=None, use_collision=True, check_tools=True, robot=None, cfg=None, progress=print):
    """Chay tu dong den het buoc ke hoach + kiem dao. -> AutoResult (res.plan.moves san sang dua qua PLC gia lap)."""
    cfg = cfg or planner.cfg
    robot = robot or planner.robot
    log = log or vlog.RunLog('auto')
    res = AutoResult('ok', log=log)
    rc, cc = tool_rack.load_cfg(), tc.ChangeCfg()
    wc = wa.load_cfg()

    # ---- 1. camera 2: tim phoi (robot o home, khong che) ----
    cc2 = cck.load_work_cfg()
    if cc2 is None:
        return _stop(log, res, 'camera2', 'config.ini khong bat [camera_work]: khong co camera 2', ['Bat [camera_work] enabled = true'])
    progress('Camera 2: chup vung khoan (robot o home)...')
    wv = vw.WorkVision(cc2, wc=wc)
    img = wv.render(state.wp_x, state.wp_y, state.wp_theta, robot, cfg, np.zeros(4))
    wres = wv.detect(img)
    res.work = wres
    holes_w = vw.holes_to_world([[h.u, h.v] for h in job.holes], wres) if wres.found else []
    log.event('camera2_shot', image=vlog.annotate_work(img, wv.cam, wres, wv.z_top, holes_w, 'camera 2 @ home'),
              found=wres.found, x=wres.x, y=wres.y, theta=wres.theta_deg, iou=wres.iou, inside=wres.inside, notes=wres.notes,
              true=dict(x=state.wp_x, y=state.wp_y, theta=state.wp_theta),
              err_mm=float(np.hypot(wres.x - state.wp_x, wres.y - state.wp_y)) if wres.found else None)
    progress('  ' + wres.summary())
    if not wres.found:
        return _stop(log, res, 'camera2', 'không thấy phôi trong ảnh camera 2', ['Kiểm tra phôi đã đặt trong vùng nhìn camera 2', 'Kiểm tra đèn / tương phản'])
    if not wres.in_view or wres.iou < vw.IOU_MIN:
        return _stop(log, res, 'camera2', 'phôi bị che hoặc nằm sát mép ảnh: ' + '; '.join(wres.notes), ['Đặt lại phôi vào giữa tầm nhìn', 'Dời robot khỏi tầm nhìn rồi chụp lại'])
    if not wres.inside:
        hint = f'dịch phôi ({wres.shift_hint[0]:+.0f}, {wres.shift_hint[1]:+.0f}) mm' if wres.shift_hint else 'đặt lại phôi vào bán khuyên r 345…495, y ≥ 200 mm'
        return _stop(log, res, 'workspace', f'phôi chưa nằm trọn trong vùng khoan ({wres.inside_frac * 100:.0f}% diện tích trong)', [hint])

    # ---- 2. ke hoach + va cham ----
    cw = None
    if use_collision:
        try:
            from . import collision
            cw = collision.CollisionWorld(robot, cfg, [c for c in (cck.load_cfg(), cc2) if c is not None], wc=wc, rc=rc)
            cw.set_workpiece(wres.x, wres.y, wres.theta_deg, wv.wp.length, wv.wp.width, wv.wp.thickness, wv.z_top)
        except ImportError:
            progress('  (chưa có robot/collision.py: bỏ qua kiểm va chạm)')
    progress('Lập kế hoạch khoan (nhóm theo mũi, sắp thứ tự, kiểm va chạm)...')
    plan = dp.plan_job(job, wres, planner, held0=state.held0, collision=cw, rc=rc, cc=cc)
    res.plan = plan
    log.event('plan', n_moves=len(plan.moves), T=plan.T, tool_changes=plan.tool_changes, groups=plan.groups,
              order=[n for _, n in plan.order], skipped=plan.skipped, est_s=plan.est_s, naive_s=plan.naive_s,
              hits={k: [h.__dict__ for h in v] for k, v in plan.hits.items()})
    progress(f'  {len(plan.moves)} chuyển động, ~{plan.T:.0f} s, {plan.tool_changes} lần thay khoan, bỏ qua {len(plan.skipped)} lỗ; '
             f'mô hình chọn thứ tự: {plan.est_s:.0f} s so với {plan.naive_s:.0f} s nếu khoan theo thứ tự file')
    if not plan.moves:
        return _stop(log, res, 'plan', 'không lập được chuyển động nào', [f'{n}: {w}' for n, w in plan.skipped[:5]])

    # ---- 3. camera 1 tai moi diem thay dao ----
    if check_tools and plan.events:
        tv = vt.ToolVision()
        cho, _ = tc.standby_insert(rc, cc)
        mouths = tool_rack.hole_mouths(rc)
        fault, used = state.fault, False
        for ev in plan.events:
            k, stage = ev['k'], ev['stage']
            th, to = ev['held'], set(ev['occ'])
            if fault != 'none' and not used:                      # chen loi vao TRANG THAI THAT (anh se thay loi)
                if fault == 'release_fail' and stage == 'post_release':
                    th, to, used = k, to - {k}, True
                elif fault == 'load_fail' and stage == 'post_load':
                    th, to, used = -1, to | {k}, True
                elif fault == 'new_empty' and stage == 'pre_load':
                    to, used = to - {k}, True
                elif fault == 'wrong_tool' and stage == 'post_load':
                    th, used = (k + 1) % 4, True
            obs = tv.observe(cho[k], mouths, th, to)
            title = f'{cck.STAGES[stage]} G{k + 1}'
            seen = obs.seen_held
            bad = cck.compare_state(ev['e_held'], ev['e_occ'], seen if seen != -2 else -1, obs.seen_occ, k) if seen != -2 else []
            if seen == -2:
                bad = [('vision_unsure', f'đường kính đo {obs.bit.diameter_mm:.2f} mm không khớp rõ với mũi khoan nào (tin cậy {obs.confidence:.2f})')]
            log.event('camera1_shot', image=vlog.annotate_tool(obs.image, tv.cam, cho[k], obs, title, tv.diameters), stage=stage, k=k,
                      diameter_mm=obs.bit.diameter_mm, width_px=obs.bit.width_px, seen_held=seen, seen_occ=sorted(obs.seen_occ),
                      expected_held=ev['e_held'], expected_occ=sorted(ev['e_occ']), ok=not bad, bad=[t for _, t in bad])
            res.checks.append(dict(stage=stage, k=k, ok=not bad, obs=obs, bad=bad))
            progress(f'Camera 1 – {title}: ' + ('khớp' if not bad else 'SAI – ' + '; '.join(t for _, t in bad)) + f' ({obs.summary()})')
            if bad:
                props = cck.propose(stage, [c for c, _ in bad], k, (set(ev['e_occ']) | to) - {k}, 2.0)
                return _stop(log, res, f'camera1/{stage}', f'{title}: ' + '; '.join(t for _, t in bad), props)
    log.event('done', ok=True)
    return res
