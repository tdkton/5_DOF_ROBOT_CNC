"""Kiem chung xung QD75 phat ra: quy dao -> doan -> bang tam PLC -> QD75 gia lap -> goc khop -> mui dung cu.

    python -m robot.qd75_verify --demo ptp --override 0.2        (chay trong PC_Code)
    python -m robot.qd75_verify --demo line --override 0.1 --csv ra.csv

Moi buoc so sanh voi quy dao du dinh; khong can PLC. Voi PLC that: tools/qd75_live_compare.py
(so Md.20 doc ve voi chinh chuoi xung nay).
"""
import argparse
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from . import config as robot_config
from . import trajectory as tj
from .kinematics import Robot

REPO = Path(__file__).resolve().parents[2]
PLC_DIR = REPO / 'PC_Code' / 'plc_link'
for _p in (REPO / 'Shared', REPO / 'PLC_Simulation'):          # qd75_defs.py, qd75_sim.py (QD75 gia lap)
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))
import qd75_sim                                             # noqa: E402


def plc_module():
    """qd75_trajectory.py (PC_Code/plc_link): doan, bang tam, kiem tra truoc khi gui."""
    if str(PLC_DIR) not in sys.path:
        sys.path.insert(0, str(PLC_DIR))
    import qd75_trajectory
    return qd75_trajectory


@dataclass
class Report:
    emu: qd75_sim.Emulation
    q: np.ndarray                     # (m, 4) goc khop thuc tu xung (rad)
    segs: list
    checks: list = field(default_factory=list)        # (ten, dat?, chi tiet)
    stats: dict = field(default_factory=dict)

    @property
    def ok(self):
        return all(c[1] for c in self.checks)

    def text(self):
        out = [f"{'DAT ' if c[1] else 'LOI '} {c[0]}: {c[2]}" for c in self.checks]
        return '\n'.join(out)


def _tip(robot, cfg, q_joint):
    return np.array([cfg.to_world(robot.fk(cfg.joint_to_dh(q))[0]) for q in q_joint])


def verify(tr, drive, cfg, robot, acc_ms=None, step_ms=10, line=None, line_tol=0.5):
    """Quy dao du dinh `tr` -> bao cao kiem chung xung QD75 (Report).
    line = (p0, p1) mm he the gioi: kiem them mui dao (tu XUNG QD75) co nam tren duong thang p0-p1 khong."""
    mod = plc_module()
    acc_ms = mod.ACC1_MS if acc_ms is None else acc_ms
    segs = mod.segment(tr, drive)
    words = mod.stage_words(segs, drive)
    p_start = drive.to_pulse(tr.q[0])
    emu = qd75_sim.run(words, len(segs), drive, p0_joint=p_start, acc_ms=acc_ms, ref_joint=segs[0].ref)
    q = qd75_sim.to_joint_rad(emu, drive)
    rep = Report(emu, q, segs)
    add = lambda name, ok, msg: rep.checks.append((name, bool(ok), msg))

    # 1. bang tam giai ma lai == doan (hoan vi truc + tach 32 bit)
    st = qd75_sim.decode_stage(words, len(segs))
    perm = drive.axis_order
    addr_j = np.empty_like(st.addr)
    addr_j[:, perm] = st.addr
    same = np.array_equal(addr_j, np.array([s.addr for s in segs])) and \
        np.array_equal(st.speed, [s.speed for s in segs])
    add('Bang tam -> QD75 khong lech', same,
        f'{len(segs)} doan, dich 4 truc va toc do giai ma lai trung khop' if same else 'GIAI MA KHONG KHOP voi doan')

    # 2. diem cuoi dung tung xung
    p_end = drive.to_pulse(tr.q[-1])
    err_end = emu.p_joint[-1] - p_end
    add('Diem cuoi dung xung', not err_end.any(), f'xung cuoi {emu.p_joint[-1]} / mong muon {p_end}, lech {err_end}')

    # 3. tong xung phat = quang duong (khong mat / thua xung): moi truc tang don dieu trong doan don dieu
    d_axis = np.abs(np.diff(emu.p_axis, axis=0)).sum(axis=0)
    d_plan = np.abs(np.diff(np.vstack([p_start[perm]] + [s.addr[perm] for s in segs]), axis=0)).sum(axis=0)
    add('Tong xung tung truc', np.array_equal(d_axis, d_plan),
        f'phat {d_axis} / ke hoach {d_plan} (xung, theo truc 1..4)')

    # 4. toc do xung tung truc <= Pr.8, tong hop <= Pr.8 truc chuan (cua so step_ms)
    w = max(1, int(round(step_ms / 1000 / (emu.t[1] - emu.t[0])))) if len(emu.t) > 1 else 1
    dp = np.abs(emu.p_joint[w:] - emu.p_joint[:-w]) / (w * (emu.t[1] - emu.t[0])) if len(emu.t) > w else np.zeros((1, 4))
    f_peak = dp.max(axis=0)
    cmd_peak = f_peak / drive.qd75_gear
    over = cmd_peak > drive.vlim_pps * 1.001
    add('Toc do xung <= Pr.8 tung truc', not over.any(),
        'dinh ' + ', '.join(f'J{i + 1} {cmd_peak[i]:.0f}/{drive.vlim_pps[i]:.0f} ({100 * cmd_peak[i] / drive.vlim_pps[i]:.0f}%)'
                            for i in range(4)))
    vref = drive.vlim_pps[segs[0].ref]
    add('Toc do truc chuan <= Pr.8', emu.v.max() <= vref * 1.001,
        f'dinh {emu.v.max():.0f} / {vref:.0f} xung/s (truc chuan = J{segs[0].ref + 1}, Pr.20 = 1)')

    # 5. gioi han mem: goc tu xung trong [soft_min, soft_max]
    deg = np.degrees(q)
    lo, hi = np.degrees(cfg.soft_min), np.degrees(cfg.soft_max)
    out = [(i + 1, deg[:, i].min(), deg[:, i].max()) for i in range(4)
           if deg[:, i].min() < lo[i] - 1e-6 or deg[:, i].max() > hi[i] + 1e-6]
    add('Trong gioi han mem khop', not out,
        'goc khop ' + ', '.join(f'J{i + 1} [{deg[:, i].min():.1f}, {deg[:, i].max():.1f}]' for i in range(4))
        + ('' if not out else f'  -- VUOT: {out}'))
    p_max = np.abs(emu.p_axis).max()
    add('Khong tran so 32 bit', p_max < 2 ** 31, f'|xung| lon nhat {p_max}')

    # 6. mui dung cu: sai lech hinh hoc va theo thoi gian so voi quy dao du dinh
    k_e = max(1, int(round(step_ms / 1000 / (emu.t[1] - emu.t[0])))) if len(emu.t) > 1 else 1
    ie = np.unique(np.append(np.arange(0, len(emu.t), k_e), len(emu.t) - 1))
    tip_e = _tip(robot, cfg, q[ie])
    kp = max(1, int(round(step_ms / 1000 / max(tr.t[1] - tr.t[0], 1e-9)))) if len(tr.t) > 1 else 1
    ip = np.unique(np.append(np.arange(0, len(tr.t), kp), len(tr.t) - 1))
    tip_p = _tip(robot, cfg, tr.q[ip])
    # hinh hoc: khoang cach nho nhat toi cac mau quy dao (mau 10 ms, mui <= vai mm/mau -> sai so < 1 mm khi chay cham)
    dist = np.linalg.norm(tip_e[:, None, :] - tip_p[None, :, :], axis=2).min(axis=1)
    # theo thoi gian: cung t (neu QD75 ket thuc som / muon, doan thua giu nguyen diem cuoi)
    tp = np.array([tr.q[np.searchsorted(tr.t, min(t, tr.T)).clip(0, len(tr.t) - 1)] for t in emu.t[ie]])
    tip_t = _tip(robot, cfg, tp)
    dt_err = np.linalg.norm(tip_e - tip_t, axis=1)
    rep.stats = dict(T_plan=tr.T, T_emu=float(emu.t[-1]), geo_max=float(dist.max()), time_max=float(dt_err.max()),
                     tip=tip_e, tip_plan=tip_p, tip_t=tip_t, ie=ie)
    add('Mui dung cu bam duong du dinh', dist.max() < 1.0, f'lech hinh hoc lon nhat {dist.max():.2f} mm (nguong 1 mm)')
    add('Thoi gian chay', abs(emu.t[-1] - tr.T) < 0.15 * tr.T + 0.5,
        f'QD75 gia lap {emu.t[-1]:.2f} s / quy dao {tr.T:.2f} s; lech mui theo thoi gian toi da {dt_err.max():.1f} mm '
        f'(do QD75 doi toc khac quy dao ly tuong - mo hinh gan dung)')

    if line is not None:
        from .planner import seg_dist
        dl = seg_dist(tip_e, np.asarray(line[0], float), np.asarray(line[1], float))
        rep.stats['straight'] = float(dl.max())
        add('Duong thang (tu xung QD75)', dl.max() <= line_tol,
            f'mui khoan lech duong thang ly tuong toi da {dl.max():.2f} mm (nguong {line_tol:g} mm; noi suy khop giua cac diem {step_ms} ms)')

    # 7. kiem tra truoc khi gui cua chinh PC (giu nguyen logic qd75_trajectory.check_segments)
    msg, _, _ = mod.check_segments(segs, drive, p_start)
    add('Kiem tra truoc khi gui (PC)', not msg, 'khong canh bao' if not msg else ' | '.join(msg))
    return rep


def main():
    ap = argparse.ArgumentParser(description='Kiem chung xung QD75 -> mo phong')
    ap.add_argument('--demo', choices=['ptp', 'line'], default='ptp')
    ap.add_argument('--override', type=float, default=0.2)
    ap.add_argument('--csv', help='ghi t, xung 4 khop, goc khop (do)')
    a = ap.parse_args()
    cfg = robot_config.load()
    robot = Robot(cfg.params)
    mod = plc_module()
    drive = mod.load_drive()
    tr = mod.demo_trajectory(a.demo, a.override)
    rep = verify(tr, drive, cfg, robot)
    print(f"Quy dao '{a.demo}' override {a.override:g}: {len(rep.segs)} doan, "
          f"{len(rep.emu.t)} mau xung (1 ms)")
    print(rep.text())
    print('KET LUAN:', 'DAT' if rep.ok else 'CO LOI')
    if a.csv:
        np.savetxt(a.csv, np.c_[rep.emu.t, rep.emu.p_joint, np.degrees(rep.q)], delimiter=',',
                   header='t,p1,p2,p3,p4,q1_deg,q2_deg,q3_deg,q4_deg', comments='', fmt='%.6g')
    return 0 if rep.ok else 1


if __name__ == '__main__':
    sys.exit(main())
