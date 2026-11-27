"""Vi du 1 chu ky khoan (2 lo) cho docs/QUY_HOACH_QUY_DAO_PC_PLC.md

Di qua DUNG cac ham that: IK -> ptp()/cartesian() -> check() -> segment() -> check_segments() -> stage_words()
va in bang so lieu tung chuyen dong (khong gui xuong PLC).

Chay (tu thu muc PC_Code):
    .venv\\Scripts\\python.exe -X utf8 tools\\vi_du_chu_ky_khoan.py
"""
import sys
from dataclasses import replace
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'plc_link'))
sys.path.insert(0, str(ROOT.parent / 'Shared'))
from robot import config as robot_config  # noqa: E402
from robot import trajectory as tj  # noqa: E402
from robot.kinematics import Robot  # noqa: E402
import qd75_trajectory as qd  # noqa: E402

OUT = ROOT / 'docs' / 'quy_hoach_pc_plc'
OUT.mkdir(parents=True, exist_ok=True)
INK, MUTED = '#2b2b29', '#8a8984'
plt.rcParams.update({'font.size': 9, 'axes.edgecolor': MUTED, 'axes.labelcolor': INK, 'xtick.color': MUTED,
                     'ytick.color': MUTED, 'axes.grid': True, 'grid.color': '#e6e5e0', 'grid.linewidth': 0.6,
                     'axes.spines.top': False, 'axes.spines.right': False, 'lines.linewidth': 1.8})

# ------------------------------------------------------------ thong so job ----
Z_TOP = 50.0          # mat tren phoi (mm, he the gioi)
H_SAFE = 30.0         # mat phang an toan tren phoi
H_APP = 2.0           # diem tiep can tren mat phoi
DEPTH = 8.0           # chieu sau lo
PECK = 4.0            # chieu sau moi lan mo
FEED = 2.0            # toc do an dao (mm/s)
A_FEED, J_FEED = 5.0, 15.0   # gia toc / jerk doan an dao: Tj = a/j = 0.33 s >= 1/F_MIN
HOLES = [np.array([150.0, 350.0]), np.array([-200.0, 340.0])]
PITCH = np.radians(-90)

# ---------------------------------------------------- chong rung (bac 7) ----
F_MIN = 3.0           # tan so rieng thap nhat gia dinh (Hz) - CHUA DO
A_TOL = 0.02          # rung du cho phep o mui dao (mm)


def _envelope(c=(0, 0, 0, 0, 35, -84, 70, -20)):
    """R(fT) bao tren (khong can) cua profile da thuc: rung du A = D * R(fT), D = quang duong mui dao."""
    tau = np.linspace(0, 1, 8001)
    s2 = np.polynomial.Polynomial(c).deriv(2)(tau)
    fT = np.linspace(0.3, 60, 3000)
    R = np.array([abs(np.trapezoid(s2 * np.exp(-2j * np.pi * x * tau), tau)) / (2 * np.pi * x) for x in fT])
    return fT, np.maximum.accumulate(R[::-1])[::-1]


FT, ENV = _envelope()


def n_robust(ratio):
    """fT nho nhat de R(f'T) <= ratio voi moi f' >= f."""
    ok = ENV <= ratio
    return float(FT[np.argmax(ok)]) if ok.any() else float(FT[-1])


# ------------------------------------------------------------------ main ----
def tip_len(cfg, robot, q0, q1, n=200):
    s = np.linspace(0, 1, n)
    p = np.array([cfg.to_world(robot.fk(cfg.joint_to_dh(q0 + x * (q1 - q0)))[0]) for x in s])
    return float(np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1)))


def tip_speed(cfg, robot, tr):
    p = np.array([cfg.to_world(robot.fk(cfg.joint_to_dh(q))[0]) for q in tr.q])
    return np.linalg.norm(np.gradient(p, tr.t, axis=0), axis=1), p


def main():
    cfg = robot_config.load()
    robot = Robot(cfg.params)
    lim = tj.load_limits()
    drive = qd.load_drive()
    q = np.zeros(4)                                     # bat dau o home (sau OPR)
    moves = []

    def add(name, kind, tr, note=''):
        nonlocal q
        segs = qd.segment(tr, drive)
        p0 = drive.to_pulse(tr.q[0])
        msg, v_axis, t_tr = qd.check_segments(segs, drive, p0)
        v, p = tip_speed(cfg, robot, tr)
        moves.append(dict(name=name, kind=kind, tr=tr, segs=segs, msg=msg, k=tj.check(tr, lim)['k'],
                          words=len(segs) * qd.STAGE_WORDS, vtip=v.max(), p=p, note=note, p0=p0))
        q = tr.q[-1]

    def ptp_to(p_xyz, name):
        ik = tj.ik_solver(cfg, robot, q)
        q1 = ik(p_xyz, PITCH)
        if q1 is None:
            raise SystemExit(f'IK that bai: {p_xyz}')
        D = tip_len(cfg, robot, q, q1)
        N = n_robust(A_TOL / max(D, 1e-6))
        T_rob = N / F_MIN
        tr = tj.ptp(q, q1, lim, 'septic', T_min=T_rob)
        T_lim = tj.ptp(q, q1, lim, 'septic').T
        add(name, 'PTP bậc 7', tr, f'D={D:.0f} mm, N={N:.1f}, T_lim={T_lim:.2f} s, T_rob={T_rob:.2f} s')

    def line_to(p_xyz, name, feed=None):
        ik = tj.ik_solver(cfg, robot, q)
        p_now = cfg.to_world(robot.fk(cfg.joint_to_dh(q))[0])
        L = replace(lim, tool_v=feed, tool_a=A_FEED, tool_j=J_FEED) if feed else lim
        kind = 'scurve' if feed else 'septic'            # an dao: can doan toc do khong doi
        tr = tj.cartesian(tj.line_path(p_now, p_xyz, PITCH), L, ik, kind)
        add(name, ('Thẳng S-curve' if feed else 'Thẳng bậc 7'), tr, f'{np.linalg.norm(p_xyz - p_now):.1f} mm'
            + (f' @ {feed:g} mm/s' if feed else ''))

    for i, (x, y) in enumerate(HOLES, 1):
        P_safe = np.array([x, y, Z_TOP + H_SAFE])
        P_app = np.array([x, y, Z_TOP + H_APP])
        ptp_to(P_safe, f'L{i}.1 PTP → trên lỗ {i}')
        line_to(P_app, f'L{i}.2 Hạ xuống tiếp cận')
        d = 0.0
        k = 0
        while d < DEPTH - 1e-9:
            k += 1
            d_new = min(d + PECK, DEPTH)
            if d > 0:
                line_to(np.array([x, y, Z_TOP - d + 0.5]), f'L{i}.3.{k}a Về lại đáy lỗ (−0.5)')
            line_to(np.array([x, y, Z_TOP - d_new]), f'L{i}.3.{k}b Ăn dao tới {d_new:g} mm', feed=FEED)
            line_to(P_app, f'L{i}.3.{k}c Rút thoát phoi')
            d = d_new
        line_to(P_safe, f'L{i}.4 Rút lên mặt an toàn')
    tr = tj.ptp(q, np.zeros(4), lim, 'septic')
    add('V. PTP về home', 'PTP bậc 7', tr, 'không cần chống rung')

    print(f'{"chuyen dong":34s} {"profile":14s} {"T(s)":>6s} {"k":>5s} {"doan":>5s} {"word":>6s} '
          f'{"vtip":>6s}  ghi chu')
    tot_T = 0
    for m in moves:
        tot_T += m['tr'].T
        print(f"{m['name']:34s} {m['kind']:14s} {m['tr'].T:6.2f} {m['k']:5.2f} {len(m['segs']):5d} "
              f"{m['words']:6d} {m['vtip']:6.1f}  {m['note']}  {'; '.join(m['msg'])}")
    print(f'Tong thoi gian chuyen dong: {tot_T:.1f} s, {len(moves)} lan nap')

    m = moves[0]
    print('\nVi du ma hoa 3 doan dau cua', m['name'], '| p_start (xung)', m['p0'])
    w = qd.stage_words(m['segs'][:3])
    for k, s in enumerate(m['segs'][:3]):
        print(f'  doan {k + 1}: id {s.ident:04X} toc do {s.speed} pps  dich {s.addr}  dt {s.dt * 1000:.0f} ms')
        print('     D%d..: %s' % (qd.D_STAGE + 16 * k, w[16 * k:16 * k + 16]))
    last = m['segs'][-1]
    print(f'  doan cuoi ({len(m["segs"])}): id {last.ident:04X}')
    print('\nN(fT) bac 7 theo A_tol/D:', {r: round(n_robust(r), 1) for r in (1e-3, 3e-4, 1e-4, 3e-5, 1e-5)})

    # ---- hinh: 1 chu ky (z mui dao + toc do mui dao theo thoi gian) ----
    fig, ax = plt.subplots(3, 1, figsize=(9, 7.4), sharex=True)
    t0 = 0.0
    cols = {'PTP bậc 7': '#2a78d6', 'Thẳng bậc 7': '#1baf7a', 'Thẳng S-curve': '#d6452a'}
    for m in moves:
        t = m['tr'].t + t0
        c = cols[m['kind']]
        ax[0].plot(t, m['p'][:, 2], color=c)
        v, _ = tip_speed(cfg, robot, m['tr'])
        ax[1].plot(t, v, color=c)
        ax[2].plot(t, np.degrees(m['tr'].q), color=c, lw=1)
        ax[0].axvline(t0, color='#e6e5e0', lw=0.8)
        t0 = t[-1]
    for k, c in cols.items():
        ax[0].plot([], [], color=c, label=k)
    ax[0].legend(frameon=False, loc='upper center', ncol=3)
    ax[0].set_ylabel('z mũi dao (mm)')
    ax[1].set_ylabel('|v| mũi dao (mm/s)')
    ax[2].set_ylabel('góc khớp q1..q4 (°)')
    ax[2].set_xlabel('Thời gian chuyển động cộng dồn (s) – chưa tính thời gian nạp / chờ')
    fig.suptitle('Hình 4 – Một chu kỳ khoan 2 lỗ: mỗi đoạn màu = một lần nạp xuống QD75', color=INK)
    fig.tight_layout()
    fig.savefig(OUT / 'hinh_4_chu_ky_khoan.png', dpi=150)
    plt.close(fig)

    # ---- hinh: duong bao R(fT) ----
    fig, ax = plt.subplots(figsize=(8, 3.6))
    ax.semilogy(FT, ENV, color='#1baf7a', label='bậc 7 (đường bao trên)')
    for cc, lab, col in (((0, 0, 0, 10, -15, 6), 'bậc 5', '#2a78d6'),):
        f2, e2 = _envelope(cc)
        ax.semilogy(f2, e2, color=col, label=lab)
    ax.set_xlim(0, 40)
    ax.set_ylim(1e-6, 1e-1)
    ax.set_xlabel('f_min · T')
    ax.set_ylabel('R = rung dư / quãng đường mũi dao')
    ax.legend(frameon=False)
    ax.set_title('Hình 3 – Tra N = f_min·T theo tỉ số A_tol / D (không cản, an toàn)', color=INK)
    fig.tight_layout()
    fig.savefig(OUT / 'hinh_3_duong_bao_N.png', dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    main()
