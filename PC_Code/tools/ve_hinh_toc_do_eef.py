"""Hinh + so lieu cho docs/TOC_DO_EEF_THEO_PROFILE.md -> docs/toc_do_eef/*.png

So sanh toc do / gia toc / jerk cua MUI DAO (end-effector) khi chay PTP trong khong gian khop
voi cac profile: hinh thang, bac 3, bac 5, bac 7, bac 9, S-curve 7 doan.

Chay (tu thu muc PC_Code):
    .venv\\Scripts\\python.exe -X utf8 tools\\ve_hinh_toc_do_eef.py
"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from robot import config as robot_config  # noqa: E402
from robot import trajectory as tj  # noqa: E402
from robot.kinematics import Robot  # noqa: E402

OUT = ROOT / 'docs' / 'toc_do_eef'
OUT.mkdir(parents=True, exist_ok=True)
INK, MUTED = '#2b2b29', '#8a8984'
C = {'Hình thang': '#8a8984', 'Bậc 3': '#d6452a', 'Bậc 5': '#2a78d6', 'Bậc 7': '#1baf7a',
     'Bậc 9': '#8e5bd6', 'S-curve 7 đoạn': '#eda100'}
plt.rcParams.update({'font.size': 9, 'axes.edgecolor': MUTED, 'axes.labelcolor': INK, 'xtick.color': MUTED,
                     'ytick.color': MUTED, 'axes.grid': True, 'grid.color': '#e6e5e0', 'grid.linewidth': 0.6,
                     'axes.spines.top': False, 'axes.spines.right': False, 'lines.linewidth': 2})
DT = 1e-3

POLY = {'Bậc 3': [0, 0, 3, -2],
        'Bậc 5': [0, 0, 0, 10, -15, 6],
        'Bậc 7': [0, 0, 0, 0, 35, -84, 70, -20],
        'Bậc 9': [0, 0, 0, 0, 0, 126, -420, 540, -315, 70]}
SMOOTH = {'Hình thang': False, 'Bậc 3': False}          # gia toc nhay bac -> jerk vo han


# ------------------------------------------------------- profile vo huong ----
def gains(c):
    p = np.polynomial.Polynomial(c)
    x = np.linspace(0, 1, 100001)
    return [float(np.abs(p.deriv(n)(x)).max()) for n in (1, 2, 3)]


def s_profile(name, sv, sa, sj, T_fixed=None):
    """-> t, s, sd, sdd cho bien s: 0 -> 1 voi gioi han (sv, sa, sj)."""
    if name == 'Hình thang':
        t, s, v, a = tj.trapezoid(1.0, sv, sa, dt=DT)
        if T_fixed:                                     # giu dang, gian thoi gian
            k = T_fixed / t[-1]
            return t * k, s, v / k, a / k**2
        return t, s, v, a
    if name == 'S-curve 7 đoạn':
        p = tj.DoubleS(1.0, sv, sa, sj)
        k = T_fixed / p.T if T_fixed else 1.0
        t = np.arange(0, p.T + DT / 2, DT)
        s, v, a, _ = p(t)
        return t * k, s, v / k, a / k**2
    c = POLY[name]
    kv, ka, kj = gains(c)
    T = T_fixed or max(kv / sv, np.sqrt(ka / sa), 0 if name == 'Bậc 3' else np.cbrt(kj / sj))
    t = np.arange(0, T + DT / 2, DT)
    p = np.polynomial.Polynomial(c)
    x = t / T
    return t, p(x), p.deriv(1)(x) / T, p.deriv(2)(x) / T**2


# ------------------------------------------------------------- mui dao ----
def tip_path(cfg, robot, q0, q1, s):
    dq = q1 - q0
    return np.array([cfg.to_world(robot.fk(cfg.joint_to_dh(q0 + si * dq))[0]) for si in s])


def run(cfg, robot, lim, q0, q1, T_fixed=None):
    dq = q1 - q0
    m = np.abs(dq) > 1e-9
    sv, sa, sj = (np.min(L[m] / np.abs(dq[m])) for L in (lim.v, lim.a, lim.j))
    out = {}
    for name in C:
        t, s, sd, sdd = s_profile(name, sv, sa, sj, T_fixed)
        p = tip_path(cfg, robot, q0, q1, s)
        v = np.gradient(p, t, axis=0)
        a = np.gradient(v, t, axis=0)
        j = np.gradient(a, t, axis=0)
        out[name] = dict(t=t, s=s, p=p, v=np.linalg.norm(v, axis=1), a=np.linalg.norm(a, axis=1),
                         j=np.linalg.norm(j, axis=1), qd=np.outer(sd, dq))
    return out


def summary(R):
    rows = []
    for name, d in R.items():
        L = np.sum(np.linalg.norm(np.diff(d['p'], axis=0), axis=1))
        T = d['t'][-1]
        jmax = np.percentile(d['j'], 99.5) if SMOOTH.get(name, True) else np.inf
        rows.append((name, T, d['v'].max(), L / T, d['a'].max(), jmax, d['v'].max() / (L / T)))
    return rows


# --------------------------------------------------------------- hinh ----
def hinh_1(R, title, fname):
    fig, ax = plt.subplots(3, 1, figsize=(8, 7.4), sharex=True)
    for name, d in R.items():
        ax[0].plot(d['t'], d['v'], color=C[name], label=f"{name} (T = {d['t'][-1]:.2f} s)")
        ax[1].plot(d['t'], d['a'], color=C[name], lw=1.6)
        if SMOOTH.get(name, True):
            ax[2].plot(d['t'][3:-3], d['j'][3:-3], color=C[name], lw=1.4)
        else:
            a = d['a']
            idx = np.where(np.abs(np.diff(a)) > 0.05 * a.max())[0]
            ax[2].vlines(d['t'][idx], 0, 1e9, color=C[name], lw=2)
    ax[0].set_ylabel('Tốc độ mũi dao |v| (mm/s)')
    ax[1].set_ylabel('|gia tốc| (mm/s²)')
    ax[2].set_ylabel('|jerk| (mm/s³)')
    jtop = max(np.percentile(d['j'], 99) for n, d in R.items() if SMOOTH.get(n, True)) * 1.6
    ax[2].set_ylim(0, jtop)
    ax[2].text(0.01, 0.88, 'vạch đứng = jerk vô hạn (hình thang, bậc 3)', transform=ax[2].transAxes, color=INK)
    ax[0].legend(frameon=False, fontsize=8, loc='upper right')
    ax[2].set_xlabel('Thời gian (s)')
    fig.suptitle(title, color=INK)
    fig.tight_layout()
    fig.savefig(OUT / fname, dpi=150)
    plt.close(fig)


def hinh_duong_di(R, cfg, robot, q0, q1, p_a, p_b):
    d = next(iter(R.values()))
    s = np.linspace(0, 1, 401)
    p = tip_path(cfg, robot, q0, q1, s)
    dpds = np.linalg.norm(np.gradient(p, s, axis=0), axis=1)
    fig, ax = plt.subplots(1, 2, figsize=(9, 3.8))
    ax[0].plot(p[:, 0], p[:, 1], color=INK)
    ax[0].plot([p_a[0], p_b[0]], [p_a[1], p_b[1]], color=MUTED, ls='--', lw=1)
    ax[0].plot(*p_a[:2], 'o', color='#2a78d6')
    ax[0].plot(*p_b[:2], 's', color='#d6452a')
    ax[0].plot(0, 0, '+', color=MUTED, ms=12)
    ax[0].set_aspect('equal')
    ax[0].set_xlabel('x (mm)')
    ax[0].set_ylabel('y (mm)')
    ax[0].set_title('Nhìn từ trên: PTP (đen) vs đường thẳng (đứt)', color=INK)
    ax2 = ax[1]
    ax2.plot(s, dpds, color=INK)
    ax2.set_xlabel('s (tiến độ quỹ đạo, 0 → 1)')
    ax2.set_ylabel('|dp/ds| (mm)')
    ax2.set_title('Hệ số hình học |dp/ds| = |J(q)·Δq|', color=INK)
    ax3 = ax2.twinx()
    ax3.plot(s, p[:, 2], color='#1baf7a', lw=1.2, ls='--')
    ax3.set_ylabel('z mũi dao (mm, đứt)', color='#1baf7a')
    ax3.spines['right'].set_visible(True)
    fig.suptitle('Hình 1 – Đường đi của mũi dao khi chạy PTP trong không gian khớp', color=INK)
    fig.tight_layout()
    fig.savefig(OUT / 'hinh_1_duong_di.png', dpi=150)
    plt.close(fig)
    return dpds.min(), dpds.max(), np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1)), np.linalg.norm(p_b - p_a), \
        p[:, 2].min(), p[:, 2].max()


def hinh_chuan_hoa(R):
    fig, ax = plt.subplots(figsize=(8, 3.8))
    for name, d in R.items():
        x = d['t'] / d['t'][-1]
        L = np.sum(np.linalg.norm(np.diff(d['p'], axis=0), axis=1))
        ax.plot(x, d['v'] / (L / d['t'][-1]), color=C[name], label=name)
    ax.axhline(1, color=MUTED, ls=':', lw=1)
    ax.set_xlabel('t / T')
    ax.set_ylabel('|v| / tốc độ trung bình')
    ax.legend(frameon=False, fontsize=8, ncol=2)
    ax.set_title('Hình 4 – Dạng tốc độ mũi dao, chuẩn hoá theo thời gian và tốc độ trung bình', color=INK)
    fig.tight_layout()
    fig.savefig(OUT / 'hinh_4_chuan_hoa.png', dpi=150)
    plt.close(fig)


def print_table(title, rows):
    print(title)
    print(f"{'profile':16s} {'T(s)':>6s} {'vmax':>7s} {'vtb':>7s} {'amax':>8s} {'jmax':>9s} {'vmax/vtb':>8s}")
    for r in rows:
        print(f'{r[0]:16s} {r[1]:6.2f} {r[2]:7.1f} {r[3]:7.1f} {r[4]:8.1f} {r[5]:9.0f} {r[6]:8.2f}')


def main():
    cfg = robot_config.load()
    robot = Robot(cfg.params)
    lim = tj.load_limits()
    pitch = np.radians(-90)
    p_a, p_b = np.array([150.0, 350, 80]), np.array([-350.0, 100, 150])   # 2 lo khoan, dao chi xuong
    ik = tj.ik_solver(cfg, robot, np.zeros(4))
    q0 = ik(p_a, pitch)
    q1 = ik(p_b, pitch)
    print('q0 (deg)', np.round(np.degrees(q0), 2), ' q1 (deg)', np.round(np.degrees(q1), 2))
    print('kiem tra FK:', np.round(cfg.to_world(robot.fk(cfg.joint_to_dh(q0))[0]), 2),
          np.round(cfg.to_world(robot.fk(cfg.joint_to_dh(q1))[0]), 2))

    R = run(cfg, robot, lim, q0, q1)
    geo = hinh_duong_di(R, cfg, robot, q0, q1, p_a, p_b)
    print('|dp/ds| min/max %.1f / %.1f mm, duong PTP %.1f mm, thang %.1f mm, z %.1f..%.1f' % geo)
    hinh_1(R, 'Hình 2 – Mũi dao, mỗi profile chạy nhanh nhất có thể trong giới hạn khớp', 'hinh_2_toi_thieu.png')
    print_table('--- moi profile T ngan nhat ---', summary(R))

    T_same = 4.0
    R2 = run(cfg, robot, lim, q0, q1, T_fixed=T_same)
    hinh_1(R2, f'Hình 3 – Mũi dao, mọi profile cùng thời gian T = {T_same:g} s', 'hinh_3_cung_T.png')
    print_table(f'--- cung T = {T_same} s ---', summary(R2))
    hinh_chuan_hoa(R2)

    # khop nao quyet dinh?
    dq = q1 - q0
    print('dq (deg)', np.round(np.degrees(dq), 2))
    print('ti le |dq|/v_max (s):', np.round(np.abs(dq) / lim.v, 3))


if __name__ == '__main__':
    main()
