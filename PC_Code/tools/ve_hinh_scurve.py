"""Hinh cho docs/QUY_DAO_S_CURVE_PLC.md -> docs/quy_dao_scurve/*.png

Chay (tu thu muc PC_Code):
    .venv\\Scripts\\python.exe -X utf8 tools\\ve_hinh_scurve.py
"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from scipy.integrate import solve_ivp  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'plc_link'))
sys.path.insert(0, str(ROOT.parent / 'Shared'))
from robot import trajectory as tj  # noqa: E402

OUT = ROOT / 'docs' / 'quy_dao_scurve'
OUT.mkdir(parents=True, exist_ok=True)
C = ['#2a78d6', '#eb6834', '#1baf7a', '#eda100']        # thu tu co dinh: J1..J4 / profile 1..3
INK, MUTED = '#2b2b29', '#8a8984'
plt.rcParams.update({'font.size': 9, 'axes.edgecolor': MUTED, 'axes.labelcolor': INK, 'xtick.color': MUTED,
                     'ytick.color': MUTED, 'axes.grid': True, 'grid.color': '#e6e5e0', 'grid.linewidth': 0.6,
                     'axes.spines.top': False, 'axes.spines.right': False, 'lines.linewidth': 2})


def j4_profiles():
    lim = tj.load_limits()
    h, v, a, j = 60.0, *np.degrees([lim.v[3], lim.a[3], lim.j[3]])       # J4 quay 60 do
    t1, s1, v1, a1 = tj.trapezoid(h, v, a, dt=0.001)
    j1 = np.gradient(a1, t1)
    out = {'Hình thang (cũ)': (t1, s1, v1, a1, j1)}
    for name, K in (('Đa thức bậc 5', tj.QuinticProfile), ('S-curve 7 đoạn', tj.DoubleS)):
        p = K.fit(h, v, a, j)
        t = np.linspace(0, p.T, 3001)
        s, vv, aa, jj = p(t)
        out[name] = (t, s * h, vv * h, aa * h, jj * h)
    return out, (v, a, j)


def hinh_1(prof, lim):
    fig, ax = plt.subplots(4, 1, figsize=(7.5, 7.6), sharex=True)
    labels = ['Góc (°)', 'Vận tốc (°/s)', 'Gia tốc (°/s²)', 'Jerk (°/s³)']
    for k, (name, d) in enumerate(prof.items()):
        for r in range(4):
            y = d[r + 1]
            if r == 3 and k == 0:                       # jerk hinh thang = xung -> ve vach dung
                ax[r].vlines(d[0][np.abs(y) > 1e3], 0, np.sign(y[np.abs(y) > 1e3]) * 380, color=C[0], lw=2)
                continue
            ax[r].plot(d[0], y, color=C[k], label=name)
    for r, lab in enumerate(labels):
        ax[r].set_ylabel(lab)
    for r, val in ((1, lim[0]), (2, lim[1]), (3, lim[2])):
        for sg in (1, -1):
            ax[r].axhline(sg * val, color=MUTED, ls='--', lw=1)
    ax[3].set_ylim(-400, 400)
    ax[3].text(0.02, 0.86, 'hình thang: jerk = xung vô hạn (vạch đứng)', transform=ax[3].transAxes, color=INK)
    ax[0].legend(loc='lower right', frameon=False)
    ax[3].set_xlabel('Thời gian (s)')
    fig.suptitle('Hình 1 – J4 quay 60°, cùng giới hạn v = 30°/s, a = 40°/s², j = 200°/s³ (nét đứt)', color=INK)
    fig.tight_layout()
    fig.savefig(OUT / 'hinh_1_so_sanh_profile.png', dpi=150)
    plt.close(fig)


def hinh_2(prof):
    """Rung du: co tay coi la lo xo xoan 1 bac f = 5 Hz, zeta = 0.03, canh tay don 250 mm."""
    f, z, lever = 5.0, 0.03, 250.0
    w = 2 * np.pi * f
    fig, ax = plt.subplots(figsize=(7.5, 4.0))
    for k, (name, d) in enumerate(prof.items()):
        t, acc = d[0], np.radians(d[3])
        T_end = 4.8
        fa = lambda tt: np.interp(tt, t, acc, right=0.0)
        sol = solve_ivp(lambda tt, x: [x[1], -fa(tt) - 2 * z * w * x[1] - w * w * x[0]], (0, T_end), [0, 0],
                        max_step=1e-3, dense_output=True)
        tt = np.linspace(0, T_end, 4000)
        e = sol.sol(tt)[0] * lever
        ax.plot(tt, e, color=C[k], label=f'{name}: rung dư sau khi dừng ±{np.abs(e[tt > t[-1]]).max():.2f} mm')
        ax.axvline(t[-1], color=C[k], lw=0.8, ls=':')
    ax.set_xlabel('Thời gian (s) – vạch chấm: lúc profile kết thúc')
    ax.set_ylabel('Lệch mũi dao (mm)')
    ax.legend(frameon=False, loc="upper center", bbox_to_anchor=(0.5, -0.2), fontsize=8, ncol=1)
    ax.set_title('Hình 2 – Rung mũi dao (mô hình cổ tay đàn hồi 5 Hz, ζ = 0.03) với 3 profile ở Hình 1',
                 color=INK, fontsize=9)
    fig.tight_layout()
    fig.savefig(OUT / 'hinh_2_rung_du.png', dpi=150)
    plt.close(fig)


def hinh_3():
    lim = tj.load_limits()
    tr = tj.ptp(np.zeros(4), np.radians([60, 30, 45, -30]), lim, 'scurve')
    fig, ax = plt.subplots(2, 1, figsize=(7.5, 4.8), sharex=True)
    for i in range(4):
        ax[0].plot(tr.t, np.abs(tr.qd[:, i]) / lim.v[i] * 100, color=C[i], label=f'J{i + 1}')
        ax[1].plot(tr.t, tr.qdd[:, i] / lim.a[i] * 100, color=C[i])
    ax[0].set_ylabel('|v| / v_max (%)')
    ax[1].set_ylabel('a / a_max (%)')
    for a_ in ax:
        a_.axhline(100, color=MUTED, ls='--', lw=1)
    ax[1].axhline(-100, color=MUTED, ls='--', lw=1)
    ax[0].legend(ncol=4, frameon=False, loc='lower center')
    ax[1].set_xlabel('Thời gian (s)')
    fig.suptitle('Hình 3 – PTP đồng bộ (0,0,0,0) → (60, 30, 45, −30)°: J4 chạm giới hạn, các khớp khác chạy nhẹ hơn',
                 color=INK, fontsize=9)
    fig.tight_layout()
    fig.savefig(OUT / 'hinh_3_ptp_dong_bo.png', dpi=150)
    plt.close(fig)


def hinh_4():
    import qd75_trajectory as qt
    tr = qt.demo_trajectory('line', 1.0)
    drive = qt.load_drive()
    segs = qt.segment(tr, drive)
    lim = tj.load_limits()
    fig, ax = plt.subplots(2, 1, figsize=(7.5, 5.0), sharex=True)
    for i in range(4):
        ax[0].plot(tr.t, np.abs(tr.qd[:, i]) / lim.v[i] * 100, color=C[i], label=f'J{i + 1}')
    ax[0].axhline(100, color=MUTED, ls='--', lw=1)
    ax[0].set_ylabel('|v| / v_max (%)')
    ax[0].legend(ncol=4, frameon=False, loc='upper right')
    te = np.cumsum([s.dt for s in segs])
    prev = drive.to_pulse(tr.q[0])
    vj2 = []
    for s in segs:
        vj2.append((s.addr[1] - prev[1]) / s.dt)
        prev = s.addr
    ppr = drive.pulses_per_rad()[1]
    ax[1].plot(tr.t, np.degrees(tr.qd[:, 1]), color=C[1], label='J2 – quỹ đạo lập trên PC')
    ax[1].step(np.r_[0, te], np.degrees(np.r_[vj2[0], vj2] / ppr), where='pre', color=INK, lw=1,
               label=f'J2 – vận tốc trung bình từng đoạn QD75 ({segs[0].dt * 1000:.0f} ms)')
    ax[1].set_ylabel('Vận tốc J2 (°/s)')
    ax[1].set_xlabel('Thời gian (s)')
    ax[1].legend(frameon=False, fontsize=8, loc='center', bbox_to_anchor=(0.36, 0.5))
    t_app = tr.t[np.argmax(tr.t > 0) - 1]
    fig.suptitle(f'Hình 4 – Tiếp cận PTP rồi cắt đường thẳng 120 mm (dao chỉ xuống): {len(segs)} đoạn gửi QD75',
                 color=INK, fontsize=9)
    fig.tight_layout()
    fig.savefig(OUT / 'hinh_4_duong_thang_qd75.png', dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    prof, lim = j4_profiles()
    hinh_1(prof, lim)
    hinh_2(prof)
    hinh_3()
    hinh_4()
    for name, d in prof.items():
        print(f'{name:18s} T = {d[0][-1]:.3f} s  vmax {np.abs(d[2]).max():.1f}  amax {np.abs(d[3]).max():.1f}')
    print('Da luu vao', OUT)
