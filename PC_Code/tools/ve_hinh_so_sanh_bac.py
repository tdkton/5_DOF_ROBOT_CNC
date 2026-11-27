"""Hinh + bang so cho docs/SO_SANH_BAC_QUY_DAO.md -> docs/so_sanh_bac/*.png

So sanh cac profile diem-diem (PTP): hinh thang, da thuc bac 3, bac 5, bac 7, S-curve 7 doan.

Chay (tu thu muc PC_Code):
    .venv\\Scripts\\python.exe -X utf8 tools\\ve_hinh_so_sanh_bac.py
"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from robot import trajectory as tj  # noqa: E402

OUT = ROOT / 'docs' / 'so_sanh_bac'
OUT.mkdir(parents=True, exist_ok=True)
C = {'Hình thang': '#8a8984', 'Bậc 3': '#d6452a', 'Bậc 5': '#2a78d6', 'Bậc 7': '#1baf7a', 'S-curve 7 đoạn': '#eda100'}
INK, MUTED = '#2b2b29', '#8a8984'
plt.rcParams.update({'font.size': 9, 'axes.edgecolor': MUTED, 'axes.labelcolor': INK, 'xtick.color': MUTED,
                     'ytick.color': MUTED, 'axes.grid': True, 'grid.color': '#e6e5e0', 'grid.linewidth': 0.6,
                     'axes.spines.top': False, 'axes.spines.right': False, 'lines.linewidth': 2})
DT = 1e-4                      # buoc lay mau (s)
LEVER = 250.0                  # canh tay don tu truc J4 toi mui dao (mm) ~ d_tool


# ------------------------------------------------------------ da thuc ----
POLY = {  # he so s(tau) tang dan theo bac
    'Bậc 3': [0, 0, 3, -2],
    'Bậc 5': [0, 0, 0, 10, -15, 6],
    'Bậc 7': [0, 0, 0, 0, 35, -84, 70, -20],
}


def poly_gains(c):
    """He so dinh k_v, k_a, k_j: v_max = k_v h/T, a_max = k_a h/T^2, j_max = k_j h/T^3."""
    p = np.polynomial.Polynomial(c)
    x = np.linspace(0, 1, 200001)
    return [float(np.abs(p.deriv(n)(x)).max()) for n in (1, 2, 3)]


def poly_profile(name, h, v, a, j):
    c = POLY[name]
    kv, ka, kj = poly_gains(c)
    T = max(kv * h / v, np.sqrt(ka * h / a), 0 if name == 'Bậc 3' else np.cbrt(kj * h / j))
    t = np.arange(0, T + DT / 2, DT)
    p = np.polynomial.Polynomial(c)
    x = t / T
    return t, h * p(x), h * p.deriv(1)(x) / T, h * p.deriv(2)(x) / T**2, h * p.deriv(3)(x) / T**3


def profiles(h, v, a, j):
    out = {}
    t, s, vv, aa = tj.trapezoid(h, v, a, dt=DT)
    out['Hình thang'] = (t, s, vv, aa, np.gradient(aa, t))
    for k in POLY:
        out[k] = poly_profile(k, h, v, a, j)
    p = tj.DoubleS(h, v, a, j)
    t = np.arange(0, p.T + DT / 2, DT)
    s, vv, aa, jj = p(t)
    out['S-curve 7 đoạn'] = (t, s * h, vv * h, aa * h, jj * h)
    return out


# ------------------------------------------------------------ rung du ----
def residual(t, acc_deg, f, lever=LEVER):
    """Bien do rung du sau khi dung (mm) cua mode 1 bac tan so f, khong can:
       A = L/w * |int_0^T qdd(t) e^{-iwt} dt|."""
    w = 2 * np.pi * f
    I = np.trapezoid(np.radians(acc_deg) * np.exp(-1j * w * t), t)
    return lever * np.abs(I) / w


def response(t, acc_deg, f, zeta, t_end, lever=LEVER):
    """Do vong mui dao (mm) theo thoi gian: th'' + 2 z w th' + w^2 th = -qdd(t)."""
    w = 2 * np.pi * f
    tt = np.arange(0, t_end, DT)
    a = np.interp(tt, t, np.radians(acc_deg), right=0.0)
    x = np.zeros_like(tt)
    xd = 0.0
    for k in range(1, len(tt)):                       # Euler nua an (on dinh, du chinh xac voi DT nho)
        xd += DT * (-a[k - 1] - 2 * zeta * w * xd - w * w * x[k - 1])
        x[k] = x[k - 1] + DT * xd
    return tt, x * lever


# --------------------------------------------------------------- hinh ----
def jerk_impulses(ax, t, acc, color, y):
    """Ve vach dung tai cho gia toc nhay bac (jerk = xung Dirac)."""
    da = np.diff(acc)
    idx = np.where(np.abs(da) > 1e-6 * 0 + np.abs(acc).max() * 0.05)[0]
    ax.vlines(t[idx], 0, np.sign(da[idx]) * y, color=color, lw=2)
    ax.plot(t[idx], np.sign(da[idx]) * y, '^', color=color, ms=5)


def hinh_1(P, lim):
    fig, ax = plt.subplots(4, 1, figsize=(8, 8.4), sharex=True)
    labels = ['Góc (°)', 'Vận tốc (°/s)', 'Gia tốc (°/s²)', 'Jerk (°/s³)']
    for name, d in P.items():
        for r in range(4):
            if r == 3 and name in ('Hình thang', 'Bậc 3'):
                y = 340 if name == 'Hình thang' else 300
                jerk_impulses(ax[3], d[0], d[3], C[name], y)
                if name == 'Bậc 3':                     # phan jerk huu han ben trong
                    ax[3].plot(d[0], d[4], color=C[name])
                continue
            ax[r].plot(d[0], d[r + 1], color=C[name], label=name)
    for r, lab in enumerate(labels):
        ax[r].set_ylabel(lab)
    for r, val in ((1, lim[0]), (2, lim[1]), (3, lim[2])):
        for sg in (1, -1):
            ax[r].axhline(sg * val, color=MUTED, ls='--', lw=1)
    ax[3].set_ylim(-380, 380)
    ax[3].text(0.01, 0.9, 'vạch đứng ▲ = jerk vô hạn (gia tốc nhảy bậc)', transform=ax[3].transAxes, color=INK)
    ax[0].legend(loc='lower right', frameon=False)
    ax[3].set_xlabel('Thời gian (s)')
    fig.suptitle('Hình 1 – J4 quay 60°, giới hạn v = 30°/s, a = 40°/s², j = 200°/s³ (nét đứt)', color=INK)
    fig.tight_layout()
    fig.savefig(OUT / 'hinh_1_s_v_a_j.png', dpi=150)
    plt.close(fig)


def hinh_2(P, f=5.0, zeta=0.03):
    t_end = max(d[0][-1] for d in P.values()) + 1.5
    fig, ax = plt.subplots(len(P), 1, figsize=(8, 7.5), sharex=True, sharey=True)
    out = {}
    for k, (name, d) in enumerate(P.items()):
        tt, e = response(d[0], d[3], f, zeta, t_end)
        after = tt > d[0][-1]
        out[name] = np.abs(e[after]).max()
        ax[k].plot(tt, e, color=C[name], lw=1.4)
        ax[k].axvline(d[0][-1], color=MUTED, ls=':', lw=1)
        ax[k].text(0.995, 0.8, f'{name}: dừng ở {d[0][-1]:.2f} s, rung dư ±{out[name]:.3f} mm',
                   transform=ax[k].transAxes, ha='right', color=INK)
        ax[k].set_ylabel('mm')
    ax[-1].set_xlabel('Thời gian (s)  –  chấm: thời điểm quỹ đạo kết thúc')
    fig.suptitle(f'Hình 2 – Độ võng mũi dao, mode cổ tay f = {f:g} Hz, ζ = {zeta}, tay đòn {LEVER:g} mm', color=INK)
    fig.tight_layout()
    fig.savefig(OUT / 'hinh_2_rung_theo_thoi_gian.png', dpi=150)
    plt.close(fig)
    return out


def hinh_3(P):
    f = np.linspace(0.5, 30, 1200)
    fig, ax = plt.subplots(figsize=(8, 4.6))
    tab = {}
    for name, d in P.items():
        r = np.array([residual(d[0], d[3], fi) for fi in f])
        ax.semilogy(f, np.maximum(r, 1e-6), color=C[name], label=f'{name} (T = {d[0][-1]:.2f} s)', lw=1.6)
        # f that chua biet chinh xac -> lay gia tri lon nhat trong dai +-15 % (bo qua "ho" trung hop)
        tab[name] = {fx: max(residual(d[0], d[3], fb) for fb in np.linspace(0.85 * fx, 1.15 * fx, 61))
                     for fx in (5.0, 10.0, 20.0)}
    for fx in (5, 10):
        ax.axvline(fx, color=MUTED, ls=':', lw=1)
    ax.set_ylim(1e-5, 5)
    ax.set_xlabel('Tần số riêng của tay máy f (Hz)')
    ax.set_ylabel('Biên độ rung dư ở mũi dao (mm, log)')
    ax.legend(frameon=False, fontsize=8)
    ax.set_title('Hình 3 – Rung dư sau khi dừng theo tần số riêng (không cản), J4 quay 60°', color=INK)
    fig.tight_layout()
    fig.savefig(OUT / 'hinh_3_pho_rung_du.png', dpi=150)
    plt.close(fig)
    return tab


def hinh_4(lim):
    H = np.linspace(2, 180, 90)
    fig, ax = plt.subplots(figsize=(8, 4.2))
    for name in C:
        T = [profiles(h, *lim)[name][0][-1] for h in H] if name == 'Hình thang' else None
        if T is None:
            T = []
            for h in H:
                if name in POLY:
                    kv, ka, kj = poly_gains(POLY[name])
                    T.append(max(kv * h / lim[0], np.sqrt(ka * h / lim[1]),
                                 0 if name == 'Bậc 3' else np.cbrt(kj * h / lim[2])))
                else:
                    T.append(tj.DoubleS(h, *lim).T)
        ax.plot(H, T, color=C[name], label=name)
    ax.set_xlabel('Quãng quay của J4 (°)')
    ax.set_ylabel('Thời gian chạy ngắn nhất (s)')
    ax.legend(frameon=False)
    ax.set_title('Hình 4 – Thời gian chạy theo quãng đường, cùng giới hạn v, a, j của J4', color=INK)
    fig.tight_layout()
    fig.savefig(OUT / 'hinh_4_thoi_gian.png', dpi=150)
    plt.close(fig)


def hinh_5(P, seg=0.05, f=10.0, zeta=0.03):
    """S-curve -> doan 50 ms tuyen tinh cua QD75 (van toc bac thang) -> lam muot PB03 (trung binh truot)."""
    t, s = P['S-curve 7 đoạn'][0], P['S-curve 7 đoạn'][1]
    T = t[-1]
    tk = np.append(np.arange(0, T, seg), T)
    sk = np.interp(tk, t, s)
    tt = np.arange(0, T + 0.4, DT)
    q_stair = np.interp(tt, tk, sk)                                  # vi tri tuyen tinh tung doan
    cases = {'S-curve lý tưởng (PC)': np.interp(tt, t, s),
             'Đoạn 50 ms QD75 (không làm mượt)': q_stair}
    for ms in (50, 100):
        n = int(ms / 1000 / DT)
        k = np.ones(n) / n
        q = np.convolve(np.pad(q_stair, (n, n), mode='edge'), k, mode='same')[n:-n]
        cases[f'+ làm mượt PB03 = {ms} ms'] = q
    col = ['#eda100', '#d6452a', '#2a78d6', '#1baf7a']
    fig, ax = plt.subplots(3, 1, figsize=(8, 7.2), sharex=True)
    res = {}
    for (name, q), c in zip(cases.items(), col):
        v = np.gradient(q, tt)
        a = np.gradient(v, tt)
        te, e = response(tt, a, f, zeta, tt[-1] + 1.0)
        res[name] = (np.abs(a).max(), np.abs(e).max(), np.abs(e[te > T + 0.2]).max())
        ax[0].plot(tt, v, color=c, lw=1.3, label=name)
        ax[1].plot(tt, a, color=c, lw=1.0)
        ax[2].plot(te, e, color=c, lw=1.0)
    ax[0].set_ylabel('Vận tốc (°/s)')
    ax[1].set_ylabel('Gia tốc (°/s²)')
    ax[1].set_ylim(-150, 150)
    ax[2].set_ylabel(f'Võng mũi dao (mm)\nmode {f:g} Hz')
    ax[2].set_xlabel('Thời gian (s)')
    ax[0].legend(frameon=False, fontsize=8, loc='upper right')
    fig.suptitle('Hình 5 – Ảnh hưởng của đoạn 50 ms trên QD75 và bộ làm mượt PB03 của driver', color=INK)
    fig.tight_layout()
    fig.savefig(OUT / 'hinh_5_doan_qd75_pb03.png', dpi=150)
    plt.close(fig)
    return res


def main():
    lim = tj.load_limits()
    v, a, j = np.degrees([lim.v[3], lim.a[3], lim.j[3]])
    P = profiles(60.0, v, a, j)
    hinh_1(P, (v, a, j))
    print('Profile          T(s)   vmax   amax   jmax(huu han)')
    for name, d in P.items():
        print(f'{name:16s} {d[0][-1]:5.2f} {np.abs(d[2]).max():6.1f} {np.abs(d[3]).max():6.1f} '
              f'{np.abs(d[4][2:-2]).max() if name not in ("Hình thang",) else float("inf"):8.1f}')
    for c in POLY.values():
        print('gains', c, [round(x, 4) for x in poly_gains(c)])
    print('Rung du 5 Hz, zeta 0.03 (mm):', {k: round(x, 4) for k, x in hinh_2(P).items()})
    print('Rung du khong can (mm) tai 5/10/20 Hz:')
    for k, d in hinh_3(P).items():
        print(f'  {k:16s}', '  '.join(f'{x:.4f}' for x in d.values()))
    hinh_4((v, a, j))
    print('Doan QD75 / PB03 (|a|max, |e|max khi chay, rung du):')
    for k, x in hinh_5(P).items():
        print(f'  {k:34s} {x[0]:7.1f} {x[1]:.4f} {x[2]:.4f}')


if __name__ == '__main__':
    main()
