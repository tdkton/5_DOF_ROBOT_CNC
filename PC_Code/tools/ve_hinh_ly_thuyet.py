"""Ve hinh minh hoa cho docs/LY_THUYET_ROBOT_4DOF.md bang kich thuoc that trong config.ini.

Chay (tu thu muc PC_Code):
    .venv\\Scripts\\python.exe tools\\ve_hinh_ly_thuyet.py
Ket qua: docs/ly_thuyet/hinh_*.png. Tu the vi du: goc khop thuc q = (20, -30, 60, -30) do.
Hinh ve trong he DH / CAD (chua lat truc Y).
"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Arc  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from robot import config  # noqa: E402
from robot.kinematics import Robot  # noqa: E402

OUT = ROOT / 'docs' / 'ly_thuyet'
Q_REAL = np.radians([20, -30, 60, -30])
C_LINK = ['#e8a33d', '#3f6fd8', '#3fa45b', '#d64545']
GREY = '#666666'
PURPLE = '#8e5bc8'
BOX = dict(fc='#f7f7f7', ec='#cccccc')


def arc(ax, c, r, a0, a1, color, label=None, lpos=1.25, fs=11):
    """Cung goc tu a0 den a1 (do) tam c, ban kinh r, kem nhan."""
    lo, hi = min(a0, a1), max(a0, a1)
    ax.add_patch(Arc(c, 2 * r, 2 * r, theta1=lo, theta2=hi, color=color, lw=1.6))
    if label:
        m = np.radians((a0 + a1) / 2)
        ax.text(c[0] + lpos * r * np.cos(m), c[1] + lpos * r * np.sin(m), label, color=color, fontsize=fs,
                ha='center', va='center')


def dim(ax, p, q, text, color=GREY, off=(0, 0), fs=11):
    """Mui ten 2 dau giua p va q + chu o giua."""
    ax.annotate('', p, q, arrowprops=dict(arrowstyle='<->', color=color, lw=1.1))
    m = (np.asarray(p) + np.asarray(q)) / 2 + np.asarray(off)
    ax.text(*m, text, color=color, fontsize=fs, ha='center', va='center',
            bbox=dict(fc='white', ec='none', pad=0.5, alpha=0.85))


def joint(ax, p, name, dx=12, dy=12, color='black'):
    ax.plot(*p, 'o', ms=9, mfc='white', mec=color, mew=2, zorder=5)
    ax.text(p[0] + dx, p[1] + dy, name, fontsize=11, fontweight='bold', color=color, zorder=6)


def plane_points(P, t):
    """Goc DH t (rad, 4) -> diem J2, J3, J4, mui dao trong mat phang tay (r, z)."""
    t2, t23, phi = t[1], t[1] + t[2], t[1] + t[2] + t[3]
    J2 = np.array([P['a1'], P['d1']])
    J3 = J2 + P['a2'] * np.array([np.cos(t2), np.sin(t2)])
    J4 = J3 + P['a3'] * np.array([np.cos(t23), np.sin(t23)])
    tip = J4 + P['d_tool'] * np.array([np.cos(phi), np.sin(phi)])
    return J2, J3, J4, tip


def fig_top(cfg, rob, q):
    """Hinh 1: nhin tu tren xuong - mat phang tay lech d2, cach tinh q1."""
    P = cfg.params
    p, _ = rob.fk(q)
    q1, d2 = q[0], P['d2']
    u = np.array([np.cos(q1), np.sin(q1)])               # huong canh tay (x1)
    n = np.array([np.sin(q1), -np.cos(q1)])              # truc J2 (z1)
    F = d2 * n                                           # chan duong vuong goc tu truc de toi mat phang tay
    out = F / np.linalg.norm(F)                          # phia xa truc de
    rho = (p[:2] - F) @ u
    Pp = p[:2]
    fig, ax = plt.subplots(figsize=(8.6, 7.4))
    ax.axhline(0, color='#dddddd', lw=0.8)
    ax.axvline(0, color='#dddddd', lw=0.8)
    ax.annotate('', (330, 0), (0, 0), arrowprops=dict(arrowstyle='->', color='#d62728', lw=1.8))
    ax.text(335, 0, '$x_0$', color='#d62728', fontsize=13, va='center')
    # mat phang tay (dai mo)
    s_ = np.array([-60, rho + 60])
    ax.plot(F[0] + s_ * u[0], F[1] + s_ * u[1], color='#3f6fd8', lw=9, alpha=0.15, solid_capstyle='round')
    end = F - 60 * u
    ax.text(end[0] + 14, end[1] - 4, 'mặt phẳng tay\n(J2, J3, J4, spindle)', color='#3f6fd8', fontsize=10,
            va='center')
    # tia qua O song song canh tay -> goc q1
    ax.plot(*np.c_[[0, 0], 280 * u], color=C_LINK[0], lw=1.2, ls=(0, (2, 3)))
    ax.text(*(280 * u + np.array([-150, -10])), 'hướng $x_1$\n(song song cánh tay)', color=C_LINK[0], fontsize=9,
            va='center')
    J2 = F + P['a1'] * u
    ax.plot(*np.c_[F, J2], color=C_LINK[0], lw=4)
    ax.plot(*np.c_[J2, Pp], color=C_LINK[1], lw=2.2, ls=(0, (6, 3)))
    ax.plot(*np.c_[[0, 0], F], color=GREY, lw=1.6)
    dim(ax, (0, 0), F, '$|d_2|$', off=tuple(-28 * u))
    dim(ax, F + 40 * out, Pp + 40 * out, r'$\rho$', color='#3f6fd8')
    ax.plot(*np.c_[[0, 0], Pp], color='black', lw=1.2, ls='--')
    c1 = F - 14 * out
    ax.plot(*np.c_[c1, c1 + 14 * u, F + 14 * u], color=GREY, lw=1)          # dau goc vuong tai F
    joint(ax, (0, 0), 'O = trục J1', dx=-120, dy=14)
    joint(ax, J2, 'J2', dx=14, dy=8, color=C_LINK[0])
    ax.text(*(F + 22 * out - 14 * u), 'F', fontsize=12, fontweight='bold', ha='center', va='center')
    ax.plot(*Pp, '*', ms=18, color='#d62728', zorder=6)
    ax.text(Pp[0] - 20, Pp[1] - 22, "P' = hình chiếu mũi dao $(p_x, p_y)$", fontsize=10, color='#d62728',
            va='top', ha='center')
    beta = np.degrees(np.arctan2(Pp[1], Pp[0]))
    a_q1 = np.degrees(q1)
    arc(ax, (0, 0), 80, 0, a_q1, C_LINK[0], '$q_1$', lpos=1.35, fs=13)
    arc(ax, (0, 0), 210, 0, beta, 'black', r'$\beta$', lpos=0.88, fs=13)
    arc(ax, (0, 0), 150, a_q1, beta, PURPLE, r'$\delta$', lpos=1.15, fs=13)
    ax.text(-290, 200, r"$\rho = \sqrt{p_x^2 + p_y^2 - d_2^2}$   (Pythagore, tam giác vuông O–F–P')" + '\n'
            r'$\beta = \mathrm{atan2}(p_y,\ p_x)$,   $\delta = \mathrm{atan2}(-d_2,\ \rho)$' + '\n'
            r'$q_1 = \beta - \delta$', fontsize=12, va='top', bbox=BOX)
    ax.set_aspect('equal')
    ax.set_xlim(-300, 480)
    ax.set_ylim(-345, 210)
    ax.set_title(f'Hình 1 – Nhìn từ trên xuống, hệ DH/CAD (ví dụ: $q_1$ = {a_q1:.0f}°)', fontsize=12)
    ax.set_xlabel('$x_0$ (mm)')
    ax.set_ylabel('$y_0$ (mm)  –  trục y thực ngược chiều $y_0$')
    fig.tight_layout()
    fig.savefig(OUT / 'hinh_1_nhin_tu_tren.png', dpi=130)
    plt.close(fig)


def fig_plane(cfg, q):
    """Hinh 2: mat phang tay - toa do (r, z) cua J2, J3, J4, mui dao va cac goc."""
    P = cfg.params
    J2, J3, J4, tip = plane_points(P, q)
    t2, t23, phi = np.degrees([q[1], q[1] + q[2], q[1] + q[2] + q[3]])
    fig, ax = plt.subplots(figsize=(8.6, 8.4))
    ax.axhline(0, color='#888888', lw=1.5)
    ax.text(330, 8, 'mặt bàn (z = 0)', color='#888888', fontsize=9)
    ax.plot([0, 0], [-20, 560], color=GREY, lw=1, ls='-.')
    ax.text(6, 560, 'trục J1 (r = 0)', fontsize=9, color=GREY)
    ax.add_patch(plt.Rectangle((-60, 0), 120, P['d1'] - 60, color='#cfd3d8'))
    ax.text(-50, 40, 'đế', fontsize=10)
    segs = ((np.array([0, P['d1']]), J2), (J2, J3), (J3, J4), (J4, tip))
    for (a, b), c, w in zip(segs, C_LINK, (5, 7, 6, 9)):
        ax.plot(*np.c_[a, b], color=c, lw=w, solid_capstyle='round', alpha=0.9)
    joint(ax, J2, 'J2 (vai)', dx=-95, dy=-32, color=C_LINK[0])
    joint(ax, J3, 'J3 (khuỷu)', dx=-150, dy=10, color=C_LINK[1])
    joint(ax, J4, 'J4 (cổ tay)', dx=14, dy=10, color=C_LINK[2])
    ax.plot(*tip, '*', ms=18, color='#d62728', zorder=6)
    ax.text(tip[0] + 16, tip[1] - 5, 'mũi dao\n$(\\rho,\\ p_z)$', fontsize=10, color='#d62728', va='top')
    ax.text(tip[0] + 16, tip[1] + 60, 'spindle\n(chạy riêng)', fontsize=9, color=C_LINK[3])
    dim(ax, (0, P['d1']), (P['a1'], P['d1']), '$a_1$', off=(0, 16))
    dim(ax, (-80, 0), (-80, P['d1']), '$d_1$', off=(-20, 0))
    dim(ax, J2, J3, '$a_2$', color=C_LINK[1], off=(-24, 12))
    dim(ax, J3, J4, '$a_3$', color=C_LINK[2], off=(-12, 22))
    dim(ax, J4 - np.array([32, 0]), tip - np.array([32, 0]), '$d_t$', color=C_LINK[3])
    for c in (J2, J3, J4):                              # moc phuong ngang
        ax.plot([c[0], c[0] + 85], [c[1], c[1]], color='#999999', lw=0.9, ls='--')
    arc(ax, J2, 70, 0, t2, C_LINK[1], f'$q_2$ = {t2:.0f}°', lpos=1.6)
    arc(ax, J3, 55, 0, t23, C_LINK[2])
    ax.text(J3[0] + 62, J3[1] - 30, f'$q_2+q_3$ = {t23:.0f}°', color=C_LINK[2], fontsize=11)
    arc(ax, J4, 55, phi, 0, C_LINK[3])
    ax.text(J4[0] + 62, J4[1] - 62, f'$\\varphi=q_2+q_3+q_4$\n= {phi:.0f}°', color=C_LINK[3], fontsize=11)
    ax.text(-185, 765, 'Góc (DH) đo so với phương ngang hướng ra ngoài,\n'
            'chiều dương = ngược chiều kim đồng hồ (ngóc lên).\n'
            'Các góc cộng dồn vì J2, J3, J4 song song.', fontsize=10, va='top', bbox=BOX)
    ax.set_aspect('equal')
    ax.set_xlim(-200, 520)
    ax.set_ylim(-30, 780)
    ax.set_xlabel('r – khoảng cách ngang, đo dọc theo hướng cánh tay (mm)')
    ax.set_ylabel('z – độ cao (mm)')
    ax.set_title('Hình 2 – Nhìn vuông góc vào mặt phẳng tay (tư thế ví dụ)', fontsize=12)
    fig.tight_layout()
    fig.savefig(OUT / 'hinh_2_mat_phang_tay.png', dpi=130)
    plt.close(fig)


def fig_ik(cfg, rob, q):
    """Hinh 3: IK - tam giac vai / khuyu / co tay, 2 nghiem khuyu."""
    P = cfg.params
    p, pitch = rob.fk(q)
    sols = [rob.ik(p, pitch, True, e) for e in (-1, 1)]
    J2 = np.array([P['a1'], P['d1']])
    fig, ax = plt.subplots(figsize=(8.6, 7.4))
    styles = [dict(lw=6, alpha=0.9, ls='-'), dict(lw=3, alpha=0.6, ls=(0, (5, 3)))]
    names = ['nghiệm khuỷu − ($q_3 < 0$, elbow = −1)', 'nghiệm khuỷu + ($q_3 > 0$, elbow = +1)']
    for s, st, nm in zip(sols, styles, names):
        _, J3, J4, tip = plane_points(P, s)
        ax.plot(*np.c_[J2, J3], color=C_LINK[1], **st)
        ax.plot(*np.c_[J3, J4], color=C_LINK[2], **st)
        ax.plot(*np.c_[J4, tip], color=C_LINK[3], **st)
        ax.plot(*J3, 'o', ms=9, mfc='white', mec=C_LINK[1], mew=2, zorder=5)
        ax.plot([], [], color='#555555', label=nm, **st)
    _, _, W, tip = plane_points(P, sols[0])
    ax.plot(*np.c_[J2, W], color='black', lw=1.4, ls='--')
    joint(ax, J2, 'J2', dx=-40, dy=-30, color=C_LINK[0])
    joint(ax, W, 'W = J4 (tâm cổ tay)', dx=14, dy=14, color=C_LINK[2])
    ax.plot(*tip, '*', ms=18, color='#d62728', zorder=6)
    ax.text(tip[0] + 14, tip[1] - 8, 'mũi dao (cho trước)', fontsize=10, color='#d62728', va='top')
    ax.text(W[0] + 60, (W[1] + tip[1]) / 2 + 40, 'lùi $d_t$ dọc trục spindle\n(góc $\\psi$) từ mũi dao về W',
            fontsize=10, color=C_LINK[3], va='center')
    ax.plot([J2[0], W[0]], [J2[1], J2[1]], color='#999999', lw=1, ls=':')
    ax.plot([W[0], W[0]], [J2[1], W[1]], color='#999999', lw=1, ls=':')
    dim(ax, (J2[0], J2[1] - 28), (W[0], J2[1] - 28), '$r_w$', off=(0, -16))
    dim(ax, (W[0] + 28, J2[1]), (W[0] + 28, W[1]), '$z_w$', off=(22, -60))
    ax.text(185, 440, '$L=\\sqrt{r_w^2+z_w^2}$', fontsize=11, rotation=0)
    beta = np.degrees(np.arctan2(*(W - J2)[::-1]))
    t2 = np.degrees(sols[0][1])
    arc(ax, J2, 95, 0, beta, 'black', '$\\beta$', lpos=1.18, fs=13)
    arc(ax, J2, 160, beta, t2, PURPLE, '$|\\gamma|$', lpos=1.14, fs=12)
    ax.text(-165, 815, '$\\cos q_3 = \\dfrac{L^2 - a_2^2 - a_3^2}{2a_2a_3}$   (định lý cosin)\n\n'
            '$q_2 = \\beta - \\gamma$,   $\\beta=\\mathrm{atan2}(z_w,\\ r_w)$\n'
            '$\\gamma=\\mathrm{atan2}(a_3\\sin q_3,\\ a_2 + a_3\\cos q_3)$  (cùng dấu $q_3$)',
            fontsize=11, va='top', bbox=BOX)
    ax.legend(loc='lower right', fontsize=10)
    ax.set_aspect('equal')
    ax.set_xlim(-180, 600)
    ax.set_ylim(150, 830)
    ax.set_xlabel('r (mm)')
    ax.set_ylabel('z (mm)')
    ax.set_title('Hình 3 – IK trong mặt phẳng tay: hai nghiệm khuỷu cho cùng một mũi dao', fontsize=12)
    fig.tight_layout()
    fig.savefig(OUT / 'hinh_3_ik_tam_giac.png', dpi=130)
    plt.close(fig)


def main():
    cfg = config.load()
    rob = Robot(cfg.params)
    q = cfg.joint_to_dh(Q_REAL)
    OUT.mkdir(parents=True, exist_ok=True)
    fig_top(cfg, rob, q)
    fig_plane(cfg, q)
    fig_ik(cfg, rob, q)
    print('da ve', sorted(f.name for f in OUT.glob('*.png')))


if __name__ == '__main__':
    main()
