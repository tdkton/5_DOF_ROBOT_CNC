"""Phan tich so cho docs/QUY_HOACH_QUY_DAO_KY_DI_WORKSPACE.md: workspace, diem ky di, quy dao, tai trong luc spindle.

Chay (tu thu muc PC_Code, ~1 phut):
    .venv\\Scripts\\python.exe tools\\phan_tich_quy_hoach.py
Ket qua: docs/quy_hoach/*.png + ket_qua.json.

Khoi luong khau: the tich mesh CAD x khoi luong rieng nhom (UOC LUONG - chua co motor, dai, bulong that).
Spindle: thay khoi luong part CAD bang M_SPINDLE (BS52 400 W ~1.5 kg theo thong so nha ban), giu tam khoi CAD.
"""
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import trimesh  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from robot import config, workspace  # noqa: E402
from robot.cad_model import load_link_meshes  # noqa: E402
from robot.floor import FloorCheck  # noqa: E402
from robot.kinematics import Robot, wrap  # noqa: E402

OUT = ROOT / 'docs' / 'quy_hoach'
G = 9.80665
RHO_AL = 2700.0
SPINDLE = 'HTNC 800W-1500W'          # ten part spindle trong CAD
M_SPINDLE = {'BS52 (~1.5 kg)': 1.5, 'part CAD 65 mm (~4.6 kg)': 4.6}
MOTOR = {  # momen dinh muc / cuc dai (N*m) - catalog Mitsubishi; motor J4 suy ra tu driver 100 W
    'J1': ('HG-KR43 (400 W)', 1.3, 4.5), 'J2': ('HG-KN43 (400 W)', 1.3, 3.8),
    'J3': ('HG-KN43 (400 W)', 1.3, 3.8), 'J4': ('HF-KP13 (100 W)', 0.32, 0.95)}
ETA = 0.85                            # hieu suat truyen dong gia dinh (dai / hop so)
C = ['#e8a33d', '#3f6fd8', '#3fa45b', '#d64545']


def mass_props(mesh):
    """pv mesh (mm, he khau) -> (m kg, tam khoi mm) voi khoi luong rieng nhom."""
    f = mesh.triangulate().extract_surface(algorithm='dataset_surface')
    t = trimesh.Trimesh(f.points, f.faces.reshape(-1, 4)[:, 1:], process=True)
    t.fix_normals()
    t.apply_scale(1e-3)
    if not (0 < t.volume <= t.convex_hull.volume * 1.01):
        t = t.convex_hull
    t.density = RHO_AL
    return abs(t.mass), t.center_mass * 1e3


class Model:
    def __init__(self):
        self.cfg = config.load()
        self.rob = Robot(self.cfg.params)
        self.meshes = load_link_meshes(self.rob, self.cfg.cad_pose)
        self.floor = FloorCheck(self.rob, self.meshes)
        self.bodies = []                                    # (ten, he khau, m, tam khoi he khau)
        for name, fr, _, _, m in self.meshes:
            if fr >= 1:
                mass, com = mass_props(m)
                self.bodies.append([name, fr, mass, com])

    def with_spindle(self, m_s):
        out = []
        for name, fr, mass, com in self.bodies:
            out.append((name, fr, m_s if name == SPINDLE else mass, com))
        return out

    def gravity(self, q, bodies):
        """Momen trong luc tai khop (N*m) = dV/dq, V = sum m g z_c. Tra ve (4,) theo goc DH."""
        def V(qq):
            Ts = self.rob.frames(qq)
            return sum(m * G * (Ts[fr][2, :3] @ c + Ts[fr][2, 3]) * 1e-3 for _, fr, m, c in bodies)
        e = 1e-5
        return np.array([(V(q + e * np.eye(4)[k]) - V(q - e * np.eye(4)[k])) / (2 * e) for k in range(4)])

    def ok_soft(self, q):
        cfg = self.cfg
        return cfg.within_limits(cfg.dh_to_joint(q), soft=True) and self.floor.lowest_q(q) >= cfg.z_min


# ------------------------------------------------------------- workspace ----
def plane_maps(M, step=5.0):
    """Ban do (rho, z) trong mat phang tay: pitch = -90 (dao chi xuong) va |det J| tuong doi."""
    P = M.cfg.params
    rs = np.arange(-450, 650 + step, step)
    zs = np.arange(-50, 850 + step, step)
    ok = np.zeros((len(zs), len(rs)), bool)
    manip = np.full((len(zs), len(rs)), np.nan)
    sol = {}
    for i, z in enumerate(zs):
        for j, r in enumerate(rs):
            p = np.array([r, -P['d2'], z])                  # q1 DH = 0: mat phang tay = mat phang x0-z0
            best = None
            for e in (-1, 1):
                q = M.rob.ik(p, np.radians(-90), r >= 0, e)
                if q is not None and M.ok_soft(q):
                    w = abs(r) * P['a2'] * P['a3'] * abs(np.sin(q[2]))
                    if best is None or w > best[0]:
                        best = (w, q)
            if best:
                ok[i, j] = True
                manip[i, j] = best[0]
                sol[(i, j)] = best[1]
    manip /= np.nanmax(manip)
    return rs, zs, ok, manip, sol


def fig_workspace(M, rs, zs, ok):
    cfg = M.cfg
    occ, (r0, z0) = workspace.planar(cfg, cfg.soft_min, cfg.soft_max, cfg.q34_min, floor=M.floor, z_min=cfg.z_min)
    fig, ax = plt.subplots(figsize=(9, 7.2))
    ext = [r0, r0 + occ.shape[0] * workspace.CELL, z0, z0 + occ.shape[1] * workspace.CELL]
    ax.imshow(occ.T, origin='lower', extent=ext, cmap='Blues', alpha=0.35, vmin=0, vmax=1.6, aspect='equal')
    ax.contourf(rs, zs, ok.astype(float), levels=[0.5, 1.5], colors=['#2ca02c'], alpha=0.55)
    ax.contour(rs, zs, ok.astype(float), levels=[0.5], colors=['#1b7a1b'], linewidths=1.5)
    ax.axhline(0, color='#555555', lw=1.5)
    ax.text(-440, 8, 'mặt bàn z = 0', fontsize=9, color='#555555')
    ax.axvline(0, color='#888888', lw=1, ls='-.')
    P = cfg.params
    ax.plot(P['a1'], P['d1'], 'o', ms=9, mfc='white', mec='#e8a33d', mew=2)
    ax.text(P['a1'] + 10, P['d1'] - 30, 'J2 (vai)', color='#e8a33d', fontsize=10, fontweight='bold')
    ax.add_patch(plt.Rectangle((-60, 0), 120, P['d1'] - 60, color='#cfd3d8', zorder=0))
    ax.plot([], [], 's', color='#9ecae1', ms=12, label='mũi dao tới được – pitch bất kỳ')
    ax.plot([], [], 's', color='#2ca02c', alpha=0.6, ms=12, label='mũi dao tới được – dao chỉ thẳng xuống (pitch = −90°)')
    ax.legend(loc='upper right', fontsize=9)
    ax.set_xlim(-460, 660)
    ax.set_ylim(-60, 860)
    ax.set_xlabel(r'$\rho$ – khoảng cách ngang dọc theo cánh tay (mm);  $\rho<0$: tay vươn ra sau')
    ax.set_ylabel('z (mm)')
    ax.set_title('Hình 1 – Mặt cắt workspace trong mặt phẳng tay\n(giới hạn mềm + q3+q4 ≥ 0 + toàn bộ robot trên mặt bàn)',
                 fontsize=11)
    fig.tight_layout()
    fig.savefig(OUT / 'hinh_1_workspace.png', dpi=130)
    plt.close(fig)


def fig_top(M, rs, zs, ok):
    """Vung lam viec tren mat phang z = z_h voi dao chi xuong (nhin tu tren, he thuc)."""
    cfg, P = M.cfg, M.cfg.params
    d2 = P['d2']
    fig, ax = plt.subplots(figsize=(7.6, 7.2))
    levels = [20, 100, 200]
    cols = ['#d62728', '#ff7f0e', '#1f77b4']
    stats = {}
    for zh, col in zip(levels, cols):
        i = int(np.argmin(np.abs(zs - zh)))
        row = rs[ok[i]]
        if not len(row):
            continue
        front = row[row >= 0]
        stats[zh] = dict(rho_min=float(front.min()) if len(front) else None,
                         rho_max=float(front.max()) if len(front) else None,
                         back=bool((row < 0).any()))
        q1r = np.radians(np.arange(cfg.soft_min[0] * 180 / np.pi, cfg.soft_max[0] * 180 / np.pi + 1, 1))
        for rho in (front.min(), front.max()):
            th = cfg.direction[0] * q1r + cfg.home_offset[0]          # q1 thuc -> DH
            x = rho * np.cos(th) + d2 * np.sin(th)
            y = rho * np.sin(th) - d2 * np.cos(th)
            ax.plot(x, cfg.y_sign * y, color=col, lw=1.6, label=f'z = {zh} mm' if rho == front.max() else None)
    t = np.linspace(0, 2 * np.pi, 200)
    ax.fill(abs(d2) * np.cos(t), abs(d2) * np.sin(t), color='#bbbbbb', alpha=0.5)
    ax.text(0, 0, f'vùng không với tới\nr < |d2| = {abs(d2):.0f} mm', ha='center', va='center', fontsize=9)
    ax.plot(0, 0, 'k+')
    ax.set_aspect('equal')
    ax.grid(alpha=0.3)
    ax.legend(title='độ cao mũi dao', fontsize=9, loc='lower left')
    ax.set_xlabel('x thực (mm)')
    ax.set_ylabel('y thực (mm)')
    ax.set_title('Hình 2 – Vùng phay với dao chỉ thẳng xuống, nhìn từ trên\n'
                 '(mỗi màu: biên trong / ngoài ở một độ cao; q1 trong ±170°)', fontsize=11)
    fig.tight_layout()
    fig.savefig(OUT / 'hinh_2_vung_phay_tu_tren.png', dpi=130)
    plt.close(fig)
    return stats


def fig_manip(rs, zs, ok, manip, M):
    fig, ax = plt.subplots(figsize=(9, 7.2))
    m = np.where(ok, manip, np.nan)
    im = ax.pcolormesh(rs, zs, m, cmap='viridis', shading='auto', vmin=0, vmax=1)
    cb = fig.colorbar(im, ax=ax, shrink=0.8)
    cb.set_label(r'$|\det J|$ tương đối  ( $=|\rho|\,a_2a_3|\sin q_3|$, chuẩn hoá )')
    ax.axhline(0, color='#555555', lw=1.5)
    ax.axvline(0, color='#d62728', lw=2)
    ax.text(8, 760, r'$\rho = 0$: kỳ dị vai' + '\n(mũi dao cách trục đế đúng $|d_2|$)', color='#d62728', fontsize=9)
    ax.text(500, 60, 'mép ngoài:\ntay gần duỗi\nthẳng ($q_3\\to0$)', fontsize=9, color='#333333')
    ax.text(40, 470, 'mép trong:\n' + r'$\rho$ nhỏ', fontsize=9, color='#333333')
    ax.set_aspect('equal')
    ax.set_xlim(-460, 660)
    ax.set_ylim(-60, 860)
    ax.set_xlabel(r'$\rho$ (mm)')
    ax.set_ylabel('z (mm)')
    ax.set_title('Hình 3 – Độ "khoẻ" về chuyển động (khoảng cách tới điểm kỳ dị), dao chỉ xuống', fontsize=11)
    fig.tight_layout()
    fig.savefig(OUT / 'hinh_3_ky_di.png', dpi=130)
    plt.close(fig)


# ---------------------------------------------------------------- quy dao ----
def path_ik(M, pts_world, pitch, soft=True, q0=None):
    """Diem he thuc -> goc DH lien tuc (chon nghiem gan diem truoc). None neu co diem khong giai duoc."""
    qs, q = [], q0
    for pw in pts_world:
        p = M.cfg.from_world(pw)
        sols = [s for s in M.rob.ik_all(p, pitch).values() if s is not None and (not soft or M.ok_soft(s))]
        if not sols:
            return None
        q = sols[0] if q is None else min(sols, key=lambda s: np.sum(wrap(s - q)**2))
        qs.append(q)
    return np.unwrap(np.array(qs), axis=0)


def fig_singular_speed(M):
    """Toc do khop khi mui dao chay deu 20 mm/s tien vao 2 loai diem ky di."""
    v, dt = 20.0, 0.01
    pitch = np.radians(-90)
    res = {}
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.6))
    # (a) duoi tay ra ngoai: rho tang toi bien tam voi (q3 -> 0)
    P = M.cfg.params
    zt = 180.0
    rmax = None
    for r in np.arange(200, 700, 0.5):
        if M.rob.ik(np.array([r, -P['d2'], zt]), pitch, True, -1) is None:
            rmax = r - 0.5
            break
    s = np.arange(250.0, rmax - 0.2, v * dt)
    pts = [M.cfg.to_world(np.array([r, -P['d2'], zt])) for r in s]
    q = path_ik(M, pts, pitch, soft=False)
    qd = np.degrees(np.gradient(q, dt, axis=0))
    for k in range(4):
        axs[0].plot(rmax - s, qd[:, k], color=C[k], label=f'q{k + 1}')
    axs[0].set_xscale('log')
    axs[0].invert_xaxis()
    axs[0].set_xlabel('khoảng cách còn lại tới biên tầm với (mm)')
    axs[0].set_ylabel('tốc độ khớp (°/s)')
    axs[0].set_title(f'(a) Vươn thẳng ra ngoài ở z = {zt:.0f} mm, 20 mm/s\n(kỳ dị khuỷu: tay duỗi thẳng)', fontsize=10)
    axs[0].legend()
    axs[0].grid(alpha=0.3)
    res['duoi_thang'] = dict(z=zt, rho_max=float(rmax),
                             qdot_tai_10mm=np.abs(qd[np.argmin(np.abs(rmax - s - 10))]).round(1).tolist(),
                             qdot_tai_1mm=np.abs(qd[np.argmin(np.abs(rmax - s - 1))]).round(1).tolist())
    # (b) tien thang vao truc de (rho -> 0)
    d2 = abs(P['d2'])
    zt2 = 330.0
    ys = np.arange(330.0, d2 + 0.3, -v * dt)              # bat dau xa bien tam voi (tranh ky di khuyu)
    pts = [np.array([0.0, y, zt2]) for y in ys]
    q = path_ik(M, pts, pitch, soft=False)
    qd = np.degrees(np.gradient(q, dt, axis=0))
    gap = ys - d2
    for k in range(4):
        axs[1].plot(gap, qd[:, k], color=C[k], label=f'q{k + 1}')
    axs[1].set_xscale('log')
    axs[1].invert_xaxis()
    axs[1].set_xlabel(r'khoảng cách tới vòng $r = |d_2|$ quanh trục đế (mm)')
    axs[1].set_ylabel('tốc độ khớp (°/s)')
    axs[1].set_title(f'(b) Tiến thẳng về trục đế ở z = {zt2:.0f} mm, 20 mm/s\n(kỳ dị vai: ρ → 0)', fontsize=10)
    axs[1].legend()
    axs[1].grid(alpha=0.3)
    res['vao_truc_de'] = dict(z=zt2, qdot_tai_10mm=np.abs(qd[np.argmin(np.abs(gap - 10))]).round(1).tolist(),
                              qdot_tai_1mm=np.abs(qd[np.argmin(np.abs(gap - 1))]).round(1).tolist())
    fig.suptitle('Hình 4 – Tốc độ khớp tăng vọt khi mũi dao chạy đều vào điểm kỳ dị', fontsize=12)
    fig.tight_layout()
    fig.savefig(OUT / 'hinh_4_toc_do_gan_ky_di.png', dpi=130)
    plt.close(fig)
    return res


def chord_error(M):
    """Sai lech duong phay khi chi tinh IK tai N diem roi noi suy TUYEN TINH goc khop giua cac diem."""
    pitch = np.radians(-90)
    c, R = np.array([180.0, 200.0, 325.0]), 50.0
    out = {}
    for N in (8, 16, 32, 64, 128, 256):
        th = np.linspace(0, 2 * np.pi, N + 1)
        pts = c + R * np.c_[np.cos(th), np.sin(th), 0 * th]
        q = path_ik(M, pts, pitch)
        err = 0.0
        for k in range(N):
            for a in np.linspace(0, 1, 21):
                qq = (1 - a) * q[k] + a * q[k + 1]
                p = M.cfg.to_world(M.rob.fk(qq)[0])
                d = np.hypot(np.linalg.norm((p - c)[:2]) - R, p[2] - c[2])
                err = max(err, d)
        out[N] = dict(doan_mm=float(2 * np.pi * R / N), sai_lech_mm=float(err))
    return out


# ------------------------------------------------------------- trong luc ----
def gravity_scan(M, step=5.0):
    """Momen trong luc lon nhat tung khop tren moi tu the hop le (gioi han mem + mat ban). Tach phan spindle."""
    cfg = M.cfg
    g2 = np.radians(np.arange(cfg.soft_min[1] * 180 / np.pi, cfg.soft_max[1] * 180 / np.pi + 1e-9, step))
    g3 = np.radians(np.arange(cfg.soft_min[2] * 180 / np.pi, cfg.soft_max[2] * 180 / np.pi + 1e-9, step))
    g4 = np.radians(np.arange(cfg.soft_min[3] * 180 / np.pi, cfg.soft_max[3] * 180 / np.pi + 1e-9, step))
    links = M.with_spindle(0.0)
    unit = [b for b in M.with_spindle(1.0) if b[0] == SPINDLE]               # spindle 1 kg
    worst_l, worst_u = np.zeros(4), np.zeros(4)
    worst_tot = {k: np.zeros(4) for k in M_SPINDLE}
    for a in g2:
        for b in g3:
            for c in g4:
                if b + c < cfg.q34_min - 1e-9:
                    continue
                q = cfg.joint_to_dh(np.array([0, a, b, c]))
                if M.floor.lowest_q(q) < cfg.z_min:
                    continue
                tl, tu = np.abs(M.gravity(q, links)), M.gravity(q, unit)
                tl_s = M.gravity(q, links)
                worst_l = np.maximum(worst_l, tl)
                worst_u = np.maximum(worst_u, np.abs(tu))
                for k, ms in M_SPINDLE.items():
                    worst_tot[k] = np.maximum(worst_tot[k], np.abs(tl_s + ms * tu))
    return worst_l, worst_u, worst_tot


def fig_gravity_map(M, rs, zs, ok, sol):
    """Momen trong luc J2, J3 tren vung phay (dao chi xuong), spindle BS52 1.5 kg."""
    bodies = M.with_spindle(M_SPINDLE['BS52 (~1.5 kg)'])
    T = np.full((2,) + ok.shape, np.nan)
    for (i, j), q in sol.items():
        if i % 2 or j % 2:
            continue
        g = M.gravity(q, bodies)
        T[0, i, j], T[1, i, j] = abs(g[1]), abs(g[2])
    fig, axs = plt.subplots(1, 2, figsize=(12, 5.2))
    for ax, k, name in zip(axs, (0, 1), ('J2 (vai)', 'J3 (khuỷu)')):
        sub = T[k, ::2, ::2]
        im = ax.pcolormesh(rs[::2], zs[::2], sub, cmap='magma_r', shading='auto')
        fig.colorbar(im, ax=ax, shrink=0.85).set_label('N·m')
        ax.axhline(0, color='#555555', lw=1.2)
        ax.set_aspect('equal')
        ax.set_xlim(-460, 660)
        ax.set_ylim(-60, 860)
        ax.set_xlabel(r'$\rho$ (mm)')
        ax.set_ylabel('z (mm)')
        ax.set_title(f'|τ trọng lực| tại {name}', fontsize=11)
    fig.suptitle('Hình 5 – Mô-men giữ do trọng lực khi dao chỉ xuống (spindle 1.5 kg), tại mỗi điểm mũi dao', fontsize=12)
    fig.tight_layout()
    fig.savefig(OUT / 'hinh_5_momen_trong_luc.png', dpi=130)
    plt.close(fig)


def fig_j4_pitch(M):
    """Momen J4 theo goc nghieng dao - ly do nen giu dao gan thang dung."""
    cfg = M.cfg
    phis = np.arange(-180, 1, 1.0)
    fig, ax = plt.subplots(figsize=(8.4, 4.8))
    res = {}
    for (k, ms), col in zip(M_SPINDLE.items(), ('#1f77b4', '#d62728')):
        bodies = M.with_spindle(ms)
        tau = []
        for ph in phis:
            q = np.radians([0, 90, -90, ph])            # cang tay ngang; q4 DH = phi (vi q2+q3 = 0)
            tau.append(abs(M.gravity(q, bodies)[3]))
        tau = np.array(tau)
        ax.plot(phis, tau, color=col, lw=2, label=f'spindle {k}')
        res[k] = dict(tau_max=float(tau.max()), tau_tai_pitch_m60=float(tau[np.argmin(np.abs(phis + 60))]),
                      tau_tai_pitch_m90=float(tau[np.argmin(np.abs(phis + 90))]))
    _, r4, m4 = MOTOR['J4']
    ax.axvline(-90, color='#888888', ls='--')
    ax.text(-88, ax.get_ylim()[1] * 0.92, 'dao chỉ thẳng xuống', fontsize=9, color='#555555')
    ax.set_xlabel(r'góc spindle $\varphi$ so với phương ngang (°)   (−90 = chỉ xuống, 0/−180 = nằm ngang)')
    ax.set_ylabel('|τ trọng lực tại J4| (N·m)')
    ax.set_title('Hình 6 – Mô-men trọng lực tại cổ tay J4 theo góc nghiêng dao', fontsize=11)
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(OUT / 'hinh_6_momen_J4_theo_pitch.png', dpi=130)
    plt.close(fig)
    return res


def inertia_J1(M, sol):
    """Quan tinh quanh truc J1 (kg m^2, xap xi khoi diem tai tam khoi) tren vung phay dao chi xuong:
    nho nhat / lon nhat, kem khoang cach ngang mui dao tuong ung; va o home."""
    out = {}
    poses = list(sol.values())[::7] + [M.cfg.joint_to_dh(np.zeros(4))]
    for k, ms in M_SPINDLE.items():
        bodies = M.with_spindle(ms)
        vals = []
        for q in poses:
            Ts = M.rob.frames(q)
            I = sum(m * np.sum(((Ts[fr][:3, :3] @ c + Ts[fr][:3, 3]) * 1e-3)[:2]**2) for _, fr, m, c in bodies)
            vals.append((I, np.hypot(*Ts[5][:2, 3])))
        lo, hi = min(vals[:-1]), max(vals[:-1])
        out[k] = dict(home=round(vals[-1][0], 3), min=round(lo[0], 3), r_tip_min=round(lo[1]),
                      max=round(hi[0], 3), r_tip_max=round(hi[1]))
    return out


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    M = Model()
    masses = {n: round(m, 3) for n, _, m, _ in M.bodies}
    com_sp = next(c for n, _, _, c in M.bodies if n == SPINDLE)
    print('khoi luong (kg):', masses, '| tam khoi spindle (he 4, mm):', com_sp.round(1), flush=True)
    rs, zs, ok, manip, sol = plane_maps(M)
    fig_workspace(M, rs, zs, ok)
    top = fig_top(M, rs, zs, ok)
    fig_manip(rs, zs, ok, manip, M)
    fig_gravity_map(M, rs, zs, ok, sol)
    print('workspace + ky di xong', flush=True)
    spd = fig_singular_speed(M)
    chord = chord_error(M)
    j4 = fig_j4_pitch(M)
    wl, wu, wt = gravity_scan(M)
    iner = inertia_J1(M, sol)
    zrows = {int(z): (float(rs[ok[i]].min()), float(rs[ok[i]].max())) for i, z in enumerate(zs)
             if ok[i].any() and int(z) % 50 == 0}
    res = dict(khoi_luong_kg=masses, tam_khoi_spindle_he4_mm=com_sp.round(1).tolist(),
               workspace_pitch_m90=dict(z_min=float(zs[ok.any(1)].min()), z_max=float(zs[ok.any(1)].max()),
                                        rho_min=float(rs[ok.any(0)].min()), rho_max=float(rs[ok.any(0)].max()),
                                        theo_z=zrows, vung_tu_tren=top),
               toc_do_gan_ky_di=spd, sai_lech_noi_suy_khop=chord, momen_J4_theo_pitch=j4,
               momen_trong_luc_max=dict(chi_khau=wl.round(2).tolist(), spindle_moi_kg=wu.round(3).tolist(),
                                        tong={k: v.round(2).tolist() for k, v in wt.items()}),
               quan_tinh_J1_kgm2=iner,
               motor=MOTOR, hieu_suat=ETA)
    (OUT / 'ket_qua.json').write_text(json.dumps(res, indent=2, ensure_ascii=False), encoding='utf-8')
    print(json.dumps(res, indent=1, ensure_ascii=False))


if __name__ == '__main__':
    main()
