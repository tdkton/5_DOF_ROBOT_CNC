"""Danh gia va cham giua cac part co khi theo goc khop (mesh CAD) -> kiem tra gioi han khop de xuat.

Chay (tu thu muc PC_Code):
    .venv\\Scripts\\python.exe tools\\joint_limits_check.py             (~10 phut, luoi 5 deg)
    .venv\\Scripts\\python.exe tools\\joint_limits_check.py --step 10   (nhanh, luoi tho de thu)
Ket qua: docs/gioi_han_khop/ket_qua.json + hinh *.png - giai thich trong docs/GIOI_HAN_GOC_KHOP.md

Phuong phap (chi tiet trong tai lieu):
  - Khoi cung = cac part cung he khau (assets/cad_report.json). Moi khoi -> diem mau tren be mat + phap tuyen.
  - Do ngap cua diem p (khoi A) vao khoi B: q = diem gan nhat cua B, s = (p - q) . n_q; s < 0 -> p nam trong B.
    Va cham khi co >= MIN_POINTS diem ngap sau hon PEN_MM (loai nhieu lay mau o mat tiep xuc).
  - Cap ke nhau (noi qua 1 khop): bo cac diem da ngap san o home +-10 deg (truc, o bi, bulong lap chat).
  - Part co dinh (de, ban): hop bao theo tung lop chieu cao; q1 chi quay quanh truc de nen quet q1 bang
    phep quay diem, khong can tinh lai FK.
Goc trong file nay la goc khop THUC (do), 0 = home theo config.ini [joint_zero].
"""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from robot import config as rconfig  # noqa: E402
from robot.cad_model import load_link_meshes  # noqa: E402
from robot.kinematics import Robot  # noqa: E402

OUT = ROOT / 'docs' / 'gioi_han_khop'
PEN_MM = 2.0          # do ngap toi thieu (mm) coi la va cham
MIN_POINTS = 5        # so diem ngap toi thieu
VOX = 1.5             # khoang cach diem mau (mm) cho kiem tra mesh
VOX_ZONE = 6.0        # khoang cach diem mau (mm) cho kiem tra voi de / ban
SLAB = 15.0           # be day lop chieu cao (mm) khi lap hop bao part co dinh

# Gioi han de xuat (goc thuc, do) + rang buoc lien hop q3 + q4 >= COUPLE_MIN - xem tai lieu muc 6
PROPOSED_MIN = np.array([-170, -115, -35, -35], float)
PROPOSED_MAX = np.array([170, 108, 175, 175], float)
COUPLE_MIN = 0.0


# ------------------------------------------------------------------ mo hinh ----
class Body:
    """Diem mau be mat + phap tuyen ngoai cua mot khoi cung, trong he khau cua no."""

    def __init__(self, name, frame, pieces):
        self.name, self.frame = name, frame
        self.pts = np.vstack([p for p, _, _ in pieces])
        self.nrm = np.vstack([n for _, n, _ in pieces])
        self.lab = np.concatenate([np.full(len(p), part, object) for p, _, part in pieces])
        self.tree = cKDTree(self.pts)
        self.lo, self.hi = self.pts.min(0) - 20, self.pts.max(0) + 20


def sample(mesh, spacing):
    """Mesh PyVista -> (diem, phap tuyen) cach nhau ~spacing mm."""
    m = mesh.triangulate()
    tm = trimesh.Trimesh(m.points, m.faces.reshape(-1, 4)[:, 1:], process=False)
    p, f = trimesh.sample.sample_surface(tm, int(tm.area / (0.5 * spacing ** 2)) + 100, seed=0)
    _, idx = np.unique(np.floor(p / spacing).astype(np.int64), axis=0, return_index=True)
    return p[idx], tm.face_normals[f[idx]]


class Model:
    def __init__(self, cfg):
        self.cfg, self.robot = cfg, Robot(cfg.params)
        meshes = load_link_meshes(self.robot, cfg.cad_pose)
        base_name = rconfig.read_ini()['cad_model']['joint_parts'].split(',')[0].strip()
        self.bodies, self.fixed, coarse = {}, {}, {}
        for name, fr, _, _, m in meshes:
            if fr == 0:                              # part co dinh: de + cac part gan vao de (ban)
                self.fixed[name] = self._slabs(m.points)
                if name != base_name:
                    continue
            p, n = sample(m, VOX)
            key = 'DE' if fr == 0 else f'K{fr}'
            self.bodies.setdefault(key, (fr, []))[1].append((p, n, name))
            if fr >= 2:
                coarse.setdefault(fr, []).append(sample(m, VOX_ZONE)[0])
        self.bodies = {k: Body(k, fr, pc) for k, (fr, pc) in self.bodies.items()}
        self.coarse = {fr: np.vstack(v) for fr, v in coarse.items()}
        self.masks = {}

    @staticmethod
    def _slabs(points):
        """Hop bao theo tung lop chieu cao: [(z0, z1, xmin, xmax, ymin, ymax)]."""
        z = points[:, 2]
        out = []
        for z0 in np.arange(z.min(), z.max(), SLAB):
            s = points[(z >= z0) & (z <= z0 + SLAB)]
            if len(s):
                out.append((z0, z0 + SLAB, s[:, 0].min(), s[:, 0].max(), s[:, 1].min(), s[:, 1].max()))
        return np.array(out)

    def frames(self, qr):
        return self.robot.frames(self.cfg.joint_to_dh(np.radians(qr)))

    # ------------------------------------------------------ kiem tra mesh ----
    def signed(self, a, b, Ts, mask=None):
        """Khoang cach co dau (mm) tu diem khoi a toi be mat khoi b (am = nam trong b)."""
        A, B = self.bodies[a], self.bodies[b]
        M = np.linalg.inv(Ts[B.frame]) @ Ts[A.frame]
        idx = np.arange(len(A.pts)) if mask is None else np.flatnonzero(mask)
        Q = A.pts[idx] @ M[:3, :3].T + M[:3, 3]
        out = np.full(len(idx), 99.0)
        sel = np.flatnonzero(np.all((Q >= B.lo) & (Q <= B.hi), axis=1))
        if len(sel):
            d, i = B.tree.query(Q[sel], distance_upper_bound=10.0, workers=-1)
            ok = np.isfinite(d)
            s = np.einsum('ij,ij->i', Q[sel[ok]] - B.pts[i[ok]], B.nrm[i[ok]])
            out[sel[ok]] = np.where(s >= 0, d[ok], s)
        return idx, out

    def collide(self, a, b, Ts):
        """-> (so diem ngap > PEN_MM, do ngap lon nhat mm, cac part lien quan, diem ngap he the gioi)."""
        ka, kb = self.masks.get((a, b)), self.masks.get((b, a))
        n, depth, parts, where = 0, 0.0, set(), []
        for x, y, m in ((a, b, ka), (b, a, kb)):
            idx, s = self.signed(x, y, Ts, m)
            bad = s < -PEN_MM
            n += int(bad.sum())
            depth = max(depth, float(-s.min()))
            parts |= set(self.bodies[x].lab[idx[bad]])
            T = Ts[self.bodies[x].frame]
            where.append(self.bodies[x].pts[idx[bad]] @ T[:3, :3].T + T[:3, 3])
        return n, depth, parts, np.vstack(where)

    def hit(self, a, b, Ts):
        return self.collide(a, b, Ts)[0] >= MIN_POINTS

    def build_masks(self):
        """Cap ke nhau: bo diem ngap san (truc, o bi) - ngap o it nhat mot trong cac goc home, +-5, +-10."""
        keys = sorted(self.bodies, key=lambda k: self.bodies[k].frame)
        for a, b in zip(keys, keys[1:]):
            j = self.bodies[a].frame                 # khop noi a -> b
            for x, y in ((a, b), (b, a)):
                worst = None
                for dq in (0, -5, 5, -10, 10):
                    qr = np.zeros(4)
                    qr[j] = dq
                    _, s = self.signed(x, y, self.frames(qr))
                    worst = s if worst is None else np.minimum(worst, s)
                self.masks[(x, y)] = worst > -0.5
        return {f'{x}->{y}': int((~m).sum()) for (x, y), m in self.masks.items()}


# ---------------------------------------------------------------- phan tich ----
def sweep_adjacent(mdl, step=0.5):
    """Tung khop rieng (cac khop khac o home): va cham giua 2 khoi noi qua khop do."""
    pairs = [('DE', 'K1'), ('K1', 'K2'), ('K2', 'K3'), ('K3', 'K4')]
    grid = np.arange(-180, 180 + 1e-9, step)
    out = {}
    for j, (a, b) in enumerate(pairs):
        n = np.zeros(len(grid), int)
        depth = np.zeros(len(grid))
        for k, g in enumerate(grid):
            qr = np.zeros(4)
            qr[j] = g
            n[k], depth[k], _, _ = mdl.collide(a, b, mdl.frames(qr))
        bad = n >= MIN_POINTS
        lo = hi = None
        if bad.any():
            i0 = int(np.argmin(np.abs(grid)))
            l, h = i0, i0
            while l > 0 and not bad[l - 1]:
                l -= 1
            while h < len(grid) - 1 and not bad[h + 1]:
                h += 1
            lo, hi = float(grid[l]), float(grid[h])
        out[f'q{j + 1}'] = dict(pair=f'{a}-{b}', grid=grid, n=n, depth=depth, free=(lo, hi))
        print(f'  q{j + 1} ({a}-{b}): khoang khong va cham quanh home = {lo} .. {hi}', flush=True)
    return out


def map_pair(mdl, a, b, ji, jj, gi, gj):
    """Ban do va cham cua cap (a, b) theo 2 khop ji, jj (cac khop khac o home)."""
    M = np.zeros((len(gi), len(gj)), bool)
    Bi, Bj = mdl.bodies[b], mdl.bodies[a]
    for i, x in enumerate(gi):
        for k, y in enumerate(gj):
            qr = np.zeros(4)
            qr[ji], qr[jj] = x, y
            Ts = mdl.frames(qr)
            Mab = np.linalg.inv(Ts[Bi.frame]) @ Ts[Bj.frame]
            Q = mdl.coarse.get(Bj.frame, Bj.pts) @ Mab[:3, :3].T + Mab[:3, 3]
            if np.any(np.all((Q >= Bi.lo) & (Q <= Bi.hi), axis=1)):
                M[i, k] = mdl.hit(a, b, Ts)
    return M


def zone_hits(mdl, P, g1):
    """Diem P (n,3) he the gioi o q1 = 0 -> {ten part co dinh: mang bool theo tung q1 trong g1}."""
    ang = mdl.cfg.direction[0] * np.radians(g1)
    c, s = np.cos(ang), np.sin(ang)
    out = {}
    for name, slabs in mdl.fixed.items():
        hitq = np.zeros(len(g1), bool)
        r = np.hypot(P[:, 0], P[:, 1])
        for z0, z1, x0, x1, y0, y1 in slabs:
            rmax = np.hypot(max(abs(x0), abs(x1)), max(abs(y0), abs(y1)))
            sel = P[(P[:, 2] >= z0) & (P[:, 2] <= z1) & (r <= rmax)]
            if not len(sel):
                continue
            X = np.outer(sel[:, 0], c) - np.outer(sel[:, 1], s)
            Y = np.outer(sel[:, 0], s) + np.outer(sel[:, 1], c)
            hitq |= np.any((X >= x0) & (X <= x1) & (Y >= y0) & (Y <= y1), axis=0)
        out[name] = hitq
    return out


def grid_scan(mdl, g1, g2, g3, g4):
    """Quet (q2, q3, q4) x q1: tu va cham K1-K3, K1-K4, K2-K4 + va cham voi de / ban."""
    shape = (len(g2), len(g3), len(g4))
    self_hit = {k: np.zeros(shape, bool) for k in ('K1-K3', 'K1-K4', 'K2-K4')}
    fixed = {n: np.zeros(shape + (len(g1),), bool) for n in mdl.fixed}
    k24 = map_pair(mdl, 'K2', 'K4', 2, 3, g3, g4)     # chi phu thuoc q3, q4
    self_hit['K2-K4'][:] = k24[None]
    t0 = time.time()
    for i, x2 in enumerate(g2):
        Ts2 = mdl.frames([0, x2, 0, 0])
        P2 = mdl.coarse[2] @ Ts2[2][:3, :3].T + Ts2[2][:3, 3]
        z2 = zone_hits(mdl, P2, g1)
        for j, x3 in enumerate(g3):
            Ts3 = mdl.frames([0, x2, x3, 0])
            P3 = mdl.coarse[3] @ Ts3[3][:3, :3].T + Ts3[3][:3, 3]
            z3 = zone_hits(mdl, P3, g1)
            self_hit['K1-K3'][i, j, :] = mdl.hit('K1', 'K3', Ts3)
            for k, x4 in enumerate(g4):
                Ts = mdl.frames([0, x2, x3, x4])
                P4 = mdl.coarse[4] @ Ts[4][:3, :3].T + Ts[4][:3, 3]
                z4 = zone_hits(mdl, P4, g1)
                for n in fixed:
                    fixed[n][i, j, k] = z2[n] | z3[n] | z4[n]
                M = np.linalg.inv(Ts[1]) @ Ts[4]
                Q = mdl.coarse[4] @ M[:3, :3].T + M[:3, 3]
                B1 = mdl.bodies['K1']
                if np.any(np.all((Q >= B1.lo) & (Q <= B1.hi), axis=1)):
                    self_hit['K1-K4'][i, j, k] = mdl.hit('K1', 'K4', Ts)
        print(f'  q2 = {x2:6.1f}  ({i + 1}/{len(g2)}, {time.time() - t0:.0f} s)', flush=True)
    return self_hit, fixed


def admissible(g2, g3, g4):
    """Mat na (q2, q3, q4) nam trong gioi han de xuat + rang buoc q3 + q4 >= COUPLE_MIN."""
    Q2, Q3, Q4 = np.meshgrid(g2, g3, g4, indexing='ij')
    ok = np.ones(Q2.shape, bool)
    for q, j in ((Q2, 1), (Q3, 2), (Q4, 3)):
        ok &= (q >= PROPOSED_MIN[j]) & (q <= PROPOSED_MAX[j])
    return ok & (Q3 + Q4 >= COUPLE_MIN)


# -------------------------------------------------------------------- hinh ----
def plot_adjacent(adj, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(4, 1, figsize=(10, 9), sharex=True)
    for j, ax in enumerate(axs):
        d = adj[f'q{j + 1}']
        bad = d['n'] >= MIN_POINTS
        ax.plot(d['grid'], np.where(bad, d['depth'], 0), color='#d62728', lw=1.5)
        ax.fill_between(d['grid'], 0, 1, where=bad, color='#d62728', alpha=0.15, transform=ax.get_xaxis_transform())
        ax.axvspan(PROPOSED_MIN[j], PROPOSED_MAX[j], color='#2ca02c', alpha=0.08)
        for v in (PROPOSED_MIN[j], PROPOSED_MAX[j]):
            ax.axvline(v, color='#2ca02c', ls='--', lw=1.2)
        ax.set_ylabel(f'q{j + 1}: ngap (mm)')
        ax.set_title(f'Cap {d["pair"]} khi chi quay q{j + 1} (khop khac o home) - do: va cham '
                     f'(do ngap chan o 10 mm), xanh: gioi han de xuat', fontsize=9, loc='left')
        ax.set_ylim(0, 12)
        ax.grid(alpha=0.3)
    axs[-1].set_xlabel('goc khop thuc (do)')
    axs[-1].set_xticks(np.arange(-180, 181, 30))
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def plot_q3q4(g3, g4, M, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(8, 7))
    ax.imshow(M.T, origin='lower', extent=(g3[0], g3[-1], g4[0], g4[-1]), cmap='Reds', vmin=0, vmax=1.6,
              aspect='auto', interpolation='nearest')
    q3 = np.linspace(PROPOSED_MIN[2], PROPOSED_MAX[2], 200)
    lo = np.maximum(PROPOSED_MIN[3], COUPLE_MIN - q3)
    ax.fill_between(q3, lo, PROPOSED_MAX[3], color='#2ca02c', alpha=0.25, label='vung cho phep de xuat')
    ax.plot(q3, lo, color='#2ca02c', lw=2)
    ax.set_xlabel('q3 khuyu (do, goc thuc)')
    ax.set_ylabel('q4 co tay (do, goc thuc)')
    ax.set_title('Va cham LINK4 + partlink4 + spindle voi LINK2 theo (q3, q4)\n'
                 f'do: va cham, xanh: q3 in [{PROPOSED_MIN[2]:.0f}, {PROPOSED_MAX[2]:.0f}], '
                 f'q4 in [{PROPOSED_MIN[3]:.0f}, {PROPOSED_MAX[3]:.0f}], q3 + q4 >= {COUPLE_MIN:.0f}', fontsize=10)
    ax.set_xticks(np.arange(-180, 181, 30))
    ax.set_yticks(np.arange(-180, 181, 30))
    ax.grid(alpha=0.3)
    ax.legend(loc='lower right')
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def plot_fixed(g1, g2, frac, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(1, len(frac), figsize=(6 * len(frac), 5.2))
    for ax, (name, F) in zip(np.atleast_1d(axs), frac.items()):
        im = ax.imshow(100 * F, origin='lower', extent=(g1[0], g1[-1], g2[0], g2[-1]), cmap='magma_r', vmin=0,
                       vmax=100, aspect='auto', interpolation='nearest')
        ax.set_xlabel('q1 de (do)')
        ax.set_ylabel('q2 vai (do)')
        ax.set_title(f'% to hop (q3, q4) hop le cham "{name}"', fontsize=10)
        ax.set_xticks(np.arange(-180, 181, 45))
        fig.colorbar(im, ax=ax, label='%')
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def render(mdl, qr, path, title, cam='yz', marks=None):
    import pyvista as pv
    Ts = mdl.frames(qr)
    pl = pv.Plotter(off_screen=True, window_size=(760, 760))
    pl.set_background('white')
    for name, fr, color, opacity, m in load_link_meshes(mdl.robot, mdl.cfg.cad_pose):
        pl.add_mesh(m.transform(Ts[fr], inplace=False), color=color, opacity=min(opacity, 0.55),
                    smooth_shading=True)
    if marks is not None and len(marks):
        pl.add_points(marks, color='#ff0000', point_size=9, render_points_as_spheres=True)
    pl.add_text(title, position='upper_left', font_size=10, color='black')
    pl.camera_position = cam
    pl.camera.zoom(1.25)
    pl.screenshot(path)
    pl.close()


# -------------------------------------------------------------------- main ----
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--step', type=float, default=5.0, help='buoc luoi (do) khi quet nhieu khop')
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    cfg = rconfig.load()
    print('Doc mesh + lay mau be mat ...', flush=True)
    mdl = Model(cfg)
    print('  so diem:', {k: len(b.pts) for k, b in mdl.bodies.items()}, flush=True)
    print('  diem bo qua o mat lap ghep:', mdl.build_masks(), flush=True)

    cad = mdl.collide('K1', 'K2', mdl.robot.frames(cfg.cad_pose))
    print(f'Tu the CAD: K1-K2 ngap {cad[1]:.1f} mm ({cad[0]} diem)', flush=True)

    print('1) Quet tung khop ...', flush=True)
    adj = sweep_adjacent(mdl)
    plot_adjacent(adj, OUT / 'hinh_1_khop_ke_nhau.png')

    print('2) Ban do (q3, q4) cho LINK2 - cum co tay ...', flush=True)
    g3f = np.arange(-180, 180, 2.5)
    M34 = map_pair(mdl, 'K2', 'K4', 2, 3, g3f, g3f)
    plot_q3q4(g3f, g3f, M34, OUT / 'hinh_2_q3_q4.png')

    print('3) Quet (q1, q2, q3, q4) ...', flush=True)
    st = args.step
    q2lo, q2hi = adj['q2']['free']
    g1 = np.arange(-180, 180, st)
    g2 = np.arange(np.ceil(q2lo / st) * st, q2hi + 1e-9, st)
    g3 = np.arange(-60, 180, st)
    g4 = np.arange(-180, 180, st)
    self_hit, fixed = grid_scan(mdl, g1, g2, g3, g4)

    ok = admissible(g2, g3, g4)
    ok1 = (g1 >= PROPOSED_MIN[0]) & (g1 <= PROPOSED_MAX[0])
    check = {k: int((v & ok).sum()) for k, v in self_hit.items()}
    n_ok = int(ok.sum()) * int(ok1.sum())
    fixed_pct = {n: round(100.0 * (F & ok[..., None] & ok1).sum() / n_ok, 1) for n, F in fixed.items()}
    frac = {}
    for n, F in fixed.items():
        cnt = (F & ok[..., None]).sum(axis=(1, 2)).T                            # (q1, q2)
        frac[n] = (cnt / np.maximum(ok.sum(axis=(1, 2)), 1)).T
    plot_fixed(g1, g2, frac, OUT / 'hinh_3_de_ban.png')
    print('  tu va cham trong vung de xuat:', check, flush=True)
    print('  % tu the (trong vung de xuat) cham part co dinh:', fixed_pct, flush=True)

    print('4) Anh tu the ...', flush=True)
    cad_q = np.degrees(cfg.dh_to_joint(cfg.cad_pose))
    q2lo, q2hi = adj['q2']['free']
    shots = [([0, 0, 0, 0], 'anh_home.png', 'HOME (0, 0, 0, 0)', []),
             (cad_q, 'anh_tu_the_cad.png', 'Tu the trong file CAD: LINK2 xuyen vao LINK1 (diem do)',
              [('K1', 'K2'), ('DE', 'K2'), ('DE', 'K3')]),
             ([0, q2lo - 1.5, 0, 0], 'anh_q2_am.png', f'q2 = {q2lo - 1.5:.1f}: LINK2 cham LINK1', [('K1', 'K2')]),
             ([0, q2hi + 1.5, 0, 0], 'anh_q2_duong.png', f'q2 = {q2hi + 1.5:.1f}: LINK2 cham LINK1', [('K1', 'K2')]),
             ([0, 0, 60, -90], 'anh_q4_cham_khuyu.png', 'q3 = 60, q4 = -90: cum spindle dap vao LINK2', [('K2', 'K4')]),
             ([0, 0, -30, 20], 'anh_q3q4_gap.png', 'q3 = -30, q4 = 20 (q3 + q4 = -10): cham LINK2', [('K2', 'K4')])]
    for qr, fn, title, pairs in shots:
        Ts = mdl.frames(qr)
        marks = np.vstack([mdl.collide(a, b, Ts)[3] for a, b in pairs] + [np.zeros((0, 3))])
        render(mdl, qr, OUT / fn, title, marks=marks)

    res = dict(
        tham_so=dict(PEN_MM=PEN_MM, MIN_POINTS=MIN_POINTS, VOX=VOX, VOX_ZONE=VOX_ZONE, step=st),
        tu_the_cad=dict(K1_K2_ngap_mm=round(cad[1], 1), so_diem=cad[0]),
        khop_ke_nhau={k: dict(cap=v['pair'], khoang_tu_do=v['free']) for k, v in adj.items()},
        de_xuat=dict(min=PROPOSED_MIN.tolist(), max=PROPOSED_MAX.tolist(), q3_cong_q4_min=COUPLE_MIN),
        kiem_tra=dict(tu_va_cham_trong_vung_de_xuat=check, phan_tram_cham_part_co_dinh=fixed_pct,
                      so_tu_the_hop_le=n_ok),
        thoi_gian_s=round(time.time() - t0))
    (OUT / 'ket_qua.json').write_text(json.dumps(res, indent=2, ensure_ascii=False), encoding='utf-8')
    print(f'Xong sau {time.time() - t0:.0f} s -> {OUT}', flush=True)


if __name__ == '__main__':
    main()
