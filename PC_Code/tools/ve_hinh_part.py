"""Render anh tung part / chi tiet con cua robot tu mo phong -> docs/hardware/robot_part/ (cho Hardware/robot_part.md).

Chay (tu thu muc PC_Code, ~1-2 phut vi phai do lai truc khop de dat chi tiet con vao dung khau):
    .venv\\Scripts\\python.exe tools\\ve_hinh_part.py
Ket qua: hinh_1_tong_the.png, hinh_2_tung_part.png, hinh_3_khau_0..4.png + parts.json
(kich thuoc, the tich, khoi luong neu la nhom / thep cua tung chi tiet).
"""
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pyvista as pv  # noqa: E402
import trimesh  # noqa: E402
from scipy import ndimage  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'tools'))
from build_cad_assets import load_parts, measure, occurrence_names  # noqa: E402
from robot import config  # noqa: E402
from robot.kinematics import Robot  # noqa: E402

OUT = ROOT.parent / 'docs' / 'hardware' / 'robot_part'
PALETTE = ['#8a8f98', '#e8a33d', '#3f6fd8', '#3fa45b', '#d64545', '#8e5bc8', '#e8c43d', '#5bb5c8',
           '#1f9e89', '#f28e2b', '#b07aa1', '#9c755f', '#edc948', '#76b7b2']
POSE = np.radians([25, -20, 40, -20])              # goc thuc dung de chup (mo canh tay ra cho de nhin)
VIEW = (-55, 22)                                    # (phuong vi, do cao) huong nhin, do
VIEW_KHAU = {0: (-55, 30), 1: (-35, 25), 2: (-60, 15), 3: (-80, 25), 4: (-55, 15)}
KHAU = {0: 'Khâu 0: đế cố định (không quay)', 1: 'Khâu 1: quay theo J1 (đế xoay)',
        2: 'Khâu 2: tay trên, quay theo J2', 3: 'Khâu 3: cẳng tay, quay theo J3',
        4: 'Khâu 4: cổ tay + giá kẹp + spindle, quay theo J4'}
TEN = {'BASE': 'BASE – đế', 'LINK1': 'LINK1 – cụm vai', 'LINK2': 'LINK2 – tay trên',
       'LINK3': 'LINK3 – cẳng tay', 'LINK4': 'LINK4 – cổ tay', 'partlink4': 'partlink4 – giá kẹp spindle',
       'HTNC 800W-1500W': 'HTNC 800W-1500W – spindle (CAD)',
       'HTNC 800W-1500W KIT.step': 'HTNC 800W-1500W – spindle (CAD)',
       'hg-kr43_ joint1': 'hg-kr43_ joint1 – servo HG-KR43',
       'dau_noi_servo_20': 'dau_noi_servo_20 – khớp nối trục',
       'shf-20-xxx-2uh': 'shf-20-xxx-2uh – giảm tốc Harmonic SHF-20',
       'bat_noi_joint1_chuan': 'bat_noi_joint1_chuan – bát gá motor',
       'noi_base_join1': 'noi_base_join1 – tấm nối với ổ J1', 'bottom': 'bottom – mặt bàn'}


def load_sub_parts(step):
    """-> {(part cap 1, chi tiet cap 2): trimesh (mm, he CAD)}. Mesh cua chinh part cap 1 -> (part, part)."""
    glb = ROOT / 'assets' / 'cache' / (step.stem + '.glb')
    names = occurrence_names(step.read_text(encoding='latin-1'))
    sc = trimesh.load(glb)
    par = sc.graph.transforms.parents
    root = next(c for c, p in par.items() if p == sc.graph.base_frame)
    out = {}
    for node in sc.graph.nodes_geometry:
        path = [node]
        while par.get(path[-1]) != root:
            path.append(par[path[-1]])
        top_id = path[-1].split('_')[0]
        sub_id = path[-2].split('_')[0] if len(path) >= 2 else top_id
        top = names[top_id]
        sub = top if sub_id == top_id else names[sub_id]       # 'NAUO3_xxx' = mesh cua chinh NAUO3
        T, g = sc.graph[node]
        m = sc.geometry[g].copy()
        m.apply_transform(T)
        m.apply_scale(1000.0)
        out.setdefault((top, sub), []).append(m)
    return {k: trimesh.util.concatenate(v) for k, v in out.items()}


def to_pv(m):
    return pv.wrap(m).clean()


def render(meshes, view, fit, size=(1300, 1100), zoom=1.0):
    """meshes = [(pv mesh, mau, do mo, id hoac None)].
    -> (anh RGB, {id: diem neo pixel (x, y)} o phan NHIN THAY cua tung mesh co id, plotter)."""
    pl = pv.Plotter(off_screen=True, window_size=size)
    pl.set_background('white')
    actors = []
    for mesh, col, op, mid in meshes:
        actors.append((pl.add_mesh(mesh, color=col, opacity=op, smooth_shading=True, split_sharp_edges=True,
                                   specular=0.3), mid))
    d = view_dir(view)
    lo, hi = fit.min(0), fit.max(0)
    c = (lo + hi) / 2
    pl.camera.focal_point = c
    pl.camera.position = c + d * 3000
    pl.camera.up = (0, 0, 1)
    pl.reset_camera(bounds=[lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]])
    pl.camera.zoom(zoom)
    img = pl.screenshot(None, return_img=True)
    # vung NHIN THAY cua tung mesh co id: so do sau khi ve rieng mesh do voi do sau khi ve tat ca mesh co id
    for act, mid in actors:
        act.SetVisibility(mid is not None)
        if mid is not None:
            act.prop.opacity = 1.0
    pl.render()
    z_all = pl.get_image_depth(fill_value=np.nan)
    anchors = {}
    for act, mid in actors:
        if mid is None:
            continue
        for other, _ in actors:
            other.SetVisibility(other is act)
        pl.render()
        z_k = pl.get_image_depth(fill_value=np.nan)
        mask = np.isfinite(z_k) & (np.abs(z_k - z_all) < 0.5)      # mm
        if mask.sum() < 20:
            continue
        dt = ndimage.distance_transform_edt(mask)                  # diem nam sau nhat ben trong vung nhin thay
        y, x = np.unravel_index(np.argmax(dt), dt.shape)
        anchors[mid] = (float(x) * img.shape[1] / mask.shape[1], float(y) * img.shape[0] / mask.shape[0])
    return img, anchors, pl


def annotate(img, items, title, out, margin=430):
    """Anh + nhan 2 ben le (matplotlib, co dau tieng Viet). items = [(chu, diem neo pixel, mau)]."""
    H, W = img.shape[:2]
    top = 70
    fig = plt.figure(figsize=((W + 2 * margin) / 100, (H + top) / 100), dpi=100)
    ax = fig.add_axes([0, 0, 1, H / (H + top)])
    ax.imshow(img, extent=[margin, margin + W, H, 0])
    ax.set_xlim(0, W + 2 * margin)
    ax.set_ylim(H, 0)
    ax.axis('off')
    fig.text(0.5, 1 - 35 / (H + top), title, ha='center', va='center', fontsize=16, fontweight='bold')
    pts = [(t, np.array(p) + [margin, 0], col) for t, p, col in items]
    left = [q for q in pts if q[1][0] < margin + W / 2]
    right = [q for q in pts if q[1][0] >= margin + W / 2]
    for group, x_lab, ha in ((left, margin - 15, 'right'), (right, margin + W + 15, 'left')):
        group.sort(key=lambda q: q[1][1])
        ys = [q[1][1] for q in group]
        gap = 70
        for i in range(1, len(ys)):                      # gian nhan cho khong chong nhau
            ys[i] = max(ys[i], ys[i - 1] + gap)
        if ys and ys[-1] > H - 30:
            ys[-1] = H - 30
            for i in range(len(ys) - 2, -1, -1):
                ys[i] = min(ys[i], ys[i + 1] - gap)
        for (t, (x, y), col), yl in zip(group, ys):
            ax.annotate(t, (x, y), (x_lab, yl), ha=ha, va='center', fontsize=13,
                        bbox=dict(boxstyle='round,pad=0.35', fc=col, ec='#333333', alpha=0.85),
                        arrowprops=dict(arrowstyle='-', color='#333333', lw=1.3))
            ax.plot(x, y, 'o', ms=6, color='black')
    fig.savefig(out, dpi=100)
    plt.close(fig)


def view_dir(view):
    a, e = np.radians(view[0]), np.radians(view[1])
    return np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])


def main():
    cfg = config.load()
    rob = Robot(cfg.params)
    cad = config.read_ini()['cad_model']
    chain = [s.strip() for s in cad['joint_parts'].split(',')]
    attached = dict(tuple(s.strip() for s in a.split('>')) for a in cad.get('attached', '').split(',') if '>' in a)
    tool = cad['tool_part'].strip()
    frame_of = {k: i for i, k in enumerate(chain)}
    for k, base in attached.items():
        frame_of[k] = frame_of[base]

    print('doc STEP + do lai truc khop ...', flush=True)
    tops = load_parts(cfg.step_file)
    m = measure(tops, chain, tool)
    subs = load_sub_parts(cfg.step_file)
    Tcad = rob.frames(cfg.cad_pose)
    Tnow = rob.frames(cfg.joint_to_dh(POSE))
    OUT.mkdir(parents=True, exist_ok=True)
    W4 = np.r_[np.c_[m['R'], np.zeros(3)], [[0, 0, 0, 1]]]

    def world(mesh):
        w = mesh.copy()
        w.apply_translation(-m['origin'])
        w.apply_transform(W4)
        return w

    def place(mesh, fr):
        """trimesh he CAD -> tu the chup (he the gioi, mm)."""
        w = world(mesh)
        w.apply_transform(Tnow[fr] @ np.linalg.inv(Tcad[fr]))
        return w

    top_names = list(dict.fromkeys(k[0] for k in subs))
    color = {t: PALETTE[i % len(PALETTE)] for i, t in enumerate(top_names)}
    placed_top = {t: place(trimesh.util.concatenate([v for (a, _), v in subs.items() if a == t]), frame_of[t])
                  for t in top_names}
    placed_sub = {k: place(v, frame_of[k[0]]) for k, v in subs.items()}
    robot_pts = np.vstack([v.vertices for t, v in placed_top.items() if t != 'bottom'])

    # ---------- hinh 1: tong the co nhan ----------
    names1 = list(placed_top)
    meshes = [(to_pv(w), color[t], 0.3 if t == 'bottom' else 1.0, None if t == 'bottom' else i)
              for i, (t, w) in enumerate(placed_top.items())]
    img, anc, pl = render(meshes, VIEW, robot_pts, zoom=1.35)
    items = [(TEN.get(names1[i], names1[i]), xy, color[names1[i]]) for i, xy in anc.items()]
    annotate(img, items, 'Hình 1 – Các part của robot (tên trong CAD ROBOT_2.STEP)', OUT / 'hinh_1_tong_the.png')
    pl.close()

    # ---------- hinh 2: to sang tung part ----------
    shown = sorted(top_names, key=lambda t: (frame_of[t], t))
    fig, axs = plt.subplots(2, 4, figsize=(20, 12.5))
    for ax, t in zip(axs.ravel(), shown):
        ms = [(to_pv(w), color[t] if u == t else '#cfcfcf', 1.0 if u == t else 0.15, None)
              for u, w in placed_top.items() if u == t or u != 'bottom']
        img, _, pl = render(ms, VIEW, robot_pts, size=(700, 800), zoom=1.7)
        pl.close()
        ax.imshow(img)
        ax.axis('off')
        ax.set_title(f'{TEN.get(t, t)}\n(khâu {frame_of[t]})', fontsize=14,
                     bbox=dict(fc=color[t], alpha=0.5, ec='none'))
    fig.suptitle('Hình 2 – Vị trí từng part (part tô màu, phần còn lại mờ)', fontsize=18, fontweight='bold')
    fig.tight_layout(rect=(0, 0, 1, 0.95), h_pad=3)
    fig.savefig(OUT / 'hinh_2_tung_part.png', dpi=90)
    plt.close(fig)

    # ---------- hinh 3: can canh tung khau, nhan tung chi tiet con ----------
    for fr in range(5):
        keys = [k for k in subs if frame_of[k[0]] == fr and k[0] != 'bottom']
        pts = np.vstack([placed_sub[k].vertices for k in keys])
        ms = [(to_pv(w), '#dcdcdc', 0.12, None) for t, w in placed_top.items()
              if frame_of[t] != fr and t != 'bottom']
        cols = [PALETTE[(i + 1 + 3 * fr) % len(PALETTE)] for i in range(len(keys))]
        ms += [(to_pv(placed_sub[k]), cols[i], 1.0, i) for i, k in enumerate(keys)]
        img, anc, pl = render(ms, VIEW_KHAU[fr], pts, zoom=0.9)
        items = [(TEN.get(keys[i][1], keys[i][1]), xy, cols[i]) for i, xy in anc.items()]
        annotate(img, items, f'Hình 3.{fr} – {KHAU[fr]}', OUT / f'hinh_3_khau_{fr}.png')
        pl.close()

    # ---------- so lieu ----------
    rows = []
    for (t, s), mw in subs.items():
        hull = abs(mw.convex_hull.volume)
        ok = 0 < mw.volume <= hull * 1.01
        vol = mw.volume if ok else hull                    # mesh ho qua nhieu -> bao loi (lon hon that)
        wv = world(mw)
        axis = np.linalg.eigh(np.cov((wv.vertices - wv.vertices.mean(0)).T))[1][:, 2]
        rows.append(dict(part=t, chi_tiet=s, khau=frame_of[t],
                         kich_thuoc_mm=[int(round(x)) for x in np.sort(mw.extents)[::-1]],
                         the_tich_cm3=round(float(vol) / 1000, 1), the_tich_tu_mesh=bool(ok),
                         kg_neu_nhom=round(float(vol) * 2.7e-6, 3), kg_neu_thep=round(float(vol) * 7.85e-6, 3),
                         z_tu_the_cad_mm=[round(float(wv.vertices[:, 2].min()), 1),
                                          round(float(wv.vertices[:, 2].max()), 1)],
                         truc_dai_nhat=np.round(np.abs(axis), 2).tolist()))
    res = dict(tu_the_chup_deg=np.degrees(POSE).round(1).tolist(), mat_tiep_xuc_J1_z_mm=round(float(m['J'][0][2]), 1),
               truc_J2_he_the_gioi=np.round(m['n'], 3).tolist(), chi_tiet=rows)
    (OUT / 'parts.json').write_text(json.dumps(res, indent=2, ensure_ascii=False), encoding='utf-8')
    for r in rows:
        print(r)
    print('anh:', sorted(p.name for p in OUT.glob('*.png')))


if __name__ == '__main__':
    main()
