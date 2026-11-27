"""Mo phong 3D robot 5 bac tu do (RRRRR): dong hoc thuan / nghich.

Dung lai fk()/ik() trong robot5dof_kinematics.py. Kich thuoc khau, vi tri home cua khop
va chieu truc toa do thuc te doc tu config.ini (xem robot_config.py).
Giao dien hien thi GOC KHOP THUC (0 = home) va TOA DO THUC; ben trong tinh theo DH.

Chay:
    python robot5dof_sim.py                         # cua so tuong tac (slider + o nhap so FK / IK)
    python robot5dof_sim.py --demo                  # hoat hinh: dau dung cu ve vong tron bang IK
    python robot5dof_sim.py --demo --save demo.gif  # luu hoat hinh
    python robot5dof_sim.py --png pose.png          # luu anh tinh

Cai dat:  python -m pip install numpy sympy matplotlib
"""
import argparse

import numpy as np

from robot_config import PARAMS, dh_to_joint, from_world, joint_to_dh, to_world

Q0_DEG = (0.0, 0.0, 0.0, 0.0, 0.0)          # tu the khoi dong (goc khop thuc) = home

# --------------------------------------------------------------- doc tham so ----
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
ap.add_argument('--demo', action='store_true', help='hoat hinh dau dung cu ve vong tron')
ap.add_argument('--save', metavar='FILE', help='luu hoat hinh --demo ra .gif')
ap.add_argument('--png', metavar='FILE', help='luu anh tinh roi thoat')
ap.add_argument('--frames', type=int, default=120)
args = ap.parse_args()

import matplotlib
if args.save or args.png:
    matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.widgets import Button, RadioButtons, Slider, TextBox

from robot5dof_kinematics import dh, fk, ik


# --------------------------------------------------------------- hinh hoc ----
def chain(q, p=PARAMS):
    """Danh sach T0i (i = 0..5) theo bang DH cua robot (q la goc DH)."""
    q1, q2, q3, q4, q5 = q
    rows = [(q1, p['d1'], p['a1'], np.pi / 2), (q2, 0, p['a2'], 0), (q3, 0, p['a3'], 0),
            (q4 + np.pi / 2, 0, 0, np.pi / 2), (q5, p['d5'], 0, 0)]
    Ts = [np.eye(4)]
    for r in rows:
        Ts.append(Ts[-1] @ dh(*r))
    return Ts


def pose_from_target(x, y, z, phi, q5):
    """He DH: vi tri (x,y,z), goc nghieng dung cu phi, goc DH q5 -> ma tran T05 muc tieu."""
    T = np.eye(4)
    T[:3, :3] = fk([np.arctan2(y, x), 0, 0, phi, q5], PARAMS)[:3, :3]   # R chi phu thuoc q1, phi, q5
    T[:3, 3] = (x, y, z)
    return T


def target_params(T):
    """Nguoc lai: T05 -> (vi tri DH, phi, nghiem IK nhanh 'truoc' hoac None)."""
    pos, a = T[:3, 3], T[:3, 2]
    q1 = np.arctan2(pos[1], pos[0])
    phi = np.arctan2(a[2], a @ np.array([np.cos(q1), np.sin(q1), 0]))
    s = ik(T, -1, True, PARAMS)
    return pos, phi, (s if s is not None else ik(T, +1, True, PARAMS))


# ------------------------------------------------------------------- canh ----
_R = PARAMS['a1'] + PARAMS['a2'] + PARAMS['a3'] + PARAMS['d5']      # tam voi toi da
_L = np.ceil((_R + 0.05) * 10) / 10
LIM = ((-_L, _L), (-_L, _L), (-0.05, np.ceil((PARAMS['d1'] + _R) * 10) / 10))   # x, y, z (m)
ARM_C, TOOL_C, TRAIL_C = '#2b5fa8', '#e08a00', '#d62728'


def _style(ax, plot):
    """Tao cac duong ve chung (canh tay, dung cu, vet, dich) tren mot truc."""
    arm, = plot('-o', color=ARM_C, lw=6, ms=9, mfc='w', mec=ARM_C, zorder=3)
    tool, = plot('-', color=TOOL_C, lw=9, solid_capstyle='round', zorder=4)
    tip, = plot('o', color=TOOL_C, ms=7, mec='k', zorder=5)
    trail, = plot('-', color=TRAIL_C, lw=1.4, zorder=2)
    target, = plot('*', ms=15, color='#2ca02c', mec='k', zorder=6)
    return arm, tool, tip, trail, target


class View2D:
    """Hinh chieu vuong goc len mat phang (truc i, truc j)."""

    def __init__(self, ax, i, j, title):
        self.ax, self.i, self.j = ax, i, j
        lab = 'XYZ'
        ax.set_xlim(*LIM[i])
        ax.set_ylim(*LIM[j])
        ax.set_aspect('equal', adjustable='box')
        ax.grid(True, c='0.9', lw=0.6)
        ax.set_axisbelow(True)
        ax.set_xlabel(f'{lab[i]} (m)', fontsize=8)
        ax.set_ylabel(f'{lab[j]} (m)', fontsize=8)
        ax.tick_params(labelsize=7)
        ax.set_title(title, fontsize=9, weight='bold')
        if j == 2:                                    # nhin ngang: mat dat + de
            ax.axhspan(LIM[2][0], 0, color='0.92', zorder=0)
            ax.axhline(0, c='0.4', lw=1)
            ax.add_patch(plt.Rectangle((-0.06, 0), 0.12, 0.025, color='0.3', zorder=1))
        else:                                         # nhin tu tren: de + vung voi toi
            ax.add_patch(plt.Circle((0, 0), _R, fill=False, ls='--', ec='0.6', lw=0.8))
            ax.add_patch(plt.Circle((0, 0), 0.06, color='0.3', zorder=1))
            ax.axhline(0, c='0.75', lw=0.5, zorder=0)
        ax.axvline(0, c='0.75', lw=0.5, zorder=0)
        self.arm, self.tool, self.tip, self.trail, self.target = _style(ax, lambda *a, **k: ax.plot([], [], *a, **k))

    def _set(self, line, pts):
        pts = np.asarray(pts).reshape(-1, 3)
        line.set_data(pts[:, self.i], pts[:, self.j])


class Scene:
    """Canh 3D + cac hinh chieu 2D (XY, XZ, YZ) cap nhat dong thoi.
    Nhan diem trong he DH, ve trong he toa do thuc (to_world)."""
    COL = ('#d62728', '#2ca02c', '#1f77b4')           # truc x, y, z

    def __init__(self, ax, views=()):
        self.ax, self.views = ax, list(views)
        ax.set_xlim(*LIM[0])
        ax.set_ylim(*LIM[1])
        ax.set_zlim(0, LIM[2][1])
        ax.set_box_aspect((1, 1, LIM[2][1] / (2 * _L)), zoom=0.9)
        ax.set_xlabel('X (m)', fontsize=8)
        ax.set_ylabel('Y (m)', fontsize=8)
        ax.set_zlabel('Z (m)', fontsize=8)
        ax.tick_params(labelsize=7)
        ax.set_title('3D', fontsize=9, weight='bold')
        g = np.linspace(-_L, _L, 11)
        for v in g:
            ax.plot([v, v], [-_L, _L], [0, 0], c='0.88', lw=0.6)
            ax.plot([-_L, _L], [v, v], [0, 0], c='0.88', lw=0.6)
        t = np.linspace(0, 2 * np.pi, 60)
        ax.plot(0.06 * np.cos(t), 0.06 * np.sin(t), 0 * t, c='0.3', lw=3)     # de
        self.shadow, = ax.plot([], [], [], '-', color='0.55', lw=4, alpha=0.35)  # bong tren nen
        self.arm, self.tool, self.tip, self.trail, self.target = _style(
            ax, lambda *a, **k: ax.plot([], [], [], *a, **k))
        self.frames = [[ax.plot([], [], [], c=c, lw=1.4)[0] for c in self.COL] for _ in range(6)]

    @staticmethod
    def _set(line, pts):
        pts = np.asarray(pts).reshape(-1, 3)
        line.set_data(pts[:, 0], pts[:, 1])
        line.set_3d_properties(pts[:, 2])

    def _all(self, name, pts):
        """Cap nhat duong 'name' (diem he DH) tren canh 3D va moi hinh chieu."""
        pts = to_world(np.asarray(pts).reshape(-1, 3))
        for v in [self] + self.views:
            v._set(getattr(v, name), pts)

    def draw(self, q, show_frames=True):
        """q: goc DH. Tra ve T05 (he DH)."""
        Ts = chain(q)
        o = [T[:3, 3] for T in Ts]
        d1 = PARAMS['d1']
        arm = np.array([[0, 0, 0], [0, 0, d1], o[1], o[2], o[3]])
        self._all('arm', arm)
        self._all('tool', [o[3], o[5]])
        self._all('tip', o[5])
        flat = np.vstack([arm, o[5]]) * (1, 1, 0)
        self._set(self.shadow, to_world(flat))
        for T, lines in zip(Ts, self.frames):
            for k, ln in enumerate(lines):
                if show_frames:
                    self._set(ln, to_world([T[:3, 3], T[:3, 3] + 0.05 * T[:3, k]]))
                else:
                    self._set(ln, np.empty((0, 3)))
        return Ts[-1]

    def dynamic_artists(self):
        """Cac net thay doi moi buoc (dung cho blitting)."""
        names = ('arm', 'tool', 'tip', 'trail', 'target')
        return ([getattr(v, n) for v in [self] + self.views for n in names]
                + [self.shadow] + [ln for lines in self.frames for ln in lines])

    def set_trail(self, pts):
        self._all('trail', pts if len(pts) else np.empty((0, 3)))

    def set_target(self, p, ok=True):
        self._all('target', [p] if p is not None else np.empty((0, 3)))
        for v in [self] + self.views:
            v.target.set_color('#2ca02c' if ok else '#d62728')


def make_scene(fig, rect):
    """Luoi 2x2 trong vung rect=(trai, duoi, rong, cao): 3D | XY (tren xuong) / XZ (truoc) | YZ (canh)."""
    l, b, w, h = rect
    hw, hh, pad = w / 2, h / 2, 0.045
    ax3 = fig.add_axes([l, b + hh, hw, hh], projection='3d')
    box = lambda x, y: fig.add_axes([x + pad, y + pad * 0.8, hw - 1.4 * pad, hh - 1.6 * pad])
    views = [View2D(box(l + hw, b + hh), 0, 1, 'XY - nhin tu tren xuong'),
             View2D(box(l, b), 0, 2, 'XZ - nhin tu truoc'),
             View2D(box(l + hw, b), 1, 2, 'YZ - nhin tu canh')]
    sc = Scene(ax3, views)
    ax3.view_init(elev=25, azim=45)        # nhin tu goc phan tam (+x, +y, +z): ca 3 truc huong ve phia nguoi xem
    ax3.disable_mouse_rotation()           # co dinh goc nhin (khong xoay / zoom bang chuot)
    return sc


def circle_path(n):
    """Vong tron trong he DH."""
    th = np.linspace(0, 2 * np.pi, n, endpoint=False)
    c = np.array([0.28, 0.0, 0.12])
    return th, np.stack([c[0] + 0.10 * np.cos(th), c[1] + 0.10 * np.sin(th), c[2] + 0 * th], 1)


def demo_solutions(n):
    """IK doc theo vong tron nam ngang, dung cu huong xuong (phi = -90 do), q5 quay."""
    th, path = circle_path(n)
    qs, err = [], 0.0
    for t, p in zip(th, path):
        T = pose_from_target(*p, -np.pi / 2, t)
        s = ik(T, -1, True, PARAMS)
        if s is None:
            raise SystemExit(f'diem {p} ngoai tam voi - doi config.ini hoac quy dao')
        err = max(err, np.abs(fk(s, PARAMS) - T).max())
        qs.append(s)
    return qs, path, err


def deg_joint(q_dh):
    """Goc DH (rad) -> goc khop thuc (do) de hien thi."""
    return np.rad2deg(dh_to_joint(q_dh))


# -------------------------------------------------------------------- che do ----
def snapshot(path):
    fig = plt.figure(figsize=(11, 10))
    sc = make_scene(fig, (0.01, 0.01, 0.98, 0.93))
    qs, ring, err = demo_solutions(120)
    sc.set_trail(np.vstack([ring, ring[:1]]))
    k = 20
    sc.draw(qs[k])
    sc.set_target(ring[k])
    fig.suptitle(f'Robot 5-DOF RRRRR - IK vong tron (sai so pose max {err:.1e})', weight='bold')
    fig.savefig(path, dpi=130)
    print('da luu', path)


def run_demo(n, save):
    qs, ring, err = demo_solutions(n)
    print(f'IK {n} diem, sai so pose FK(IK) lon nhat = {err:.2e}')
    fig = plt.figure(figsize=(11, 10))
    sc = make_scene(fig, (0.01, 0.01, 0.98, 0.93))
    tip = []

    def step(i):
        sc.draw(qs[i])
        tip.append(chain(qs[i])[-1][:3, 3])
        sc.set_trail(np.array(tip))
        sc.set_target(ring[i])
        fig.suptitle(f'IK: q khop thuc (do) = {np.round(deg_joint(qs[i]), 1)}', fontsize=10, weight='bold')

    anim = FuncAnimation(fig, step, frames=n, interval=40, repeat=False)
    if save:
        anim.save(save, writer=PillowWriter(fps=25))
        print('da luu', save)
    else:
        plt.show()


def run_interactive():
    fig = plt.figure(figsize=(15, 8.5))
    sc = make_scene(fig, (0.0, 0.01, 0.64, 0.98))
    state = dict(mode='FK', elbow=-1, front=True, busy=False)

    def mk(y, label, lo, hi, val, fmt, group):
        """Slider + o nhap so ben phai. Go so roi Enter de dat chinh xac."""
        s = Slider(fig.add_axes([0.70, y, 0.215, 0.025]), label, lo, hi, valinit=val, valfmt=fmt)
        s.valtext.set_visible(False)
        s.drawon = False                              # tu ve lai bang blit trong refresh()
        tb = TextBox(fig.add_axes([0.925, y - 0.003, 0.06, 0.031]), '', initial=fmt % val)
        s.group, s.box, s.fmt = group, tb, fmt

        def submit(text):
            if state['busy']:
                return
            try:
                v = float(text.replace(',', '.'))
            except ValueError:
                tb.set_val(fmt % s.val)
                return
            s.set_val(min(max(v, s.valmin), s.valmax))

        tb.on_submit(submit)
        s.on_changed(lambda _: schedule(group))
        return s

    fig.text(0.68, 0.955, 'Dong hoc thuan (FK): goc khop thuc (do), 0 = home', weight='bold', fontsize=9)
    fks = [mk(0.91 - 0.045 * i, f'q{i + 1}', -180, 180, Q0_DEG[i], '%.1f', 'FK') for i in range(5)]
    fig.text(0.68, 0.665, 'Dong hoc nghich (IK): dich (m / do), toa do thuc', weight='bold', fontsize=9)
    T0 = fk(joint_to_dh(np.deg2rad(Q0_DEG)), PARAMS)
    p0, phi0, s0 = target_params(T0)
    p0 = to_world(p0)
    iks = [mk(0.62 - 0.045 * i, n, lo, hi, v, f, 'IK')
           for i, (n, lo, hi, v, f) in enumerate([
               ('x', *LIM[0], p0[0], '%.3f'), ('y', *LIM[1], p0[1], '%.3f'),
               ('z', 0.0, LIM[2][1], p0[2], '%.3f'), ('phi', -180, 180, np.rad2deg(phi0), '%.1f'),
               ('q5', -180, 180, Q0_DEG[4], '%.1f')])]
    # useblit=False: radio ve cung nen tinh, tranh xung dot voi blit cua canh (refresh)
    r_mode = RadioButtons(fig.add_axes([0.68, 0.28, 0.08, 0.10]), ('FK', 'IK'), useblit=False)
    r_elb = RadioButtons(fig.add_axes([0.77, 0.28, 0.10, 0.10]), ('khuyu -', 'khuyu +'), useblit=False)
    r_frt = RadioButtons(fig.add_axes([0.88, 0.28, 0.10, 0.10]), ('truoc', 'sau'), useblit=False)
    for r, t in ((r_mode, 'che do'), (r_elb, 'nhanh q3'), (r_frt, 'nhanh q1')):
        r.ax.set_title(t, fontsize=8)
    b_home = Button(fig.add_axes([0.68, 0.225, 0.10, 0.035]), 'Ve HOME')
    fig.text(0.79, 0.236, 'Nhap so vao o ben phai slider roi nhan Enter', fontsize=7.5, color='0.35')
    info = fig.text(0.68, 0.015, '', family='monospace', fontsize=7.5, va='bottom')

    def sync(sliders, vals):
        """Dat gia tri slider + o nhap ma KHONG phat su kien va khong ve lai ngay.
        (TextBox.set_val goi canvas.draw() dong bo -> rat cham neu goi 10 lan moi lan keo.)"""
        state['busy'] = True
        for s, v in zip(sliders, vals):
            if abs(s.val - v) > 1e-9:
                s.eventson = False
                s.set_val(float(v))
                s.eventson = True
            t = s.fmt % v
            if s.box.text != t:
                s.box.text_disp.set_text(t)
        state['busy'] = False

    # Blitting, 2 lop nen:
    #   bg0 = nen tinh (truc, luoi, nhan, widget), chup sau moi lan ve day du
    #   bg  = bg0 + bang thong tin; chi dung lai khi chu thay doi (khong can ve lai ca figure)
    # Moi buoc keo chi ve cac net dong (dyn) len tren bg.
    dyn = sc.dynamic_artists()
    for s in fks + iks:
        dyn += [s.poly, s.box.text_disp] + ([s._handle] if hasattr(s, '_handle') else [])
    for a in dyn + [info]:
        a.set_animated(True)

    def draw_dyn():
        for a in dyn:
            fig.draw_artist(a)

    def bake_info():
        fig.canvas.restore_region(state['bg0'])
        fig.draw_artist(info)
        state['bg'] = fig.canvas.copy_from_bbox(fig.bbox)

    def on_draw(_):
        state['bg0'] = fig.canvas.copy_from_bbox(fig.bbox)
        bake_info()
        draw_dyn()

    def refresh():
        if state.get('bg') is None or not fig.canvas.supports_blit:
            fig.canvas.draw_idle()
            return
        fig.canvas.restore_region(state['bg'])
        draw_dyn()
        fig.canvas.blit(fig.bbox)

    fig.canvas.mpl_connect('draw_event', on_draw)

    # Gom cac su kien keo slider lien tiep: tinh + ve toi da ~60 lan/giay
    timer = fig.canvas.new_timer(interval=16)
    timer.single_shot = True
    state['queued'] = None

    def flush():
        group, state['queued'] = state['queued'], None
        update(group)

    def schedule(group):
        if state['busy']:
            return
        idle = state['queued'] is None
        state['queued'] = group
        if idle:
            timer.start()

    timer.add_callback(flush)

    # Bang thong tin nhieu dong ton ~30 ms de ve -> khong ve trong luc keo, chi cap nhat khi
    # nguoi dung dung tay ~0.2 s, bang cach ve rieng no vao lop nen bg (khong ve lai ca figure).
    info_timer = fig.canvas.new_timer(interval=200)
    info_timer.single_shot = True
    state['info'] = ''

    def show_info():
        info.set_text(state['info'])
        if state.get('bg0') is None or not fig.canvas.supports_blit:
            fig.canvas.draw_idle()
            return
        bake_info()
        refresh()

    def set_info(text):
        if text == state['info']:
            return
        state['info'] = text
        info_timer.stop()
        info_timer.start()

    info_timer.add_callback(show_info)

    def fmt_q(q):
        return ' '.join(f'{v:7.1f}' for v in q)

    def update(group=None):
        if state['busy']:
            return
        if group and group != state['mode']:          # cham vao nhom nao -> chuyen sang che do do
            state['mode'] = group
            state['busy'] = True
            r_mode.set_active(0 if group == 'FK' else 1)
            state['busy'] = False
        lines = []
        if state['mode'] == 'FK':
            q = joint_to_dh(np.deg2rad([s.val for s in fks]))
            T = fk(q, PARAMS)
            p, phi, _ = target_params(T)
            sync(iks, [*to_world(p), np.rad2deg(phi), deg_joint(q)[4]])
            sync(fks, [s.val for s in fks])
            sc.set_target(None)
        else:
            x, y, z, phi, q5 = [s.val for s in iks]
            q5_dh = joint_to_dh(np.r_[0, 0, 0, 0, np.deg2rad(q5)])[4]
            T = pose_from_target(*from_world([x, y, z]), np.deg2rad(phi), q5_dh)
            sync(iks, [x, y, z, phi, q5])
            sol = ik(T, state['elbow'], state['front'], PARAMS)
            if sol is None:
                sc.set_target(T[:3, 3], ok=False)
                set_info('NGOAI TAM VOI voi nhanh nay\n(thu doi nhanh khuyu/q1)')
                refresh()
                return
            q = sol
            sync(fks, deg_joint(q))
            sc.set_target(T[:3, 3], ok=True)
        Tf = sc.draw(q)
        lines.append('q thuc (do): ' + fmt_q(deg_joint(q)))
        lines.append('q DH   (do): ' + fmt_q(np.rad2deg(q)))
        lines.append('tip    (m) : ' + ' '.join(f'{v:7.3f}' for v in to_world(Tf[:3, 3])))
        lines.append('')
        lines.append('4 nghiem IK cua pose nay (goc khop thuc, do):')
        for el in (-1, +1):
            for fr in (True, False):
                s = ik(Tf, el, fr, PARAMS)
                tag = f'khuyu{el:+d} {"truoc" if fr else "sau  "}'
                if s is None:
                    lines.append(f'{tag}: ngoai tam')
                else:
                    e = np.abs(fk(s, PARAMS) - Tf).max()
                    lines.append(f'{tag}: ' + ' '.join(f'{v:6.1f}' for v in deg_joint(s)) + f'  e={e:.0e}')
        set_info('\n'.join(lines))
        refresh()

    def set_mode(label):
        if state['busy']:
            return
        state['mode'] = label
        update()

    def set_elbow(label):
        state['elbow'] = -1 if label.endswith('-') else +1
        update()

    def set_front(label):
        state['front'] = label == 'truoc'
        update()

    def go_home(_):
        sync(fks, Q0_DEG)
        update('FK')

    r_mode.on_clicked(set_mode)
    r_elb.on_clicked(set_elbow)
    r_frt.on_clicked(set_front)
    b_home.on_clicked(go_home)
    update()
    plt.show()


if __name__ == '__main__':
    if args.png:
        snapshot(args.png)
    elif args.demo:
        run_demo(args.frames, args.save)
    else:
        run_interactive()
