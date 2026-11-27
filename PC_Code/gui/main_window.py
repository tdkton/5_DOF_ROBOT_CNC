"""Cua so mo phong: PyVista (VTK, render bang GPU qua OpenGL) nhung trong Qt.

Trai: 1 khung 3D + 3 hinh chieu vuong goc (XY tren xuong, XZ truoc, YZ canh).
Phai: dong hoc thuan (4 goc khop) / nghich (x, y, z mui dung cu, pitch), chon nhanh nghiem,
      bang thong tin, demo quy dao.
Moi khau la mot actor dung chung cho 4 khung nhin; moi buoc chi dat ma tran T0i(q) cho actor.

Chuot (chon o "Chuot" trong bang dieu khien):
    Khoa          : chi zoom bang banh xe
    Xoay / zoom   : trackball camera
    Keo mui dao   : keo trai -> dich mui dung cu (IK), pitch giu nguyen
    Keo goc khop  : bam vao 1 khau roi keo trai / phai -> xoay khop cua khau do (FK)
    Do toa do     : click -> danh dau diem + toa do thuc (mm)
Khoi lap phuong o goc tren phai khung 3D: click mat / canh / goc de chon goc nhin (moi che do).
"""
import time

import numpy as np
import pyvista as pv
import vtk
from pyvistaqt import QtInteractor
from qtpy import QtCore, QtGui, QtWidgets

from gui.drive_window import DriveWindow
from gui.ik_overlay import IKOverlay
from gui.pulse_sim import PulseSim
from gui.themes import DEFAULT_THEME, THEMES, apply_theme, split_parts
from gui.view_cube import ViewCube
from gui.widgets import collapsible, help_button, load_set, save_set
from robot.cad_model import apply_table, load_link_meshes
from robot.drive import load as load_drive
from robot.floor import FloorCheck
from robot.kinematics import N_JOINTS, Robot, wrap

AXIS_COLORS = ('#d62728', '#2ca02c', '#1f77b4')        # X, Y, Z
AXIS_TXT = ('#c81e1e', '#1f8a1f', '#1763b8')           # mau chu nhan x, y, z cua he truc khop (dam hon mui ten de doc)
FRAME_L = 55.0                                         # chieu dai mui ten he truc khop (mm)
VIEW_NORMAL = {0: (0, 0, 1), 1: (0, 0, 1), 2: (0, 1, 0), 3: (1, 0, 0)}   # mat phang "nen" cua tung khung nhin
PANEL_W = 400                                          # bề rộng bảng điều khiển bên phải (px)
MOUSE_MODES = ('Khóa (chỉ zoom bằng bánh xe)', 'Xoay / zoom góc nhìn', 'Kéo mũi dao (IK)', 'Kéo góc khớp (FK)',
               'Đo tọa độ điểm click')
MOUSE_HELP = (
    'Bánh xe: zoom tự do tại vị trí con trỏ (từng khung). Click khối lập phương (góc trên phải khung 3D) để chọn góc nhìn.',
    'Trái: xoay | Shift + trái / giữa: dịch | bánh xe: zoom tại con trỏ. Khối lập phương vẫn click được.',
    'Kéo chuột trái để dịch mũi dao. Khung 3D: trong mặt phẳng ngang (giữ Shift lúc bấm: dọc trục Z). '
    'Hình chiếu: trong mặt phẳng hình chiếu. Giữ Ctrl: bám lưới 10 mm.',
    'Bấm vào một khâu rồi kéo trái / phải để xoay khớp của khâu đó (giữ Shift: xoay chậm).',
    'Click lên robot / bàn / khung nhìn → đánh dấu điểm và tọa độ thực (mm). Nút "Xóa điểm đo" để xóa.')
MEAS_COLOR = '#7b3fb5'
HILITE = '#ff8c1a'


class ValueRow:
    """Nhan + thanh truot + o nhap so, dong bo hai chieu."""

    def __init__(self, grid, row, label, lo, hi, val, step, decimals, unit, on_change):
        self.scale = 10 ** decimals
        self.label = QtWidgets.QLabel(label)
        self.slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.slider.setRange(int(round(lo * self.scale)), int(round(hi * self.scale)))
        self.spin = QtWidgets.QDoubleSpinBox()
        self.spin.setRange(lo, hi)
        self.spin.setDecimals(decimals)
        self.spin.setSingleStep(step)
        self.spin.setSuffix(f' {unit}')
        self.spin.setKeyboardTracking(False)            # go so -> Enter moi cap nhat
        self.spin.setMinimumWidth(82)
        grid.addWidget(self.label, row, 0)
        grid.addWidget(self.slider, row, 1)
        grid.addWidget(self.spin, row, 2)
        self.set(val)
        self.slider.valueChanged.connect(lambda v: (self._spin_quiet(v / self.scale), on_change()))
        self.spin.valueChanged.connect(lambda v: (self._slider_quiet(v), on_change()))

    def _spin_quiet(self, v):
        self.spin.blockSignals(True)
        self.spin.setValue(v)
        self.spin.blockSignals(False)

    def _slider_quiet(self, v):
        self.slider.blockSignals(True)
        self.slider.setValue(int(round(v * self.scale)))
        self.slider.blockSignals(False)

    def set(self, v):
        """Dat gia tri ma khong phat tin hieu."""
        self._spin_quiet(v)
        self._slider_quiet(v)

    def set_range(self, lo, hi):
        """Doi khoang gia tri (gia tri cu bi kep vao khoang moi), khong phat tin hieu."""
        v = min(max(self.value(), lo), hi)
        for w in (self.slider, self.spin):
            w.blockSignals(True)
        self.slider.setRange(int(round(lo * self.scale)), int(round(hi * self.scale)))
        self.spin.setRange(lo, hi)
        for w in (self.slider, self.spin):
            w.blockSignals(False)
        self.set(v)

    def value(self):
        return self.spin.value()


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self, cfg):
        super().__init__()
        self.cfg, self.robot = cfg, Robot(cfg.params)
        self.q = cfg.joint_to_dh(np.zeros(N_JOINTS))             # khoi dong o home
        self.trail = []
        self.demo = None
        self.soft = cfg.soft_enabled                     # dang dung gioi han mem chong va cham
        self.ws_actors = {}                              # che do workspace -> actor (tinh 1 lan, sau do bat / tat)
        self.mouse_mode = 0
        self.drag = None                                 # thao tac chuot dang dien ra
        self.meas = []                                   # diem do: [(p CAD, p thuc)]
        self.ikviz = IKOverlay(self)                     # lop phu minh hoa IK (tuy chon, mac dinh tat)
        self.drive_win = None                           # cua so thong so truyen dong (tao sau khi dung canh)
        off = load_set('hidden_views', ())               # hinh chieu dang an (1 XY, 2 XZ, 3 YZ)
        self.view_vis = {i: str(i) not in off for i in (1, 2, 3)}
        self.setWindowTitle('Mô phỏng robot 4 bậc tự do + spindle - PyVista / Qt (GPU)')
        self.resize(1100, 900)

        self.proj_x = 0.68                               # vi tri bien giua khung 3D va cac hinh chieu (0..1 chieu rong)
        self.plotter = QtInteractor(self, shape='1|3', border=True, border_color='#c8c8c8')
        self.split = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        self.split.setHandleWidth(7)
        self.split.setStyleSheet('QSplitter::handle { background: #d5dbe6; margin: 2px 1px; border-radius: 2px; }'
                                 'QSplitter::handle:hover { background: #8fb4e8; }')
        self.split.addWidget(self.plotter.interactor)
        scroll = QtWidgets.QScrollArea()                 # bang dieu khien: keo thanh chia sang phai de thu nho / an
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
        scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        scroll.setMinimumWidth(0)
        scroll.setWidget(self._build_panel())
        self.split.addWidget(scroll)
        self.split.setStretchFactor(0, 1)
        self.split.setStretchFactor(1, 0)
        self.split.setCollapsible(0, False)
        self.split.setCollapsible(1, True)
        self.split.setSizes([1100 - PANEL_W, PANEL_W])
        self.split.setToolTip('')
        self.setCentralWidget(self.split)
        self.status = self.statusBar()

        self._build_scene()
        apply_theme(self, THEMES[self.theme_box.currentIndex()])     # bang mau da chon (mac dinh: goc)
        self._install_mouse()
        self._set_mouse(0)
        self._apply_ranges()
        self._apply_layout()
        self.drive_win = DriveWindow(self, load_drive())
        self.update_from_fk()
        QtCore.QTimer.singleShot(300, self._report_gpu)

    # ------------------------------------------------------------- canh 3D ----
    def _build_scene(self):
        pl = self.plotter
        P = self.cfg.params
        reach = np.hypot(P['a1'] + P['a2'] + P['a3'] + P['d_tool'], P['d2'])
        self.reach = reach
        meshes = apply_table(load_link_meshes(self.robot, self.cfg.cad_pose), self.cfg)   # ban theo [table]
        self.zones = [(name, m.bounds) for name, i, _, _, m in meshes if i == 0]   # part co dinh: de, ban
        self.table_bounds = next((m.bounds for name, i, _, _, m in meshes if name == 'table'), None)
        self.floor = FloorCheck(self.robot, meshes)          # diem thap nhat cua robot -> mat phang z >= z_min
        meshes = split_parts(meshes)                         # tach dong co / hop so thanh actor rieng (chi de to mau)
        views =[(0, '3D'), (1, 'XY - nhin tu tren xuong (luoi 100 mm)'),
                 (2, 'XZ - nhin tu truoc (luoi 100 mm)'), (3, 'YZ - nhin tu canh (luoi 100 mm)')]

        pl.subplot(0)
        self.link_actors = []
        self.actor_info = {}                             # dia chi actor -> (khau, mau goc)
        self.part_actors, self.base_colors = {}, {}      # ten part -> actor / mau goc (cho bang mau giao dien)
        self.grid_actors, self.axis_label_actors = {}, []
        for name, i, color, opacity, m in meshes:
            a = pl.add_mesh(m, color=color, smooth_shading=True, split_sharp_edges=True, opacity=opacity,
                            specular=0.3, specular_power=20, name=name)
            self.link_actors.append((a, i))
            self.actor_info[_addr(a)] = (i, color)
            self.part_actors[name], self.base_colors[name] = a, color
        self.target = pl.add_mesh(pv.Sphere(radius=9), color='#2ca02c', name='target')
        self.trail_mesh = pv.PolyData(np.zeros((1, 3)))
        self.trail_actor = pl.add_mesh(self.trail_mesh, color='#d62728', line_width=3, name='trail')
        tri = _axes_arrows(FRAME_L)                      # he truc khop: 3 mui ten manh X do, Y xanh la, Z xanh duong
        self.frame_actors = [pl.add_mesh(tri.copy(), scalars='rgb', rgb=True, name=f'frame{i}', pickable=False)
                             for i in range(6)]
        self.frame_labels = []                           # [khung][x, y, z]: nhan chu o dau mui ten, di theo khung
        for i in range(6):
            self.frame_labels.append([
                pl.add_point_labels(np.array([e * FRAME_L * 1.25]), [n], text_color=c, font_size=15, bold=True,
                                    shape_color='white', shape_opacity=0.6, margin=1, show_points=False,
                                    always_visible=True, name=f'framelab{i}{n}', pickable=False, render=False)
                for e, n, c in zip(np.eye(3), 'xyz', AXIS_TXT)])
        shared = [a for a, _ in self.link_actors] + [self.target, self.trail_actor]

        for idx, title in views:
            pl.subplot(idx)
            if idx:
                for a in shared:
                    pl.add_actor(a, reset_camera=False)
            pl.add_text(title, position='upper_left', font_size=9, color='#333333')
            self._add_grid(idx, reach)
            self._add_ticks(idx)
            self._add_world_axes(idx, 150 if idx else 120)
            pl.set_background('white')
        pl.subplot(0)
        pl.enable_anti_aliasing('msaa', all_renderers=True)
        self.cube = ViewCube(pl, 0, self.cfg.y_sign)
        self.reset_views()

    def _grid_half(self, reach):
        return 100.0 * int(np.ceil(reach / 100.0))

    def _add_grid(self, idx, reach):
        """Luoi 100 mm: khung 3D ve tren mat ban (neu co [table]), hinh chieu ve sau robot."""
        s = self._grid_half(reach)
        n = int(s / 100)
        plane = lambda c, d: pv.Plane(center=c, direction=d, i_size=2 * s, j_size=2 * s,
                                      i_resolution=2 * n, j_resolution=2 * n)
        planes = {0: plane((0, 0, 0), (0, 0, 1)), 1: plane((0, 0, -s), (0, 0, 1)),
                  2: plane((0, s, 0), (0, 1, 0)), 3: plane((s, 0, 0), (1, 0, 0))}
        color = '#d0d4da'
        if idx == 0 and self.table_bounds is not None:
            b = self.table_bounds
            sx, sy = b[1] - b[0], b[3] - b[2]
            planes[0] = pv.Plane(center=((b[0] + b[1]) / 2, (b[2] + b[3]) / 2, 1.5), direction=(0, 0, 1),
                                 i_size=sx, j_size=sy, i_resolution=int(round(sx / 100)),
                                 j_resolution=int(round(sy / 100)))
            color = '#8f7d58'
        self.grid_actors[idx] = self.plotter.add_mesh(planes[idx], style='wireframe', color=color, line_width=1,
                                                      name=f'grid{idx}', pickable=False)

    def _add_ticks(self, idx, step=200):
        """So do (mm, toa do THUC) doc 2 truc nam trong mat phang cua khung nhin, moi `step` mm."""
        ys = self.cfg.y_sign
        if idx == 0 and self.table_bounds is not None:
            b = self.table_bounds
            s = int(max(abs(b[0]), abs(b[1]), abs(b[2]), abs(b[3])) // step * step)
        else:
            s = int(self._grid_half(self.reach) // step * step)
        vals = [v for v in range(-s, s + 1, step) if v]
        g = self._grid_half(self.reach)
        # (truc 1, truc 2): ham v -> diem CAD
        axes = {0: (lambda v: (v, 0, 3), lambda v: (0, ys * v, 3)),
                1: (lambda v: (v, 0, -g), lambda v: (0, ys * v, -g)),
                2: (lambda v: (v, g, 0), lambda v: (0, g, v)),
                3: (lambda v: (g, ys * v, 0), lambda v: (g, 0, v))}[idx]
        pts = [f(v) for f in axes for v in vals]
        self.plotter.add_point_labels(np.array(pts, float), [str(v) for _ in axes for v in vals],
                                      text_color='#8a8a8a', font_size=8, shape=None, show_points=False,
                                      always_visible=idx != 0, name=f'tick{idx}', pickable=False)

    def _add_world_axes(self, idx, L):
        """Mui ten truc toa do THUC (Y lat theo config) tai goc de, nhan kem don vi."""
        ys = self.cfg.y_sign
        dirs = [(1, 0, 0), (0, ys, 0), (0, 0, 1)]
        for k, (d, c) in enumerate(zip(dirs, AXIS_COLORS)):
            arrow = pv.Arrow(start=(0, 0, 0), direction=d, scale=L, tip_length=0.15, shaft_radius=0.02)
            self.plotter.add_mesh(arrow, color=c, name=f'ax{idx}{k}', pickable=False)
        pts = np.array(dirs, float) * (L * 1.15)
        self.axis_label_actors.append(
            self.plotter.add_point_labels(pts, ['X [mm]', 'Y [mm]', 'Z [mm]'], text_color='black', font_size=11,
                                          shape=None, show_points=False, always_visible=True, name=f'axl{idx}',
                                          pickable=False))

    def reset_views(self):
        """Goc nhin mac dinh. 3D: tu goc phan tam (+X, +Y, +Z) cua he THUC."""
        R = self.reach
        ys = self.cfg.y_sign
        cams = {0: ((2.0 * R, ys * 2.0 * R, 1.5 * R), (0, 0, 50), (0, 0, 1), False, None),
                1: ((0, 0, 3 * R), (0, 0, 0), (0, 1, 0), True, R * 0.9),           # X phai, Y CAD len
                2: ((0, -3 * R, 0), (0, 0, 0), (0, 0, 1), True, R * 0.9),          # X phai, Z len
                3: ((-3 * R, 0, 0), (0, 0, 0), (0, 0, 1), True, R * 0.9)}          # Y thuc phai, Z len
        for idx, (pos, foc, up, par, scale) in cams.items():
            cam = self.plotter.renderers[idx].camera
            cam.position = np.array(pos) + np.array(foc)
            cam.focal_point = foc
            cam.up = up
            cam.parallel_projection = par
            if par:
                cam.parallel_scale = scale
            else:
                cam.view_angle = 30
            ren = self.plotter.renderers[idx]
            ren.camera_set = True                       # khong cho PyVista tu reset camera lan ve dau
            # vung cat co dinh, du rong cho moi tu the (khong tinh theo tu the luc khoi dong)
            dist = np.linalg.norm(np.array(pos))
            cam.clipping_range = (max(dist - 2.5 * R, 10.0), dist + 2.5 * R)
        self.plotter.render()

    # ----------------------------------------------------------------- chuot ----
    def _set_mouse(self, mode):
        self.mouse_mode = int(mode)
        style = vtk.vtkInteractorStyleTrackballCamera() if mode == 1 else vtk.vtkInteractorStyleUser()
        self.plotter.iren.interactor.SetInteractorStyle(style)
        if hasattr(self, 'mouse_help'):
            self.mouse_help.setText(MOUSE_HELP[self.mouse_mode])

    def _install_mouse(self):
        """Observer uu tien cao tren interactor VTK: xu ly truoc kieu tuong tac (va chan no khi can)."""
        iren = self.plotter.iren.interactor
        self._obs = {ev: iren.AddObserver(ev, self._on_mouse, 10.0)
                     for ev in ('LeftButtonPressEvent', 'LeftButtonReleaseEvent', 'MouseMoveEvent',
                                'MouseWheelForwardEvent', 'MouseWheelBackwardEvent')}
        self.picker = vtk.vtkCellPicker()
        self.picker.SetTolerance(0.002)
        self.picker.PickFromListOn()
        for a, _ in self.link_actors:
            self.picker.AddPickList(a)

    def _consume(self, ev):
        self.plotter.iren.interactor.GetCommand(self._obs[ev]).SetAbortFlag(1)

    def _view_at(self, x, y):
        """Pixel -> chi so khung nhin (0: 3D, 1: XY, 2: XZ, 3: YZ) hoac None."""
        W, H = self.plotter.ren_win.GetSize()
        for i in range(4):
            if i and not self.view_vis[i]:
                continue
            vp = self.plotter.renderers[i].GetViewport()
            if vp[0] <= x / W <= vp[2] and vp[1] <= y / H <= vp[3]:
                return i
        return None

    # ----------------------------------------------------- bo cuc cac khung ----
    def _apply_layout(self):
        """3D ben trai, cac hinh chieu dang bat xep doc ben phai; khong con hinh chieu nao -> 3D chiem het."""
        r = self.plotter.renderers
        vis = [i for i in (1, 2, 3) if self.view_vis[i]]
        xs = self.proj_x if vis else 1.0
        r[0].SetViewport(0, 0, xs, 1)
        h = 1.0 / max(len(vis), 1)
        for k, i in enumerate(vis):
            r[i].SetViewport(xs, 1 - (k + 1) * h, 1, 1 - k * h)
        for i in (1, 2, 3):
            r[i].SetDraw(self.view_vis[i])
        self.plotter.render()

    def set_view_visible(self, i, on):
        self.view_vis[i] = bool(on)
        save_set('hidden_views', {str(k) for k, v in self.view_vis.items() if not v})
        self._apply_layout()

    def tile_windows(self):
        """Xếp cửa sổ mô phỏng (trái) và bảng truyền động (phải) vừa một màn hình."""
        scr = (self.screen() or QtGui.QGuiApplication.primaryScreen()).availableGeometry()
        wd = int(np.clip(0.34 * scr.width(), 540, 640))
        self.showNormal()
        self.setGeometry(scr.x(), scr.y(), scr.width() - wd, scr.height())
        dw = self.drive_win
        dw.showNormal()
        dw.setGeometry(scr.x() + scr.width() - wd, scr.y(), wd, scr.height())
        dw.show()
        dw.raise_()

    def _ray(self, idx, x, y):
        ren = self.plotter.renderers[idx]
        out = []
        for z in (0.0, 1.0):
            ren.SetDisplayPoint(x, y, z)
            ren.DisplayToWorld()
            w = np.array(ren.GetWorldPoint())
            out.append(w[:3] / w[3])
        return out

    def _plane_hit(self, idx, x, y, origin, normal):
        """Giao tia qua pixel (x, y) voi mat phang (origin, normal), he CAD; None neu song song."""
        p0, p1 = self._ray(idx, x, y)
        d, n = p1 - p0, np.asarray(normal, float)
        den = n @ d
        if abs(den) < 1e-9 * np.linalg.norm(d):
            return None
        return p0 + d * (n @ (np.asarray(origin, float) - p0)) / den

    def _on_mouse(self, iren, ev):
        x, y = iren.GetEventPosition()
        if ev == 'LeftButtonPressEvent':
            if self.cube.contains(x, y):                       # khoi lap phuong: moi che do
                d = self.cube.pick(x, y)
                if d is not None:
                    self.set_view_dir(d)
                self._consume(ev)
                return
            if self._near_edge(x):                             # keo bien giua 3D va hinh chieu
                self.drag = dict(kind='edge')
                self._consume(ev)
                return
            idx = self._view_at(x, y)
            if idx is None or self.mouse_mode in (0, 1):
                return
            self.stop_demo()
            if self.mouse_mode == 2:
                self._start_tool_drag(idx, x, y, iren.GetShiftKey())
            elif self.mouse_mode == 3:
                self._start_joint_drag(idx, x, y)
            else:
                self.drag = dict(kind='click', idx=idx, x=x, y=y)
            self._consume(ev)
        elif ev == 'MouseMoveEvent':
            if self.drag:
                if self.drag['kind'] == 'tool':
                    self._tool_drag(x, y, iren.GetControlKey())
                elif self.drag['kind'] == 'joint':
                    self._joint_drag(x, iren.GetShiftKey())
                elif self.drag['kind'] == 'edge':
                    self._edge_drag(x)
                self._consume(ev)
                return
            self._hover(x, y)
        elif ev == 'LeftButtonReleaseEvent':
            if self.drag:
                d, self.drag = self.drag, None
                if d['kind'] == 'click' and abs(x - d['x']) + abs(y - d['y']) < 6:
                    self._measure(d['idx'], x, y)
                elif d['kind'] == 'joint':
                    self._highlight(d['frame'], False)
                elif d['kind'] == 'edge':
                    self._edge_release()
                self._consume(ev)
        else:                                                   # banh xe (moi che do chuot: zoom tu do tai con tro)
            idx = self._view_at(x, y)
            if idx is not None:
                self._zoom(idx, 1.15 if ev == 'MouseWheelForwardEvent' else 1 / 1.15, x, y)
            self._consume(ev)

    def _zoom(self, idx, f, x=None, y=None):
        """Zoom he so f. Co (x, y): zoom TAI CON TRO (diem duoi con tro dung yen tren man hinh), tieu diem dich theo;
        khong co: dolly vao tieu diem nhu truoc."""
        ren = self.plotter.renderers[idx]
        cam = ren.GetActiveCamera()
        par = bool(cam.GetParallelProjection())
        q = None
        if x is not None:
            foc = np.array(cam.GetFocalPoint())
            q = self._plane_hit(idx, x, y, foc, cam.GetDirectionOfProjection())    # diem duoi con tro tren mat phang tieu diem
        if q is None:
            if par:
                cam.SetParallelScale(cam.GetParallelScale() / f)
            else:
                cam.Dolly(f)
        else:
            k = 1.0 - 1.0 / f
            pos = np.array(cam.GetPosition())
            d = (q - foc) * k if par else (q - pos) * k       # phoi canh: tinh tien camera doc tia qua con tro
            cam.SetPosition(*(pos + d))
            cam.SetFocalPoint(*(foc + d))
            if par:
                cam.SetParallelScale(cam.GetParallelScale() / f)
        ren.ResetCameraClippingRange()
        self.plotter.render()

    def _near_edge(self, x):
        if not any(self.view_vis.values()):
            return False
        W = self.plotter.ren_win.GetSize()[0]
        return abs(x - self.proj_x * W) <= 6

    def _edge_drag(self, x):
        W = self.plotter.ren_win.GetSize()[0]
        self.proj_x = float(np.clip(x / max(W, 1), 0.35, 1.0))
        self._apply_layout()
        self.status.showMessage('Kéo sang phải đến hết cỡ để ẩn các hình chiếu')

    def _edge_release(self):
        if self.proj_x > 0.96:                                  # keo het co -> an cac hinh chieu
            self.proj_x = 0.68
            for cb in self.cb_views.values():
                cb.setChecked(False)
        self.status.clearMessage()

    def _hover(self, x, y):
        self.plotter.interactor.setCursor(QtCore.Qt.SizeHorCursor if self._near_edge(x) else QtCore.Qt.ArrowCursor)
        """Toa do THUC duoi con tro: hinh chieu -> trong mat phang hinh chieu; 3D -> tren mat ban z = 0."""
        idx = self._view_at(x, y)
        if idx is None or self.cube.contains(x, y):
            return
        p = self._plane_hit(idx, x, y, (0, 0, 0), VIEW_NORMAL[idx])
        if p is None:
            return
        w = self.cfg.to_world(p)
        txt = {0: f'Mat ban (z = 0):  x = {w[0]:7.1f} mm   y = {w[1]:7.1f} mm',
               1: f'XY:  x = {w[0]:7.1f} mm   y = {w[1]:7.1f} mm',
               2: f'XZ:  x = {w[0]:7.1f} mm   z = {w[2]:7.1f} mm',
               3: f'YZ:  y = {w[1]:7.1f} mm   z = {w[2]:7.1f} mm'}[idx]
        self.status.showMessage(txt)

    # ---- keo mui dao (IK) ----
    def _start_tool_drag(self, idx, x, y, shift):
        tip, _ = self.robot.fk(self.q)
        if idx == 0:
            if shift:                                           # mat phang dung, quay ve phia camera
                d = np.array(self.plotter.renderers[0].GetActiveCamera().GetDirectionOfProjection())
                n = np.array([d[0], d[1], 0.0])
                n = n / np.linalg.norm(n) if np.linalg.norm(n) > 1e-6 else np.array([0.0, 1.0, 0.0])
            else:
                n = np.array([0.0, 0.0, 1.0])
        else:
            n = np.array(VIEW_NORMAL[idx], float)
        p0 = self._plane_hit(idx, x, y, tip, n)
        if p0 is not None:
            self.drag = dict(kind='tool', idx=idx, n=n, tip0=tip, p0=p0)

    def _tool_drag(self, x, y, snap):
        d = self.drag
        p = self._plane_hit(d['idx'], x, y, d['tip0'], d['n'])
        if p is None:
            return
        w = self.cfg.to_world(d['tip0'] + p - d['p0'])
        if snap:
            w = np.round(w / 10.0) * 10.0
        for r, v in zip(self.ik_rows[:3], w):
            r.set(v)
        self.update_from_ik()

    # ---- keo goc khop (FK) ----
    def _start_joint_drag(self, idx, x, y):
        if not self.picker.Pick(x, y, 0, self.plotter.renderers[idx]):
            return
        info = self.actor_info.get(_addr(self.picker.GetActor()))
        if not info or info[0] < 1:                              # de / ban: khong co khop
            self.status.showMessage('Bam vao mot khau cua robot (khong phai de / ban)', 2000)
            return
        frame = info[0]
        self.drag = dict(kind='joint', frame=frame, j=frame - 1, x0=x, v0=self.fk_rows[frame - 1].value())
        self._highlight(frame, True)

    def _joint_drag(self, x, fine):
        d = self.drag
        r = self.fk_rows[d['j']]
        v = d['v0'] + (x - d['x0']) * (0.05 if fine else 0.3)
        v = min(max(v, r.spin.minimum()), r.spin.maximum())
        r.set(v)
        self.update_from_fk()
        self.status.showMessage(f'Keo q{d["j"] + 1} = {r.value():6.1f} deg   (trai / phai; Shift: cham)')

    def _highlight(self, frame, on):
        for a, i in self.link_actors:
            if i == frame:
                a.prop.color = HILITE if on else self.actor_info[_addr(a)][1]
        self.plotter.render()

    # ---- do toa do ----
    def _measure(self, idx, x, y):
        ren = self.plotter.renderers[idx]
        if self.picker.Pick(x, y, 0, ren) and self.picker.GetCellId() >= 0:
            p = np.array(self.picker.GetPickPosition())
            src = 'be mat'
        else:
            p = self._plane_hit(idx, x, y, (0, 0, 0), VIEW_NORMAL[idx])
            src = 'mat phang khung nhin'
            if p is None:
                return
        w = self.cfg.to_world(p)
        k = len(self.meas) + 1
        self.meas.append((p, w))
        text = f'P{k} ({w[0]:.1f}, {w[1]:.1f}, {w[2]:.1f}) mm'
        pl = self.plotter
        pl.subplot(0)
        a = pl.add_mesh(pv.Sphere(radius=7, center=p), color=MEAS_COLOR, name=f'meas{k}', pickable=False,
                        reset_camera=False)
        for i in range(4):
            pl.subplot(i)
            if i:
                pl.add_actor(a, reset_camera=False, name=f'meas{k}', pickable=False)
            pl.add_point_labels(np.array([p]), [text], text_color=MEAS_COLOR, font_size=10, shape_color='white',
                                shape_opacity=0.75, show_points=False, always_visible=True, name=f'measl{k}_{i}',
                                pickable=False, render=False)
        pl.subplot(0)
        pl.render()
        self.status.showMessage(f'{text}   ({src})', 6000)
        self._show_info(*self.robot.fk(self.q))

    def clear_measure(self):
        for k in range(1, len(self.meas) + 1):
            self.plotter.remove_actor(f'meas{k}', render=False)
            for i in range(4):
                self.plotter.remove_actor(f'measl{k}_{i}', render=False)
        self.meas = []
        self.plotter.render()
        self._show_info(*self.robot.fk(self.q))

    # ---- goc nhin tu khoi lap phuong ----
    def set_view_dir(self, d):
        """Dat camera khung 3D nhin tu huong d (he CAD, tu tam ra camera), giu tieu diem va khoang cach."""
        d = np.asarray(d, float) / np.linalg.norm(d)
        ren = self.plotter.renderers[0]
        cam = ren.GetActiveCamera()
        f = np.array(cam.GetFocalPoint())
        dist = np.linalg.norm(np.array(cam.GetPosition()) - f)
        ys = self.cfg.y_sign
        if abs(d[2]) > 0.99:                                    # tren: phia SAU o mep tren man hinh
            up = (0, -ys, 0) if d[2] > 0 else (0, ys, 0)
        else:
            up = (0, 0, 1)
        cam.SetPosition(*(f + d * dist))
        cam.SetViewUp(*up)
        cam.OrthogonalizeViewUp()
        ren.ResetCameraClippingRange()
        self.plotter.render()

    # ------------------------------------------------------------ bang dieu khien ----
    def _build_panel(self):
        cfg = self.cfg
        panel = QtWidgets.QWidget()
        panel.setMinimumWidth(0)
        v = QtWidgets.QVBoxLayout(panel)
        v.setContentsMargins(2, 0, 0, 0)
        v.setSpacing(4)
        tight = lambda lay: (lay.setContentsMargins(6, 4, 6, 4), lay.setSpacing(3))

        g_fk = QtWidgets.QGroupBox('Động học thuận (FK): góc khớp, 0 = home')
        grid = QtWidgets.QGridLayout(g_fk)
        tight(grid)
        q0 = np.zeros(N_JOINTS)
        self.fk_rows = [ValueRow(grid, i, f'q{i + 1}', np.degrees(cfg.q_min[i]), np.degrees(cfg.q_max[i]),
                                 q0[i], 0.5, 1, '°', self.update_from_fk) for i in range(N_JOINTS)]
        collapsible(g_fk, key='fk')
        v.addWidget(g_fk)

        g_ik = QtWidgets.QGroupBox('Động học nghịch (IK): mũi dụng cụ, tọa độ thực')
        grid = QtWidgets.QGridLayout(g_ik)
        tight(grid)
        R = 800
        spec = [('x', -R, R, 1, 'mm'), ('y', -R, R, 1, 'mm'), ('z', -R, R, 1, 'mm'),
                ('pitch', -180, 180, 0.5, '°')]
        self.ik_rows = [ValueRow(grid, i, n, lo, hi, 0, st, 1, u, self.update_from_ik)
                        for i, (n, lo, hi, st, u) in enumerate(spec)]
        note = QtWidgets.QLabel('pitch: góc nghiêng trục spindle so với phương ngang ra ngoài (−90° = chỉ thẳng '
                                'xuống). Spindle chạy riêng, không phải khớp robot.')
        note.setWordWrap(True)
        note.setStyleSheet('color: #666; font-size: 11px')
        grid.addWidget(help_button(note), 3, 3)
        grid.addWidget(note, 4, 0, 1, 4)
        br = QtWidgets.QHBoxLayout()
        self.cb_auto = QtWidgets.QCheckBox('Nghiệm gần nhất')
        self.cb_auto.setToolTip('Tự chọn nghiệm IK gần tư thế hiện tại nhất (ưu tiên trong giới hạn khớp).\n'
                                'Bỏ chọn để tự chọn nhánh vai / khuỷu.')
        self.cb_auto.setChecked(True)
        self.cb_auto.toggled.connect(lambda on: ([c.setEnabled(not on) for c in self.branch], self.update_from_ik()))
        self.branch = [QtWidgets.QComboBox() for _ in range(2)]
        for c, items in zip(self.branch, (('vai trước', 'vai sau'), ('khuỷu −', 'khuỷu +'))):
            c.addItems(items)
            c.setEnabled(False)
            c.currentIndexChanged.connect(self.update_from_ik)
        br.addWidget(self.cb_auto)
        for c in self.branch:
            br.addWidget(c)
        grid.addLayout(br, 5, 0, 1, 4)
        collapsible(g_ik, key='ik',
                    on_toggle=lambda on: [c.setEnabled(not self.cb_auto.isChecked()) for c in self.branch])
        v.addWidget(g_ik)

        g_v = QtWidgets.QGroupBox('Hiển thị / thao tác')
        h = QtWidgets.QGridLayout(g_v)
        tight(h)
        b_home = QtWidgets.QPushButton('Về HOME')
        b_home.clicked.connect(lambda: self.set_joint(np.zeros(N_JOINTS)))
        b_cad = QtWidgets.QPushButton('Tư thế CAD')
        b_cad.clicked.connect(lambda: self.set_joint(self.cfg.dh_to_joint(self.cfg.cad_pose)))
        b_view = QtWidgets.QPushButton('Đặt lại góc nhìn')
        b_view.clicked.connect(self.reset_views)
        self.b_demo = QtWidgets.QPushButton('Demo vòng tròn')
        self.b_demo.clicked.connect(self.toggle_demo)
        b_meas = QtWidgets.QPushButton('Xóa điểm đo')
        b_meas.clicked.connect(self.clear_measure)
        b_drive = QtWidgets.QPushButton('Bảng truyền động')
        b_drive.setToolTip('Cửa sổ: góc / tốc độ khớp sau hộp số, tốc độ motor, tần số xung QD75 → driver')
        b_drive.clicked.connect(self.show_drive_window)
        self.cb_frames = QtWidgets.QCheckBox('Hệ trục khớp')
        self.cb_frames.setToolTip('Hệ trục của đế và các khớp J1..J4 (bỏ chọn để chỉ còn hệ trục EEF)')
        self.cb_frames.setChecked(True)
        self.cb_frames.toggled.connect(self._set_frame_vis)
        self.cb_eef = QtWidgets.QCheckBox('Hệ trục EEF (mũi dụng cụ)')
        self.cb_eef.setChecked(True)
        self.cb_eef.toggled.connect(self._set_frame_vis)
        self.cb_trail = QtWidgets.QCheckBox('Vẽ vết mũi dao')
        self.cb_trail.toggled.connect(self._clear_trail)
        b_tile = QtWidgets.QPushButton('Xếp 2 cửa sổ')
        b_tile.setToolTip('Đặt cửa sổ mô phỏng bên trái, bảng truyền động bên phải, vừa một màn hình')
        b_tile.clicked.connect(self.tile_windows)
        for k, w in enumerate((b_home, b_cad, b_view, self.b_demo, b_meas, b_drive,
                               self.cb_frames, self.cb_trail, b_tile)):
            h.addWidget(w, k // 3, k % 3)
        vb = QtWidgets.QHBoxLayout()
        vb.addWidget(QtWidgets.QLabel('Hình chiếu:'))
        self.cb_views = {}
        for i, name in ((1, 'XY (trên)'), (2, 'XZ (trước)'), (3, 'YZ (cạnh)')):
            cb = QtWidgets.QCheckBox(name)
            cb.setChecked(self.view_vis[i])
            cb.toggled.connect(lambda on, i=i: self.set_view_visible(i, on))
            self.cb_views[i] = cb
            vb.addWidget(cb)
        vb.addStretch(1)
        h.addLayout(vb, 3, 0, 1, 3)
        self.mouse_box = QtWidgets.QComboBox()
        self.mouse_box.addItems(MOUSE_MODES)
        self.mouse_box.currentIndexChanged.connect(self._set_mouse)
        self.mouse_help = QtWidgets.QLabel(MOUSE_HELP[0])
        self.mouse_help.setWordWrap(True)
        self.mouse_help.setStyleSheet('color: #666; font-size: 11px')
        mb = QtWidgets.QHBoxLayout()
        mb.addWidget(QtWidgets.QLabel('Chuột:'))
        mb.addWidget(self.mouse_box, 1)
        mb.addWidget(help_button(self.mouse_help))
        h.addLayout(mb, 4, 0, 1, 3)
        h.addWidget(self.mouse_help, 5, 0, 1, 3)
        self.cb_ikviz = QtWidgets.QCheckBox('Hiển thị độ dài các khâu (d1, a1, d2, a2, a3, d_tool)')
        self.cb_ikviz.setToolTip('Tùy chọn (mặc định tắt, không lưu): vẽ các đoạn d1, a1, d2, a2, a3, d_tool theo bảng DH, '
                                 'kèm giá trị mm. Các khâu robot được làm mờ khi bật.')
        self.cb_ikviz.toggled.connect(self.set_ikviz)
        h.addWidget(self.cb_ikviz, 6, 0, 1, 3)
        h.addWidget(self.cb_eef, 8, 0, 1, 3)
        self.theme_box = QtWidgets.QComboBox()
        self.theme_box.addItems([t['name'] for t in THEMES])
        saved = load_set('theme', (DEFAULT_THEME,))                  # chua chon lan nao -> bang 2 (xanh thep)
        self.theme_box.setCurrentIndex(next((i for i, t in enumerate(THEMES) if t['key'] in saved), 0))
        self.theme_box.setToolTip('Bảng màu cho model robot, mặt bàn, lưới và nền. Chỉ đổi màu hiển thị, '
                                  'lựa chọn được nhớ cho lần chạy sau.')
        self.theme_box.currentIndexChanged.connect(self.set_theme)
        tb = QtWidgets.QHBoxLayout()
        tb.addWidget(QtWidgets.QLabel('Màu:'))
        tb.addWidget(self.theme_box, 1)
        h.addLayout(tb, 7, 0, 1, 3)
        collapsible(g_v, key='view')
        v.addWidget(g_v)

        self.pulse = PulseSim(self)
        v.addWidget(self.pulse.build())

        g_l = QtWidgets.QGroupBox('Giới hạn khớp / workspace')
        h = QtWidgets.QGridLayout(g_l)
        tight(h)
        self.cb_soft = QtWidgets.QCheckBox('Giới hạn mềm chống va chạm')
        lo, hi = np.degrees(cfg.soft_min), np.degrees(cfg.soft_max)
        self.cb_soft.setToolTip('config.ini [soft_limits] - xem docs/GIOI_HAN_GOC_KHOP.md\n'
                                + '\n'.join(f'q{i + 1}: {lo[i]:g} .. {hi[i]:g}°' for i in range(N_JOINTS))
                                + f'\nq3 + q4 >= {np.degrees(cfg.q34_min):g}° (spindle không gập vào LINK2)')
        self.cb_soft.setChecked(self.soft)
        self.cb_soft.toggled.connect(self.set_soft)
        self.ws_box = QtWidgets.QComboBox()
        self.ws_box.addItems(['Workspace: ẩn', 'Workspace: chưa giới hạn ([joint_limits])',
                              'Workspace: giới hạn mềm + vùng cấm đế / bàn',
                              'Workspace: + ràng buộc sinh quỹ đạo (q2, q3, q4 tối đa; không vươn ra sau)'])
        self.ws_box.setToolTip('Mặt bao các điểm mũi dụng cụ tới được (tính 1 lần ~1-3 s, sau đó chỉ bật / tắt).\n'
                               'Vùng cấm chỉ xét mũi dụng cụ: không vào đế, không xuống dưới mặt bàn\n'
                               '(trừ khi ra ngoài mép bàn).\n'
                               'Chế độ cuối: thêm [generation_limits] và [reach_limit] trong config.ini, tức vùng '
                               'mà quỹ đạo sinh ra được phép tới (nằm trong vùng giới hạn mềm).')
        self.ws_box.currentIndexChanged.connect(self.show_workspace)
        h.addWidget(self.cb_soft, 0, 0)
        h.addWidget(self.ws_box, 1, 0)
        collapsible(g_l, key='limits')
        v.addWidget(g_l)

        g_i = QtWidgets.QGroupBox('Thông tin và nghiệm IK')
        il = QtWidgets.QVBoxLayout(g_i)
        tight(il)
        self.info = QtWidgets.QPlainTextEdit()
        self.info.setReadOnly(True)
        self.info.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont))
        self.info.setStyleSheet('font-size: 11px')
        il.addWidget(self.info)
        v.addWidget(g_i, stretch=1)
        v.addStretch(0)
        spacer = v.count() - 1

        def info_toggle(on):
            v.setStretchFactor(g_i, 1 if on else 0)
            v.setStretch(spacer, 0 if on else 1)
        collapsible(g_i, key='info', on_toggle=info_toggle)
        return panel

    # ------------------------------------------------------------- cap nhat ----
    def set_ikviz(self, on):
        self.ikviz.set_enabled(on)
        self.plotter.render()
        self._show_info(*self.robot.fk(self.q))

    def _set_frame_vis(self, *_):
        """Khung 0..4 (de + khop J1..J4) theo 'He truc khop'; khung 5 (EEF, mui dung cu) theo 'He truc EEF'."""
        for i, (a, labs) in enumerate(zip(self.frame_actors, self.frame_labels)):
            on = self.cb_eef.isChecked() if i == 5 else self.cb_frames.isChecked()
            a.SetVisibility(on)
            for lb in labs:
                lb.SetVisibility(on)
        self.plotter.render()

    def _update_frame_labels(self, Ts):
        """Dich nhan x, y, z theo tung khung (chu khong doi, chi doi vi tri)."""
        for T, labs in zip(Ts, self.frame_labels):
            for k, lb in enumerate(labs):
                pts = lb.GetMapper().GetInputConnection(0, 0).GetProducer().GetInput()
                pts.GetPoints().SetPoint(0, *(T[:3, 3] + T[:3, k] * FRAME_L * 1.25))
                pts.GetPoints().Modified()
                pts.Modified()

    def set_theme(self, i):
        if not hasattr(self, 'part_actors'):             # panel tao truoc canh 3D: ap sau khi dung canh
            return
        apply_theme(self, THEMES[int(i)])
        save_set('theme', {THEMES[int(i)]['key']})

    def show_drive_window(self):
        self.drive_win.show()
        self.drive_win.raise_()
        self.drive_win.activateWindow()

    def set_joint(self, qj, keep_play=False):
        self.stop_demo()
        if not keep_play and self.drive_win:
            self.drive_win.stop_ptp()
        for r, v in zip(self.fk_rows, np.degrees(qj)):
            r.set(v)
        self.update_from_fk()

    def update_from_fk(self):
        qj = np.radians([r.value() for r in self.fk_rows])
        if self.soft and qj[2] + qj[3] < self.cfg.q34_min:          # day q4 len bien q3 + q4 >= q34_min
            qj[3] = min(self.cfg.q34_min - qj[2], self.cfg.soft_max[3])
            self.fk_rows[3].set(np.degrees(qj[3]))
        q = self.cfg.joint_to_dh(qj)
        if self.soft and self.floor.lowest_q(q) < self.cfg.z_min and self.valid(self.q):
            for r, v in zip(self.fk_rows, np.degrees(self.cfg.dh_to_joint(self.q))):   # khong cho xuong
                r.set(v)                                                              # duoi mat phang
            self.status.showMessage(f'Chan: robot se xuong duoi mat phang z = {self.cfg.z_min:g} mm', 2000)
            return
        self.apply(q, target=None)

    # --------------------------------------------------- gioi han / workspace ----
    def _apply_ranges(self):
        """Khoang thanh truot = gioi han mem (neu bat) hoac [joint_limits]."""
        cfg = self.cfg
        lo, hi = np.degrees((cfg.soft_min, cfg.soft_max) if self.soft else (cfg.q_min, cfg.q_max))
        for i, r in enumerate(self.fk_rows):
            r.set_range(lo[i], hi[i])

    def set_soft(self, on):
        self.stop_demo()
        self.soft = on
        self._apply_ranges()
        self.update_from_fk()

    def show_workspace(self, mode):
        """0: an; 1: chua gioi han; 2: gioi han mem + vung cam; 3: nhu 2 + rang buoc sinh quy dao
        ([generation_limits], [reach_limit]). Moi che do tinh 1 lan roi chi bat / tat."""
        if mode and mode not in self.ws_actors:
            from robot import workspace
            self.status.showMessage('Dang tinh workspace ...')
            QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
            QtWidgets.QApplication.processEvents()
            t0 = time.perf_counter()
            try:
                mesh = workspace.build(self.cfg, mode >= 2, [b for _, b in self.zones], floor=self.floor,
                                       generation=(mode == 3))
                mesh = mesh.decimate_pro(0.8, preserve_topology=True)      # ~50k tam giac: ve nhe
            finally:
                QtWidgets.QApplication.restoreOverrideCursor()
            pl = self.plotter
            pl.subplot(0)
            a = pl.add_mesh(mesh, color=('#4c9be8', '#2ca02c', '#ff7f0e')[mode - 1], opacity=0.18, smooth_shading=True,
                            name=f'workspace{mode}', pickable=False, reset_camera=False)
            for idx in (1, 2, 3):
                pl.subplot(idx)
                pl.add_actor(a, reset_camera=False)
            pl.subplot(0)
            self.ws_actors[mode] = a
            self.status.showMessage(f'Workspace: {mesh.n_cells} tam giac, tinh trong '
                                    f'{time.perf_counter() - t0:.1f} s', 5000)
        for k, a in self.ws_actors.items():
            a.SetVisibility(k == mode)
        self.plotter.render()

    def zone_hit(self, p):
        """Ten part co dinh (de / ban) ma diem p (he CAD) nam trong hop bao + 10 mm, hoac None."""
        for name, b in self.zones:
            if b[0] - 10 <= p[0] <= b[1] + 10 and b[2] - 10 <= p[1] <= b[3] + 10 and p[2] <= b[5] + 10:
                return name
        return None

    def ik_target(self):
        """O nhap IK (toa do thuc) -> (p he CAD, pitch)."""
        x, y, z, pitch = (r.value() for r in self.ik_rows)
        return self.cfg.from_world([x, y, z]), np.radians(pitch)

    def valid(self, q):
        """Nghiem DH q nam trong gioi han dang dung (gioi han mem neu bat: ca q3 + q4 va mat phang z)."""
        ok = self.cfg.within_limits(self.cfg.dh_to_joint(q), self.soft)
        return ok and (not self.soft or self.floor.lowest_q(q) >= self.cfg.z_min)

    def solve(self, p, pitch):
        """Nghiem IK: gan q hien tai nhat (uu tien trong gioi han) hoac theo nhanh da chon.
        Khi bat gioi han mem: chi nhan nghiem trong gioi han mem."""
        if not self.cb_auto.isChecked():
            f, e = self.branch[0].currentIndex() == 0, -1 if self.branch[1].currentIndex() == 0 else 1
            s = self.robot.ik(p, pitch, f, e)
            return s if s is None or not self.soft or self.valid(s) else None
        sols = [s for s in self.robot.ik_all(p, pitch).values()
                if s is not None and (not self.soft or self.valid(s))]
        if not sols:
            return None
        key = lambda s: (not self.valid(s), np.sum(wrap(s - self.q)**2))
        return min(sols, key=key)

    def update_from_ik(self):
        p, pitch = self.ik_target()
        q = self.solve(p, pitch)
        if q is None:
            self.target.prop.color = '#d62728'
            self.target.user_matrix = _translate(p)
            msg = ' hoac ngoai GIOI HAN MEM' if self.soft else ''
            self.status.showMessage(f'Dich NGOAI TAM VOI{msg} (hoac ngoai gioi han nhanh da chon)', 3000)
            self.plotter.render()
            return
        for r, v in zip(self.fk_rows, np.degrees(self.cfg.dh_to_joint(q))):
            r.set(v)
        self.apply(q, target=p)

    def apply(self, q, target):
        t0 = time.perf_counter()
        self.q = np.asarray(q, float)
        Ts = self.robot.frames(self.q)
        for a, i in self.link_actors:
            a.user_matrix = Ts[i]
        for a, T in zip(self.frame_actors, Ts):
            a.user_matrix = T
        self._update_frame_labels(Ts)
        p, pitch = self.robot.fk(self.q)
        if target is None:                               # FK: dong bo o IK theo mui dung cu
            vals = [*self.cfg.to_world(p), np.degrees(pitch)]
            for r, v in zip(self.ik_rows, vals):
                r.set(v)
            self.target.SetVisibility(False)
        else:
            self.target.SetVisibility(True)
            self.target.prop.color = '#2ca02c'
            self.target.user_matrix = _translate(target)
        if self.cb_trail.isChecked():
            self.trail.append(p.copy())
            if len(self.trail) > 1:
                self.trail_mesh.copy_from(pv.lines_from_points(np.array(self.trail)))
        if self.ikviz.on:
            self.ikviz.update(self.q)
        self.plotter.render()
        self._show_info(p, pitch)
        if self.drive_win:
            self.drive_win.feed(self.cfg.dh_to_joint(self.q), self.cfg.to_world(p))
        self.status.showMessage(f'{self.gpu}   |   render {1000 * (time.perf_counter() - t0):.1f} ms')

    def _show_info(self, p, pitch):
        cfg = self.cfg
        fmt = lambda a: ' '.join(f'{v:7.1f}' for v in a)
        qj = np.degrees(cfg.dh_to_joint(self.q))
        Ts = self.robot.frames(self.q)
        pts = [Ts[3][:3, 3], Ts[3][:3, 3] + Ts[5][:3, 2] * cfg.params['d_tool'] / 2, p]   # co tay, giua spindle, mui
        hit = next((z for z in map(self.zone_hit, pts) if z), None)
        lines = ['q thuc (deg): ' + fmt(qj),
                 'q DH   (deg): ' + fmt(np.degrees(self.q)),
                 'mui dung cu (mm, thuc): ' + fmt(cfg.to_world(p)),
                 f'pitch dung cu: {np.degrees(pitch):6.1f} deg',
                 f'q3 + q4 = {qj[2] + qj[3]:6.1f} deg (gioi han mem >= {np.degrees(cfg.q34_min):g})   '
                 f'gioi han mem: {"BAT" if self.soft else "tat"}',
                 f'vung cam de / ban: {"CHAM " + hit if hit else "ok"} (xet co tay, giua spindle, mui)',
                 f'diem thap nhat cua robot: z = {self.floor.lowest_q(self.q):7.1f} mm '
                 f'(gioi han mem: >= {self.cfg.z_min:g})', '',
                 'Cac nghiem IK cua tu the nay (goc thuc, deg):']
        for (f, e), s in self.robot.ik_all(p, pitch).items():
            tag = f'{"vai truoc" if f else "vai sau  "} khuyu{e:+d}'
            if s is None:
                lines.append(f'{tag}: ngoai tam')
            else:
                mark = ' ' if self.valid(s) else '!'
                cur = '<' if np.allclose(np.cos(s - self.q), 1, atol=1e-6) else ' '
                lines.append(f'{tag}:{mark}' + ' '.join(f'{v:6.1f}' for v in np.degrees(cfg.dh_to_joint(s)))
                             + f' {cur}')
        lines += ['', '< = nghiem dang dung    ! = vuot gioi han khop' + (' (gioi han mem)' if self.soft else '')]
        if self.meas:
            lines += ['', 'Diem do (toa do thuc, mm):']
            lines += [f'P{k:<3d} {w[0]:8.1f} {w[1]:8.1f} {w[2]:8.1f}' for k, (_, w) in enumerate(self.meas, 1)]
        if self.ikviz.on:
            lines += [''] + self.ikviz.report_lines
        self.info.setPlainText('\n'.join(lines))

    def _clear_trail(self, *_):
        self.trail = []
        self.trail_mesh.copy_from(pv.PolyData(np.zeros((1, 3))))
        self.plotter.render()

    # ------------------------------------------------------------------ demo ----
    def toggle_demo(self):
        if self.demo:
            self.stop_demo()
            return
        p0, pitch = self.robot.fk(self.q)
        th = np.linspace(0, 2 * np.pi, 240)
        path = p0 + 80.0 * np.c_[np.cos(th) - 1, np.sin(th), 0 * th]     # vong tron ngang R = 80 mm qua diem hien tai
        qs, q = [], self.q
        for p in path:
            sols = [s for s in self.robot.ik_all(p, pitch).values()
                    if s is not None and (not self.soft or self.valid(s))]
            if not sols:
                self.status.showMessage('Quy dao demo ra ngoai tam voi / gioi han - doi tu the roi thu lai', 4000)
                return
            q = min(sols, key=lambda s: np.sum(wrap(s - q)**2))
            qs.append(q)
        self.cb_trail.setChecked(True)
        self._clear_trail()
        self.demo = dict(qs=qs, path=path, k=0, timer=QtCore.QTimer(self))
        self.demo['timer'].timeout.connect(self._demo_step)
        self.demo['timer'].start(16)
        self.b_demo.setText('Dung demo')

    def _demo_step(self):
        d = self.demo
        q = d['qs'][d['k']]
        for r, v in zip(self.fk_rows, np.degrees(self.cfg.dh_to_joint(q))):
            r.set(v)
        self.apply(q, target=d['path'][d['k']])
        d['k'] += 1
        if d['k'] >= len(d['qs']):
            self.stop_demo()

    def stop_demo(self):
        if self.demo:
            self.demo['timer'].stop()
            self.demo = None
            self.b_demo.setText('Demo vong tron')

    # ------------------------------------------------------------------- GPU ----
    gpu = 'GPU: ?'

    def _report_gpu(self):
        cap = self.plotter.ren_win.ReportCapabilities() or ''
        name = next((l.split(':', 1)[1].strip() for l in cap.splitlines() if 'renderer string' in l), '?')
        self.gpu = f'GPU: {name}'
        self.status.showMessage(self.gpu)

    def closeEvent(self, e):
        self.stop_demo()
        self.pulse.shutdown()
        if self.drive_win:
            self.drive_win.close()
        self.plotter.close()
        super().closeEvent(e)


def _addr(obj):
    """Dia chi doi tuong VTK (so sanh actor tra ve tu picker voi actor da tao)."""
    return obj.GetAddressAsString('vtkObject') if obj is not None else None


def _axes_arrows(L):
    """Hinh 3 mui ten truc toa do (X do, Y xanh la, Z xanh duong) dai L mm, mau theo diem (rgb), gop thanh 1 mesh."""
    arrows = []
    for d, c in zip(np.eye(3), ((214, 39, 40), (44, 160, 44), (31, 119, 180))):
        a = pv.Arrow(start=(0, 0, 0), direction=d, scale=L, tip_length=0.22, tip_radius=0.06, shaft_radius=0.018)
        a.point_data['rgb'] = np.tile(np.array(c, np.uint8), (a.n_points, 1))
        arrows.append(a)
    return arrows[0].merge(arrows[1:]).extract_surface(algorithm=None)


def _translate(p):
    T = np.eye(4)
    T[:3, 3] = p
    return T
