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
Bang dieu khien ben phai chia 2 tab: "Mo phong" (FK / IK / hien thi / gioi han) va "PLC / Thuc te"
(xung QD75 gia lap tach rieng khoi ket noi PLC that).
"""
import time

import numpy as np
import pyvista as pv
import vtk
from pyvistaqt import QtInteractor
from qtpy import QtCore, QtGui, QtWidgets

from gui.drive_window import DrivePanel
from gui.ik_overlay import IKOverlay
from gui.camera_console import CameraConsole
from gui.operate import Operate
from gui.preview import Preview
from gui.pulse_sim import PulseSim
from gui.real_gate import RealBar, RealGate, held_text
from gui.themes import DEFAULT_THEME, THEMES, apply_theme, split_parts
from gui.view_bar import PHASE_STYLE, SOURCES, PathRegistry, StatusStrip, build_toolbar
from gui.view_cube import ViewCube
from gui.widgets import collapsible, help_button, load_set, save_set
from robot.config import N_SLOT
from robot import config as robot_config
from robot.cad_model import apply_table, load_link_meshes
from robot.drive import load as load_drive
from robot.floor import FloorCheck
from robot.kinematics import N_JOINTS, Robot, wrap

AXIS_COLORS = ('#d62728', '#2ca02c', '#1f77b4')        # X, Y, Z
AXIS_TXT = ('#c81e1e', '#1f8a1f', '#1763b8')           # mau chu nhan x, y, z cua he truc khop (dam hon mui ten de doc)
FRAME_L = 55.0                                         # chieu dai mui ten he truc khop (mm)
VIEW_NORMAL = {0: (0, 0, 1), 1: (0, 0, 1), 2: (0, 1, 0), 3: (1, 0, 0)}   # mat phang "nen" cua tung khung nhin
PANEL_W = 400                                          # bề rộng bảng điều khiển bên phải (px)
ORBIT_STEP = 0.4                                       # do / pixel khi xoay khung 3D
MOUSE_MODES = ('Khóa (chỉ zoom bằng bánh xe)', 'Xoay / zoom góc nhìn', 'Kéo mũi khoan (IK)', 'Kéo góc khớp (FK)',
               'Đo tọa độ điểm click')
MOUSE_HELP = (
    'Bánh xe: zoom tự do tại vị trí con trỏ (từng khung). Click khối lập phương (góc trên phải khung 3D) để chọn góc nhìn.',
    'Khung 3D: trái = xoay quanh robot | Shift + trái hoặc giữa = dịch | bánh xe = zoom. '
    'Hình chiếu: trái / giữa = dịch | bánh xe = zoom tại con trỏ. Khối lập phương: click để chọn góc nhìn.',
    'Kéo chuột trái để dịch mũi khoan. Khung 3D: trong mặt phẳng ngang (giữ Shift lúc bấm: dọc trục Z). '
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
        self.spin.setMinimumWidth(66)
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


class ScaleTabs(QtWidgets.QTabWidget):
    """Tab ben phai: khi keo thanh chia thu nho thi chu thu nho theo be rong (toi thieu 70 %), de khong bi khuat o nhap."""

    def __init__(self, full_w):
        super().__init__()
        self.full_w = full_w
        self.base_pt = QtWidgets.QApplication.font().pointSizeF()
        if self.base_pt <= 0:
            self.base_pt = 9.0

    def resizeEvent(self, e):
        super().resizeEvent(e)
        k = min(1.0, max(0.7, e.size().width() / self.full_w))
        f = self.font()
        if abs(f.pointSizeF() - self.base_pt * k) > 0.2:
            f.setPointSizeF(self.base_pt * k)
            self.setFont(f)


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self, cfg):
        super().__init__()
        self.cfg, self.robot = cfg, Robot(cfg.params)
        self.q = cfg.joint_to_dh(np.zeros(N_JOINTS))             # khoi dong o home
        self.trail = []
        self.soft = cfg.soft_enabled                     # dang dung gioi han mem chong va cham
        self.ws_actors = {}                              # che do workspace -> actor (tinh 1 lan, sau do bat / tat)
        self.mouse_mode = 0
        self.drag = None                                 # thao tac chuot dang dien ra
        self.meas = []                                   # diem do: [(p CAD, p thuc)]
        self.ikviz = IKOverlay(self)                     # lop phu minh hoa IK (tuy chon, mac dinh tat)
        self.drivep = None                              # tab MO PHONG > Tinh toan (tao trong _build_panel)
        self.show_paths = 'off' not in load_set('show_paths', ())   # nut chung "Hien duong di mui khoan"
        self.trail_rec = False                           # dang ghi vet mui khoan (cac panel bat qua start_trail)
        self.pose_kind = None                            # nguon goc dang hien: sim / preview / real (set_pose_source)
        off = load_set('hidden_views', ())               # hinh chieu dang an (1 XY, 2 XZ, 3 YZ)
        self.view_vis = {i: str(i) not in off for i in (1, 2, 3)}
        self.setWindowTitle('Mô phỏng robot 4 bậc tự do + spindle - PyVista / Qt (GPU)')
        self.resize(1100, 900)

        self.proj_x = 0.68                               # vi tri bien giua khung 3D va cac hinh chieu (0..1 chieu rong)
        self.plotter = QtInteractor(self, shape='1|3', border=True, border_color='#5b6f8f', border_width=3.0)
        self.split = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        self.split.setObjectName('mainSplit')
        self.split.setHandleWidth(7)
        self._split_css = ('QSplitter::handle { background: #d5dbe6; margin: 2px 1px; border-radius: 2px; }'
                           'QSplitter::handle:hover { background: #8fb4e8; }')
        self.split.setStyleSheet(self._split_css)
        self._real_n = 0                                 # so tac vu dang chay THAT (tien trinh / JOG)
        self._blink = QtCore.QTimer(self)                # E12: vien do nhap nhay khi dang chay THAT
        self._blink.timeout.connect(self._blink_tick)
        self._blink_on = False
        from gui.button_watch import ButtonWatch
        self.btn_watch = ButtonWatch(self)               # nut RESET cung (o "Nghe nút RESET")
        self.gate = RealGate(self)                       # cong chay THAT dung chung (gui/real_gate.py)
        self.paths = PathRegistry(self)                  # moi actor duong di dang ky o day (1 nut an / hien chung)
        self.split.addWidget(self._build_view_area())    # dai trang thai + thanh cong cu + khung 3D
        self.split.addWidget(self._build_panel())        # bang dieu khien (tab): keo thanh chia sang phai de thu nho / an
        self.split.setStretchFactor(0, 1)
        self.split.setStretchFactor(1, 0)
        self.split.widget(0).setMinimumWidth(120)        # keo het sang trai: an ca khung robot (120: VTK loi khi khung ~1 px)
        self.split.setCollapsible(0, True)
        self.split.setCollapsible(1, True)
        self.split.setSizes([1100 - PANEL_W, PANEL_W])
        self.split.setToolTip('')
        self.setCentralWidget(self.split)
        self.status = self.statusBar()
        self.set_pose_source('sim')

        self._build_scene()
        apply_theme(self, THEMES[self.theme_box.currentIndex()])     # bang mau da chon (mac dinh: goc)
        self._install_mouse()
        self.mouse_box.setCurrentIndex(1)                # mac dinh: xoay / zoom goc nhin
        self._set_mouse(1)
        self._apply_ranges()
        self._set_frame_vis()                            # mac dinh: chi hien he truc EEF
        self._apply_layout()
        self.update_from_fk()
        self.reset_views()                               # khung camera theo tu the HOME (luc dung canh actor chua co ma tran)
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
        views = [(0, '3D  (luoi 100 mm)'), (1, 'XY - NHIN TU TREN'), (2, 'XZ - NHIN TU TRUOC'),
                 (3, 'YZ - NHIN TU CANH')]

        pl.subplot(0)
        self.link_actors = []
        self.actor_info = {}                             # dia chi actor -> (khau, mau goc)
        self.part_actors, self.base_colors = {}, {}      # ten part -> actor / mau goc (cho bang mau giao dien)
        self.grid_actors, self.axis_label_actors = {}, []
        self.world_axis_actors = []                      # mui ten + nhan truc the gioi (bat / tat cung 'Hien thi he truc')
        for name, i, color, opacity, m in meshes:
            a = pl.add_mesh(m, color=color, smooth_shading=True, split_sharp_edges=True, opacity=opacity,
                            specular=0.3, specular_power=20, name=name)
            self.link_actors.append((a, i))
            self.actor_info[_addr(a)] = (i, color)
            self.part_actors[name], self.base_colors[name] = a, color
        self.target = pl.add_mesh(pv.Sphere(radius=9), color='#2ca02c', name='target')
        self.trail_mesh = pv.PolyData(np.zeros((1, 3)))
        self.trail_actor = pl.add_mesh(self.trail_mesh, color=PHASE_STYLE['trace'][1], line_width=3, name='trail')
        self.paths.register('trail', [self.trail_actor], {'trace'}, visible=lambda: len(self.trail) > 1)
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
        shared += self._add_tool_rack(pl)
        shared += self._add_camera(pl)
        shared += self._add_work_area(pl)
        self._add_camera_dims(pl)                       # do dai camera (tuy chon, mac dinh an)

        for idx, title in views:
            pl.subplot(idx)
            if idx:
                for a in shared:
                    pl.add_actor(a, reset_camera=False)
            pl.add_text(title, position='upper_left', font_size=10 if idx else 9, color='#333333')
            self._add_grid(idx, reach)
            if idx == 0:                                 # hinh chieu: bo so chia, chi con mui ten truc
                self._add_ticks(idx)
            self._add_world_axes(idx, 150 if idx else 120)
            pl.set_background('white')
        for ren in pl.renderers:                         # khung vien ro rang giua 3D va tung hinh chieu
            ren.add_border(color='#34507f', width=4.0)
        pl.subplot(0)
        pl.enable_anti_aliasing('msaa', all_renderers=True)
        self.cube = ViewCube(pl, 0, self.cfg.y_sign)
        self.reset_views()

    def _add_tool_rack(self, pl):
        """Cum 4 ga dao (tinh, dat tren ban) + cau do + nhan G1..G3 tai mieng lo. Loi khi nap -> bo qua, khong lam hong GUI."""
        self.rack_mouths = None
        try:
            from robot import tool_rack
            rc = tool_rack.load_cfg()
            if not rc.enabled:
                return []
            actors = [pl.add_mesh(m, color=tool_rack.COLOR, smooth_shading=True, split_sharp_edges=True,
                                  specular=0.2, name=name, pickable=False) for name, m in tool_rack.load_meshes(self.cfg, rc)]
            mouths = tool_rack.hole_mouths(rc)
            self.rack_mouths = mouths                              # toa do THUC
            cad = self.cfg.from_world(mouths)
            for k, c in enumerate(cad):
                actors.append(pl.add_mesh(pv.Sphere(radius=6, center=c), color='#d62728', name=f'rack_hole{k + 1}',
                                          pickable=False))
            pl.add_point_labels(cad + np.array([0, 0, 25.0]), [f'G{k + 1}' for k in range(N_SLOT)],   # chi khung 3D
                                text_color='#7a1f1f', font_size=13, bold=True, shape_color='white',
                                shape_opacity=0.7, show_points=False, always_visible=True,
                                name='rack_labels', pickable=False)
            return actors
        except Exception as e:                                     # thieu STEP / cascadio ...
            print(f'[tool_rack] bo qua: {e}')
            return []

    def _add_work_area(self, pl):
        """Vung lam viec khoan: gia hinh binh hanh + khoi lam viec phia tren + 4 nhan goc. Loi -> bo qua."""
        self.work_area_actors = []
        try:
            from robot import work_area
            wc = work_area.load_cfg()
            if not wc.enabled:
                return []
            for name, m, color, op, is_line in work_area.meshes_cad(self.cfg, wc):
                kw = dict(line_width=3, lighting=False) if is_line else dict(opacity=op, smooth_shading=False)
                self.work_area_actors.append(pl.add_mesh(m, color=color, name=name, pickable=False, **kw))
            top = work_area.corners(wc)
            lab = self.cfg.from_world(np.column_stack([top, np.full(4, work_area.draw_z(wc) + wc.volume_h + 12.0)]))
            self.work_area_actors.append(pl.add_point_labels(
                lab, [f'V{k + 1}' for k in range(4)], text_color='#1b6f1b', font_size=12, bold=True, shape_color='white',
                shape_opacity=0.7, show_points=False, always_visible=True, name='wa_labels', pickable=False, render=False))
            return list(self.work_area_actors)
        except Exception as e:                                     # noqa: BLE001
            print(f'[work_area] bo qua: {e}')
            return []

    def set_work_area(self, on):
        for a in getattr(self, 'work_area_actors', []):
            a.SetVisibility(bool(on))
        self.plotter.render()

    def _add_camera(self, pl):
        """Camera kiem tra mui khoan (cay chu L, khung vung nhin xanh nuoc, cham den tam anh). Loi -> bo qua, khong lam hong GUI."""
        try:
            from robot import camera_check
            cc = camera_check.load_cfg()
            ccw = camera_check.load_work_cfg()
            cams = ([(cc, '')] if cc.enabled else []) + ([(ccw, 'w_')] if ccw is not None else [])
            if not cams:
                return []
            actors = []
            if not hasattr(self, 'cam_fov_actors'):
                self.cam_fov_actors = []
            for c, pre in cams:                                     # camera gia dao + camera vung khoan (2 camera cung luc)
                for name, m, color in camera_check.meshes_cad(self.cfg, c, pre):
                    kw = dict(line_width=3) if m.n_lines else dict(smooth_shading=True, specular=0.2)
                    a = pl.add_mesh(m, color=color, name=name, pickable=False, **kw)
                    if name in (pre + 'cam_fov', pre + 'cam_axis'):    # tam nhin: tuy chon, mac dinh an
                        a.SetVisibility(bool(getattr(self, 'cam_fov_on', False)))
                        self.cam_fov_actors.append(a)
                    else:
                        actors.append(a)
            return actors
        except Exception as e:                                     # noqa: BLE001
            print(f'[camera] bo qua: {e}')
            return []

    def _add_camera_dims(self, pl):
        """Cac doan do camera (khung 3D, mac dinh an): camera-tru nhua, camera-tru nhom, cao tru nhom, tia camera xuong ban."""
        self.cam_dim_actors = []
        try:
            from robot import camera_check
            cc = camera_check.load_cfg()
            if not cc.enabled:
                return
            pl.subplot(0)
            dots = set()
            for name, p0, p1, color, text in camera_check.dim_segments(cc):
                p0c, p1c = self.cfg.from_world(p0), self.cfg.from_world(p1)
                # cham tron: 2 dau cua duong kich thuoc; duong dong (text rong) thi cham o dau goc (diem do that)
                for k, pt in enumerate((p0c, p1c)[:2] if text else (p0c,)):
                    key = tuple(np.round(pt, 1))
                    if key not in dots:
                        dots.add(key)
                        self.cam_dim_actors.append(pl.add_mesh(
                            pv.Sphere(radius=5.0, center=pt), color=color, lighting=False,
                            name=f'camdimdot_{name}{k}', pickable=False, reset_camera=False))
                a = pl.add_mesh(pv.Line(p0c, p1c), color=color, line_width=6, lighting=False,
                                name=f'camdim_{name}', pickable=False, reset_camera=False)
                self.cam_dim_actors.append(a)
                if text:                                                   # duong dong (text rong) khong co nhan
                    self.cam_dim_actors.append(pl.add_point_labels(
                        np.array([(p0c + p1c) / 2]), [text], text_color=color, font_size=12, bold=True,
                        shape_color='white', shape_opacity=0.75, show_points=False,
                        always_visible=True, name=f'camdimlab_{name}', pickable=False, render=False))
            for a in self.cam_dim_actors:
                a.SetVisibility(False)
        except Exception as e:                                     # noqa: BLE001
            print(f'[camera dims] bo qua: {e}')

    def set_cam_fov(self, on):
        self.cam_fov_on = bool(on)
        for a in getattr(self, 'cam_fov_actors', []):
            a.SetVisibility(self.cam_fov_on)
        self.plotter.render()

    def set_cam_dims(self, on):
        for a in getattr(self, 'cam_dim_actors', []):
            a.SetVisibility(bool(on))
        self.plotter.render()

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
        """Mui ten truc toa do THUC (Y lat theo config) tai goc de. Khung 3D: ca 3 truc kem don vi;
        hinh chieu: chi 2 truc nam trong mat phang cua khung nhin (XY: x, y; XZ: x, z; YZ: y, z)."""
        ys = self.cfg.y_sign
        dirs = [(1, 0, 0), (0, ys, 0), (0, 0, 1)]
        keep = {0: (0, 1, 2), 1: (0, 1), 2: (0, 2), 3: (1, 2)}[idx]
        names = ('X [mm]', 'Y [mm]', 'Z [mm]') if idx == 0 else ('X', 'Y', 'Z')
        for k in keep:
            arrow = pv.Arrow(start=(0, 0, 0), direction=dirs[k], scale=L, tip_length=0.15, shaft_radius=0.02 if idx == 0 else 0.03)
            self.world_axis_actors.append(
                self.plotter.add_mesh(arrow, color=AXIS_COLORS[k], name=f'ax{idx}{k}', pickable=False))
        pts = np.array([dirs[k] for k in keep], float) * (L * 1.15)
        lab = self.plotter.add_point_labels(pts, [names[k] for k in keep], text_color='black',
                                            font_size=11 if idx == 0 else 14, bold=idx != 0, shape=None,
                                            show_points=False, always_visible=True, name=f'axl{idx}', pickable=False)
        self.axis_label_actors.append(lab)
        self.world_axis_actors.append(lab)

    def _model_sphere(self):
        """(tam, ban kinh) hinh cau bao robot (khong tinh ban / luoi / workspace), he CAD, theo tu the hien tai."""
        lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
        for name, a in self.part_actors.items():
            if name.startswith('table'):
                continue
            b = np.array(a.GetBounds()).reshape(3, 2)
            lo, hi = np.minimum(lo, b[:, 0]), np.maximum(hi, b[:, 1])
        if not np.all(np.isfinite(lo)):
            return np.array([0.0, 0.0, 50.0]), self.reach
        return (lo + hi) / 2, max(float(np.linalg.norm(hi - lo)) / 2, 0.45 * self.reach)

    def default_dir(self):
        """Huong nhin mac dinh khung 3D: tu mat TRAI cua robot, chech nhe ve phia truoc va len tren de thay khoi 3D."""
        ys = self.cfg.y_sign
        d = np.array([ys * 1.0, ys * 0.35, 0.45])
        return d / np.linalg.norm(d)

    def _frame_3d(self, d):
        """Dat camera khung 3D nhin tu huong d, tieu diem = tam robot, khoang cach vua khit robot."""
        d = np.asarray(d, float) / np.linalg.norm(d)
        ren = self.plotter.renderers[0]
        cam = ren.GetActiveCamera()
        c, r = self._model_sphere()
        self.pivot, self.pivot_r = c, r
        cam.SetViewAngle(30)
        dist = 1.15 * r / np.sin(np.radians(cam.GetViewAngle() / 2))
        ys = self.cfg.y_sign
        if abs(d[2]) > 0.99:                                    # tren / duoi: phia SAU o mep tren man hinh
            up = (0, -ys, 0) if d[2] > 0 else (0, ys, 0)
        else:
            up = (0, 0, 1)
        cam.SetFocalPoint(*c)
        cam.SetPosition(*(c + d * dist))
        cam.SetViewUp(*up)
        cam.OrthogonalizeViewUp()
        cam.SetClippingRange(max(dist - 3 * r, 10.0), dist + 3 * r)
        ren.camera_set = True                           # khong cho PyVista tu reset camera lan ve dau

    def reset_views(self):
        """Goc nhin mac dinh. 3D: tu mat trai robot, chech nhe (default_dir). Hinh chieu: truc dien."""
        R = self.reach
        self._frame_3d(self.default_dir())
        c, r = self.pivot, self.pivot_r
        # hinh chieu: tieu diem tai tam robot (trong mat phang khung nhin), co khung vua khit robot
        cams = {1: ((0, 0, 3 * R), (c[0], c[1], 0), (0, 1, 0)),             # X phai, Y CAD len
                2: ((0, -3 * R, 0), (c[0], 0, c[2]), (0, 0, 1)),            # X phai, Z len
                3: ((-3 * R, 0, 0), (0, c[1], c[2]), (0, 0, 1))}            # Y thuc phai, Z len
        for idx, (pos, foc, up) in cams.items():
            ren = self.plotter.renderers[idx]
            cam = ren.camera
            cam.position = np.array(pos) + np.array(foc)
            cam.focal_point = foc
            cam.up = up
            cam.parallel_projection = True
            cam.parallel_scale = max(1.05 * r, 0.5 * R)
            ren.camera_set = True
            dist = np.linalg.norm(np.array(pos))
            cam.clipping_range = (max(dist - 2.5 * R, 10.0), dist + 2.5 * R)
        self.plotter.render()

    # ----------------------------------------------------------------- chuot ----
    def _set_mouse(self, mode):
        self.mouse_mode = int(mode)
        self.drag = None
        self.plotter.iren.interactor.SetInteractorStyle(vtk.vtkInteractorStyleUser())   # xoay / dich / zoom tu xu ly (_on_mouse)
        if hasattr(self, 'mouse_box'):
            self.mouse_box.setToolTip(MOUSE_HELP[self.mouse_mode])

    def _install_mouse(self):
        """Observer uu tien cao tren interactor VTK: xu ly truoc kieu tuong tac (va chan no khi can)."""
        iren = self.plotter.iren.interactor
        self._obs = {ev: iren.AddObserver(ev, self._on_mouse, 10.0)
                     for ev in ('LeftButtonPressEvent', 'LeftButtonReleaseEvent', 'MiddleButtonPressEvent',
                                'MiddleButtonReleaseEvent', 'MouseMoveEvent',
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

    def toggle_fullscreen(self):
        """F11: toan man hinh that <-> cua so phong to (Esc giu cho DUNG, khong dung de thoat toan man hinh)."""
        if self.isFullScreen():
            self.showMaximized()
        else:
            self.showFullScreen()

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
        if ev == 'MiddleButtonPressEvent':
            idx = self._view_at(x, y)
            if idx is not None and self.mouse_mode == 1 and not self.cube.contains(x, y):
                self.drag = dict(kind='pan', idx=idx, x=x, y=y)
            self._consume(ev)
        elif ev == 'LeftButtonPressEvent':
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
            if idx is None or self.mouse_mode == 0:
                return
            if self.mouse_mode == 1:                           # xoay (3D) / dich (hinh chieu, hoac giu Shift)
                self.drag = dict(kind='pan' if idx or iren.GetShiftKey() else 'orbit', idx=idx, x=x, y=y)
                self._consume(ev)
                return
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
                elif self.drag['kind'] in ('orbit', 'pan'):
                    self._cam_drag(x, y)
                self._consume(ev)
                return
            self._hover(x, y)
        elif ev in ('LeftButtonReleaseEvent', 'MiddleButtonReleaseEvent'):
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

    def _clamp_focus(self, idx):
        """Giu tieu diem camera trong vung quanh robot (3D) / quanh goc (hinh chieu) de khong bi truot ra ngoai model."""
        cam = self.plotter.renderers[idx].GetActiveCamera()
        c, lim = (self.pivot, 1.0 * self.pivot_r) if idx == 0 else (self.pivot, 1.5 * self.reach)
        foc = np.array(cam.GetFocalPoint())
        off = foc - c
        n = np.linalg.norm(off)
        if n > lim:
            sh = off * (1.0 - lim / n)
            cam.SetFocalPoint(*(foc - sh))
            cam.SetPosition(*(np.array(cam.GetPosition()) - sh))

    def _cam_drag(self, x, y):
        """Keo chuot che do 'Xoay / zoom': khung 3D xoay quanh tieu diem (nam trong robot), hinh chieu / Shift: dich."""
        d = self.drag
        idx, dx, dy = d['idx'], x - d['x'], y - d['y']
        ren = self.plotter.renderers[idx]
        cam = ren.GetActiveCamera()
        if d['kind'] == 'orbit':
            pos0, up0 = np.array(cam.GetPosition()), cam.GetViewUp()
            cam.Azimuth(-dx * ORBIT_STEP)                           # quanh truc dung (view up = Z)
            cam.Elevation(-dy * ORBIT_STEP)
            v = np.array(cam.GetPosition()) - np.array(cam.GetFocalPoint())
            el = np.degrees(np.arcsin(v[2] / np.linalg.norm(v)))
            el0 = np.degrees(np.arcsin((pos0 - np.array(cam.GetFocalPoint()))[2] / np.linalg.norm(v)))
            out = el > 85 or el < -5                                # khong lat qua cuc, khong chui xuong duoi mat ban
            if out and not ((el > 85 and el < el0) or (el < -5 and el > el0)):
                cam.SetPosition(*pos0)
                cam.SetViewUp(*up0)
            elif not out:
                cam.SetViewUp(0, 0, 1)
            cam.OrthogonalizeViewUp()
        else:
            p0 = self._plane_hit(idx, d['x'], d['y'], cam.GetFocalPoint(), cam.GetDirectionOfProjection())
            p1 = self._plane_hit(idx, x, y, cam.GetFocalPoint(), cam.GetDirectionOfProjection())
            if p0 is not None and p1 is not None:
                sh = p0 - p1
                cam.SetFocalPoint(*(np.array(cam.GetFocalPoint()) + sh))
                cam.SetPosition(*(np.array(cam.GetPosition()) + sh))
                self._clamp_focus(idx)
        d['x'], d['y'] = x, y
        ren.ResetCameraClippingRange()
        self.plotter.render()

    def _zoom(self, idx, f, x=None, y=None):
        """Zoom he so f tai con tro. Hinh chieu (song song): doi co + giu diem duoi con tro. Khung 3D: camera tien lai
        gan diem duoi con tro roi dat tieu diem ve do sau cua tam robot (xoay van quanh robot, khong troi ra ngoai);
        khoang cach va tieu diem bi chan trong vung quanh robot."""
        ren = self.plotter.renderers[idx]
        cam = ren.GetActiveCamera()
        par = bool(cam.GetParallelProjection())
        foc = np.array(cam.GetFocalPoint())
        pos = np.array(cam.GetPosition())
        q = None
        if x is not None:
            q = self._plane_hit(idx, x, y, foc, cam.GetDirectionOfProjection())
        if par:
            sc = cam.GetParallelScale() / f
            if not 0.12 * self.reach <= sc <= 3.0 * self.reach:
                return
            if q is not None:
                k = 1.0 - 1.0 / f
                sh = (q - foc) * k
                cam.SetPosition(*(pos + sh))
                cam.SetFocalPoint(*(foc + sh))
            cam.SetParallelScale(sc)
            self._clamp_focus(idx)
        else:
            r = self.pivot_r
            dirn = np.array(cam.GetDirectionOfProjection())
            new_pos = pos + ((q - pos) * (1.0 - 1.0 / f) if q is not None else (foc - pos) * (1.0 - 1.0 / f))
            t = float((self.pivot - new_pos) @ dirn)                  # do sau cua tam robot doc truc nhin
            if not 0.5 * r <= t <= 9.0 * r:
                return
            new_foc = new_pos + dirn * t
            if f < 1.0:                                               # thu nho: keo tieu diem ve tam robot
                new_foc = new_foc + (self.pivot - new_foc) * 0.15
                new_pos = new_foc - dirn * t
            cam.SetPosition(*new_pos)
            cam.SetFocalPoint(*new_foc)
            self._clamp_focus(idx)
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
        """Click khoi lap phuong: nhin tu huong d (he CAD, tu tam ra camera) va dua robot ve giua khung 3D."""
        self._frame_3d(d)
        self.plotter.render()

    # ------------------------------------------------------------ bang dieu khien ----
    def _build_view_area(self):
        """Ben trai: dai trang thai (nguon goc, MC, bac an toan, spindle) + thanh cong cu hien thi + khung 3D."""
        w = QtWidgets.QWidget()
        vl = QtWidgets.QVBoxLayout(w)
        vl.setContentsMargins(0, 0, 0, 0)
        vl.setSpacing(0)
        try:
            t = robot_config.read_ini()['safety_tier']
            tier = f'Bậc {t.get("name", "?")} · override ≤ {t.get("override_max", "?")}'
        except Exception:                                            # noqa: BLE001
            tier = 'Bậc ?'
        self.strip = StatusStrip(tier)
        vl.addWidget(self.strip)
        saved = load_set('theme', (DEFAULT_THEME,))                  # chua chon lan nao -> bang 2 (xanh thep)
        ti = next((i for i, t in enumerate(THEMES) if t['key'] in saved), 0)
        vl.addWidget(build_toolbar(self, [t['name'] for t in THEMES], ti, MOUSE_MODES, self.view_vis))
        vl.addWidget(self.plotter.interactor, 1)
        return w

    def _build_panel(self):
        """Bang ben phai: 4 tab me (2026-12-22) MO PHONG (dong hoc / hien thi / QD75 gia lap / thay dao / khoan tu dong),
        XEM TRUOC, CALIBRATION (gui/calib_panel.py), VAN HANH (ket noi PLC that / JOG / spindle / lenh CLI).
        Keo thanh chia de thu nho: chu thu nho theo be rong, qua nho thi co thanh cuon ngang."""
        cfg = self.cfg
        tight = lambda lay: (lay.setContentsMargins(6, 4, 6, 4), lay.setSpacing(3))

        def page():
            w = QtWidgets.QWidget()
            w.setMinimumWidth(0)
            vl = QtWidgets.QVBoxLayout(w)
            vl.setContentsMargins(2, 4, 2, 2)
            vl.setSpacing(4)
            return w, vl

        def scrolled(w):
            sc = QtWidgets.QScrollArea()
            sc.setWidgetResizable(True)
            sc.setFrameShape(QtWidgets.QFrame.NoFrame)
            sc.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAsNeeded)    # qua nho: cuon ngang, khong cat mat o nhap
            sc.setMinimumWidth(0)
            sc.setWidget(w)
            return sc

        panel, v = page()
        g_fk = QtWidgets.QGroupBox('Động học thuận (FK)')
        g_fk.setToolTip('Góc khớp, 0 = home. Bỏ chọn ô ở tiêu đề để thu gọn nhóm này')
        grid = QtWidgets.QGridLayout(g_fk)
        tight(grid)
        q0 = np.zeros(N_JOINTS)
        self.fk_rows = [ValueRow(grid, i, f'q{i + 1}', np.degrees(cfg.q_min[i]), np.degrees(cfg.q_max[i]),
                                 q0[i], 0.5, 1, '°', self.update_from_fk) for i in range(N_JOINTS)]
        collapsible(g_fk, key='fk')
        v.addWidget(g_fk)

        g_ik = QtWidgets.QGroupBox('Động học nghịch (IK)')
        g_ik.setToolTip('Mũi dụng cụ, tọa độ thực. Bỏ chọn ô ở tiêu đề để thu gọn nhóm này')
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

        g_l = QtWidgets.QGroupBox('Giới hạn / workspace')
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
                              'Workspace: + ràng buộc sinh quỹ đạo (q2, q3, q4 tối đa; không vươn ra sau)',
                              'Workspace: mũi thẳng đứng (pitch −90°), giới hạn mềm + vùng cấm',
                              'Workspace: mũi thẳng đứng (pitch −90°), chưa giới hạn ([joint_limits])'])
        self.ws_box.setToolTip('Mặt bao các điểm mũi dụng cụ tới được (tính 1 lần ~1-3 s, sau đó chỉ bật / tắt).\n'
                               'Vùng cấm chỉ xét mũi dụng cụ: không vào đế, không xuống dưới mặt bàn\n'
                               '(trừ khi ra ngoài mép bàn).\n'
                               'Chế độ cuối: thêm [generation_limits] và [reach_limit] trong config.ini, tức vùng '
                               'mà quỹ đạo sinh ra được phép tới (nằm trong vùng giới hạn mềm).')
        self.ws_box.currentIndexChanged.connect(self.show_workspace)
        h.addWidget(self.cb_soft, 0, 0)
        h.addWidget(self.ws_box, 1, 0)
        collapsible(g_l, key='limits')
        v.addWidget(g_l)                                             # gioi han / workspace: nam trong Dong hoc (E8)

        g_i = QtWidgets.QGroupBox('Thông tin / nghiệm IK')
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

        # ---- 4 tab me (2026-12-22, ban cu: _backup/gui_cu_2026-12-22/): MO PHONG | XEM TRUOC | CALIBRATION | VAN HANH ----
        def sub_tabs():
            t = QtWidgets.QTabWidget()
            t.setDocumentMode(True)
            t.setMinimumWidth(0)
            t.setUsesScrollButtons(True)
            t.setElideMode(QtCore.Qt.ElideNone)
            t.setStyleSheet('QTabBar::tab { padding: 3px 6px; font-weight: normal; color: #44546a; }'
                            'QTabBar::tab:selected { color: #1f4e8c; border-bottom: 2px solid #2f6fd1; }')
            return t

        def wrapped(widget):
            w, vl = page()
            vl.addWidget(widget)
            vl.addStretch(1)
            return scrolled(w)

        def mother(banner, color, body, real_bar=False):
            """Tab me: dai mau (GIA LAP xanh / THAT do) + noi dung (tab con hoac 1 trang).
            real_bar: them dai RealBar (xem truoc tuy chon, override chung, doc PLC, xac nhan goc) duoi dai mau."""
            w = QtWidgets.QWidget()
            vl = QtWidgets.QVBoxLayout(w)
            vl.setContentsMargins(0, 0, 0, 0)
            vl.setSpacing(0)
            lb = QtWidgets.QLabel(banner)
            lb.setAlignment(QtCore.Qt.AlignCenter)
            lb.setStyleSheet(f'background: {color}; color: white; font-weight: bold; padding: 2px')
            vl.addWidget(lb)
            if real_bar:
                bar = RealBar(self)
                self.real_bars.append(bar)
                vl.addWidget(bar)
            vl.addWidget(body, 1)
            return w

        self.real_bars = []

        tabs = ScaleTabs(PANEL_W)
        tabs.setDocumentMode(True)
        tabs.setMinimumWidth(0)
        SIM, REAL = '#2e7d32', '#b00020'

        # 1. MO PHONG (khong PLC that)
        self.pulse = PulseSim(self)
        self.operate = Operate(self)                                 # mo phong chu trinh thay khoan Gx -> Gy
        self.cam_console = CameraConsole(self)                      # quy trinh khoan tu dong gia lap: 2 camera, nhat ky
        t_sim = sub_tabs()
        t_sim.addTab(scrolled(panel), 'Động học')
        self.drivep = DrivePanel(self, load_drive())                 # bang truyen dong J1..J4 + spindle (truoc la cua so roi)
        t_sim.addTab(self.drivep, 'Tính toán')
        t_sim.addTab(wrapped(self.pulse._build_sim()), 'QD75 giả lập')
        from gui.drill_panel import DrillPanel
        from gui.tool_change_panel import ToolChangePanel
        self.toolp_sim = ToolChangePanel(self, 'sim')                # cung class voi VAN HANH (E11), PLC gia
        self.drillp_sim = DrillPanel(self, 'sim')

        def stack(*ws):
            w, vl = page()
            for x in ws:
                vl.addWidget(x)
            vl.addStretch(1)
            return scrolled(w)
        t_sim.addTab(stack(self.operate.build(), self.toolp_sim.build()), 'Thay khoan')
        t_sim.addTab(stack(self.drillp_sim.build(), self.cam_console.build()), 'Khoan tự động')
        tabs.addTab(mother('GIẢ LẬP · không nối PLC', SIM, t_sim), 'MÔ PHỎNG')

        # 2. XEM TRUOC (quy dao sap chay + khung CHO CHAY THAT khi bat xem truoc)
        self.preview = Preview(self)
        self.preview.page_widget = mother('XEM TRƯỚC · quỹ đạo sắp chạy, chưa gửi PLC', SIM, wrapped(self.preview.build()))
        tabs.addTab(self.preview.page_widget, 'XEM TRƯỚC')

        # 3. CALIBRATION (calib.py qua stdin: chi PLC that, dan diem, log quy dao da chinh)
        from gui.calib_panel import CalibPanel
        self.calib = CalibPanel(self)
        tabs.addTab(mother('CALIBRATION · PLC thật (1 kết nối MC)', '#a45a00',
                           self.calib.build(sub_tabs, page, scrolled), real_bar=True), 'CALIBRATION')

        # 4. VAN HANH THUC TE (PLC that: doc xung / reset, jog, spindle)
        from gui.jog_panel import JogPanel
        from gui.spindle_test_panel import SpindleTestPanel
        self.pulse.jogp = JogPanel(self.pulse)
        self.pulse.spinp = SpindleTestPanel(self.pulse)
        t_real = sub_tabs()
        real_body = QtWidgets.QWidget()                              # dong trang thai PLC + tab con (tab "Ket noi PLC" da an 2026-12-28)
        rl = QtWidgets.QVBoxLayout(real_body)
        rl.setContentsMargins(0, 0, 0, 0)
        rl.setSpacing(0)
        rl.addWidget(self.pulse._build_real())
        rl.addWidget(t_real, 1)
        t_real.addTab(stack(self.pulse.jogp.build(), self.pulse.spinp.build()), 'JOG + Spindle')     # 2026-12-28: gop Spindle vao JOG
        self.toolp = ToolChangePanel(self)                           # chon mui + nap / nha / doi qua tool_cycle_run (that)
        t_real.addTab(wrapped(self.toolp.build()), 'Thay khoan')
        self.drillp = DrillPanel(self)                               # keo tha diem khoan tren anh camera 2 -> drill_run (that)
        t_real.addTab(scrolled(self.drillp.build()), 'Khoan')                  # cuon: khong ep be rong toi thieu len khung phai (thanh keo)
        from gui import proc_console
        esc = QtWidgets.QShortcut(QtGui.QKeySequence(QtCore.Qt.Key_Escape), self)
        esc.setContext(QtCore.Qt.ApplicationShortcut)
        esc.activated.connect(self.stop_all_real)
        self.strip.b_stop.clicked.connect(self.stop_all_real)
        f11 = QtWidgets.QShortcut(QtGui.QKeySequence(QtCore.Qt.Key_F11), self)   # F11: bat / tat toan man hinh that
        f11.setContext(QtCore.Qt.ApplicationShortcut)
        f11.activated.connect(self.toggle_fullscreen)
        tabs.addTab(mother('THỰC TẾ · PLC thật (1 kết nối MC)', REAL, real_body, real_bar=True), 'VẬN HÀNH')
        tabs.tabBar().setExpanding(True)
        tabs.setObjectName('mainTabs')                               # style chi cho thanh tab me, khong lan sang tab con
        tabs.setStyleSheet('QTabWidget#mainTabs > QTabBar::tab { padding: 5px 4px; font-weight: bold; color: #44546a; '
                           'background: #e6ebf3; border: 1px solid #c3cddd; border-bottom: none; }'
                           'QTabWidget#mainTabs > QTabBar::tab:selected { background: #ffffff; color: #1f4e8c; '
                           'border-top: 3px solid #2f6fd1; }'
                           'QTabWidget#mainTabs > QTabBar::tab:!selected:hover { background: #f1f4f9; }'
                           'QTabWidget#mainTabs::pane { border: 1px solid #c3cddd; top: -1px; }')
        for cb in tabs.findChildren(QtWidgets.QComboBox):            # combo khong ep bo cuc rong theo muc dai nhat
            cb.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon)
            cb.setMinimumContentsLength(5)
        self.tabs = tabs
        self.gate.bind_override([self.calib.sp_ov, self.toolp.sp_ov, self.drillp.sp_ov])   # E5: override chung
        tabs.currentChanged.connect(self._tab_changed)
        show_bit = lambda: self.strip.set_bit(held_text(self.gate.held), self.gate.held is not None)   # noqa: E731
        self.gate.changed.connect(show_bit)
        show_bit()
        self.strip.set_home(None)
        return tabs

    # ------------------------------------------------------------- chay THAT (GD2) ----
    def _tab_changed(self, i):
        jp = getattr(self.pulse, 'jogp', None)
        if (jp is not None and i not in (2, 3) and jp.chk_real.isChecked() and not jp._busy()
                and self.gate.pending is None):           # roi CALIBRATION / VAN HANH -> JOG that phai yes lai
            jp.chk_real.setChecked(False)
        self._home_vis()

    def _home_vis(self):
        """Den GOC (D325): o CALIBRATION / VAN HANH, khi nguon THAT, khi dang chay THAT."""
        tabs = getattr(self, 'tabs', None)
        i = tabs.currentIndex() if tabs is not None else -1
        self.strip.home.setVisible(i in (2, 3) or self.pose_kind == 'real' or self._real_n > 0)

    def open_retract(self):
        """F3: hop thoai rut an toan (khong chan cua so chinh: con phai duyet o tab XEM TRUOC)."""
        if getattr(self, 'retractd', None) is None:
            from gui.retract_panel import RetractDialog
            self.retractd = RetractDialog(self)
        self.retractd.show()
        self.retractd.raise_()

    def reset_button_home(self):
        """Nut RESET cung (giu 2 s): PLC da xoa loi -> TU rut thang roi ve HOME, khong hoi yes (giu nut 2 s = dong y)."""
        from gui import proc_console
        jp = getattr(self.pulse, 'jogp', None)
        if (proc_console.any_busy() or self.gate.pending is not None or (jp is not None and jp._busy())
                or QtWidgets.QApplication.activeModalWidget() is not None):
            self.status.showMessage('Nút RESET: đang có lệnh chạy / hộp thoại mở, bỏ qua yêu cầu về HOME.', 8000)
            return
        self.open_retract()
        self.retractd.auto_home()

    def set_real_running(self, on, title=''):
        """Tac vu THAT bat dau / ket thuc (tien trinh hoac JOG). E2 nut DUNG, E7 khoa MO PHONG, E12 vien do."""
        self._real_n = max(0, self._real_n + (1 if on else -1))
        run = self._real_n > 0
        self.strip.b_stop.setVisible(run)
        if getattr(self, 'tabs', None) is not None:
            self.tabs.setTabEnabled(0, not run)
            self.tabs.setTabToolTip(0, 'Đang chạy THẬT: MÔ PHỎNG khoá tới khi chạy xong.' if run else '')
        if run:
            if not self._blink.isActive():
                self._blink.start(500)
            if on:
                self.set_mc(f'Đang chạy: {title}')
        else:
            self._blink.stop()
            self._blink_on = False
            self.split.setStyleSheet(self._split_css)
            jp = getattr(self.pulse, 'jogp', None)
            self.set_mc('JOG thật (mở khi chạy lệnh)' if jp is not None and jp.chk_real.isChecked() else None)
        self.gate.changed.emit()                         # khoa / mo o "Mui dang gan"
        self._home_vis()

    def _blink_tick(self):
        self._blink_on = not self._blink_on
        c = '#d00000' if self._blink_on else '#ffb3b3'
        self.split.setStyleSheet(self._split_css + f'QSplitter#mainSplit {{ border: 4px solid {c}; }}')

    def stop_all_real(self):
        """Esc / nut DUNG tren khung 3D: huy cho yes, dung tien trinh, JOG, spindle. Khong thay nut dung khan that."""
        from gui import proc_console
        done = []
        if self.gate.pending is not None:
            self.gate.resolve(False)
            done.append('huỷ chờ yes')
        for r in proc_console.RUNNERS:
            if r.running():
                r.stop_now()
                done.append(r.title or 'tiến trình')
        jp = getattr(self.pulse, 'jogp', None)
        if jp is not None and jp.request_stop():
            done.append('JOG')
        sp_ = getattr(self.pulse, 'spinp', None)
        if sp_ is not None and sp_.active():
            sp_.stop_clicked()
            done.append('spindle')
        self.status.showMessage('DỪNG: ' + (', '.join(done) if done else 'không có gì đang chạy'), 8000)

    def log_real_run(self, title, code, lines):
        """E10: nhat ky chay THAT de doc (PC_Code/logs/real_runs.log, UTF-8)."""
        from pathlib import Path
        path = getattr(self, 'real_log_path', None) or Path(__file__).resolve().parents[1] / 'logs' / 'real_runs.log'
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            with open(path, 'a', encoding='utf-8', newline='\n') as f:
                f.write(f'=== {time.strftime("%Y-%m-%d %H:%M:%S")} · {title} · override {self.gate.override:g} · '
                        f'xem trước {"bật" if self.gate.preview_on else "tắt"} · mã thoát {code} '
                        f'({"xong" if code == 0 else "DỪNG / LỖI"})\n')
                for ln in lines:
                    f.write(f'    {ln}\n')
        except OSError as e:
            self.status.showMessage(f'Không ghi được nhật ký chạy thật: {e}', 8000)
        if code != 0:
            QtCore.QTimer.singleShot(500, self.btn_watch.arm)           # nut RESET cung dung duoc ngay, khong phai tich o nao

    # ------------------------------------------------------------- cap nhat ----
    def set_pose_source(self, kind, detail='', stream=False):
        """Nguon goc cua robot tren khung 3D: 'sim' MO PHONG, 'preview' XEM TRUOC, 'real' THAT (detail: theo doi PLC /
        dang chay UDP 5599 / JOG). stream=True: nguon that phat lien tuc -> qua 1 s khong co du lieu bao mat tin hieu.
        Nguon THAT: khoa thanh truot FK / IK, keo chuot IK / FK, Chay PTP thu."""
        prev = self.pose_kind
        self.pose_kind = kind
        self.strip.set_source(kind, detail, stream)
        self._home_vis()
        locked = SOURCES[kind][2]
        for r in self.fk_rows + self.ik_rows:
            r.slider.setEnabled(not locked)
            r.spin.setEnabled(not locked)
        model = self.mouse_box.model()
        for i in (2, 3):                                 # Keo mui khoan (IK), Keo goc khop (FK)
            model.item(i).setEnabled(not locked)
        if locked and self.mouse_box.currentIndex() in (2, 3):
            self.mouse_box.setCurrentIndex(1)
        if self.drivep:
            self.drivep.set_locked(locked)
            if prev != kind:
                self.drivep.set_spindle(None)            # so spindle cua nguon cu khong con dung

    def pose_tick(self):
        """Nguon THAT vua nhan duoc vi tri (doc PLC / goi UDP thanh cong)."""
        self.strip.tick()

    def set_mc(self, holder):
        """Ai dang giu ket noi MC toi PLC that (None = GUI khong giu). Chi hien thi."""
        self.strip.set_conn(holder)

    def set_ikviz(self, on):
        self.ikviz.set_enabled(on)
        self.plotter.render()
        self._show_info(*self.robot.fk(self.q))

    def _set_frame_vis(self, *_):
        """Khung 0..4 (de + khop J1..J4: mui ten + nhan x, y, z) theo 'He truc cac khop'; khung 5 (EEF) theo 'He truc EEF'.
        Truc the gioi tren mat ban (ax*) luon hien."""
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


    def set_joint(self, qj, keep_play=False):
        if not keep_play and self.drivep:
            self.drivep.stop_ptp()
        for r, v in zip(self.fk_rows, np.degrees(qj)):
            r.set(v)
        self.update_from_fk()

    def update_from_fk(self):
        qj = np.radians([r.value() for r in self.fk_rows])
        if self.soft and qj[2] + qj[3] < self.cfg.q34_min:          # day q4 len bien q3 + q4 >= q34_min
            qj[3] = min(self.cfg.q34_min - qj[2], self.cfg.soft_max[3])
            self.fk_rows[3].set(np.degrees(qj[3]))
        fl = self.cfg.q4_floor_at(qj[2]) if self.soft else -np.inf
        if np.isfinite(fl) and qj[3] < fl:                          # q3 am sau: day q4 len can duoi chong cham LINK2
            qj[3] = min(fl, self.cfg.soft_max[3])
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
        self.soft = on
        self._apply_ranges()
        self.update_from_fk()

    def show_workspace(self, mode):
        """0: an; 1: chua gioi han; 2: gioi han mem + vung cam; 3: nhu 2 + rang buoc sinh quy dao
        ([generation_limits], [reach_limit]); 4: nhu 2 nhung chi diem toi duoc voi pitch -90 (mui thang dung); 5: nhu 1 voi pitch -90. Moi che do tinh 1 lan roi chi bat / tat."""
        if mode and mode not in self.ws_actors:
            from robot import workspace
            self.status.showMessage('Dang tinh workspace ...')
            QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
            QtWidgets.QApplication.processEvents()
            t0 = time.perf_counter()
            try:
                mesh = workspace.build(self.cfg, mode in (2, 3, 4), [b for _, b in self.zones], floor=self.floor,
                                       generation=(mode == 3), pitch=(np.radians(-90.0) if mode >= 4 else None))
                mesh = mesh.decimate_pro(0.8, preserve_topology=True)      # ~50k tam giac: ve nhe
            finally:
                QtWidgets.QApplication.restoreOverrideCursor()
            pl = self.plotter
            pl.subplot(0)
            a = pl.add_mesh(mesh, color=('#6366f1', '#14b8a6', '#f43f5e', '#f59e0b', '#a855f7')[mode - 1], opacity=0.18, smooth_shading=True,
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

    def apply(self, q, target, src=None):
        """src: None = mo phong (neu dang hien XEM TRUOC thi tra nguon ve MO PHONG); 'preview' / 'real' = giu nguon."""
        if src is None and self.pose_kind == 'preview':
            self.set_pose_source('sim')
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
        if self.trail_rec:
            self.trail.append(p.copy())
            if len(self.trail) > 1:
                self.trail_mesh.copy_from(pv.lines_from_points(np.array(self.trail)))
                if len(self.trail) == 2:                 # vet vua co -> hien / cap nhat chu thich
                    self.paths.apply(render=False)
        if self.ikviz.on:
            self.ikviz.update(self.q)
        self.plotter.render()
        self._show_info(p, pitch)
        if self.drivep:
            self.drivep.feed(self.cfg.dh_to_joint(self.q), self.cfg.to_world(p))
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
        self.paths.apply(render=False)
        self.plotter.render()

    def start_trail(self):
        """Panel bat dau phat / theo doi: xoa vet cu, ghi vet moi. Hien hay an do nut chung (show_paths) quyet dinh."""
        self.trail_rec = True
        self._clear_trail()

    def set_show_paths(self, on):
        self.show_paths = bool(on)
        save_set('show_paths', set() if self.show_paths else {'off'})
        self.paths.apply()

    # ------------------------------------------------------------------- GPU ----
    gpu = 'GPU: ?'

    def _report_gpu(self):
        cap = self.plotter.ren_win.ReportCapabilities() or ''
        name = next((l.split(':', 1)[1].strip() for l in cap.splitlines() if 'renderer string' in l), '?')
        self.gpu = f'GPU: {name}'
        self.status.showMessage(self.gpu)

    def closeEvent(self, e):
        from gui import proc_console
        if proc_console.real_busy():
            r = QtWidgets.QMessageBox.question(
                self, 'Đang chạy THẬT', 'Đang chạy trên máy THẬT. Đóng GUI sẽ gửi THOÁT (dừng spindle + 4 trục tại chỗ, '
                'không về home). Vẫn đóng?')
            if r != QtWidgets.QMessageBox.Yes:
                e.ignore()
                return
        for p in (self.toolp, self.drillp, self.toolp_sim, self.drillp_sim):
            p.shutdown()
        if getattr(self, 'retractd', None) is not None:
            self.retractd.con.shutdown()
        self.preview.shutdown()
        self.operate.shutdown()
        self.cam_console.shutdown()
        self.pulse.shutdown()
        self.calib.shutdown()
        if self.drivep:
            self.drivep.stop_ptp()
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
