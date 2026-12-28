"""MO PHONG > Thay khoan: xem chu trinh thay mui Gx -> Gy (+ khoan thu) tren khung 3D, kem camera 1 gia lap. KHONG noi PLC.

GD3 (2026-12-25): cac buoc robot / spindle LAY NGUYEN tu dong co van hanh, khong lap rieng:
    khong khoan thu : tools/tool_cycle_run.build_plan (nhu VAN HANH > Thay khoan)
    co khoan thu    : tools/drill_run.build_job_plan  (nhu VAN HANH > Khoan)
Override = o Override chung cua VAN HANH (RealGate.override). Van de ma may that se tu choi hien o khung do.
Chi co o mo phong (ghi ro tren giao dien): diem dung CAMERA kiem mui (truoc / sau nha, truoc / sau nap). Neu sau buoc nang dau mui con
trong lo ga thi chen 2 doan "(chỉ mô phỏng)" len diem cho roi ve lai dung cho cu, nen cac doan van hanh khong doi.
Camera so trang thai mong doi voi trang thai quan sat (co the chen loi gia lap); sai -> DUNG, bao va de xuat. Day la anh ve, khong phai camera that.
Thoi gian = ke hoach cua planner; spindle chi la nhan hien thi. Khong kiem va cham mesh o day (nhu van hanh hien tai).
"""
import re
import sys
import time
from pathlib import Path

import numpy as np
import pyvista as pv
import trimesh
import vtk
from qtpy import QtCore, QtWidgets

from robot.config import N_SLOT
from robot import camera_check as cam, planner as pl, tool_rack, yaml_cfg
from robot import path_phase, tool_cycle as tcy, vision_log as vlog, vision_tool as vtool
from robot.kinematics import Robot

from .view_bar import PHASE_STYLE, PLAN_OPACITY, dwell_points, phase_mesh
from .widgets import collapsible

RE_CYCLE = re.compile(r'^G(\d)\.(nap|thao)\.(\d+)')      # nhan buoc cua robot/tool_cycle.py
VI = ((r'\.nap\.', ' nạp '), (r'\.thao\.', ' nhả '), (r'\.rut nang thang rut mui khoi lo \(dau mui', ' nâng thẳng rút mũi khỏi lỗ (đầu mũi'),
      ('so voi mieng', 'so với miệng'), ('PTP -> diem cho tren lo', 'PTP tới điểm chờ trên lỗ'), (r'\(cao ', '(cao '),
      ('xuong vi tri cho', 'xuống vị trí chờ'), ('tren mat ga', 'trên mặt gá'), ('duoi mat ga', 'dưới mặt gá'),
      ('can goc luc giac', 'căn góc lục giác'), ('bao dam spindle dung o boi so', 'spindle dừng ở bội số'), (r' do\)', '°)'),
      ('nha khoa lien dong cum ga', 'nhả khóa liên động gá'), ('khoa lien dong cum ga', 'khóa liên động gá'),
      ('ha xuong ep', 'hạ xuống ép'), ('cho lo xo on dinh', 'chờ lò xo ổn định'), (r'w cho$', 'w chờ'), ('PTP -> tren lo', 'PTP tới trên lỗ'), ('Ha xuong tiep can', 'Hạ xuống tiếp cận'),
      ('Cho tat rung', 'Chờ tắt rung'), ('An khoan toi', 'Tiến khoan tới'), ('Rut thoat phoi', 'Rút thoát phoi'),
      ('Ve lai day lo', 'Về lại đáy lỗ'), ('Rut len mat an toan', 'Rút lên mặt an toàn'),
      ('vong thuan', 'vòng thuận'),
      ('siet ren toi', 'siết ren tới'), ('% torque \\(cho phep', '% torque (cho phép'), ('vong nguoc', 'vòng ngược'), (r'\(siet ren\)', '(siết ren)'), (r'\(nha ren\)', '(nhả ren)'), ('nang len', 'nâng lên'),
      ('khoi dong spindle', 'khởi động spindle'), ('an khoan', 'tiến khoan'), ('mm/ph', 'mm/phút'), ('cho spindle dat toc do', 'chờ spindle đạt tốc độ'),
      ('dung spindle', 'dừng spindle'), (r'^V\. PTP ve home', 'PTP về home'), (r'\.home PTP ve home sau khi nap', ' PTP về home sau khi nạp'), (r'\.home PTP ve home truoc khi tra mui', ' PTP về home trước khi trả mũi'))


def vi(label):
    """Nhan buoc cua script (khong dau) -> tieng Viet co dau cho GUI."""
    for a, b in VI:
        label = re.sub(a, b, label)
    return label


def _engine():
    """(tool_cycle_run, drill_run): cung module voi tien trinh VAN HANH."""
    d = str(Path(__file__).resolve().parents[1] / 'tools')
    if d not in sys.path:
        sys.path.insert(0, d)
    import drill_run
    import tool_cycle_run
    return tool_cycle_run, drill_run


CLEAR_WARN = 50.0                    # mm, nguong canh bao khe ho robot - camera (nguoi dung dat 2026-11-29)
SPEEDS = [0.5, 1, 2, 5, 10]
COLORS = ['#ef4444', '#f59e0b', '#22c55e', '#3b82f6']        # G1..G4
SPIN_TXT = {0: ('Spindle: dừng', '#64748b'), -1: ('Spindle: quay NGƯỢC (nhả mũi khoan)', '#b91c1c'),
            1: ('Spindle: quay THUẬN (nạp mũi khoan)', '#15803d'),
            2: ('Spindle: KHOAN (tốc độ theo vật liệu + mũi, drill_materials.yaml)', '#7c3aed'),
            3: ('Spindle: CĂN GÓC lục giác (dừng ở bội số 360°)', '#0369a1')}      # chi hien thi trang thai, chua dieu khien quay that
DRILL_HOLES = [(100.0, 390.0), (-100.0, 390.0)]      # lo khoan thu, trong vung khoan cho ca 3 mui (drill.check_job)
DRILL_DEPTH = 8.0
TOOL_H, TOOL_R = 30.0, 4.0      # mm, hinh tru ve dao (chi de minh hoa)
TOOL_DZ = 5.0                   # tam hinh tru = mieng lo + 5 mm (day dao ~ 10 mm duoi mieng lo, dinh ~ cao cam)


class _Stop(Exception):
    """Camera bao sai tai mot diem dung: dung chu trinh (args[0] = dict thong tin diem kiem)."""


class Operate(QtCore.QObject):
    def __init__(self, win):
        super().__init__(win)
        self.win = win
        self.planner = pl.Planner(win.cfg, Robot(win.cfg.params), override=win.gate.override)
        self.D = None                      # du lieu mo phong (dict) sau khi lap
        self.play = None
        self.actors = []
        self.slot_actors = []
        self.held_actor = None
        self.state_key = None
        self._parts = None                 # diem be mat part robot (nap khi can, de do khe ho voi camera)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._tick)

    # ------------------------------------------------------------------ giao dien ----
    def build(self):
        box = QtWidgets.QGroupBox('CHU TRÌNH THAY KHOAN + CAMERA (xem trên 3D, không nối PLC)')
        box.setStyleSheet('QGroupBox { border: 2px solid #0f766e; border-radius: 4px; margin-top: 8px; font-weight: bold; '
                          'color: #0f766e } QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 3px }')
        g = QtWidgets.QGridLayout(box)
        g.setContentsMargins(6, 8, 6, 4)
        g.setSpacing(3)
        small = 'font-size: 11px; font-weight: normal'

        def lab(t):
            x = QtWidgets.QLabel(t)
            x.setStyleSheet(small)
            return x

        self.cb_old = QtWidgets.QComboBox()
        self.cb_old.addItem('Trống (chưa gắn mũi khoan)', -1)
        self.cb_new = QtWidgets.QComboBox()
        for k in range(N_SLOT):
            self.cb_old.addItem(f'G{k + 1}', k)
            self.cb_new.addItem(f'G{k + 1}', k)
        self.cb_old.setCurrentIndex(1)
        self.cb_new.setCurrentIndex(2)

        def spin(v, lo, hi, step=1.0, dec=1, suf=' mm'):
            s = QtWidgets.QDoubleSpinBox()
            s.setRange(lo, hi)
            s.setDecimals(dec)
            s.setSingleStep(step)
            s.setValue(v)
            s.setSuffix(suf)
            return s
        self.chk_change = QtWidgets.QCheckBox('Thay khoan (nhả mũi khoan cũ, nạp mũi khoan mới)')
        self.chk_change.setChecked(True)
        self.chk_change.toggled.connect(lambda on: self.cb_new.setEnabled(on))
        self.chk_cam = QtWidgets.QCheckBox('Camera kiểm tra mũi khoan tại mỗi điểm dừng (trước / sau nhả, trước / sau nạp)')
        self.chk_cam.setChecked(True)
        self.chk_vis = QtWidgets.QCheckBox('Nhận dạng ảnh: camera mô phỏng đo đường kính mũi (' + ' / '.join(f'{d:.1f}'.replace('.', ',') for d in vtool.load_diameters()) + ' mm) và lỗ có mũi khoan')
        self.chk_vis.setChecked(True)
        self.chk_vis.setToolTip('Vẽ ảnh camera 1 ở mỗi điểm dừng rồi đo bằng xử lý ảnh (robot/vision_tool.py) thay cho so sánh trạng thái giả. '
                                'Lưu ảnh + nhật ký vào PC_Code/logs/, hiện ở tab CAMERA. Ảnh là ảnh vẽ, thông số camera là giả định.')
        self.chk_dims = QtWidgets.QCheckBox('Hiển thị kích thước camera (cột, tia xuống bàn, tới gá)')
        self.chk_dims.setToolTip('Tùy chọn (mặc định tắt): chiều cao cột, tia thẳng từ tâm camera xuống mặt bàn, '
                                 'khoảng cách ngang từ tâm camera tới tâm gá khoan. Chỉ ở khung 3D.')
        self.chk_dims.setStyleSheet(small)
        self.chk_dims.toggled.connect(self.win.set_cam_dims)
        self.chk_fov = QtWidgets.QCheckBox('Hiển thị tầm nhìn camera (hình chóp + trục quang)')
        self.chk_fov.setToolTip('Tùy chọn (mặc định tắt): chóp tầm nhìn 60° x 45° (giả định, chưa đo FOV C260 thật) và trục quang. '
                                'Chỉ ở khung 3D.')
        self.chk_fov.setStyleSheet(small)
        self.chk_fov.toggled.connect(self.win.set_cam_fov)
        self.chk_wa = QtWidgets.QCheckBox('Hiển thị vùng làm việc khoan (gá hình bình hành + khối làm việc)')
        self.chk_wa.setToolTip('Đề xuất, đặt ở [work_area] trong config.ini (phía y dương, gá cao 100 mm). Chỉ để vẽ; '
                               'planner không đọc mục này.')
        self.chk_wa.setChecked(True)
        self.chk_wa.setStyleSheet(small)
        self.chk_wa.toggled.connect(self.win.set_work_area)
        self.cb_fault = QtWidgets.QComboBox()
        for code, txt in cam.FAULTS:
            self.cb_fault.addItem(txt, code)
        self.cb_fault.setToolTip('Chỉ để thử: chèn một lỗi giả để xem camera báo và đề xuất đổi quy trình. Chỉ có tác dụng khi bật camera '
                                 'và thay khoan; camera thật chưa nối.')
        self.sp_cdw = spin(cam.load_cfg().dwell, 0.0, 10.0, 0.5, 1, ' s')
        for x in (self.chk_change, self.chk_cam, self.chk_vis):
            x.setStyleSheet(small)
        self.chk_drill = QtWidgets.QCheckBox('Khoan thử 2 lỗ sau khi nạp (ván ép 15 mm, sâu 8 mm; như VẬN HÀNH › Khoan)')
        self.chk_drill.setChecked(True)
        self.chk_return = QtWidgets.QCheckBox('Trả mũi khoan về đúng lỗ sau khi khoan (nhả: căn góc → ép → xoay ngược → nâng)')
        self.chk_return.setChecked(True)
        self.cb_dia = QtWidgets.QComboBox()                              # chi hien thi: luon = mui cua "Dao can nap" ([drill_set] = drill_materials.yaml)
        for k, dia in enumerate(vtool.load_diameters()):
            self.cb_dia.addItem(f'G{k + 1}: {dia:g} mm', dia)
        self.cb_dia.setEnabled(False)
        self.cb_dia.setToolTip('Khoan thử dùng mũi đang gắn (mũi khoan vừa nạp): đường kính + chiều dài nhô ra theo drill_materials.yaml')
        self.cb_new.currentIndexChanged.connect(lambda _i: self.cb_dia.setCurrentIndex(max(self.cb_new.currentData(), 0)))
        self.cb_dia.setCurrentIndex(max(self.cb_new.currentData(), 0))
        for x in (self.chk_drill, self.chk_return):
            x.setStyleSheet(small)
        note = QtWidgets.QLabel('Các bước robot / spindle lấy nguyên từ script vận hành, thông số ở config.yaml. '
                                '<b>Chỉ có ở mô phỏng:</b> điểm dừng camera và các đoạn ghi "(chỉ mô phỏng)"; máy thật chưa nối camera 1.')
        note.setWordWrap(True)
        note.setStyleSheet('color: #666; font-size: 11px; font-weight: normal')
        self.b_plan = QtWidgets.QPushButton('Lập quỹ đạo')
        self.b_plan.clicked.connect(self.plan)
        self.lbl_warn = QtWidgets.QLabel()
        self.lbl_warn.setWordWrap(True)
        self.lbl_warn.setStyleSheet('font-size: 11px; font-weight: bold; color: #b91c1c; background: #fee2e2; '
                                    'border: 1px solid #fca5a5; border-radius: 3px; padding: 3px')
        self.lbl_warn.hide()

        r = 0
        for text, w in (('Mũi khoan đang gắn (mũi khoan đem kiểm nếu không thay)', self.cb_old), ('Mũi khoan cần nạp', self.cb_new),
                        ('Thời gian camera chụp mỗi điểm', self.sp_cdw), ('Giả lập lỗi (thử camera)', self.cb_fault),
                        ('Đường kính mũi khoan thử', self.cb_dia)):
            g.addWidget(lab(text), r, 0)
            g.addWidget(w, r, 1)
            r += 1
        g.addWidget(self.chk_change, r, 0, 1, 2)
        r += 1
        g.addWidget(self.chk_drill, r, 0, 1, 2)
        r += 1
        g.addWidget(self.chk_return, r, 0, 1, 2)
        r += 1
        g.addWidget(self.chk_cam, r, 0, 1, 2)
        r += 1
        g.addWidget(self.chk_vis, r, 0, 1, 2)
        r += 1
        g.addWidget(self.chk_wa, r, 0, 1, 2)
        r += 1
        g.addWidget(self.chk_fov, r, 0, 1, 2)
        r += 1
        g.addWidget(self.chk_dims, r, 0, 1, 2)
        r += 1
        g.addWidget(note, r, 0, 1, 2)
        r += 1
        g.addWidget(self.b_plan, r, 0, 1, 2)
        r += 1
        g.addWidget(self.lbl_warn, r, 0, 1, 2)
        r += 1

        # ---- vung mo phong ----
        sim = QtWidgets.QGroupBox('Thay Khoan Sim')
        sim.setStyleSheet('QGroupBox { border: 1px solid #5eead4; border-radius: 4px; margin-top: 8px; font-weight: bold; '
                          'color: #0f766e } QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 3px }')
        sg = QtWidgets.QGridLayout(sim)
        sg.setContentsMargins(6, 8, 6, 4)
        sg.setSpacing(3)
        self.lbl_slots = QtWidgets.QLabel('')
        self.lbl_slots.setTextFormat(QtCore.Qt.RichText)
        self.lbl_held = QtWidgets.QLabel('')
        self.lbl_held.setTextFormat(QtCore.Qt.RichText)
        self.lbl_spin = QtWidgets.QLabel()
        self.lbl_cam = QtWidgets.QLabel('Camera: chờ')
        self.lbl_step = QtWidgets.QLabel('Chưa lập quỹ đạo.')
        self.lbl_step.setWordWrap(True)
        self.lbl_t = QtWidgets.QLabel('')
        for x in (self.lbl_slots, self.lbl_held, self.lbl_step, self.lbl_t):
            x.setStyleSheet(small)
        self.b_play = QtWidgets.QPushButton('▶ Chạy mô phỏng')
        self.b_play.clicked.connect(self.toggle_play)
        self.cb_speed = QtWidgets.QComboBox()
        for s_ in SPEEDS:
            self.cb_speed.addItem(f'×{s_:g}', s_)
        self.cb_speed.setCurrentIndex(2)
        self.sl = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.sl.setEnabled(False)
        self.sl.valueChanged.connect(self._scrub)
        self.info = QtWidgets.QPlainTextEdit()
        self.info.setReadOnly(True)
        self.info.setMaximumHeight(260)
        self.info.setStyleSheet('font-size: 10px')
        sg.addWidget(self.lbl_slots, 0, 0, 1, 2)
        sg.addWidget(self.lbl_held, 1, 0, 1, 2)
        sg.addWidget(self.lbl_spin, 2, 0, 1, 2)
        sg.addWidget(self.lbl_cam, 3, 0, 1, 2)
        sg.addWidget(self.lbl_step, 4, 0, 1, 2)
        sg.addWidget(self.b_play, 5, 0)
        sg.addWidget(self.cb_speed, 5, 1)
        sg.addWidget(self.sl, 6, 0, 1, 2)
        sg.addWidget(self.lbl_t, 7, 0, 1, 2)
        sg.addWidget(self.info, 8, 0, 1, 2)
        g.addWidget(sim, r, 0, 1, 2)
        self.box = box
        collapsible(box, key='operate')
        self._slots_text(0, 0)
        self._spin_status(0)
        self._cam_status(False)
        return box

    # ------------------------------------------------------------------ lap quy dao ----
    def plan(self):
        self.stop()
        old, new = self.cb_old.currentData(), self.cb_new.currentData()
        change, camchk = self.chk_change.isChecked(), self.chk_cam.isChecked()
        if not change and not camchk:
            self._fail('Chọn ít nhất một việc: thay khoan và / hoặc kiểm tra mũi khoan bằng camera.')
            return
        if not change and old < 0:
            self._fail('Chỉ kiểm camera mà không thay khoan: cần chọn "Mũi khoan đang gắn" là G1..G3 (spindle trống thì không có gì để kiểm).')
            return
        if change and old == new:
            self._fail('Mũi khoan đang gắn và mũi khoan cần nạp trùng nhau: chọn hai ô khác nhau.')
            return
        try:
            D = self._build(old, new, change, camchk)
        except Exception as e:                                   # noqa: BLE001  (IK that bai ...)
            self._fail(f'Không lập được quỹ đạo: {e}')
            return
        self.D = D
        self.state_key = None
        self._draw(D)
        n = len(D['t'])
        self.sl.blockSignals(True)
        self.sl.setRange(0, n - 1)
        self.sl.setValue(0)
        self.sl.blockSignals(False)
        self.sl.setEnabled(True)
        self._show(0)
        self.info.setPlainText(D['text'])
        qd = np.degrees(D['q'])
        wide = bool(np.abs(qd).max() > 45.0)
        txt = ''
        if D['problems']:
            txt += 'Kế hoạch có vấn đề, MÁY THẬT SẼ TỪ CHỐI CHẠY: ' + '; '.join(D['problems']) + '. '
        txt += D.get('tip_warn', '') + D.get('cam_warn', '')
        if wide:
            txt += (f'Góc khớp tới {np.abs(qd).max():.1f}° > ±45°: nếu QD75 còn bậc B (±45°) thì máy thật sẽ chặn; '
                    'chỉ chạy được khi Pr.12 / Pr.13 / Pr.8 đã đổi sang bậc D (thiết bị được báo bậc D 2026-11-30, chưa kiểm).')
        self.lbl_warn.setText(txt)
        self.lbl_warn.setVisible(bool(txt))
        self.win.status.showMessage(f'Đã lập quỹ đạo vận hành: {D["T"]:.1f} s (xấp xỉ), {len(D["steps"])} bước', 6000)

    def _fail(self, msg):
        self.D = None
        self.sl.setEnabled(False)
        self._clear_actors()
        self.lbl_warn.setText(msg)
        self.lbl_warn.show()
        self.info.clear()

    def _part_points(self):
        if self._parts is None:
            self._parts = cam.robot_parts(self.planner.robot, self.win.cfg, 3000)
        return self._parts

    def _plan_steps(self, old, new, change):
        """-> (steps, problems, bit luc dau). Nguyen ke hoach cua script van hanh (khong them / bot buoc)."""
        P = self.planner
        yc = yaml_cfg.load()
        if not change:                                                    # chi thu camera: khong co lenh van hanh tuong ung
            return [], []
        tcr, drun = _engine()
        if self.chk_drill.isChecked():
            from robot.cam2 import drill as dr
            from robot.cam2.config import load_drill
            job = dr.Job(held=old + 1, keep_tool=not self.chk_return.isChecked(),
                         points=[dr.DrillPoint(new + 1, x, y, DRILL_DEPTH) for x, y in DRILL_HOLES])
            table = load_drill()
            _, pj_ = dr.check_job(job, table)
            steps, problems, _ = drun.build_job_plan(P, yc, job, table)
            return steps, list(pj_) + problems
        mode = 'swap' if old >= 0 else 'load'
        steps, problems, _ = tcr.build_plan(P, yc, mode, new + 1, old + 1 if old >= 0 else None)
        return steps, problems

    def _build(self, old, new, change, camchk):
        w = self.win
        cfg = w.cfg
        self.planner = P = pl.Planner(cfg, Robot(cfg.params), override=w.gate.override)
        rc = tool_rack.load_cfg()
        mouths = tool_rack.hole_mouths(rc)
        yc = yaml_cfg.load()
        ty = yc.tool_change
        top = float(ty.mouth_z_mm) if ty.mouth_z_mm is not None else float(mouths[0, 2])
        plan_steps, plan_problems = self._plan_steps(old, new, change)
        camc = cam.load_cfg()
        camc.dwell = self.sp_cdw.value()
        fault = self.cb_fault.currentData() if camchk else 'none'
        vis = bool(camchk and self.chk_vis.isChecked())
        tv = vtool.ToolVision(camc) if vis else None
        vlog_ = vlog.RunLog('operate') if vis else None
        if vis and getattr(self.win, 'cam_console', None) is not None:
            self.win.cam_console.attach_log(vlog_)
        fault_note = ''
        if fault != 'none' and (not change or (fault == 'release_fail' and old < 0)):
            fault_note = f'Lỗi giả lập "{self.cb_fault.currentText()}" không áp dụng cho việc đã chọn (bỏ qua). '
            fault = 'none'
        occ = set(range(N_SLOT)) - ({old} if old >= 0 else set())            # lo dang CO mui (THUC TE)
        if fault == 'new_empty':
            occ = occ - {new}                                           # thuc te: lo can nap khong co mui
        held = old
        e_held, e_occ = old, set(range(N_SLOT)) - ({old} if old >= 0 else set())    # trang thai MONG DOI (theo khai bao)
        q = np.zeros(4)
        cols = {k: [] for k in ('t', 'q', 'step', 'spin', 'held', 'occ')}
        steps, moves, checks = [], [], []
        t_off = 0.0
        spin_ref = 0                                                     # trang thai spindle hien thi khi robot dang chay (0 dung, 2 khoan)
        step_phase = []                                                  # giai doan cua tung buoc (to mau duong di, robot/path_phase)
        spin_rpm = {0: 0.0, 3: float(yc.spindle.align_rpm), 1: float(ty.rpm), -1: float(ty.rpm), 2: None}   # ma spindle -> v/ph (tab Tinh toan)
        tip_low = []                                                     # PTP di ngang khi dau mui con duoi mieng ga + TIP_MARGIN

        def push(tt, qq, spin, held_, occ_, step_i):
            n = len(tt)
            cols['t'].append(np.asarray(tt, float) - tt[0] + t_off)
            cols['q'].append(np.asarray(qq, float))
            cols['step'].append(np.full(n, step_i))
            cols['spin'].append(np.full(n, spin))
            cols['held'].append(np.full(n, held_))
            cols['occ'].append(np.full(n, sum(1 << k for k in occ_)))

        def add_move(m, name=None, phase=None):
            nonlocal q, t_off
            moves.append(m)
            steps.append((name or vi(m.name), spin_ref, m.T, False))
            step_phase.append(phase or path_phase.classify(m.name, m.kind))
            if held >= 0 and str(m.kind).startswith('PTP'):
                z = float(P.tip(m.tr.q[0])[2]) - vtool.tool_bit(held).protrusion_mm
                if z < top + 5.0:
                    tip_low.append(f'{vi(m.name)}: đầu mũi G{held + 1} cách miệng gá {z - top:+.0f} mm')
            push(m.tr.t, m.tr.q, spin_ref, held, occ, len(steps) - 1)
            t_off = cols['t'][-1][-1]
            q = m.tr.q[-1]

        def dwell(name, spin, dt, held_after=None, occ_after=None, camflag=False):
            """Robot dung yen dt giay; trang thai mui doi o CUOI thoi gian."""
            nonlocal t_off
            dt = max(float(dt), 0.0)
            steps.append((name, spin, dt, camflag))
            step_phase.append('dwell')
            n = max(int(dt / 0.02), 1) + 1
            push(np.linspace(0.0, dt, n), np.tile(q, (n, 1)), spin, held, occ, len(steps) - 1)
            if held_after is not None:
                cols['held'][-1][-1] = held_after
                cols['occ'][-1][-1] = sum(1 << k for k in occ_after)
            t_off = cols['t'][-1][-1]

        def checkpoint(stage, k):
            """Camera kiem NGAY tai diem dung: so trang thai mong doi voi quan sat; sai -> _Stop."""
            title = f'{cam.STAGES[stage]} G{k + 1}'
            here = np.asarray(P.tip(q), float)
            dwell(f'Camera kiểm tra: {title} (chỉ mô phỏng)', 0, camc.dwell, camflag=True)
            seen = (new + 1) % 4 if (fault == 'wrong_tool' and stage == 'post_load') else held
            seen_occ, vis_txt = occ, ''
            if vis:                                   # anh gia lap cua trang thai THAT -> do bang xu ly anh
                obs = tv.observe(here, mouths, seen, occ)
                seen, seen_occ, vis_txt = obs.seen_held, obs.seen_occ, obs.summary()
                vlog_.event('camera1_shot', image=vlog.annotate_tool(obs.image, tv.cam, here, obs, title, tv.diameters), stage=stage, k=k,
                            diameter_mm=obs.bit.diameter_mm, seen_held=seen, seen_occ=sorted(obs.seen_occ), summary=vis_txt)
            if seen == -2:
                bad = [('vision_unsure', f'đường kính đo {obs.bit.diameter_mm:.2f} mm không khớp rõ với mũi khoan nào (tin cậy {obs.confidence:.2f})')]
            else:
                bad = cam.compare_state(e_held, e_occ, seen, seen_occ, k)
            ok_view, ah, av = cam.tool_visibility(camc, here)
            chk = dict(stage=stage, k=k, title=title, step=len(steps) - 1, bad=bad, in_view=ok_view, off_h=ah, off_v=av, vision=vis_txt)
            checks.append(chk)
            if bad:
                chk['proposals'] = cam.propose(stage, [c for c, _ in bad], k, (set(e_occ) | occ) - {k}, 60.0 * ty.load_turns[k] / max(ty.rpm, 1.0))
                raise _Stop(chk)

        def check_after(stage, k):
            """Sau khi nang (z = mieng + lift_mm): con thap hon diem cho -> len diem cho de camera nhin, kiem, roi VE LAI dung cho cu."""
            q0, p0 = q.copy(), np.asarray(P.tip(q), float)
            z_cho = top + tcy.standby_height(k, ty)
            up = z_cho - p0[2] > 0.5
            if up:
                add_move(P.line(q, [p0[0], p0[1], z_cho], 'len'), f'G{k + 1} lên điểm chờ cho camera (chỉ mô phỏng)', 'tool')
            checkpoint(stage, k)
            if up:
                add_move(P.line(q, p0, 've'), f'G{k + 1} về lại sau camera (chỉ mô phỏng)', 'tool')
                cols['q'][-1][-1] = q0                               # noi khop voi buoc van hanh ke tiep

        stop = None
        nap_done = False                                                 # da kiem sau nap: cac chu trinh sau (tra mui) khong kiem nua
        try:
            for i, s in enumerate(plan_steps):
                mt = RE_CYCLE.match(s.label)
                k, load, n = (int(mt.group(1)) - 1, mt.group(2) == 'nap', int(mt.group(3))) if mt else (None, None, None)
                if s.kind == 'move':
                    add_move(s.move)
                    if camchk and not nap_done and n == 1:
                        checkpoint('pre_load' if load else 'pre_release', k)
                    if camchk and not nap_done and s.label.startswith(f'G{new + 1}.rut'):      # drill_run: da rut mui khoi lo, camera nhin duoc
                        checkpoint('post_load', new)
                        nap_done = True
                elif s.kind == 'wait':
                    dwell(vi(s.label), spin_ref, s.move.wait)
                elif s.kind == 'rack':
                    dwell(vi(s.label), 0, 0.0)
                    if camchk and not nap_done and not s.args['on']:
                        if not load:
                            check_after('post_release', k)
                        elif not plan_steps[i + 1].label.startswith(f'G{k + 1}.rut'):
                            check_after('post_load', k)
                            nap_done = True
                elif s.op == 'align':
                    dwell(vi(s.label), 3, min(60.0 / max(s.args['rpm'], 1.0), 3.0))
                elif s.op in ('turns', 'tighten'):
                    tn = s.args if s.op == 'turns' else dict(forward=True, revs=ty.load_turns[k], rpm=s.args['rpm'])
                    ha, oa = held, occ
                    if load and fault != 'load_fail' and k in occ:
                        ha, oa = k, occ - {k}
                    elif not load and not (fault == 'release_fail' and k == old):
                        ha, oa = -1, occ | {k}
                    dwell(vi(s.label), 1 if tn['forward'] else -1, tn['revs'] * 60.0 / max(tn['rpm'], 1.0), ha, oa)
                    held, occ = ha, oa
                    e_held, e_occ = (k, e_occ - {k}) if load else (-1, e_occ | {k})
                elif s.op == 'run':
                    spin_rpm[2] = float(s.args['rpm'])
                    spin_ref = 2
                    dwell(vi(s.label), 2, 0.0)
                else:                                                    # stop
                    spin_ref = 0
                    dwell(vi(s.label), 0, max(yc.spindle.decel_ms / 1000.0, 0.3))
            if not change:                                               # chi thu camera voi mui dang gan
                cho = [mouths[old, 0], mouths[old, 1], top + tcy.standby_height(old, ty)]
                add_move(P.ptp(q, cho, 'cho'), f'Home → chờ G{old + 1} (chỉ mô phỏng)', 'ptp')
                checkpoint('single', old)
                add_move(P.ptp_q(q, np.zeros(4), 'V. PTP ve home', vibration=False), phase='home')
        except _Stop as s_:
            stop = s_.args[0]

        tip_warn = ''
        if tip_low:
            tip_warn = ('CHÚ Ý (vận hành thật cũng đi như vậy): di chuyển ngang khi mũi CÒN TRONG LỖ GÁ tại ' + '; '.join(tip_low) + '. ')
        cam_warn = fault_note
        cam_txt = []
        if camchk:
            parts = self._part_points()
            worst = (np.inf, '', 0.0, '')
            for m in moves:
                c, who, tt = cam.move_clearance(P.robot, cfg, camc, parts, m.tr)
                if c < worst[0]:
                    worst = (c, who, tt, m.name)
            cp_ = cam.cam_pos(camc)
            cam_txt = [f'Camera: tâm {np.round(cp_, 0)} mm, nghiêng {camc.pitch_deg:g}° xuống, hướng {np.degrees(cam.yaw_rad(camc)):.0f}° '
                       f'(FOV giả định {camc.fov_h_deg:g}° x {camc.fov_v_deg:g}°, chưa có thông số C260)',
                       f'Khe hở robot–camera nhỏ nhất trên cả chu trình ≈ {worst[0]:.1f} mm ({worst[1]}, {worst[3]}, t = {worst[2]:.1f} s)']
            if worst[0] < CLEAR_WARN:
                cam_warn += f'Khe hở robot–camera chỉ {worst[0]:.1f} mm (< {CLEAR_WARN:g} mm): sát camera. '
            for c in checks:
                cam_txt.append(f'  Điểm dừng {c["title"]}: ' + ('khớp' if not c['bad'] else 'SAI – ' + '; '.join(t for _, t in c['bad']))
                               + (f' · ảnh: {c["vision"]}' if c.get('vision') else '')
                               + f' · trong tầm nhìn: {"có" if c["in_view"] else "KHÔNG"} (lệch ngang {c["off_h"]:.0f}°, đứng {c["off_v"]:.0f}°)')
            out_ = [c['title'] for c in checks if not c['in_view']]
            if out_:
                cam_warn += ('Mũi khoan nằm NGOÀI tầm nhìn giả định tại: ' + '; '.join(out_)
                             + ' (FOV là giả định; cần đo / chỉnh góc camera hoặc điểm dừng trước khi tin kết quả). ')
            if stop:
                cam_warn = (f'CAMERA BÁO SAI tại "{stop["title"]}": ' + '; '.join(t for _, t in stop['bad'])
                            + '. Mô phỏng DỪNG tại đây. Đề xuất: ' + ' | '.join(f'{i + 1}) {x}' for i, x in enumerate(stop['proposals'])) + ' ' + cam_warn)
                cam_txt += ['', 'CAMERA BÁO SAI – DỪNG QUY TRÌNH. Đề xuất thay đổi quy trình:'] + [f'  {i + 1}) {x}' for i, x in enumerate(stop['proposals'])]

        t = np.concatenate(cols['t'])
        qa = np.vstack(cols['q'])
        D = dict(t=t, q=qa, step=np.concatenate(cols['step']), spin=np.concatenate(cols['spin']),
                 held=np.concatenate(cols['held']), occ=np.concatenate(cols['occ']), steps=steps, T=float(t[-1]),
                 mouths=mouths, problems=plan_problems, plan_steps=plan_steps, tip_warn=tip_warn,
                 cam_warn=cam_warn, fault=stop, checks=checks, spin_rpm=spin_rpm, step_phase=step_phase)
        D['tip'] = P.tip_path(qa[::5])
        what = ' + '.join(x for x, on in (('thay khoan', change), ('camera kiểm tra từng điểm dừng', camchk)) if on)
        src = '' if not change else (' · kế hoạch: drill_run' if self.chk_drill.isChecked() else ' · kế hoạch: tool_cycle_run')
        lines = [f'Việc: {what}{src} · override {P.override:g} (ô chung ở VẬN HÀNH)',
                 f'Mũi khoan đang gắn: {"trống" if old < 0 else f"G{old + 1}"}' + (f' → nạp: G{new + 1}' if change else '')
                 + f' · tổng ~{D["T"]:.1f} s' + (f' · lỗi giả lập: {self.cb_fault.currentText()}' if fault != 'none' else '')
                 + (' · DỪNG do camera báo sai' if stop else ''), *cam_txt, '']
        tt = 0.0
        for i, (nm, sp, T, _) in enumerate(steps):
            lines.append(f'{i + 1:2d}. {nm:44s} {T:6.2f} s  (t = {tt:6.1f})')
            tt += T
        D['text'] = '\n'.join(lines)
        return D

    # ------------------------------------------------------------------ 3D ----
    def _clear_actors(self):
        pl_ = self.win.plotter
        self.win.paths.unregister('operate')
        for name in ['op_path', 'op_dwell', 'op_held'] + [f'op_slot{k}' for k in range(N_SLOT)]:
            try:
                pl_.remove_actor(name, render=False)
            except Exception:                                  # noqa: BLE001
                pass
        self.actors, self.slot_actors, self.held_actor = [], [], None

    def _draw(self, D):
        self._clear_actors()
        w = self.win
        pl_ = w.plotter
        pl_.subplot(0)
        tip = w.cfg.from_world(D['tip'])
        sp = D.get('step_phase') or []
        ph = [sp[s] if s < len(sp) else 'line' for s in D['step'][::5]][:len(tip)]   # cung buoc lay mau voi D['tip']
        paths = [('op_path', phase_mesh(tip, ph), dict(scalars='rgb', rgb=True, preference='cell', line_width=4,
                                                       opacity=PLAN_OPACITY)),
                 ('op_dwell', dwell_points(tip, ph), dict(color=PHASE_STYLE['dwell'][1], point_size=11,
                                                          render_points_as_spheres=True))]
        for name, mesh, kw in paths:
            if mesh is None:
                continue
            a = pl_.add_mesh(mesh, name=name, pickable=False, reset_camera=False, **kw)
            self.actors.append(a)
            for idx in (1, 2, 3):
                pl_.subplot(idx)
                pl_.add_actor(a, reset_camera=False)
            pl_.subplot(0)
        w.paths.register('operate', self.actors, set(ph))
        for k in range(N_SLOT):                                # dao nam trong tung lo
            c = w.cfg.from_world(D['mouths'][k] + np.array([0.0, 0.0, TOOL_DZ]))
            cyl = pv.Cylinder(center=c, direction=(0, 0, 1), radius=TOOL_R, height=TOOL_H)
            self.slot_actors.append(pl_.add_mesh(cyl, name=f'op_slot{k}', color=COLORS[k], pickable=False, reset_camera=False))
        cyl = pv.Cylinder(center=(0, 0, 0), direction=(0, 0, 1), radius=TOOL_R, height=TOOL_H)
        self.held_actor = pl_.add_mesh(cyl, name='op_held', color=COLORS[0], pickable=False, reset_camera=False)
        self.held_actor.SetVisibility(False)
        pl_.render()

    def _apply_state(self, held, occ):
        key = (held, occ)
        if key == self.state_key:
            return
        self.state_key = key
        for k, a in enumerate(self.slot_actors):
            a.SetVisibility(bool(occ >> k & 1))
        if self.held_actor is not None:
            self.held_actor.SetVisibility(held >= 0)
            if held >= 0:
                self.held_actor.GetProperty().SetColor(*pv.Color(COLORS[held]).float_rgb)
        self._slots_text(held, occ)

    def _slots_text(self, held, occ):
        s = '&nbsp;'.join(f'<span style="color:{COLORS[k]}">{"●" if occ >> k & 1 else "○"}</span> G{k + 1}' for k in range(N_SLOT))
        self.lbl_slots.setText('Lỗ trên gá (● có mũi khoan, ○ trống): ' + s)
        h = f'<span style="color:{COLORS[held]}">●</span> G{held + 1}' if held >= 0 else 'trống'
        self.lbl_held.setText(f'Mũi khoan trên spindle: {h}')

    # ------------------------------------------------------------------ phat ----
    def _show(self, j):
        w, D = self.win, self.D
        q = D['q'][j]
        for rw, v in zip(w.fk_rows, np.degrees(q)):
            rw.set(v)
        w.apply(w.cfg.joint_to_dh(q), target=None)
        held, occ, sp = int(D['held'][j]), int(D['occ'][j]), int(D['spin'][j])
        if self.held_actor is not None and held >= 0:
            d = cam.tool_dir(self.planner.robot, w.cfg, q)                 # huong truc dung cu (CAD): xuong, hoac ngang khi chup
            M = trimesh.geometry.align_vectors([0.0, 0.0, 1.0], d)
            M[:3, 3] = w.cfg.from_world(self.planner.tip(q)) + d * (TOOL_H / 2)
            vm = vtk.vtkMatrix4x4()
            for r_ in range(4):
                for c_ in range(4):
                    vm.SetElement(r_, c_, float(M[r_, c_]))
            self.held_actor.SetUserMatrix(vm)
        self._apply_state(held, occ)
        self._spin_status(sp)
        dp = getattr(w, 'drivep', None)
        if dp is not None:
            dp.set_spindle(D.get('spin_rpm', {}).get(sp), forward=sp != -1, src='Thay khoan (mô phỏng)')
        stp = D['steps'][int(D['step'][j])]
        j_step = int(D['step'][j])
        self._cam_status(bool(stp[3]), stp[0].startswith('Camera kiểm tra'),
                         fault=bool(D.get('fault')) and j_step == len(D['steps']) - 1 and bool(stp[3]))
        nm = D['steps'][int(D['step'][j])][0]
        self.lbl_step.setText(f'Bước {int(D["step"][j]) + 1}/{len(D["steps"])}: {nm}')
        self.lbl_t.setText(f't = {D["t"][j]:.2f} / {D["T"]:.2f} s (xấp xỉ)')
        w.plotter.render()

    def _spin_status(self, sp):
        """Dong trang thai spindle trong vung Thay Khoan Sim. Chi la nhan hien thi, CHUA dieu khien quay that."""
        txt, col = SPIN_TXT[sp]
        self.lbl_spin.setText(txt)
        self.lbl_spin.setStyleSheet(f'font-size: 13px; font-weight: bold; color: white; background: {col}; '
                                    'border-radius: 3px; padding: 3px')

    def _cam_status(self, active, shooting=False, fault=False):
        """Dong trang thai camera: chi la nhan hien thi (camera that chua noi)."""
        if fault:
            txt, col = 'Camera: BÁO SAI – DỪNG QUY TRÌNH (xem đề xuất bên dưới)', '#b91c1c'
        elif shooting:
            txt, col = 'Camera: ĐANG KIỂM TRA mũi khoan', '#7e22ce'
        else:
            txt, col = 'Camera: chờ', '#64748b'
        self.lbl_cam.setText(txt)
        self.lbl_cam.setStyleSheet(f'font-size: 12px; font-weight: bold; color: white; background: {col}; '
                                   'border-radius: 3px; padding: 2px 3px')

    def _release_others(self):
        pv_ = getattr(self.win, 'preview', None)
        if pv_ is not None:
            pv_.stop()
            pv_._release_others()

    def toggle_play(self):
        if self.play:
            self.stop()
            return
        if self.D is None:
            self.plan()
            if self.D is None:
                return
        self._release_others()
        t = self.D['t']
        j0 = self.sl.value() if self.sl.value() < len(t) - 1 else 0
        self.win.start_trail()
        self.play = dict(t0=time.perf_counter(), ts=t[j0])
        self.b_play.setText('■ Dừng')
        self.timer.start(33)

    def _tick(self):
        if not self.play or self.D is None:
            return
        t = self.D['t']
        tp = self.play['ts'] + (time.perf_counter() - self.play['t0']) * self.cb_speed.currentData()
        j = min(int(np.searchsorted(t, tp)), len(t) - 1)
        self.sl.blockSignals(True)
        self.sl.setValue(j)
        self.sl.blockSignals(False)
        self._show(j)
        if j >= len(t) - 1:
            self.stop()

    def _scrub(self, j):
        if self.D is None or self.play:
            return
        self._release_others()
        self._show(int(j))

    def stop(self):
        self.timer.stop()
        self.play = None
        if hasattr(self, 'b_play'):
            self.b_play.setText('▶ Chạy mô phỏng')

    def shutdown(self):
        self.stop()
