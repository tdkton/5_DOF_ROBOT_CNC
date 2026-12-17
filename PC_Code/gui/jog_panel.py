"""Khu "③ JOG TOA DO" trong tab PLC / THUC TE: +X -X +Y -Y +Z -Z (buoc 0,2..5 cm) theo duong thang + nut "Doc diem".

Mac dinh MO PHONG: robot tren man hinh di theo duong thang da kiem tra. Diem ngoai tam voi / gioi han mem / duoi z_min / vuot goc jog
-> BAO DONG DO, KHONG tao quy dao (khong the nap xuong PLC). Che do PLC THAT chi mo khi nguoi van hanh tich 'cho phep' VA go XAC NHAN moi lan,
override bi chan o muc [safety_tier]; khong dung chung ket noi voi "Theo doi PLC that" (PLC chi cho 1 ket noi MC).
Logic o robot/jog.py (da kiem: tools/test_jog.py). Cac buoc jog that chua thu tren thiet bi.
"""
import time

import numpy as np
from qtpy import QtCore, QtWidgets

from robot import jog, yaml_cfg
from robot.config import read_ini

from .widgets import collapsible

RED = 'background:#ffd7d7; color:#a00000; font-weight:bold; border:2px solid #c62828; padding:4px'
GREEN = 'background:#e4f5e8; color:#14632a; padding:3px'
GREY = 'color:#555; padding:3px'


class _RealJob(QtCore.QThread):
    done = QtCore.Signal(object, object)

    def __init__(self, fn, parent=None):
        super().__init__(parent)
        self.fn = fn

    def run(self):
        try:
            self.done.emit(self.fn(), None)
        except Exception as e:                                     # noqa: BLE001
            self.done.emit(None, e)


class JogPanel(QtCore.QObject):
    def __init__(self, pulse):
        super().__init__(pulse)
        self.p = pulse
        self.win = pulse.win
        self.anchor = None              # diem goc jog (mm): khoang cach toi da tinh tu day
        self.anim = None
        self.job = None
        self.q_sim = None               # goc khop che do mo phong (None: lay tu thanh truot FK)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.btns = {}

    # ------------------------------------------------------------------ giao dien ----
    def build(self):
        y = yaml_cfg.load().jog
        box = QtWidgets.QGroupBox('③ JOG TỌA ĐỘ + ĐỌC ĐIỂM')
        box.setStyleSheet('QGroupBox { border: 2px solid #2e8b57; border-radius: 4px; margin-top: 8px; font-weight: bold; '
                          'color: #1d6b40 } QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 3px }')
        g = QtWidgets.QGridLayout(box)
        g.setContentsMargins(6, 8, 6, 4)
        g.setSpacing(3)
        note = QtWidgets.QLabel('Mỗi lần bấm: mũi dao đi THẲNG theo trục thế giới một bước. Điểm ngoài tầm với / dưới z_min / vượt giới hạn '
                                'khớp bị CHẶN ngay ở PC, báo đỏ, không tạo quỹ đạo. Mặc định là MÔ PHỎNG.')
        note.setWordWrap(True)
        note.setStyleSheet('font-size: 11px; font-weight: normal')
        g.addWidget(note, 0, 0, 1, 4)
        g.addWidget(QtWidgets.QLabel('Bước:'), 1, 0)
        self.cb_step = QtWidgets.QComboBox()
        for s in y.steps_mm:
            self.cb_step.addItem(f'{s / 10:g} cm  ({s:g} mm)', float(s))
        k = self.cb_step.findData(float(y.default_step_mm))
        self.cb_step.setCurrentIndex(max(k, 0))
        g.addWidget(self.cb_step, 1, 1, 1, 3)
        pad = [('−Y', '-Y', 2, 1), ('+Y', '+Y', 4, 1), ('−X', '-X', 3, 0), ('+X', '+X', 3, 2), ('+Z', '+Z', 2, 3), ('−Z', '-Z', 4, 3)]
        grid = QtWidgets.QGridLayout()
        grid.setSpacing(2)
        for text, key, r, c in pad:
            b = QtWidgets.QPushButton(text)
            b.setMinimumHeight(30)
            b.setToolTip(f'Đi thẳng {text} một bước (theo ô "Bước").')
            b.clicked.connect(lambda _=False, kk=key: self.jog(kk))
            grid.addWidget(b, r, c)
            self.btns[key] = b
        g.addLayout(grid, 2, 0, 1, 4)
        self.b_read = QtWidgets.QPushButton('Đọc điểm')
        self.b_read.setToolTip('Đọc toạ độ mũi dao hiện tại (mm, hệ thế giới) để hiệu chuẩn / chọn điểm. Mô phỏng: từ thanh trượt FK. '
                               'PLC thật: từ Md.20 (D220..D227). Kết quả được thêm vào ô bên dưới và chép vào clipboard.')
        self.b_read.clicked.connect(self.read_point)
        self.b_anchor = QtWidgets.QPushButton('Đặt gốc jog = vị trí này')
        self.b_anchor.setToolTip(f'Giới hạn tổng độ lệch tính từ gốc: {y.max_total_offset_mm:g} mm (config.yaml jog.max_total_offset_mm).')
        self.b_anchor.clicked.connect(self.reset_anchor)
        g.addWidget(self.b_read, 3, 0, 1, 2)
        g.addWidget(self.b_anchor, 3, 2, 1, 2)
        self.chk_real = QtWidgets.QCheckBox('Gửi xuống PLC THẬT (nguy hiểm: robot chuyển động thật)')
        self.chk_real.setStyleSheet('color:#a00000; font-weight:normal')
        self.chk_real.setToolTip('Mặc định TẮT. Khi bật: mỗi bước jog hỏi gõ XAC NHAN, override bị chặn ở [safety_tier], '
                                 'cần D325 = 3 (đã xác nhận gốc). Không dùng cùng lúc với "Theo dõi PLC thật" (PLC chỉ cho 1 kết nối).')
        self.chk_real.toggled.connect(self._real_toggled)
        g.addWidget(self.chk_real, 4, 0, 1, 4)
        self.lbl = QtWidgets.QLabel('Chưa jog.')
        self.lbl.setWordWrap(True)
        self.lbl.setStyleSheet(GREY)
        g.addWidget(self.lbl, 5, 0, 1, 4)
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumHeight(90)
        self.log.setStyleSheet('font-family: Consolas, monospace; font-size: 11px')
        self.log.setPlaceholderText('Các điểm đã đọc hiện ở đây (x, y, z mm).')
        g.addWidget(self.log, 6, 0, 1, 4)
        self.box = box
        collapsible(box, key='jog')
        return box

    # ------------------------------------------------------------------ trang thai ----
    def _q_now(self):
        """Goc khop (rad) hien tai tren man hinh (mo phong)."""
        return np.radians([r.value() for r in self.win.fk_rows])

    def _alarm(self, text):
        self.lbl.setText('⛔ BỊ CHẶN: ' + text)
        self.lbl.setStyleSheet(RED)
        QtWidgets.QApplication.beep()
        self.win.status.showMessage('JOG bị chặn: ' + text, 8000)

    def _ok(self, text):
        self.lbl.setText(text)
        self.lbl.setStyleSheet(GREEN)

    def _planner(self):
        """Planner cung cua tab VAN HANH / PLC gia lap: override cua jog (config.yaml), bi chan o [safety_tier] khi that."""
        from robot import planner as pl
        from robot.kinematics import Robot
        y = yaml_cfg.load().jog
        ov = float(y.override)
        if self.chk_real.isChecked():
            tier = read_ini()['safety_tier'] if read_ini().has_section('safety_tier') else {}
            ov = min(ov, float(tier.get('override_max', 0.1)))
        return pl.Planner(self.win.cfg, Robot(self.win.cfg.params), override=ov)

    def _real_toggled(self, on):
        if on and self.p.live:
            self.chk_real.blockSignals(True)
            self.chk_real.setChecked(False)
            self.chk_real.blockSignals(False)
            self._alarm('"Theo dõi PLC thật" / "Nhận từ ptp_list" đang giữ kết nối MC: tắt nó trước (PLC chỉ cho 1 kết nối).')
            return
        sp_ = getattr(self.p, 'spinp', None)
        if on and sp_ is not None and sp_.real_active():
            self.chk_real.blockSignals(True)
            self.chk_real.setChecked(False)
            self.chk_real.blockSignals(False)
            self._alarm('đang chạy test spindle THẬT (giữ kết nối MC): bấm ■ DỪNG ở khung ④ trước.')
            return
        self.win.set_badge('JOG: PLC THẬT' if on else 'MÔ PHỎNG (không nối PLC)', '#c62828' if on else '#2f6fd1')

    def _busy(self):
        return self.anim is not None or (self.job is not None and self.job.isRunning())

    def _lock(self, on):
        for b in list(self.btns.values()) + [self.b_read, self.b_anchor, self.chk_real, self.cb_step]:
            b.setEnabled(not on)

    # ------------------------------------------------------------------ doc diem ----
    def _real_status(self):
        import sys
        from robot import qd75_verify as qv
        sys.path.insert(0, str(qv.PLC_DIR))
        import plc_job as pj
        from plc_comm import QPlc
        with QPlc() as plc:
            link = pj.Link(plc.plc, self.p.drive)
            st = link.status()
        return self.p.drive.to_rad(st['pos'])

    def read_point(self):
        if self._busy():
            return
        pl_ = self._planner()
        if self.chk_real.isChecked():
            if self.p.live:
                return self._alarm('đang giữ kết nối MC bởi chế độ theo dõi: tắt nó rồi đọc điểm.')
            self._lock(True)
            self.lbl.setText('Đang đọc xung từ PLC thật...')
            self.job = _RealJob(self._real_status, self)
            self.job.done.connect(lambda q, err, pl_=pl_: self._read_done(pl_, q, err))
            self.job.start()
            return
        self._show_point(pl_, self._q_now(), 'mô phỏng (thanh trượt FK)')

    def _read_done(self, pl_, q, err):
        self._lock(False)
        if err is not None:
            return self._alarm(f'không đọc được PLC: {err}')
        self._show_point(pl_, q, 'PLC thật (Md.20)')

    def _show_point(self, pl_, q, src):
        pt = jog.read_point(pl_, q)
        txt = jog.format_point(pt)
        self.log.appendPlainText(f'{time.strftime("%H:%M:%S")}  {txt}   [{src}]')
        QtWidgets.QApplication.clipboard().setText(f'{pt["p"][0]:.2f}, {pt["p"][1]:.2f}, {pt["p"][2]:.2f}')
        self._ok(f'Điểm hiện tại ({src}): {txt}  — đã chép "x, y, z" vào clipboard.')
        if self.anchor is None:
            self.anchor = pt['p']

    def reset_anchor(self):
        self.anchor = np.asarray(_tip(self._planner(), self._q_now()), float)
        self._ok(f'Gốc jog = ({self.anchor[0]:.1f}, {self.anchor[1]:.1f}, {self.anchor[2]:.1f}) mm.')

    # ------------------------------------------------------------------ jog ----
    def jog(self, key):
        if self._busy():
            return
        self.p.stop()
        self.p._stop_preview()
        pl_ = self._planner()
        step = float(self.cb_step.currentData())
        real = self.chk_real.isChecked()
        if real:
            return self._jog_real(pl_, key, step)
        q = self._q_now()
        if self.anchor is None:
            self.anchor = np.asarray(_tip(pl_, q), float)
        r = jog.plan_jog(pl_, q, key, step, anchor=self.anchor)
        if not r.ok:
            return self._alarm(r.reason)
        self._ok(f'{key} {step:g} mm: {r.move.T:.1f} s, lệch thẳng {r.move.info["straight"]:.2f} mm → '
                 f'({r.p1[0]:.1f}, {r.p1[1]:.1f}, {r.p1[2]:.1f}) (MÔ PHỎNG)')
        self._play(r.move.tr)

    def _jog_real(self, pl_, key, step):
        if self.p.live:
            return self._alarm('đang giữ kết nối MC bởi chế độ theo dõi: tắt "Theo dõi PLC thật" / "Nhận từ ptp_list" trước.')
        try:
            q = self._real_status()
        except Exception as e:                                       # noqa: BLE001
            return self._alarm(f'không đọc được PLC thật: {e}')
        if self.anchor is None:
            self.anchor = np.asarray(_tip(pl_, q), float)
        r = jog.plan_jog(pl_, q, key, step, anchor=self.anchor)
        if not r.ok:
            return self._alarm(r.reason)
        txt, ok = QtWidgets.QInputDialog.getText(
            self.win, 'XÁC NHẬN JOG THẬT',
            f'Robot THẬT sẽ đi {key} {step:g} mm (override {pl_.override:g}) tới ({r.p1[0]:.1f}, {r.p1[1]:.1f}, {r.p1[2]:.1f}) mm.\n'
            'Tay đặt cạnh nút dừng khẩn. Gõ XAC NHAN để chạy:')
        if not ok or txt.strip() != 'XAC NHAN':
            return self._ok('Đã huỷ (không gõ XAC NHAN).')
        self._lock(True)
        self.lbl.setText('Đang chạy robot THẬT...')
        self.lbl.setStyleSheet(RED)
        drive, move = self.p.drive, r.move

        def work():
            import sys
            from robot import qd75_verify as qv
            sys.path.insert(0, str(qv.PLC_DIR))
            import plc_job as pj
            from plc_comm import QPlc
            with QPlc() as plc:
                link = pj.Link(plc.plc, drive)
                q_now = drive.to_rad(link.status()['pos'])
                if np.abs(q_now - move.tr.q[0]).max() > np.radians(0.5):
                    raise RuntimeError('vị trí thật đã đổi so với lúc lập kế hoạch (> 0,5 độ): bấm lại')
                pj.run_moves(link, [move], q_now, confirm_home=False, log=lambda *a: None)      # D325 phải = 3, không tự xác nhận gốc
                return drive.to_rad(link.status()['pos'])
        self.job = _RealJob(work, self)
        self.job.done.connect(self._real_done)
        self.job.start()

    def _real_done(self, q, err):
        self._lock(False)
        if err is not None:
            return self._alarm(f'chạy thật lỗi / dừng: {err}')
        self._ok('Đã chạy xong (PLC thật). Bấm "Đọc điểm" để xem toạ độ.')
        self._show(q)

    # ------------------------------------------------------------------ hoat hinh mo phong ----
    def _play(self, tr):
        self._lock(True)
        self.anim = dict(tr=tr, t0=time.perf_counter())
        self.timer.start(16)

    def _tick(self):
        a = self.anim
        if a is None:
            self.timer.stop()
            return
        tr = a['tr']
        speed = float(self.p.cb_speed.currentData() or 1)
        tp = (time.perf_counter() - a['t0']) * speed
        j = min(int(np.searchsorted(tr.t, tp)), len(tr.t) - 1)
        self._show(tr.q[j])
        if j >= len(tr.t) - 1:
            self.timer.stop()
            self.anim = None
            self._lock(False)

    def _show(self, q):
        self.p._show(np.asarray(q, float))

    def shutdown(self):
        self.timer.stop()
        if self.job is not None:
            self.job.wait(60000)


def _tip(planner, q):
    return planner.tip(q)
