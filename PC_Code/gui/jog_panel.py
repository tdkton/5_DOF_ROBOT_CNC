"""Khu "JOG TOA DO" trong tab PLC / THUC TE: +X -X +Y -Y +Z -Z (buoc 0,2..5 cm) theo duong thang + nut "Doc diem".

Mac dinh MO PHONG: robot tren man hinh di theo duong thang da kiem tra. Diem ngoai tam voi / gioi han mem / duoi z_min / vuot goc jog
-> BAO DONG DO, KHONG tao quy dao (khong the nap xuong PLC). Che do PLC THAT: bam yes 1 lan khi bat o "PLC THAT" (GD2 2026-12-24),
sau do moi buoc jog gui thang; roi tab VAN HANH / tat o thi phai yes lai. "Di toi" / "Ve HOME" di qua cong chay that
(gui/real_gate.py: xem truoc neu bat). Override bi chan o muc [safety_tier]; khong dung chung ket noi voi "Theo doi PLC that".
Logic o robot/jog.py (da kiem: tools/test_jog.py). Cac buoc jog that chua thu tren thiet bi.
"""
import time

import numpy as np
from qtpy import QtCore, QtWidgets

from robot import jog, yaml_cfg
from robot.config import read_ini

from .widgets import collapsible
from .yes_dialog import TICK_ESTOP, YesDialog

RED = 'background:#ffd7d7; color:#a00000; font-weight:bold; border:2px solid #c62828; padding:4px'
GREEN = 'background:#e4f5e8; color:#14632a; padding:3px'
GREY = 'color:#555; padding:3px'
NEAR_PLATE_MM = 20.0            # dau dung cu cach mat ga < muc nay -> hoi canh bao truoc khi chay
PLATE_MARGIN_MM = 30.0          # "Dua robot toi": vung ga phoi = mat ban Ga_phoi1 (400 x 200) noi rong them muc nay + ban khuyen [work_area]
RACK_MARGIN_MM = 50.0           # vung ga dao = hop ga (42 x 203) noi rong them muc nay; san z = mieng lo (config.yaml mouth_z_mm)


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
        self._stop_req = False          # Esc / nut DUNG: job THAT gui STOP o lan doc trang thai ke tiep
        self._run_title = ''
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.btns = {}

    # ------------------------------------------------------------------ giao dien ----
    def build(self):
        y = yaml_cfg.load().jog
        box = QtWidgets.QGroupBox('JOG TỌA ĐỘ + ĐỌC ĐIỂM')
        box.setStyleSheet('QGroupBox { border: 2px solid #2e8b57; border-radius: 4px; margin-top: 8px; font-weight: bold; '
                          'color: #1d6b40 } QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 3px }')
        g = QtWidgets.QGridLayout(box)
        g.setContentsMargins(6, 8, 6, 4)
        g.setSpacing(3)
        note = QtWidgets.QLabel('Mỗi lần bấm: mũi khoan đi THẲNG theo trục thế giới một bước. Điểm ngoài tầm với / dưới z_min / vượt giới hạn '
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
        self.b_read.setToolTip('Đọc toạ độ mũi khoan hiện tại (mm, hệ thế giới) để hiệu chuẩn / chọn điểm. Mô phỏng: từ thanh trượt FK. '
                               'PLC thật: từ Md.20 (D220..D227). Kết quả được thêm vào ô bên dưới và chép vào clipboard.')
        self.b_read.clicked.connect(self.read_point)
        self.b_anchor = QtWidgets.QPushButton('Đặt gốc jog = vị trí này')
        self.b_anchor.setToolTip(f'Giới hạn tổng độ lệch tính từ gốc: {y.max_total_offset_mm:g} mm (config.yaml jog.max_total_offset_mm).')
        self.b_anchor.clicked.connect(self.reset_anchor)
        g.addWidget(self.b_read, 3, 0, 1, 2)
        g.addWidget(self.b_anchor, 3, 2, 1, 2)
        self.chk_real = QtWidgets.QCheckBox('Gửi xuống PLC THẬT (nguy hiểm: robot chuyển động thật)')
        self.chk_real.setStyleSheet('color:#a00000; font-weight:normal')
        self.chk_real.setToolTip('Mặc định TẮT. Bật: hỏi tick + yes MỘT lần, sau đó mỗi bước jog gửi thẳng xuống PLC. '
                                 'Rời tab VẬN HÀNH hoặc tắt ô thì phải yes lại. Override bị chặn ở [safety_tier], cần D325 = 3 '
                                 '(đã xác nhận gốc). Bật thì GUI tạm ngừng nghe nút RESET (PLC chỉ cho 1 kết nối).')
        self.chk_real.toggled.connect(self._real_toggled)
        g.addWidget(self.chk_real, 4, 0, 1, 3)
        self.b_home = QtWidgets.QPushButton('Xác nhận gốc')               # an: nut chung o dai dau tab (RealBar)
        self.b_home.setVisible(False)
        self.b_home.clicked.connect(lambda: self.confirm_home_real())
        self.lbl = QtWidgets.QLabel('Chưa jog.')
        self.lbl.setWordWrap(True)
        self.lbl.setStyleSheet(GREY)
        self.b_gohome = QtWidgets.QPushButton('Về HOME')
        self.b_gohome.setStyleSheet('font-weight:bold')
        self.b_gohome.setToolTip('Nâng thẳng lên (nếu mũi khoan thấp hơn z nâng) rồi PTP về HOME (mọi khớp = 0). '
                                 'Theo ô "Gửi xuống PLC THẬT": tắt = mô phỏng, bật = robot thật (qua cổng chạy thật, cần D325 = 3). '
                                 'Không kiểm va chạm cột camera.')
        self.b_gohome.clicked.connect(lambda: self.goto_home())
        g.addWidget(self._goto_box(), 6, 0, 1, 4)
        g.addWidget(self.b_gohome, 7, 0, 1, 4)
        g.addWidget(self.lbl, 5, 0, 1, 4)
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumHeight(90)
        self.log.setStyleSheet('font-family: Consolas, monospace; font-size: 11px')
        self.log.setPlaceholderText('Các điểm đã đọc hiện ở đây (x, y, z mm).')
        g.addWidget(self.log, 8, 0, 1, 4)
        self.box = box
        collapsible(box, key='jog')
        return box

    def _goto_box(self):
        """Dua dau dung cu (mui khoan / dau chot) toi X, Y, Z: chi trong vung lam viec, Z khong thap hon mat ga."""
        from robot import work_area as wa
        wc = wa.load_cfg()
        if wc.shape == 'annulus':
            xl, xr = wa.x_range(wc)
            cx = 0.0 if not (np.isfinite(xl) and np.isfinite(xr)) else (xl + xr) / 2
            cy = (wc.reach_rmin + wc.reach_rmax) / 2
        else:
            cx, cy = wc.cx, wc.cy
        pz = plate_z_now()
        box = QtWidgets.QGroupBox('Đưa robot tới X, Y, Z (đầu dụng cụ)')
        box.setStyleSheet('QGroupBox { font-weight: normal; color: #333 }')
        gg = QtWidgets.QGridLayout(box)
        gg.setContentsMargins(4, 4, 4, 4)
        gg.setSpacing(2)

        def dsp(lo, hi, v, tip):
            s_ = QtWidgets.QDoubleSpinBox()
            s_.setRange(lo, hi)
            s_.setDecimals(1)
            s_.setSingleStep(1.0)
            s_.setValue(v)
            s_.setSuffix(' mm')
            s_.setToolTip(tip)
            return s_
        self.sp_tx = dsp(-700, 700, round(cx, 1), 'X đầu dụng cụ (hệ robot). Phải nằm trong vùng làm việc (đường viền xanh).')
        self.sp_ty = dsp(-700, 900, round(cy, 1), 'Y đầu dụng cụ (hệ robot). Phải nằm trong vùng làm việc.')
        self.sp_tz = dsp(0, 600, round(pz + 100.0, 1), 'Z đầu dụng cụ (mũi khoan / đầu chốt). KHÔNG được thấp hơn mặt gá; '
                         f'cách mặt gá < {NEAR_PLATE_MM:g} mm thì hỏi cảnh báo.')
        self.sp_tpin = dsp(0, 150, 50.0, 'Dụng cụ nhô khỏi mặt kẹp ER11 (mũi khoan đo 50 mm). Z mặt kẹp = Z đầu dụng cụ + nhô. '
                           '0 = đầu kẹp trống.')
        self.sp_tplate = dsp(0, 400, round(pz, 1), 'Z mặt gá phôi (mặc định: từ hiệu chuẩn camera 2, nếu chưa có thì Ga_phoi1 103 mm).')
        for i, (t, w) in enumerate((('X', self.sp_tx), ('Y', self.sp_ty), ('Z đầu dụng cụ', self.sp_tz), ('Nhô', self.sp_tpin),
                                    ('Mặt gá z', self.sp_tplate))):
            gg.addWidget(QtWidgets.QLabel(t), 0, i)
            gg.addWidget(w, 1, i)
        self.b_goto = QtWidgets.QPushButton('Đưa robot tới')
        self.b_goto.setStyleSheet('font-weight:bold; color:#6a1b9a')
        self.b_goto.setToolTip('Kiểm: (X, Y) trong gá phôi (mở rộng) hoặc vùng gá khoan; Z đầu dụng cụ >= mặt gá / miệng lỗ gá khoan '
                               '(sát < 20 mm thì hỏi). '
                               'Nâng thẳng (nếu đang thấp hơn) rồi PTP. Mô phỏng / PLC THẬT theo ô "Gửi xuống PLC THẬT" (qua cổng chạy thật). '
                               'Không kiểm va chạm cột camera.')
        self.b_goto.clicked.connect(self.goto_xyz)
        self.b_here = QtWidgets.QPushButton('Lấy vị trí hiện tại')
        self.b_here.setToolTip('Điền X, Y, Z đầu dụng cụ từ vị trí mũi khoan trên màn hình (mô phỏng) trừ độ nhô.')
        self.b_here.clicked.connect(self._fill_here)
        self.cb_quick = QtWidgets.QComboBox()
        self.cb_quick.addItem('Điểm nhanh…', None)
        self.cb_quick.addItem('Giữa gá phôi (cao 100 mm)', 'plate')
        from robot.config import N_SLOT
        for k in range(N_SLOT):
            self.cb_quick.addItem(f'Trên gá khoan G{k + 1} (điểm chờ thay mũi)', k)
        self.cb_quick.setToolTip('Điền sẵn X, Y, Z. Gá khoan: điểm chờ (standby) của tool_cycle, chỉ điền, chưa chạy.')
        self.cb_quick.activated.connect(self._fill_quick)
        gg.addWidget(self.b_goto, 2, 0, 1, 2)
        gg.addWidget(self.b_here, 2, 2, 1, 1)
        gg.addWidget(self.cb_quick, 2, 3, 1, 2)
        self.lbl_zones = QtWidgets.QLabel()
        self.lbl_zones.setWordWrap(True)
        self.lbl_zones.setStyleSheet('font-size: 11px; color: #555')
        gg.addWidget(self.lbl_zones, 3, 0, 1, 5)
        self.sp_tplate.valueChanged.connect(lambda *_: self._zones_text())
        self._zones_text()
        return box

    def _zones_text(self):
        try:
            z = goto_zones(self.sp_tplate.value())
            self.lbl_zones.setText('Cho phép: ' + ' · '.join(f'{d["name"]} (đầu dụng cụ z ≥ {d["floor"]:.1f})' for d in z))
        except Exception as e:                                       # noqa: BLE001
            self.lbl_zones.setText(f'(không đọc được vùng: {e})')

    def _fill_quick(self, i):
        v = self.cb_quick.itemData(i)
        self.cb_quick.setCurrentIndex(0)
        if v is None:
            return
        if v == 'plate':
            from robot import work_area as wa
            self.sp_tx.setValue(wa.FIX_CX)
            self.sp_ty.setValue(wa.FIX_CY)
            self.sp_tz.setValue(self.sp_tplate.value() + 100.0)
            return
        from robot import tool_cycle as tc
        hp = tc.hole_points(int(v))
        self.sp_tx.setValue(hp['standby'][0])
        self.sp_ty.setValue(hp['standby'][1])
        self.sp_tz.setValue(hp['standby'][2] - self.sp_tpin.value())

    def _fill_here(self):
        p = _tip(self._planner(), self._q_now())
        self.sp_tx.setValue(p[0])
        self.sp_ty.setValue(p[1])
        self.sp_tz.setValue(p[2] - self.sp_tpin.value())

    def check_target(self, x, y, z_tool, plate_z, parent=None, what='đầu dụng cụ'):
        """Chan diem ngoai vung lam viec / thap hon mat ga; hoi neu sat mat ga < NEAR_PLATE_MM. -> '' neu duoc di, nguoc lai ly do."""
        zones = goto_zones(plate_z)
        zn = next((d for d in zones if d['inside'](x, y)), None)
        if zn is None:
            return (f'({x:.1f}, {y:.1f}) nằm NGOÀI vùng cho phép: chỉ ' + ' hoặc '.join(d['name'] for d in zones))
        gap = z_tool - zn['floor']
        if gap < 0:
            return f'{what} z {z_tool:.1f} THẤP HƠN {zn["floor_name"]} z {zn["floor"]:.1f} ({gap:.1f} mm, {zn["name"]}): không cho phép'
        if gap < NEAR_PLATE_MM:
            r = QtWidgets.QMessageBox.warning(
                parent or self.win, 'Sát gá',
                f'{what} sẽ chỉ cách {zn["floor_name"]} {gap:.1f} mm (< {NEAR_PLATE_MM:g} mm, {zn["name"]}).\n'
                'Kiểm lại độ nhô dụng cụ, z mặt gá, phôi / vật cản trên gá. Vẫn đi tới?',
                QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No, QtWidgets.QMessageBox.No)
            if r != QtWidgets.QMessageBox.Yes:
                return 'đã huỷ (sát gá)'
        return ''

    def goto_xyz(self):
        x, y, zt = self.sp_tx.value(), self.sp_ty.value(), self.sp_tz.value()
        err = self.check_target(x, y, zt, self.sp_tplate.value())
        if err:
            if err.startswith('đã huỷ'):
                self._ok(err)
            else:
                self._alarm(err)
            return err
        pin = self.sp_tpin.value()
        return self.goto_point([x, y, zt + pin], f'(đầu dụng cụ z {zt:.1f}, cách mặt gá {zt - self.sp_tplate.value():.1f} mm, nhô {pin:g})')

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
        if on:
            self.win.btn_watch.release()
        if on and self.p.live:
            self.chk_real.blockSignals(True)
            self.chk_real.setChecked(False)
            self.chk_real.blockSignals(False)
            self._alarm('PLC đang bị giữ kết nối (có lệnh đang chạy, hoặc GUI đang theo dõi): chờ lệnh xong, hoặc bỏ tích "Nghe nút RESET" ở đầu tab.')
            return
        sp_ = getattr(self.p, 'spinp', None)
        if on and sp_ is not None and sp_.real_active():
            self.chk_real.blockSignals(True)
            self.chk_real.setChecked(False)
            self.chk_real.blockSignals(False)
            self._alarm('đang chạy test spindle THẬT (giữ kết nối MC): bấm ■ DỪNG ở phần Spindle (tab JOG) trước.')
            return
        gate = getattr(self.win, 'gate', None)
        why = gate.home_block() if (on and gate is not None) else ''
        ok = not why and (not on or YesDialog(
            self.win, 'Bật JOG PLC THẬT',
            'Sau khi bấm yes, mỗi lần bấm X± / Y± / Z± robot THẬT đi ngay một bước (không hỏi lại). '
            '"Đi tới" / "Về HOME" đi qua cổng chạy thật (xem trước nếu đang bật). Rời tab VẬN HÀNH hoặc tắt ô này thì phải yes lại. '
            'Cần D325 = 3 (đã xác nhận gốc).',
            checks=['Spindle không quay, không có mũi chạm phôi / gá', TICK_ESTOP]).exec() == QtWidgets.QDialog.Accepted)
        if on and not ok:
            self.chk_real.blockSignals(True)
            self.chk_real.setChecked(False)
            self.chk_real.blockSignals(False)
            if why:
                self._alarm(why)
            return
        if on:                                                         # robot tren man hinh = vi tri that doc sau moi lenh
            self.win.set_pose_source('real', 'JOG (đọc sau mỗi lệnh)')
        else:
            self.win.set_pose_source('sim')
        self.win.set_mc('JOG thật (mở khi chạy lệnh)' if on else None)

    def _busy(self):
        return self.anim is not None or (self.job is not None and self.job.isRunning())

    def _lock(self, on):
        for b in list(self.btns.values()) + [self.b_read, self.b_anchor, self.chk_real, self.cb_step, self.b_home, self.b_gohome,
                                             self.b_goto, self.b_here]:
            b.setEnabled(not on)

    # ------------------------------------------------------------------ xac nhan goc (PLC that) ----
    def confirm_home_real(self, parent=None):
        """Nguoi van hanh xac nhan robot dang o goc -> RESET + CONFIRM (gia tri cho = 0 xung moi truc, dung sai 50 xung,
        nhu ptp_list --confirm-home). Robot KHONG chuyen dong. Dong bo (vai tram ms). -> (ok, thong bao)."""
        import sys
        from robot import qd75_verify as qv
        sys.path.insert(0, str(qv.PLC_DIR))
        import plc_job as pj
        from plc_comm import QPlc
        d = pj.d
        parent = parent or self.win
        QM = QtWidgets.QMessageBox
        if self._busy():
            return False, 'JOG đang bận'
        from gui import proc_console
        if proc_console.real_busy():
            msg = 'Đang chạy THẬT (giữ kết nối MC): kết thúc hoặc DỪNG trước.'
            QM.warning(parent, 'Xác nhận gốc', msg)
            return False, msg
        proc_console.release_udp(self.win)                           # cong UDP khong giu MC
        self.win.btn_watch.release()
        if self.p.live:
            msg = 'PLC đang bị giữ kết nối (có lệnh đang chạy, hoặc GUI đang theo dõi): chờ lệnh xong, hoặc bỏ tích "Nghe nút RESET" ở đầu tab.'
            QM.warning(parent, 'Xác nhận gốc', msg)
            return False, msg
        drive, tol = self.p.drive, 50
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        try:
            with QPlc() as plc:
                st = pj.Link(plc.plc, drive).status()
        except Exception as e:                                       # noqa: BLE001
            QtWidgets.QApplication.restoreOverrideCursor()
            msg = f'không đọc được PLC thật: {e}'
            QM.warning(parent, 'Xác nhận gốc', msg)
            return False, msg
        QtWidgets.QApplication.restoreOverrideCursor()
        pos, sysv = np.asarray(st['pos']), int(st['sys'])
        self._gate_d325(sysv, 'Xác nhận gốc (đọc)')
        deg = np.degrees(drive.to_rad(pos))
        rows = '\n'.join(f'  J{i + 1}: {int(pos[i]):+8d} xung  ({deg[i]:+7.2f} độ)' for i in range(len(pos)))
        head = f'D325 = {sysv} ({d.SYS.get(sysv, "?")})\nVị trí PLC đang đếm (Md.20, theo khớp):\n{rows}\n\n'
        if sysv == 3:
            msg = 'PLC đã SẴN SÀNG (D325 = 3): không cần xác nhận lại.'
            QM.information(parent, 'Xác nhận gốc', head + msg)
            return True, msg
        if sysv in (0, 9):
            msg = ('PLC KHÔNG AN TOÀN (D325 = 0): thiếu tín hiệu an toàn / alarm driver / QD75 chưa READY.' if sysv == 0 else
                   'PLC đang LỖI (D325 = 9): xử lý nguyên nhân (alarm driver...) rồi bấm Reset robot.')
            QM.warning(parent, 'Xác nhận gốc', head + msg + '\nChưa gửi CONFIRM.')
            return False, msg
        far = np.abs(pos) > tol
        if far.any():
            msg = (f'Md.20 của {", ".join(f"J{i + 1}" for i in np.where(far)[0])} lệch 0 quá {tol} xung: PLC đếm robot KHÔNG ở gốc '
                   '(đã chạy sau khi bật điện?). Đưa robot về gốc bằng chương trình (vd. ptp_list về home) rồi xác nhận; '
                   'không xác nhận ở tư thế khác.')
            QM.warning(parent, 'Xác nhận gốc', head + msg)
            return False, msg
        dlg = YesDialog(parent, 'XÁC NHẬN GỐC (PLC THẬT)',
                        head + 'Nhìn robot thật: MỌI KHỚP ĐANG Ở GỐC (tư thế home)?\n'
                        'Xác nhận sai tư thế -> mọi quỹ đạo sau đó lệch, robot có thể va.\n'
                        'Robot KHÔNG chuyển động. Bấm yes để gửi RESET + CONFIRM.',
                        checks=['Nhìn tận mắt: mọi khớp robot thật đang ở gốc (tư thế home)'], danger=True)
        if dlg.exec() != QtWidgets.QDialog.Accepted:
            return False, 'đã huỷ (không bấm yes)'
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        try:
            with QPlc() as plc:
                link = pj.Link(plc.plc, drive)
                link.start()
                link.reset()
                link.confirm_home(np.zeros(4), tol)
                link.beat()
                sysv = int(link.rd(d.D_SYS)[0])
        except Exception as e:                                       # noqa: BLE001
            QtWidgets.QApplication.restoreOverrideCursor()
            msg = f'xác nhận gốc lỗi: {e}'
            self._alarm(msg)
            QM.warning(parent, 'Xác nhận gốc', msg)
            return False, msg
        QtWidgets.QApplication.restoreOverrideCursor()
        self._gate_d325(sysv, 'sau Xác nhận gốc')
        if sysv == 3:
            msg = 'Đã xác nhận gốc: D325 = 3 (SẴN SÀNG). Chạy thật được.'
            self._ok(msg)
            return True, msg
        msg = f'Đã gửi CONFIRM nhưng D325 = {sysv} ({d.SYS.get(sysv, "?")}), chưa SẴN SÀNG.'
        self._alarm(msg)
        QM.warning(parent, 'Xác nhận gốc', msg)
        return False, msg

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
        self.last_point = dict(p=[float(x) for x in pt['p']], src=src, t=time.time())   # CALIBRATION > Camera 2 lay diem nay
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
        self.win.btn_watch.sim_jog()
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
            return self._alarm('PLC đang bị giữ kết nối (có lệnh đang chạy, hoặc GUI đang theo dõi): chờ lệnh xong, hoặc bỏ tích "Nghe nút RESET" ở đầu tab.')
        try:
            q = self._real_status()
        except Exception as e:                                       # noqa: BLE001
            return self._alarm(f'không đọc được PLC thật: {e}')
        if self.anchor is None:
            self.anchor = np.asarray(_tip(pl_, q), float)
        r = jog.plan_jog(pl_, q, key, step, anchor=self.anchor)
        if not r.ok:
            return self._alarm(r.reason)
        why = self.win.gate.home_block()
        if why:
            return self._alarm(why)
        self._start_real([r.move], r.move.tr.q[0], f'JOG THẬT {key} {step:g} mm')   # da yes khi bat o PLC THAT

    def _gate_d325(self, v, src):
        gate = getattr(self.win, 'gate', None)
        if gate is not None:
            gate.set_d325(v, src)

    def request_stop(self):
        """Esc / nut DUNG: job THAT dang chay -> gui STOP o lan doc trang thai ke tiep (cung ket noi MC). -> True neu co job."""
        if self.job is not None and self.job.isRunning() and self._run_title:
            self._stop_req = True
            return True
        return False

    def _start_real(self, moves, q_plan, title, anchor=None):
        """Chay moves tren PLC THAT trong luong nen (D325 phai = 3, khong tu xac nhan goc)."""
        if self._busy():
            return self._alarm('JOG đang bận')
        self._lock(True)
        self.lbl.setText(f'Đang chạy robot THẬT: {title}...')
        self.lbl.setStyleSheet(RED)
        drive, q_plan = self.p.drive, np.asarray(q_plan, float)
        self._stop_req, self._run_title = False, title
        self.win.set_real_running(True, title)
        if anchor is not None:
            self.anchor = np.asarray(anchor, float).copy()

        def work():
            import sys
            from robot import qd75_verify as qv
            sys.path.insert(0, str(qv.PLC_DIR))
            import plc_job as pj
            from plc_comm import QPlc
            with QPlc() as plc:
                link = pj.Link(plc.plc, drive)
                return run_checked(link, moves, q_plan, lambda: self._stop_req)
        self.job = _RealJob(work, self)
        self.job.done.connect(self._real_done)
        self.job.start()

    def _real_done(self, res, err):
        title, self._run_title = self._run_title, ''
        self._lock(False)
        self.win.set_real_running(False, title)
        self.win.log_real_run(title, 0 if err is None else 1, [f'lỗi / dừng: {err}'] if err is not None else ['xong'])
        if err is not None:
            return self._alarm(f'chạy thật lỗi / dừng: {err}')
        q, sysv = res
        self._gate_d325(sysv, 'sau lệnh JOG')
        self._ok('Đã chạy xong (PLC thật). Bấm "Đọc điểm" để xem toạ độ.')
        self._show(q)

    def _publish(self, pl_, moves, title):
        """Ghi quy dao ke hoach (khong qua PLC gia lap) ra file XEM TRUOC. -> id hoac None."""
        import sys
        from robot import qd75_verify as qv
        sys.path.insert(0, str(qv.PLC_DIR))
        import preview_io
        try:
            ts, qs, off = [], [], 0.0
            for m in moves:
                if m.tr is not None:
                    ts.append(m.tr.t + off)
                    qs.append(m.tr.q)
                    off += m.tr.T
            t, q = np.concatenate(ts), np.concatenate(qs)
            k = np.unique(np.r_[np.arange(0, len(t), 10), len(t) - 1])
            t, q = t[k], q[k]
            cfg = self.win.cfg
            tier = read_ini()['safety_tier'] if read_ini().has_section('safety_tier') else {}
            meta = dict(real=True, override=float(pl_.override), tier=str(tier.get('name', '?')),
                        override_max=float(tier.get('override_max', 0.1)),
                        soft_min_deg=[float(x) for x in np.degrees(cfg.soft_min)],
                        soft_max_deg=[float(x) for x in np.degrees(cfg.soft_max)],
                        q34_min_deg=float(np.degrees(cfg.q34_min)), z_min_mm=float(cfg.z_min),
                        back_margin_mm=float(cfg.back_margin), n_moves=len(moves), T=float(off),
                        plan=[f'{m.name} ({m.T:.1f} s, kế hoạch: không qua PLC giả lập)' for m in moves], skipped=[],
                        source=title)
            meta = preview_io.write(dict(t=t, q=q, pulses=self.p.drive.to_pulse(q)), pl_.tip_path(q), meta,
                                    phases=preview_io.plan_phases(pl_, moves))
            return meta['id']
        except Exception as e:                                       # noqa: BLE001
            self._alarm(f'không ghi được quỹ đạo xem trước: {e}')
            return None

    # ------------------------------------------------------------------ di toi diem (CALIBRATION > Camera 2) ----
    def plan_goto(self, pl_, q, p):
        """Tu goc khop q toi diem mui dao p: neu dang thap hon p thi nang THANG len cao do p truoc, roi PTP toi p.
        -> (moves, ly do loi hoac ''). Moi doan qua kiem tra cua planner (IK, gioi han mem, q3+q4, z_min)."""
        p = np.asarray(p, float)
        p0 = np.asarray(_tip(pl_, q), float)
        moves = []
        try:
            if p0[2] < p[2] - 0.5:
                m = pl_.line(q, np.array([p0[0], p0[1], p[2]]), 'Đi tới: nâng thẳng')
                if m.problems:
                    return [], 'nâng thẳng: ' + ' | '.join(m.problems)
                moves.append(m)
                q = m.tr.q[-1]
            m = pl_.ptp(q, p, 'Đi tới: PTP')
        except Exception as e:                                       # noqa: BLE001  IK that bai / ngoai tam voi
            return [], f'điểm ({p[0]:.1f}, {p[1]:.1f}, {p[2]:.1f}) không tới được: {e}'
        if m.problems:
            return [], 'PTP: ' + ' | '.join(m.problems)
        moves.append(m)
        return moves, ''

    def plan_home(self, pl_, q, z_lift):
        """Tu q: neu mui dao (mat kep) thap hon z_lift thi nang THANG len z_lift, roi PTP ve HOME (moi khop = 0). -> (moves, loi)."""
        p0 = np.asarray(_tip(pl_, q), float)
        moves = []
        try:
            if p0[2] < z_lift - 0.5:
                m = pl_.line(q, np.array([p0[0], p0[1], z_lift]), 'Về HOME: nâng thẳng')
                if m.problems:
                    return [], 'nâng thẳng: ' + ' | '.join(m.problems)
                moves.append(m)
                q = m.tr.q[-1]
            if np.abs(np.asarray(q, float)).max() < np.radians(0.01):
                return moves, ''                                     # da o HOME
            m = pl_.ptp_q(q, np.zeros(4), 'Về HOME: PTP', vibration=False)
        except Exception as e:                                       # noqa: BLE001
            return [], f'không lập được đường về HOME: {e}'
        if m.problems:
            return [], 'PTP về HOME: ' + ' | '.join(m.problems)
        moves.append(m)
        return moves, ''

    def goto_home(self, z_lift=None, why='', prot=None):
        """Ve HOME (mo phong / PLC that theo chk_real). z_lift: z mat kep nang thang toi truoc khi PTP
        (mac dinh mat ga Ga_phoi1 + 150 mm). -> '' neu da bat dau, nguoc lai ly do."""
        if z_lift is None:
            from robot import work_area as wa
            z_lift = float(wa.FIX_PLATE_TOP) + 150.0
        return self.goto_point(None, why or f'(về HOME, nâng thẳng tới z {z_lift:.0f} trước)', home_lift=z_lift, prot=prot)

    def _collide(self, pl_, q, moves, prot):
        """F2: va cham theo mo hinh (robot/run_check.py). prot: do nho dung cu (mm, vd chot camera 2); None -> theo o "Mũi đang gắn"
        (chua ro = mui dai nhat). Doan nang thang dau tien duoc mien quanh diem dang dung (co the dang cham mat ga)."""
        from robot.run_check import RunCheck
        p0 = np.asarray(_tip(pl_, q), float)
        chk = RunCheck(pl_.robot, pl_.cfg, z_top=plate_z_now())
        gate = getattr(self.win, 'gate', None)
        held = gate.held if gate is not None else None
        bad = chk.check([(moves[0], held)], drill_xy=[p0[:2]], rack_xy=p0, prot=prot) if moves else []
        return bad + chk.check([(m, held) for m in moves[1:]], prot=prot)

    def goto_point(self, p, why='', home_lift=None, prot=None):
        """Dua mui dao (mat kep) toi p (mm). Mo phong: chay tren man hinh. PLC THAT (o 'Gui xuong PLC THAT' bat): doc Md.20,
        lap quy dao, qua cong chay that (xem truoc neu bat), chay; can D325 = 3, khong tu xac nhan goc. Va cham theo mo hinh (cot camera, ga, phoi) -> tu choi.
        -> '' neu da bat dau, nguoc lai ly do."""
        if self._busy():
            return 'JOG đang bận'
        self.p.stop()
        self.p._stop_preview()
        pl_ = self._planner()
        real = self.chk_real.isChecked()
        if real:
            if self.p.live:
                self._alarm('PLC đang bị giữ kết nối (có lệnh đang chạy, hoặc GUI đang theo dõi): chờ lệnh xong, hoặc bỏ tích "Nghe nút RESET" ở đầu tab.')
                return 'kết nối MC đang bị giữ'
            try:
                q = self._real_status()
            except Exception as e:                                   # noqa: BLE001
                self._alarm(f'không đọc được PLC thật: {e}')
                return f'không đọc được PLC thật: {e}'
        else:
            q = self._q_now()
            self.win.btn_watch.sim_jog()
        if home_lift is not None:
            moves, err = self.plan_home(pl_, q, home_lift)
            p = _tip(pl_, np.zeros(4))
        else:
            moves, err = self.plan_goto(pl_, q, p)
            if not err and moves:                                    # tu diem dich phai ve duoc HOME (mep tam voi: toi duoc nhung ket)
                from robot import work_area as wa
                _, e2 = self.plan_home(pl_, moves[-1].tr.q[-1], float(wa.FIX_PLATE_TOP) + 150.0)
                if e2:
                    err = (f'điểm ({p[0]:.1f}, {p[1]:.1f}, {p[2]:.1f}) tới được nhưng từ đó KHÔNG về HOME được '
                           f'(sát mép tầm với): {e2}. Chọn điểm gần robot hơn / thấp hơn')
        if not err and moves:
            err = ' | '.join(self._collide(pl_, q, moves, prot))
        if err:
            self._alarm(err)
            return err
        if not moves:
            self._ok('Robot đã ở HOME (mọi khớp = 0): không cần chạy.')
            return ''
        T = sum(m.T for m in moves)
        p = np.asarray(p, float)
        if not real:
            self.anchor = p.copy()
            self._ok(f'Đi tới ({p[0]:.1f}, {p[1]:.1f}, {p[2]:.1f}) mm {why}: {len(moves)} đoạn, {T:.1f} s (MÔ PHỎNG). Gốc jog = điểm này.')
            self._play([m.tr for m in moves])
            return ''
        gate = self.win.gate
        hb = gate.home_block()
        if hb:
            self._alarm(hb)
            return hb
        p0 = _tip(pl_, q)
        title = f'Đi tới THẬT ({p[0]:.0f}, {p[1]:.0f}, {p[2]:.0f})' if home_lift is None else 'Về HOME THẬT'
        q_plan = np.asarray(q, float)
        go = lambda: self._start_real(moves, q_plan, title, anchor=p)
        if not gate.preview_on:                                      # da yes khi bat o PLC THAT -> di luon
            go()
            return ''
        pv_id = self._publish(pl_, moves, title)
        prompt = (f'Robot THẬT sẽ đi từ ({p0[0]:.1f}, {p0[1]:.1f}, {p0[2]:.1f}) tới ({p[0]:.1f}, {p[1]:.1f}, {p[2]:.1f}) mm {why}: '
                  f'{len(moves)} đoạn, {T:.1f} s, override {pl_.override:g}. Đã kiểm va chạm theo mô hình (cột camera, gá, phôi); KHÔNG kiểm dây điện / vật lạ.')
        gate.task_lines = ['Spindle không quay, không ai trong vùng robot']
        gate.request(self, title, pv_id, prompt, on_yes=go,
                     on_cancel=lambda: self._ok('Đã huỷ (không bấm yes).'), alive=lambda: self.chk_real.isChecked())
        self._ok(f'{title}: đang chờ duyệt ở tab XEM TRƯỚC (bấm yes để chạy).')
        return ''

    # ------------------------------------------------------------------ hoat hinh mo phong ----
    def _play(self, tr):
        """tr: 1 Trajectory hoac list Trajectory (chay noi tiep)."""
        trs = list(tr) if isinstance(tr, (list, tuple)) else [tr]
        self._lock(True)
        self.anim = dict(tr=trs[0], t0=time.perf_counter(), rest=trs[1:])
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
        if j >= len(tr.t) - 1 and a.get('rest'):
            self.anim = dict(tr=a['rest'][0], t0=time.perf_counter(), rest=a['rest'][1:])
        elif j >= len(tr.t) - 1:
            self.timer.stop()
            self.anim = None
            self._lock(False)

    def _show(self, q):
        self.p._show(np.asarray(q, float))

    def shutdown(self):
        self.timer.stop()
        if self.job is not None:
            self.job.wait(60000)


def run_checked(link, moves, q_plan, stop_req):
    """JOG / "Đi tới" THAT: doc trang thai TRUOC, co loi chot / chua SAN SANG -> tu choi, chua ghi gi. KHONG gui RESET / CONFIRM.
    -> (q cuoi rad, D325)."""
    import plc_job as pj
    import robot_reset as rr
    why = rr.motion_block(rr.read_state(link.mc))
    if why:
        raise RuntimeError('KHÔNG chạy, chưa gửi gì xuống PLC: ' + ' | '.join(why))
    drive = link.drive
    q_now = drive.to_rad(link.status()['pos'])
    if np.abs(q_now - q_plan).max() > np.radians(0.5):
        raise RuntimeError('vị trí thật đã đổi so với lúc lập kế hoạch (> 0,5 độ): bấm lại')

    def feed(_st):
        if stop_req():
            link.feed = None
            link.stop()
            raise RuntimeError('DỪNG bởi người vận hành (Esc / nút DỪNG): đã gửi STOP')
    link.feed = feed
    pj.run_moves(link, moves, q_now, confirm_home=False, log=lambda *a: None, reset=False)       # D325 phai = 3
    link.feed = None
    st = link.status()
    return drive.to_rad(st['pos']), int(st['sys'])


def _tip(planner, q):
    return planner.tip(q)


def goto_zones(plate_z):
    """Vung cho phep cua "Dua robot toi" (toa do THUC, mm): list dict(name, inside(x, y), floor, floor_name).
    1 = ga phoi: ban khuyen [work_area] HOP mat ban Ga_phoi1 noi rong PLATE_MARGIN_MM; san = mat ga plate_z.
    2 = ga dao (thay mui): hop ga noi rong RACK_MARGIN_MM; san = mieng lo (config.yaml tool_change.mouth_z_mm).
    Tam voi / gioi han khop van do planner kiem."""
    from robot import tool_rack as tr
    from robot import tool_cycle as tc
    from robot import work_area as wa
    from robot.vision_work import in_region
    hx, hy = 200.0 + PLATE_MARGIN_MM, 100.0 + PLATE_MARGIN_MM          # mat ban 400 (X) x 200 (Y), FIX_ROT_DEG 90

    def in_plate(x, y):
        return (abs(x - wa.FIX_CX) <= hx and abs(y - wa.FIX_CY) <= hy) or bool(in_region(np.array([[x, y]]), margin=0.0)[0])
    rc = tc.rack_cfg()
    a = np.radians(rc.rot_deg)
    rx, ry = tr.RACK_SIZE[0] / 2 + RACK_MARGIN_MM, tr.RACK_SIZE[1] / 2 + RACK_MARGIN_MM

    def in_rack(x, y):
        dx, dy = x - rc.cx, y - rc.cy
        u, v = dx * np.cos(a) + dy * np.sin(a), -dx * np.sin(a) + dy * np.cos(a)
        return abs(u) <= rx and abs(v) <= ry
    mouth = float(tc.hole_points(0)['top'])
    return [dict(name=f'gá phôi (mặt bàn ±{PLATE_MARGIN_MM:g} mm + vùng khoan)', inside=in_plate, floor=float(plate_z), floor_name='mặt gá'),
            dict(name=f'gá khoan thay mũi (X {rc.cx:g}, Y {rc.cy:g}, ±{RACK_MARGIN_MM:g} mm)', inside=in_rack, floor=mouth,
                 floor_name='miệng lỗ gá khoan')]


def plate_z_now():
    """Z mat ga hien tai: hieu chuan camera 2 (neu da hieu chuan) > cam2_config plate_z_mm > Ga_phoi1 (CAD)."""
    from robot import work_area as wa
    try:
        from robot.cam2.model import load_model
        m = load_model()
        if m.source == 'calib':
            return float(m.plate_z)
        from robot.cam2.config import load_cam2
        cc = load_cam2()
        if cc.plate_z_mm is not None:
            return float(cc.plate_z_mm)
    except Exception:                                              # noqa: BLE001
        pass
    return float(wa.FIX_PLATE_TOP)
