"""Khu "④ TEST TOC DO MUI KHOAN" trong tab PLC / THUC TE: nhap toc do 0..spindle.max_rpm (config.yaml) roi Chay / Dung spindle.

Mac dinh MO PHONG (PLC gia lap + QD75MH4 gia lap, khong noi thiet bi). Che do PLC THAT chi mo khi tich 'cho phep' VA go XAC NHAN moi lan chay
(va khi tang toc do len cao hon muc da xac nhan). Moi lenh di qua plc_link/spindle_link.Spindle -> 08_P_SPINDLE (PLC van kiem M100 / heartbeat / WHY).
Chi quay THUAN (chieu siet ren): quay nguoc o toc do khoan co the lam long mui / ong kep.
Logic + luong giu ket noi o plc_link/spindle_session.py (da kiem tren PLC gia lap: tools/test_spindle_session.py). CHUA thu tren thiet bi that.
"""
import sys
import threading
import time
from pathlib import Path

from qtpy import QtCore, QtWidgets

from robot import qd75_verify as qv
from robot import yaml_cfg

from .widgets import collapsible

REPO = Path(__file__).resolve().parents[2]
RED = 'background:#ffd7d7; color:#a00000; font-weight:bold; border:2px solid #c62828; padding:4px'
GREEN = 'background:#e4f5e8; color:#14632a; padding:3px'
GREY = 'color:#555; padding:3px'
AMBER = 'background:#fff3d6; color:#7a4b00; padding:3px'
PRESETS = (60, 300, 1000, 2000)


def _imports():
    """Dua plc_link va PLC_Simulation vao sys.path roi nap spindle_session (gia lap + that dung chung)."""
    for p in (qv.PLC_DIR, REPO / 'PLC_Simulation'):
        if str(p) not in sys.path:
            sys.path.insert(0, str(p))
    import spindle_session
    return spindle_session


def _robot_reset():
    _imports()
    import robot_reset
    return robot_reset


class SpindleTestPanel(QtCore.QObject):
    def __init__(self, pulse):
        super().__init__(pulse)
        self.p = pulse
        self.win = pulse.win
        self.sess = None
        self.real_session = False
        self.confirmed_rpm = 0.0
        self.cfg = yaml_cfg.load()
        self.max_rpm = float(self.cfg.spindle.max_rpm)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.rr_thread = None
        self.rr_out = None
        self.rr_real = False
        self.rr_timer = QtCore.QTimer(self)
        self.rr_timer.timeout.connect(self._rr_poll)

    # ------------------------------------------------------------------ giao dien ----
    def build(self):
        box = QtWidgets.QGroupBox('④ TEST TỐC ĐỘ MŨI KHOAN (spindle)')
        box.setStyleSheet('QGroupBox { border: 2px solid #7c3aed; border-radius: 4px; margin-top: 8px; font-weight: bold; '
                          'color: #5b21b6 } QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 3px }')
        g = QtWidgets.QGridLayout(box)
        g.setContentsMargins(6, 8, 6, 4)
        g.setSpacing(3)
        note = QtWidgets.QLabel(
            f'Nhập tốc độ 0 … {self.max_rpm:g} v/ph (= spindle.max_rpm trong config.yaml), bấm Chạy. Chỉ quay THUẬN (chiều siết ren). '
            'Muốn đổi tốc độ khi đang quay: spindle DỪNG rồi chạy lại ở tốc độ mới (không đổi nóng). Mặc định là MÔ PHỎNG.<br>'
            '<b>PLC thật cần:</b> P_SPINDL (08_P_SPINDLE) đã nạp + RUN; PLC tự bật Servo ON (Y021) khi M100 = 1 và không có lỗi chốt M139 (nút "Reset robot" xóa chốt); '
            'Pr.8 / Pr.31 của QD75MH4 ≥ tốc độ đơn vị/s hiện bên dưới (GUI không đọc được Pr.31); GX Works2 / ptp_list không giữ kết nối MC.')
        note.setWordWrap(True)
        note.setStyleSheet('font-size: 11px; font-weight: normal')
        g.addWidget(note, 0, 0, 1, 4)
        g.addWidget(QtWidgets.QLabel('Tốc độ:'), 1, 0)
        self.sp = QtWidgets.QDoubleSpinBox()
        self.sp.setRange(0, self.max_rpm)
        self.sp.setDecimals(0)
        self.sp.setSingleStep(50)
        self.sp.setSuffix(' v/ph')
        self.sp.setToolTip(f'0 = không quay (nút Chạy bị khóa). Tối đa {self.max_rpm:g} v/ph.')
        g.addWidget(self.sp, 1, 1, 1, 3)
        self.slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.slider.setRange(0, int(self.max_rpm))
        self.slider.setSingleStep(50)
        self.slider.setPageStep(250)
        g.addWidget(self.slider, 2, 0, 1, 4)
        self.lbl_units = QtWidgets.QLabel('')
        self.lbl_units.setStyleSheet('font-size: 11px; font-weight: normal')
        g.addWidget(self.lbl_units, 3, 0, 1, 4)
        row = QtWidgets.QHBoxLayout()
        row.setSpacing(2)
        for v in [*PRESETS, int(self.max_rpm)]:
            if v > self.max_rpm:
                continue
            b = QtWidgets.QPushButton(f'{v:g}')
            b.setToolTip(f'Đặt tốc độ {v:g} v/ph (chưa chạy).')
            b.clicked.connect(lambda _=False, vv=v: self.sp.setValue(vv))
            row.addWidget(b)
        g.addLayout(row, 4, 0, 1, 4)
        self.chk_real = QtWidgets.QCheckBox('Gửi xuống PLC THẬT (nguy hiểm: spindle quay thật)')
        self.chk_real.setStyleSheet('color:#a00000; font-weight:normal')
        self.chk_real.setToolTip('Mặc định TẮT (mô phỏng). Khi bật: mỗi lần Chạy hỏi gõ XAC NHAN. '
                                 'Không dùng cùng lúc với "Theo dõi PLC thật" / "JOG tọa độ PLC thật" (PLC chỉ cho 1 kết nối MC).')
        self.chk_real.toggled.connect(self._real_toggled)
        g.addWidget(self.chk_real, 5, 0, 1, 4)
        self.b_run = QtWidgets.QPushButton('▶ Chạy')
        self.b_run.setMinimumHeight(32)
        self.b_run.clicked.connect(self.run_clicked)
        self.b_stop = QtWidgets.QPushButton('■ DỪNG')
        self.b_stop.setMinimumHeight(32)
        self.b_stop.setStyleSheet('background:#c62828; color:white; font-weight:bold')
        self.b_stop.setToolTip('Luôn bấm được. Dừng spindle, chờ dừng hẳn rồi ngắt kết nối PLC. '
                               'Đây KHÔNG thay cho nút dừng khẩn của tủ.')
        self.b_stop.clicked.connect(self.stop_clicked)
        self.b_reset = QtWidgets.QPushButton('Reset lỗi')
        self.b_reset.setToolTip('Gửi RESET tới 08_P_SPINDLE khi spindle báo LỖI (trạng thái 9).')
        self.b_reset.clicked.connect(self.reset_clicked)
        g.addWidget(self.b_run, 6, 0, 1, 2)
        g.addWidget(self.b_stop, 6, 2, 1, 1)
        g.addWidget(self.b_reset, 6, 3, 1, 1)
        self.b_rreset = QtWidgets.QPushButton('Reset robot (xóa chốt lỗi M139)')
        self.b_rreset.setToolTip('Gửi 1 lệnh RESET robot (D320 = 4) tới PLC rồi đọc lại M120..M128, M139, Y021, Md.26. Chỉ xóa chốt lỗi, KHÔNG chuyển động. '
                                 'Từ chối nếu M110 / M111 chưa = 1 (ép bằng Device Test) hoặc robot đang chạy quỹ đạo. '
                                 'Theo ô "Gửi xuống PLC THẬT" ở trên: tắt = PLC giả, bật = PLC thật (hỏi gõ XAC NHAN).')
        self.b_rreset.clicked.connect(self.robot_reset_clicked)
        g.addWidget(self.b_rreset, 7, 0, 1, 4)
        self.lbl = QtWidgets.QLabel('Chưa chạy.')
        self.lbl.setWordWrap(True)
        self.lbl.setStyleSheet(GREY)
        g.addWidget(self.lbl, 8, 0, 1, 4)
        self.sp.valueChanged.connect(self._sp_changed)
        self.slider.valueChanged.connect(lambda v: self.sp.setValue(v))
        self._sp_changed(self.sp.value())
        self.box = box
        collapsible(box, key='spintest')
        return box

    # ------------------------------------------------------------------ tien ich ----
    def active(self):
        return self.sess is not None and self.sess.is_alive()

    def real_active(self):
        return self.active() and self.real_session

    def _alarm(self, text):
        self.lbl.setText('⛔ ' + text)
        self.lbl.setStyleSheet(RED)
        QtWidgets.QApplication.beep()
        self.win.status.showMessage('Spindle: ' + text, 8000)

    def _units(self, rpm):
        return self.cfg.spindle.rpm_to_units_s(rpm)

    def _sp_changed(self, v):
        self.slider.blockSignals(True)
        self.slider.setValue(int(v))
        self.slider.blockSignals(False)
        self.lbl_units.setText(f'= {self._units(v):,} đơn vị/s lệnh QD75MH4 (1 vòng = {self.cfg.spindle.units_per_rev} đơn vị)')
        self._refresh()

    def _refresh(self):
        on = self.active()
        self.b_run.setEnabled(self.sp.value() > 0)
        self.b_run.setText('↻ Đổi tốc độ (dừng rồi chạy lại)' if on else '▶ Chạy')
        self.chk_real.setEnabled(not on)
        self.b_stop.setEnabled(True)                                  # luon bam duoc, ke ca khi dang khoa cac nut khac

    def _real_toggled(self, on):
        if on:
            jp = getattr(self.p, 'jogp', None)
            if self.p.live or (jp is not None and jp.chk_real.isChecked()):
                self.chk_real.blockSignals(True)
                self.chk_real.setChecked(False)
                self.chk_real.blockSignals(False)
                return self._alarm('"Theo dõi PLC thật" / "JOG tọa độ PLC thật" đang giữ kết nối MC: tắt nó trước (PLC chỉ cho 1 kết nối).')
        self.win.set_badge('SPINDLE: PLC THẬT' if on else 'MÔ PHỎNG (không nối PLC)', '#c62828' if on else '#2f6fd1')

    # ------------------------------------------------------------------ mo ket noi ----
    def _open_fake(self):
        from fake_plc import FakeLink
        from plc_job import Link
        fl = FakeLink(self.p.drive, variant='st')

        def sleep(s):                                                 # gia lap chay theo thoi gian that de GUI nhin thay
            fl.sleep(s)
            time.sleep(s)
        return Link(fl.mc, self.p.drive, sleep=sleep, now=lambda: fl.t), (lambda: None)

    def _open_real(self):
        from plc_comm import QPlc
        from plc_job import Link
        plc = QPlc()
        plc.connect()
        return Link(plc.plc, self.p.drive), plc.close

    def _start_session(self, rpm=None, reset=False):
        real = self.chk_real.isChecked()
        if real:
            jp = getattr(self.p, 'jogp', None)
            if self.p.live or (jp is not None and jp._busy()):
                return self._alarm('đang giữ kết nối MC bởi chế độ theo dõi / JOG: tắt nó trước (PLC chỉ cho 1 kết nối).')
        ss = _imports()
        self.sess = ss.SpindleSession(self._open_real if real else self._open_fake, self.cfg)
        self.real_session = real
        if reset:
            self.sess.request_reset()
        elif rpm is not None:
            self.sess.request_run(rpm)
        self.sess.start()
        self.timer.start(100)
        self._refresh()
        self.lbl.setText('Đang nối PLC thật...' if real else 'Mô phỏng: đang khởi động PLC giả...')
        self.lbl.setStyleSheet(RED if real else GREY)

    def _confirm(self, rpm):
        txt, ok = QtWidgets.QInputDialog.getText(
            self.win, 'XÁC NHẬN QUAY SPINDLE THẬT',
            f'Spindle THẬT sẽ quay THUẬN {rpm:g} v/ph ({self._units(rpm):,} đơn vị/s).\n'
            'Mũi khoan / ống kẹp đã siết, che chắn, không ai chạm vào trục, tay đặt cạnh nút dừng khẩn.\n'
            'Lần đầu nên chạy KHÔNG gắn mũi khoan và tăng dần tốc độ. Gõ XAC NHAN để chạy:')
        return ok and txt.strip() == 'XAC NHAN'

    # ------------------------------------------------------------------ nut ----
    def run_clicked(self):
        rpm = float(self.sp.value())
        if rpm <= 0:
            return
        if rpm > self.max_rpm:
            return self._alarm(f'{rpm:g} v/ph vượt spindle.max_rpm = {self.max_rpm:g}.')
        real = self.real_session if self.active() else self.chk_real.isChecked()
        if real and (not self.active() or rpm > self.confirmed_rpm):
            if not self._confirm(rpm):
                self.lbl.setText('Đã hủy (không gõ XAC NHAN).')
                self.lbl.setStyleSheet(GREY)
                return
            self.confirmed_rpm = rpm
        if self.active():
            self.sess.request_run(rpm)
            self.lbl.setText(f'Gửi lệnh đổi tốc độ → {rpm:g} v/ph (dừng rồi chạy lại)...')
        else:
            self.confirmed_rpm = rpm if real else 0.0
            self._start_session(rpm=rpm)

    def stop_clicked(self):
        if self.active():
            self.sess.request_stop()
            self.lbl.setText('Đang dừng spindle, chờ dừng hẳn rồi ngắt kết nối...')
            self.lbl.setStyleSheet(AMBER)
        else:
            self.lbl.setText('Spindle đang không được GUI điều khiển (không có phiên). Nếu nó vẫn quay: dùng nút dừng khẩn.')
            self.lbl.setStyleSheet(AMBER)

    def reset_clicked(self):
        if self.active():
            self.sess.request_reset()
            return
        if self.chk_real.isChecked() and not self._confirm_reset():
            return
        self._start_session(reset=True)

    def _confirm_reset(self):
        txt, ok = QtWidgets.QInputDialog.getText(self.win, 'RESET LỖI SPINDLE THẬT',
                                                 'Gửi RESET tới 08_P_SPINDLE trên PLC THẬT. Gõ XAC NHAN để chạy:')
        return ok and txt.strip() == 'XAC NHAN'

    # ------------------------------------------------------------------ reset robot ----
    def robot_reset_clicked(self):
        if self.rr_thread is not None and self.rr_thread.is_alive():
            return
        if self.active():
            return self._alarm('đang có phiên spindle giữ kết nối PLC: bấm ■ DỪNG trước (PLC chỉ cho 1 kết nối MC).')
        real = self.chk_real.isChecked()
        if real:
            jp = getattr(self.p, 'jogp', None)
            if self.p.live or (jp is not None and jp._busy()):
                return self._alarm('đang giữ kết nối MC bởi chế độ theo dõi / JOG: tắt nó trước (PLC chỉ cho 1 kết nối).')
            txt, ok = QtWidgets.QInputDialog.getText(
                self.win, 'RESET ROBOT TRÊN PLC THẬT',
                'Gửi 1 lệnh RESET robot (D320 = 4) tới PLC THẬT để xóa chốt lỗi E-stop / cửa / alarm / M139. Không chuyển động trục.\n'
                'Chỉ làm khi nguyên nhân đã hết (M110, M111 đã ép = 1). Gõ XAC NHAN để gửi:')
            if not (ok and txt.strip() == 'XAC NHAN'):
                self.lbl.setText('Đã hủy (không gõ XAC NHAN).')
                self.lbl.setStyleSheet(GREY)
                return
        rr = _robot_reset()
        opener = self._open_real if real else self._open_fake
        out = {'done': False, 'res': None, 'err': None}

        def work():
            close = None
            try:
                link, close = opener()
                out['res'] = rr.reset_robot(link)
            except Exception as e:                                    # noqa: BLE001
                out['err'] = f'{type(e).__name__}: {e}'
            finally:
                try:
                    if close:
                        close()
                except Exception:                                     # noqa: BLE001
                    pass
                out['done'] = True
        self.rr_out, self.rr_real = out, real
        self.rr_thread = threading.Thread(target=work, daemon=True)
        self.rr_thread.start()
        self.b_rreset.setEnabled(False)
        self.lbl.setText('Đang nối PLC thật và gửi RESET robot...' if real else 'Mô phỏng: gửi RESET robot tới PLC giả...')
        self.lbl.setStyleSheet(RED if real else GREY)
        self.rr_timer.start(100)

    def _rr_poll(self):
        out = self.rr_out
        if out is None or not out['done']:
            return
        self.rr_timer.stop()
        self.b_rreset.setEnabled(True)
        src = 'PLC THẬT' if self.rr_real else 'MÔ PHỎNG'
        if out['err']:
            self.lbl.setText(f'[{src}] LỖI khi reset robot: {out["err"]}')
            self.lbl.setStyleSheet(RED)
            return
        res = out['res']
        rr = _robot_reset()
        self.lbl.setText(f'[{src}] {res["msg"]}\n' + rr.format_state(res['after']))
        self.lbl.setStyleSheet(GREEN if res['ok'] else RED)

    # ------------------------------------------------------------------ cap nhat ----
    def _tick(self):
        s = self.sess.snapshot() if self.sess is not None else None
        if s is None:
            self.timer.stop()
            return
        src = 'PLC THẬT' if self.real_session else 'MÔ PHỎNG'
        parts = [f'[{src}] {s["msg"]}']
        if s['connected']:
            parts.append(f'Trạng thái: {s["state_txt"] or "?"}')
            if s.get('servo') is not None:
                parts.append(f'Servo (Md.26): {s["servo_txt"]}')
            if s.get('servo') in (20, 21):
                parts.append('⚠ SERVO CHƯA ON / MẤT SERVO: spindle không được giữ (phanh luôn nhả), PLC từ chối lệnh quay (lý do 15). '
                             'Kiểm M100, X020, nguồn mạch chính servo.')
            elif s.get('need_align'):
                parts.append('⚠ Servo vừa OFF → ON: góc spindle chưa đáng tin, PLC coi là CHƯA CĂN (khóa vào gá). Chạy ALIGN lại trước khi hạ vào gá.')
            if s['plc_units_s'] is not None:
                parts.append(f'PLC đang giữ tốc độ lệnh {s["plc_units_s"]:,} đơn vị/s')
            if s['angle'] is not None:
                parts.append(f'góc {s["angle"] * 360.0 / self.cfg.spindle.units_per_rev:.1f}°')
        if s['why']:
            parts.append(f'PLC từ chối lần gần nhất: lý do {s["why"]} - {s["why_txt"]}')
        if s['error']:
            parts.append('LỖI: ' + str(s['error']))
        self.lbl.setText('\n'.join(parts))
        bad = bool(s['error']) or s['state'] == 9 or s['stopped_ok'] is False
        warn = s['connected'] and (s.get('servo') in (20, 21) or bool(s.get('need_align')))
        self.lbl.setStyleSheet(RED if bad else (AMBER if warn else (GREEN if s['state'] in (1, 2) else GREY)))
        if s['done']:
            self.timer.stop()
            self.sess = None
            self.real_session = False
            self.confirmed_rpm = 0.0
            self._refresh()

    def shutdown(self):
        """Dong cua so / thoat: neu con phien thi DUNG spindle roi ngat (cho toi 20 s)."""
        self.timer.stop()
        self.rr_timer.stop()
        if self.rr_thread is not None and self.rr_thread.is_alive():
            self.rr_thread.join(5.0)
        if self.sess is not None and self.sess.is_alive():
            self.sess.request_stop()
            self.sess.join(20.0)
