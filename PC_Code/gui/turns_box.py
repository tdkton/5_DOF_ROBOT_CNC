"""O dat so vong siet ren khi nap cua LO DANG CHON (rieng G1..G4). Nha = siet + 0,5 lam tron LEN vong nguyen (ToolChange.thread).
Nut Luu ghi config.yaml tool_change.load_turns qua calibration/ap_dung.py. Khong noi PLC.
Dong 2: cach siet (theo so vong / theo torque) + nguong torque, dung chung 4 lo; nha luon theo so vong."""
from qtpy import QtWidgets

from gui.point_calib_panel import _ap_dung
from gui.proc_console import any_busy


class TurnsBox(QtWidgets.QWidget):
    def __init__(self, win, on_change):
        super().__init__()
        self.win, self.on_change, self.k, self.y = win, on_change, None, None
        self.saved = None
        v = QtWidgets.QVBoxLayout(self)
        v.setContentsMargins(0, 0, 0, 0)
        h = QtWidgets.QHBoxLayout()
        v.addLayout(h)
        self.lbl = QtWidgets.QLabel()
        self.sp = QtWidgets.QDoubleSpinBox()
        self.sp.setRange(1.0, 11.0)
        self.sp.setDecimals(1)
        self.sp.setSingleStep(0.1)
        self.sp.setSuffix(' vòng')
        self.sp.setToolTip('Số vòng siết ren khi nạp, riêng cho lỗ đang chọn; dùng cho cả Thay khoan và Khoan.\n'
                           'Nhả = siết + 0,5, làm tròn LÊN số nguyên (PLC chỉ xoay ngược được số vòng nguyên).')
        self.b = QtWidgets.QPushButton('Lưu')
        self.b.clicked.connect(lambda *_: self.save())
        self.sp.valueChanged.connect(lambda *_: self._show())
        self.info = QtWidgets.QLabel()
        self.info.setWordWrap(True)
        for x in (self.lbl, self.sp, self.b, self.info):
            h.addWidget(x, 1 if x is self.info else 0)
        h2 = QtWidgets.QHBoxLayout()
        v.addLayout(h2)
        self.cb_mode = QtWidgets.QComboBox()
        self.cb_mode.addItem('Đủ số vòng', 'turns')
        self.cb_mode.addItem('Theo torque', 'torque')
        self.cb_mode.setToolTip('Theo torque: quay tới khi chạm giới hạn torque rồi dừng (khoảng vòng cho phép ghi ở dòng bên cạnh).\n'
                                'Cần nạp 08_P_SPINDLE bản mới vào PLC. Nhả vẫn theo số vòng.')
        self.sp_tq = QtWidgets.QSpinBox()
        self.sp_tq.setRange(1, 100)
        self.sp_tq.setSingleStep(5)
        self.sp_tq.setSuffix(' % torque')
        self.sp_tq.setToolTip('% torque định mức của motor spindle. Chưa đo trên máy: bắt đầu thấp, tăng mỗi lần 5 %.')
        self.b_tq = QtWidgets.QPushButton('Lưu')
        self.b_tq.clicked.connect(lambda *_: self.save_mode())
        self.cb_mode.currentIndexChanged.connect(lambda *_: self._show())
        self.sp_tq.valueChanged.connect(lambda *_: self._show())
        self.info2 = QtWidgets.QLabel()
        self.info2.setWordWrap(True)
        for x in (QtWidgets.QLabel('Cách siết (cả 4 lỗ):'), self.cb_mode, self.sp_tq, self.b_tq, self.info2):
            h2.addWidget(x, 1 if x is self.info2 else 0)
        self.saved_mode = None

    def refresh(self, k):
        """Doc config.yaml; giu so dang sua do neu van cung lo va so trong file khong doi."""
        try:
            from robot import yaml_cfg
            self.y = yaml_cfg.load().tool_change
            new = (k, self.y.load_turns[k])
        except Exception as e:                                   # noqa: BLE001
            self.y, self.saved, self.saved_mode = None, None, None
            self.info.setText(f'Không đọc được config.yaml: {e}')
            self.sp.setEnabled(False)
            self.b.setEnabled(False)
            return
        self.sp.setEnabled(True)
        if new != (self.k, self.saved):
            self.k, self.saved = new
            self.sp.setValue(self.saved)
        m = (self.y.tighten_mode, int(self.y.tighten_torque_pct))
        if m != self.saved_mode:
            self.saved_mode = m
            self.cb_mode.setCurrentIndex(self.cb_mode.findData(m[0]))
            self.sp_tq.setValue(m[1])
        self._show()

    def dirty(self):
        return self.dirty_turns() or self.dirty_mode()

    def dirty_turns(self):
        return self.saved is not None and round(self.sp.value() * 10) != round(self.saved * 10)

    def dirty_mode(self):
        return self.saved_mode is not None and (self.cb_mode.currentData(), self.sp_tq.value()) != self.saved_mode

    def _show(self):
        if self.y is None:
            return
        from dataclasses import replace
        t = list(self.y.load_turns)
        t[self.k] = self.sp.value()
        rel = replace(self.y, load_turns=t).thread(self.k)[2]
        self.lbl.setText(f'Siết ren G{self.k + 1}:')
        self.b.setEnabled(self.dirty_turns())
        tq = self.cb_mode.currentData() == 'torque'
        lo, hi = replace(self.y, load_turns=t).tighten_window(self.k)
        self.sp_tq.setEnabled(tq)
        self.b_tq.setEnabled(self.dirty_mode())
        self.info2.setText((f'→ G{self.k + 1}: phải chạm torque trong {lo:g}–{hi:g} vòng, ngoài khoảng thì báo lỗi, không nhấc' if tq else '→ quay đủ số vòng ở trên')
                           + ('  · CHƯA LƯU' if self.dirty_mode() else ''))
        self.info2.setStyleSheet('color: #b00020; font-weight: bold' if self.dirty_mode() else '')
        self.info.setText(f'→ nhả {rel} vòng' + ('  · CHƯA LƯU' if self.dirty_turns() else '') + '\nĐang dùng: '
                          + ' · '.join(f'G{i + 1} {x:g}' for i, x in enumerate(self.y.load_turns)))
        self.info.setStyleSheet('color: #b00020; font-weight: bold' if self.dirty_turns() else '')

    def save(self):
        warn = lambda m: QtWidgets.QMessageBox.warning(self.win, 'Số vòng siết ren', m)   # noqa: E731
        if not self.dirty_turns():
            return
        if any_busy():
            warn('Đang có tiến trình chạy: kết thúc phiên trước.')
            return
        g, held = self.k + 1, self.win.gate.held
        if held is None or held == g:                            # goc can luc nha + so vong nha tinh theo so MOI, mui nap theo so CU
            warn(('Chưa rõ mũi đang gắn.' if held is None else f'Mũi G{g} đang gắn trên spindle.')
                 + f' Đổi số vòng của G{g} lúc này thì lần nhả tới căn sai góc (lục giác không khớp lỗ gá) và xoay sai số vòng.\n'
                   'Trả mũi về gá trước (hoặc chọn đúng "Mũi đang gắn" ở đầu tab) rồi mới đổi.')
            return
        try:
            _ap_dung().write_turns(self.k, self.sp.value())
        except Exception as e:                                   # noqa: BLE001
            warn(f'Không đổi được: {e}')
            return
        self._saved()

    def save_mode(self):
        warn = lambda m: QtWidgets.QMessageBox.warning(self.win, 'Cách siết ren', m)      # noqa: E731
        if not self.dirty_mode():
            return
        if any_busy():
            warn('Đang có tiến trình chạy: kết thúc phiên trước.')
            return
        try:
            _ap_dung().write_tighten(self.cb_mode.currentData(), self.sp_tq.value())
        except Exception as e:                                   # noqa: BLE001
            warn(f'Không đổi được: {e}')
            return
        self._saved()

    def _saved(self):
        self.on_change()
        for nm in ('toolp', 'toolp_sim'):
            p = getattr(self.win, nm, None)
            if p is not None:
                p.refresh_points()
