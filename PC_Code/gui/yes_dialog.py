"""Hop thoai xac nhan chay THAT dung chung cho GUI: noi dung + cac o tick bat buoc + nut "yes" (thay o go 'XAC NHAN' cu).
Nut yes chi bat khi da tick het; Huy / dong hop = khong chay. delay_s > 0: nut yes khoa them delay_s giay (dem nguoc).
"""
import time

from qtpy import QtCore, QtWidgets

TICK_HOME = 'Robot đang ở đúng vị trí bắt đầu (gốc / tư thế hiện tại trên màn hình)'
TICK_ESTOP = 'Tay đặt cạnh nút dừng khẩn, không ai trong vùng robot'


class YesDialog(QtWidgets.QDialog):
    def __init__(self, parent, title, text, checks=(TICK_HOME, TICK_ESTOP), delay_s=0.0, danger=True):
        super().__init__(parent)
        self.setWindowTitle(title)
        self.setMinimumWidth(460)
        v = QtWidgets.QVBoxLayout(self)
        if danger:
            hd = QtWidgets.QLabel('<b style="color:#b00020">MÁY THẬT</b>')
            v.addWidget(hd)
        lb = QtWidgets.QLabel(text)
        lb.setWordWrap(True)
        lb.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        v.addWidget(lb)
        self.cbs = []
        for t in checks:
            cb = QtWidgets.QCheckBox(t)
            cb.toggled.connect(self._upd)
            self.cbs.append(cb)
            v.addWidget(cb)
        self.lbl_wait = QtWidgets.QLabel('')
        self.lbl_wait.setStyleSheet('color:#b45309')
        v.addWidget(self.lbl_wait)
        row = QtWidgets.QHBoxLayout()
        row.addStretch(1)
        self.b_yes = QtWidgets.QPushButton('yes')
        self.b_yes.setStyleSheet('QPushButton:enabled { background:#b00020; color:white; font-weight:bold; padding:4px 18px }')
        self.b_no = QtWidgets.QPushButton('Hủy')
        self.b_no.setDefault(True)                              # Enter = Huy, khong phai yes
        self.b_yes.setAutoDefault(False)
        self.b_yes.clicked.connect(self.accept)
        self.b_no.clicked.connect(self.reject)
        row.addWidget(self.b_yes)
        row.addWidget(self.b_no)
        v.addLayout(row)
        self.t_end = time.monotonic() + float(delay_s)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._upd)
        if delay_s > 0:
            self.timer.start(200)
        self._upd()

    def _upd(self, *_):
        left = self.t_end - time.monotonic()
        self.lbl_wait.setText(f'Đọc kỹ, nút yes mở sau {left:.0f} s' if left > 0 else '')
        if left <= 0:
            self.timer.stop()
        self.b_yes.setEnabled(left <= 0 and all(c.isChecked() for c in self.cbs))


def ask_yes(parent, title, text, checks=(TICK_HOME, TICK_ESTOP), delay_s=0.0):
    """-> True chi khi nguoi van hanh tick het va bam yes."""
    return YesDialog(parent, title, text, checks, delay_s).exec() == QtWidgets.QDialog.Accepted
