"""Hop thoai "Rút an toàn" (F3, 2026-12-25): sau khi robot THAT dung giua chung (STOP / loi). 2 buoc, MOI buoc deu hoi yes ke ca khi
tat "Xem trước": (1) rut thang doc truc spindle, (2) PTP ve HOME. Logic + kiem tra o tools/retract.py; GUI chi la ban phim.
Khong gui RESET / CONFIRM, khong nha khoa D520."""
from pathlib import Path

from qtpy import QtCore, QtWidgets

from gui.proc_console import ProcConsole, free_plc_for_cli, plc_blocked

ROOT = Path(__file__).resolve().parents[1]
TOOL = ROOT / 'tools' / 'retract.py'
OVR = 0.2                               # rut cham; theo override chung neu thap hon


class RetractDialog(QtWidgets.QDialog):
    def __init__(self, win):
        super().__init__(win)
        self.win = win
        self.setWindowTitle('Rút an toàn sau khi dừng · PLC THẬT')
        self.resize(620, 460)
        v = QtWidgets.QVBoxLayout(self)
        t = QtWidgets.QLabel('Dùng khi robot thật <b>dừng giữa chừng</b>. Trước tiên nhìn robot và biết chắc vì sao nó dừng. '
                             'Nếu <b>đã va chạm</b> thì không dùng, gỡ bằng tay.<br>'
                             'Mỗi bước đều hỏi yes. Có lỗi chốt, chưa SẴN SÀNG (D325 ≠ 3) hoặc cụm gá còn khóa (D520 = 1) thì '
                             'chương trình từ chối, không ghi gì xuống PLC.')
        t.setWordWrap(True)
        v.addWidget(t)
        self.lbl_held = QtWidgets.QLabel()
        self.lbl_held.setWordWrap(True)
        v.addWidget(self.lbl_held)
        h = QtWidgets.QHBoxLayout()
        self.btns = []
        for text, step in (('Đọc trạng thái', 'check'), ('1. Rút thẳng ra…', 'lift'), ('2. Về HOME…', 'home')):
            b = QtWidgets.QPushButton(text)
            b.setAutoDefault(False)
            b.clicked.connect(lambda _=False, s=step: self.run(s))
            h.addWidget(b)
            self.btns.append(b)
        self.b_stop = QtWidgets.QPushButton('■ STOP (Esc)')
        self.b_stop.setAutoDefault(False)
        self.b_stop.setStyleSheet('QPushButton { background: #d50000; color: white; font-weight: bold; padding: 6px }'
                                  'QPushButton:disabled { background: #bbb }')
        self.b_stop.clicked.connect(lambda: self.con.stop_now())
        h.addWidget(self.b_stop)
        v.addLayout(h)
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        v.addWidget(self.log, 1)
        self.con = ProcConsole(win, self.log, ROOT)
        self.con.force_ask = True
        self.con.keep_held = True
        self.con.state.connect(self._state)
        win.gate.changed.connect(self._held)
        self._held()
        self._state(False)

    def _held(self):
        from gui.real_gate import held_text
        g = self.win.gate.held
        self.lbl_held.setText(f'Mũi đang gắn: <b>{held_text(g)}</b>' + (
            '. Chưa rõ thì chương trình rút theo mũi dài nhất. Biết chắc thì chọn ở ô "Mũi đang gắn" đầu tab.' if g is None else
            '. Sai thì chọn lại ở ô "Mũi đang gắn" đầu tab trước khi rút.'))

    def _state(self, on):
        for b in self.btns:
            b.setEnabled(not on)
        self.b_stop.setEnabled(on)

    def args(self, step):
        g = self.win.gate
        a = ['--step', step, '--stdin-keys', '--override', f'{min(OVR, g.override):g}']
        if g.held is not None:
            a += ['--held', str(g.held)]
        dp = getattr(self.win, 'drillp', None)
        if dp is not None:
            a += ['--ztop', f'{max(118.0, dp.sp_plate.value() + dp.sp_thick.value()):g}']
        return a

    def run(self, step):
        why = plc_blocked(self.win)
        if not why and getattr(self.win.pulse, 'jogp', None) is not None and self.win.pulse.jogp._busy():
            why = 'JOG đang chạy: chờ dừng hẳn.'
        if why:
            QtWidgets.QMessageBox.warning(self, 'Chưa chạy được', why)
            return
        ok, why = free_plc_for_cli(self.win)
        if not ok:
            QtWidgets.QMessageBox.warning(self, 'Chưa chạy được', why)
            return
        self.win.gate.task_lines = ['Đã nhìn robot: không va chạm, đường rút không vướng, không ai trong vùng robot']
        self.con.start(TOOL, self.args(step) + ['--real'], real=True,
                       title={'check': 'Đọc trạng thái (rút an toàn)', 'lift': 'Rút thẳng ra', 'home': 'Rút: về HOME'}[step])

    def reject(self):                                       # Esc trong hop thoai = DUNG, khong phai dong hop khi dang chay
        if self.con.running():
            self.win.stop_all_real()
            return
        super().reject()

    def closeEvent(self, e):
        if self.con.running():
            e.ignore()
            return
        super().closeEvent(e)
