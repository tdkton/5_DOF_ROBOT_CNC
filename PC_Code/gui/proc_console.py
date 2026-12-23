"""Chay CLI (calib.py, tool_cycle_run.py) nhu tien trinh con, noi stdin/stdout voi GUI. Dung chung cho tab CALIBRATION va VAN HANH.

An toan (giu nguyen kiem tra cua CLI, GUI chi la ban phim):
  - Che do THAT: truoc khi chay, nguoi van hanh tick xac nhan (robot o HOME, tay canh E-stop); GUI tat moi ket noi MC cua chinh no
    (Theo doi PLC, JOG that, Spindle that) va bat 'Nhan tu ptp_list' (UDP 5599) de khung 3D theo robot that.
  - CLI tu kiem override_max, --confirm-home, precheck PLC; cau XAC NHAN do nguoi van hanh GO (GUI khong tu gui, khong dung --yes).
  - THOAT / STOP gui qua stdin. Dong GUI / mat tien trinh -> het stdin -> CLI huy (dung spindle + 4 truc, khong ve home).
"""
import sys

from qtpy import QtCore, QtGui, QtWidgets

RUNNERS = []                                                    # moi ProcConsole dang ton tai (kiem 'dang chay that')


def real_busy():
    return any(r.running() and r.real for r in RUNNERS)


def any_busy():
    return any(r.running() for r in RUNNERS)


class ConfirmRealDialog(QtWidgets.QDialog):
    """Hop thoai truoc khi chay THAT: phai tick moi muc moi bat duoc nut chay."""

    def __init__(self, parent, title, lines, cmd):
        super().__init__(parent)
        self.setWindowTitle(title)
        v = QtWidgets.QVBoxLayout(self)
        hd = QtWidgets.QLabel('<b style="color:#b00020">CHẠY TRÊN MÁY THẬT</b>')
        v.addWidget(hd)
        ed = QtWidgets.QPlainTextEdit(cmd)
        ed.setReadOnly(True)
        ed.setMaximumHeight(60)
        ed.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont))
        v.addWidget(ed)
        self.cbs = []
        for t in lines:
            cb = QtWidgets.QCheckBox(t)
            cb.toggled.connect(self._upd)
            self.cbs.append(cb)
            v.addWidget(cb)
        bb = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Ok | QtWidgets.QDialogButtonBox.Cancel)
        self.ok = bb.button(QtWidgets.QDialogButtonBox.Ok)
        self.ok.setText('Chạy THẬT')
        self.ok.setEnabled(False)
        bb.accepted.connect(self.accept)
        bb.rejected.connect(self.reject)
        v.addWidget(bb)

    def _upd(self, *_):
        self.ok.setEnabled(all(c.isChecked() for c in self.cbs))


def plc_blocked(win):
    """Ly do khong duoc chay THAT (chi kiem, khong doi gi) hoac ''."""
    ps = getattr(win, 'pulse', None)
    sp_ = getattr(ps, 'spinp', None) if ps is not None else None
    if sp_ is not None and sp_.real_active():
        return 'Đang test spindle THẬT (giữ kết nối MC): bấm DỪNG ở VẬN HÀNH > Spindle trước.'
    return ''


def free_plc_for_cli(win):
    """Tat moi ket noi MC cua GUI, bat nhan xung UDP tu CLI. -> (ok, ly do)."""
    ps = getattr(win, 'pulse', None)
    if ps is None or not hasattr(ps, 'b_live'):
        return True, ''
    sp_ = getattr(ps, 'spinp', None)
    if sp_ is not None and sp_.real_active():
        return False, 'Đang test spindle THẬT (giữ kết nối MC): bấm DỪNG ở VẬN HÀNH > Spindle trước.'
    if sp_ is not None and sp_.chk_real.isChecked():
        sp_.chk_real.setChecked(False)
    jp = getattr(ps, 'jogp', None)
    if jp is not None and jp.chk_real.isChecked():
        jp.chk_real.setChecked(False)
    if ps.b_live.isChecked():
        ps.b_live.setChecked(False)
    if not ps.b_udp.isChecked():
        ps.b_udp.setChecked(True)                               # khung 3D theo xung CLI gui sang (UDP 127.0.0.1:5599)
    return True, ''


class ProcConsole(QtCore.QObject):
    line = QtCore.Signal(str)
    finished = QtCore.Signal(int)
    state = QtCore.Signal(bool)                                 # True = dang chay

    def __init__(self, win, log_widget, cwd):
        super().__init__(win)
        self.win, self.log, self.cwd = win, log_widget, str(cwd)
        self.proc, self.real, self._buf = None, False, ''
        RUNNERS.append(self)

    def running(self):
        return self.proc is not None

    def say(self, s):
        self.log.appendPlainText(s)
        self.log.verticalScrollBar().setValue(self.log.verticalScrollBar().maximum())

    def start(self, script, args, real):
        if any_busy():
            self.say('Đang có một tiến trình khác chạy (CALIBRATION / VẬN HÀNH): chờ xong hoặc THOÁT trước.')
            return False
        self.real = bool(real)
        self._buf = ''
        self.say(('=== THẬT: ' if real else '--- giả lập: ') + ' '.join([script.name] + args))
        self.proc = QtCore.QProcess(self)
        env = QtCore.QProcessEnvironment.systemEnvironment()
        env.insert('PYTHONIOENCODING', 'utf-8')
        env.insert('PYTHONUNBUFFERED', '1')
        self.proc.setProcessEnvironment(env)
        self.proc.setWorkingDirectory(self.cwd)
        self.proc.setProcessChannelMode(QtCore.QProcess.MergedChannels)
        self.proc.readyReadStandardOutput.connect(self._read)
        self.proc.finished.connect(self._done)
        self.win.hold_tab = True                                # tab XEM TRUOC khong tu nhay sang (giu man hinh lenh)
        pv = getattr(self.win, 'preview', None)
        self._pv_m0 = pv.io.mtime_ns() if pv is not None else None   # moc file xem truoc: xong gia lap thi mo quy dao moi
        self.proc.start(sys.executable, ['-u', str(script)] + args)
        self.state.emit(True)
        return True

    def send(self, text):
        if self.proc is None:
            self.say('(chưa có tiến trình đang chạy)')
            return
        self.say(f'>> {text}')
        self.proc.write((text + '\n').encode('utf-8'))

    def stop_now(self):
        """THOAT / STOP: CLI dung spindle + 4 truc, khong ve home."""
        if self.proc is not None:
            self.send('THOAT')

    def _read(self):
        txt = self._buf + bytes(self.proc.readAllStandardOutput()).decode('utf-8', 'replace')
        parts = txt.split('\n')
        self._buf = parts.pop()                                 # dong chua xong (vd cau hoi input() khong xuong dong)
        for ln in parts:
            ln = ln.rstrip('\r')
            self.say(ln)
            self.line.emit(ln)
        if self._buf.rstrip().endswith('XAC NHAN:') or self._buf.rstrip().endswith('XAC NHAN de tiep tuc:'):
            prompt, self._buf = self._buf, ''
            self.say(prompt)
            self._ask_confirm(prompt)

    def _ask_confirm(self, prompt):
        txt, ok = QtWidgets.QInputDialog.getText(
            self.win, 'XÁC NHẬN chạy THẬT',
            prompt.strip()[-1500:] + '\n\nGõ đúng XAC NHAN để chạy (bỏ trống / Cancel = không chạy):')
        self.send(txt.strip() if ok else '')

    def _done(self, code, _status=None):
        if self._buf:
            self.say(self._buf)
            self._buf = ''
        self.say(f'--- kết thúc, mã thoát {code} ---')
        was_real = self.real
        self.proc = None
        self.real = False
        self.win.hold_tab = False
        self.state.emit(False)
        self.finished.emit(int(code))
        pv = getattr(self.win, 'preview', None)
        if not was_real and pv is not None and pv.show_if_new(getattr(self, '_pv_m0', None)):
            self.say('→ Quỹ đạo giả lập mới nhất đã mở ở tab XEM TRƯỚC (và vẽ vết mũi dao).')

    def shutdown(self, timeout_ms=6000):
        """Dong GUI: gui THOAT, dong stdin (CLI huy), cho; chi kill neu khong thoat."""
        if self.proc is None:
            return
        try:
            self.proc.write(b'THOAT\n')
            self.proc.closeWriteChannel()
            if not self.proc.waitForFinished(timeout_ms):
                self.proc.kill()
                self.proc.waitForFinished(2000)
        except RuntimeError:
            pass
