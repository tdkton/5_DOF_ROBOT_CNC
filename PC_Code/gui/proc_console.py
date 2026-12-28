"""Chay script (calib.py, tool_cycle_run.py, drill_run.py) nhu tien trinh con AN (dong co chay), noi stdin/stdout voi GUI.
Dung chung cho tab CALIBRATION va VAN HANH. Nguoi van hanh khong thay lenh CLI: nhat ky ghi ten tac vu.

An toan (giu nguyen kiem tra cua script, GUI chi la ban phim):
  - Che do THAT: gui/real_gate.RealGate.before_start (D325 da biet, xac nhan lan dau phien khi tat xem truoc) roi GUI tat moi
    ket noi MC cua chinh no (Theo doi PLC, JOG that, Spindle that) va bat 'Nhan tu ptp_list' (UDP 5599) de khung 3D theo robot that.
  - Script tu kiem override_max, D325 / --confirm-home, precheck PLC, roi hoi 'yes' (plc_link/run_confirm.py). GUI KHONG tu
    them --confirm-home (xac nhan goc la nut rieng). Cau hoi 'yes' -> RealGate.request: bat xem truoc = khung CHO CHAY THAT
    (id quy dao phai trung id script vua in); tat = GUI tu tra loi sau khi da xac nhan lan dau trong phien.
  - THOAT / STOP gui qua stdin. Dong GUI / mat tien trinh -> het stdin -> CLI huy (dung spindle + 4 truc, khong ve home).
"""
import re
import sys

from qtpy import QtCore, QtWidgets

RUNNERS = []                                                    # moi ProcConsole dang ton tai (kiem 'dang chay that')
PV_ID = re.compile(r'XEM TRUOC: id (\S+)')                       # dong script in sau khi ghi quy dao xem truoc


def _is_prompt(buf):
    from robot import qd75_verify                               # noqa: F401  them plc_link/ vao sys.path
    import run_confirm
    return run_confirm.is_prompt(buf)


def real_busy():
    return any(r.running() and r.real for r in RUNNERS)


def any_busy():
    return any(r.running() for r in RUNNERS)


def plc_blocked(win):
    """Ly do khong duoc chay THAT (chi kiem, khong doi gi) hoac ''."""
    ps = getattr(win, 'pulse', None)
    sp_ = getattr(ps, 'spinp', None) if ps is not None else None
    if sp_ is not None and sp_.real_active():
        return 'Đang test spindle THẬT (giữ kết nối MC): bấm DỪNG ở VẬN HÀNH > JOG + Spindle trước.'
    return ''


def free_plc_for_cli(win):
    """Tat moi ket noi MC cua GUI, bat nhan xung UDP tu CLI. -> (ok, ly do)."""
    ps = getattr(win, 'pulse', None)
    if ps is None or not hasattr(ps, 'b_live'):
        return True, ''
    sp_ = getattr(ps, 'spinp', None)
    if sp_ is not None and sp_.real_active():
        return False, 'Đang test spindle THẬT (giữ kết nối MC): bấm DỪNG ở VẬN HÀNH > JOG + Spindle trước.'
    if sp_ is not None and sp_.chk_real.isChecked():
        sp_.chk_real.setChecked(False)
    jp = getattr(ps, 'jogp', None)
    if jp is not None and jp.chk_real.isChecked():
        jp.chk_real.setChecked(False)
    if ps.b_live.isChecked():
        ps.b_live.setChecked(False)
    if not ps.b_udp.isChecked():
        ps.b_udp.setChecked(True)                               # khung 3D theo xung CLI gui sang (UDP 127.0.0.1:5599)
        ps.udp_auto = ps.b_udp.isChecked()                      # GUI tu bat -> tu tat khi tien trinh xong (_done)
    return True, ''


def release_udp(win, auto_only=False):
    """Tat 'Nhan tu ptp_list' khi khong con tien trinh THAT nao: cong UDP nay KHONG giu ket noi MC, nhung con bat thi Xac nhan goc /
    Doc PLC / Reset / JOG that tuong ket noi dang ban. auto_only: chi tat neu do GUI tu bat."""
    ps = getattr(win, 'pulse', None)
    if ps is None or getattr(ps, 'b_udp', None) is None or real_busy():
        return
    if ps.b_udp.isChecked() and (getattr(ps, 'udp_auto', False) or not auto_only):
        ps.b_udp.setChecked(False)
    ps.udp_auto = False


class ProcConsole(QtCore.QObject):
    line = QtCore.Signal(str)
    finished = QtCore.Signal(int)
    state = QtCore.Signal(bool)                                 # True = dang chay

    def __init__(self, win, log_widget, cwd):
        super().__init__(win)
        self.win, self.log, self.cwd = win, log_widget, str(cwd)
        self.proc, self.real, self._buf = None, False, ''
        self.title, self.pv_id = '', None
        self.n_ask, self.yes_sent, self.held_end = 0, False, None
        self.force_ask = False                                  # True: moi cau hoi deu phai bam yes (rut an toan)
        self.auto_yes = False                                   # True: nut RESET cung (giu 2 s) = da dong y, chi chuoi rut -> HOME
        self.no_preview = False                                 # True: buoc khong co quy dao (nha khoa D520)
        self.keep_held = False                                  # True: tien trinh khong doi mui -> khong dong toi o 'Mui dang gan'
        RUNNERS.append(self)

    def running(self):
        return self.proc is not None

    def say(self, s):
        self.log.appendPlainText(s)
        self.log.verticalScrollBar().setValue(self.log.verticalScrollBar().maximum())

    def start(self, script, args, real, title=''):
        if any_busy():
            self.say('Đang có một tiến trình khác chạy (CALIBRATION / VẬN HÀNH): chờ xong hoặc THOÁT trước.')
            return False
        self.real = bool(real)
        self._buf = ''
        self.title = title or script.stem
        self.pv_id = None
        self.n_ask, self.yes_sent, self.held_end = 0, False, None
        self._log0 = self.log.blockCount()                       # nhat ky chay that chi lay dong cua lan nay
        self.say(('=== THẬT: ' if real else '--- giả lập: ') + self.title)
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
        if self.real:
            self.win.set_real_running(True, self.title)
        return True

    def send(self, text, note=''):
        if self.proc is None:
            self.say('(chưa có tiến trình đang chạy)')
            return
        self.say(f'>> {text or "(trống)"}{"  · " + note if note else ""}')
        self.proc.write((text + '\n').encode('utf-8'))

    def stop_now(self):
        """THOAT / STOP: CLI dung spindle + 4 truc, khong ve home. Tien trinh GIA LAP khong doc stdin -> tat han."""
        if self.proc is None:
            return
        if self.real:
            self.send('THOAT')
        else:
            self.say('>> dừng tiến trình giả lập')
            self.proc.kill()

    def _read(self):
        txt = self._buf + bytes(self.proc.readAllStandardOutput()).decode('utf-8', 'replace')
        parts = txt.split('\n')
        self._buf = parts.pop()                                 # dong chua xong (vd cau hoi input() khong xuong dong)
        for ln in parts:
            ln = ln.rstrip('\r')
            self.say(ln)
            self.line.emit(ln)
            m = PV_ID.search(ln)
            if m:
                self.pv_id = m.group(1)
            h = self._parse_held(ln)
            if h is not None:
                self.held_end = h
        if _is_prompt(self._buf):
            prompt, self._buf = self._buf, ''
            self.say(prompt)
            self._ask_confirm(prompt)

    @staticmethod
    def _parse_held(ln):
        import run_confirm
        return run_confirm.parse_held(ln)

    def _yes(self):
        self.yes_sent = True
        self.send('yes', 'người vận hành đồng ý (GUI)')

    def _ask_confirm(self, prompt):
        """Script hoi 'yes'. Chi tien trinh THAT moi duoc tra loi (gia lap khong bao gio hoi); quyet dinh o RealGate."""
        if not self.real:
            self.send('', 'tiến trình giả lập không được hỏi yes: trả lời trống')
            return
        pv_id, self.pv_id = self.pv_id, None                    # id chi dung cho DUNG cau hoi nay (lan sau phai co id moi)
        self.n_ask += 1
        if self.auto_yes:
            self.yes_sent = True
            self.send('yes', 'đồng ý bằng nút RESET cứng (giữ 2 giây)')
            return
        title, checks = self.title, None
        if self.n_ask > 1:                                       # giua phien (calib tung diem): robot KHONG o goc
            step = next((x for x in prompt.strip().splitlines() if x.strip()), '')
            title = f'{self.title} · {step.split(" Go yes")[0][:160]}'
            checks = ['Đã xem đường đi của bước này: không vướng gá / kẹp, vị trí robot đúng như trên màn hình']
        # huy = 'KHONG' (khac dong trong: KeyLine cua calib bo qua dong trong; ask_yes coi moi thu khac 'yes' la huy)
        self.win.gate.request(self, title, pv_id, prompt, on_yes=self._yes,
                              on_cancel=lambda: self.send('KHONG', 'hủy: không chạy'),
                              alive=self.running, checks=checks, force=self.force_ask, no_preview=self.no_preview)

    def _done(self, code, _status=None):
        if self._buf:
            self.say(self._buf)
            h = self._parse_held(self._buf)
            self.held_end = self.held_end if h is None else h
            self._buf = ''
        self.say(f'--- kết thúc, mã thoát {code} ---')
        was_real = self.real
        self.proc = None
        self.real = False
        self.win.hold_tab = False
        self.win.gate.drop(self)
        if was_real:
            self.win.set_real_running(False, self.title)
            release_udp(self.win, auto_only=True)
            lines = self.log.toPlainText().splitlines()[max(getattr(self, '_log0', 1) - 1, 0):]
            self.win.log_real_run(self.title, int(code), lines[-15:])
            if self.yes_sent and not self.keep_held:                                    # E6: chi tin dong 'MUI DANG GAN' script in; khong co -> chua ro
                self.win.gate.set_held(self.held_end, self.title)
        self.state.emit(False)
        self.finished.emit(int(code))
        pv = getattr(self.win, 'preview', None)
        if not was_real and pv is not None and pv.show_if_new(getattr(self, '_pv_m0', None)):
            self.say('→ Quỹ đạo giả lập mới nhất đã mở ở tab XEM TRƯỚC (và vẽ vết mũi khoan).')

    def shutdown(self, timeout_ms=6000):
        """Dong GUI: gui THOAT, dong stdin (CLI huy), cho; chi kill neu khong thoat."""
        if self.proc is None:
            return
        try:
            if not self.real:
                self.proc.kill()
                self.proc.waitForFinished(2000)
                return
            self.proc.write(b'THOAT\n')
            self.proc.closeWriteChannel()
            if not self.proc.waitForFinished(timeout_ms):
                self.proc.kill()
                self.proc.waitForFinished(2000)
        except RuntimeError:
            pass


def guard_step_box(cb, parent):
    """O "Tung buoc" cua lenh chay THAT: mac dinh TAT (2026-12-28 yeu cau nguoi van hanh); bam bat -> hoi xac nhan, tu choi thi tat lai."""
    cb.setChecked(False)

    def ask(on):                                                  # clicked: chi khi nguoi bam, khong phai setChecked
        if on and QtWidgets.QMessageBox.question(
                parent, 'Bật chạy từng bước?', 'Robot sẽ dừng trước MỖI bước và chờ bấm "Bước tiếp".\nBật chế độ từng bước?',
                QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No, QtWidgets.QMessageBox.No) != QtWidgets.QMessageBox.Yes:
            cb.setChecked(False)
    cb.clicked.connect(ask)
