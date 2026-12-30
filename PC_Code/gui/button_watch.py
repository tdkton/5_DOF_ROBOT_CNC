"""Nghe nut RESET cung (QD75D4 DOG, chuong trinh PLC co D380 / D381, 2026-12-28).

PLC: giu RESET 2 s -> xoa loi -> tang bo dem D381. PLC KHONG tu chay ve goc. O day: bo dem tang -> rut thang roi ve HOME, KHONG hoi yes
(yeu cau nguoi van hanh 2026-12-28: giu nut 2 s = dong y). retract.refuse + kiem va cham van tu choi khi con loi / D325 khac 3 / D520 = 1.
Dung chung ket noi "Theo dõi PLC thật" (PLC chi cho 1 ket noi MC). Bat o "Nghe nút RESET" -> GUI tu noi lai Theo doi PLC khi ranh.
Lenh THAT bi dung / loi -> arm(): tu nghe, nguoi van hanh chi can giu RESET; ve HOME xong thi tu thoi nghe.
Gia tri dau tien sau moi lan noi = moc, nen yeu cau cu khong bao gio duoc chay lai.
"""
import time

from qtpy import QtCore, QtWidgets

from .widgets import settings

RETRY_S = 10            # noi loi: cho truoc khi thu lai (moi lan thu co the chan GUI ~0,5 s)
STALE_S = 3             # mat du lieu qua lau -> lay lai moc: khong bao gio chay ve HOME tre sau khi da buong nut
SIM_S = 60              # JOG MO PHONG vua bam: tam thoi nghe bao lau (theo doi PLC se keo khung 3D ve robot that)
KEY = 'reset_listen'    # QSettings: o "Nghe nút RESET", mac dinh BAT
IDLE_S = 2              # ranh lien tuc bao lau moi noi lai sau khi chay xong


def button_text(st):
    """D380 -> chu trang thai 3 nut."""
    if st < 100:
        return 'PLC chưa có chương trình 3 nút'
    b = st - 100
    return ' · '.join(f'{n} {"NHẤN" if b & m else "nhả"}' for n, m in (('STOP', 1), ('START', 2), ('RESET', 4)))


class ButtonWatch(QtCore.QObject):
    changed = QtCore.Signal(str, bool)                          # (chu trang thai, dang nghe)

    def __init__(self, win):
        super().__init__(win)
        self.win, self.on, self.base, self.idle, self.wait = win, False, None, 0, 0
        self.t_feed = self.t_sim = 0.0
        self.auto = False                                       # True: GUI tu bat (arm), khong phai nguoi tich o
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._tick)

    def set_on(self, on):
        self.on, self.auto, self.idle, self.wait = bool(on), False, IDLE_S, 0
        self.timer.start(1000) if on else self.timer.stop()
        self.changed.emit('đang nối PLC…' if on else '', False)
        if on:
            self._tick()

    def user_toggled(self, on):
        """Nguoi van hanh tich / bo o: nho cho lan mo GUI sau."""
        settings().setValue(KEY, int(on))
        if not on:
            self.release()                                      # khong thi khung 3D ket o vi tri that, khong ve mo phong duoc
        self.set_on(on)

    def restore(self):
        """main.py goi khi mo GUI (bai thu khong goi nen khong tu noi PLC)."""
        if int(settings().value(KEY, 1)):
            self.set_on(True)

    def sim_jog(self):
        """JOG / Dua robot toi o che do MO PHONG: nha ket noi, tam thoi nghe SIM_S."""
        self.release()
        self.t_sim = time.perf_counter()

    def arm(self):
        """Lenh THAT vua dung / loi: tat o JOG that (dang chiem cho ket noi MC) va tu nghe nut RESET. Chi doc PLC, khong chay gi."""
        from gui import proc_console
        jp = getattr(self.win.pulse, 'jogp', None)
        if proc_console.any_busy() or (jp is not None and jp._busy()):
            return
        if jp is not None and jp.chk_real.isChecked():
            jp.chk_real.setChecked(False)
        self.t_sim = 0.0
        auto = self.auto or not self.on
        self.set_on(True)
        self.auto = auto
        self._tick()                                            # tab XEM TRUOC chi duoc nghe khi auto
        self.win.status.showMessage('Robot đã dừng: nhả nút STOP, rồi giữ nút RESET 2 giây để xóa lỗi: robot TỰ rút lên và về HOME.', 20000)

    def home_done(self):
        """Da ve HOME: thoi nghe neu GUI tu bat (tra khung 3D va ket noi MC)."""
        if self.auto:
            self.set_on(False)

    def release(self):
        """Nguoi van hanh can ket noi MC (JOG / spindle that, xac nhan goc): nha ket noi neu dang giu de nghe nut."""
        ps = self.win.pulse
        if self.on and ps.live and 'plc' in ps.live:
            ps.b_live.setChecked(False)
        self.idle = 0

    def connected(self):
        """pulse_sim vua noi: bo moc cu."""
        self.base = None

    def _why_busy(self):
        from gui import proc_console
        w = self.win
        ps, jp, sp = w.pulse, getattr(w.pulse, 'jogp', None), getattr(w.pulse, 'spinp', None)
        if proc_console.any_busy() or w.gate.pending is not None:
            return 'đang có lệnh chạy'
        if QtWidgets.QApplication.activeModalWidget() is not None:       # hop thoai (xac nhan goc, reset) sap dung ket noi MC
            return 'đang mở hộp thoại'
        if jp is not None and (jp.chk_real.isChecked() or jp._busy()):
            return 'JOG thật đang bật'
        if sp is not None and (sp.chk_real.isChecked() or sp.real_active()):
            return 'spindle thật đang bật'
        if ps.live and 'sock' in ps.live:
            return 'đang nhận UDP'
        if self.t_sim and time.perf_counter() - self.t_sim < SIM_S:
            return 'đang JOG mô phỏng (tự nghe lại sau 1 phút)'
        if w.tabs.currentIndex() not in ((1, 2, 3) if self.auto else (2, 3)):
            return 'chỉ nghe ở tab CALIBRATION / VẬN HÀNH'
        return ''

    def _tick(self):
        ps = self.win.pulse
        if ps.live and 'plc' in ps.live:
            self.idle = 0
            if not ps.timer.isActive():                         # nut khac goi pulse.stop(): vong doc bi tat ma ket noi con
                ps.timer.start(50)
            return
        why = self._why_busy()
        if why:
            self.idle = 0
            self.changed.emit(f'không nghe: {why}', False)
            return
        self.idle += 1
        self.wait = max(0, self.wait - 1)
        if self.idle < IDLE_S or self.wait:
            return
        ps.b_live.setChecked(True)
        if not ps.live:
            self.wait = RETRY_S
            self.changed.emit(f'không nối được PLC, thử lại sau {RETRY_S} s', False)

    def feed(self, st, count):
        """pulse_sim goi moi lan doc D380, D381 (theo doi PLC)."""
        now = time.perf_counter()
        old, self.base = (self.base if now - self.t_feed < STALE_S else None), int(count)
        self.t_feed = now
        if not self.on:
            return
        self.changed.emit(button_text(int(st)), int(st) >= 100)
        if old is not None and int(st) >= 100 and int(count) != old and int(count) != 0:
            QtCore.QTimer.singleShot(0, self.win.reset_button_home)     # ngoai vong doc: rut an toan se dong chinh ket noi nay
