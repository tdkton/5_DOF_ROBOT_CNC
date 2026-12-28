"""Tab "CAMERA": console chon camera de xem rieng trong luc van hanh, chay quy trinh khoan tu dong (mo phong), luu anh + nhat ky.

Chi MO PHONG: anh la anh ve (robot/sim_camera.py, thong so camera la GIA DINH kieu Rapoo C260), khong noi PLC, khong noi camera that.
Viec nang (render + nhan dang + lap ke hoach) chay trong TIEN TRINH CON (plc_link/drill_job.py, tools/camera_shot.py) de khong lam do
GUI va khong dung OpenGL off-screen chung voi khung 3D. GUI doc logs/<thoi gian>_*/events.jsonl de hien anh moi.
Tab VAN HANH (gui/operate.py) cung ghi vao nhat ky qua attach_log() khi bat "nhan dang anh".
"""
import json
import os
import sys
from pathlib import Path

from qtpy import QtCore, QtGui, QtWidgets
from robot.config import N_SLOT

ROOT = Path(__file__).resolve().parents[1]
CAMS = [('Camera 1 – giá khoan (đo mũi khoan)', 1), ('Camera 2 – vùng khoan (tìm phôi)', 2), ('Cả hai', 0)]


class CameraConsole(QtCore.QObject):
    def __init__(self, win):
        super().__init__(win)
        self.win = win
        self.proc = None
        self.log_dir = None
        self.seen = 0
        self.last = {1: None, 2: None}
        self.timer = QtCore.QTimer(self)
        self.timer.setInterval(600)
        self.timer.timeout.connect(self._poll)
        self._attached = None

    # ------------------------------------------------------------------ giao dien ----
    def build(self):
        box = QtWidgets.QGroupBox('CAMERA – console (mô phỏng, ảnh vẽ, không nối camera / PLC thật)')
        box.setStyleSheet('QGroupBox { border: 2px solid #7c3aed; border-radius: 4px; margin-top: 8px; font-weight: bold; '
                          'color: #7c3aed } QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 3px }')
        g = QtWidgets.QGridLayout(box)
        g.setContentsMargins(6, 8, 6, 4)
        g.setSpacing(3)
        small = 'font-size: 11px; font-weight: normal'

        def lab(t):
            x = QtWidgets.QLabel(t)
            x.setStyleSheet(small)
            return x
        self.cb_cam = QtWidgets.QComboBox()
        for t, v in CAMS:
            self.cb_cam.addItem(t, v)
        self.cb_cam.currentIndexChanged.connect(self._layout_views)
        self.img = {}
        self.cap = {}
        for c in (1, 2):
            im = QtWidgets.QLabel('(chưa có ảnh)')
            im.setAlignment(QtCore.Qt.AlignCenter)
            im.setMinimumSize(300, 200)
            im.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Expanding)
            im.setStyleSheet('background: #111827; color: #9ca3af; border: 1px solid #374151')
            self.img[c] = im
            cp = QtWidgets.QLabel('')
            cp.setWordWrap(True)
            cp.setStyleSheet(small)
            self.cap[c] = cp
        self.jobs = QtWidgets.QComboBox()
        jd = ROOT / 'jobs'
        for p in sorted(jd.glob('*.json')):
            self.jobs.addItem(p.name)

        def spin(v, lo, hi, step, dec=1, suf=' mm'):
            s = QtWidgets.QDoubleSpinBox()
            s.setRange(lo, hi)
            s.setDecimals(dec)
            s.setSingleStep(step)
            s.setValue(v)
            s.setSuffix(suf)
            return s
        self.sx, self.sy, self.sth = spin(20, -800, 800, 5), spin(410, -800, 800, 5), spin(10, -180, 180, 5, 1, ' °')
        self.cb_held = QtWidgets.QComboBox()
        self.cb_held.addItem('Trống', -1)
        for k in range(N_SLOT):
            self.cb_held.addItem(f'G{k + 1}', k)
        self.cb_held.setCurrentIndex(2)
        self.cb_fault = QtWidgets.QComboBox()
        for code, t in (('none', 'Không (bình thường)'), ('release_fail', 'Không nhả được mũi khoan'), ('load_fail', 'Không nạp được mũi khoan'),
                        ('new_empty', 'Lỗ cần nạp trống'), ('wrong_tool', 'Nạp nhầm mũi khoan')):
            self.cb_fault.addItem(t, code)
        self.chk_col = QtWidgets.QCheckBox('Kiểm va chạm (gá, phôi, cột camera, giá khoan)')
        self.chk_col.setChecked(True)
        self.chk_c1 = QtWidgets.QCheckBox('Camera 1 kiểm mũi khoan ở mỗi điểm thay khoan')
        self.chk_c1.setChecked(True)
        self.chk_plc = QtWidgets.QCheckBox('Đưa kế hoạch qua PLC GIẢ LẬP + ghi cho tab XEM TRƯỚC')
        self.chk_plc.setChecked(False)
        for c in (self.chk_col, self.chk_c1, self.chk_plc):
            c.setStyleSheet(small)
        self.b_run = QtWidgets.QPushButton('▶ Chạy tự động (mô phỏng)')
        self.b_run.clicked.connect(self.run_auto)
        self.b_stop = QtWidgets.QPushButton('■ Dừng')
        self.b_stop.clicked.connect(self.stop)
        self.b_stop.setEnabled(False)
        self.b_s1 = QtWidgets.QPushButton('Chụp camera 1')
        self.b_s1.clicked.connect(lambda: self.shot(1))
        self.b_s2 = QtWidgets.QPushButton('Chụp camera 2')
        self.b_s2.clicked.connect(lambda: self.shot(2))
        self.b_open = QtWidgets.QPushButton('Mở thư mục nhật ký')
        self.b_open.clicked.connect(self.open_dir)
        self.console = QtWidgets.QPlainTextEdit()
        self.console.setReadOnly(True)
        self.console.setMaximumHeight(240)
        self.console.setStyleSheet('font-size: 10px; font-family: Consolas, monospace')
        self.hist = QtWidgets.QListWidget()
        self.hist.setMaximumHeight(110)
        self.hist.setStyleSheet('font-size: 10px')
        self.hist.itemClicked.connect(self._pick)
        r = 0
        g.addWidget(lab('Xem camera'), r, 0)
        g.addWidget(self.cb_cam, r, 1)
        r += 1
        for c in (1, 2):
            g.addWidget(self.img[c], r, 0, 1, 2)
            g.addWidget(self.cap[c], r + 1, 0, 1, 2)
            r += 2
        for t, w in (('Job khoan', self.jobs), ('Phôi thật x', self.sx), ('Phôi thật y', self.sy), ('Phôi thật góc', self.sth),
                     ('Mũi khoan đang gắn lúc đầu', self.cb_held), ('Giả lập lỗi', self.cb_fault)):
            g.addWidget(lab(t), r, 0)
            g.addWidget(w, r, 1)
            r += 1
        for w in (self.chk_col, self.chk_c1, self.chk_plc):
            g.addWidget(w, r, 0, 1, 2)
            r += 1
        g.addWidget(self.b_run, r, 0)
        g.addWidget(self.b_stop, r, 1)
        r += 1
        g.addWidget(self.b_s1, r, 0)
        g.addWidget(self.b_s2, r, 1)
        r += 1
        g.addWidget(self.b_open, r, 0, 1, 2)
        r += 1
        g.addWidget(lab('Ảnh đã lưu (bấm để xem lại)'), r, 0, 1, 2)
        r += 1
        g.addWidget(self.hist, r, 0, 1, 2)
        r += 1
        g.addWidget(self.console, r, 0, 1, 2)
        self._layout_views()
        return box

    def _layout_views(self):
        v = self.cb_cam.currentData()
        for c in (1, 2):
            show = v in (0, c)
            self.img[c].setVisible(show)
            self.cap[c].setVisible(show)

    # ------------------------------------------------------------------ hien anh ----
    def say(self, text):
        self.console.appendPlainText(text)

    def show_image(self, cam, path, text=''):
        pm = QtGui.QPixmap(str(path))
        if pm.isNull():
            return
        self.last[cam] = pm
        self.img[cam].setPixmap(pm.scaled(self.img[cam].size(), QtCore.Qt.KeepAspectRatio, QtCore.Qt.SmoothTransformation))
        self.cap[cam].setText(text)

    def _add_hist(self, cam, path, text):
        it = QtWidgets.QListWidgetItem(f'cam {cam} · {Path(path).name} · {text[:60]}')
        it.setData(QtCore.Qt.UserRole, (cam, str(path), text))
        self.hist.addItem(it)
        self.hist.scrollToBottom()

    def _pick(self, it):
        cam, path, text = it.data(QtCore.Qt.UserRole)
        self.show_image(cam, path, text)

    def on_event(self, rec, d):
        """Mot dong nhat ky (dict) + thu muc anh -> hien thi neu co anh."""
        kind = rec.get('kind', '')
        if kind in ('stop', 'done', 'plan', 'plc_sim'):
            self.say(f'[{rec.get("t", 0):7.1f}s] {kind}: ' + json.dumps({k: v for k, v in rec.items() if k not in ('t', 'kind')}, ensure_ascii=False)[:300])
        img = rec.get('image')
        if img:
            cam = 1 if kind.startswith('camera1') else 2
            text = rec.get('summary') or ('khớp' if rec.get('ok', True) else 'SAI: ' + '; '.join(rec.get('bad', [])))
            if kind == 'camera2_shot' and not rec.get('summary'):
                text = f'phôi ({rec.get("x", 0):.1f}, {rec.get("y", 0):.1f}) góc {rec.get("theta", 0):.1f}° · ' + ('trong vùng' if rec.get('inside') else 'CHƯA trong vùng')
            p = Path(d) / img
            self.show_image(cam, p, text)
            self._add_hist(cam, p, text)

    # ------------------------------------------------------------------ nhat ky tu tab VAN HANH ----
    def attach_log(self, runlog):
        """Tab VAN HANH goi: moi su kien ghi vao runlog se hien o day."""
        self._attached = runlog
        runlog.listeners.append(lambda kind, rec, p: self.on_event(rec, runlog.dir))
        self.log_dir = runlog.dir
        self.say(f'Nhật ký (tab VẬN HÀNH): {runlog.dir}')

    # ------------------------------------------------------------------ chay tien trinh con ----
    def _start(self, args, title):
        if self.proc is not None:
            self.say('Đang có một lần chạy khác; bấm Dừng trước.')
            return
        self.seen = 0
        self.log_dir = None
        self.say(f'--- {title} ---')
        self.proc = QtCore.QProcess(self)
        env = QtCore.QProcessEnvironment.systemEnvironment()
        env.insert('PYTHONIOENCODING', 'utf-8')
        self.proc.setProcessEnvironment(env)
        self.proc.setProcessChannelMode(QtCore.QProcess.MergedChannels)
        self.proc.readyReadStandardOutput.connect(self._read)
        self.proc.finished.connect(self._done)
        self.proc.start(sys.executable, args)
        self.b_run.setEnabled(False)
        self.b_s1.setEnabled(False)
        self.b_s2.setEnabled(False)
        self.b_stop.setEnabled(True)
        self.timer.start()

    def _read(self):
        txt = bytes(self.proc.readAllStandardOutput()).decode('utf-8', 'replace')
        for line in txt.splitlines():
            if 'Nhat ky + anh:' in line:
                self.log_dir = Path(line.split('Nhat ky + anh:')[1].strip())
            if line.startswith('RESULT '):
                try:
                    r = json.loads(line[7:])
                    self.log_dir = Path(r['log_dir'])
                except Exception:                                # noqa: BLE001
                    pass
                continue
            self.say(line)

    def _poll(self):
        if not self.log_dir:
            return
        p = Path(self.log_dir) / 'events.jsonl'
        if not p.exists():
            return
        lines = [x for x in p.read_text(encoding='utf-8').splitlines() if x.strip()]
        for x in lines[self.seen:]:
            try:
                self.on_event(json.loads(x), self.log_dir)
            except Exception:                                    # noqa: BLE001
                pass
        self.seen = len(lines)

    def _done(self, code, _status):
        self._read()
        self._poll()
        self.timer.stop()
        self.say(f'--- xong (mã thoát {code}) ---')
        self.proc = None
        self.b_run.setEnabled(True)
        self.b_s1.setEnabled(True)
        self.b_s2.setEnabled(True)
        self.b_stop.setEnabled(False)

    def stop(self):
        if self.proc is not None:
            self.proc.kill()

    def run_auto(self):
        a = [str(ROOT / 'plc_link' / 'drill_job.py'), '--job', self.jobs.currentText(),
             '--wp', f'{self.sx.value()},{self.sy.value()},{self.sth.value()}', '--held0', str(self.cb_held.currentData()),
             '--fault', self.cb_fault.currentData()]
        if not self.chk_col.isChecked():
            a.append('--no-collision')
        if not self.chk_c1.isChecked():
            a.append('--no-tools')
        if self.chk_plc.isChecked():
            a.append('--preview')
        else:
            a.append('--no-plc')
        self._start(a, 'Chạy tự động (mô phỏng): camera 2 → kế hoạch → camera 1')

    def shot(self, cam):
        a = [str(ROOT / 'tools' / 'camera_shot.py'), '--cam', str(cam), '--job', self.jobs.currentText() or 'sample_plate.json']
        if cam == 2:
            a += ['--wp', f'{self.sx.value()},{self.sy.value()},{self.sth.value()}']
        else:
            a += ['--slot', str(max(self.cb_held.currentData(), 0)), '--held', str(self.cb_held.currentData())]
        self._start(a, f'Chụp camera {cam}')

    def open_dir(self):
        d = self.log_dir or (ROOT / 'logs')
        Path(d).mkdir(parents=True, exist_ok=True)
        os.startfile(str(d))

    def shutdown(self):
        self.stop()
