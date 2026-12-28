"""CALIBRATION > Chinh diem W1-W4: bang nhu Thay khoan, nhung bam la DI TOI tung diem, nhich X/Y/Z tai cho roi luu / ap dung vao config.yaml.
Chay calibration/calib.py diem (GUI chi la ban phim; moi luat an toan nam o calibration/diem.py). KHONG xoay ren, mui dang gan khong doi.
Nut chi sang khi script bao san sang (dong 'DIEM: {json}'): bam khi robot dang chay se khong xep hang."""
import importlib.util
import json
import re
from pathlib import Path

from qtpy import QtCore, QtGui, QtWidgets
from robot.config import N_SLOT

from gui.proc_console import ProcConsole, any_busy, free_plc_for_cli, plc_blocked

ROOT = Path(__file__).resolve().parents[1]
CALIB = ROOT / 'calibration' / 'calib.py'
KEYS = ('W1', 'W2', 'W3', 'W4')
DESC = {'W1': 'chờ trên cao', 'W2': 'ngay trên miệng lỗ: căn X/Y ở đây', 'W3': 'ép trong lỗ (tự căn góc spindle, không xoay ren)', 'W4': 'nâng lên khỏi lỗ'}
RE_FILE = re.compile(r'Da ghi (.*\.json)')
TAG = 'DIEM: '


def _btn(text, slot, color=None, tip=''):
    b = QtWidgets.QPushButton(text)
    b.clicked.connect(lambda *_: slot())
    if color:
        b.setStyleSheet(f'QPushButton {{ background: {color}; color: white; font-weight: bold; padding: 6px }}'
                        'QPushButton:disabled { background: #bbb; }')
    if tip:
        b.setToolTip(tip)
    return b


def _ap_dung():
    sp = importlib.util.spec_from_file_location('calib_ap_dung', ROOT / 'calibration' / 'ap_dung.py')
    m = importlib.util.module_from_spec(sp)
    sp.loader.exec_module(m)
    return m


def plan_points(k, mouth_z):
    """4 diem KE HOACH cua lo k (0..2) theo config.yaml, mieng lo o mouth_z: cung cong thuc calibration/core.py + diem.py."""
    from robot import tool_cycle as tcy, yaml_cfg
    y, t = yaml_cfg.load().tool_change, float(mouth_z)
    x0, y0 = (float(c) for c in tcy.hole_points(k, None, y)['mouth'][:2])
    return {w: (x0, y0, c) for w, c in zip(KEYS, (t + tcy.standby_height(k, y), t + y.approach_mm, t - y.press_mm, t + y.lift_mm))}


def points_table(first, desc):
    """Bang W1..W4: cot dau tuy tab, roi X Y Z, lech so voi ke hoach, cao so voi mieng, mo ta."""
    tb = QtWidgets.QTableWidget(4, 9)
    tb.setHorizontalHeaderLabels([first, 'X', 'Y', 'Z', 'ΔX', 'ΔY', 'ΔZ', 'Z−miệng', desc])
    tb.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
    tb.setSelectionMode(QtWidgets.QAbstractItemView.NoSelection)
    tb.verticalHeader().setVisible(False)
    tb.horizontalHeader().setStretchLastSection(True)
    for r in range(4):
        tb.setRowHeight(r, 36)
    tb.setFixedHeight(4 * 36 + 34)
    return tb


def fill_points(tb, pts, base, at, mouth_z, desc):
    for r, k in enumerate(KEYS):
        p, b = pts.get(k), base.get(k)
        d = [a - c for a, c in zip(p, b)] if p and b else [0, 0, 0]
        cells = [f'{c:.2f}' for c in p] + [f'{c:+.2f}' if abs(c) > 0.011 else '0' for c in d] + [f'{p[2] - mouth_z:+.1f}'] if p else ['-'] * 7
        for c, t in enumerate(cells + [desc[k]], 1):
            it = QtWidgets.QTableWidgetItem(t)
            if c < 8:
                it.setTextAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
            if k == at:
                it.setBackground(QtGui.QColor('#c8e6c9'))
            if 4 <= c <= 6 and t != '0' and p:
                it.setForeground(QtGui.QColor('#b00020'))
            tb.setItem(r, c, it)
    tb.resizeColumnsToContents()


def apply_result(win, path):
    """Hoi roi ghi `apply` cua 1 file ket qua THAT vao config.yaml. -> True neu da ghi."""
    box, title = QtWidgets.QMessageBox, 'Áp dụng vào config.yaml'
    if any_busy():
        box.warning(win, title, 'Đang có tiến trình chạy: kết thúc phiên trước.')
        return False
    try:
        d = json.loads(Path(path).read_text(encoding='utf-8'))
        if not d.get('real') or not d.get('apply'):
            box.warning(win, title, 'Chỉ áp dụng được kết quả chạy THẬT, đã lưu ít nhất W2 hoặc W3 (file nạp/nhả ghi trước 26/12/2026 không có số để áp dụng).')
            return False
        ap = _ap_dung()
        ch = ap.changes(d['apply'])
        if not ch:
            box.information(win, title, 'Không có gì thay đổi so với config.yaml.')
            return False
        f = lambda v: '[' + ', '.join(f'{x:g}' for x in v) + ']' if isinstance(v, list) else 'null' if v is None else f'{v:g}'
        shared = [n for n, _, _ in ch if not n.startswith('hole_offset')]
        txt = '\n'.join(f'{n}:  {f(a)}  →  {f(b)}' for n, a, b in ch)
        miss = [w for w in KEYS if w not in d.get('visited', KEYS)]
        if shared:
            txt += f'\n\n⚠ {", ".join(shared)} dùng CHUNG cho cả 3 lỗ G1..G3, không riêng G{d["slot"]}.'
        if miss:
            txt += f'\n⚠ Phiên này chưa đi tới: {", ".join(miss)}.'
        if box.question(win, title, f'Kết quả G{d["slot"]} ({d.get("time", "")}):\n\n{txt}\n\nGhi vào config.yaml? (bản cũ được sao lưu ở _backup/config_yaml)') != box.Yes:
            return False
        ap.write(d['apply'])
    except Exception as e:                                       # noqa: BLE001
        box.warning(win, title, f'Không áp dụng được: {e}')
        return False
    for nm in ('toolp', 'toolp_sim'):
        p = getattr(win, nm, None)
        if p is not None:
            p.refresh_points()
    return True


class PointCalibPanel(QtCore.QObject):
    applied = QtCore.Signal()                                   # vua ghi config.yaml

    def __init__(self, win):
        super().__init__(win)
        self.win = win
        self.st, self.busy, self.last_file, self.base = None, False, None, {}

    def build(self):
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)
        v.setContentsMargins(4, 4, 4, 4)
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont))
        self.log.setStyleSheet('font-size: 11px')
        self.log.setMinimumHeight(140)
        self.con = ProcConsole(self.win, self.log, ROOT)
        self.con.line.connect(self._on_line)
        self.con.state.connect(self._on_state)

        g = QtWidgets.QGroupBox('Chọn lỗ gá')
        f = QtWidgets.QGridLayout(g)
        self.sp_slot = QtWidgets.QSpinBox()
        self.sp_slot.setRange(1, N_SLOT)
        self.sp_slot.setPrefix('G')
        self.cb_tool = QtWidgets.QComboBox()
        self.cb_tool.addItem('Đầu kẹp TRỐNG', False)
        self.cb_tool.addItem('Đang gắn mũi của lỗ này (lỗ trống)', True)
        self.sp_mz = QtWidgets.QDoubleSpinBox()
        self.sp_mz.setRange(80.0, 200.0)
        self.sp_mz.setDecimals(1)
        self.sp_mz.setSingleStep(0.5)
        self.sp_mz.setSuffix(' mm')
        self.sp_mz.setToolTip('Độ cao miệng lỗ THẬT so với mặt bàn. Mặc định config.yaml mouth_z_mm; đổi ở đây chỉ cho phiên này, tới khi bấm Áp dụng.')
        self.sp_ov = QtWidgets.QDoubleSpinBox()
        self.sp_ov.setRange(0.05, 0.45)
        self.sp_ov.setDecimals(2)
        self.sp_ov.setValue(0.35)
        for i, (t, x) in enumerate((('Lỗ mũi:', self.sp_slot), ('Spindle:', self.cb_tool), ('Miệng lỗ z:', self.sp_mz), ('Override:', self.sp_ov))):
            f.addWidget(QtWidgets.QLabel(t), i // 2, 2 * (i % 2))
            f.addWidget(x, i // 2, 2 * (i % 2) + 1)
        f.setColumnStretch(1, 1)
        f.setColumnStretch(3, 1)
        v.addWidget(g)
        hb = QtWidgets.QHBoxLayout()
        self.b_real = _btn('Bắt đầu chỉnh điểm · PLC THẬT', lambda: self.run(True), '#b00020',
                           tip='Kết nối PLC, robot CHƯA chạy. Sau đó bấm "Đến W1".\nBật "Xem trước": mỗi lần đổi điểm đều duyệt ở tab XEM TRƯỚC; nhích X/Y/Z đi thẳng.')
        self.b_sim = _btn('Tập thử (PLC giả)', lambda: self.run(False), '#2e7d32', tip='Cùng thao tác, không nối PLC, robot thật không chạy. Kết quả không áp dụng được.')
        hb.addWidget(self.b_real, 2)
        hb.addWidget(self.b_sim, 1)
        v.addLayout(hb)
        self.lbl_mode = QtWidgets.QLabel()
        self.lbl_mode.setAlignment(QtCore.Qt.AlignCenter)
        v.addWidget(self.lbl_mode)

        self.tb = points_table('Đi tới', 'Mô tả')
        self.go = {}
        for r, k in enumerate(KEYS):
            b = _btn(f'Đến {k}' if k != 'W3' else 'Xuống W3', lambda k=k: self.send(f'DEN {k}'), '#a45a00' if k == 'W3' else '#1f4e8c',
                     tip='Chỉ bấm được khi đang ở W2.' if k == 'W3' else '')
            self.tb.setCellWidget(r, 0, b)
            self.go[k] = b
        v.addWidget(self.tb)
        self.lbl_at = QtWidgets.QLabel()
        self.lbl_at.setWordWrap(True)
        self.lbl_at.setStyleSheet('font-weight: bold')
        v.addWidget(self.lbl_at)

        g = QtWidgets.QGroupBox('Chỉnh tại điểm đang đứng')
        gl = QtWidgets.QGridLayout(g)
        self.cb_step = QtWidgets.QComboBox()
        for s in ('0.2', '0.5', '1', '2', '5', '10'):
            self.cb_step.addItem(f'{s} mm', s)
        self.cb_step.setCurrentIndex(1)
        gl.addWidget(QtWidgets.QLabel('Bước:'), 0, 0)
        gl.addWidget(self.cb_step, 1, 0)
        self.jog = {}
        for c, ax in enumerate('XYZ'):
            for r, sg in enumerate('+-'):
                b = _btn(f'{ax}{sg}', lambda a=ax, s=sg: self.send(f'{a.lower()}{s}{self.cb_step.currentData()}'))
                b.setMinimumHeight(32)
                gl.addWidget(b, r, c + 1)
                self.jog[ax + sg] = b
        self.deep = [_btn(t, lambda s=s: self.send(f'SAU {s}{self.cb_step.currentData()}'), tip='Đổi độ cao W3 theo "Bước" khi robot đang ở NGOÀI lỗ. Robot không chạy.')
                     for t, s in (('W3 nông hơn', '+'), ('W3 sâu hơn', '-'))]
        for r, b in enumerate(self.deep):
            b.setMinimumHeight(32)
            gl.addWidget(b, r, 4)
        v.addWidget(g)
        hb = QtWidgets.QHBoxLayout()
        self.b_save = _btn('Lưu kết quả', lambda: self.send('LUU'), '#2e7d32', tip='Ghi file vào calibration/results. Chưa đổi config.yaml.')
        self.b_home = _btn('Về HOME', lambda: self.send('VE HOME'), tip='Lên thẳng khỏi gá rồi về home')
        self.b_end = _btn('Kết thúc', lambda: self.send('KET THUC'), tip='Chỉ khi robot ở home. Tự lưu nếu còn thay đổi chưa lưu.')
        self.b_apply = _btn('Áp dụng vào config.yaml…', self.apply, '#6a1b9a', tip='Sau khi Kết thúc phiên THẬT: xem số cũ → mới rồi ghi, để Thay khoan dùng điểm đã chỉnh.')
        for b in (self.b_save, self.b_home, self.b_end, self.b_apply):
            hb.addWidget(b)
        v.addLayout(hb)
        self.b_stop = _btn('■ DỪNG NGAY (Esc)', lambda: self.con.stop_now(), '#d50000',
                           tip='Dừng spindle + 4 trục tại chỗ, không về home, không nhả khóa gá. E-stop thật vẫn là cách dừng chính.')
        self.b_stop.setMinimumHeight(44)
        v.addWidget(self.b_stop)
        self.lbl_msg = QtWidgets.QLabel()
        self.lbl_msg.setWordWrap(True)
        self._hint()
        v.addWidget(self.lbl_msg)
        v.addWidget(self.log, 1)

        self.win.gate.changed.connect(self._sync_held)
        self.reload()
        self._sync_held()
        for s in (self.sp_slot, self.sp_mz):
            s.valueChanged.connect(self._base)
        self.sp_slot.valueChanged.connect(self._sync_held)
        self._on_state(False)
        return w

    def _hint(self):
        self.lbl_msg.setText('X/Y chỉnh ở điểm nào cũng áp dụng cho cả W1–W4 của lỗ đang chọn. Z của W2, W3, W4 dùng chung cho 4 lỗ. '
                             'Z của W1 tự tính, không lưu riêng.')
        self.lbl_msg.setStyleSheet('color: #666; font-size: 11px')

    # ------------------------------------------------------------------ so lieu ----
    def reload(self):
        """Doc lai config.yaml (dau, va sau khi ap dung)."""
        try:
            from robot import yaml_cfg
            z = yaml_cfg.load().tool_change.mouth_z_mm
            self.sp_mz.setValue(130.0 if z is None else float(z))
        except Exception as e:                                   # noqa: BLE001
            self.con.say(f'Không đọc được config.yaml: {e}')
        self._base()

    def _base(self, *_):
        """4 diem KE HOACH theo config.yaml (cung cong thuc calibration/diem.Points); hien ngay khi chua noi PLC."""
        try:
            self.base = plan_points(self.sp_slot.value() - 1, self.sp_mz.value())
        except Exception as e:                                   # noqa: BLE001
            self.base = {}
            self.con.say(f'Không tính được điểm: {e}')
        if not self.con.running():
            self.st = None
        self._show()

    def _show(self):
        st, run = self.st, self.con.running()
        pts = st['pts'] if st else self.base
        at = st['at'] if st else None
        fill_points(self.tb, pts, self.base, at, self.sp_mz.value(), DESC)
        ok = run and st is not None and not self.busy
        self.go['W1'].setEnabled(ok)
        self.go['W2'].setEnabled(ok and at is not None)
        self.go['W4'].setEnabled(ok and at is not None)
        self.go['W3'].setEnabled(ok and at in ('W2', 'W3'))
        for n, b in self.jog.items():
            b.setEnabled(ok and at is not None and not (at == 'W3' and n == 'Z-'))
        for b in self.deep:
            b.setEnabled(ok and at != 'W3')
        self.b_save.setEnabled(ok)
        self.b_home.setEnabled(ok and at is not None)
        self.b_end.setEnabled(ok and at is None)
        self.b_stop.setEnabled(run)
        self.b_apply.setEnabled(not run and self.last_file is not None and '_sim_' not in self.last_file.name)
        if not run:
            self.lbl_at.setText('Bảng dưới đây là số trong config.yaml. Bấm "Bắt đầu" để đi tới từng điểm.' if st is None else 'Phiên đã kết thúc. Bảng giữ số đã chỉnh.')
        elif st is None:
            self.lbl_at.setText('Đang kiểm tra kế hoạch và chuẩn bị…')
        else:
            x, y, z = st['tip']
            self.lbl_at.setText((('Robot đang chạy…  ' if self.busy else '') + (f'Đang ở {at}' if at else 'Đang ở HOME → bấm "Đến W1"'))
                                + f'  ·  X {x:.2f}  Y {y:.2f}  Z {z:.2f} mm' + ('  ·  có thay đổi CHƯA LƯU' if st.get('dirty') else ''))

    # ------------------------------------------------------------------ hanh dong ----
    def send(self, cmd):
        if self.busy or not self.con.running():
            return
        self.busy = True
        self._hint()                                             # xoa loi tu choi cua lenh truoc
        self._show()
        self.con.send(cmd)

    def run(self, real):
        g, mounted = self.sp_slot.value(), bool(self.cb_tool.currentData())
        args = ['diem', '--slot', str(g), '--override', f'{self.sp_ov.value():g}', '--mouth-z', f'{self.sp_mz.value():g}'] + (['--mounted'] if mounted else [])
        title = f'Chỉnh điểm G{g}' + (' THẬT' if real else '')
        if real:
            why = self.win.gate.held_block(g if mounted else 0, f'Chỉnh điểm G{g}') or plc_blocked(self.win)
            if why:
                QtWidgets.QMessageBox.warning(self.win, 'Không chạy được', why)
                return
            if not self.win.gate.before_start(title, [
                    'Robot đang ở HOME (các khớp về 0)', f'Mũi G{g} đang gắn trên spindle, lỗ G{g} TRỐNG' if mounted else 'Đầu kẹp spindle TRỐNG',
                    'Có che chắn, không ai ở gần gá', 'GX Works2 monitor / chương trình khác đã ngắt khỏi PLC',
                    f'Miệng lỗ z = {self.sp_mz.value():g} mm là số đúng cho gá đang lắp']):
                return
            ok, why = free_plc_for_cli(self.win)
            if not ok:
                QtWidgets.QMessageBox.warning(self.win, 'Không chạy được', why)
                return
            args += ['--real', '--stdin-keys'] + (['--gui-preview'] if self.win.gate.preview_on else [])
        self._base()
        self.st, self.busy, self.last_file = None, False, None
        self.con.start(CALIB, args, real=real, title=title)

    def apply(self):
        if self.last_file is not None and apply_result(self.win, self.last_file):
            self.con.say('Đã ghi config.yaml. Thay khoan dùng số mới từ lần chạy sau.')
            self.last_file = None
            self.st = None
            self.reload()
            self.applied.emit()

    # ------------------------------------------------------------------ cap nhat ----
    def _sync_held(self, *_):
        if not self.con.running():
            self.cb_tool.setCurrentIndex(1 if self.win.gate.held == self.sp_slot.value() else 0)

    def _on_state(self, on):
        real = on and self.con.real
        self.busy = False
        self.lbl_mode.setText('ĐANG CHẠY THẬT · PLC thật' if real else 'TẬP THỬ · PLC giả, robot thật không chạy' if on else 'Chưa chạy')
        self.lbl_mode.setStyleSheet('color: white; font-weight: bold; padding: 3px; background: ' + ('#b00020' if real else '#2e7d32' if on else '#777'))
        for x in (self.b_real, self.b_sim, self.sp_slot, self.cb_tool, self.sp_mz, self.sp_ov):
            x.setEnabled(not on)
        ps = getattr(self.win, 'pulse', None)
        if ps is not None and hasattr(ps, 'b_live'):
            ps.b_live.setEnabled(not real)
            if getattr(ps, 'jogp', None) is not None:
                ps.jogp.chk_real.setEnabled(not real)
            if getattr(ps, 'spinp', None) is not None and not ps.spinp.real_active():
                ps.spinp.chk_real.setEnabled(not real)
        self._show()

    def _on_line(self, ln):
        m = RE_FILE.search(ln)
        if m:
            self.last_file = Path(m.group(1).strip())
        if 'TU CHOI' in ln:
            self.lbl_msg.setText(ln.strip())
            self.lbl_msg.setStyleSheet('color: #b00020; font-weight: bold')
        if ln.startswith(TAG):
            try:
                self.st = json.loads(ln[len(TAG):])
            except ValueError:
                return
            self.busy = False
            self._show()

    def shutdown(self):
        self.con.shutdown()
