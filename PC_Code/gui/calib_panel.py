"""Tab CALIBRATION (PLC that; "Tap thu" = PLC gia): chay calibration/calib.py (che do confirm) tu GUI, dan tung diem bang nut, doc diem,
cuoi phien log QUY DAO DA CHINH (diem that da luu W1..W4 + chuoi --seq ptp_list) vao calibration/results/*.json.

GUI chi la ban phim cho calib.py (qua --stdin-keys): moi kiem tra cua CLI giu nguyen (override_max, D325 = 3, precheck PLC);
cau hoi 'yes' do cong chay that tra loi (gui/real_gate.py, GD2 2026-12-24). Bat "Xem truoc" -> them --gui-preview: moi lan doi
diem (W ke, XUONG, VE HOME) hien o XEM TRUOC va cho yes; nhich X/Y/Z di thang. Nut "Ap dung" ghi config.yaml (hoi cu -> moi, chi ket qua THAT). Ban truoc: _backup/calib_truoc_gui_2026-12-22/.
"""
import json
import re
import time
from pathlib import Path

from qtpy import QtCore, QtGui, QtWidgets
from robot.config import N_SLOT

from gui.point_calib_panel import TAG, apply_result, fill_points, plan_points, points_table
from gui.proc_console import ProcConsole, free_plc_for_cli, plc_blocked
from gui.turns_box import TurnsBox

ROOT = Path(__file__).resolve().parents[1]                     # PC_Code
CALIB = ROOT / 'calibration' / 'calib.py'
PTP_LIST = ROOT / 'plc_link' / 'ptp_list.py'
RESULTS = ROOT / 'calibration' / 'results'
TRAJS = (('Nạp mũi (siết ren)', 'nap'), ('Trả mũi (nhả ren)', 'nha'), ('Nạp rồi trả', 'nap_nha'), ('Nạp, quay thử, rồi trả', 'nap_test_nha'))
OVR_MAX_GUI = 0.45      # 2026-12-28 nguoi van hanh yeu cau nang tran 0.35 -> 0.45 (= override_max); mac dinh van 0.35
OVR_DEFAULT_GUI = 0.35
RE_FILE = re.compile(r'Da ghi (.*\.json)')


def _mouth_z_default():
    try:
        from robot import yaml_cfg
        z = yaml_cfg.load().tool_change.mouth_z_mm
        return 130.0 if z is None else float(z)
    except Exception:                                           # noqa: BLE001
        return 130.0


def _btn(text, slot, color=None, tip=''):
    b = QtWidgets.QPushButton(text)
    b.clicked.connect(slot)
    if color:
        b.setStyleSheet(f'QPushButton {{ background: {color}; color: white; font-weight: bold; padding: 6px }}'
                        'QPushButton:disabled { background: #bbb; }')
    if tip:
        b.setToolTip(tip)
    return b


class CalibPanel(QtCore.QObject):
    def __init__(self, win):
        super().__init__(win)
        self.win = win
        self.last_file = self.sess_file = None                   # sess_file: file cua phien nap / nha vua chay (nut Ap dung)
        self.st, self.busy, self.base = None, False, {}

    # ------------------------------------------------------------------ giao dien ----
    def build(self, sub_tabs, page, scrolled):
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont))
        self.log.setStyleSheet('font-size: 11px')
        self.log.setMinimumHeight(220)
        self.con = ProcConsole(self.win, self.log, ROOT)
        self.con.line.connect(self._on_line)
        self.con.state.connect(self._on_state)
        self.con.finished.connect(lambda _c: self.load_results())
        t = sub_tabs()
        self.tabs = t
        from gui.point_calib_panel import PointCalibPanel
        self.points = PointCalibPanel(self.win)
        t.addTab(scrolled(self.points.build()), 'Chỉnh điểm W1–W4')   # di tu do toi tung diem, khong xoay ren
        self.points.con.finished.connect(lambda _c: self.load_results())
        self.points.applied.connect(self.reload)
        t.addTab(scrolled(self._page_thread(page)), 'Thử nạp/nhả (có xoay ren)')
        t.addTab(scrolled(self._page_results(page)), 'Kết quả')
        from gui.cam2_calib_panel import Cam2CalibPanel
        self.cam2 = Cam2CalibPanel(self.win)
        t.addTab(scrolled(self.cam2.build()), 'Camera 2')       # scrolled: khong khoa splitter
        self._on_state(False)
        return t

    def _page_thread(self, page):
        """Mot tab: chon lo + quy dao, bang W1..W4, dan tung diem, ap dung. XOAY REN THAT o W3."""
        w, v = page()
        g = QtWidgets.QGroupBox('Chọn lỗ gá và quy trình (nạp / nhả mũi THẬT, có xoay ren ở W3)')
        f = QtWidgets.QGridLayout(g)
        self.sp_slot = QtWidgets.QSpinBox()
        self.sp_slot.setRange(1, N_SLOT)
        self.sp_slot.setValue(2)
        self.sp_slot.setPrefix('G')
        self.cb_traj = QtWidgets.QComboBox()
        for t, x in TRAJS:
            self.cb_traj.addItem(t, x)
        self.sp_mz = QtWidgets.QDoubleSpinBox()
        self.sp_mz.setRange(80.0, 200.0)
        self.sp_mz.setDecimals(1)
        self.sp_mz.setSingleStep(0.5)
        self.sp_mz.setSuffix(' mm')
        self.sp_mz.setValue(_mouth_z_default())
        self.sp_mz.setToolTip('Độ cao miệng lỗ THẬT (mặc định config.yaml tool_change.mouth_z_mm).\n'
                              'Gá khoan mới (2026-12-22): CAD 125,5 mm; 130 là số đo trên gá CŨ -> đo lại bằng chính phiên này.')
        self.sp_ov = QtWidgets.QDoubleSpinBox()
        self.sp_ov.setRange(0.05, OVR_MAX_GUI)
        self.sp_ov.setDecimals(2)
        self.sp_ov.setSingleStep(0.05)
        self.sp_ov.setValue(OVR_DEFAULT_GUI)
        self.sp_ov.setToolTip(f'Tối đa {OVR_MAX_GUI:g}. Còn tự kiểm override_max trong config.ini.')
        for i, (t, x) in enumerate((('Lỗ mũi:', self.sp_slot), ('Quy trình:', self.cb_traj), ('Miệng lỗ z:', self.sp_mz), ('Override:', self.sp_ov))):
            f.addWidget(QtWidgets.QLabel(t), i // 2, 2 * (i % 2))
            f.addWidget(x, i // 2, 2 * (i % 2) + 1)
        f.setColumnStretch(1, 1)
        f.setColumnStretch(3, 1)
        self.lbl_bit = QtWidgets.QLabel()
        self.lbl_bit.setWordWrap(True)
        f.addWidget(self.lbl_bit, 2, 0, 1, 4)
        self.turns = TurnsBox(self.win, self._base)
        f.addWidget(self.turns, 3, 0, 1, 4)
        v.addWidget(g)
        hb = QtWidgets.QHBoxLayout()
        self.b_real = _btn('Bắt đầu nạp / nhả · PLC THẬT', lambda *_: self.run_session(True), '#b00020',
                           tip='Cần D325 = 3 (Xác nhận gốc ở đầu tab). Sau khi đồng ý, robot đi NGAY tới W1 rồi dừng chờ.\n'
                               'Bật "Xem trước": mỗi lần đổi điểm (W kế, XUỐNG, VỀ HOME) đều duyệt ở tab XEM TRƯỚC. Nhích X/Y/Z đi thẳng.')
        self.b_sim = _btn('Tập thử (PLC giả)', lambda *_: self.run_session(False), '#2e7d32', tip='Cùng thao tác, không nối PLC, robot thật không chạy. Kết quả không áp dụng được.')
        hb.addWidget(self.b_real, 2)
        hb.addWidget(self.b_sim, 1)
        v.addLayout(hb)
        self.lbl_mode = QtWidgets.QLabel()
        self.lbl_mode.setAlignment(QtCore.Qt.AlignCenter)
        v.addWidget(self.lbl_mode)

        self.tb = points_table('Điểm', 'Việc làm ở điểm này')
        v.addWidget(self.tb)
        self.lbl_at = QtWidgets.QLabel()
        self.lbl_at.setStyleSheet('font-weight: bold')
        self.lbl_at.setWordWrap(True)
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
                b = _btn(f'{ax}{sg}', lambda _=False, a=ax, s=sg: self.send(f'{a.lower()}{s}{self.cb_step.currentData()}'))
                b.setMinimumHeight(32)
                gl.addWidget(b, r, c + 1)
                self.jog[ax + sg] = b
        v.addWidget(g)

        hb = QtWidgets.QHBoxLayout()
        self.b_next = _btn('', lambda *_: self.send(self._next()[1]), '#1f4e8c', tip='Lưu điểm đang đứng rồi làm bước kế ghi trên nút.')
        self.b_home = _btn('VỀ HOME', lambda *_: self.send('VE HOME'), tip='KHÔNG lưu điểm đang đứng. Lên thẳng ra khỏi gá rồi PTP về home, kết thúc bước đang làm.')
        self.b_skip = _btn('BỎ QUA quay thử', lambda *_: self.send('BO QUA'), tip='Chỉ dùng sau khi nạp xong ở quy trình có quay thử')
        self.b_next.setMinimumHeight(40)
        hb.addWidget(self.b_next, 2)
        hb.addWidget(self.b_home, 1)
        hb.addWidget(self.b_skip, 1)
        v.addLayout(hb)
        hb = QtWidgets.QHBoxLayout()
        self.ed_raw = QtWidgets.QLineEdit()
        self.ed_raw.setPlaceholderText('lệnh gõ tay, vd. x+0.3, read, QUAY 20')
        self.ed_raw.returnPressed.connect(self._send_raw)
        self.b_raw = _btn('Gửi', self._send_raw)
        self.b_apply_now = _btn('Áp dụng vào config.yaml…', self._apply_now, '#6a1b9a',
                                tip='Sau khi phiên THẬT kết thúc: xem số cũ → mới của các điểm đã lưu rồi ghi. Thay khoan dùng số mới từ lần chạy sau.')
        hb.addWidget(self.ed_raw, 1)
        hb.addWidget(self.b_raw)
        hb.addWidget(self.b_apply_now)
        v.addLayout(hb)

        self.b_stop = _btn('■ DỪNG NGAY (Esc)', lambda *_: self.con.stop_now(), '#d50000',
                           tip='STOP spindle + 4 trục, không di chuyển thêm, không RESET, không về home. E-stop thật vẫn là cách dừng chính.')
        self.b_stop.setMinimumHeight(44)
        v.addWidget(self.b_stop)
        self.lbl_msg = QtWidgets.QLabel()
        self.lbl_msg.setWordWrap(True)
        v.addWidget(self.lbl_msg)
        v.addWidget(self.log, 1)                                 # Esc: phim tat chung trong main_window (dung moi tien trinh)
        self._hint()
        for x in (self.sp_slot.valueChanged, self.sp_mz.valueChanged, self.cb_traj.currentIndexChanged):
            x.connect(self._base)
        self._base()
        return w

    # ------------------------------------------------------------------ bang W1..W4 ----
    def _hint(self):
        self.lbl_msg.setText('Số đã chỉnh lúc nạp (X/Y và Z của W2, W3, W4) được dùng lại cho lúc nhả. Bấm nút bước kế thì điểm đang đứng mới được lưu. '
                             'Chưa quen: dùng "Chỉnh điểm W1–W4" trước (không xoay ren).')
        self.lbl_msg.setStyleSheet('color: #666; font-size: 11px')

    def _base(self, *_):
        """Doc config.yaml + bo mui: 4 diem ke hoach, mo ta viec o tung diem. Goi luc doi lo / mo tab / sau khi ap dung."""
        try:
            from robot import vision_tool, yaml_cfg
            y, k = yaml_cfg.load().tool_change, self.sp_slot.value() - 1
            b = vision_tool.tool_bit(k)
            self.base = plan_points(k, self.sp_mz.value())
            self.bit = f'Mũi G{k + 1}: Ø{b.diameter_mm:g}, dài {b.length_mm:g} mm, nhô {b.protrusion_mm:g} mm khỏi mặt kẹp.'
            self.revs = {'load': (f'siết tới {y.tighten_torque_pct:g} % torque (~{y.load_turns[k]:g} vòng)' if y.by_torque else f'siết {y.load_turns[k]:g} vòng'), 'unload': f'nhả {y.thread(k)[2]} vòng'}
        except Exception as e:                                   # noqa: BLE001
            self.base, self.bit, self.revs = {}, f'Không đọc được config / bộ mũi: {e}', {'load': 'siết', 'unload': 'nhả'}
        self.lbl_bit.setText(self.bit)
        self.turns.refresh(self.sp_slot.value() - 1)
        if not self.con.running():
            self.st = None
        self._show()

    def _stage(self):
        return (self.st or {}).get('stage') or ('unload' if self.cb_traj.currentData() == 'nha' else 'load')

    def _next(self):
        """-> (chu tren nut, lenh) theo diem dang dung."""
        ask, sg = (self.st or {}).get('ask'), self._stage()
        return {'W1': ('Lưu W1 → xuống W2', 'TT'), 'W2': ('Lưu W2 → XUỐNG lỗ W3', 'XUONG'),
                'W3': (f'Lưu W3 → XOAY REN ({self.revs[sg]}) → lên W4', 'TT'), 'W4': ('Lưu W4 → về HOME', 'TT'),
                'HOME_TEST': ('QUAY THỬ mũi rồi nhả', 'TT'), 'HOME_NEXT': ('Bắt đầu NHẢ mũi', 'TT')}.get(ask, ('Bước kế', 'TT'))

    def _show(self):
        st, run = self.st, self.con.running()
        ask, at, sg = (st or {}).get('ask'), (st or {}).get('at'), self._stage()
        desc = {'W1': 'chờ trên cao, đầu mũi ở ngoài lỗ', 'W2': 'ngay trên miệng lỗ: căn X/Y ở đây',
                'W3': f'ép trong lỗ, {self.revs[sg]} ren', 'W4': 'nâng lên, sau đó lên thẳng cao bằng W1 rồi về HOME'}
        pts = {**self.base, **{k: tuple(p) for k, p in (st or {}).get('pts', {}).items()}}
        fill_points(self.tb, pts, self.base, at, self.sp_mz.value(), desc)
        for r, k in enumerate(desc):
            self.tb.setItem(r, 0, QtWidgets.QTableWidgetItem(k + (' ✓ đã lưu' if k in (st or {}).get('saved', ()) else '')))
        self.tb.resizeColumnToContents(0)
        ok = run and st is not None and not self.busy
        for n, b in self.jog.items():
            b.setEnabled(ok and at is not None and not (at == 'W3' and n == 'Z-'))
        self.b_next.setText(self._next()[0])
        self.b_next.setEnabled(ok)
        self.b_home.setEnabled(ok and at is not None)
        self.b_skip.setEnabled(ok and ask == 'HOME_TEST')
        self.b_raw.setEnabled(ok)
        self.ed_raw.setEnabled(ok)
        self.b_stop.setEnabled(run)
        self.b_apply_now.setEnabled(not run and self.sess_file is not None and '_sim_' not in self.sess_file.name)
        if st is not None and not run:
            self.lbl_at.setText('Phiên đã kết thúc. Bảng giữ số đã chỉnh.')
        elif st is not None:
            x, y, z = st['tip']
            self.lbl_at.setText(('Robot đang chạy…  ' if self.busy else '')
                                + (f'Đang ở {at} ({"NHẢ" if sg == "unload" else "NẠP"})' if at else 'Đang ở HOME') + f'  ·  X {x:.2f}  Y {y:.2f}  Z {z:.2f} mm')
        else:
            self.lbl_at.setText('Đang kiểm tra kế hoạch, chờ đồng ý rồi đi tới W1…' if run else 'Bảng là số kế hoạch theo config.yaml.')

    def send(self, cmd):
        """Chi gui khi script dang cho lenh (co dong trang thai): bam luc robot dang chay khong xep hang."""
        if self.busy or self.st is None or not self.con.running():
            return
        self.busy = True
        self._hint()
        self._show()
        self.con.send(cmd)

    def _apply_now(self):
        if self.sess_file is not None and apply_result(self.win, self.sess_file):
            self.con.say('Đã ghi config.yaml. Thay khoan dùng số mới từ lần chạy sau.')
            self.sess_file = None
            self.reload()
            self.points.reload()

    def reload(self):
        self.sp_mz.setValue(_mouth_z_default())
        self._base()

    def _page_results(self, page):
        w, v = page()
        b = _btn('Làm mới', self.load_results)
        v.addWidget(b)
        self.tbl = QtWidgets.QTableWidget(0, 4)
        self.tbl.setHorizontalHeaderLabels(['File', 'Nguồn', 'Thời gian', 'Đề xuất hole_offset_mm'])
        self.tbl.horizontalHeader().setStretchLastSection(True)
        self.tbl.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.tbl.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.tbl.setMinimumHeight(180)
        self.tbl.itemSelectionChanged.connect(self._show_detail)
        v.addWidget(self.tbl)
        self.detail = QtWidgets.QPlainTextEdit()
        self.detail.setReadOnly(True)
        self.detail.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont))
        self.detail.setStyleSheet('font-size: 11px')
        self.detail.setMinimumHeight(200)
        v.addWidget(self.detail, 1)
        self.b_seq_prev = _btn('Xem quỹ đạo đã chỉnh ở tab XEM TRƯỚC', self.preview_corrected,
                               tip='Chỉ lập và vẽ quỹ đạo qua 4 điểm đã lưu. Không nối PLC, không chạy robot.')
        v.addWidget(self.b_seq_prev)
        self.b_apply = _btn('Áp dụng file đang chọn vào config.yaml…', self._apply_sel, tip='Chỉ kết quả chạy THẬT. Hỏi lại số cũ → mới trước khi ghi.')
        v.addWidget(self.b_apply)
        note = QtWidgets.QLabel('Chỉ đọc. File *_sim_* là giả lập, không phải số đo. File chạy thật: áp dụng bằng nút trên '
                                '(file nạp/nhả ghi trước 26/12/2026 không có số để áp dụng). z trong quỹ đạo đã chỉnh là vị trí đã '
                                'nhích tới, không phải đo chạm.')
        note.setWordWrap(True)
        note.setStyleSheet('color: #666; font-size: 11px')
        v.addWidget(note)
        self.load_results()
        return w

    # ------------------------------------------------------------------ hanh dong ----
    def _args(self):
        return [self.cb_traj.currentData(), 'confirm', '--slot', str(self.sp_slot.value()),
                '--override', f'{self.sp_ov.value():g}', '--mouth-z', f'{self.sp_mz.value():g}']

    def _send_raw(self):
        t = self.ed_raw.text().strip()
        if t and not self.busy:
            self.send(t)
            self.ed_raw.clear()

    def run_session(self, real):
        traj, g = self.cb_traj.currentData(), self.sp_slot.value()
        if self.turns.dirty():
            QtWidgets.QMessageBox.warning(self.win, 'Chưa lưu số vòng', f'Số vòng siết của G{g} đã sửa nhưng chưa bấm Lưu. Bấm Lưu (hoặc trả về số cũ) rồi chạy.')
            return
        args, title = self._args(), f'Thử nạp/nhả G{g} ({traj})' + (' THẬT' if real else '')
        if real:
            load = traj.startswith('nap')
            why = self.win.gate.held_block(0 if load else g, f'"{self.cb_traj.currentText()}" ở G{g}') or plc_blocked(self.win)
            if why:
                QtWidgets.QMessageBox.warning(self.win, 'Không chạy được', why)
                return
            chuck = f'đầu kẹp spindle TRỐNG, lỗ G{g} đang giữ mũi cần nạp' if load else f'mũi G{g} đang gắn trên spindle, lỗ G{g} TRỐNG'
            if not self.win.gate.before_start(title, [
                    'Robot đang ở HOME (các khớp về 0)', chuck, 'Có che chắn, không ai ở gần gá',
                    'GX Works2 monitor / chương trình khác đã ngắt khỏi PLC',
                    f'Miệng lỗ z = {self.sp_mz.value():g} mm là số đúng cho gá đang lắp']):
                return
            ok, why = free_plc_for_cli(self.win)                    # chi doi ket noi khi nguoi van hanh da dong y
            if not ok:
                QtWidgets.QMessageBox.warning(self.win, 'Không chạy được', why)
                return
            args += ['--real', '--stdin-keys'] + (['--gui-preview'] if self.win.gate.preview_on else [])     # khong --confirm-home: CLI doi D325 = 3
        self.st, self.busy, self.sess_file = None, False, None
        self._base()
        self.con.start(CALIB, args, real=real, title=title)

    def preview_corrected(self):
        seq = self._sel_seq()
        if not seq:
            QtWidgets.QMessageBox.information(self.win, 'Chưa có', 'File chọn chưa có quỹ đạo đã chỉnh đủ 4 điểm.')
            return
        self.st = None
        self.con.start(PTP_LIST, ['--seq', seq, '--override', f'{self.sp_ov.value():g}', '--preview'], real=False,
                       title='Lập quỹ đạo đã chỉnh để xem')

    # ------------------------------------------------------------------ cap nhat ----
    def _on_state(self, on):
        real = on and self.con.real
        self.busy = False
        self.lbl_mode.setText('ĐANG CHẠY THẬT · PLC thật' if real else ('TẬP THỬ / lập quỹ đạo · PLC giả, robot thật không chạy' if on else 'Chưa chạy'))
        self.lbl_mode.setStyleSheet('color: white; font-weight: bold; padding: 3px; background: '
                                    + ('#b00020' if real else ('#2e7d32' if on else '#777')))
        for b in (self.b_real, self.b_sim, self.b_seq_prev, self.sp_slot, self.cb_traj, self.sp_mz, self.sp_ov, self.turns):
            b.setEnabled(not on)
        self._show()
        ps = getattr(self.win, 'pulse', None)
        if ps is not None and hasattr(ps, 'b_live'):                  # luc dung GUI tab VAN HANH co the chua tao
            ps.b_live.setEnabled(not real)
            if getattr(ps, 'jogp', None) is not None:
                ps.jogp.chk_real.setEnabled(not real)
            if getattr(ps, 'spinp', None) is not None and not ps.spinp.real_active():
                ps.spinp.chk_real.setEnabled(not real)              # PLC chi 1 ket noi MC: khong cho bat spindle that

    def _on_line(self, ln):
        m = RE_FILE.search(ln)
        if m:
            self.last_file = Path(m.group(1).strip())
            if self.last_file.name.startswith('calib_G'):
                self.sess_file = self.last_file
        if 'TU CHOI' in ln or 'KHONG lap duoc' in ln or 'KHONG ve home' in ln:
            self.lbl_msg.setText(ln.strip())
            self.lbl_msg.setStyleSheet('color: #b00020; font-weight: bold')
        if ln.startswith(TAG):
            try:
                self.st = json.loads(ln[len(TAG):])
            except ValueError:
                return
            self.busy = False
            self._show()

    def load_results(self):
        files = sorted(RESULTS.glob('calib_*.json'), key=lambda p: p.stat().st_mtime, reverse=True) if RESULTS.exists() else []
        self.files = files
        self.tbl.setRowCount(max(len(files), 1))
        if not files:
            self.tbl.setItem(0, 0, QtWidgets.QTableWidgetItem('(chưa có kết quả)'))
            for c in (1, 2, 3):
                self.tbl.setItem(0, c, QtWidgets.QTableWidgetItem(''))
            return
        for r, p in enumerate(files):
            src, sug = '?', ''
            try:
                d = json.loads(p.read_text(encoding='utf-8'))
                real = d.get('real')
                src = 'THẬT' if real else ('GIẢ LẬP' if real is False or '_sim_' in p.name else '? (bản cũ)')
                s = d.get('suggest_hole_offset_mm') or {}
                sug = ', '.join(f'{k} {v}' for k, v in s.items() if k != 'from')
            except Exception as e:                              # noqa: BLE001
                sug = f'(lỗi đọc: {e})'
            vals = (p.name, src, time.strftime('%Y-%m-%d %H:%M', time.localtime(p.stat().st_mtime)), sug)
            for c, val in enumerate(vals):
                it = QtWidgets.QTableWidgetItem(val)
                if c == 1 and src == 'THẬT':
                    it.setForeground(QtGui.QColor('#b00020'))
                self.tbl.setItem(r, c, it)
        names = [p.name.lower() for p in files]
        r = names.index(self.last_file.name.lower()) if self.last_file is not None and self.last_file.name.lower() in names else 0
        self.tbl.setCurrentCell(r, 0)
        self.tbl.selectRow(r)
        self._show_detail()                                     # cap nhat ca khi dong chon khong doi chi so

    def _apply_sel(self):
        r = self.tbl.currentRow()
        if 0 <= r < len(getattr(self, 'files', [])) and apply_result(self.win, self.files[r]):
            self.points.reload()
            self.reload()

    def _sel(self):
        r = self.tbl.currentRow()
        files = getattr(self, 'files', [])
        if 0 <= r < len(files):
            try:
                return json.loads(files[r].read_text(encoding='utf-8'))
            except Exception:                                   # noqa: BLE001
                return None
        return None

    def _sel_seq(self):
        d = self._sel() or {}
        return (d.get('corrected_traj') or {}).get('seq')

    def _show_detail(self):
        d = self._sel()
        if not d:
            self.detail.setPlainText('')
            return
        L = [f'G{d.get("slot")} · {d.get("mode", "?")} · ' + ('THẬT' if d.get('real') else 'GIẢ LẬP / không rõ')
             + f' · {d.get("time", "")} · miệng lỗ z {d.get("mouth_z_used", d.get("mouth_z_arg"))}']
        ct = d.get('corrected_traj')
        if ct:
            L.append('\nQUỸ ĐẠO ĐÃ CHỈNH (điểm thật đã lưu)' + ('' if ct.get('complete') else ' - CHƯA ĐỦ 4 ĐIỂM') + ':')
            for p in ct['points']:
                dx = [a - b for a, b in zip(p['xyz'], p['planned'])]
                L.append(f'  {p["key"]}: X {p["xyz"][0]:8.2f}  Y {p["xyz"][1]:8.2f}  Z {p["xyz"][2]:8.2f}   '
                         f'(lệch kế hoạch {dx[0]:+.2f} {dx[1]:+.2f} {dx[2]:+.2f})')
            if ct.get('seq'):
                L.append(f'\n--seq "{ct["seq"]}"')
        else:
            L.append('\n(không có quỹ đạo đã chỉnh: file cũ hoặc chưa lưu điểm nào)')
        if d.get('suggest_hole_offset_mm'):
            L.append(f'\nĐề xuất hole_offset_mm: {d["suggest_hole_offset_mm"]}')
        self.detail.setPlainText('\n'.join(L))

    def shutdown(self):
        self.points.shutdown()
        self.con.shutdown()
