"""Tab CALIBRATION: chay calibration/calib.py (che do confirm) tu GUI, GIA LAP hoac PLC THAT, dan tung diem bang nut, doc diem,
cuoi phien log QUY DAO DA CHINH (diem that da luu W1..W4 + chuoi --seq ptp_list) vao calibration/results/*.json.

GUI chi la ban phim cho calib.py (qua --stdin-keys): moi kiem tra cua CLI giu nguyen (override_max, --confirm-home, precheck PLC,
cau XAC NHAN do nguoi van hanh go). KHONG tu sua config.yaml. Ban truoc: _backup/calib_truoc_gui_2026-12-22/.
"""
import json
import re
import time
from pathlib import Path

from qtpy import QtCore, QtGui, QtWidgets

from gui.proc_console import ConfirmRealDialog, ProcConsole, free_plc_for_cli, plc_blocked

ROOT = Path(__file__).resolve().parents[1]                     # PC_Code
CALIB = ROOT / 'calibration' / 'calib.py'
PTP_LIST = ROOT / 'plc_link' / 'ptp_list.py'
RESULTS = ROOT / 'calibration' / 'results'
TRAJS = ('nap', 'nha', 'nap_nha', 'nap_test_nha')
OVR_MAX_GUI = 0.35                                              # 2026-12-22 nguoi van hanh yeu cau nang 0.25 -> 0.35 (gia lap + that)
OVR_DEFAULT_GUI = 0.35
RE_AT = re.compile(r'DEN (W\d)\. THAT: (.*)')
RE_REAL = re.compile(r'THAT: (X .*)')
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
        self.last_file = None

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
        t.addTab(scrolled(self._page_prep(page)), '① Chuẩn bị')
        t.addTab(scrolled(self._page_steps(page)), '② Dẫn điểm')
        t.addTab(scrolled(self._page_results(page)), '③ Kết quả')
        from gui.cam2_calib_panel import Cam2CalibPanel
        self.cam2 = Cam2CalibPanel(self.win)
        t.addTab(scrolled(self.cam2.build()), '④ Camera 2')       # scrolled: khong khoa splitter
        self._on_state(False)
        return t

    def _page_prep(self, page):
        w, v = page()
        g = QtWidgets.QGroupBox('Thông số lần calibration')
        f = QtWidgets.QFormLayout(g)
        self.sp_slot = QtWidgets.QSpinBox()
        self.sp_slot.setRange(1, 4)
        self.sp_slot.setValue(2)
        self.sp_slot.setPrefix('G')
        self.cb_traj = QtWidgets.QComboBox()
        self.cb_traj.addItems(TRAJS)
        self.cb_traj.setToolTip('nap: lấy mũi · nha: trả mũi · nap_nha · nap_test_nha: lấy, quay thử rồi trả')
        self.sp_mz = QtWidgets.QDoubleSpinBox()
        self.sp_mz.setRange(80.0, 200.0)
        self.sp_mz.setDecimals(1)
        self.sp_mz.setSingleStep(0.5)
        self.sp_mz.setSuffix(' mm')
        self.sp_mz.setValue(_mouth_z_default())
        self.sp_mz.setToolTip('Độ cao miệng lỗ THẬT (mặc định config.yaml tool_change.mouth_z_mm).\n'
                              'Gá dao mới (2026-12-22): CAD 125,5 mm; 130 là số đo trên gá CŨ -> đo lại bằng chính phiên này.')
        self.sp_ov = QtWidgets.QDoubleSpinBox()
        self.sp_ov.setRange(0.05, OVR_MAX_GUI)
        self.sp_ov.setDecimals(2)
        self.sp_ov.setSingleStep(0.05)
        self.sp_ov.setValue(OVR_DEFAULT_GUI)
        self.sp_ov.setToolTip(f'Tối đa {OVR_MAX_GUI:g} (mặc định {OVR_DEFAULT_GUI:g}). calib.py còn tự kiểm override_max trong config.ini.')
        f.addRow('Lỗ gá:', self.sp_slot)
        f.addRow('Quỹ đạo:', self.cb_traj)
        f.addRow('Miệng lỗ z:', self.sp_mz)
        f.addRow('Override:', self.sp_ov)
        v.addWidget(g)

        self.b_prev = _btn('Xem trước quỹ đạo (giả lập)', self.run_preview,
                           tip='calib.py ... --preview: chỉ lập quỹ đạo, hiện ở tab XEM TRƯỚC. Không nối PLC.')
        self.b_sim = _btn('Chạy phiên dẫn điểm GIẢ LẬP', lambda: self.run_session(False), '#2e7d32',
                          tip='PLC giả + spindle giả: tập dẫn điểm, kiểm quy trình. Kết quả ghi *_sim_*.json (không phải số đo).')
        self.b_real = _btn('Kết nối PLC THẬT và calib', lambda: self.run_session(True), '#b00020',
                           tip='calib.py ... --real --confirm-home --stdin-keys. Hỏi xác nhận 2 lần. Lệnh dẫn điểm ở tab ②.')
        for b in (self.b_prev, self.b_sim, self.b_real):
            v.addWidget(b)
        note = QtWidgets.QLabel('Khi chạy THẬT: GUI tự tắt "Theo dõi PLC", JOG / Spindle thật (PLC chỉ nhận 1 kết nối MC) và bật '
                                '"Nhận từ ptp_list" để khung 3D theo robot thật. Đóng GX Works2 monitor trước. '
                                'Dừng: nút THOÁT (Esc) ở tab ② hoặc E-stop thật (cách dừng chính).')
        note.setWordWrap(True)
        note.setStyleSheet('color: #666; font-size: 11px')
        v.addWidget(note)
        g2 = QtWidgets.QGroupBox('Lệnh CLI tương đương (copy)')
        l2 = QtWidgets.QVBoxLayout(g2)
        self.ed_cmd = QtWidgets.QLineEdit()
        self.ed_cmd.setReadOnly(True)
        self.ed_cmd.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont))
        bc = _btn('Copy lệnh', lambda: QtWidgets.QApplication.clipboard().setText(self.ed_cmd.text()))
        l2.addWidget(self.ed_cmd)
        l2.addWidget(bc)
        v.addWidget(g2)
        for s in (self.sp_slot, self.sp_mz, self.sp_ov):
            s.valueChanged.connect(self._update_cmd)
        self.cb_traj.currentIndexChanged.connect(self._update_cmd)
        self._update_cmd()
        v.addStretch(1)
        return w

    def _page_steps(self, page):
        w, v = page()
        self.lbl_mode = QtWidgets.QLabel()
        self.lbl_mode.setAlignment(QtCore.Qt.AlignCenter)
        v.addWidget(self.lbl_mode)
        self.lbl_at = QtWidgets.QLabel('Điểm: -')
        self.lbl_at.setStyleSheet('font-weight: bold')
        self.lbl_real = QtWidgets.QLabel('THẬT: -')
        self.lbl_real.setWordWrap(True)
        self.lbl_real.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont))
        v.addWidget(self.lbl_at)
        v.addWidget(self.lbl_real)

        g = QtWidgets.QGroupBox('Nhích (đường thẳng, có kiểm IK / giới hạn mềm / z_min)')
        gl = QtWidgets.QGridLayout(g)
        self.cb_step = QtWidgets.QComboBox()
        for s in ('0.2', '0.5', '1', '2', '5', '10'):
            self.cb_step.addItem(f'{s} mm', s)
        self.cb_step.setCurrentIndex(2)
        gl.addWidget(QtWidgets.QLabel('Bước:'), 0, 0)
        gl.addWidget(self.cb_step, 0, 1, 1, 2)
        self.jog_btns = []
        for r, ax in enumerate('xyz'):
            for c, sg in enumerate('-+'):
                b = _btn(f'{ax.upper()}{sg}', lambda _=False, a=ax, s=sg: self.con.send(f'{a}{s}{self.cb_step.currentData()}'))
                gl.addWidget(b, r + 1, c + 1)
                self.jog_btns.append(b)
            gl.addWidget(QtWidgets.QLabel(ax.upper()), r + 1, 0)
        v.addWidget(g)

        g2 = QtWidgets.QGroupBox('Lệnh tại điểm')
        hl = QtWidgets.QGridLayout(g2)
        self.cmd_btns = [
            _btn('READ (đọc điểm)', lambda: self.con.send('read'), tip='In điểm THẬT + lệch so với kế hoạch'),
            _btn('TIẾP TỤC (lưu điểm)', lambda: self.con.send('TT'), '#1f4e8c', tip='Lưu điểm hiện tại cho W này rồi đi tiếp'),
            _btn('XUỐNG (W2 → W3 vào lỗ)', lambda: self.con.send('XUONG'), '#a45a00', tip='Chỉ dùng ở W2, sau khi đã căn X/Y'),
            _btn('VỀ HOME', lambda: self.con.send('VE HOME'), tip='Lên thẳng ra khỏi gá rồi PTP về home'),
            _btn('BỎ QUA quay thử', lambda: self.con.send('BO QUA'), tip='nap_test_nha: không quay thử'),
        ]
        for k, b in enumerate(self.cmd_btns):
            hl.addWidget(b, k // 2, k % 2)
        self.ed_raw = QtWidgets.QLineEdit()
        self.ed_raw.setPlaceholderText('lệnh gõ tay, vd. x+0.3, QUAY 20')
        self.ed_raw.returnPressed.connect(self._send_raw)
        b_raw = _btn('Gửi', self._send_raw)
        self.cmd_btns.append(b_raw)
        hl.addWidget(self.ed_raw, 3, 0)
        hl.addWidget(b_raw, 3, 1)
        v.addWidget(g2)

        self.b_stop = _btn('■ THOÁT NGAY (Esc)', self.con.stop_now, '#d50000',
                           tip='STOP spindle + 4 trục, không di chuyển thêm, không RESET, không về home. E-stop thật vẫn là cách dừng chính.')
        self.b_stop.setMinimumHeight(44)
        v.addWidget(self.b_stop)
        v.addWidget(self.log, 1)                                 # Esc: phim tat chung trong main_window (dung moi tien trinh)
        return w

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
        hb = QtWidgets.QHBoxLayout()
        self.b_seq_prev = _btn('Xem trước quỹ đạo đã chỉnh (giả lập)', self.preview_corrected,
                               tip='ptp_list.py --seq "..." --preview: chỉ lập + hiện ở XEM TRƯỚC, không nối PLC')
        self.b_seq_copy = _btn('Copy --seq', lambda: QtWidgets.QApplication.clipboard().setText(self._sel_seq() or ''))
        hb.addWidget(self.b_seq_prev)
        hb.addWidget(self.b_seq_copy)
        v.addLayout(hb)
        note = QtWidgets.QLabel('Chỉ đọc. File *_sim_* là giả lập, không phải số đo. Muốn áp dụng: sửa tay config.yaml '
                                'tool_change.hole_offset_mm / mouth_z_mm (hoặc báo Claude). z trong quỹ đạo đã chỉnh là vị trí đã '
                                'nhích tới, không phải đo chạm.')
        note.setWordWrap(True)
        note.setStyleSheet('color: #666; font-size: 11px')
        v.addWidget(note)
        self.load_results()
        return w

    # ------------------------------------------------------------------ hanh dong ----
    def _args(self):
        return [self.cb_traj.currentText(), 'confirm', '--slot', str(self.sp_slot.value()),
                '--override', f'{self.sp_ov.value():g}', '--mouth-z', f'{self.sp_mz.value():g}']

    def _update_cmd(self, *_):
        self.ed_cmd.setText('.\\calib.bat ' + ' '.join(self._args()) + ' --real --confirm-home')
        self.ed_cmd.setCursorPosition(0)

    def _send_raw(self):
        t = self.ed_raw.text().strip()
        if t:
            self.con.send(t)
            self.ed_raw.clear()

    def run_preview(self):
        self.con.start(CALIB, self._args() + ['--preview'], real=False)

    def run_session(self, real):
        args = self._args()
        if real:
            why = plc_blocked(self.win)
            if why:
                QtWidgets.QMessageBox.warning(self.win, 'Không chạy được', why)
                return
            traj = self.cb_traj.currentText()
            chuck = ('đầu kẹp spindle TRỐNG, lỗ G{0} đang giữ mũi cần nạp' if traj.startswith('nap')
                     else 'mũi đang gắn trên spindle, lỗ G{0} TRỐNG').format(self.sp_slot.value())
            dlg = ConfirmRealDialog(self.win, 'Calibration THẬT',
                                    ['Robot đang ở HOME (các khớp về 0)', chuck,
                                     'Tay cạnh E-stop, có che chắn, không ai ở gần gá',
                                     'GX Works2 monitor / plc_cli / chương trình khác đã ngắt khỏi PLC',
                                     f'Miệng lỗ z = {self.sp_mz.value():g} mm là số đúng cho gá đang lắp'],
                                    '.\\calib.bat ' + ' '.join(args) + ' --real --confirm-home --stdin-keys')
            if dlg.exec() != QtWidgets.QDialog.Accepted:
                return
            ok, why = free_plc_for_cli(self.win)                    # chi doi ket noi khi nguoi van hanh da dong y
            if not ok:
                QtWidgets.QMessageBox.warning(self.win, 'Không chạy được', why)
                return
            args += ['--real', '--confirm-home', '--stdin-keys']
        if self.con.start(CALIB, args, real=real):
            self.tabs.setCurrentIndex(1)

    def preview_corrected(self):
        seq = self._sel_seq()
        if not seq:
            QtWidgets.QMessageBox.information(self.win, 'Chưa có', 'File chọn chưa có quỹ đạo đã chỉnh đủ 4 điểm.')
            return
        self.con.start(PTP_LIST, ['--seq', seq, '--override', f'{self.sp_ov.value():g}', '--preview'], real=False)

    # ------------------------------------------------------------------ cap nhat ----
    def _on_state(self, on):
        real = on and self.con.real
        self.lbl_mode.setText('ĐANG CHẠY THẬT · PLC thật' if real else ('Đang chạy giả lập' if on else 'Chưa chạy'))
        self.lbl_mode.setStyleSheet('color: white; font-weight: bold; padding: 3px; background: '
                                    + ('#b00020' if real else ('#2e7d32' if on else '#777')))
        for b in self.jog_btns + self.cmd_btns + [self.b_stop]:
            b.setEnabled(on)
        for b in (self.b_prev, self.b_sim, self.b_real, self.b_seq_prev):
            b.setEnabled(not on)
        for s in (self.sp_slot, self.cb_traj, self.sp_mz, self.sp_ov):
            s.setEnabled(not on)
        ps = getattr(self.win, 'pulse', None)
        if ps is not None and hasattr(ps, 'b_live'):                  # luc dung GUI tab VAN HANH co the chua tao
            ps.b_live.setEnabled(not real)
            if getattr(ps, 'jogp', None) is not None:
                ps.jogp.chk_real.setEnabled(not real)
            if getattr(ps, 'spinp', None) is not None and not ps.spinp.real_active():
                ps.spinp.chk_real.setEnabled(not real)              # PLC chi 1 ket noi MC: khong cho bat spindle that

    def _on_line(self, ln):
        m = RE_AT.search(ln)
        if m:
            self.lbl_at.setText(f'Đang ở {m.group(1)}')
            self.lbl_real.setText('THẬT: ' + m.group(2))
            return
        m = RE_REAL.search(ln)
        if m:
            self.lbl_real.setText('THẬT: ' + m.group(1))
        m = RE_FILE.search(ln)
        if m:
            self.last_file = Path(m.group(1).strip())
        if 'Go XAC NHAN' in ln or 'XEM TRUOC: id' in ln:
            self.tabs.setCurrentIndex(1)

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
        self.con.shutdown()
