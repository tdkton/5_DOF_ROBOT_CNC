"""Thay mui (1 class, 2 ban - GD3 2026-12-25): chon mui (lo G1..G4) va NAP / NHA / DOI mui qua tools/tool_cycle_run.py.
mode='real' = VAN HANH > Thay khoan (PLC THAT); mode='sim' = MO PHONG > Thay khoan (cung script, cung kiem tra, PLC gia).

GUI chi la ban phim (--stdin-keys): tool_cycle_run tu kiem override_max, D325 = 3 (xac nhan goc o nut chung dau tab), precheck PLC
(M139 / M110 / M111 / M116, Servo ON), chay thu gia lap truoc; cau hoi 'yes' do cong chay that tra loi (gui/real_gate.py).
Tham so quy trinh (approach, press, load_turns, rpm, mouth_z_mm)
lay tu config.yaml tool_change. Loi / STOP: CLI dung spindle + 4 truc, KHONG ve home, KHONG nha D520.
"""
import re
from pathlib import Path

from qtpy import QtCore, QtGui, QtWidgets
from robot.config import N_SLOT

from gui.proc_console import ProcConsole, free_plc_for_cli, guard_step_box, plc_blocked
from gui.tighten_info import TightenInfo

ROOT = Path(__file__).resolve().parents[1]
TOOL = ROOT / 'tools' / 'tool_cycle_run.py'
OVR_MAX_GUI = 0.45      # 2026-12-28 nguoi van hanh yeu cau nang tran 0.35 -> 0.45 (= override_max); mac dinh 0.4
OVR_DEFAULT_GUI = 0.4
MODES = (('load', 'NẠP mũi từ lỗ'), ('unload', 'NHẢ (trả) mũi về lỗ'), ('swap', 'ĐỔI mũi: trả về lỗ cũ rồi nạp lỗ mới'))
RE_STEP = re.compile(r'\[(\d+)/(\d+)\] (.*)')


def _btn(text, slot, color=None, tip=''):
    b = QtWidgets.QPushButton(text)
    b.clicked.connect(slot)
    if color:
        b.setStyleSheet(f'QPushButton {{ background: {color}; color: white; font-weight: bold; padding: 6px }}'
                        'QPushButton:disabled { background: #bbb; }')
    if tip:
        b.setToolTip(tip)
    return b


class ToolChangePanel(QtCore.QObject):
    def __init__(self, win, mode='real'):
        super().__init__(win)
        self.win = win
        self.sim = mode == 'sim'

    def build(self):
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)
        v.setContentsMargins(4, 4, 4, 4)
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont))
        self.log.setStyleSheet('font-size: 11px')
        self.log.setMinimumHeight(220)
        self.con = ProcConsole(self.win, self.log, ROOT)
        self.con.line.connect(self._on_line)
        self.con.state.connect(self._on_state)

        g = QtWidgets.QGroupBox('Chọn mũi khoan / thao tác')
        f = QtWidgets.QFormLayout(g)
        self.cb_mode = QtWidgets.QComboBox()
        for k, t in MODES:
            self.cb_mode.addItem(t, k)
        self.sp_slot = QtWidgets.QSpinBox()
        self.sp_slot.setRange(1, N_SLOT)
        self.sp_slot.setPrefix('G')
        self.sp_slot.setToolTip('NẠP: lỗ chứa mũi cần lấy · NHẢ: lỗ (trống) để trả mũi về · ĐỔI: lỗ chứa mũi mới')
        self.sp_from = QtWidgets.QSpinBox()
        self.sp_from.setRange(1, N_SLOT)
        self.sp_from.setValue(2)
        self.sp_from.setPrefix('G')
        self.sp_from.setToolTip('ĐỔI: lỗ (trống) để trả mũi đang gắn về')
        if not self.sim:                                             # that: tra mui ve dung lo cua mui dang gan (o chung dau tab)
            self.sp_from.setReadOnly(True)
            self.sp_from.setButtonSymbols(QtWidgets.QAbstractSpinBox.NoButtons)
            self.sp_from.setToolTip('ĐỔI: trả mũi đang gắn về lỗ của nó, theo ô "Mũi đang gắn" ở đầu tab.')
        self.sp_ov = QtWidgets.QDoubleSpinBox()
        self.sp_ov.setRange(0.05, OVR_MAX_GUI)
        self.sp_ov.setDecimals(2)
        self.sp_ov.setSingleStep(0.05)
        self.sp_ov.setValue(OVR_DEFAULT_GUI)
        self.sp_ov.setToolTip(f'Tối đa {OVR_MAX_GUI:g}. tool_cycle_run còn tự kiểm override_max trong config.ini.')
        self.cb_step = QtWidgets.QCheckBox('Từng bước (chờ bấm "Bước tiếp" trước MỖI bước)')
        guard_step_box(self.cb_step, self.win)
        self.cb_step.setToolTip('--step. Mặc định TẮT, bấm bật phải xác nhận. Nên bật cho các lần chạy thật đầu tiên.')
        f.addRow('Thao tác:', self.cb_mode)
        f.addRow('Lỗ mũi:', self.sp_slot)
        self.lbl_from = QtWidgets.QLabel('Trả mũi cũ về:')
        f.addRow(self.lbl_from, self.sp_from)
        f.addRow('Override:', self.sp_ov)
        f.addRow(self.cb_step)
        v.addWidget(g)
        self.cb_mode.currentIndexChanged.connect(self._mode_changed)
        self._mode_changed()

        self.b_run = (_btn('▶ Chạy mô phỏng (PLC giả) → XEM TRƯỚC', self.run, '#2e7d32',
                           tip='Cùng kế hoạch và kiểm tra hình học với VẬN HÀNH › Thay khoan (tools/tool_cycle_run.py), chạy trên PLC giả.')
                      if self.sim else
                      _btn('Chạy THẬT với PLC', self.run, '#b00020',
                           tip='Lập kế hoạch, chạy thử PLC giả, kiểm PLC (D325 = 3, servo, an toàn) rồi chờ yes '
                               '(xem trước nếu bật ở đầu tab).'))
        self.tq_info = TightenInfo(self.con, self._tq_holes, self.sim)
        v.addWidget(self.tq_info)
        v.addWidget(self.b_run)

        self.lbl_mode = QtWidgets.QLabel()
        self.lbl_mode.setAlignment(QtCore.Qt.AlignCenter)
        v.addWidget(self.lbl_mode)
        self.lbl_step = QtWidgets.QLabel('Bước: -')
        self.lbl_step.setWordWrap(True)
        self.lbl_step.setStyleSheet('font-weight: bold')
        v.addWidget(self.lbl_step)
        hb = QtWidgets.QHBoxLayout()
        self.b_next = _btn('▶ Bước tiếp (Enter)', lambda: self.con.send(''), '#1f4e8c', tip='--step: chạy bước đang chờ')
        self.b_stop = _btn('■ STOP (Esc)', lambda: self.con.stop_now(), '#d50000',
                           tip='Dừng spindle + 4 trục, KHÔNG về home, KHÔNG nhả D520. E-stop thật vẫn là cách dừng chính.')
        self.b_stop.setMinimumHeight(40)
        hb.addWidget(self.b_next)
        hb.addWidget(self.b_stop)
        v.addLayout(hb)
        note = QtWidgets.QLabel('Cùng script với VẬN HÀNH › Thay khoan. Khác máy thật: thời gian là của PLC giả (lệch tới vài chục %), '
                                'spindle giả luôn căn góc / xoay đúng, không có cảm biến mũi.' if self.sim else
                                'Thông số quy trình lấy từ config.yaml tool_change (mouth_z_mm = 130 đo trên gá CŨ: calib lại '
                                'trên gá mới trước khi chạy thật). Khi chạy THẬT, GUI tắt kết nối MC của mình và bật "Nhận từ '
                                'ptp_list" để khung 3D theo robot. Lỗi giữa chừng: robot dừng tại chỗ, đầu kẹp có thể còn trong lỗ gá: '
                                'tìm nguyên nhân rồi dùng nút "Rút an toàn…" đầu tab (hoặc JOG đúng hướng).')
        note.setWordWrap(True)
        note.setStyleSheet('color: #666; font-size: 11px')
        v.addWidget(note)
        tabs = QtWidgets.QTabWidget()
        tabs.addTab(self._build_points(), 'Điểm W1→W4')
        tabs.addTab(self._build_params(), 'Thông số')
        tabs.addTab(self.log, 'Log')
        v.addWidget(tabs, 1)
        self.tabs = tabs
        if self.sim:
            for x in (self.cb_step, self.b_next):
                x.setVisible(False)
        else:
            self.win.gate.changed.connect(self._sync_held)
            self._sync_held()
        self.con.state.connect(lambda on: on and tabs.setCurrentWidget(self.log))
        for s in (self.sp_slot, self.sp_from):
            s.valueChanged.connect(self.refresh_points)
        self.cb_mode.currentIndexChanged.connect(self.refresh_points)
        self.sp_ov.valueChanged.connect(self.refresh_points)
        self.refresh_points()
        self._on_state(False)
        return w

    # ---- bang diem W1..W4 + thong so (chi doc, tinh tu config.yaml, khong ghi gi) ----
    def _table(self, headers):
        t = QtWidgets.QTableWidget(0, len(headers))
        t.setHorizontalHeaderLabels(headers)
        t.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        t.verticalHeader().setVisible(False)
        t.setAlternatingRowColors(True)
        t.setStyleSheet('font-size: 11px')
        t.horizontalHeader().setStretchLastSection(True)
        return t

    def _build_points(self):
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)
        v.setContentsMargins(2, 2, 2, 2)
        self.tb_pts = self._table(['Lỗ', 'Điểm', 'Kiểu', 'X', 'Y', 'Z', 'Z−miệng', 'q1°', 'q2°', 'q3°', 'q4°', 'Mô tả'])
        v.addWidget(self.tb_pts, 1)
        self.lbl_pts = QtWidgets.QLabel()
        self.lbl_pts.setWordWrap(True)
        self.lbl_pts.setStyleSheet('font-size: 11px')
        v.addWidget(self.lbl_pts)
        v.addWidget(_btn('Nạp lại config.yaml', self.refresh_points,
                         tip='Đọc lại config.yaml tool_change / spindle và tính lại điểm (không ghi gì).'))
        return w

    def _build_params(self):
        self.tb_par = self._table(['Thông số', 'Giá trị', 'Ghi chú'])
        return self.tb_par

    @staticmethod
    def _fill(t, rows, colors=None):
        t.setRowCount(len(rows))
        for i, r in enumerate(rows):
            for j, val in enumerate(r):
                it = QtWidgets.QTableWidgetItem(val)
                if j < len(r) - 1 and val[:1] in '-0123456789':
                    it.setTextAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
                if colors and colors[i]:
                    it.setBackground(QtGui.QColor(colors[i]))
                t.setItem(i, j, it)
        t.resizeColumnsToContents()

    def _holes(self):
        """-> [(k 0..3, 'nap'/'tra')] theo thu tu chay."""
        g, mode = self.sp_slot.value() - 1, self.cb_mode.currentData()
        if mode == 'swap':
            return [(self.sp_from.value() - 1, 'trả'), (g, 'nạp')]
        return [(g, 'nạp' if mode == 'load' else 'trả')]

    def _tq_holes(self):
        h = self._holes()
        return [k + 1 for k, a in h if a == 'nạp'], [k + 1 for k, a in h if a == 'trả']

    def refresh_points(self, *_):
        if hasattr(self, 'tq_info'):
            self.tq_info.refresh()
        if not hasattr(self, 'tb_pts'):
            return
        try:
            from robot import tool_cycle as tcy, yaml_cfg, trajectory as tj
            from robot.planner import PITCH
            import numpy as np
            cfg = yaml_cfg.load()
            y, sp = cfg.tool_change, cfg.spindle
            rc = tcy.rack_cfg(y)
        except Exception as e:                                      # config.yaml sai: bao, khong lam do GUI
            self.lbl_pts.setText(f'<span style="color:#b00020">Không đọc được config.yaml: {e}</span>')
            self.tb_pts.setRowCount(0)
            self.tb_par.setRowCount(0)
            return
        win = self.win
        has_ik = getattr(win, 'cfg', None) is not None and getattr(win, 'robot', None) is not None
        rows, colors, bad, q = [], [], [], np.zeros(4)
        spec = (('W1', 'standby', 'PTP', 'điểm chờ trên lỗ (đầu mũi ra hẳn khỏi lỗ)'),
                ('W2', 'app', 'LINE', f'vị trí chờ: trên miệng {y.approach_mm:g} mm, căn lục giác, khoá D520=1'),
                ('W3', 'press', 'LINE', f'ép: dưới miệng {y.press_mm:g} mm, xoay ren'),
                ('W4', 'lift', 'LINE', f'nâng: trên miệng {y.lift_mm:g} mm, nhả D520=0'))
        for n, (k, act) in enumerate(self._holes()):
            P = tcy.hole_points(k, rc, y)
            for key, nm, kind, desc in spec:
                p = P[nm]
                qs = ['-'] * 4
                if has_ik:
                    q1 = tj.ik_solver(win.cfg, win.robot, q)(np.asarray(p, float), PITCH)   # seed = diem truoc (nhu planner)
                    if q1 is None:
                        bad.append(f'G{k + 1} {key}')
                        qs = ['IK lỗi'] * 4
                    else:
                        q = np.asarray(q1, float)
                        qs = [f'{d:.2f}' for d in np.degrees(q)]
                rows.append([f'G{k + 1} ({act})', key, kind, f'{p[0]:.2f}', f'{p[1]:.2f}', f'{p[2]:.2f}',
                             f'{p[2] - P["top"]:+.1f}', *qs, desc])
                colors.append('#fff3e0' if n else None)
        self._fill(self.tb_pts, rows, colors)
        ks = sorted({k for k, _ in self._holes()})
        hz = ', '.join(f'G{k + 1} {tcy.standby_height(k, y):g}' for k in ks)
        mz = 'config.yaml mouth_z_mm' if y.mouth_z_mm is not None else 'mô hình CAD gá'
        txt = (f'Miệng lỗ z = {P["top"]:.1f} mm ({mz}). W1 cao hơn miệng: {hz} mm = max(79,5; approach; lift; độ nhô mũi + 15). '
               'Sau W4: LINE lên cao W1 rồi PTP về HOME. Góc q tính IK (mũi chỉ xuống), chuỗi từ HOME; '
               'là số dự tính, không phải số đo.')
        if y.mouth_z_mm is not None and abs(y.mouth_z_mm - float(tcy.tool_rack.HOLE_Z_LOCAL)) > 0.5:
            txt += (f' <b style="color:#b00020">mouth_z_mm = {y.mouth_z_mm:g} (gá cũ) ≠ miệng gá mới trong mô hình '
                    f'{tcy.tool_rack.HOLE_Z_LOCAL:g}: calib lại trước khi chạy thật.</b>')
        if bad:
            txt += f' <b style="color:#b00020">IK lỗi: {", ".join(bad)}.</b>'
        self.lbl_pts.setText(txt)

        off = '; '.join(f'G{k + 1}: ({y.hole_offset_mm[k][0]:g}, {y.hole_offset_mm[k][1]:g})' for k in ks)
        fwd = y.load_direction == 'forward'
        par = [
            ('mouth_z_mm', f'{y.mouth_z_mm:g}' if y.mouth_z_mm is not None else 'None (CAD)', 'cao miệng lỗ so với mặt bàn (mm)'),
            ('approach_mm', f'{y.approach_mm:g}', 'W2 trên miệng'),
            ('press_mm', f'{y.press_mm:g}', 'W3 dưới miệng (ép lò xo)'),
            ('lift_mm', f'{y.lift_mm:g}', 'W4 trên miệng'),
            ('h_standby', hz, 'W1 trên miệng = max(79,5; approach; lift; độ nhô mũi + 15)'),
            ('load_turns (siết)', '; '.join(f'G{k + 1}: {y.load_turns[k]:g}' for k in ks), 'vòng siết khi nạp, riêng từng lỗ (đổi ở CALIBRATION > Thử nạp/nhả)'),
            ('tighten_mode', y.tighten_mode + (f' ({y.tighten_torque_pct:g} %)' if y.by_torque else ''), 'cách siết: turns = đủ số vòng, torque = tới khi chạm giới hạn torque'),
            ('nhả', '; '.join(f'G{k + 1}: {y.thread(k)[2]}' for k in ks), 'vòng nhả khi trả mũi = siết + 0,5, làm tròn lên vòng nguyên'),
            ('load_direction', y.load_direction, f'nạp quay {"thuận" if fwd else "ngược"}, nhả quay {"ngược" if fwd else "thuận"}'),
            ('rpm', f'{y.rpm:g}', 'tốc độ spindle khi siết / nhả'),
            ('dwell_after_press_s', f'{y.dwell_after_press_s:g}', 'chờ sau khi ép (s)'),
            ('dwell_after_turn_s', f'{y.dwell_after_turn_s:g}', 'chờ sau khi xoay (s)'),
            ('align_before_descent', str(y.align_before_descent), 'căn góc lục giác trước khi hạ'),
            ('spindle.align_rpm', f'{sp.align_rpm:g}', 'tốc độ căn góc'),
            ('spindle.index_deg', f'{sp.index_deg:g}', 'chu kỳ góc lục giác'),
            ('spindle.hex_offset_deg', f'{sp.hex_offset_deg:g}', 'lệch góc lục giác'),
            ('spindle.align_tol_deg', f'{sp.align_tol_deg:g}', 'dung sai căn góc'),
            ('chuck_len_mm', f'{y.chuck_len_mm:g}', 'dài đầu kẹp dưới thân spindle (GIẢ ĐỊNH, chưa đo)'),
            ('clearance_min_mm', f'{y.clearance_min_mm:g}', 'khe hở tối thiểu thân spindle - đỉnh gá'),
            ('hole_offset_mm', off, 'bù XY lỗ (calib)'),
            ('rack (x, y, xoay)', f'({rc.cx:g}, {rc.cy:g}, {rc.rot_deg:g}°)', 'tâm gá khoan'),
            ('override', f'{self.sp_ov.value():g}', f'GUI giới hạn ≤ {OVR_MAX_GUI:g}'),
        ]
        self._fill(self.tb_par, [list(r) for r in par])

    def _sync_held(self):
        h = self.win.gate.held
        if h:
            self.sp_from.setValue(h)

    def _mode_changed(self, *_):
        sw = self.cb_mode.currentData() == 'swap'
        self.sp_from.setVisible(sw)
        self.lbl_from.setVisible(sw)

    def _args(self):
        a = ['--mode', self.cb_mode.currentData(), '--slot', str(self.sp_slot.value()), '--override', f'{self.sp_ov.value():g}']
        if self.cb_mode.currentData() == 'swap':
            a += ['--from-slot', str(self.sp_from.value())]
        return a

    def run(self, *_):
        real = not self.sim
        args = self._args()
        mode, g = self.cb_mode.currentData(), self.sp_slot.value()
        if mode == 'swap' and self.sp_from.value() == g:
            QtWidgets.QMessageBox.warning(self.win, 'Sai lỗ', 'ĐỔI mũi: lỗ trả về và lỗ nạp phải khác nhau.')
            return
        if real:
            why = self.win.gate.held_block({'load': 0, 'unload': g, 'swap': self.sp_from.value()}[mode],
                                           {'load': f'NẠP G{g}', 'unload': f'NHẢ về G{g}', 'swap': 'ĐỔI mũi'}[mode])
            why = why or plc_blocked(self.win)
            if why:
                QtWidgets.QMessageBox.warning(self.win, 'Không chạy được', why)
                return
            state = {'load': f'Đầu kẹp spindle TRỐNG, lỗ G{g} đang chứa mũi cần nạp',
                     'unload': f'Spindle đang gắn mũi, lỗ G{g} TRỐNG',
                     'swap': f'Spindle đang gắn mũi, lỗ G{self.sp_from.value()} TRỐNG, lỗ G{g} chứa mũi mới'}[mode]
            if self.cb_step.isChecked():
                args.append('--step')
            title = {'load': f'Nạp mũi G{g} THẬT', 'unload': f'Nhả mũi về G{g} THẬT',
                     'swap': f'Đổi mũi G{self.sp_from.value()} → G{g} THẬT'}[mode]
            if not self.win.gate.before_start(title, [
                    'Robot đang ở HOME (các khớp về 0)', state,
                    'Có che chắn, không ai ở gần gá',
                    'Không có chương trình dòng lệnh nào khác đang nối PLC (GX Works2 qua USB thì được)',
                    'mouth_z_mm trong config.yaml đúng với gá đang lắp']):
                return
            ok, why = free_plc_for_cli(self.win)                    # chi doi ket noi khi nguoi van hanh da dong y
            if not ok:
                QtWidgets.QMessageBox.warning(self.win, 'Không chạy được', why)
                return
            args += ['--real', '--stdin-keys']                       # khong --confirm-home: CLI doi D325 = 3 (xac nhan goc rieng)
            self.con.start(TOOL, args, real=True, title=title)
            return
        self.con.start(TOOL, args, real=False, title=f'Thay mũi giả lập ({mode} G{g})')

    def _on_state(self, on):
        real = on and self.con.real
        self.lbl_mode.setText('ĐANG CHẠY THẬT · PLC thật' if real else ('Đang chạy giả lập' if on else 'Chưa chạy'))
        self.lbl_mode.setStyleSheet('color: white; font-weight: bold; padding: 3px; background: '
                                    + ('#b00020' if real else ('#2e7d32' if on else '#777')))
        self.b_next.setEnabled(real and self.cb_step.isChecked())
        self.b_stop.setEnabled(on)
        for x in (self.b_run, self.cb_mode, self.sp_slot, self.sp_from, self.sp_ov, self.cb_step):
            x.setEnabled(not on)
        ps = getattr(self.win, 'pulse', None)
        if ps is not None and hasattr(ps, 'b_live'):                  # luc dung GUI tab VAN HANH co the chua tao
            ps.b_live.setEnabled(not real)
            if getattr(ps, 'jogp', None) is not None:
                ps.jogp.chk_real.setEnabled(not real)
            if getattr(ps, 'spinp', None) is not None and not ps.spinp.real_active():
                ps.spinp.chk_real.setEnabled(not real)              # PLC chi 1 ket noi MC: khong cho bat spindle that

    def _on_line(self, ln):
        m = RE_STEP.search(ln)
        if m:
            self.lbl_step.setText(f'Bước {m.group(1)}/{m.group(2)}: {m.group(3)}')
        elif 'Enter = chay buoc nay' in ln:
            self.lbl_step.setText(self.lbl_step.text() + '  → chờ "Bước tiếp"')

    def shutdown(self):
        self.con.shutdown()
