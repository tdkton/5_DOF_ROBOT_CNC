"""Tab con MO PHONG > Tinh toan: QD75 -> driver -> motor -> hop so -> khop (J1..J4) + spindle, cap nhat theo mo phong.

Luoi: hang = dai luong, cot = J1 J2 J3 J4 Spindle + don vi. Ba nhom: Cau hinh / Trang thai / % gioi han.
Nhan ngan, giai thich nam trong tooltip (re chuot len hang). Nut Gon / Day du an cac hang chi tiet.

Toc do / gia toc khop tinh bang dao ham so (loc EMA) tu cac tu the nhan duoc (keo thanh truot, keo chuot, demo,
PTP thu). Nhom "Chay thu PTP" chay quy dao (bac 7 / S-curve / bac 5) theo THOI GIAN THUC.
Spindle: so LENH do mo phong dat qua set_spindle() (vd. tab Thay khoan dang phat). PLC that chua co ham doc toc do
spindle (spindle_link.status() khong co toc do) -> de '-', khong doan.
"""
import sys
import time

import numpy as np
from qtpy import QtCore, QtGui, QtWidgets

from gui.widgets import collapsible, load_set, save_set
from robot import trajectory as tj
from robot import yaml_cfg
from robot.config import ROOT
from robot.kinematics import wrap

WARN_BG, BAD_BG = QtGui.QColor('#fde3b5'), QtGui.QColor('#f6c4bd')
HDR_BG = QtGui.QColor('#e4eaf4')
SP = 4                                   # cot spindle
NA = '–'
SP_HW = 'MR-J3-10B + HF-KP13'            # driver + motor spindle (CLAUDE.md / config.yaml spindle)

GROUPS = (('cfg', 'Cấu hình'), ('st', 'Trạng thái'), ('pct', '% giới hạn'))

ROWS = [  # (khoa, nhan <= 3 tu, don vi, dinh dang, nhom, chi hien o che do Day du, tooltip)
    ('axis', 'Trục QD75', '', None, 'cfg', True,
     'Trục (Axis #) trong GX Works2. Thứ tự trục khác thứ tự khớp: J1 = Axis 2, J2 = Axis 1, J3 = Axis 4, J4 = Axis 3. '
     'Spindle: Axis 1 của module QD75MH4 (Shared/qd75_defs.py SP_AXIS).'),
    ('driver', 'Driver', '', None, 'cfg', True, f'Loại driver servo và vị trí trong tủ điện. Spindle: {SP_HW}.'),
    ('ratio', 'Hộp số', '', None, 'cfg', False,
     'Tỉ số N: motor quay N vòng thì khớp quay 1 vòng. Spindle: config.yaml spindle.gear_ratio.'),
    ('ppd', 'Xung / độ', 'xung/°', '{:,.2f}', 'cfg', False,
     'Số xung (đơn vị lệnh) cho 1° khớp = xung / vòng motor × N / 360. Spindle: units_per_rev × N / 360.'),
    ('res', 'Phân giải', '°/xung', '{:.5f}', 'cfg', True, 'Góc nhỏ nhất ứng với 1 xung = 1 / (xung / độ).'),
    ('q_deg', 'Góc khớp', '°', '{:,.2f}', 'st', False, 'Góc khớp thực sau hộp số, 0 = home.'),
    ('dir', 'Chiều quay', '', None, 'st', False,
     'Khớp: dấu tốc độ (+ / − / 0). Spindle: thuận (nạp ren) / ngược (nhả) / dừng.'),
    ('qd_deg', 'Tốc độ khớp', '°/s', '{:,.1f}', 'st', False, 'Tốc độ góc sau hộp số. Spindle: v/ph × 6.'),
    ('motor_rpm', 'Tốc độ motor', 'v/ph', '{:,.0f}', 'st', False,
     'Tốc độ trục motor trước hộp số = tốc độ khớp × N / 6. Spindle: số v/ph LỆNH của mô phỏng.'),
    ('pps', 'Tần số xung', 'xung/s', '{:,.0f}', 'st', False,
     'Tần số xung QD75 cấp cho driver = |tốc độ khớp| × xung / độ. Spindle: |v/ph| × units_per_rev / 60.'),
    ('soft_gap', 'Cách giới hạn', '°', '{:,.1f}', 'st', False,
     'Khoảng còn lại tới giới hạn mềm (giới hạn khớp nếu đang tắt giới hạn mềm). Vàng: < 5°, đỏ: đã vượt.'),
    ('motor_rev', 'Vòng motor', 'vòng', '{:,.2f}', 'st', True, 'Góc trục motor = xung / (xung lệnh mỗi vòng motor).'),
    ('pulse', 'Vị trí xung', 'xung', '{:,.0f}', 'st', True, 'Số xung tích lũy QD75 gửi driver từ home (có dấu).'),
    ('cmd', 'Lệnh QD75', '', '{:,.0f}', 'st', True,
     'Giá trị lệnh QD75 (Pr.1 = pulse). Bằng số xung khi bánh răng điện tử = 1 (Pr.3 = Pr.2).'),
    ('qdd_deg', 'Gia tốc khớp', '°/s²', '{:,.0f}', 'st', True,
     'Chạy PTP thử: lấy thẳng từ quỹ đạo. Kéo tay: đạo hàm số, chỉ để tham khảo.'),
    ('max_qd', 'Max tốc độ', '°/s', '{:,.1f}', 'st', True, 'Tốc độ khớp lớn nhất từ lúc bấm "Reset max".'),
    ('max_rpm', 'Max motor', 'v/ph', '{:,.0f}', 'st', True, 'Tốc độ motor lớn nhất từ lúc bấm "Reset max".'),
    ('max_pps', 'Max tần số', 'xung/s', '{:,.0f}', 'st', True, 'Tần số xung lớn nhất từ lúc bấm "Reset max".'),
    ('max_qdd', 'Max gia tốc', '°/s²', '{:,.0f}', 'st', True, 'Gia tốc khớp lớn nhất từ lúc bấm "Reset max".'),
    ('pr8_pct', '% Pr.8', '%', '{:.0f}', 'pct', False,
     'Tần số lệnh so với Pr.8 (giới hạn tốc độ QD75). Khớp: so với speed_limit_pps ĐỀ XUẤT trong config.ini, '
     'không phải giá trị đang cài trên PLC. Spindle: so với config.yaml qd75_speed_limit_units_s. '
     'Vàng > 80 %, đỏ > 100 %.'),
    ('vmax_pct', '% v_max', '%', '{:.0f}', 'pct', False, 'Tốc độ khớp so với v_max trong config.ini [motion_limits].'),
    ('rated_pct', '% định mức', '%', '{:.0f}', 'pct', False,
     'Tốc độ motor so với định mức (config.ini motor_rated_rpm). Spindle: so với config.yaml spindle.max_rpm.'),
    ('drill_pct', '% trần khoan', '%', '{:.0f}', 'pct', False,
     'Chỉ spindle: v/ph so với max_drill_rpm trong drill_materials.yaml.'),
    ('amax_pct', '% a_max', '%', '{:.0f}', 'pct', True, 'Gia tốc khớp so với a_max trong config.ini [motion_limits].'),
]
PCT_ROWS = {'pr8_pct', 'vmax_pct', 'rated_pct', 'drill_pct', 'amax_pct'}
KINDS = (('septic', 'Bậc 7 (êm nhất)'), ('scurve', 'S-curve 7 đoạn'), ('quintic', 'Bậc 5'))

STYLE = '''
QTableWidget { font-size: 11px; gridline-color: #e6e6e6; }
QHeaderView::section { font-size: 11px; padding: 1px 3px; }
QGroupBox { font-weight: 600; }
'''


def _fmt(fmt, v):
    """Dinh dang so, bo dau tru cua gia tri lam tron ve 0 ('-0.0' -> '0.0')."""
    t = fmt.format(v)
    return t[1:] if t.startswith('-') and not any(ch in t for ch in '123456789') else t


def _sp_axis():
    """Axis cua QD75MH4 noi servo spindle (Shared/qd75_defs.SP_AXIS); khong doc duoc -> None."""
    try:
        p = str(ROOT.parent / 'Shared')
        if p not in sys.path:
            sys.path.insert(0, p)
        import qd75_defs
        return int(qd75_defs.SP_AXIS)
    except Exception:
        return None


def _max_drill_rpm():
    try:
        from robot.cam2.config import load_drill
        return float(load_drill().max_rpm)              # = drill_materials.yaml max_drill_rpm
    except Exception:
        return None


class DrivePanel(QtWidgets.QWidget):
    """Widget nhung trong tab MO PHONG > Tinh toan (truoc 2026-12-24 la cua so roi DriveWindow)."""

    def __init__(self, main, drive):
        super().__init__()
        self.main, self.drive, self.cfg = main, drive, main.cfg
        self.lim = tj.load_limits()
        try:
            self.sp_cfg = yaml_cfg.load().spindle
        except Exception:
            self.sp_cfg = yaml_cfg.Spindle()
        self.sp_drill_max = _max_drill_rpm()
        self.setStyleSheet(STYLE)
        self.q = self.qd = self.qdd = np.zeros(4)
        self.t_last = None
        self.tip = None
        self.v_tip = 0.0
        self.play = None
        self.exact = None             # (qd, qdd) lay thang tu quy dao khi dang chay PTP thu
        self.source = 'đạo hàm số'
        self.sp = dict(rpm=None, fwd=True, src='')   # spindle: v/ph lenh (None = khong biet)
        self.full = 'full' in load_set('drive_view', ())
        self.reset_max()

        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(4, 4, 4, 4)
        lay.setSpacing(3)
        d = drive

        top = QtWidgets.QHBoxLayout()
        ppr = f'{d.ppr[0]:,.0f}' if np.allclose(d.ppr, d.ppr[0]) else ', '.join(f'{p:,.0f}' for p in d.ppr)
        chain = QtWidgets.QLabel(f'QD75 → driver ({ppr} xung/vòng) → motor → hộp số 1:N → khớp')
        chain.setStyleSheet('color: #444; font-size: 11px')
        chain.setToolTip('Lệnh QD75 (Pr.1 = pulse) → bánh răng điện tử QD75 (Pr.2 / (Pr.3 × Pr.4)) → xung PULSE/SIGN → '
                         'driver (xung lệnh / vòng motor) → motor → hộp số 1:N → khớp.\n'
                         'Xung / độ khớp = xung / vòng × N / 360.\n'
                         f'Spindle: QD75MH4 → {SP_HW}, {self.sp_cfg.units_per_rev:g} đơn vị / vòng, '
                         f'tỉ số {self.sp_cfg.gear_ratio:g}.')
        top.addWidget(chain, 1)
        self.btn_full = QtWidgets.QToolButton()
        self.btn_full.setCheckable(True)
        self.btn_full.setChecked(self.full)
        self.btn_full.setToolTip('Gọn: chỉ các hàng chính. Đầy đủ: thêm driver, phân giải, xung, gia tốc, giá trị max.')
        self.btn_full.toggled.connect(self._set_full)
        top.addWidget(self.btn_full)
        lay.addLayout(top)

        self.gear_lbl = QtWidgets.QLabel()
        self.gear_lbl.setStyleSheet('font-size: 11px')
        lay.addWidget(self.gear_lbl)

        # hang bang: tieu de nhom + cac hang du lieu
        self.layout_rows = []                          # ('hdr', khoa nhom) | ('row', chi so ROWS)
        for g, _ in GROUPS:
            self.layout_rows.append(('hdr', g))
            self.layout_rows += [('row', i) for i, r in enumerate(ROWS) if r[4] == g]
        self.row_of = {ROWS[i][0]: r for r, (k, i) in enumerate(self.layout_rows) if k == 'row'}

        n = len(self.layout_rows)
        self.table = QtWidgets.QTableWidget(n, 6)
        self.table.setHorizontalHeaderLabels(['J1', 'J2', 'J3', 'J4', 'Spindle', ''])
        self.table.horizontalHeaderItem(SP).setToolTip(f'Spindle: QD75MH4 → {SP_HW} (không phải khớp robot)')
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.setSelectionMode(QtWidgets.QAbstractItemView.NoSelection)
        self.table.setFocusPolicy(QtCore.Qt.NoFocus)
        hh = self.table.horizontalHeader()
        hh.setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
        hh.setSectionResizeMode(5, QtWidgets.QHeaderView.ResizeToContents)
        hh.setMinimumSectionSize(30)
        vh = self.table.verticalHeader()
        vh.setSectionResizeMode(QtWidgets.QHeaderView.Fixed)
        vh.setDefaultSectionSize(19)
        mono = QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont)
        mono.setPointSizeF(max(7.5, mono.pointSizeF() - 1.5))
        bold = QtGui.QFont()
        bold.setBold(True)
        labels = []
        for r, (kind, x) in enumerate(self.layout_rows):
            if kind == 'hdr':
                labels.append(dict(GROUPS)[x])
                it = QtWidgets.QTableWidgetItem('')
                it.setBackground(HDR_BG)
                self.table.setItem(r, 0, it)
                self.table.setSpan(r, 0, 1, 6)
                continue
            key, label, unit, _, _, _, tip = ROWS[x]
            labels.append(label)
            for c in range(6):
                it = QtWidgets.QTableWidgetItem('')
                it.setToolTip(tip)
                if c < 5:
                    it.setFont(mono)
                    it.setTextAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
                else:
                    it.setForeground(QtGui.QBrush(QtGui.QColor('#777')))
                    it.setTextAlignment(QtCore.Qt.AlignLeft | QtCore.Qt.AlignVCenter)
                self.table.setItem(r, c, it)
            self.table.item(r, 5).setText(unit)
        self.table.setVerticalHeaderLabels(labels)
        for r, (kind, x) in enumerate(self.layout_rows):
            hi = self.table.verticalHeaderItem(r)
            if kind == 'hdr':
                hi.setFont(bold)
                hi.setBackground(HDR_BG)
            else:
                hi.setToolTip(ROWS[x][6])
        lay.addWidget(self.table, stretch=1)

        self.sum_lbl = QtWidgets.QLabel()
        self.sum_lbl.setStyleSheet('font-size: 11px')
        self.sum_lbl.setWordWrap(True)
        lay.addWidget(self.sum_lbl)

        g = QtWidgets.QGroupBox('Chạy thử PTP (thời gian thực, 4 khớp đồng bộ)')
        h = QtWidgets.QGridLayout(g)
        h.setContentsMargins(6, 4, 6, 4)
        h.setSpacing(3)
        self.kind = QtWidgets.QComboBox()
        for k, label in KINDS:
            self.kind.addItem(label, k)
        self.override = QtWidgets.QSpinBox()
        self.override.setRange(5, 100)
        self.override.setValue(100)
        self.override.setSuffix(' % tốc độ')
        self.targets = QtWidgets.QComboBox()
        self.targets.addItems(['Về HOME (0, 0, 0, 0)', 'Tới tư thế CAD', 'Tới điểm nhập bên dưới'])
        self.q_in = [QtWidgets.QDoubleSpinBox() for _ in range(4)]
        for i, s in enumerate(self.q_in):
            s.setRange(-180, 180)
            s.setDecimals(1)
            s.setSuffix('°')
            s.setPrefix(f'q{i + 1} ')
            s.setButtonSymbols(QtWidgets.QAbstractSpinBox.NoButtons)
        self.b_run = b_run = QtWidgets.QPushButton('Chạy PTP')
        b_run.clicked.connect(self.run_ptp)
        b_stop = QtWidgets.QPushButton('Dừng')
        b_stop.clicked.connect(self.stop_ptp)
        b_reset = QtWidgets.QPushButton('Reset max')
        b_reset.clicked.connect(self.reset_max)
        h.addWidget(self.kind, 0, 0, 1, 2)
        h.addWidget(self.override, 0, 2)
        h.addWidget(self.targets, 0, 3)
        for i, s in enumerate(self.q_in):
            h.addWidget(s, 1, i)
        h.addWidget(b_run, 2, 0, 1, 2)
        h.addWidget(b_stop, 2, 2)
        h.addWidget(b_reset, 2, 3)
        self.play_lbl = QtWidgets.QLabel('')
        self.play_lbl.setStyleSheet('color: #555; font-size: 11px')
        self.play_lbl.setWordWrap(True)
        h.addWidget(self.play_lbl, 3, 0, 1, 4)
        lay.addWidget(g)
        collapsible(g, key='drive_ptp')

        self._fill_static()
        self._set_full(self.full)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(50)

    # ---------------------------------------------------------- giao dien ----
    def _set_full(self, on):
        self.full = bool(on)
        self.btn_full.setText('Đầy đủ' if self.full else 'Gọn')
        save_set('drive_view', {'full'} if self.full else set())
        for key, r in self.row_of.items():
            row = next(x for x in ROWS if x[0] == key)
            self.table.setRowHidden(r, row[5] and not self.full)

    def _set(self, key, c, text, bg=None):
        it = self.table.item(self.row_of[key], c)
        it.setText(text)
        it.setBackground(bg if bg is not None else QtGui.QBrush())

    # ------------------------------------------------------------ du lieu ----
    def _fill_static(self):
        d, sc = self.drive, self.sp_cfg
        ax = _sp_axis()
        sp_ppd = sc.units_per_rev * sc.gear_ratio / 360.0
        static = {'axis': [f'Axis {a}' for a in d.axis] + [f'MH4 Ax {ax}' if ax else NA],
                  'driver': [dr.replace('MR-', '') for dr in d.driver] + ['J3-10B'],
                  'ratio': [f'1:{n:g}' for n in d.ratio] + [f'1:{sc.gear_ratio:g}'],
                  'ppd': [f'{v:,.2f}' for v in d.pulses_per_deg] + [f'{sp_ppd:,.2f}'],
                  'res': [f'{1 / v:.5f}' for v in d.pulses_per_deg] + [f'{1 / sp_ppd:.5f}']}
        for key, vals in static.items():
            for c, v in enumerate(vals):
                self._set(key, c, v)
        for c, (dr, cab) in enumerate(zip(d.driver, d.cabinet)):
            self.table.item(self.row_of['driver'], c).setToolTip(f'{dr} · tủ {cab}')
        self.table.item(self.row_of['driver'], SP).setToolTip(SP_HW)
        for key in ('q_deg', 'soft_gap', 'motor_rev', 'pulse', 'cmd', 'qdd_deg', 'max_qd', 'max_qdd', 'vmax_pct',
                    'amax_pct'):
            self._set(key, SP, NA)
        for c in range(4):
            self._set('drill_pct', c, NA)
        if d.gear_ok:
            self.gear_lbl.setText('Bánh răng điện tử QD75 = 1 ✓')
            self.gear_lbl.setStyleSheet('color: #2a7a2a; font-size: 11px')
            self.gear_lbl.setToolTip('Pr.2 / (Pr.3 × Pr.4) = 1: 1 đơn vị lệnh = 1 xung ra driver.')
        else:
            self.gear_lbl.setText(f'⚠ Bánh răng điện tử QD75 = {d.qd75_gear[0]:g} (Pr.3 ≠ Pr.2)')
            self.gear_lbl.setStyleSheet('color: #b00020; font-weight: bold; font-size: 11px')
            self.gear_lbl.setToolTip(
                f'Pr.2 / (Pr.3 × Pr.4) = {", ".join(f"{g:g}" for g in d.qd75_gear)}: 1 đơn vị lệnh chỉ ra '
                f'{d.qd75_gear[0]:g} xung. Cần đặt Pr.3 = Pr.2 trong GX Works2 rồi ghi xuống QD75 '
                '(code chặn gửi quỹ đạo cho đến khi sửa trong config.ini).')

    def reset_max(self):
        self.mx = dict(qd=np.zeros(4), rpm=np.zeros(4), pps=np.zeros(4), qdd=np.zeros(4), tip=0.0,
                       sp_rpm=0.0, sp_pps=0.0)

    def set_spindle(self, rpm, forward=True, src='mô phỏng'):
        """Dat so v/ph LENH cua spindle de hien o cot Spindle (rpm None = khong biet -> '-'; 0 = dung)."""
        self.sp = dict(rpm=None if rpm is None else float(rpm), fwd=bool(forward), src=src)
        strip = getattr(self.main, 'strip', None)
        if strip is not None:
            if rpm is None:
                strip.set_spindle(None)
            else:
                n = abs(float(rpm))
                strip.set_spindle('dừng' if n < 1e-6 else f'{n:g} v/ph {"thuận" if forward else "ngược"} ({src})')

    def set_locked(self, on):
        """Nguon goc THAT: khoa Chay PTP thu (khong keo robot tren man hinh lech khoi vi tri that)."""
        if on:
            self.stop_ptp()
        self.b_run.setEnabled(not on)
        self.b_run.setToolTip('Đang hiện robot THẬT: không chạy PTP thử.' if on else '')

    def feed(self, q_real, tip_world):
        """Goi tu cua so chinh moi lan tu the thay doi."""
        t = time.perf_counter()
        q_real = np.asarray(q_real, float)
        if self.exact is not None:                        # PTP thu: van toc / gia toc chinh xac tu quy dao
            self.qd, self.qdd = self.exact
            self.exact = None
            self.source = 'quỹ đạo (chính xác)'
            if self.tip is not None and self.t_last is not None and t - self.t_last > 1e-3:
                v_tip = np.linalg.norm(np.asarray(tip_world) - self.tip) / (t - self.t_last)
                self.v_tip = 0.5 * v_tip + 0.5 * self.v_tip
            self.q, self.t_last, self.tip = q_real, t, np.asarray(tip_world, float)
            return
        self.source = 'đạo hàm số (tham khảo)'
        if self.t_last is not None:
            dt = t - self.t_last
            if dt < 1e-3:
                return
            qd_new = wrap(q_real - self.q) / dt
            if dt > 0.5:                                   # nghi lau -> bat dau lai tu dung yen
                qd_new = np.zeros(4)
            a = 0.5
            qd = a * qd_new + (1 - a) * self.qd
            self.qdd = a * (qd - self.qd) / dt + (1 - a) * self.qdd
            self.qd = qd
            if self.tip is not None:
                v_tip = np.linalg.norm(np.asarray(tip_world) - self.tip) / dt
                self.v_tip = a * v_tip + (1 - a) * self.v_tip
        self.q, self.t_last, self.tip = q_real, t, np.asarray(tip_world, float)

    def _tick(self):
        if self.t_last is not None and time.perf_counter() - self.t_last > 0.25:   # khong con chuyen dong
            self.qd = self.qd * 0.0
            self.qdd = self.qdd * 0.0
            self.v_tip = 0.0
        if self.isVisible():
            self._refresh()

    @staticmethod
    def _pct_bg(v):
        return BAD_BG if v > 100 else WARN_BG if v > 80 else None

    def _refresh(self):
        d, lim, cfg = self.drive, self.lim, self.cfg
        st = d.state(self.q, self.qd, self.qdd)
        st['vmax_pct'] = 100 * np.abs(self.qd) / lim.v
        st['amax_pct'] = 100 * np.abs(self.qdd) / lim.a
        mx = self.mx
        mx['qd'] = np.maximum(mx['qd'], np.abs(st['qd_deg']))
        mx['rpm'] = np.maximum(mx['rpm'], np.abs(st['motor_rpm']))
        mx['pps'] = np.maximum(mx['pps'], st['pps'])
        mx['qdd'] = np.maximum(mx['qdd'], np.abs(st['qdd_deg']))
        mx['tip'] = max(mx['tip'], self.v_tip)
        st.update(max_qd=mx['qd'], max_rpm=mx['rpm'], max_pps=mx['pps'], max_qdd=mx['qdd'])
        lo, hi = (cfg.soft_min, cfg.soft_max) if self.main.soft else (cfg.q_min, cfg.q_max)
        st['soft_gap'] = np.degrees(np.minimum(self.q - lo, hi - self.q))
        st['dir'] = ['+' if v > 1e-3 else '−' if v < -1e-3 else '0' for v in st['qd_deg']]
        full = self.full
        for key, _, _, fmt, grp, full_only, _ in ROWS:
            if key not in st or (full_only and not full):
                continue
            for c in range(4):
                if fmt is None:
                    self._set(key, c, str(st[key][c]))
                    continue
                v = float(st[key][c])
                bg = None
                if key in PCT_ROWS:
                    bg = self._pct_bg(v)
                elif key == 'soft_gap':
                    bg = BAD_BG if v < 0 else WARN_BG if v < 5 else None
                self._set(key, c, _fmt(fmt, v), bg)
        self._refresh_spindle(full)
        self._refresh_summary(st)

    def _refresh_spindle(self, full):
        sc, sp = self.sp_cfg, self.sp
        rpm = sp['rpm']
        keys = ('dir', 'qd_deg', 'motor_rpm', 'pps', 'max_rpm', 'max_pps', 'pr8_pct', 'rated_pct', 'drill_pct')
        if rpm is None:                                   # khong co nguon (vd. PLC that: chua doc duoc toc do)
            for k in keys:
                self._set(k, SP, NA)
            return
        n = abs(rpm)
        sgn = 1.0 if sp['fwd'] else -1.0
        pps = n * sc.units_per_rev / 60.0
        self.mx['sp_rpm'] = max(self.mx['sp_rpm'], n * sc.gear_ratio)
        self.mx['sp_pps'] = max(self.mx['sp_pps'], pps)
        self._set('dir', SP, 'dừng' if n < 1e-6 else 'thuận' if sp['fwd'] else 'ngược')
        self._set('qd_deg', SP, _fmt('{:,.0f}', sgn * n * 6.0))
        self._set('motor_rpm', SP, _fmt('{:,.0f}', sgn * n * sc.gear_ratio))
        self._set('pps', SP, f'{pps:,.0f}')
        if full:
            self._set('max_rpm', SP, f'{self.mx["sp_rpm"]:,.0f}')
            self._set('max_pps', SP, f'{self.mx["sp_pps"]:,.0f}')
        v = 100.0 * pps / sc.qd75_speed_limit_units_s if sc.qd75_speed_limit_units_s else None
        self._set('pr8_pct', SP, NA if v is None else f'{v:.0f}', None if v is None else self._pct_bg(v))
        v = 100.0 * n * sc.gear_ratio / sc.max_rpm if sc.max_rpm else None
        self._set('rated_pct', SP, NA if v is None else f'{v:.0f}', None if v is None else self._pct_bg(v))
        v = 100.0 * n / self.sp_drill_max if self.sp_drill_max else None
        self._set('drill_pct', SP, NA if v is None else f'{v:.0f}', None if v is None else self._pct_bg(v))

    def _refresh_summary(self, st):
        d, cfg, mx = self.drive, self.cfg, self.mx
        comp = float(np.sqrt(np.sum(d.to_cmd(st['pps']) ** 2)))
        ref = d.ref_joint
        q34 = float(np.degrees(self.q[2] + self.q[3]))
        q34_min = float(np.degrees(cfg.q34_min))
        col = '#b00020' if q34 < q34_min - 1e-6 else '#b26a00' if q34 < q34_min + 5 else '#2a7a2a'
        sp = self.sp
        sp_txt = '' if sp['rpm'] is None else f' · spindle: {sp["src"]}'
        self.sum_lbl.setText(
            f'Mũi khoan: {self.v_tip:,.1f} mm/s (max {mx["tip"]:,.1f}) · '
            f'nội suy 4 trục: {comp:,.0f} xung/s = {100 * comp / d.vlim_pps[ref]:.0f} % Pr.8 trục 1 (J{ref + 1}) · '
            f'<span style="color:{col}"><b>q3 + q4 = {q34:.1f}°</b> (giới hạn mềm ≥ {q34_min:g}°)</span> · '
            f'nguồn: {self.source}{sp_txt}')

    # ------------------------------------------------------------ PTP thu ----
    def run_ptp(self):
        self.stop_ptp()
        cfg = self.cfg
        q0 = cfg.dh_to_joint(self.main.q)
        k = self.targets.currentIndex()
        if k == 0:
            q1 = np.zeros(4)
        elif k == 1:
            q1 = cfg.dh_to_joint(cfg.cad_pose)
        else:
            q1 = np.radians([s.value() for s in self.q_in])
        kind = self.kind.currentData()
        lim = self.lim.scaled(self.override.value() / 100.0)
        tr = tj.ptp(q0, q0 + wrap(q1 - q0), lim, kind, dt=0.005)
        c = tj.check(tr, self.lim)
        self.reset_max()
        self.play = dict(tr=tr, t0=time.perf_counter(), timer=QtCore.QTimer(self))
        self.play['timer'].timeout.connect(self._play_step)
        self.play['timer'].start(15)
        self.play_lbl.setText(f'{self.kind.currentText()}: T = {tr.T:.2f} s, đạt tối đa {100 * c["k"]:.0f} % '
                              f'giới hạn (v, √a, ∛j), tốc độ {self.override.value()} %')

    def _play_step(self):
        p = self.play
        t = time.perf_counter() - p['t0']
        tr = p['tr']
        interp = lambda Y: np.array([np.interp(t, tr.t, Y[:, i]) for i in range(4)])
        q = interp(tr.q)
        self.exact = (interp(tr.qd), interp(tr.qdd)) if t < tr.T else (np.zeros(4), np.zeros(4))
        self.main.set_joint(q, keep_play=True)
        if t >= tr.T:
            self.stop_ptp()

    def stop_ptp(self):
        if self.play:
            self.play['timer'].stop()
            self.play = None
