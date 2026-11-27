"""Cửa sổ "Thông số truyền động": QD75D4 -> driver -> motor -> hộp số -> khớp, cập nhật theo mô phỏng.

Tốc độ / gia tốc khớp tính bằng đạo hàm số (lọc EMA) từ các tư thế mô phỏng nhận được (kéo thanh trượt, kéo chuột,
demo, PTP thử). Nút "Chạy PTP" chạy quỹ đạo thật (bậc 7 / S-curve / bậc 5) theo THỜI GIAN THỰC để xem tốc độ motor,
tần số xung thật sự khi robot chạy.

Giao diện gọn: nhãn ngắn, bấm vào một hàng để xem giải thích chi tiết ở khung dưới bảng; nút "Hiển thị" cho phép
ẩn / hiện từng nhóm hàng; nhóm "Chạy thử PTP" thu gọn được.
"""
import time

import numpy as np
from qtpy import QtCore, QtGui, QtWidgets

from gui.widgets import collapsible, load_set, save_set
from robot import trajectory as tj
from robot.kinematics import wrap

WARN_BG, BAD_BG = QtGui.QColor('#fde3b5'), QtGui.QColor('#f6c4bd')

GROUPS = (('cfg', 'Cấu hình'), ('pos', 'Vị trí'), ('spd', 'Tốc độ'), ('pct', 'Tỉ lệ so với giới hạn'),
          ('acc', 'Gia tốc'), ('max', 'Giá trị cực đại'))
COMPACT_GROUPS = {'pos', 'spd', 'pct'}          # chế độ gọn: chỉ giữ các nhóm này

ROWS = [  # (khóa, nhãn ngắn, đơn vị, định dạng, nhóm, giải thích chi tiết)
    ('axis', 'Trục QD75', '', None, 'cfg',
     'Trục (Axis #) của khớp trong GX Works2. Thứ tự trục khác thứ tự khớp: J1 = Axis 2, J2 = Axis 1, '
     'J3 = Axis 4, J4 = Axis 3.'),
    ('driver', 'Driver (tủ)', '', None, 'cfg', 'Loại driver servo và vị trí driver trong tủ điện.'),
    ('ratio', 'Hộp số', '', None, 'cfg',
     'Tỉ số hộp số N: motor quay N vòng thì khớp quay 1 vòng.'),
    ('ppd', 'Xung / độ khớp', 'xung/°', '{:,.2f}', 'cfg',
     'Số xung phát ra driver cho 1° khớp = (xung lệnh / vòng motor) × N / 360.'),
    ('res', 'Phân giải', '°/xung', '{:.6f}', 'cfg',
     'Góc khớp nhỏ nhất ứng với 1 xung = 1 / (xung / độ khớp). Rất nhỏ so với sai số cơ khí.'),
    ('q_deg', 'Góc khớp', '°', '{:,.3f}', 'pos', 'Góc khớp thực sau hộp số, 0 = home.'),
    ('motor_rev', 'Góc trục motor', 'vòng', '{:,.3f}', 'pos',
     'Góc quay trục motor (trước hộp số) = xung / (xung lệnh mỗi vòng motor).'),
    ('pulse', 'Vị trí xung', 'xung', '{:,.0f}', 'pos',
     'Số xung tích lũy QD75 gửi cho driver tính từ home (có dấu theo chiều quay).'),
    ('cmd', 'Giá trị lệnh QD75', '', '{:,.0f}', 'pos',
     'Giá trị lệnh nhập vào QD75 (Pr.1 = pulse). Bằng số xung khi bánh răng điện tử = 1, tức Pr.3 = Pr.2.'),
    ('soft_gap', 'Cách giới hạn mềm', '°', '{:,.2f}', 'pos',
     'Khoảng cách còn lại tới giới hạn mềm (hoặc giới hạn khớp nếu đang tắt giới hạn mềm). '
     'Vàng: < 5°, đỏ: đã vượt.'),
    ('qd_deg', 'Tốc độ khớp', '°/s', '{:,.2f}', 'spd', 'Tốc độ góc của khớp sau hộp số.'),
    ('motor_rpm', 'Tốc độ motor', 'v/ph', '{:,.1f}', 'spd',
     'Tốc độ trục motor trước hộp số = tốc độ khớp × N / 6. Định mức thường 3 000 v/ph.'),
    ('pps', 'Tần số xung', 'xung/s', '{:,.0f}', 'spd',
     'Tần số xung QD75 cấp cho driver = |tốc độ khớp| × xung / độ khớp.'),
    ('pr8_pct', '% Pr.8 (QD75)', '%', '{:.1f}', 'pct',
     'Tần số lệnh so với Pr.8 (giới hạn tốc độ QD75). LƯU Ý: so với giá trị ĐỀ XUẤT trong config.ini '
     '(speed_limit_pps), không phải giá trị đang cài trên PLC. Vàng: > 80 %, đỏ: > 100 %.'),
    ('vmax_pct', '% v_max khớp', '%', '{:.1f}', 'pct',
     'Tốc độ khớp so với v_max trong [motion_limits] của config.ini.'),
    ('rated_pct', '% định mức motor', '%', '{:.1f}', 'pct',
     'Tốc độ motor so với tốc độ định mức (motor_rated_rpm).'),
    ('amax_pct', '% a_max khớp', '%', '{:.1f}', 'pct',
     'Gia tốc khớp so với a_max trong [motion_limits] của config.ini.'),
    ('qdd_deg', 'Gia tốc khớp', '°/s²', '{:,.1f}', 'acc',
     'Gia tốc góc khớp. Khi chạy PTP thử lấy thẳng từ quỹ đạo (chính xác); khi kéo tay là đạo hàm số của '
     'tốc độ nên chỉ để tham khảo.'),
    ('max_qd', 'Max tốc độ khớp', '°/s', '{:,.2f}', 'max', 'Giá trị lớn nhất từ lúc bấm "Reset max".'),
    ('max_rpm', 'Max tốc độ motor', 'v/ph', '{:,.1f}', 'max', 'Giá trị lớn nhất từ lúc bấm "Reset max".'),
    ('max_pps', 'Max tần số xung', 'xung/s', '{:,.0f}', 'max', 'Giá trị lớn nhất từ lúc bấm "Reset max".'),
    ('max_qdd', 'Max gia tốc khớp', '°/s²', '{:,.1f}', 'max', 'Giá trị lớn nhất từ lúc bấm "Reset max".'),
]
PCT_ROWS = {'pr8_pct', 'vmax_pct', 'rated_pct', 'amax_pct'}
KINDS = (('septic', 'Bậc 7 (êm nhất)'), ('scurve', 'S-curve 7 đoạn'), ('quintic', 'Bậc 5'))
HINT = 'Bấm vào một hàng (hoặc dấu "?") để xem giải thích chi tiết.'

STYLE = '''
QTableWidget { font-size: 11px; gridline-color: #e6e6e6; alternate-background-color: #f7f8fa; }
QHeaderView::section { font-size: 11px; padding: 1px 4px; }
QGroupBox { font-weight: 600; }
'''


class DriveWindow(QtWidgets.QWidget):
    def __init__(self, main, drive):
        super().__init__(None, QtCore.Qt.Window)
        self.main, self.drive, self.cfg = main, drive, main.cfg
        self.lim = tj.load_limits()
        self.setWindowTitle('Thông số truyền động')
        self.resize(600, 820)
        self.setStyleSheet(STYLE)
        self.q = self.qd = self.qdd = np.zeros(4)
        self.t_last = None
        self.tip = None
        self.v_tip = 0.0
        self.play = None
        self.exact = None             # (qd, qdd) lấy thẳng từ quỹ đạo khi đang chạy PTP thử
        self.source = 'đạo hàm số'
        self.hidden = load_set('drive_hidden_groups', ())
        self.reset_max()

        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(6, 6, 6, 6)
        lay.setSpacing(4)
        d = drive

        top = QtWidgets.QHBoxLayout()
        ppr = f'{d.ppr[0]:,.0f}' if np.allclose(d.ppr, d.ppr[0]) else ', '.join(f'{p:,.0f}' for p in d.ppr)
        self.chain_lbl = QtWidgets.QLabel(
            f'QD75 → driver ({ppr} xung/vòng) → motor → hộp số 1:N → khớp  <a href="chain">(?)</a>')
        self.chain_lbl.setStyleSheet('color: #444')
        self.chain_lbl.linkActivated.connect(self._link)
        top.addWidget(self.chain_lbl, 1)
        self.btn_show = QtWidgets.QToolButton()
        self.btn_show.setText('Hiển thị ▾')
        self.btn_show.setPopupMode(QtWidgets.QToolButton.InstantPopup)
        self.btn_show.setToolTip('Ẩn / hiện từng nhóm hàng để bảng gọn hơn')
        self.btn_show.setMenu(self._build_menu())
        top.addWidget(self.btn_show)
        lay.addLayout(top)

        self.gear_lbl = QtWidgets.QLabel()
        self.gear_lbl.linkActivated.connect(self._link)
        lay.addWidget(self.gear_lbl)

        self.table = QtWidgets.QTableWidget(len(ROWS), 5)
        self.table.setHorizontalHeaderLabels(['J1', 'J2', 'J3', 'J4', 'Đơn vị'])
        self.table.setVerticalHeaderLabels([r[1] for r in ROWS])
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QtWidgets.QAbstractItemView.SingleSelection)
        self.table.setAlternatingRowColors(True)
        hh = self.table.horizontalHeader()
        hh.setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
        hh.setSectionResizeMode(4, QtWidgets.QHeaderView.ResizeToContents)
        self.table.verticalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Fixed)
        self.table.verticalHeader().setDefaultSectionSize(20)
        mono = QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont)
        mono.setPointSizeF(max(8.0, mono.pointSizeF() - 1))
        for r, row in enumerate(ROWS):
            self.table.verticalHeaderItem(r).setToolTip(row[5])
            for c in range(5):
                it = QtWidgets.QTableWidgetItem('')
                it.setTextAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
                it.setToolTip(row[5])
                if c < 4:
                    it.setFont(mono)
                else:
                    it.setForeground(QtGui.QBrush(QtGui.QColor('#777')))
                    it.setTextAlignment(QtCore.Qt.AlignLeft | QtCore.Qt.AlignVCenter)
                self.table.setItem(r, c, it)
            self.table.item(r, 4).setText(row[2])
        self.table.itemSelectionChanged.connect(self._row_help)
        self.table.verticalHeader().sectionClicked.connect(self._header_help)
        lay.addWidget(self.table, stretch=1)

        self.help_lbl = QtWidgets.QLabel(HINT)
        self.help_lbl.setWordWrap(True)
        self.help_lbl.setMinimumHeight(44)
        self.help_lbl.setAlignment(QtCore.Qt.AlignTop | QtCore.Qt.AlignLeft)
        self.help_lbl.setStyleSheet('background: #f1f4f9; border: 1px solid #d5dbe6; border-radius: 3px; '
                                    'padding: 3px 6px; color: #333; font-size: 11px')
        lay.addWidget(self.help_lbl)

        self.sum_lbl = QtWidgets.QLabel()
        self.sum_lbl.setStyleSheet('font-size: 11px')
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
        b_run = QtWidgets.QPushButton('Chạy PTP')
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
        h.addWidget(self.play_lbl, 3, 0, 1, 4)
        lay.addWidget(g)
        collapsible(g, key='drive_ptp')

        self._fill_static()
        self._apply_groups()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(50)

    # ---------------------------------------------------------- giao diện ----
    def _build_menu(self):
        menu = QtWidgets.QMenu(self)
        self.group_acts = {}
        for key, label in GROUPS:
            a = menu.addAction(label)
            a.setCheckable(True)
            a.setChecked(key not in self.hidden)
            a.toggled.connect(lambda on, k=key: self._set_group(k, on))
            self.group_acts[key] = a
        menu.addSeparator()
        menu.addAction('Chế độ gọn (vị trí, tốc độ, tỉ lệ)').triggered.connect(
            lambda: self._set_groups(COMPACT_GROUPS))
        menu.addAction('Hiện tất cả').triggered.connect(lambda: self._set_groups({k for k, _ in GROUPS}))
        return menu

    def _set_group(self, key, on):
        (self.hidden.discard if on else self.hidden.add)(key)
        save_set('drive_hidden_groups', self.hidden)
        self._apply_groups()

    def _set_groups(self, shown):
        for k, a in self.group_acts.items():
            a.blockSignals(True)
            a.setChecked(k in shown)
            a.blockSignals(False)
        self.hidden = {k for k, _ in GROUPS if k not in shown}
        save_set('drive_hidden_groups', self.hidden)
        self._apply_groups()

    def _apply_groups(self):
        for r, row in enumerate(ROWS):
            self.table.setRowHidden(r, row[4] in self.hidden)

    def _set_help(self, text):
        self.help_lbl.setText(text)

    def _row_help(self):
        rows = self.table.selectionModel().selectedRows()
        if rows:
            self._header_help(rows[0].row())

    def _header_help(self, r):
        key, label, unit, _, _, detail = ROWS[r]
        self._set_help(f'<b>{label}</b>{f" ({unit})" if unit else ""}: {detail}')

    def _link(self, name):
        d = self.drive
        if name == 'chain':
            self._set_help(
                '<b>Chuỗi truyền động</b>: lệnh QD75 (Pr.1 = pulse) → bánh răng điện tử QD75 '
                '(Pr.2 / (Pr.3 × Pr.4)) → xung PULSE/SIGN → driver (xung lệnh / vòng motor) → motor → '
                'hộp số 1:N → khớp. Xung / độ khớp = xung / vòng × N / 360.')
        elif d.gear_ok:
            self._set_help('<b>Bánh răng điện tử QD75</b> = Pr.2 / (Pr.3 × Pr.4) = 1: '
                           '1 đơn vị lệnh = 1 xung ra driver, 10 000 xung = 1 vòng motor.')
        else:
            self._set_help(
                '<b>Bánh răng điện tử QD75</b> = Pr.2 / (Pr.3 × Pr.4) = '
                f'{", ".join(f"{g:g}" for g in d.qd75_gear)}: 1 đơn vị lệnh chỉ ra {d.qd75_gear[0]:g} xung. '
                'Cần đặt Pr.3 = Pr.2 = 10 000 trong GX Works2 rồi ghi xuống QD75 '
                '(code chặn gửi quỹ đạo cho đến khi sửa trong config.ini).')

    # ------------------------------------------------------------ dữ liệu ----
    def _fill_static(self):
        d = self.drive
        static = {'axis': [f'Axis {a}' for a in d.axis],
                  'driver': [f'{dr.replace("MR-", "")} · tủ {c}' for dr, c in zip(d.driver, d.cabinet)],
                  'ratio': [f'1:{n:g}' for n in d.ratio],
                  'ppd': [f'{v:,.2f}' for v in d.pulses_per_deg],
                  'res': [f'{1 / v:.6f}' for v in d.pulses_per_deg]}
        for r, row in enumerate(ROWS):
            if row[0] in static:
                for c in range(4):
                    self.table.item(r, c).setText(static[row[0]][c])
        if d.gear_ok:
            self.gear_lbl.setText('Bánh răng điện tử QD75 = 1 ✓  <a href="gear">(?)</a>')
            self.gear_lbl.setStyleSheet('color: #2a7a2a')
        else:
            self.gear_lbl.setText(
                f'⚠ Bánh răng điện tử QD75 = {d.qd75_gear[0]:g} (Pr.3 ≠ Pr.2)  <a href="gear">(?)</a>')
            self.gear_lbl.setStyleSheet('color: #b00020; font-weight: bold')

    def reset_max(self):
        self.mx = dict(qd=np.zeros(4), rpm=np.zeros(4), pps=np.zeros(4), qdd=np.zeros(4), tip=0.0)

    def feed(self, q_real, tip_world):
        """Gọi từ cửa sổ chính mỗi lần tư thế thay đổi."""
        t = time.perf_counter()
        q_real = np.asarray(q_real, float)
        if self.exact is not None:                        # PTP thử: vận tốc / gia tốc chính xác từ quỹ đạo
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
            if dt > 0.5:                                   # nghỉ lâu -> bắt đầu lại từ đứng yên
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
        if self.t_last is not None and time.perf_counter() - self.t_last > 0.25:   # không còn chuyển động
            self.qd = self.qd * 0.0
            self.qdd = self.qdd * 0.0
            self.v_tip = 0.0
        if self.isVisible():
            self._refresh()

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
        for r, (key, _, _, fmt, grp, _) in enumerate(ROWS):
            if key not in st or grp in self.hidden:
                continue
            for c in range(4):
                v = float(st[key][c])
                it = self.table.item(r, c)
                it.setText(fmt.format(v))
                bg = None
                if key in PCT_ROWS:
                    bg = BAD_BG if v > 100 else WARN_BG if v > 80 else None
                elif key == 'soft_gap':
                    bg = BAD_BG if v < 0 else WARN_BG if v < 5 else None
                it.setBackground(bg if bg is not None else QtGui.QBrush())
        comp = float(np.sqrt(np.sum(d.to_cmd(st['pps']) ** 2)))
        ref = d.ref_joint
        self.sum_lbl.setText(
            f'Mũi dao: {self.v_tip:,.1f} mm/s (max {mx["tip"]:,.1f})   ·   '
            f'Nội suy 4 trục: {comp:,.0f} xung/s = {100 * comp / d.vlim_pps[ref]:.0f} % Pr.8 trục 1 (J{ref + 1})'
            f'   ·   nguồn: {self.source}')

    # ------------------------------------------------------------ PTP thử ----
    def run_ptp(self):
        self.stop_ptp()
        self.main.stop_demo()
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

    def closeEvent(self, e):
        self.stop_ptp()
        super().closeEvent(e)
