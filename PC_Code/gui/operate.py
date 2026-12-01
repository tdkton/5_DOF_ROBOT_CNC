"""Tab "VAN HANH": mo phong chu trinh THAY DAO (Thay Khoan Sim) tai cum 4 ga dao G1..G4. Chi mo phong, KHONG noi PLC.

Chon: kieu di chuyen (PTP hay duong thang toan bo), dao dang gan (Gx) va dao can nap (Gy), roi lap quy dao va chay mo phong:
    home -> cho tren Gx -> xuong Gx, spindle quay NGUOC (nha dao) -> len -> cho tren Gy -> xuong Gy, quay THUAN (nap dao) -> len -> home
Kieu "PTP": home->cho, cho->cho, ve home la PTP; xuong / len lo luon la duong thang dung.
Kieu "Duong thang": MOI doan (ke ca home->cho va ve home) la duong thang Descartes.
Quy dao do robot/planner.py + robot/tool_change.py lap (override co dinh 0.25, gioi han mem cua PC). Thoi gian cho quay (dwell)
la gia dinh de hien thi; spindle chua dieu khien duoc tu PLC (xem CLAUDE.md muc 2). Khong kiem va cham mesh o day (xem docs/ga_dao.md 6d).
"""
import time

import numpy as np
import pyvista as pv
import trimesh
import vtk
from qtpy import QtCore, QtWidgets

from robot import camera_check as cam, planner as pl, tool_change as tc, tool_rack
from robot.kinematics import Robot

from .widgets import collapsible

OVERRIDE = 0.25                      # co dinh, theo CLAUDE.md muc 2
CLEAR_WARN = 50.0                    # mm, nguong canh bao khe ho robot - camera (nguoi dung dat 2026-11-29)
SPEEDS = [0.5, 1, 2, 5, 10]
COLORS = ['#ef4444', '#f59e0b', '#22c55e', '#3b82f6']        # G1..G4
SPIN_TXT = {0: ('Spindle: dừng', '#64748b'), -1: ('Spindle: quay NGƯỢC (nhả dao)', '#b91c1c'),
            1: ('Spindle: quay THUẬN (nạp dao)', '#15803d')}      # chi hien thi trang thai, chua dieu khien quay that
TOOL_H, TOOL_R = 30.0, 4.0      # mm, hinh tru ve dao (chi de minh hoa)
TOOL_DZ = 5.0                   # tam hinh tru = mieng lo + 5 mm (day dao ~ 10 mm duoi mieng lo, dinh ~ cao cam)


class Operate(QtCore.QObject):
    def __init__(self, win):
        super().__init__(win)
        self.win = win
        self.planner = pl.Planner(win.cfg, Robot(win.cfg.params), override=OVERRIDE)
        self.D = None                      # du lieu mo phong (dict) sau khi lap
        self.play = None
        self.actors = []
        self.slot_actors = []
        self.held_actor = None
        self.state_key = None
        self._parts = None                 # diem be mat part robot (nap khi can, de do khe ho voi camera)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._tick)

    # ------------------------------------------------------------------ giao dien ----
    def build(self):
        box = QtWidgets.QGroupBox('④ VẬN HÀNH – THAY KHOAN (mô phỏng, không nối PLC)')
        box.setStyleSheet('QGroupBox { border: 2px solid #0f766e; border-radius: 4px; margin-top: 8px; font-weight: bold; '
                          'color: #0f766e } QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 3px }')
        g = QtWidgets.QGridLayout(box)
        g.setContentsMargins(6, 8, 6, 4)
        g.setSpacing(3)
        small = 'font-size: 11px; font-weight: normal'

        def lab(t):
            x = QtWidgets.QLabel(t)
            x.setStyleSheet(small)
            return x

        self.cb_mode = QtWidgets.QComboBox()
        self.cb_mode.addItem('PTP (xuống / lên lỗ thẳng đứng)')
        self.cb_mode.addItem('Đường thẳng toàn bộ (linear)')
        self.cb_old = QtWidgets.QComboBox()
        self.cb_old.addItem('Trống (chưa gắn dao)', -1)
        self.cb_new = QtWidgets.QComboBox()
        for k in range(4):
            self.cb_old.addItem(f'G{k + 1}', k)
            self.cb_new.addItem(f'G{k + 1}', k)
        self.cb_old.setCurrentIndex(1)
        self.cb_new.setCurrentIndex(2)

        def spin(v, lo, hi, step=1.0, dec=1, suf=' mm'):
            s = QtWidgets.QDoubleSpinBox()
            s.setRange(lo, hi)
            s.setDecimals(dec)
            s.setSingleStep(step)
            s.setValue(v)
            s.setSuffix(suf)
            return s
        self.sp_cho = spin(40.0, 25.0, 120.0)
        self.sp_gap = spin(20.0, 0.0, 40.0)
        self.sp_dwell = spin(2.0, 0.0, 10.0, 0.5, 1, ' s')
        self.chk_change = QtWidgets.QCheckBox('Thay khoan (nhả dao cũ, nạp dao mới)')
        self.chk_change.setChecked(True)
        self.chk_change.toggled.connect(lambda on: self.cb_new.setEnabled(on))
        self.chk_cam = QtWidgets.QCheckBox('Kiểm tra mũi khoan bằng camera (mũi nằm ngang)')
        self.chk_cam.setChecked(True)
        self.chk_dims = QtWidgets.QCheckBox('Hiển thị kích thước camera (cột, trụ tím, tia xuống bàn)')
        self.chk_dims.setToolTip('Tùy chọn (mặc định tắt): tâm camera → trụ tím (ngang), trụ nhôm → trụ tím (dọc thanh tím), '
                                 'chiều cao cột nhôm, tia thẳng từ tâm camera xuống mặt bàn. Chỉ ở khung 3D.')
        self.chk_dims.setStyleSheet(small)
        self.chk_dims.toggled.connect(self.win.set_cam_dims)
        self.cb_cmode = QtWidgets.QComboBox()
        self.cb_cmode.addItem('PTP (khớp)')
        self.cb_cmode.addItem('Đường thẳng (thẳng tới điểm trước, tịnh tiến vào)')
        self.sp_ctz = spin(cam.load_cfg().tip_z, 325.0, 450.0)
        self.sp_cdw = spin(cam.load_cfg().dwell, 0.0, 10.0, 0.5, 1, ' s')
        for x in (self.chk_change, self.chk_cam):
            x.setStyleSheet(small)
        self.chk_home = QtWidgets.QCheckBox('Về home ở cuối')
        self.chk_home.setChecked(True)
        self.chk_home.setStyleSheet(small)
        self.b_plan = QtWidgets.QPushButton('Lập quỹ đạo')
        self.b_plan.clicked.connect(self.plan)
        self.lbl_warn = QtWidgets.QLabel()
        self.lbl_warn.setWordWrap(True)
        self.lbl_warn.setStyleSheet('font-size: 11px; font-weight: bold; color: #b91c1c; background: #fee2e2; '
                                    'border: 1px solid #fca5a5; border-radius: 3px; padding: 3px')
        self.lbl_warn.hide()

        r = 0
        for text, w in (('Kiểu di chuyển', self.cb_mode), ('Dao đang gắn (dao đem kiểm nếu không thay)', self.cb_old), ('Dao cần nạp', self.cb_new),
                        ('Độ cao chờ trên mặt gá', self.sp_cho), ('Độ cao cắm (gap)', self.sp_gap),
                        ('Thời gian quay nhả / nạp', self.sp_dwell),
                        ('Kiểu đi tới camera', self.cb_cmode), ('Độ cao mũi khi chụp (camera)', self.sp_ctz), ('Thời gian chụp', self.sp_cdw)):
            g.addWidget(lab(text), r, 0)
            g.addWidget(w, r, 1)
            r += 1
        g.addWidget(self.chk_change, r, 0, 1, 2)
        r += 1
        g.addWidget(self.chk_cam, r, 0, 1, 2)
        r += 1
        g.addWidget(self.chk_dims, r, 0, 1, 2)
        r += 1
        g.addWidget(self.chk_home, r, 0)
        g.addWidget(self.b_plan, r, 1)
        r += 1
        g.addWidget(self.lbl_warn, r, 0, 1, 2)
        r += 1

        # ---- vung mo phong ----
        sim = QtWidgets.QGroupBox('Thay Khoan Sim')
        sim.setStyleSheet('QGroupBox { border: 1px solid #5eead4; border-radius: 4px; margin-top: 8px; font-weight: bold; '
                          'color: #0f766e } QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 3px }')
        sg = QtWidgets.QGridLayout(sim)
        sg.setContentsMargins(6, 8, 6, 4)
        sg.setSpacing(3)
        self.lbl_slots = QtWidgets.QLabel('')
        self.lbl_slots.setTextFormat(QtCore.Qt.RichText)
        self.lbl_held = QtWidgets.QLabel('')
        self.lbl_held.setTextFormat(QtCore.Qt.RichText)
        self.lbl_spin = QtWidgets.QLabel()
        self.lbl_cam = QtWidgets.QLabel('Camera: chờ')
        self.lbl_step = QtWidgets.QLabel('Chưa lập quỹ đạo.')
        self.lbl_step.setWordWrap(True)
        self.lbl_t = QtWidgets.QLabel('')
        for x in (self.lbl_slots, self.lbl_held, self.lbl_step, self.lbl_t):
            x.setStyleSheet(small)
        self.b_play = QtWidgets.QPushButton('▶ Chạy mô phỏng')
        self.b_play.clicked.connect(self.toggle_play)
        self.cb_speed = QtWidgets.QComboBox()
        for s_ in SPEEDS:
            self.cb_speed.addItem(f'×{s_:g}', s_)
        self.cb_speed.setCurrentIndex(2)
        self.sl = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.sl.setEnabled(False)
        self.sl.valueChanged.connect(self._scrub)
        self.info = QtWidgets.QPlainTextEdit()
        self.info.setReadOnly(True)
        self.info.setMaximumHeight(260)
        self.info.setStyleSheet('font-size: 10px')
        sg.addWidget(self.lbl_slots, 0, 0, 1, 2)
        sg.addWidget(self.lbl_held, 1, 0, 1, 2)
        sg.addWidget(self.lbl_spin, 2, 0, 1, 2)
        sg.addWidget(self.lbl_cam, 3, 0, 1, 2)
        sg.addWidget(self.lbl_step, 4, 0, 1, 2)
        sg.addWidget(self.b_play, 5, 0)
        sg.addWidget(self.cb_speed, 5, 1)
        sg.addWidget(self.sl, 6, 0, 1, 2)
        sg.addWidget(self.lbl_t, 7, 0, 1, 2)
        sg.addWidget(self.info, 8, 0, 1, 2)
        g.addWidget(sim, r, 0, 1, 2)
        self.box = box
        collapsible(box, key='operate')
        self._slots_text(0, 0)
        self._spin_status(0)
        self._cam_status(False)
        return box

    # ------------------------------------------------------------------ lap quy dao ----
    def plan(self):
        self.stop()
        old, new = self.cb_old.currentData(), self.cb_new.currentData()
        change, camchk = self.chk_change.isChecked(), self.chk_cam.isChecked()
        if not change and not camchk:
            self._fail('Chọn ít nhất một việc: thay khoan và / hoặc kiểm tra mũi khoan bằng camera.')
            return
        if change and old == new:
            self._fail('Dao đang gắn và dao cần nạp trùng nhau: chọn hai ô khác nhau.')
            return
        line = self.cb_mode.currentIndex() == 1
        try:
            D = self._build(old, new, line, change, camchk)
        except Exception as e:                                   # noqa: BLE001  (IK that bai ...)
            self._fail(f'Không lập được quỹ đạo: {e}')
            return
        self.D = D
        self.state_key = None
        self._draw(D)
        n = len(D['t'])
        self.sl.blockSignals(True)
        self.sl.setRange(0, n - 1)
        self.sl.setValue(0)
        self.sl.blockSignals(False)
        self.sl.setEnabled(True)
        self._show(0)
        self.info.setPlainText(D['text'])
        qd = np.degrees(D['q'])
        wide = bool(np.abs(qd).max() > 45.0)
        txt = ''
        if D['problems']:
            txt += 'Planner báo vấn đề: ' + '; '.join(D['problems']) + '. '
        txt += D.get('cam_warn', '')
        if wide:
            txt += (f'Góc khớp tới {np.abs(qd).max():.1f}° > ±45°: nếu QD75 còn bậc B (±45°) thì máy thật sẽ chặn; '
                    'chỉ chạy được khi Pr.12 / Pr.13 / Pr.8 đã đổi sang bậc D (thiết bị được báo bậc D 2026-11-30, chưa kiểm).')
        self.lbl_warn.setText(txt)
        self.lbl_warn.setVisible(bool(txt))
        self.win.status.showMessage(f'Đã lập quỹ đạo vận hành: {D["T"]:.1f} s (xấp xỉ), {len(D["steps"])} bước', 6000)

    def _fail(self, msg):
        self.D = None
        self.sl.setEnabled(False)
        self._clear_actors()
        self.lbl_warn.setText(msg)
        self.lbl_warn.show()
        self.info.clear()

    def _part_points(self):
        if self._parts is None:
            self._parts = cam.robot_parts(self.planner.robot, self.win.cfg, 3000)
        return self._parts

    def _build(self, old, new, line, change, camchk):
        w, P = self.win, self.planner
        cfg = w.cfg
        rc, cc = tool_rack.load_cfg(), tc.ChangeCfg(self.sp_cho.value(), self.sp_gap.value(), self.sp_dwell.value())
        cho, cam_in = tc.standby_insert(rc, cc)
        mouths = tool_rack.hole_mouths(rc)
        camc = cam.load_cfg()
        camc.tip_z, camc.dwell = self.sp_ctz.value(), self.sp_cdw.value()
        home_q = np.zeros(4)
        home_tip = P.tip(home_q)
        occ = {0, 1, 2, 3} - ({old} if old >= 0 else set())            # lo dang co dao
        held = old
        q = home_q.copy()
        cols = {k: [] for k in ('t', 'q', 'step', 'spin', 'held', 'occ')}
        steps, moves, cam_moves = [], [], []
        t_off = 0.0

        def push(tt, qq, spin, held_, occ_, step_i):
            n = len(tt)
            cols['t'].append(np.asarray(tt, float) - tt[0] + t_off)
            cols['q'].append(np.asarray(qq, float))
            cols['step'].append(np.full(n, step_i))
            cols['spin'].append(np.full(n, spin))
            cols['held'].append(np.full(n, held_))
            cols['occ'].append(np.full(n, sum(1 << k for k in occ_)))

        def add_move(m, camflag=False):
            nonlocal q, t_off
            moves.append(m)
            steps.append((m.name, 0, m.T, camflag))
            push(m.tr.t, m.tr.q, 0, held, occ, len(steps) - 1)
            t_off = cols['t'][-1][-1]
            q = m.tr.q[-1]
            return m

        def go(kind, p, name):
            return add_move(P.line(q, p, name) if kind == 'line' else P.ptp(q, p, name))

        def dwell(name, spin, held_before, held_after, occ_before, occ_after, dt=None, camflag=False):
            nonlocal t_off
            dt = max(cc.dwell if dt is None else dt, 0.0)
            steps.append((name, spin, dt, camflag))
            n = max(int(dt / 0.02), 1) + 1
            tt = np.linspace(0.0, dt, n)
            qq = np.tile(q, (n, 1))
            push(tt, qq, spin, held_before, occ_before, len(steps) - 1)
            cols['held'][-1][-1] = held_after                         # trang thai doi o cuoi thoi gian quay
            cols['occ'][-1][-1] = sum(1 << k for k in occ_after)
            t_off = cols['t'][-1][-1]

        mv = 'line' if line else 'ptp'
        if change:
            if old >= 0:
                go(mv, cho[old], f'Home → chờ G{old + 1}')
                go('line', cam_in[old], f'Xuống lỗ G{old + 1}')
                occ_after = occ | {old}
                dwell(f'Quay NGƯỢC nhả dao vào G{old + 1}', -1, old, -1, occ, occ_after)
                held, occ = -1, occ_after
                go('line', cho[old], f'Lên khỏi G{old + 1}')
                go(mv, cho[new], f'Chờ G{old + 1} → chờ G{new + 1}')
            else:
                go(mv, cho[new], f'Home → chờ G{new + 1}')
            go('line', cam_in[new], f'Xuống lỗ G{new + 1}')
            occ_after = occ - {new}
            dwell(f'Quay THUẬN nạp dao G{new + 1}', 1, -1, new, occ, occ_after)
            held, occ = new, occ_after
            go('line', cho[new], f'Lên khỏi G{new + 1}')

        cam_warn, cam_txt = '', []
        if camchk:
            # nghiem khop tu the kiem (mui nam ngang, bo [generation_limits]); chon nghiem PTP nhanh nhat tu vi tri hien tai
            sols = cam.check_solutions(cfg, P.robot, camc)
            if not sols:
                raise ValueError('mũi khoan nằm ngang không tới được điểm chụp (ngoài giới hạn mềm); thử tăng độ cao mũi khi chụp')
            if np.abs(q).max() > 1e-6:                 # vua thay dao xong: ve home (vi tri ly tuong) roi moi di kiem tra
                add_move(P.line(q, home_tip, 'Về home trước khi kiểm camera (thẳng)') if line
                         else P.ptp_q(q, home_q, 'Về home trước khi kiểm camera (PTP)', vibration=False))
            cand = [P.ptp_q(q, s, 'cam', vibration=True) for s in sols]
            k_best = int(np.argmin([m.T for m in cand]))
            qc, m = sols[k_best], cand[k_best]
            if self.cb_cmode.currentIndex() == 1:
                # kieu thang: PTP toi diem cho (lech STAGE_LAT mm), thang vao diem chup; chup; thang ra diem cho; PTP ve home
                ps, qs = cam.stage_point(P, camc, qc)
                # tu home khong di thang duoc (q3 + q4 >= 0 chan ngay sau khi roi home): PTP toi diem truoc camera
                ms = [P.ptp_q(q, qs, 'Tới điểm trước camera (PTP)', vibration=True)]
                for m in ms:
                    self._relax_check(m)
                    add_move(m, True)
                    cam_moves.append(m)
                m = cam.relaxed_line(P, qs, cam.tip_pose(camc), 0.0, 'Tịnh tiến vào điểm chụp (thẳng)')
                self._relax_check(m)
                add_move(m, True)
                cam_moves.append(m)
                dwell('Camera chụp kiểm tra mũi khoan', 0, held, held, occ, occ, dt=camc.dwell, camflag=True)
                m = cam.relaxed_line(P, qc, ps, 0.0, 'Ra điểm trước camera (thẳng)')
                self._relax_check(m)
                add_move(m, True)
                cam_moves.append(m)
                m = P.ptp_q(q, home_q, 'Camera → home (PTP)', vibration=False)
                self._relax_check(m)
                add_move(m, True)
                cam_moves.append(m)
            else:
                m.name = 'Tới camera (PTP, mũi nằm ngang)'
                for m in (m,):
                    self._relax_check(m)
                    add_move(m, True)
                    cam_moves.append(m)
                dwell('Camera chụp kiểm tra mũi khoan', 0, held, held, occ, occ, dt=camc.dwell, camflag=True)
                m = P.ptp_q(q, home_q, 'Camera → home (PTP)', vibration=False)
                self._relax_check(m)
                add_move(m, True)
                cam_moves.append(m)
            ex = cam.generation_excess(cfg, qc)
            if ex:
                cam_warn += ('Mũi nằm ngang cần ' + ', '.join(f'q{j} = {a:.0f}° > [generation_limits] {b:g}°' for j, a, b in ex)
                            + ' – đã BỎ ràng buộc này có chủ ý (chỉ khi kiểm camera, không sửa config.ini): máy thật sẽ chặn. ')
            parts = self._part_points()
            worst = (np.inf, '', 0.0, '')
            for m in cam_moves:
                c, who, tt = cam.move_clearance(P.robot, cfg, camc, parts, m.tr)
                if c < worst[0]:
                    worst = (c, who, tt, m.name)
            rk = min(tc.path_clearance(P, [m], rc, cc)[0] for m in cam_moves)
            cam_txt = [f'Camera: mũi ngang tại {np.round(cam.tip_pose(camc, camc.tip_z), 0)} mm, q = {np.round(np.degrees(qc), 1)}°',
                       f'Khe hở robot–camera nhỏ nhất ≈ {worst[0]:.1f} mm ({worst[1]}, {worst[3]}, t = {worst[2]:.1f} s)',
                       'Khe hở spindle–gá dao trên 2 đoạn camera (thô): '
                       + ('không xét (xa gá)' if not np.isfinite(rk) else f'{rk:.0f} mm')]
            if worst[0] < CLEAR_WARN:
                cam_warn += f'Khe hở robot–camera chỉ {worst[0]:.1f} mm (< {CLEAR_WARN:g} mm): sát camera. '
        elif self.chk_home.isChecked():
            if line:
                add_move(P.line(q, home_tip, 'Về home (thẳng)'))
            else:
                add_move(P.ptp_q(q, home_q, 'Về home (PTP)', vibration=False))

        t = np.concatenate(cols['t'])
        qa = np.vstack(cols['q'])
        D = dict(t=t, q=qa, step=np.concatenate(cols['step']), spin=np.concatenate(cols['spin']),
                 held=np.concatenate(cols['held']), occ=np.concatenate(cols['occ']), steps=steps, T=float(t[-1]),
                 mouths=mouths, problems=[f'{m.name}: {", ".join(m.problems)}' for m in moves if m.problems], line=line,
                 cam_warn=cam_warn)
        D['tip'] = P.tip_path(qa[::5])
        what = ' + '.join(x for x, on in (('thay khoan', change), ('kiểm camera', camchk)) if on)
        lines = [f'Việc: {what} · kiểu: {"đường thẳng toàn bộ" if line else "PTP, xuống/lên thẳng"}'
                 + ((' (camera: thẳng tới điểm trước, tịnh tiến vào)' if self.cb_cmode.currentIndex() == 1 else ' (camera: PTP)') if camchk else '') + f' · override {OVERRIDE:g} · '
                 f'chờ +{cc.h_cho:g} mm, cắm +{cc.gap:g} mm trên mặt gá',
                 f'Dao đang gắn: {"trống" if old < 0 else f"G{old + 1}"}' + (f' → nạp: G{new + 1}' if change else '')
                 + f' · tổng ~{D["T"]:.1f} s', *cam_txt, '']
        tt = 0.0
        for i, (nm, sp, T, _) in enumerate(steps):
            lines.append(f'{i + 1:2d}. {nm:34s} {T:6.2f} s  (t = {tt:6.1f})')
            tt += T
        D['text'] = '\n'.join(lines)
        return D

    def _relax_check(self, m):
        """Thay m.problems cua doan camera bang kiem tra BO [generation_limits]: gioi han mem, q3+q4, vuon ra sau, z mui >= z_min."""
        P, cfg = self.planner, self.win.cfg
        probs = []
        idx = np.unique(np.append(np.arange(0, len(m.tr.t), 8), len(m.tr.t) - 1))
        for i in idx:
            why = cam.relaxed_issue(cfg, m.tr.q[i])
            if why:
                probs.append(f't = {m.tr.t[i]:.2f} s: {why} ({np.round(np.degrees(m.tr.q[i]), 1)} do)')
                break
        z = min(P.tip(m.tr.q[i])[2] for i in idx[::5])
        if z < cfg.z_min - 1e-6:
            probs.append(f'mui dao xuong z = {z:.1f} mm < z_min {cfg.z_min:g} mm')
        m.problems = probs

    # ------------------------------------------------------------------ 3D ----
    def _clear_actors(self):
        pl_ = self.win.plotter
        for name in ['op_path', 'op_held'] + [f'op_slot{k}' for k in range(4)]:
            try:
                pl_.remove_actor(name, render=False)
            except Exception:                                  # noqa: BLE001
                pass
        self.actors, self.slot_actors, self.held_actor = [], [], None

    def _draw(self, D):
        self._clear_actors()
        w = self.win
        pl_ = w.plotter
        pl_.subplot(0)
        tip = w.cfg.from_world(D['tip'])
        a = pl_.add_mesh(pv.lines_from_points(tip), name='op_path', color='#0f766e', line_width=4, pickable=False,
                         reset_camera=False)
        self.actors.append(a)
        for idx in (1, 2, 3):
            pl_.subplot(idx)
            pl_.add_actor(a, reset_camera=False)
        pl_.subplot(0)
        for k in range(4):                                     # dao nam trong tung lo
            c = w.cfg.from_world(D['mouths'][k] + np.array([0.0, 0.0, TOOL_DZ]))
            cyl = pv.Cylinder(center=c, direction=(0, 0, 1), radius=TOOL_R, height=TOOL_H)
            self.slot_actors.append(pl_.add_mesh(cyl, name=f'op_slot{k}', color=COLORS[k], pickable=False, reset_camera=False))
        cyl = pv.Cylinder(center=(0, 0, 0), direction=(0, 0, 1), radius=TOOL_R, height=TOOL_H)
        self.held_actor = pl_.add_mesh(cyl, name='op_held', color=COLORS[0], pickable=False, reset_camera=False)
        self.held_actor.SetVisibility(False)
        pl_.render()

    def _apply_state(self, held, occ):
        key = (held, occ)
        if key == self.state_key:
            return
        self.state_key = key
        for k, a in enumerate(self.slot_actors):
            a.SetVisibility(bool(occ >> k & 1))
        if self.held_actor is not None:
            self.held_actor.SetVisibility(held >= 0)
            if held >= 0:
                self.held_actor.GetProperty().SetColor(*pv.Color(COLORS[held]).float_rgb)
        self._slots_text(held, occ)

    def _slots_text(self, held, occ):
        s = '&nbsp;'.join(f'<span style="color:{COLORS[k]}">{"●" if occ >> k & 1 else "○"}</span> G{k + 1}' for k in range(4))
        self.lbl_slots.setText('Lỗ trên gá (● có dao, ○ trống): ' + s)
        h = f'<span style="color:{COLORS[held]}">●</span> G{held + 1}' if held >= 0 else 'trống'
        self.lbl_held.setText(f'Dao trên spindle: {h}')

    # ------------------------------------------------------------------ phat ----
    def _show(self, j):
        w, D = self.win, self.D
        q = D['q'][j]
        for rw, v in zip(w.fk_rows, np.degrees(q)):
            rw.set(v)
        w.apply(w.cfg.joint_to_dh(q), target=None)
        held, occ, sp = int(D['held'][j]), int(D['occ'][j]), int(D['spin'][j])
        if self.held_actor is not None and held >= 0:
            d = cam.tool_dir(self.planner.robot, w.cfg, q)                 # huong truc dung cu (CAD): xuong, hoac ngang khi chup
            M = trimesh.geometry.align_vectors([0.0, 0.0, 1.0], d)
            M[:3, 3] = w.cfg.from_world(self.planner.tip(q)) + d * (TOOL_H / 2)
            vm = vtk.vtkMatrix4x4()
            for r_ in range(4):
                for c_ in range(4):
                    vm.SetElement(r_, c_, float(M[r_, c_]))
            self.held_actor.SetUserMatrix(vm)
        self._apply_state(held, occ)
        self._spin_status(sp)
        stp = D['steps'][int(D['step'][j])]
        self._cam_status(bool(stp[3]), stp[0].startswith('Camera chụp'))
        nm = D['steps'][int(D['step'][j])][0]
        self.lbl_step.setText(f'Bước {int(D["step"][j]) + 1}/{len(D["steps"])}: {nm}')
        self.lbl_t.setText(f't = {D["t"][j]:.2f} / {D["T"]:.2f} s (xấp xỉ)')
        w.plotter.render()

    def _spin_status(self, sp):
        """Dong trang thai spindle trong vung Thay Khoan Sim. Chi la nhan hien thi, CHUA dieu khien quay that."""
        txt, col = SPIN_TXT[sp]
        self.lbl_spin.setText(txt)
        self.lbl_spin.setStyleSheet(f'font-size: 13px; font-weight: bold; color: white; background: {col}; '
                                    'border-radius: 3px; padding: 3px')

    def _cam_status(self, active, shooting=False):
        """Dong trang thai camera: chi la nhan hien thi (camera that chua noi)."""
        if shooting:
            txt, col = 'Camera: ĐANG CHỤP kiểm tra mũi khoan', '#7e22ce'
        elif active:
            txt, col = 'Camera: robot đang đi vào / ra vị trí chụp', '#a78bfa'
        else:
            txt, col = 'Camera: chờ', '#64748b'
        self.lbl_cam.setText(txt)
        self.lbl_cam.setStyleSheet(f'font-size: 12px; font-weight: bold; color: white; background: {col}; '
                                   'border-radius: 3px; padding: 2px 3px')

    def _release_others(self):
        pv_ = getattr(self.win, 'preview', None)
        if pv_ is not None:
            pv_.stop()
            pv_._release_others()

    def toggle_play(self):
        if self.play:
            self.stop()
            return
        if self.D is None:
            self.plan()
            if self.D is None:
                return
        self._release_others()
        t = self.D['t']
        j0 = self.sl.value() if self.sl.value() < len(t) - 1 else 0
        self.win.cb_trail.setChecked(True)
        self.win._clear_trail()
        self.play = dict(t0=time.perf_counter(), ts=t[j0])
        self.b_play.setText('■ Dừng')
        self.timer.start(33)

    def _tick(self):
        if not self.play or self.D is None:
            return
        t = self.D['t']
        tp = self.play['ts'] + (time.perf_counter() - self.play['t0']) * self.cb_speed.currentData()
        j = min(int(np.searchsorted(t, tp)), len(t) - 1)
        self.sl.blockSignals(True)
        self.sl.setValue(j)
        self.sl.blockSignals(False)
        self._show(j)
        if j >= len(t) - 1:
            self.stop()

    def _scrub(self, j):
        if self.D is None or self.play:
            return
        self._release_others()
        self._show(int(j))

    def stop(self):
        self.timer.stop()
        self.play = None
        if hasattr(self, 'b_play'):
            self.b_play.setText('▶ Chạy mô phỏng')

    def shutdown(self):
        self.stop()
