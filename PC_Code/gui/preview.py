"""Tab "XEM TRUOC": xem quy dao SE chay truoc khi bam yes (cong chay that: gui/real_gate.py, khung CHO CHAY THAT o dau tab).

Tien trinh chay (calib / tool_cycle_run / drill_run / ptp_list) ghi ket qua PLC GIA LAP ra file tam (plc_link/preview_io.py)
ngay truoc cau hoi 'yes'. Tab nay chi DOC file do (poll 0,5 s): ve ca duong di cua mui khoan trong 3D, cho phat / keo xem
robot di, liet ke cac diem bi bo qua. Khong ket noi PLC: viec chay chi xay ra khi nguoi van hanh bam yes o khung CHO CHAY THAT.
Thoi gian la cua PLC gia lap (hinh hoc dang tin, thoi gian co the lech vai chuc %).
"""
import sys
import time

import numpy as np
import pyvista as pv
from qtpy import QtCore, QtWidgets

from robot import qd75_verify as qv

from .real_gate import GatePanel
from .view_bar import PHASE_STYLE, PLAN_OPACITY, dwell_points, phase_mesh
from .widgets import collapsible

SPEEDS = [0.5, 1, 2, 5, 10]
FRESH_S = 60.0                 # file moi hon the -> tu chuyen sang tab
OLD_S = 600.0                  # file cu hon the -> canh bao co the la ke hoach cu
PATH_COLOR = '#6366f1'


class Preview(QtCore.QObject):
    def __init__(self, win):
        super().__init__(win)
        self.win = win
        self.data = None                       # dict tu preview_io.read
        self.tip_cad = None                    # duong mui dao, he CAD
        self.mtime = None
        self.seen_id = None
        self.actors = []
        self.play = None                       # dict dang phat
        sys.path.insert(0, str(qv.PLC_DIR))
        import preview_io                      # plc_link/
        self.io = preview_io
        self.timer = QtCore.QTimer(self)       # phat
        self.timer.timeout.connect(self._tick)
        self.poll = QtCore.QTimer(self)        # theo doi file
        self.poll.timeout.connect(self._poll)
        self.poll.start(500)

    # ------------------------------------------------------------------ giao dien ----
    def build(self):
        box = QtWidgets.QGroupBox('XEM TRƯỚC QUỸ ĐẠO')
        box.setStyleSheet('QGroupBox { border: 2px solid #6366f1; border-radius: 4px; margin-top: 8px; font-weight: bold; '
                          'color: #4338ca } QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 3px }')
        g = QtWidgets.QGridLayout(box)
        g.setContentsMargins(6, 8, 6, 4)
        g.setSpacing(3)
        how = QtWidgets.QLabel('Khi bật <b>Xem trước khi chạy thật</b> (đầu tab CALIBRATION / VẬN HÀNH), mỗi lần chạy thật '
                               'quỹ đạo hiện ở đây cùng khung <b>CHỜ CHẠY THẬT</b>: xem ít nhất 5 s, tick đủ ô rồi bấm '
                               '<b>yes</b>. CALIBRATION hỏi lại như vậy trước mỗi lần robot đổi điểm. Tab này không điều khiển robot.')
        how.setWordWrap(True)
        how.setStyleSheet('font-size: 11px; color: #44546a; font-weight: normal')
        self.lbl_head = QtWidgets.QLabel('Chưa có quỹ đạo xem trước.')
        self.lbl_head.setWordWrap(True)
        self.lbl_head.setStyleSheet('font-size: 12px; font-weight: normal')
        self.lbl_warn = QtWidgets.QLabel()
        self.lbl_warn.setWordWrap(True)
        self.lbl_warn.setStyleSheet('font-size: 11px; font-weight: bold; color: #b91c1c; background: #fee2e2; '
                                    'border: 1px solid #fca5a5; border-radius: 3px; padding: 3px')
        self.lbl_warn.hide()
        self.b_play = QtWidgets.QPushButton('▶ Phát')
        self.b_play.setEnabled(False)
        self.b_play.clicked.connect(self.toggle_play)
        self.cb_speed = QtWidgets.QComboBox()
        for s_ in SPEEDS:
            self.cb_speed.addItem(f'×{s_:g}', s_)
        self.cb_speed.setCurrentIndex(2)
        self.sl = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.sl.setEnabled(False)
        self.sl.valueChanged.connect(self._scrub)
        self.lbl_t = QtWidgets.QLabel('')
        self.lbl_t.setStyleSheet('font-size: 11px; font-weight: normal')
        self.info = QtWidgets.QPlainTextEdit()
        self.info.setReadOnly(True)
        self.info.setMaximumHeight(220)
        self.info.setStyleSheet('font-size: 10px')
        g.addWidget(how, 0, 0, 1, 2)
        g.addWidget(self.lbl_head, 1, 0, 1, 2)
        g.addWidget(self.lbl_warn, 2, 0, 1, 2)
        g.addWidget(self.b_play, 4, 0)
        g.addWidget(self.cb_speed, 4, 1)
        g.addWidget(self.sl, 5, 0, 1, 2)
        g.addWidget(self.lbl_t, 6, 0, 1, 2)
        g.addWidget(self.info, 7, 0, 1, 2)
        self.box = box
        collapsible(box, key='preview')
        self.gate = GatePanel(self.win, self)              # khung CHO CHAY THAT (an khi khong cho)
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)
        v.setContentsMargins(0, 0, 0, 0)
        v.addWidget(self.gate)
        v.addWidget(box)
        return w

    # ------------------------------------------------------------------ nap file ----
    def _poll(self):
        m = self.io.mtime_ns()
        if m is None or m == self.mtime:
            self._age()
            return
        try:
            d = self.io.read()
        except Exception:                                      # noqa: BLE001  (dang ghi do / file hong: thu lai lan sau)
            return
        self.mtime = m
        self.load(d)

    def load(self, d):
        """Nhan mot ket qua preview_io.read; ve duong di, cap nhat nhan. Tach rieng de thu khong can cua so."""
        self.stop()
        w = self.win
        self.data = d
        self.tip_cad = w.cfg.from_world(d['tip'])
        self._draw()
        self.set_trail()
        meta = d['meta']
        n = len(d['t'])
        self.sl.blockSignals(True)
        self.sl.setRange(0, max(n - 1, 0))
        self.sl.setValue(0)
        self.sl.blockSignals(False)
        self.sl.setEnabled(n > 1)
        self.b_play.setEnabled(n > 1)
        self._text(meta)
        self._age()
        self.lbl_t.setText('Kéo thanh trượt hoặc bấm ▶ để xem robot đi.')
        fresh = time.time() - meta.get('created', 0) < FRESH_S
        if meta['id'] != self.seen_id and fresh:
            self.seen_id = meta['id']
            tabs, page = getattr(w, 'tabs', None), getattr(self, 'page_widget', None)
            if tabs is not None and page is not None and not getattr(w, 'hold_tab', False):   # dang chay CLI tu GUI: giu tab lenh
                tabs.setCurrentWidget(page)
            w.status.showMessage(f'Có quỹ đạo xem trước mới, id {meta["id"]}', 8000)
        self.seen_id = meta['id']

    def set_trail(self):
        """Quy dao moi: xoa vet mui khoan cu (duong ke hoach da ve rieng 'prev_path'; vet ghi lai khi phat)."""
        w, tip = self.win, self.tip_cad
        if tip is None or len(tip) < 2 or not hasattr(w, 'trail_mesh'):
            return
        w.start_trail()

    def show_if_new(self, mtime0):
        """Goi khi mot lan chay GIA LAP tu GUI ket thuc: neu file xem truoc da doi so voi mtime0 -> nap, mo tab XEM TRUOC.
        -> True neu da mo."""
        m = self.io.mtime_ns()
        if m is None or m == mtime0:
            return False
        if m != self.mtime:
            try:
                d = self.io.read()
            except Exception:                                  # noqa: BLE001
                return False
            self.mtime = m
            self.load(d)
        else:
            self.set_trail()
        tabs, page = getattr(self.win, 'tabs', None), getattr(self, 'page_widget', None)
        if tabs is not None and page is not None:
            tabs.setCurrentWidget(page)
        return True

    def _text(self, meta):
        lo, hi = meta.get('soft_min_deg', []), meta.get('soft_max_deg', [])
        lines = [f'id {meta["id"]}',
                 f'bậc {meta.get("tier", "?")} · override {meta.get("override", 0):g} (tối đa {meta.get("override_max", 0):g}) · '
                 f'{"kế hoạch CHẠY THẬT" if meta.get("real") else "chỉ giả lập"}',
                 f'{meta.get("n_moves", 0)} chuyển động · ~{meta.get("T", 0):.1f} s '
                 f'({"thời gian kế hoạch" if meta.get("plan_time") else "PLC giả lập, thời gian xấp xỉ"})',
                 f'Giới hạn mềm PC đã dùng (độ): min {self._fmt(lo)} · max {self._fmt(hi)}',
                 f'q3+q4 ≥ {meta.get("q34_min_deg", 0):g}° · z ≥ {meta.get("z_min_mm", 0):g} mm · '
                 f'không vươn sau trục J1 quá {meta.get("back_margin_mm", 0):g} mm', '', 'Kế hoạch:']
        lines += ['  ' + x for x in meta.get('plan', [])]
        sk = meta.get('skipped', [])
        if sk:
            lines += ['', 'BỎ QUA (cũng sẽ KHÔNG chạy thật):'] + [f'  {a}: {b}' for a, b in sk]
        self.info.setPlainText('\n'.join(lines))
        wide = [x for x in list(lo) + list(hi) if abs(x) > 45.0 + 1e-9]
        if meta.get('tier') == 'B' and wide:
            self.lbl_warn.setText('⚠ Giới hạn mềm của PC rộng hơn ±45° (bậc B, QD75 chỉ ±45°). Quỹ đạo này có thể vượt giới hạn '
                                  'QD75. Sửa [soft_limits] về ±44° trước khi chạy thật.')
            self.lbl_warn.show()
        else:
            self.lbl_warn.hide()

    @staticmethod
    def _fmt(v):
        return ', '.join(f'{x:g}' for x in v)

    def _age(self):
        if not self.data:
            return
        meta = self.data['meta']
        age = time.time() - meta.get('created', 0)
        col = '#b45309' if age > OLD_S else '#1a7f37'
        old = ' · <b>CÓ THỂ LÀ KẾ HOẠCH CŨ</b>' if age > OLD_S else ''
        self.lbl_head.setText(f'<b style="color:{col}">id {meta["id"]}</b> · tạo {time.strftime("%H:%M:%S", time.localtime(meta.get("created", 0)))}'
                              f' ({age:.0f} s trước){old}')

    # ------------------------------------------------------------------ 3D ----
    def _clear_actors(self):
        pl = self.win.plotter
        self.win.paths.unregister('preview')
        for name in ('prev_path', 'prev_dwell', 'prev_start', 'prev_end'):
            try:
                pl.remove_actor(name, render=False)
            except Exception:                                  # noqa: BLE001
                pass
        self.actors = []

    def _draw(self):
        """Ve CA duong di (tinh) o khung nhin chinh va 3 khung phu; dung actor rieng, khong dung vet 'trail'."""
        self._clear_actors()
        pl = self.win.plotter
        tip = self.tip_cad
        if tip is None or len(tip) < 2:
            return
        pl.subplot(0)
        d = self.data or {}
        self.phases = {'plan'}
        if d.get('ph_tip') is not None and len(d['ph_tip']) >= 2:   # file moi: to mau theo giai doan (duong ke hoach)
            ptip, ph = self.win.cfg.from_world(d['ph_tip']), list(d['ph'])
            self.phases = set(ph)
            parts = [('prev_path', phase_mesh(ptip, ph), dict(scalars='rgb', rgb=True, preference='cell', line_width=4,
                                                               opacity=PLAN_OPACITY)),
                     ('prev_dwell', dwell_points(ptip, ph), dict(color=PHASE_STYLE['dwell'][1], point_size=11,
                                                                 render_points_as_spheres=True))]
        else:
            parts = [('prev_path', pv.lines_from_points(tip), dict(color=PATH_COLOR, line_width=4, opacity=PLAN_OPACITY))]
        parts += [('prev_start', pv.Sphere(radius=7, center=tip[0]), dict(color='#16a34a')),
                  ('prev_end', pv.Sphere(radius=7, center=tip[-1]), dict(color='#e11d48'))]
        for name, mesh, kw in parts:
            if mesh is None:
                continue
            a = pl.add_mesh(mesh, name=name, pickable=False, reset_camera=False, **kw)
            self.actors.append(a)
            for idx in (1, 2, 3):
                pl.subplot(idx)
                pl.add_actor(a, reset_camera=False)
            pl.subplot(0)
        self._vis()

    def _vis(self, *_):
        """Hien / an theo nut chung "Hien duong di mui khoan" tren khung 3D (PathRegistry)."""
        self.win.paths.register('preview', self.actors, getattr(self, 'phases', {'plan'}))

    # ------------------------------------------------------------------ phat ----
    def _show(self, j):
        w = self.win
        q = self.data['q'][j]
        for rw, v in zip(w.fk_rows, np.degrees(q)):
            rw.set(v)
        w.apply(w.cfg.joint_to_dh(q), target=None, src='preview')
        if w.pose_kind != 'preview':
            w.set_pose_source('preview', f'id {self.data["meta"].get("id", "?")}')
        t = self.data['t']
        self.lbl_t.setText(f't = {t[j] - t[0]:.2f} / {t[-1] - t[0]:.2f} s (xấp xỉ) · xung J1..J4: '
                           + ' '.join(f'{int(x):>8d}' for x in self.data['pulses'][j]))

    def _release_others(self):
        """Dung phat / theo doi cua tab PLC de hai ben khong tranh nhau robot tren man hinh."""
        p = getattr(self.win, 'pulse', None)
        if p is None:
            return
        p.stop()
        for b in (p.b_live, p.b_udp):
            if b.isChecked():
                b.setChecked(False)

    def toggle_play(self):
        if self.play:
            self.stop()
            return
        if self.data is None:
            return
        self._release_others()
        t = self.data['t']
        j0 = self.sl.value() if self.sl.value() < len(t) - 1 else 0
        self.win.start_trail()
        self.play = dict(t0=time.perf_counter(), ts=t[j0] - t[0], j=j0)
        self.b_play.setText('■ Dừng')
        self.timer.start(16)

    def _tick(self):
        if not self.play:
            return
        t = self.data['t']
        tp = self.play['ts'] + (time.perf_counter() - self.play['t0']) * self.cb_speed.currentData()
        j = min(int(np.searchsorted(t - t[0], tp)), len(t) - 1)
        self.sl.blockSignals(True)
        self.sl.setValue(j)
        self.sl.blockSignals(False)
        self._show(j)
        if j >= len(t) - 1:
            self.stop()

    def _scrub(self, j):
        if self.data is None or self.play:
            return
        self._release_others()
        self._show(int(j))

    def stop(self):
        self.timer.stop()
        self.play = None
        if hasattr(self, 'b_play'):
            self.b_play.setText('▶ Phát')

    def shutdown(self):
        self.poll.stop()
        self.stop()
