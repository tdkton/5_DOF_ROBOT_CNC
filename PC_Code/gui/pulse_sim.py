"""Che do "Mo phong theo xung QD75": robot chay theo chuoi xung ma QD75D4 phat ra.

Hai khu rieng trong tab "PLC / THUC TE", cung mot duong xung -> goc khop -> mo hinh 3D:
  MO PHONG (gia lap, khong noi thiet bi):
  * Gia lap QD75: quy dao -> doan -> bang tam PLC -> QD75 gia lap (PLC_Simulation/qd75_sim.py), kem bao cao kiem chung.
  * PLC gia lap + danh sach diem PTP: chay CHINH chuong trinh PLC ST bang code PC (plc_link/ptp_list.py),
    ghi lai xung 4 truc theo thoi gian roi phat lai. (Ban List / ladder chi con de tham khao, khong chon tren GUI.)
  THUC TE (noi PLC that):
  * PLC that (chi doc): doc Md.20 4 truc (D220..D227) qua MC protocol, KHONG ghi gi xuong PLC.
  * Nhan tu ptp_list: nhan xung chuyen tiep qua UDP 127.0.0.1:5599 khi ptp_list.py --real dang chay.
"""
import time

import numpy as np
from qtpy import QtCore, QtWidgets

from robot import qd75_verify as qv
from robot.config import limits_note

from .widgets import collapsible

DEMOS = [('ptp', 'PTP 60° / −30° / 45° / −30°'), ('line', 'Đường thẳng 120 mm (dụng cụ xuống)')]
SPEEDS = [0.5, 1, 2, 5, 10]


class _Job(QtCore.QThread):
    """Chay ham nang o luong rieng de GUI khong dung."""
    done = QtCore.Signal(object, object)                           # (ket qua, loi)

    def __init__(self, fn, parent=None):
        super().__init__(parent)
        self.fn = fn

    def run(self):
        try:
            self.done.emit(self.fn(), None)
        except Exception as e:                                     # noqa: BLE001
            self.done.emit(None, e)


class PulseSim(QtCore.QObject):
    def __init__(self, win):
        super().__init__(win)
        self.win = win
        self.rep = None                    # Report cua lan tinh gan nhat
        self.play = None                   # dict dang phat
        self.live = None                   # dict che do theo doi PLC
        self.src = None                    # nguon phat: 'qd75' (verify) hoac 'plc' (PLC gia lap)
        self.plc_res = None                # ket qua ptp_list.simulate
        self.job = None
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.mod = qv.plc_module()
        self.drive = win.drivep.drive if win.drivep else self.mod.load_drive()

    # ------------------------------------------------------------------ giao dien ----
    def build(self):
        """Tra ve widget gom 2 khu: MO PHONG (gia lap) va THUC TE (ket noi PLC that, chi doc)."""
        cont = QtWidgets.QWidget()
        cont.setMinimumWidth(0)
        vl = QtWidgets.QVBoxLayout(cont)
        vl.setContentsMargins(0, 0, 0, 0)
        vl.setSpacing(6)
        vl.addWidget(self._build_sim())
        vl.addWidget(self._build_real())
        from .jog_panel import JogPanel
        self.jogp = JogPanel(self)                                     # (3) jog toa do + doc diem (mac dinh mo phong)
        vl.addWidget(self.jogp.build())
        from .spindle_test_panel import SpindleTestPanel
        self.spinp = SpindleTestPanel(self)                            # (4) test toc do mui khoan (mac dinh mo phong)
        vl.addWidget(self.spinp.build())
        return cont

    def _build_sim(self):
        box = QtWidgets.QGroupBox('MÔ PHỎNG (giả lập)')
        box.setStyleSheet('QGroupBox { border: 2px solid #2f6fd1; border-radius: 4px; margin-top: 8px; font-weight: bold; '
                          'color: #1f4e8c } QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 3px }')
        box.setToolTip('PLC giả lập chạy trong máy tính, không nối thiết bị thật')
        g = QtWidgets.QGridLayout(box)
        g.setContentsMargins(6, 8, 6, 4)
        g.setSpacing(3)
        self.cb_demo = QtWidgets.QComboBox()
        for k, n in DEMOS:
            self.cb_demo.addItem(n, k)
        self.sp_ovr = QtWidgets.QSpinBox()
        self.sp_ovr.setRange(1, 100)
        self.sp_ovr.setValue(25)                                  # override co dinh 0.35 ([safety_tier] override_max)
        self.sp_ovr.setSuffix(' % tốc độ')
        self.cb_speed = QtWidgets.QComboBox()
        for s_ in SPEEDS:
            self.cb_speed.addItem(f'phát ×{s_:g}', s_)
        self.cb_speed.setCurrentIndex(1)
        self.b_calc = QtWidgets.QPushButton('Tính và kiểm chứng')
        self.b_calc.setToolTip('Quỹ đạo → đoạn QD75 → bảng tạm PLC → QD75 giả lập → so với quỹ đạo dự định')
        self.b_calc.clicked.connect(self.compute)
        self.b_play = QtWidgets.QPushButton('▶ Phát xung')
        self.b_play.setEnabled(False)
        self.b_play.clicked.connect(self.toggle_play)
        self.variant = 'st'                                       # chi chay code ST; ladder / List chi de tham khao
        self.cb_kind = QtWidgets.QComboBox()
        for k, n in (('rand', 'Ngẫu nhiên'), ('joints', 'PTP góc khớp (độ)'), ('xyz', 'PTP mũi khoan xyz (mm)'),
                     ('lines', 'Đường thẳng xyz (mm)'), ('seq', 'Chuỗi J / P / L')):
            self.cb_kind.addItem(n, k)
        self.chk_line = QtWidgets.QCheckBox('Ngẫu nhiên: đi thẳng')
        self.chk_line.setToolTip('Các điểm ngẫu nhiên (trừ điểm đầu, PTP) nối nhau bằng đường thẳng mũi khoan')
        self.sp_n = QtWidgets.QSpinBox()
        self.sp_n.setRange(1, 20)
        self.sp_n.setValue(4)
        self.sp_n.setSuffix(' điểm')
        self.sp_seed = QtWidgets.QSpinBox()
        self.sp_seed.setRange(0, 9999)
        self.sp_seed.setPrefix('seed ')
        self.ed_pts = QtWidgets.QLineEdit()
        self.ed_pts.setPlaceholderText('j1,j2,j3,j4; ... (độ) | x,y,z; ... (mm) | chuỗi: P 100,350,150; L 200,350,150; J 30,20,-40,10; H 142,220,80 (trái tim: tâm x,y, rộng mm)')
        self.b_plc = QtWidgets.QPushButton('Chạy PTP qua PLC giả lập')
        self.b_plc.setToolTip('Chạy CHÍNH chương trình PLC ST trong PLC giả lập bằng code PC (plc_job):\n'
                              'PTP từng điểm từ gốc, LOAD → RUN qua D320, rồi phát lại xung bằng nút ▶.\n'
                              'Dùng ô "% tốc độ" ở trên. Điểm không đi được bị bỏ qua và ghi lý do.')
        self.b_plc.clicked.connect(self.run_plc)
        self.cb_kind.currentIndexChanged.connect(self._kind_changed)
        self._kind_changed()
        self.lbl = QtWidgets.QLabel('Chưa tính.')
        self.lbl.setWordWrap(True)
        self.lbl.setStyleSheet('font-size: 11px')
        self.rep_txt = QtWidgets.QPlainTextEdit()
        self.rep_txt.setReadOnly(True)
        self.rep_txt.setMaximumHeight(150)
        self.rep_txt.setStyleSheet('font-size: 10px')
        t1 = QtWidgets.QLabel('A. Kiểm chứng xung QD75 (mô hình gần đúng)')
        t2 = QtWidgets.QLabel('B. Chạy chương trình PLC ST trong PLC giả lập')
        for t in (t1, t2):
            t.setWordWrap(True)
            t.setStyleSheet('font-weight: bold; color: #44546a')
        g.addWidget(t1, 0, 0)
        g.addWidget(self.cb_demo, 1, 0)
        g.addWidget(self.sp_ovr, 2, 0)
        g.addWidget(self.cb_speed, 3, 0)
        g.addWidget(self.b_calc, 4, 0)
        g.addWidget(self.b_play, 5, 0)
        g.addWidget(t2, 6, 0)
        g.addWidget(self.cb_kind, 7, 0)
        g.addWidget(self.sp_n, 8, 0)
        g.addWidget(self.sp_seed, 9, 0)
        g.addWidget(self.chk_line, 10, 0)
        g.addWidget(self.ed_pts, 11, 0)
        g.addWidget(self.b_plc, 12, 0)
        note = QtWidgets.QLabel('<b>Ràng buộc khi sinh quỹ đạo (mặc định, chỉ đọc):</b> '
                                f'{limits_note(self.win.cfg)}.<br>'
                                '<i>Muốn đổi: sửa trong config.ini, mục [generation_limits] và [reach_limit]; '
                                'không sửa được trên giao diện.</i>')
        note.setWordWrap(True)
        note.setStyleSheet('font-size: 11px; color: #7a4b00; background: #fff6e0; border: 1px solid #e6c98a; '
                           'border-radius: 3px; padding: 3px; font-weight: normal')
        note.setToolTip('Điểm nào vi phạm sẽ bị bỏ qua và ghi lý do trong khung kết quả.\n'
                        'Áp dụng cho IK, kiểm tra đường đi và điểm ngẫu nhiên.')
        g.addWidget(note, 13, 0)
        g.addWidget(self.lbl, 14, 0)
        g.addWidget(self.rep_txt, 15, 0)
        self.box_sim = box
        collapsible(box, key='sim')
        return box

    def _build_real(self):
        box = QtWidgets.QGroupBox('THỰC TẾ (PLC thật, chỉ đọc)')
        box.setStyleSheet('QGroupBox { border: 2px solid #d9822b; border-radius: 4px; margin-top: 8px; font-weight: bold; '
                          'color: #a45a00 } QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 3px }')
        g = QtWidgets.QGridLayout(box)
        g.setContentsMargins(6, 8, 6, 4)
        g.setSpacing(3)
        warn = QtWidgets.QLabel(f'PLC {qv_ip()}. GUI chỉ ĐỌC xung 4 trục, không ghi gì xuống PLC. '
                                'PLC chỉ cho 1 kết nối MC: GX Works2, plc_cli, ptp_list đang nối thì GUI không nối được.')
        warn.setWordWrap(True)
        warn.setStyleSheet('font-size: 11px; color: #7a4b00; font-weight: normal')
        self.b_live = QtWidgets.QPushButton('Theo dõi PLC thật')
        self.b_live.setCheckable(True)
        self.b_live.setToolTip('Chỉ đọc: lấy xung hiện tại (Md.20) 4 trục từ PLC qua Ethernet (D220..D227) rồi quay mô hình.\n'
                               'Cần chương trình PLC ST đã nạp. Không ghi gì xuống PLC.')
        self.b_live.toggled.connect(self.toggle_live)
        self.b_udp = QtWidgets.QPushButton('Nhận từ ptp_list')
        self.b_udp.setCheckable(True)
        self.b_udp.setToolTip('PLC chỉ cho 1 kết nối MC protocol: khi ptp_list.py --real đang chạy thì GUI không tự nối PLC được.\n'
                              'Bật nút này (không nối PLC), ptp_list sẽ chuyển tiếp xung 4 trục sang GUI qua UDP 127.0.0.1:5599.')
        self.b_udp.toggled.connect(self.toggle_udp)
        self.lbl_live = QtWidgets.QLabel('Chưa kết nối. (Robot trên màn hình đang là MÔ PHỎNG.)')
        self.lbl_live.setWordWrap(True)
        self.lbl_live.setStyleSheet('font-size: 11px; font-weight: normal')
        g.addWidget(warn, 0, 0, 1, 2)
        g.addWidget(self.b_live, 1, 0, 1, 2)
        g.addWidget(self.b_udp, 2, 0, 1, 2)
        g.addWidget(self.lbl_live, 3, 0, 1, 2)
        self.box_real = box
        collapsible(box, key='real')
        return box

    # ------------------------------------------------------------------ kiem chung ----
    def compute(self):
        self.stop()
        w = self.win
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        try:
            tr = self.mod.demo_trajectory(self.cb_demo.currentData(), self.sp_ovr.value() / 100.0)
            self.tr = tr
            self.rep = qv.verify(tr, self.drive, w.cfg, w.robot)
        except Exception as e:                                     # noqa: BLE001
            self.lbl.setText(f'Lỗi: {e}')
            return
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()
        r = self.rep
        ok = sum(c[1] for c in r.checks)
        col = '#1a7f37' if r.ok else '#c62828'
        self.lbl.setText(f'<b style="color:{col}">{"ĐẠT" if r.ok else "CÓ LỖI"} {ok}/{len(r.checks)}</b> · '
                         f'{len(r.segs)} đoạn · {r.stats["T_emu"]:.1f} s · lệch mũi {r.stats["geo_max"]:.2f} mm')
        self.rep_txt.setPlainText(r.text())
        self.src = 'qd75'
        self.b_play.setEnabled(True)
        w.status.showMessage('Đã kiểm chứng xung QD75 (mô hình gần đúng, xem báo cáo)', 4000)

    # ------------------------------------------------------------------ PLC gia lap + danh sach PTP ----
    def _kind_changed(self):
        """Ngau nhien: bat so diem / seed / 'di thang'; kieu khac: bat o nhap danh sach."""
        rand = self.cb_kind.currentData() == 'rand'
        for wd in (self.sp_n, self.sp_seed, self.chk_line):
            wd.setEnabled(rand)
        self.ed_pts.setEnabled(not rand)

    def run_plc(self):
        if self.job is not None:
            return
        self.stop()
        import ptp_list as pL                                       # plc_link/ (qv da them vao sys.path)
        w = self.win
        variant, kind = self.variant, self.cb_kind.currentData()
        ovr, n, seed, txt = self.sp_ovr.value() / 100.0, self.sp_n.value(), self.sp_seed.value(), self.ed_pts.text()
        rline = self.chk_line.isChecked()
        if kind != 'rand' and not txt.strip():
            self.lbl.setText('Nhập danh sách điểm (hoặc chọn "Ngẫu nhiên").')
            return

        def work():
            planner = pL.pl.Planner(w.cfg, w.robot, override=ovr)
            pick = lambda k: txt if kind == k else ''                       # noqa: E731
            targets = pL.make_targets(w.cfg, planner, joints=pick('joints'), xyz=pick('xyz'), lines=pick('lines'),
                                      seq=pick('seq'), n_random=n if kind == 'rand' else 0, seed=seed, random_line=rline)
            moves, skipped = pL.build_moves(planner, targets)
            if not moves:
                raise ValueError('Không điểm nào đi được: ' + ' | '.join(f'{a}: {b}' for a, b in skipped))
            lines = []
            r = pL.simulate(self.drive, moves, variant, log=lines.append)
            r.update(skipped=skipped, log=lines, variant=variant, plan=pL.describe(moves))
            return r

        self.b_plc.setEnabled(False)
        self.b_play.setEnabled(False)
        self.lbl.setText('Đang chạy PLC giả lập (chương trình PLC thật, vài chục giây)...')
        self.job = _Job(work, self)
        self.job.done.connect(self._plc_done)
        self.job.start()

    def _plc_done(self, r, err):
        self.job = None
        self.b_plc.setEnabled(True)
        if err is not None:
            self.lbl.setText(f'<b style="color:#c62828">Lỗi:</b> {err}')
            return
        self.plc_res, self.src = r, 'plc'
        txt = [f'PLC giả lập chạy bản {r["variant"].upper()}: {r["n"]} chuyển động, {r["T"]:.1f} s PLC, về gốc đúng.']
        txt += [f'BỎ QUA {a}: {b}' for a, b in r['skipped']]
        txt += ['Kế hoạch (PC):'] + ['  ' + x for x in r['plan']] + ['Chạy qua PLC:'] + [x.strip() for x in r['log']]
        self.rep_txt.setPlainText('\n'.join(txt))
        self.lbl.setText(f'<b style="color:#1a7f37">XONG</b> · {r["n"]} chuyển động · {r["T"]:.1f} s · '
                         f'bỏ qua {len(r["skipped"])} điểm · bấm ▶ để xem')
        self.cb_speed.setCurrentIndex(SPEEDS.index(5))
        self.b_play.setEnabled(True)
        self.win.status.showMessage('PLC giả lập xong - bấm ▶ Phát xung', 4000)

    # ------------------------------------------------------------------ phat xung ----
    def toggle_play(self):
        if self.play:
            self.stop()
            return
        if self.b_live.isChecked():
            self.b_live.setChecked(False)
        if self.b_udp.isChecked():
            self.b_udp.setChecked(False)
        self._stop_preview()
        w = self.win
        if self.src == 'plc':
            r = self.plc_res
            t, q, p_pulse, v_ref, tip = r['t'], r['q'], r['pulses'], None, None
        else:
            r = self.rep
            ie = r.stats['ie']
            t, q, p_pulse, v_ref, tip = r.emu.t[ie], r.q[ie], r.emu.p_joint[ie], r.emu.v[ie], r.stats['tip_t']
        qd = np.gradient(q, t, axis=0)
        qdd = np.gradient(qd, t, axis=0)
        k = 5                                                          # lam tron gia toc (xung nguyen -> nhieu)
        ker = np.ones(k) / k
        qdd = np.stack([np.convolve(qdd[:, i], ker, mode='same') for i in range(4)], axis=1)
        self.play = dict(t=t, q=q, qd=qd, qdd=qdd, tip=tip, t0=time.perf_counter(), p=p_pulse, v=v_ref)
        w.start_trail()
        self.b_play.setText('■ Dừng')
        self.timer.start(16)

    def _show(self, q, tip=None, qd=None, qdd=None):
        w = self.win
        for rw, v in zip(w.fk_rows, np.degrees(q)):
            rw.set(v)
        if qd is not None and w.drivep:
            w.drivep.exact = (qd, qdd)
        w.apply(w.cfg.joint_to_dh(q), target=tip, src='real' if self.live else None)

    def _tick(self):
        if self.play:
            p = self.play
            speed = self.cb_speed.currentData()
            tp = (time.perf_counter() - p['t0']) * speed
            j = min(int(np.searchsorted(p['t'], tp)), len(p['t']) - 1)
            self._show(p['q'][j], None if p['tip'] is None else p['tip'][j], p['qd'][j], p['qdd'][j])
            ref = '' if p['v'] is None else f' · trục chuẩn {p["v"][j]:.0f} xung/s'
            self.lbl.setText(f't = {p["t"][j]:.2f} s · xung J1..J4: {" ".join(f"{int(x):>8d}" for x in p["p"][j])}{ref}')
            if j >= len(p['t']) - 1:
                self.stop()
        elif self.live:
            self._poll()

    def _stop_preview(self):
        """Tab XEM TRUOC dang phat thi dung lai (hai ben khong tranh nhau robot tren man hinh)."""
        pv_ = getattr(self.win, 'preview', None)
        if pv_ is not None:
            pv_.stop()

    def stop(self):
        self.timer.stop()
        self.play = None
        self.b_play.setText('▶ Phát xung')

    # ------------------------------------------------------------------ PLC that ----
    def toggle_live(self, on):
        if not on:
            self._close_live()
            return
        jp = getattr(self, 'jogp', None)
        if jp is not None and jp.chk_real.isChecked():
            jp.chk_real.setChecked(False)                              # PLC chi cho 1 ket noi MC
        sp_ = getattr(self, 'spinp', None)
        if sp_ is not None and sp_.real_active():                      # spindle that dang quay: khong cuop ket noi
            self.b_live.blockSignals(True)
            self.b_live.setChecked(False)
            self.b_live.blockSignals(False)
            self.lbl_live.setText('Đang chạy test spindle THẬT (giữ kết nối MC): bấm ■ DỪNG ở tab JOG + Spindle rồi mới theo dõi PLC.')
            return
        from gui import proc_console
        if proc_console.real_busy():                                   # CLI that (calib / thay mui) dang giu ket noi MC
            self.b_live.blockSignals(True)
            self.b_live.setChecked(False)
            self.b_live.blockSignals(False)
            self.lbl_live.setText('Đang chạy THẬT từ tab CALIBRATION / Thay mũi (giữ kết nối MC): dùng "Nhận từ ptp_list".')
            return
        self.stop()
        self._stop_preview()
        if self.b_udp.isChecked():
            self.b_udp.setChecked(False)
        try:
            import sys
            sys.path.insert(0, str(qv.PLC_DIR))
            from plc_comm import QPlc
            plc = QPlc()
            plc.plc.soc_timeout = 0.5
            plc.connect()
        except Exception as e:                                         # noqa: BLE001
            self.b_live.blockSignals(True)
            self.b_live.setChecked(False)
            self.b_live.blockSignals(False)
            self.lbl_live.setText(f'Không nối được PLC {qv_ip()}: {e}. PLC chỉ cho 1 kết nối: nếu ptp_list.py hoặc GX Works2 '
                                  'đang nối thì tắt nó, hoặc dùng nút "Nhận từ ptp_list".')
            return
        self.live = dict(plc=plc, fails=0, last=None)
        self.win.btn_watch.connected()
        self.win.set_pose_source('real', 'theo dõi PLC', stream=True)
        self.win.set_mc('Theo dõi PLC')
        self.win.start_trail()
        self.timer.start(50)

    def toggle_udp(self, on):
        if not on:
            self._close_live()
            return
        self.stop()
        self._stop_preview()
        if self.b_live.isChecked():
            self.b_live.setChecked(False)
        import socket
        sk = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sk.bind(('127.0.0.1', 5599))
        except OSError as e:
            sk.close()
            self.b_udp.blockSignals(True)
            self.b_udp.setChecked(False)
            self.b_udp.blockSignals(False)
            self.lbl_live.setText(f'Không mở được cổng UDP 5599 (đang có GUI khác nghe?): {e}')
            return
        sk.setblocking(False)
        self.live = dict(sock=sk, fails=0, last=None, t_rx=time.perf_counter())
        self.win.set_pose_source('real', 'đang chạy · UDP 5599', stream=True)   # GUI khong giu MC: tien trinh chay giu
        self.win.start_trail()
        self.lbl_live.setText('Chờ ptp_list.py --real gửi xung sang... (không nối PLC)')
        self.timer.start(50)

    def _recv(self, L):
        """Doc het goi UDP dang cho, lay goi cuoi; None neu khong co."""
        import json
        last = None
        while True:
            try:
                data = L['sock'].recv(4096)
            except (BlockingIOError, OSError):
                break
            try:
                last = json.loads(data.decode())
            except ValueError:
                pass
        return last

    def _poll(self):
        L = self.live
        if 'sock' in L:
            pkt = self._recv(L)
            if pkt is None:
                if time.perf_counter() - L['t_rx'] > 3.0:
                    self.lbl_live.setText('Chờ ptp_list.py --real gửi xung sang... (không nhận được gói nào)')
                return
            L['t_rx'] = time.perf_counter()
            st = dict(pos=np.array(pkt['pos']), state=pkt['state'], no=pkt['seg'], err=pkt['err'])
            if pkt.get('sys') is not None and pkt.get('sys') != L.get('sys'):     # goi cu khong co 'sys' -> bo qua
                L['sys'] = pkt['sys']
                self.win.gate.set_d325(pkt['sys'], 'gói UDP của tiến trình đang chạy')
        else:
            st = None
        try:
            if st is None:
                st = self.mod.read_status(L['plc'], self.drive)
                L['n'] = L.get('n', 0) + 1
                if L['n'] % 5 == 1:                                    # D325 (den GOC) moi 5 chu ky doc
                    sy = int(L['plc'].plc.batchread_wordunits(headdevice='D325', readsize=1)[0])
                    if sy != L.get('sys'):
                        L['sys'] = sy
                        self.win.gate.set_d325(sy, 'theo dõi PLC')
                    bt = L['plc'].plc.batchread_wordunits(headdevice='D380', readsize=2)     # 3 nut cung: trang thai, dem yeu cau HOME
                    self.win.btn_watch.feed(bt[0], bt[1])
        except Exception as e:                                         # noqa: BLE001
            L['fails'] += 1
            self.lbl_live.setText(f'Mất kết nối PLC ({L["fails"]}): {e}')
            if L['fails'] >= 5:
                self.b_live.setChecked(False)
                self.lbl_live.setText('Hết thời gian chờ PLC: PLC chỉ cho 1 kết nối, có thể ptp_list.py hoặc GX Works2 '
                                      'đang giữ nó. Khi chạy ptp_list.py --real, dùng nút "Nhận từ ptp_list" '
                                      'thay cho "Theo dõi PLC thật".')
            return
        L['fails'] = 0
        self.win.pose_tick()                                           # nguon THAT: vua co du lieu
        q = self.drive.to_rad(st['pos'])
        now = time.perf_counter()
        qd = qdd = None
        if L['last'] is not None:
            dt = max(now - L['last'][0], 1e-3)
            qd = (q - L['last'][1]) / dt
            if L['last'][2] is not None:
                qd = 0.5 * qd + 0.5 * L['last'][2]                    # lam tron: xung nguyen -> toc do nhieu
            qdd = np.zeros(4)
        L['last'] = (now, q, qd)
        self._show(q, None, qd, qdd)
        self.lbl_live.setText(f'{"ptp_list" if "sock" in L else "PLC thật"} · {self.mod.STATE.get(st["state"], st["state"])} · đoạn {st["no"]} · '
                              f'xung J1..J4: {" ".join(f"{int(x):>8d}" for x in st["pos"])} · lỗi trục {st["err"]}')

    def _close_live(self):
        if self.live:
            self.timer.stop()
            try:
                if 'sock' in self.live:
                    self.live['sock'].close()
                else:
                    self.live['plc'].close()
            except Exception:                                          # noqa: BLE001
                pass
            self.live = None
            self.win.set_pose_source('sim')
            self.win.set_mc(None)
            self.lbl_live.setText('Đã ngắt. Robot trên màn hình lại là MÔ PHỎNG.')

    def shutdown(self):
        if getattr(self, 'spinp', None) is not None:
            self.spinp.shutdown()                                      # dung spindle truoc, roi moi ngat ket noi
        if getattr(self, 'jogp', None) is not None:
            self.jogp.shutdown()
        if self.job is not None:
            self.job.wait(60000)
        self.stop()
        self._close_live()


def qv_ip():
    return f'{qv.plc_module().defs.PLC_IP}:{qv.plc_module().defs.PLC_PORT}'
