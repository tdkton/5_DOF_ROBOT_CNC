"""Cong chay THAT dung chung (GD2, 2026-12-24). GUI la noi duy nhat duoc tra loi cau hoi 'yes' cua CLI.

- Xem truoc TUY CHON (o "Xem trước khi chạy thật", luu QSettings 'real_preview', mac dinh BAT):
  * BAT: CLI ghi quy dao (preview_io) roi hoi 'yes' -> khung "CHỜ CHẠY THẬT" o tab XEM TRUOC. Nut yes chi mo khi: quy dao
    dang hien co id TRUNG id CLI vua in, da hien >= PREVIEW_MIN_S giay, tick du o, khong co diem bi bo qua (E9),
    tien trinh van chay. Huy = gui dong trong (CLI dung). Khong bao gio tu chay khi het gio.
  * TAT: lan chay THAT dau tien cua phien -> hop tick + yes (E1); cac lan sau trong phien GUI tu tra loi 'yes'.
- D325 (den GOC tren khung 3D): chi cap nhat tu du lieu co san (theo doi PLC, goi UDP, nut "Đọc PLC", "Xác nhận gốc").
  D325 da biet (<= D325_FRESH_S giay) ma khac 3 -> chan nut chay, ghi ly do. Chua biet -> cho chay (CLI tu kiem D325).
- Mui dang gan (E6): mot trang thai chung (None = CHUA RO, 0 = trong, 1..3 = G1..G3), luu PC_Code/logs/held_tool.json. Chi doi boi nguoi
  van hanh (o "Mũi đang gắn") hoac dong 'MUI DANG GAN' cua script chay THAT; mo phong KHONG dung toi. CHUA RO -> khoa chay THAT.
- Override chung (E5): mot o o dau tab CALIBRATION / VAN HANH, cac o override cua tung panel theo no (chi doc).
"""
import json
import time
from pathlib import Path

from qtpy import QtCore, QtWidgets
from robot.config import N_SLOT

from gui.widgets import settings
from gui.yes_dialog import TICK_ESTOP, TICK_HOME, YesDialog

PREVIEW_MIN_S = 5.0
D325_FRESH_S = 120.0
OVR_MIN, OVR_DEFAULT, OVR_MAX_GUI = 0.05, 0.4, 0.45    # 2026-12-28 nguoi van hanh yeu cau: tran 0.35 -> 0.45, mac dinh 0.35 -> 0.4
AXIS_JOINT = {1: 2, 2: 1, 3: 4, 4: 3}             # truc QD75 -> khop (CLAUDE.md; config.ini drive.axis_order)


HELD_FILE = Path(__file__).resolve().parents[1] / 'logs' / 'held_tool.json'


def held_text(v):
    return 'CHƯA RÕ' if v is None else ('trống' if v == 0 else f'G{v}')


def _bool_set(key, default):
    v = settings().value(key, None)
    return default if v is None else str(v).lower() in ('1', 'true', 'yes')


class RealGate(QtCore.QObject):
    changed = QtCore.Signal()

    def __init__(self, win):
        super().__init__(win)
        self.win = win
        self.preview_on = _bool_set('real_preview', True)
        self.session_ok = False                     # E1: da xac nhan lan dau trong phien (khi tat xem truoc)
        self.d325 = self.d325_t = None
        self.d325_src = ''
        self.pending = None
        self.task_lines = []                        # o tick rieng cua tac vu sap chay (before_start -> request)
        from robot.config import read_ini
        ini = read_ini()
        tier = ini['safety_tier'] if ini.has_section('safety_tier') else {}
        self.ov_max = min(OVR_MAX_GUI, float(tier.get('override_max', 0.1)))
        self.override = min(OVR_DEFAULT, self.ov_max)
        self.ov_spins = []
        self.held_path = HELD_FILE
        self.held = self._load_held()

    # ------------------------------------------------------------------ mui dang gan (E6) ----
    def _load_held(self):
        try:
            v = json.loads(Path(self.held_path).read_text(encoding='utf-8')).get('held')
            return v if type(v) is int and 0 <= v <= N_SLOT else None
        except (OSError, ValueError, AttributeError):
            return None                                 # chua co file / hong: chua ro

    def set_held(self, v, src=''):
        self.held = v if v is None else int(v)
        try:
            p = Path(self.held_path)
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text(json.dumps(dict(held=self.held, src=src, time=time.strftime('%Y-%m-%d %H:%M:%S')), ensure_ascii=False),
                         encoding='utf-8')
        except OSError as e:
            self.win.status.showMessage(f'Không lưu được trạng thái mũi đang gắn: {e}', 8000)
        self.changed.emit()

    def held_block(self, want=None, what=''):
        """Ly do chan chay THAT theo mui dang gan; want = gia tri bat buoc (0..4) hoac None (chi can biet ro)."""
        if self.held is None:
            return ('Chưa rõ mũi đang gắn trên spindle (chưa khai báo, hoặc lần chạy thật trước không kết thúc bình thường).\n'
                    'Nhìn spindle thật rồi chọn ở ô "Mũi đang gắn" đầu tab.')
        if want is not None and self.held != want:
            return (f'{what} cần spindle {"TRỐNG" if want == 0 else f"đang gắn G{want}"}, nhưng ô "Mũi đang gắn" là '
                    f'{held_text(self.held)}. Kiểm spindle thật rồi chọn lại.')
        return ''

    # ------------------------------------------------------------------ cai dat ----
    def set_preview(self, on):
        self.preview_on = bool(on)
        settings().setValue('real_preview', '1' if on else '0')
        self.changed.emit()

    def set_override(self, v):
        self.override = max(OVR_MIN, min(float(v), self.ov_max))
        for sp in self.ov_spins:
            sp.blockSignals(True)
            sp.setValue(self.override)
            sp.blockSignals(False)
            sp.valueChanged.emit(sp.value())                # panel cap nhat ke hoach theo override moi
        self.changed.emit()

    def bind_override(self, spins):
        """O override rieng cua panel -> chi doc, theo o chung."""
        for sp in spins:
            sp.setReadOnly(True)
            sp.setButtonSymbols(QtWidgets.QAbstractSpinBox.NoButtons)
            sp.setToolTip('Theo ô Override chung ở đầu tab (CALIBRATION / VẬN HÀNH).')
            self.ov_spins.append(sp)
        self.set_override(self.override)

    # ------------------------------------------------------------------ D325 ----
    def set_d325(self, v, src=''):
        self.d325 = None if v is None else int(v)
        self.d325_t = time.time() if v is not None else None
        self.d325_src = src
        strip = getattr(self.win, 'strip', None)
        if strip is not None:
            strip.set_home(self.d325, self.d325_t, src)
        self.changed.emit()

    def d325_known(self):
        if self.d325 is None or self.d325_t is None:
            return None
        return self.d325 if time.time() - self.d325_t <= D325_FRESH_S else None

    def home_block(self):
        """Ly do chan chay THAT theo D325 da biet, '' neu khong chan."""
        v = self.d325_known()
        if v is None or v == 3:
            return ''
        why = {0: 'PLC KHÔNG AN TOÀN (D325 = 0): thiếu tín hiệu an toàn / alarm driver / QD75 chưa READY.',
               1: 'Chưa xác nhận gốc (D325 = 1): đưa robot về gốc rồi bấm "Xác nhận gốc" ở đầu tab.',
               4: 'PLC đang chạy quỹ đạo (D325 = 4).',
               9: 'PLC đang LỖI chốt (D325 = 9): xử lý nguyên nhân rồi bấm "Reset lỗi…" ở đầu tab.'}
        return why.get(v, f'D325 = {v}, chưa SẴN SÀNG.')

    # ------------------------------------------------------------------ truoc khi bat tien trinh THAT ----
    def before_start(self, title, lines):
        """-> True neu duoc bat tien trinh chay THAT. lines: cac muc can tick rieng cua tac vu."""
        why = self.home_block()
        if why:
            QtWidgets.QMessageBox.warning(self.win, 'Chưa chạy được', why)
            return False
        if self.preview_on:
            self.task_lines = list(lines)               # tick o khung CHO CHAY THAT (tab XEM TRUOC)
            return True
        if self.session_ok:
            return True
        dlg = YesDialog(self.win, f'{title} · lần chạy THẬT đầu tiên của phiên',
                        'Đang TẮT "Xem trước khi chạy thật": sau khi bấm yes, robot chạy ngay khi kế hoạch lập xong. '
                        'Các lần chạy thật sau trong phiên này KHÔNG hỏi lại (bật lại "Xem trước" nếu muốn duyệt từng lần).',
                        checks=list(lines) + [TICK_ESTOP])
        if dlg.exec() != QtWidgets.QDialog.Accepted:
            return False
        self.session_ok = True
        return True

    # ------------------------------------------------------------------ CLI hoi 'yes' ----
    def request(self, owner, title, pv_id, prompt, on_yes, on_cancel, alive, checks=None, force=False, no_preview=False):
        """CLI (hoac tac vu trong GUI) dang cho 'yes'. Bat xem truoc -> khung CHO CHAY THAT; tat -> tra loi ngay (E1).
        force=True (rut an toan): LUON hoi, ke ca khi tat xem truoc va da yes trong phien.
        no_preview=True: viec khong co quy dao (nha khoa D520) -> hop yes thuong, khong mo XEM TRUOC."""
        if not self.preview_on or no_preview:
            if force or not self.session_ok:             # phong ho: chua qua before_start
                dlg = YesDialog(self.win, f'{title} · xác nhận ' + ('ghi PLC THẬT' if no_preview else 'chạy THẬT'), prompt[-1200:],
                                checks=list(checks or (self.task_lines if force else None) or [TICK_HOME]) + [TICK_ESTOP])
                self.task_lines = []
                if dlg.exec() != QtWidgets.QDialog.Accepted:
                    on_cancel()
                    return
                self.session_ok = self.session_ok or not force
            on_yes()
            return
        self.drop(None)
        self.pending = dict(owner=owner, title=title, pv_id=pv_id, prompt=prompt, on_yes=on_yes, on_cancel=on_cancel,
                            alive=alive, checks=list(checks or self.task_lines) or [TICK_HOME], t_open=time.time(), tab=None)
        self.task_lines = []
        self.win.paths.exclusive = 'preview'            # chi con quy dao dang cho duyet (an vet cu / Thay khoan mo phong)
        self.win.start_trail()
        pv = self.win.preview
        pv.gate.open(self.pending)
        tabs = getattr(self.win, 'tabs', None)
        if tabs is not None:
            self.pending['tab'] = tabs.currentWidget()
            tabs.setCurrentWidget(pv.page_widget)
        self.changed.emit()

    def resolve(self, yes):
        p, self.pending = self.pending, None
        self._close_ui()
        if p is None:
            return
        if p['tab'] is not None:                        # ve lai tab vua bam chay (nut dan diem / Buoc tiep / STOP o do)
            self.win.tabs.setCurrentWidget(p['tab'])
        if yes:
            p['on_yes']()
            ps = getattr(self.win, 'pulse', None)
            if ps is not None and getattr(ps, 'b_udp', None) is not None and ps.b_udp.isChecked():
                self.win.set_pose_source('real', 'đang chạy · UDP 5599', stream=True)
        else:
            p['on_cancel']()
        self.changed.emit()

    def drop(self, owner):
        """Tien trinh ket thuc / bi huy khi dang cho: dong khung (owner None = dong bat ky)."""
        if self.pending is not None and (owner is None or self.pending['owner'] is owner):
            self.pending = None
            self._close_ui()
            self.changed.emit()

    def _close_ui(self):
        self.win.paths.exclusive = None
        self.win.paths.apply()
        self.win.preview.gate.close()

    # ------------------------------------------------------------------ doc PLC 1 lan ----
    def read_plc(self):
        """Doc D325 + vi tri 1 lan (mo MC, doc, dong). Khong doc khi ket noi dang bi giu."""
        from gui import proc_console
        ps = self.win.pulse
        proc_console.release_udp(self.win)
        if ps.live:
            return 'Đang theo dõi PLC / nhận UDP: đèn GỐC cập nhật liên tục, không cần đọc.'
        if proc_console.any_busy():
            return 'Có tiến trình đang chạy (giữ kết nối MC).'
        sp_ = getattr(ps, 'spinp', None)
        if sp_ is not None and sp_.real_active():
            return 'Đang test spindle THẬT (giữ kết nối MC).'
        jp = getattr(ps, 'jogp', None)
        if jp is not None and jp._busy():
            return 'JOG đang chạy.'
        import sys
        from robot import qd75_verify as qv
        sys.path.insert(0, str(qv.PLC_DIR))
        import plc_job as pj
        from plc_comm import QPlc
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        try:
            with QPlc() as plc:
                st = pj.Link(plc.plc, ps.drive).status()
        except Exception as e:                                       # noqa: BLE001
            self.set_d325(None, f'không đọc được: {e}')
            return f'Không đọc được PLC thật: {e}'
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()
        self.set_d325(int(st['sys']), 'nút Đọc PLC')
        return f'D325 = {int(st["sys"])} ({pj.d.SYS.get(int(st["sys"]), "?")})'

    def reset_plc(self, parent=None):
        """Nut 'Reset lỗi…': doc loi chot, hoi yes, gui 1 lenh RESET robot (D320 = 4), doc lai. Khong chuyen dong truc, KHONG xac nhan goc.
        -> (ok, thong bao)."""
        from gui import proc_console
        parent, QM = parent or self.win, QtWidgets.QMessageBox
        title, ps = 'Reset lỗi PLC', self.win.pulse
        sp_, jp = getattr(ps, 'spinp', None), getattr(ps, 'jogp', None)
        why = ('Đang có tiến trình chạy: kết thúc hoặc DỪNG trước.' if proc_console.any_busy() else
               'Đang test spindle THẬT: bấm DỪNG ở VẬN HÀNH › JOG + Spindle trước.' if sp_ is not None and sp_.real_active() else
               'JOG đang chạy.' if jp is not None and jp._busy() else '')
        if why:
            QM.warning(parent, title, why)
            return False, why
        proc_console.release_udp(self.win)
        if ps.live:
            ps.b_live.setChecked(False)                              # PLC chi 1 ket noi MC
        import sys
        from robot import qd75_verify as qv
        sys.path.insert(0, str(qv.PLC_DIR))
        import plc_job as pj
        import robot_reset as rr
        from plc_comm import QPlc

        def talk(fn):
            QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
            try:
                with QPlc() as plc:
                    return fn(plc.plc), ''
            except Exception as e:                                   # noqa: BLE001
                self.set_d325(None, f'không đọc được: {e}')
                return None, f'Không nối / đọc được PLC thật: {e}'
            finally:
                QtWidgets.QApplication.restoreOverrideCursor()
        s, err = talk(rr.read_state)
        if err:
            QM.warning(parent, title, err)
            return False, err
        self.set_d325(s['d325'], 'Reset lỗi (đọc)')
        names = {120: 'E-stop', 121: 'cửa mở', 323: 'nút STOP cứng (phải nhả nút)', 126: 'lỗi trục QD75', 128: 'quá thời gian chạy',
                 **{121 + ax: f'alarm driver trục {ax} (J{j})' for ax, j in AXIS_JOINT.items()}}
        lat = [m for m, v in s['latch'].items() if v]
        if not lat and not s['m139']:
            msg = f'Không có lỗi chốt (M139 = 0, D325 = {s["d325"]}): không cần reset.'
            QM.information(parent, title, msg)
            return True, msg
        why = rr.check_before(s)
        if why:
            msg = 'Chưa reset được: ' + ('robot đang chạy quỹ đạo (D210 = 2).' if s['d210'] == 2 else
                                         f'M110 (E-stop OK) = {s["m110"]}, M111 (cửa đóng) = {s["m111"]}, cả hai phải = 1 trước.')
            QM.warning(parent, title, msg)
            return False, msg
        checks = ['Đã biết và xử lý nguyên nhân lỗi', 'Không ai chạm vào robot / spindle (servo spindle sẽ tự bật)']
        ax = [m - 121 for m in lat if 122 <= m <= 125]
        if ax:
            checks.insert(0, 'Đã nhìn màn hình driver ' + ', '.join(f'J{AXIS_JOINT[a]}' for a in ax) + ': không còn mã AL (còn thì ghi lại mã, bấm Hủy)')
        dlg = YesDialog(parent, 'RESET LỖI (PLC THẬT)',
                        'Lỗi đang chốt:\n' + '\n'.join(f'  M{m}: {names.get(m, "?")}' for m in lat) + f'\n\nD212..D215 = {s["axis_err"]}\n\n'
                        'Bấm yes để gửi 1 lệnh RESET. Các trục KHÔNG di chuyển, KHÔNG xác nhận gốc.', checks=checks, danger=True)
        if dlg.exec() != QtWidgets.QDialog.Accepted:
            return False, 'đã hủy (không bấm yes)'
        r, err = talk(lambda mc: rr.reset_robot(pj.Link(mc, ps.drive)))
        if err:
            QM.warning(parent, title, err)
            return False, err
        a = r['after']
        if a is not None:
            self.set_d325(a['d325'], 'sau Reset lỗi')
        if not r['ok']:
            left = [names.get(m, f'M{m}') for m, v in (a or s)['latch'].items() if v]
            msg = 'CHƯA xóa được lỗi. ' + ('Còn: ' + ', '.join(left) + '. Xử lý nguyên nhân rồi reset lại.' if r['sent'] and left else r['msg'])
            QM.warning(parent, title, msg)
            return False, msg
        msg = 'Đã xóa lỗi (M139 = 0). '
        if not a['y_servo_on'] or a['md26'] in (20, 21):
            msg += f'Servo spindle CHƯA bật (Y021 = {a["y_servo_on"]}, Md.26 = {a["md26"]}): đợi vài giây rồi Đọc PLC, vẫn vậy thì kiểm tra spindle. '
        msg += ('PLC SẴN SÀNG (D325 = 3).' if a['d325'] == 3 else f'D325 = {a["d325"]}: nhìn robot thật ở đúng gốc rồi bấm "Xác nhận gốc…".')
        QM.information(parent, title, msg)
        return True, msg


class GatePanel(QtWidgets.QGroupBox):
    """Khung "CHỜ CHẠY THẬT" o tab XEM TRUOC (an khi khong cho)."""

    def __init__(self, win, preview):
        super().__init__('CHỜ CHẠY THẬT · duyệt quỹ đạo rồi bấm yes')
        self.win, self.pv = win, preview
        self.setStyleSheet('QGroupBox { border: 2px solid #b00020; border-radius: 4px; margin-top: 10px; font-weight: bold; '
                           'color: #b00020 } QGroupBox::title { subcontrol-origin: margin; left: 8px }')
        v = QtWidgets.QVBoxLayout(self)
        self.lbl_task = QtWidgets.QLabel()
        self.lbl_task.setWordWrap(True)
        self.lbl_task.setStyleSheet('color: #222; font-weight: normal')
        v.addWidget(self.lbl_task)
        self.box_checks = QtWidgets.QVBoxLayout()
        v.addLayout(self.box_checks)
        self.lbl_why = QtWidgets.QLabel()
        self.lbl_why.setWordWrap(True)
        self.lbl_why.setStyleSheet('color: #b45309; font-weight: normal')
        v.addWidget(self.lbl_why)
        row = QtWidgets.QHBoxLayout()
        self.b_yes = QtWidgets.QPushButton('yes')
        self.b_yes.setStyleSheet('QPushButton:enabled { background: #b00020; color: white; font-weight: bold; padding: 5px 22px }')
        self.b_no = QtWidgets.QPushButton('Hủy (không chạy)')
        self.b_yes.clicked.connect(lambda: self.win.gate.resolve(True))
        self.b_no.clicked.connect(lambda: self.win.gate.resolve(False))
        row.addWidget(self.b_yes)
        row.addWidget(self.b_no)
        row.addStretch(1)
        v.addLayout(row)
        self.cbs = []
        self.p = None
        self.seen = 0.0
        self.t_last = None
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._upd)
        self.setVisible(False)

    def open(self, p):
        self.p = p
        for cb in self.cbs:
            cb.setParent(None)
        self.cbs = []
        for t in list(p['checks']) + [TICK_ESTOP]:
            cb = QtWidgets.QCheckBox(t)
            cb.setStyleSheet('color: #222; font-weight: normal')
            cb.toggled.connect(self._upd)
            self.box_checks.addWidget(cb)
            self.cbs.append(cb)
        self.seen, self.t_last = 0.0, None
        self.setVisible(True)
        self.timer.start(200)
        self._upd()

    def close(self):
        self.p = None
        self.timer.stop()
        self.setVisible(False)

    def _upd(self, *_):
        p = self.p
        if p is None:
            return
        meta = self.pv.data['meta'] if self.pv.data is not None else {}
        id_ok = p['pv_id'] is not None and meta.get('id') == p['pv_id']
        if not id_ok:
            self.pv._poll()                                 # chua nap quy dao dang cho: doc file ngay (khong cho chu ky 500 ms)
            meta = self.pv.data['meta'] if self.pv.data is not None else {}
            id_ok = p['pv_id'] is not None and meta.get('id') == p['pv_id']
        now = time.monotonic()
        tabs = getattr(self.win, 'tabs', None)
        on_tab = tabs is None or tabs.currentWidget() is self.pv.page_widget
        if id_ok and on_tab and self.t_last is not None:
            self.seen += now - self.t_last
        self.t_last = now
        why = []
        if not p['alive']():
            why.append('tiến trình đã dừng')
        if p['pv_id'] is None:
            why.append('tiến trình không ghi được quỹ đạo xem trước: Hủy, hoặc tắt "Xem trước khi chạy thật" rồi chạy lại')
        elif not id_ok:
            why.append(f'đang chờ quỹ đạo id {p["pv_id"]} (đang hiện id {meta.get("id", "–")})')
        skipped = meta.get('skipped') or []
        if id_ok and skipped:
            why.append(f'kế hoạch có {len(skipped)} điểm bị bỏ qua: không chạy kế hoạch thiếu điểm')
        if id_ok and self.seen < PREVIEW_MIN_S:
            why.append(f'xem quỹ đạo thêm {PREVIEW_MIN_S - self.seen:.0f} s' + ('' if on_tab else ' (ở tab này)'))
        if not all(c.isChecked() for c in self.cbs):
            why.append('tick đủ các ô')
        T = meta.get('T')
        self.lbl_task.setText(f'<b>{p["title"]}</b> · id {p["pv_id"] or "?"}'
                              + (f' · {meta.get("n_moves", "?")} chuyển động · ~{T:.0f} s ({"kế hoạch" if meta.get("plan_time") else "PLC giả lập"})' if id_ok and T else '')
                              + (f' · override {meta.get("override"):g}' if id_ok and meta.get('override') is not None else ''))
        self.lbl_why.setText('Chưa mở yes: ' + '; '.join(why) + '.' if why else 'Sẵn sàng: bấm yes để robot THẬT chạy.')
        self.b_yes.setEnabled(not why)


class RealBar(QtWidgets.QFrame):
    """Dai dau tab CALIBRATION / VAN HANH: xem truoc tuy chon, override chung, doc PLC, xac nhan goc."""

    def __init__(self, win):
        super().__init__()
        self.win, self.g = win, win.gate
        self.setObjectName('realBar')
        self.setStyleSheet('QFrame#realBar { background: #fff4f4; border-bottom: 1px solid #e7b4b4 }')
        v = QtWidgets.QVBoxLayout(self)                             # 2 hang: khong ep be rong khung phai
        v.setContentsMargins(6, 2, 6, 2)
        v.setSpacing(2)
        h, h2 = QtWidgets.QHBoxLayout(), QtWidgets.QHBoxLayout()
        v.addLayout(h)
        v.addLayout(h2)
        self.cb_prev = QtWidgets.QCheckBox('Xem trước khi chạy thật')
        self.cb_prev.setToolTip(f'Bật: quỹ đạo hiện ở tab XEM TRƯỚC, nút yes mở sau ≥ {PREVIEW_MIN_S:g} s + tick đủ ô.\n'
                                'Tắt: robot chạy ngay khi kế hoạch lập xong (lần đầu mỗi phiên vẫn hỏi tick + yes).')
        self.cb_prev.toggled.connect(self.g.set_preview)
        h.addWidget(self.cb_prev)
        h.addWidget(QtWidgets.QLabel('Override:'))
        self.sp_ov = QtWidgets.QDoubleSpinBox()
        self.sp_ov.setRange(OVR_MIN, self.g.ov_max)
        self.sp_ov.setDecimals(2)
        self.sp_ov.setSingleStep(0.05)
        self.sp_ov.setToolTip(f'Override chung cho Calibration / Thay khoan / Khoan (tối đa {self.g.ov_max:g}: '
                              'min(giới hạn GUI, override_max của bậc an toàn)). CLI vẫn tự kiểm override_max.')
        self.sp_ov.valueChanged.connect(self.g.set_override)
        h.addWidget(self.sp_ov)
        h.addWidget(QtWidgets.QLabel('Mũi đang gắn:'))
        self.cb_held = QtWidgets.QComboBox()
        self.cb_held.addItem('? chưa rõ', None)
        self.cb_held.addItem('Trống', 0)
        for k in range(1, N_SLOT + 1):
            self.cb_held.addItem(f'G{k}', k)
        self.cb_held.setToolTip('Mũi đang gắn trên spindle THẬT, dùng chung cho Calibration / Thay khoan / Khoan (sai mũi = sai độ cao khoan).\n'
                                'Tự cập nhật khi chạy thật xong; chạy lỗi / dừng giữa chừng -> "chưa rõ": nhìn spindle rồi chọn lại.')
        self.cb_held.activated.connect(lambda i: self.g.set_held(self.cb_held.itemData(i), 'người vận hành chọn'))
        h.addWidget(self.cb_held)
        h.addStretch(1)
        self.b_read = QtWidgets.QPushButton('Đọc PLC')
        self.b_read.setToolTip('Mở kết nối MC, đọc D325 + vị trí 1 lần rồi đóng (không ghi gì).')
        self.b_read.clicked.connect(self._read)
        self.b_home = QtWidgets.QPushButton('Xác nhận gốc…')
        self.b_home.clicked.connect(self._home)
        self.b_retract = QtWidgets.QPushButton('Rút an toàn…')
        self.b_retract.setToolTip('Robot thật dừng giữa chừng: rút thẳng ra rồi về HOME, mỗi bước hỏi yes.')
        self.b_retract.clicked.connect(self._retract)
        self.b_reset = QtWidgets.QPushButton('Reset lỗi…')
        self.b_reset.setToolTip('Đọc lỗi đang chốt (E-stop, cửa, alarm driver…), hỏi yes rồi gửi RESET để xóa.\n'
                                'Trục không di chuyển, không xác nhận gốc. Nguyên nhân còn thì lỗi chốt lại ngay.')
        self.b_reset.clicked.connect(self._reset)
        for b in (self.b_read, self.b_reset, self.b_home, self.b_retract):
            h2.addWidget(b)
        self.cb_btn = QtWidgets.QCheckBox('Nghe nút RESET (robot tự về HOME)')
        self.cb_btn.setToolTip('Nút RESET cứng (giữ 2 giây): PLC xóa lỗi, robot THẬT TỰ rút thẳng lên rồi về HOME, KHÔNG hỏi yes.\n'
                               'Vẫn từ chối khi còn lỗi, chưa xác nhận gốc, đang trong cụm gá (D520 = 1) hoặc đường đi va chạm theo mô hình.\n'
                               'Lệnh chạy thật bị dừng / lỗi thì GUI tự bật ô này, về HOME xong tự tắt.\n'
                               'Bật ô này thì GUI tự nối PLC (chỉ đọc) khi rảnh. Bỏ tích = robot 3D trở lại mô phỏng. Nút START và STOP do PLC tự xử lý, không cần ô này.')
        self.cb_btn.toggled.connect(lambda on: win.btn_watch.user_toggled(on))
        self.lbl_btn = QtWidgets.QLabel('')
        self.lbl_btn.setWordWrap(True)
        win.btn_watch.changed.connect(self._btn_state)
        h3 = QtWidgets.QHBoxLayout()
        h3.addWidget(self.cb_btn)
        h3.addWidget(self.lbl_btn, 1)
        v.addLayout(h3)
        self.g.changed.connect(self.refresh)
        self.refresh()

    def refresh(self):
        g = self.g
        self.cb_prev.blockSignals(True)
        self.cb_prev.setChecked(g.preview_on)
        self.cb_prev.blockSignals(False)
        self.sp_ov.blockSignals(True)
        self.sp_ov.setValue(g.override)
        self.sp_ov.blockSignals(False)
        self.cb_held.setCurrentIndex(0 if g.held is None else g.held + 1)
        self.cb_held.setStyleSheet('QComboBox { color: #b00020; font-weight: bold }' if g.held is None else '')
        self.cb_held.setEnabled(g.pending is None and getattr(g.win, '_real_n', 0) == 0)
        v = g.d325_known()
        self.b_reset.setEnabled(g.pending is None and getattr(g.win, '_real_n', 0) == 0)
        self.b_reset.setStyleSheet('QPushButton:enabled { background: #d50000; color: white; font-weight: bold }' if v == 9 else '')
        can = v in (None, 1)
        self.b_home.setEnabled(can and g.pending is None)
        self.b_home.setToolTip('Robot đang ở gốc thật → đọc PLC, hỏi yes, gửi RESET + CONFIRM (robot không chuyển động). '
                               'Cần sau mỗi lần bật điện PLC / mất an toàn.' if can else
                               {3: 'PLC đã SẴN SÀNG (D325 = 3): không cần xác nhận.',
                                0: 'PLC KHÔNG AN TOÀN (D325 = 0): xử lý an toàn trước.',
                                4: 'PLC đang chạy (D325 = 4).',
                                9: 'PLC LỖI (D325 = 9): bấm "Reset lỗi…" trước.'}.get(v, f'D325 = {v}'))

    def _btn_state(self, text, ok):
        for w, val in ((self.cb_btn, self.win.btn_watch.on),):          # 2 dai (CALIBRATION, VAN HANH) cung mot trang thai
            w.blockSignals(True)
            w.setChecked(val)
            w.blockSignals(False)
        self.lbl_btn.setText(text)
        self.lbl_btn.setStyleSheet('color: #2e7d32' if ok else 'color: #b45309')

    def _retract(self):
        self.win.open_retract()

    def _read(self):
        msg = self.g.read_plc()
        self.win.status.showMessage(msg, 8000)

    def _reset(self):
        ok, msg = self.g.reset_plc(self.win)
        self.win.status.showMessage(('Reset lỗi: ' if ok else 'Chưa reset: ') + msg, 10000)

    def _home(self):
        jp = getattr(self.win.pulse, 'jogp', None)
        if jp is None:
            return
        ok, msg = jp.confirm_home_real(self.win)
        self.win.status.showMessage(('Xác nhận gốc: ' if ok else 'Chưa xác nhận gốc: ') + msg, 10000)
