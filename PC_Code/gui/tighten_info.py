"""Hai dong hien thi siet ren o Thay khoan / Khoan: (1) cach siet dang dat trong config.yaml, (2) ket qua lan siet THAT vua xong.
Chi doc va hien thi: khong noi PLC, khong doi cach robot chay. So lay tu dong '[siet ren G..]' cua plc_link/spindle_link.tighten."""
import re
import time

from qtpy import QtCore, QtWidgets

RE_KQ = re.compile(r'\[siet ren G(\d)\] (-?[\d.]+) vong that, dinh torque (-?[\d.]+) % \(gioi han ([\d.]+) %\); ket qua PLC: (.*)')
RE_LOI = re.compile(r'siet ren G(\d): (cham torque SOM|het [\d.]+ vong ma CHUA CHAT|[^(,]*)')
RE_BUOC = re.compile(r'^\[\d+/\d+\] (.*)')
RE_SIET = re.compile(r'G(\d)\S* siet ren toi')


def _n(v, d=1):
    return f'{float(v):.{d}f}'.rstrip('0').rstrip('.').replace('.', ',') if d else f'{float(v):.0f}'


def setting_text(y, loads, unloads=()):
    """y = config.yaml tool_change; loads / unloads = cac lo (1..4) se nap / tra."""
    t = []
    if loads:
        if y.by_torque:
            t.append(f'Siết: theo torque {_n(y.tighten_torque_pct)} %, cho phép '
                     + '; '.join('{}–{} vòng (G{})'.format(*(_n(x) for x in y.tighten_window(g - 1)), g) for g in loads))
        else:
            t.append('Siết: theo số vòng, ' + '; '.join(f'{_n(y.load_turns[g - 1])} vòng (G{g})' for g in loads))
    if unloads:
        t.append('Nhả: theo số vòng đã siết' + (' (' + ', '.join(f'G{g}' for g in unloads) + ')'))
    return ' · '.join(t)


class TightenInfo(QtWidgets.QWidget):
    def __init__(self, con, holes, sim=False):
        """con = ProcConsole; holes() -> (cac lo se nap, cac lo se tra)."""
        super().__init__()
        self.con, self.holes, self.sim = con, holes, sim
        self.last, self.after = None, False                       # (lo, ok) lan siet cuoi; after = chua sang buoc ke
        v = QtWidgets.QVBoxLayout(self)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(2)
        self.lbl_set, self.lbl_res = QtWidgets.QLabel(), QtWidgets.QLabel()
        for x in (self.lbl_set, self.lbl_res):
            x.setWordWrap(True)
            v.addWidget(x)
        self.lbl_set.setStyleSheet('font-weight: bold; color: #1f4e8c')
        self.lbl_set.setToolTip('Ngưỡng ĐANG ĐẶT (config.yaml), đổi ở CALIBRATION > Thử nạp/nhả. Tự cập nhật.')
        self.lbl_res.setToolTip('Số đo của lần siết THẬT gần nhất từ cửa sổ này. "Đạt" = PLC chạm torque trong khoảng vòng cho phép.')
        self._res('Siết vừa xong: mô phỏng không đo torque.' if sim else 'Siết vừa xong: chưa có.', '#666')
        con.line.connect(self.on_line)
        con.finished.connect(self.on_finished)
        self.t = QtCore.QTimer(self)
        self.t.setInterval(1000)
        self.t.timeout.connect(self.refresh)
        self.refresh()

    def showEvent(self, e):
        self.refresh()
        self.t.start()
        super().showEvent(e)

    def hideEvent(self, e):
        self.t.stop()
        super().hideEvent(e)

    def _res(self, s, color):
        self.lbl_res.setText(s)
        self.lbl_res.setStyleSheet(f'font-weight: bold; color: {color}')

    def refresh(self, *_):
        try:
            from robot import yaml_cfg
            s = setting_text(yaml_cfg.load().tool_change, *self.holes())
        except Exception as e:                                    # noqa: BLE001  (config.yaml sai: bao, khong lam do GUI)
            s = f'Siết: không đọc được config.yaml ({e})'
        if s != self.lbl_set.text():
            self.lbl_set.setText(s)

    def on_line(self, ln):
        if self.sim or not self.con.real:
            return
        b = RE_BUOC.match(ln)
        if b:
            self.after = False
            m = RE_SIET.search(b.group(1))
            if m:
                self.last, self.after = (m.group(1), None), True
                self._res(f'G{m.group(1)}: đang siết…', '#ef6c00')
            return
        m = RE_KQ.search(ln)
        if m:
            from robot import yaml_cfg
            g, turns, peak, _, kq = m.groups()
            lo = yaml_cfg.load().tool_change.tighten_window(int(g) - 1)[0]
            ok = kq.startswith('da cham') and float(turns) >= lo
            why = 'đạt' if ok else ('KHÔNG ĐẠT: chạm sớm' if kq.startswith('da cham') else
                                    'KHÔNG ĐẠT: hết vòng mà chưa chặt' if kq.startswith('het so vong') else 'KHÔNG ĐẠT: xem Log')
            self.last, self.after = (g, ok), True
            self._res(f'G{g}: {_n(turns, 2)} vòng, đỉnh {_n(peak)} %, {why} ({time.strftime("%H:%M:%S")})', '#2e7d32' if ok else '#b00020')
            return
        m = RE_LOI.search(ln)
        if m and not (self.last and self.last[1] is False):       # da co so do + ly do thi giu
            self.last = (m.group(1), False)
            self._res(f'G{m.group(1)}: KHÔNG ĐẠT, xem Log ({time.strftime("%H:%M:%S")})', '#b00020')

    def on_finished(self, code):
        """Dung ngay trong buoc siet (chua sang buoc ke) = khong duoc coi la dat."""
        if code != 0 and self.after and self.last and self.last[1] is not False:
            self.last = (self.last[0], False)
            t = '' if 'đang siết' in self.lbl_res.text() else ' · ' + self.lbl_res.text().split(': ', 1)[1].replace(', đạt', '')
            self._res(f'G{self.last[0]}: KHÔNG ĐẠT, dừng khi đang siết, xem Log{t}', '#b00020')
        self.after = False
