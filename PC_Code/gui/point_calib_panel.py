"""Ham dung chung cho CALIBRATION > Thu nap / nha (gui/calib_panel.py): bang W1..W4 va ghi ket qua vao config.yaml.
Tab "Chinh diem W1-W4" da bo 2026-12-28 (yeu cau nguoi van hanh); lenh `calib diem` (calibration/diem.py) van con."""
import importlib.util
import json
from pathlib import Path

from qtpy import QtCore, QtGui, QtWidgets

from gui.proc_console import any_busy

ROOT = Path(__file__).resolve().parents[1]
KEYS = ('W1', 'W2', 'W3', 'W4')
TAG = 'DIEM: '


def _ap_dung():
    sp = importlib.util.spec_from_file_location('calib_ap_dung', ROOT / 'calibration' / 'ap_dung.py')
    m = importlib.util.module_from_spec(sp)
    sp.loader.exec_module(m)
    return m


def plan_points(k, mouth_z):
    """4 diem KE HOACH cua lo k (0..2) theo config.yaml, mieng lo o mouth_z: cung cong thuc calibration/core.py + diem.py."""
    from robot import tool_cycle as tcy, yaml_cfg
    y, t = yaml_cfg.load().tool_change, float(mouth_z)
    x0, y0 = (float(c) for c in tcy.hole_points(k, None, y)['mouth'][:2])
    return {w: (x0, y0, c) for w, c in zip(KEYS, (t + tcy.standby_height(k, y), t + y.approach_mm, t - y.press_mm, t + y.lift_mm))}


def points_table(first, desc):
    """Bang W1..W4: cot dau tuy tab, roi X Y Z, lech so voi ke hoach, cao so voi mieng, mo ta."""
    tb = QtWidgets.QTableWidget(4, 9)
    tb.setHorizontalHeaderLabels([first, 'X', 'Y', 'Z', 'ΔX', 'ΔY', 'ΔZ', 'Z−miệng', desc])
    tb.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
    tb.setSelectionMode(QtWidgets.QAbstractItemView.NoSelection)
    tb.verticalHeader().setVisible(False)
    tb.horizontalHeader().setStretchLastSection(True)
    for r in range(4):
        tb.setRowHeight(r, 36)
    tb.setFixedHeight(4 * 36 + 34)
    return tb


def fill_points(tb, pts, base, at, mouth_z, desc):
    for r, k in enumerate(KEYS):
        p, b = pts.get(k), base.get(k)
        d = [a - c for a, c in zip(p, b)] if p and b else [0, 0, 0]
        cells = [f'{c:.2f}' for c in p] + [f'{c:+.2f}' if abs(c) > 0.011 else '0' for c in d] + [f'{p[2] - mouth_z:+.1f}'] if p else ['-'] * 7
        for c, t in enumerate(cells + [desc[k]], 1):
            it = QtWidgets.QTableWidgetItem(t)
            if c < 8:
                it.setTextAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
            if k == at:
                it.setBackground(QtGui.QColor('#c8e6c9'))
            if 4 <= c <= 6 and t != '0' and p:
                it.setForeground(QtGui.QColor('#b00020'))
            tb.setItem(r, c, it)
    tb.resizeColumnsToContents()


def apply_result(win, path):
    """Hoi roi ghi `apply` cua 1 file ket qua THAT vao config.yaml. -> True neu da ghi."""
    box, title = QtWidgets.QMessageBox, 'Áp dụng vào config.yaml'
    if any_busy():
        box.warning(win, title, 'Đang có tiến trình chạy: kết thúc phiên trước.')
        return False
    try:
        d = json.loads(Path(path).read_text(encoding='utf-8'))
        if not d.get('real') or not d.get('apply'):
            box.warning(win, title, 'Chỉ áp dụng được kết quả chạy THẬT, đã lưu ít nhất W2 hoặc W3 (file nạp/nhả ghi trước 26/12/2026 không có số để áp dụng).')
            return False
        ap = _ap_dung()
        ch = ap.changes(d['apply'])
        if not ch:
            box.information(win, title, 'Không có gì thay đổi so với config.yaml.')
            return False
        f = lambda v: '[' + ', '.join(f'{x:g}' for x in v) + ']' if isinstance(v, list) else 'null' if v is None else f'{v:g}'
        shared = [n for n, _, _ in ch if not n.startswith('hole_offset')]
        txt = '\n'.join(f'{n}:  {f(a)}  →  {f(b)}' for n, a, b in ch)
        miss = [w for w in KEYS if w not in d.get('visited', KEYS)]
        if shared:
            txt += f'\n\n⚠ {", ".join(shared)} dùng CHUNG cho cả 3 lỗ G1..G3, không riêng G{d["slot"]}.'
        if miss:
            txt += f'\n⚠ Phiên này chưa đi tới: {", ".join(miss)}.'
        if box.question(win, title, f'Kết quả G{d["slot"]} ({d.get("time", "")}):\n\n{txt}\n\nGhi vào config.yaml? (bản cũ được sao lưu ở _backup/config_yaml)') != box.Yes:
            return False
        ap.write(d['apply'])
    except Exception as e:                                       # noqa: BLE001
        box.warning(win, title, f'Không áp dụng được: {e}')
        return False
    for nm in ('toolp', 'toolp_sim'):
        p = getattr(win, nm, None)
        if p is not None:
            p.refresh_points()
    return True
