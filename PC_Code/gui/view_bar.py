"""Khung 3D: dai trang thai (nguon goc, ket noi MC, bac an toan, spindle, cho den GOC D325) + thanh cong cu hien thi
+ duong di mui khoan to mau theo giai doan (dang ky chung, 1 nut an / hien, chu thich o goc khung 3D).

- StatusStrip: set_source() / tick() thay set_badge cu. Nguon THAT dang phat (stream) qua 1 s khong co du lieu ->
  bao "mat tin hieu". Den GOC (D325) de san, an cho toi GD2.
- PathRegistry: moi actor ve duong di (vet, XEM TRUOC, Thay khoan...) dang ky vao day; win.show_paths tat = an het.
  Chu thich (vtkLegendBoxActor, khung 3D) chi liet ke giai doan dang co tren man hinh.
- phase_mesh(): polyline 1 actor, mau theo tung doan (cell rgb). Giai doan: robot/path_phase.py.
"""
import os
import time
import unicodedata

import numpy as np
import pyvista as pv
from qtpy import QtCore, QtWidgets

from robot.path_phase import PHASES

# giai doan -> (nhan chu thich, mau). 'plan' = quy dao chua phan giai doan; 'trace' = vet mui khoan da di qua.
PHASE_STYLE = {
    'ptp': ('Di chuyển PTP', '#2563eb'),
    'approach': ('Tiếp cận thẳng', '#f97316'),
    'feed': ('Tiến khoan', '#dc2626'),
    'retract': ('Rút lên', '#9333ea'),
    'tool': ('Thay khoan', '#16a34a'),
    'home': ('Về home', '#6b7280'),
    'line': ('Đi thẳng', '#0891b2'),
    'dwell': ('Dừng / chờ', '#eab308'),
    'plan': ('Quỹ đạo xem trước', '#6366f1'),
    'trace': ('Vết mũi khoan', '#1f2937'),
}
LEGEND_ORDER = (*PHASES, 'plan', 'trace')
PLAN_OPACITY = 0.6                       # quy dao ke hoach ve nhat hon vet that
VTK_FONT_FILE = 4                        # vtkTextProperty: font family = file TTF (phong VTK mac dinh thieu dau tieng Viet)
_FONTS = ('C:/Windows/Fonts/arial.ttf', 'C:/Windows/Fonts/segoeui.ttf', 'C:/Windows/Fonts/tahoma.ttf')
FONT_FILE = next((f for f in _FONTS if os.path.isfile(f)), None)


def _ascii(s):
    """Bo dau (khi khong co phong TTF): 'Tien khoan'."""
    s = s.replace('đ', 'd').replace('Đ', 'D')
    return ''.join(c for c in unicodedata.normalize('NFD', s) if not unicodedata.combining(c))


def _rgb(c):
    return (np.array(pv.Color(c).float_rgb) * 255).astype(np.uint8)


def phase_mesh(points, phases):
    """points (N, 3), phases (N,) khoa giai doan -> PolyData duong gap khuc, cell_data['rgb'] theo giai doan cua diem
    cuoi moi doan. None neu < 2 diem."""
    pts = np.asarray(points, float)
    if len(pts) < 2:
        return None
    m = pv.lines_from_points(pts)
    ph = list(phases)[1:len(pts)]
    m.cell_data['rgb'] = np.array([_rgb(PHASE_STYLE.get(p, PHASE_STYLE['line'])[1]) for p in ph], np.uint8)
    return m


def dwell_points(points, phases):
    """Cac diem dung / cho (khong trung nhau) -> PolyData diem, None neu khong co."""
    pts = np.asarray(points, float)
    sel = [i for i, p in enumerate(phases) if p == 'dwell' and i < len(pts)]
    if not sel:
        return None
    u = np.unique(np.round(pts[sel], 2), axis=0)
    return pv.PolyData(u)


class PathRegistry:
    """Danh sach actor duong di: {ten: (actors, giai doan, ham hien thi rieng)}. win.show_paths quyet dinh chung."""

    def __init__(self, win):
        self.win = win
        self.entries = {}
        self.legend_on = False
        self.exclusive = None                  # ten entry duy nhat duoc hien (vd 'preview' khi dang cho duyet chay THAT)

    def register(self, name, actors, phases, visible=None):
        self.entries[name] = (list(actors), set(phases), visible)
        self.apply()

    def unregister(self, name):
        if self.entries.pop(name, None) is not None:
            self.apply()

    def _shown(self, vis):
        return self.win.show_paths and (vis is None or bool(vis()))

    def apply(self, render=True):
        present = set()
        for name, (actors, phases, vis) in self.entries.items():
            on = self._shown(vis) and (self.exclusive is None or name == self.exclusive)
            for a in actors:
                a.SetVisibility(on)
            if on and actors:                                  # chu thich chi liet ke duong dang thuc su ve
                present |= phases
        self._legend([k for k in LEGEND_ORDER if k in present])
        if render:
            self.win.plotter.render()

    def _legend(self, keys):
        pl = self.win.plotter
        pl.subplot(0)
        if self.legend_on:
            try:
                pl.remove_legend(render=False)
            except Exception:                                  # noqa: BLE001
                pass
            self.legend_on = False
        if not keys:
            return
        name = (lambda t: t) if FONT_FILE else _ascii
        labels = [[name(PHASE_STYLE[k][0]), PHASE_STYLE[k][1]] for k in keys]
        leg = pl.add_legend(labels, bcolor='white', border=True, loc='lower left', face='rectangle',
                            size=(0.13, min(0.028 * len(keys), 0.28)), background_opacity=0.85)
        if FONT_FILE:
            tp = leg.GetEntryTextProperty()
            tp.SetFontFamily(VTK_FONT_FILE)
            tp.SetFontFile(FONT_FILE)
        self.legend_on = True


SOURCES = {  # kind -> (nhan, mau, khoa thanh truot + keo chuot)
    'sim': ('MÔ PHỎNG', '#2f6fd1', False),
    'preview': ('XEM TRƯỚC · phát lại', '#7c3aed', False),
    'real': ('THẬT', '#c62828', True),
}


class StatusStrip(QtWidgets.QFrame):
    """Dai trang thai tren khung 3D: nguon goc + gio cap nhat, ket noi MC, bac an toan, spindle, den GOC (D325)."""

    def __init__(self, tier_text=''):
        super().__init__()
        self.setObjectName('statusStrip')
        self.setStyleSheet('QFrame#statusStrip { background: #eef2f8; border-bottom: 1px solid #c3cddd; }'
                           'QLabel { font-size: 11px; padding: 1px 6px; }')
        h = QtWidgets.QHBoxLayout(self)
        h.setContentsMargins(4, 2, 4, 2)
        h.setSpacing(4)
        self.src = QtWidgets.QLabel()
        self.age = QtWidgets.QLabel()
        self.conn = QtWidgets.QLabel()
        self.home = QtWidgets.QLabel()                         # den GOC (D325): hien o CALIBRATION / VAN HANH / khi nguon THAT
        self.home.setVisible(False)
        self.b_stop = QtWidgets.QPushButton('■ DỪNG (Esc)')     # E2: luon hien khi dang chay THAT
        self.b_stop.setStyleSheet('QPushButton { background: #c62828; color: white; font-weight: bold; padding: 2px 14px; '
                                  'border-radius: 3px } QPushButton:hover { background: #8e0000 }')
        self.b_stop.setToolTip('Dừng phần mềm: gửi THOÁT / STOP cho tiến trình đang chạy thật (như phím Esc). '
                               'Không thay nút dừng khẩn thật.')
        self.b_stop.setVisible(False)
        self.tier = QtWidgets.QLabel(tier_text)
        self.tier.setToolTip('Bậc an toàn + override tối đa khi chạy PLC thật (config.ini [safety_tier]).')
        self.spin = QtWidgets.QLabel()
        self.bit = QtWidgets.QLabel()                          # E6: mui dang gan tren spindle THAT (RealGate.held)
        self.bit.setToolTip('Mũi đang gắn trên spindle THẬT (chọn ở đầu tab CALIBRATION / VẬN HÀNH).')
        for w in (self.src, self.age, self.conn, self.home, self.b_stop):
            h.addWidget(w)
        h.addStretch(1)
        h.addWidget(self.bit)
        h.addWidget(self.spin)
        h.addWidget(self.tier)
        self.kind, self.detail, self.stream = None, '', False
        self.t_set = self.t_rx = None
        self.set_conn(None)
        self.set_spindle(None)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._age)
        self.timer.start(250)

    def set_source(self, kind, detail='', stream=False):
        self.kind, self.detail, self.stream = kind, detail, bool(stream)
        self.t_set, self.t_rx = time.time(), None
        name, color, _ = SOURCES[kind]
        self.src.setText(f'<b>{name}{" · " + detail if detail else ""}</b>')
        self.src.setStyleSheet(f'background: {color}; color: white; border-radius: 3px; font-size: 11px; padding: 1px 6px')
        self.src.setToolTip({'sim': 'Robot trên màn hình là mô phỏng (không nối PLC).',
                             'preview': 'Đang phát lại quỹ đạo của tab XEM TRƯỚC (không nối PLC).',
                             'real': 'Robot trên màn hình theo vị trí THẬT đọc từ PLC. Thanh trượt và kéo chuột bị khóa.'}[kind])
        self._age()

    def tick(self):
        """Goi moi lan nhan duoc vi tri that (doc PLC / goi UDP thanh cong)."""
        self.t_rx = time.time()

    def _age(self):
        now = time.time()
        if self.kind == 'real' and self.stream:
            if self.t_rx is None:
                txt, st = 'chờ dữ liệu...', 'color: #b26a00'
            elif now - self.t_rx > 1.0:
                blink = int(now * 2) % 2 == 0
                txt = f'MẤT TÍN HIỆU ({now - self.t_rx:.0f} s)'
                st = f'color: white; background: {"#b00020" if blink else "#7a0016"}; border-radius: 3px; font-weight: bold'
            else:
                txt, st = f'cập nhật {time.strftime("%H:%M:%S", time.localtime(self.t_rx))}', 'color: #2a7a2a'
        elif self.t_set is not None:
            txt, st = f'từ {time.strftime("%H:%M:%S", time.localtime(self.t_set))}', 'color: #555'
        else:
            txt, st = '', ''
        self.age.setText(txt)
        self.age.setStyleSheet(st + '; font-size: 11px; padding: 1px 6px')

    def set_conn(self, holder):
        """holder: None = khong giu ket noi MC; chuoi = ai dang giu (Theo dõi PLC / JOG / Spindle / UDP ...)."""
        if holder:
            self.conn.setText(f'MC: {holder}')
            self.conn.setStyleSheet('color: #b00020; font-weight: bold; font-size: 11px; padding: 1px 6px')
        else:
            self.conn.setText('MC: không nối')
            self.conn.setStyleSheet('color: #555; font-size: 11px; padding: 1px 6px')
        self.conn.setToolTip('Kết nối MC tới PLC thật (PLC chỉ nhận 1 kết nối).')

    def set_bit(self, text, known):
        self.bit.setText(f'Mũi thật: {text}')
        self.bit.setStyleSheet('font-size: 11px; padding: 1px 6px; ' + ('color: #333' if known else 'color: #b00020; font-weight: bold'))

    def set_spindle(self, text):
        self.spin.setText(f'Spindle: {text}' if text else 'Spindle: –')
        self.spin.setStyleSheet('color: #444; font-size: 11px; padding: 1px 6px')

    def set_home(self, v, t=None, src=''):
        """Den GOC theo D325 doc duoc gan nhat (None = chua doc / khong doc duoc). Khong tu doc PLC."""
        txt, bg = HOME_LAMP.get(v, (f'D325 = {v}', '#6b7280')) if v is not None else HOME_LAMP[None]
        self.home.setText(f'<b>{txt}</b>')
        self.home.setStyleSheet(f'background: {bg}; color: white; border-radius: 3px; font-size: 11px; padding: 1px 6px')
        when = time.strftime('%H:%M:%S', time.localtime(t)) if t else '–'
        self.home.setToolTip(f'D325 (trạng thái PLC) = {v if v is not None else "?"} · đọc lúc {when}'
                             f'{" · " + src if src else ""}.\nGUI không tự đọc PLC: số mới khi theo dõi PLC, khi chạy '
                             '(gói UDP), khi bấm "Đọc PLC" hoặc "Xác nhận gốc".')


HOME_LAMP = {  # D325 -> (chu, mau)
    None: ('GỐC: chưa đọc PLC', '#6b7280'),
    0: ('PLC KHÔNG AN TOÀN', '#b00020'),
    1: ('GỐC: CHƯA xác nhận', '#c2410c'),
    3: ('GỐC: đã xác nhận', '#15803d'),
    4: ('PLC ĐANG CHẠY', '#1d4ed8'),
    9: ('PLC LỖI (chốt)', '#b00020'),
}


def build_toolbar(win, theme_names, theme_index, mouse_modes, view_vis):
    """Thanh cong cu hien thi tren khung 3D (thay tab MO PHONG > Hien thi). Tao cac thuoc tinh cu tren win:
    cb_paths, cb_eef, cb_frames, cb_ikviz, cb_views, mouse_box, theme_box (QAction / QComboBox, cung API isChecked)."""
    bar = QtWidgets.QFrame()
    bar.setObjectName('viewBar')
    bar.setStyleSheet('QFrame#viewBar { background: #f6f8fb; border-bottom: 1px solid #d5dbe6; }'
                      'QToolButton { padding: 1px 6px; font-size: 11px; } QLabel { font-size: 11px; color: #44546a; }'
                      'QComboBox { font-size: 11px; }')
    h = QtWidgets.QHBoxLayout(bar)
    h.setContentsMargins(4, 1, 4, 1)
    h.setSpacing(3)

    def tbtn(text, tip, slot, checkable=False, checked=False):
        b = QtWidgets.QToolButton()
        b.setText(text)
        b.setToolTip(tip)
        b.setAutoRaise(True)
        if checkable:
            b.setCheckable(True)
            b.setChecked(checked)
            b.toggled.connect(slot)
        else:
            b.clicked.connect(slot)
        h.addWidget(b)
        return b

    def sep():
        f = QtWidgets.QFrame()
        f.setFrameShape(QtWidgets.QFrame.VLine)
        f.setStyleSheet('color: #c3cddd')
        h.addWidget(f)

    win.b_home = tbtn('⌂ Về HOME', 'Đặt robot mô phỏng về HOME (0, 0, 0, 0)', lambda: win.set_joint(np.zeros(4)))
    tbtn('↺ Góc nhìn', 'Khung 3D nhìn từ mặt trái robot, chếch nhẹ; hình chiếu về mặc định', win.reset_views)
    tbtn('✕ Điểm đo', 'Xóa các điểm đo tọa độ', win.clear_measure)
    sep()
    win.cb_paths = tbtn('Hiện đường đi mũi khoan', 'Bật / tắt MỌI đường đi trên khung 3D: vết mũi khoan, quỹ đạo '
                        'XEM TRƯỚC, Thay khoan... và ô chú thích màu theo giai đoạn.', win.set_show_paths,
                        checkable=True, checked=win.show_paths)
    win.cb_paths.setStyleSheet('QToolButton:checked { background: #dbe7fb; border: 1px solid #8fb4e8; border-radius: 3px; }')
    tbtn('Xóa vết', 'Xóa vết mũi khoan đã vẽ (không xóa quỹ đạo kế hoạch)', win._clear_trail)
    sep()

    disp = QtWidgets.QToolButton()
    disp.setText('Hiển thị')
    disp.setAutoRaise(True)
    disp.setPopupMode(QtWidgets.QToolButton.InstantPopup)
    menu = QtWidgets.QMenu(disp)

    def act(text, checked, slot, tip=''):
        a = menu.addAction(text)
        a.setCheckable(True)
        a.setChecked(checked)
        a.setToolTip(tip)
        a.toggled.connect(slot)
        return a

    win.cb_eef = act('Hệ trục EEF (mũi dụng cụ)', True, win._set_frame_vis)
    win.cb_frames = act('Hệ trục các khớp (đế, J1..J4)', False, win._set_frame_vis,
                        'Trục x, y, z của mặt bàn (gốc đế) luôn hiển thị.')
    win.cb_ikviz = act('Độ dài các khâu (d1, a1, ...)', False, win.set_ikviz,
                       'Vẽ các đoạn d1, a1, d2, a2, a3, d_tool theo bảng DH (không lưu). Khâu robot làm mờ khi bật.')
    menu.addSeparator()
    win.cb_views = {}
    for i, name in ((1, 'Hình chiếu XY (từ trên)'), (2, 'Hình chiếu XZ (từ trước)'), (3, 'Hình chiếu YZ (từ cạnh)')):
        win.cb_views[i] = act(name, view_vis[i], lambda on, i=i: win.set_view_visible(i, on))
    menu.setToolTipsVisible(True)
    disp.setMenu(menu)
    h.addWidget(disp)
    sep()

    h.addWidget(QtWidgets.QLabel('Chuột:'))
    win.mouse_box = QtWidgets.QComboBox()
    win.mouse_box.addItems(mouse_modes)
    win.mouse_box.currentIndexChanged.connect(win._set_mouse)
    win.mouse_box.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToContents)
    h.addWidget(win.mouse_box)
    h.addWidget(QtWidgets.QLabel('Màu:'))
    win.theme_box = QtWidgets.QComboBox()
    win.theme_box.addItems(theme_names)
    win.theme_box.setCurrentIndex(theme_index)
    win.theme_box.setToolTip('Bảng màu model robot, mặt bàn, lưới, nền (chỉ đổi màu hiển thị, được nhớ cho lần sau).')
    win.theme_box.currentIndexChanged.connect(win.set_theme)
    win.theme_box.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToContents)
    h.addWidget(win.theme_box)
    h.addStretch(1)
    return bar
