"""CALIBRATION > Camera 2: hieu chuan camera 2 (pixel -> toa do robot) tung buoc, co huong dan.

  0 Chuan bi      in marker, chon chi so camera
  1 Ong kinh      chup 15-25 anh bang ChArUco -> K, meo (cam2_intrinsics.json)
  2 Tim marker    robot HOME, chup -> tam marker (detected.json)
  3 Cham marker   JOG dau chot cham tam tung marker (VAN HANH > JOG, "Doc diem") -> ghi cap (pairs.json)
  4 Tinh          solvePnP + kiem tra diem giu lai -> cam2_calib.json (tab Khoan doc lai)
  5 Moc troi      luu / kiem marker co dinh; bam anh -> X, Y de doi chieu bang chot
  6 Ga trong      chup anh ga KHONG phoi lam nen cho nhan dien phoi o tab Khoan; luu mau, kiem do chinh xac

Cung file voi tools/cam2_tool.py (PC_Code/calibration/cam2/). Nguoi van hanh JOG o tab VAN HANH > JOG. Buoc 3 co nut "Dua robot toi" (dau chot cach mat ga 100 mm): goi JogPanel.goto_point,
mo phong hoac PLC THAT theo o 'Gui xuong PLC THAT' cua tab JOG (qua cong chay that gui/real_gate.py, can D325 = 3).
2026-12-28: bo nut 'Anh tap (gia lap)' khoi GUI (nguoi dung); che do 'tap' (kind 'sim') con trong code, khong co nut vao.
"""
import json
import time
from pathlib import Path

import numpy as np
from qtpy import QtCore, QtGui, QtWidgets

from gui.drill_panel import ImageView
from robot.cam2 import calibrate as cal, markers as mk, source as src
from robot.cam2.config import CALIB_DIR, CALIB_JSON, CAM2_YAML, load_cam2, save_camera_index, save_camera_keys
from robot.cam2.model import CameraModel

INTR = CALIB_DIR / 'cam2_intrinsics.json'
CHARUCO_DIR = CALIB_DIR / 'charuco'
PRINT_DIR = CALIB_DIR / 'print'
PREV_JSON = CALIB_DIR / 'cam2_calib_truoc.json'
# che do TAP (anh gia lap) ghi file rieng *_tap.json, source='practice': KHONG bao gio de len cam2_calib.json that
FILES = dict(real=dict(detected=CALIB_DIR / 'detected.json', pairs=CALIB_DIR / 'pairs.json', calib=CALIB_JSON),
             tap=dict(detected=CALIB_DIR / 'detected_tap.json', pairs=CALIB_DIR / 'pairs_tap.json', calib=CALIB_DIR / 'cam2_calib_tap.json'))
GREEN, RED, AMBER = '#2e7d32', '#c62828', '#ef6c00'

STEPS = ['0 · Chuẩn bị', '1 · Ống kính (ChArUco)', '2 · Tìm marker', '3 · Chạm marker', '4 · Tính & kiểm tra', '5 · Mốc trôi & đối chiếu', '6 · Chụp gá trống']

HELP = [
    """<b>Bước 0 – Chuẩn bị</b> (làm 1 lần)<ol>
<li><b>In marker</b>: file <code>cam2_markers_A4_doc.pdf</code> trong <code>calibration\\cam2\\print</code>, A4, tỉ lệ 100 %.
Trang 1–2: 12 marker chạm (id 0–11) · trang 3: 4 marker cố định (id 40–43) · trang 4: bàn cờ.
Kích thước in lệch chút không sao: chương trình chỉ dùng tâm marker.</li>
<li><b>4 marker cố định</b> (id 40–43): dán ở <b>4 góc gá</b>, ngoài vùng khoan, chỗ phôi và robot (ở HOME) không che. Dán kín, <b>không bao giờ bóc</b>.</li>
<li><b>12 marker chạm</b> (id 0–11): dán <b>rải đều khắp vùng khoan</b> (vd. lưới 4 × 3), có điểm sát mép vùng, cách nhau ≥ 40 mm.
Dán phẳng, kín mép, không nhăn. <i>Nếu chưa làm bước 1 thì dán sau bước 1</i> (bàn cờ trùng id 0–26 với marker chạm).</li>
<li><b>Chốt nhọn</b> kẹp vào ER11. Đo <b>độ nhô</b> (mặt kẹp → đầu nhọn) bằng thước kẹp, ghi lại.</li>
<li>Chọn <b>chỉ số camera 2</b> → <b>Lưu</b> → <b>Thử chụp</b>: ảnh phải nhìn thấy cả vùng khoan và 4 góc gá (số 0 thường là webcam laptop).</li>
<li>Bật đèn như lúc làm việc thật. Từ giờ không xoay ống kính / không đổi độ phân giải.</li></ol>""",
    """<b>Bước 1 – Ống kính (bàn cờ)</b> (1 lần; làm lại khi đổi camera / độ phân giải / tiêu cự)<ol>
<li>Dán trang 4 (bàn cờ) lên tấm phẳng cứng (kính, mica, gỗ phẳng).</li>
<li>Nên cất marker chạm rời (id 0–11) khỏi khung hình; lỡ còn thì chương trình tự bỏ qua, miễn không đè lên bàn cờ. Marker cố định 40–43 để nguyên.</li>
<li>Cầm bàn cờ dưới camera, bấm <b>Chụp ảnh bàn cờ</b>. Lặp lại <b>15–25 lần</b>, mỗi lần đổi <b>vị trí</b> (giữa, 4 góc, 4 cạnh ảnh)
và <b>nghiêng</b> 15–30° theo nhiều hướng. Giữ yên lúc chụp.</li>
<li>Ảnh thấy dưới 8 góc ô cờ sẽ bị bỏ (chương trình báo).</li>
<li>Bấm <b>Tính ống kính</b>. <b>Đạt</b>: rms &lt; 0,5 px.</li></ol>""",
    """<b>Bước 2 – Chụp, tìm marker</b><ol>
<li>Robot về <b>HOME</b> (không che vùng khoan). Trên gá không có gì đè lên marker.</li>
<li>Bấm <b>Chụp + tìm marker</b>.</li>
<li>Phải thấy đủ <span style="color:#2e7d32"><b>12 vòng xanh lá</b></span> (marker chạm 0–11) và
<span style="color:#1565c0"><b>4 vòng xanh dương</b></span> (marker cố định 40–43).
Thiếu cái nào: dán lại / chỉnh đèn / lau ống kính rồi chụp lại.</li>
<li><b>Từ giờ tới hết bước 4: KHÔNG chạm vào camera, cột, gá, giấy marker.</b></li></ol>""",
    """<b>Bước 3 – Robot chạm từng marker</b> (wizard tự chọn id 0 → 11; bấm dòng trong bảng để chọn id khác)<ol>
<li>Nhập <b>Độ nhô chốt</b> (mm) ở ô bên dưới.</li>
<li>Khung <b>Đưa robot tới</b>: bấm 1 lần ở mô phỏng để xem đường đi, rồi tích <b>Robot THẬT</b> ngay trong khung (cùng ô
"Gửi xuống PLC THẬT" ở tab JOG) và bấm lại → đầu chốt lên cách mặt gá 10 cm (xem trước + yes nếu đang bật xem trước, cần D325 = 3). Không kiểm va chạm cột camera.</li>
<li>Bấm <b>→ Mở tab JOG</b>. Với marker có <span style="color:#f9a825"><b>vòng vàng</b></span> trên ảnh:
JOG X, Y tới trên tâm dấu +; hạ Z <b>10 → 2 → 0,2 mm</b> (luôn đi −Z) tới khi đầu chốt <b>cách giấy 0,2–1 mm, chưa chạm</b>;
chỉnh X, Y bước 0,2 mm cho đầu chốt <b>trúng tâm +</b> (nhìn từ 2 phía vuông góc).</li>
<li>Bấm <b>Đọc điểm</b> ở tab JOG → quay lại đây → <b>Lấy điểm vừa đọc ở JOG</b>.</li>
<li>Đo <b>khe</b> đầu chốt – giấy (lá căn / thước kẹp), sửa ô <b>Z = Z − khe</b>.
Chưa trúng tâm thì đo lệch, sửa <b>X + dX</b>, <b>Y + dY</b>.</li>
<li>Bấm <b>Ghi cặp ✓</b> → tự sang id kế tiếp. <b>Nhấc chốt lên vài cm</b> rồi mới JOG ngang.</li>
<li>Tối thiểu 6 cặp; <b>≥ 9</b> mới có 3 cặp kiểm tra; <b>nên đủ 12</b>.</li></ol>
Z đọc ở JOG là <b>mặt kẹp</b>; chương trình tự trừ độ nhô chốt.""",
    """<b>Bước 4 – Tính & kiểm tra</b><ol>
<li>Robot ra khỏi vùng khoan. Bấm <b>Tính hiệu chuẩn</b>: chương trình giữ riêng 3 cặp <b>không dùng khi tính</b> để kiểm tra.</li>
<li><b>Đạt</b> khi sai số kiểm tra lớn nhất ≤ {mx:g} mm. Trên ảnh: dấu + đỏ (robot chiếu lại) phải trùng tâm marker.</li>
<li>Không đạt: xem cột <b>Lệch</b> ở bảng bước 3, chạm lại cặp lệch nhiều (hoặc Xóa cặp), kiểm tra độ nhô chốt, rồi tính lại.</li>
<li>Đạt thì lưu ngay; tab <b>VẬN HÀNH › Khoan</b> dùng luôn. Bản cũ giữ ở <code>cam2_calib_truoc.json</code> (nút Khôi phục).</li></ol>""",
    """<b>Bước 5 – Mốc trôi & đối chiếu</b><ol>
<li>Ngay sau khi tính đạt, robot ở HOME: bấm <b>Lưu mốc trôi</b> (nhớ vị trí 4 marker cố định).</li>
<li><b>Đối chiếu</b>: bấm 1 điểm bất kỳ trên ảnh → X, Y. JOG chốt tới X, Y đó (cao hơn mặt gá ~1 mm), xem đầu chốt có trúng chỗ đã bấm.</li>
<li><b>Mỗi đầu ca</b>: robot ở HOME, bấm <b>Kiểm tra trôi</b>. Lệch &gt; {dr:g} mm = camera / gá bị xê dịch → làm lại bước 2–5.</li>
<li>Khoan thử còn lệch: làm lại bước 2–4.</li></ol>""",
    """<b>Bước 6 – Chụp gá trống</b> (ảnh nền để tab <b>VẬN HÀNH › Khoan</b> tự nhận diện phôi)<ol>
<li>Lấy hết phôi, mũi, dụng cụ khỏi mặt gá trắng. Robot ở <b>HOME</b>. Đèn như lúc làm việc.</li>
<li>Bấm <b>Chụp gá trống</b>, nhìn ảnh rồi xác nhận. Mỗi điều kiện ánh sáng 1–2 ảnh, lúc nhận diện tự chọn ảnh giống nhất.</li>
<li><b>Chụp lại khi</b> dời camera / gá, đổi đèn nhiều, hoặc nhận diện báo thấy phôi khi gá đang trống.</li></ol>
<i>Không bắt buộc:</i> đặt phôi lên gá, bấm <b>Lưu mẫu phôi</b> để gom ảnh mẫu; <b>Kiểm độ chính xác</b> chạy nhận diện trên mọi mẫu đã lưu.""",
]


def _load(p, default):
    try:
        return json.loads(Path(p).read_text(encoding='utf-8'))
    except (FileNotFoundError, ValueError):
        return default


def _dump(p, d):
    Path(p).parent.mkdir(parents=True, exist_ok=True)
    Path(p).write_text(json.dumps(d, indent=1, ensure_ascii=False), encoding='utf-8')


def _save_png(path, img):
    import cv2
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    cv2.imencode('.png', img)[1].tofile(str(path))


class ClickView(ImageView):
    clicked = QtCore.Signal(float, float)

    def mousePressEvent(self, e):
        if e.button() == QtCore.Qt.LeftButton:
            p = self.mapToScene(e.pos())
            self.clicked.emit(p.x(), p.y())
        super().mousePressEvent(e)


class Cam2CalibPanel(QtCore.QObject):
    def __init__(self, win):
        super().__init__(win)
        self.win = win
        self.cc = load_cam2()
        self.img, self.kind = None, ''
        self.mode = 'real'
        self.cur_id = None
        self.ov = []
        self.ov_wa, self.wa_ctx, self.wa_k = [], None, 0          # lop ve vung lam viec tren ga (plate.py)
        self.cam_ok = False
        self.errs = {}
        self.live, self.live_n, self.live_k = None, -1, 0
        self.t_live = QtCore.QTimer(self)
        self.t_live.timeout.connect(self._live_tick)
        app = QtWidgets.QApplication.instance()
        if app is not None:
            app.aboutToQuit.connect(self.stop_live)
        self._load_mode()

    def f(self, key):
        return FILES[self.mode][key]

    def _load_mode(self):
        self.detected = {int(k): tuple(v) for k, v in _load(self.f('detected'), {}).items()}
        self.pairs = _load(self.f('pairs'), [])
        self.errs = {}
        self.cur_id = None
        self.m_fail = None

    # ================================================================== giao dien
    def build(self):
        w = QtWidgets.QWidget()
        lay = QtWidgets.QHBoxLayout(w)
        lay.setContentsMargins(4, 4, 4, 4)
        sp = self._splitter(QtCore.Qt.Horizontal)              # keo tha trai / phai
        lay.addWidget(sp)
        w.setMinimumSize(0, 0)

        left = QtWidgets.QWidget()
        lv = QtWidgets.QVBoxLayout(left)
        lv.setContentsMargins(0, 0, 0, 0)
        self.view = ClickView()
        self.view.setMinimumSize(120, 90)
        self.view.clicked.connect(self._clicked)
        lv.addWidget(self.view, 1)
        self.lbl_img = QtWidgets.QLabel('Chưa có ảnh')
        self.lbl_img.setWordWrap(True)
        lv.addWidget(self.lbl_img)
        hb = QtWidgets.QGridLayout()                            # 2 x 2: hep van khong bi khoa be rong
        hb.addWidget(self._btn('Chụp camera 2', self.grab), 0, 0)
        hb.addWidget(self._btn('Mở ảnh…', self.open_image), 0, 1)
        hb.addWidget(self._btn('Vừa khung', lambda: self.view.fitInView(self.view.pix, QtCore.Qt.KeepAspectRatio)), 1, 1)
        self.b_live = self._btn('▶ Xem trực tiếp', None, '#00695c',
                                tip='Xem camera 2 liên tục (~10 hình/giây, vòng tròn = marker đang thấy). Bấm "Chụp" khi đang xem: lấy ảnh từ luồng này.')
        self.b_live.setCheckable(True)
        self.b_live.toggled.connect(self.toggle_live)
        hb.addWidget(self.b_live, 1, 0)
        self.cb_wa = QtWidgets.QCheckBox('Vẽ vùng làm việc lên gá trắng')
        self.cb_wa.setToolTip('Tìm mặt gá trắng 400x200 có 4 kẹp tím ở góc, vẽ vùng robot với tới (xanh), lề an toàn (cam đứt) '
                              'và 12 ô gợi ý dán marker chạm (xanh dương). Chưa hiệu chuẩn robot-camera: ƯỚC LƯỢNG theo gá, '
                              'giả định gá đặt đúng vị trí CAD (tâm X 0, Y 390).')
        self.cb_wa.toggled.connect(self._wa_toggled)
        hb.addWidget(self.cb_wa, 2, 0, 1, 2)
        for i in range(hb.count()):                             # nut co lai duoc khi keo hep (chu bi cat, khong khoa splitter)
            b = hb.itemAt(i).widget()
            b.setMinimumWidth(30)
            b.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Fixed)
        self.lbl_img.setMinimumWidth(0)
        self.lbl_img.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Preferred)
        lv.addLayout(hb)
        self.lbl_wa = QtWidgets.QLabel('')
        self.lbl_wa.setWordWrap(True)
        self.lbl_wa.setMinimumWidth(0)
        self.lbl_wa.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Preferred)
        self.lbl_wa.setVisible(False)
        lv.addWidget(self.lbl_wa)
        sp.addWidget(left)

        # phai: chia doc keo tha duoc (trang thai + buoc | huong dan | thao tac | log), moi phan tu cuon
        rs = self._splitter(QtCore.Qt.Vertical)
        top = QtWidgets.QWidget()
        tv = QtWidgets.QVBoxLayout(top)
        tv.setContentsMargins(0, 0, 0, 0)
        self.steps = QtWidgets.QListWidget()
        self.steps.setMinimumHeight(40)
        self.steps.setStyleSheet('QListWidget::item { padding: 0px 4px } QListWidget::item:selected { background: #dbe8f8; color: #1f4e8c; font-weight: bold; border-left: 3px solid #2f6fd1 }')
        for s in STEPS:
            self.steps.addItem(s)
            self.steps.item(self.steps.count() - 1).setSizeHint(QtCore.QSize(10, self.steps.fontMetrics().height() + 8))   # kieu Windows 11 mac dinh cao 36 px
        tv.addWidget(self.steps, 1)
        rs.addWidget(top)
        self.help = QtWidgets.QLabel()
        self.help.setWordWrap(True)
        self.help.setTextFormat(QtCore.Qt.RichText)
        self.help.setAlignment(QtCore.Qt.AlignTop | QtCore.Qt.AlignLeft)
        self.help.setStyleSheet('background:#fffbe6; border:1px solid #e0c060; padding:6px')
        self.b_help = QtWidgets.QToolButton()                   # huong dan: mac dinh thu gon, bam thanh nay moi mo
        self.b_help.setCheckable(True)
        self.b_help.setToolButtonStyle(QtCore.Qt.ToolButtonTextBesideIcon)
        self.b_help.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Fixed)
        self.b_help.setStyleSheet('QToolButton { background:#fffbe6; border:1px solid #e0c060; padding:5px; font-weight:bold; text-align:left }'
                                  'QToolButton:hover { background:#fff3c0 }')
        self.help_sc = self._scroll(self.help, '#fffbe6')
        self.help_box = QtWidgets.QWidget()
        hv = QtWidgets.QVBoxLayout(self.help_box)
        hv.setContentsMargins(0, 0, 0, 0)
        hv.setSpacing(0)
        hv.addWidget(self.b_help)
        hv.addWidget(self.help_sc, 1)
        rs.addWidget(self.help_box)
        self.rs, self.help_h = rs, 300
        self.b_help.toggled.connect(self._help_toggle)
        ops = QtWidgets.QWidget()
        ov = QtWidgets.QVBoxLayout(ops)
        ov.setContentsMargins(0, 0, 0, 0)
        self.stack = QtWidgets.QStackedWidget()
        for f in (self._p0, self._p1, self._p2, self._p3, self._p4, self._p5, self._p6):
            self.stack.addWidget(f())
        ov.addWidget(self.stack, 1)
        nav = QtWidgets.QHBoxLayout()
        nav.addWidget(self._btn('◀ Bước trước', lambda: self.steps.setCurrentRow(max(0, self.steps.currentRow() - 1))))
        nav.addStretch(1)
        nav.addWidget(self._btn('Bước sau ▶', lambda: self.steps.setCurrentRow(min(len(STEPS) - 1, self.steps.currentRow() + 1))))
        ov.addLayout(nav)
        rs.addWidget(self._scroll(ops))
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMinimumHeight(30)
        self.log.setStyleSheet('font-family: Consolas, monospace; font-size: 11px')
        rs.addWidget(self.log)
        rs.setSizes([150, 300, 420, 90])
        for i, k in enumerate((0, 2, 3, 0)):
            rs.setStretchFactor(i, k)
        self._help_toggle(False)
        sp.addWidget(rs)
        sp.setSizes([600, 600])
        sp.setStretchFactor(0, 1)
        sp.setStretchFactor(1, 1)
        self.steps.currentRowChanged.connect(self._step)
        self.steps.setCurrentRow(0)
        self._refresh_state()
        self._fill_pairs()
        self.steps.ensurePolished()
        h = sum(self.steps.sizeHintForRow(i) for i in range(len(STEPS))) + 2 * self.steps.frameWidth() + 4
        top.setMaximumHeight(h)                                  # vua du 7 buoc: khong thanh cuon, khong du cho trong
        rs.setSizes([h, self.b_help.sizeHint().height(), 840 - h, 90])
        return w

    @staticmethod
    def _splitter(orient):
        """Splitter keo tha: thanh keo day 8 px, co mau, khong cho thu mat han mot phan."""
        s = QtWidgets.QSplitter(orient)
        s.setChildrenCollapsible(False)
        s.setHandleWidth(8)
        s.setStyleSheet('QSplitter::handle { background: #c9ced6 } QSplitter::handle:hover { background: #7aa7e0 }')
        return s

    @staticmethod
    def _scroll(widget, bg=None):
        """Cuon doc (va ngang khi qua hep) de phan nay co the keo nho tuy y."""
        sc = QtWidgets.QScrollArea()
        sc.setWidgetResizable(True)
        sc.setFrameShape(QtWidgets.QFrame.NoFrame)
        sc.setMinimumSize(0, 40)
        if bg:
            sc.setStyleSheet(f'QScrollArea {{ background: {bg} }}')
        sc.setWidget(widget)
        return sc

    def _btn(self, text, slot, color=None, tip=''):
        b = QtWidgets.QPushButton(text)
        if slot is not None:
            b.clicked.connect(slot)
        if color:
            b.setStyleSheet(f'QPushButton {{ background: {color}; color: white; font-weight: bold; padding: 5px }}'
                            'QPushButton:disabled { background: #bbb; } QPushButton:checked { background: #c62828; }')
        if tip:
            b.setToolTip(tip)
        return b

    def _page(self):
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)
        v.setContentsMargins(0, 4, 0, 0)
        return w, v

    def _res(self):
        lb = QtWidgets.QLabel('–')
        lb.setWordWrap(True)
        lb.setTextFormat(QtCore.Qt.RichText)
        return lb

    # ---- buoc 0
    def _p0(self):
        w, v = self._page()
        v.addWidget(self._btn('Tạo tờ in marker (3 file PNG)', self.make_sheets))
        g = QtWidgets.QHBoxLayout()
        g.addWidget(QtWidgets.QLabel('Chỉ số camera 2:'))
        self.sp_idx = QtWidgets.QSpinBox()
        self.sp_idx.setRange(-1, 9)
        self.sp_idx.setSpecialValueText('chưa chọn')
        self.sp_idx.setValue(-1 if self.cc.index is None else int(self.cc.index))
        g.addWidget(self.sp_idx)
        g.addWidget(self._btn('Lưu', self.save_index))
        g.addWidget(self._btn('Thử chụp', self.grab))
        g.addStretch(1)
        v.addLayout(g)
        g = QtWidgets.QHBoxLayout()
        g.addWidget(self._btn('Tự tìm camera', self.find_cam, tip='Mở lần lượt camera 0..5, chọn camera thấy marker chạm / cố định, lưu chỉ số'))
        g.addWidget(self._btn('Khóa nét + sáng', self.lock_cam,
                              tip='Đo phơi sáng tự động rồi khóa; tắt tự lấy nét, quét tìm nét nhất trên vùng marker, khóa (khoảng 1 phút)'))
        g.addWidget(self._btn('Về tự động', self.unlock_cam, tip='focus / exposure = null'))
        g.addStretch(1)
        v.addLayout(g)
        self.lbl_lock = self._res()
        v.addWidget(self.lbl_lock)
        self._lock_status()
        v.addWidget(self._btn('Mở cam2_config.yaml', lambda: QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(str(CAM2_YAML)))))
        self.lbl_p0 = self._res()
        self.lbl_p0.setText(f'Marker: {self.cc.dictionary}, cạnh {self.cc.marker_mm:g} mm · chạm id {self.cc.touch_ids} · '
                            f'cố định id {self.cc.fixed_ids} · ảnh {self.cc.width}x{self.cc.height}')
        v.addWidget(self.lbl_p0)
        v.addStretch(1)
        return w

    # ---- buoc 1
    def _p1(self):
        w, v = self._page()
        h = QtWidgets.QHBoxLayout()
        h.addWidget(self._btn('Chụp ảnh bàn cờ', self.charuco_grab, '#1565c0'))
        h.addWidget(self._btn('Thêm ảnh từ file…', self.charuco_files))
        h.addWidget(self._btn('Xóa ảnh đã chụp', self.charuco_clear))
        v.addLayout(h)
        v.addWidget(self._btn('Tính ống kính', self.charuco_solve, GREEN))
        self.lbl_p1 = self._res()
        v.addWidget(self.lbl_p1)
        v.addStretch(1)
        self._p1_status()
        return w

    # ---- buoc 2
    def _p2(self):
        w, v = self._page()
        v.addWidget(self._btn('Chụp + tìm marker', lambda: self.grab() and self.detect(), '#1565c0'))
        v.addWidget(self._btn('Tìm marker trên ảnh hiện tại', self.detect))
        self.lbl_p2 = self._res()
        v.addWidget(self.lbl_p2)
        v.addStretch(1)
        return w

    # ---- buoc 3
    def _p3(self):
        w, v = self._page()
        self.lbl_cur = QtWidgets.QLabel()
        self.lbl_cur.setStyleSheet('font-size: 15px; font-weight: bold; color: #f9a825; background:#333; padding:4px')
        v.addWidget(self.lbl_cur)
        f = QtWidgets.QGridLayout()
        self.sp_pin = self._dsp(0, 200, 50.0, ' mm', 'Độ nhô chốt nhọn ra khỏi mặt kẹp (đo bằng thước kẹp)')
        self.sp_x = self._dsp(-700, 700, 0, ' mm', 'X đọc ở JOG')
        self.sp_y = self._dsp(-700, 900, 0, ' mm', 'Y đọc ở JOG')
        self.sp_z = self._dsp(-100, 600, 0, ' mm', 'Z đọc ở JOG (mặt kẹp)')
        for i, (t, s) in enumerate((('Độ nhô chốt', self.sp_pin), ('X', self.sp_x), ('Y', self.sp_y), ('Z (mặt kẹp)', self.sp_z))):
            f.addWidget(QtWidgets.QLabel(t), 0, i)
            f.addWidget(s, 1, i)
        v.addLayout(f)
        v.addWidget(self._goto_box())
        h = QtWidgets.QHBoxLayout()
        h.addWidget(self._btn('→ Mở tab JOG', self.goto_jog))
        h.addWidget(self._btn('Lấy điểm vừa đọc ở JOG', self.take_jog, '#1565c0'))
        h.addWidget(self._btn('Dán clipboard', self.paste))
        v.addLayout(h)
        h = QtWidgets.QHBoxLayout()
        h.addWidget(self._btn('Ghi cặp ✓', self.record, GREEN))
        h.addWidget(self._btn('Bỏ qua id này', self.next_id))
        h.addWidget(self._btn('Xóa cặp', self.drop_pair))
        v.addLayout(h)
        self.tb = QtWidgets.QTableWidget(0, 9)
        self.tb.setHorizontalHeaderLabels(['id', 'u (px)', 'v (px)', 'X', 'Y', 'Z đọc', 'chốt', 'z đầu chốt', 'Lệch (mm)'])
        self.tb.verticalHeader().setVisible(False)
        self.tb.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.tb.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.tb.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.ResizeToContents)
        self.tb.cellClicked.connect(lambda r, c: self.select_id(int(self.tb.item(r, 0).text())))
        self.tb.setMinimumHeight(200)
        v.addWidget(self.tb, 1)
        self.lbl_p3 = self._res()
        v.addWidget(self.lbl_p3)
        return w

    def _goto_box(self):
        """Dua robot toi tren vung lam viec (dau chot cach mat ga 'cao' mm) de bat dau JOG nhanh. Chay qua JOG panel:
        mo phong hoac PLC THAT theo o 'Gui xuong PLC THAT' cua tab JOG (qua cong chay that)."""
        from robot import work_area as wa
        wc = wa.load_cfg()
        if wc.shape == 'annulus':
            xl, xr = wa.x_range(wc)
            cx = 0.0 if not (np.isfinite(xl) and np.isfinite(xr)) else (xl + xr) / 2
            cy = (wc.reach_rmin + wc.reach_rmax) / 2
        else:
            cx, cy = wc.cx, wc.cy
        box = QtWidgets.QGroupBox('Đưa robot tới trên vùng làm việc (để bắt đầu JOG nhanh)')
        g = QtWidgets.QGridLayout(box)
        self.sp_gx = self._dsp(-700, 700, round(cx, 1), ' mm', 'X đích của đầu chốt (mặc định: giữa vùng khoan)')
        self.sp_gy = self._dsp(-700, 900, round(cy, 1), ' mm', 'Y đích của đầu chốt (mặc định: giữa vùng khoan)')
        pz = self.cc.plate_z_mm if self.cc.plate_z_mm is not None else wa.FIX_PLATE_TOP
        self.sp_gplate = self._dsp(0, 400, float(pz), ' mm', 'Z mặt gá phôi (Ga_phoi1 = 103 mm)')
        self.sp_gh = self._dsp(20, 300, 100.0, ' mm', 'Đầu chốt cách mặt gá bao nhiêu (mặc định 100 mm = 10 cm)')
        for i, (t, s) in enumerate((('X', self.sp_gx), ('Y', self.sp_gy), ('Mặt gá z', self.sp_gplate), ('Cao trên mặt gá', self.sp_gh))):
            g.addWidget(QtWidgets.QLabel(t), 0, i)
            g.addWidget(s, 1, i)
        h = QtWidgets.QHBoxLayout()
        self.b_goto = self._btn('Đưa robot tới', self.goto_above, '#6a1b9a',
                                'Nâng thẳng lên (nếu đang thấp hơn) rồi PTP tới điểm. PLC thật chỉ khi ô "Robot THẬT" bên dưới đang bật '
                                '(xem trước + yes nếu đang bật, cần D325 = 3). Không kiểm va chạm cột camera.')
        h.addWidget(self.b_goto)
        h.addWidget(self._btn('Về HOME', self.go_home, '#37474f',
                              'Nâng thẳng tới độ cao "Cao trên mặt gá" (nếu đang thấp hơn) rồi PTP về HOME (mọi khớp = 0). '
                              'Mô phỏng / robot THẬT theo ô bên dưới (cần D325 = 3). Không kiểm va chạm cột camera.'))
        h.addWidget(self._btn('Lấy X, Y từ ô X, Y ở trên', lambda: (self.sp_gx.setValue(self.sp_x.value()), self.sp_gy.setValue(self.sp_y.value()))))
        g.addLayout(h, 2, 0, 1, 4)
        self.chk_real = QtWidgets.QCheckBox('Robot THẬT: gửi lệnh xuống PLC (nguy hiểm: robot chuyển động thật)')
        self.chk_real.setStyleSheet('color:#a00000; font-weight:bold')
        self.chk_real.setToolTip('Chính là ô "Gửi xuống PLC THẬT" ở VẬN HÀNH › JOG (đồng bộ 2 chiều): "Đưa robot tới" và JOG '
                                 'gửi xuống PLC thật (bật ô: tick + yes 1 lần), cần D325 = 3. PLC chỉ 1 kết nối MC: '
                                 'không chạy lệnh dòng lệnh nào khác cùng lúc.')
        self.chk_real.toggled.connect(self._real_req)
        g.addWidget(self.chk_real, 3, 0, 1, 3)
        self.b_home = self._btn('Xác nhận gốc', self.confirm_home, '#b00020', '')
        self.b_home.setVisible(False)                         # GD2: nut chung "Xác nhận gốc…" o dai dau tab CALIBRATION
        self.lbl_goto = self._res()
        g.addWidget(self.lbl_goto, 4, 0, 1, 4)
        QtCore.QTimer.singleShot(0, self._link_real)          # tab JOG tao sau tab CALIBRATION
        return box

    # ---- robot that (dung chung o chk_real cua JogPanel: giu nguyen cac chan an toan cua JOG)
    def _jogp(self):
        return getattr(getattr(self.win, 'pulse', None), 'jogp', None)

    def _link_real(self):
        jp = self._jogp()
        if jp is None:
            return
        jp.chk_real.toggled.connect(self._real_sync)
        self._real_sync()

    def _real_sync(self, *_):
        jp = self._jogp()
        on = bool(jp is not None and jp.chk_real.isChecked())
        self.chk_real.blockSignals(True)
        self.chk_real.setChecked(on)
        self.chk_real.blockSignals(False)

    def confirm_home(self):
        jp = self._jogp()
        if jp is None:
            return
        if not jp.chk_real.isChecked():
            QtWidgets.QMessageBox.information(self.win, 'Xác nhận gốc', 'Tích ô "Robot THẬT" trước (xác nhận gốc nói chuyện với PLC thật).')
            return
        ok, msg = jp.confirm_home_real(self.win)
        self.say(f'Xác nhận gốc: {msg}')
        self.lbl_goto.setText(f'<span style="color:{GREEN if ok else RED}">{msg}</span>')

    def _real_req(self, on):
        jp = self._jogp()
        try:
            if jp is None:
                QtWidgets.QMessageBox.information(self.win, 'Robot thật', 'Chưa có tab VẬN HÀNH › JOG.')
                return
            if not on:
                jp.chk_real.setChecked(False)
                return
            if self.mode == 'tap':
                QtWidgets.QMessageBox.warning(self.win, 'Robot thật', 'Đang dùng ẢNH TẬP (giả lập): chụp ảnh camera 2 thật trước.')
                return
            if not jp.chk_real.isEnabled():
                QtWidgets.QMessageBox.warning(self.win, 'Robot thật', 'Ô PLC thật ở JOG đang bị khóa (đang chạy calib / JOG / việc khác giữ kết nối MC).')
                return
            jp.chk_real.setChecked(True)                         # JOG hoi tick + yes 1 lan va kiem ket noi MC / D325
            self.say('Robot THẬT: bật' if jp.chk_real.isChecked() else 'Robot THẬT: không bật được (xem thông báo ở tab JOG).')
        finally:
            self._real_sync()

    def goto_above(self):
        jp = getattr(getattr(self.win, 'pulse', None), 'jogp', None)
        if jp is None:
            self.lbl_goto.setText(f'<span style="color:{RED}">Chưa có tab JOG (VẬN HÀNH).</span>')
            return
        z_tip = self.sp_gplate.value() + self.sp_gh.value()
        p = [self.sp_gx.value(), self.sp_gy.value(), z_tip + self.sp_pin.value()]     # Z mat kep = Z dau chot + do nho
        real = jp.chk_real.isChecked()
        if self.mode == 'tap' and real:
            self.lbl_goto.setText(f'<span style="color:{RED}">Đang dùng ảnh tập: tắt ô "Robot THẬT" trước.</span>')
            return
        err = jp.check_target(p[0], p[1], z_tip, self.sp_gplate.value(), self.win, 'đầu chốt')
        err = err or jp.goto_point(p, f'(đầu chốt cao {self.sp_gh.value():g} mm trên mặt gá)', prot=self.sp_pin.value())
        mode = 'PLC THẬT' if real else 'mô phỏng'
        if err:
            self.lbl_goto.setText(f'<span style="color:{RED}">Không đi được ({mode}): {err}</span>')
        else:
            self.lbl_goto.setText(f'<span style="color:{GREEN}">Đang đi tới X {p[0]:.1f}, Y {p[1]:.1f}, Z mặt kẹp {p[2]:.1f} mm '
                                  f'(đầu chốt z {z_tip:.1f}) · {mode}. Xong thì mở tab JOG, hạ dần.</span>')
        self.say(f'Đưa robot tới ({p[0]:.1f}, {p[1]:.1f}, {p[2]:.1f}) [{mode}]: {err or "bắt đầu"}')
        if real and not err and jp._busy():
            jp.job.done.connect(self._goto_real_done)         # ket qua chay that (loi PLC / D325...) hien ca o day

    def go_home(self):
        jp = self._jogp()
        if jp is None:
            self.lbl_goto.setText(f'<span style="color:{RED}">Chưa có tab JOG (VẬN HÀNH).</span>')
            return
        real = jp.chk_real.isChecked()
        if self.mode == 'tap' and real:
            self.lbl_goto.setText(f'<span style="color:{RED}">Đang dùng ảnh tập: tắt ô "Robot THẬT" trước.</span>')
            return
        z_lift = self.sp_gplate.value() + self.sp_gh.value() + self.sp_pin.value()      # z mat kep
        err = jp.goto_home(z_lift, prot=self.sp_pin.value())
        mode = 'PLC THẬT' if real else 'mô phỏng'
        if err:
            self.lbl_goto.setText(f'<span style="color:{RED}">Không về HOME được ({mode}): {err}</span>')
        else:
            self.lbl_goto.setText(f'<span style="color:{GREEN}">Đang về HOME (nâng tới z mặt kẹp {z_lift:.0f} nếu thấp hơn) · {mode}.</span>')
            if real and jp._busy():
                jp.job.done.connect(self._goto_real_done)
        self.say(f'Về HOME [{mode}]: {err or "bắt đầu"}')

    def _goto_real_done(self, q, err):
        if err is not None:
            self.lbl_goto.setText(f'<span style="color:{RED}"><b>Robot THẬT không chạy / dừng:</b> {err}</span>')
            self.say(f'Robot THẬT LỖI: {err}')
        else:
            self.lbl_goto.setText(f'<span style="color:{GREEN}">Robot THẬT chạy xong (Đưa robot tới: mở tab JOG, hạ dần).</span>')
            self.say('Robot THẬT: xong')

    # ---- buoc 4
    def _p4(self):
        w, v = self._page()
        v.addWidget(self._btn('Tính hiệu chuẩn', self.solve, GREEN))
        v.addWidget(self._btn('Khôi phục bản trước', self.restore))
        self.lbl_p4 = self._res()
        v.addWidget(self.lbl_p4)
        v.addStretch(1)
        return w

    # ---- buoc 5
    def _p5(self):
        w, v = self._page()
        v.addWidget(self._btn('Lưu mốc trôi (ảnh hiện tại)', self.drift_ref, '#1565c0'))
        v.addWidget(self._btn('Kiểm tra trôi (chụp mới)', lambda: self.grab() and self.drift_check()))
        v.addWidget(self._btn('Kiểm tra trôi trên ảnh hiện tại', self.drift_check))
        h = QtWidgets.QHBoxLayout()
        h.addWidget(QtWidgets.QLabel('Đối chiếu trên mặt z ='))
        self.sp_vz = self._dsp(0, 400, 103.0, ' mm', 'Mặt gá (marker) hoặc mặt phôi (gá + 15)')
        h.addWidget(self.sp_vz)
        h.addStretch(1)
        v.addLayout(h)
        self.lbl_p5 = self._res()
        self.lbl_p5.setText('Bấm 1 điểm trên ảnh để xem X, Y.')
        v.addWidget(self.lbl_p5)
        v.addStretch(1)
        return w

    # ---- buoc 6
    def _p6(self):
        w, v = self._page()
        v.addWidget(self._btn('📷 Chụp gá trống', self.save_wp_reference, '#1565c0',
                              tip='THÊM 1 ảnh nền vào calibration/cam2/material_empty/ (đủ 20 ảnh thì thay ảnh có ánh sáng giống nhất).'))
        self.lbl_p6 = self._res()
        v.addWidget(self.lbl_p6)
        h = QtWidgets.QHBoxLayout()
        h.addWidget(self._btn('Lưu mẫu phôi', self.save_wp_sample,
                              tip='Có phôi trên gá: chụp, xác nhận / sửa vật liệu từng phôi, lưu vào calibration/cam2/material_samples/. '
                                  'Nên lưu cả ca nhận SAI, nhiều vị trí và ánh sáng khác nhau.'))
        h.addWidget(self._btn('Kiểm độ chính xác', self.eval_wp_samples, tip='Chạy nhận diện trên mọi mẫu đã lưu → % đúng.'))
        h.addStretch(1)
        v.addLayout(h)
        v.addStretch(1)
        self._ref_count()
        return w

    def _ref_count(self, pre=''):
        from robot.cam2 import workpiece as wp
        n = len(wp.reference_files())
        self.lbl_p6.setText(pre + (f'<span style="color:{GREEN}">Đang có {n} ảnh gá trống.</span>' if n else
                                   f'<span style="color:{RED}">Chưa có ảnh gá trống: tab Khoan chưa tự nhận diện được.</span>'))

    def _wp_rois(self, shape):
        """Cung vung xet voi tab Khoan (mat phoi, vung khoan robot)."""
        dp = getattr(self.win, 'drillp', None)
        return dp._wp_rois(shape) if dp is not None else (None, None)

    def save_wp_reference(self):
        if not self.grab():                                          # luon chup MOI bang camera that
            return
        img = self.img
        from robot.cam2 import workpiece as wp
        warn = ''
        if wp.reference_files():                                     # anh nen lan phoi -> sau nay dat phoi dung cho do se 'khong thay'
            QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
            try:
                r = wp.detect(img, None, None, *self._wp_rois(img.shape))
                warn = f'⚠ So với ảnh nền cũ đang thấy vật: {r.msg}.\nCòn phôi trên gá thì bấm No.\n\n' if r.ok else ''
            except Exception as e:                                   # noqa: BLE001
                warn = f'(không kiểm được gá trống: {type(e).__name__}: {e})\n\n'
            finally:
                QtWidgets.QApplication.restoreOverrideCursor()
        if QtWidgets.QMessageBox.question(self.win, 'Chụp gá trống', warn + 'Gá đang TRỐNG (không phôi, không vật lạ trên mặt trắng)?\n'
                                          'Thêm ảnh này vào bộ ảnh nền nhận diện phôi.') != QtWidgets.QMessageBox.Yes:
            self._ref_count(f'<span style="color:{AMBER}">Không lưu ảnh vừa chụp.</span><br>')
            return
        ok, msg = wp.save_reference(img)
        self._refresh_state()
        self._ref_count(f'<span style="color:{GREEN if ok else RED}">{"✔" if ok else "✖"} {msg}</span><br>')
        self.say(f'Gá trống: {msg}')

    def save_wp_sample(self):
        if not self.grab():
            return
        img = self.img
        from gui.drill_panel import SampleDialog
        from robot.cam2 import workpiece as wp
        err = ''
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        try:
            rs = [r for r in wp.detect_all(img, None, None, *self._wp_rois(img.shape)) if r.ok]
        except Exception as e:                                       # noqa: BLE001
            rs, err = [], f'{type(e).__name__}: {e}'
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()
        dlg = SampleDialog(img, [(r.poly_px, r.material) for r in rs], err, self.win)
        if dlg.exec_() != QtWidgets.QDialog.Accepted:
            return
        try:
            p = wp.save_sample(img, dlg.pieces(), dlg.fix())
        except OSError as e:
            self.say(f'Lưu mẫu LỖI: {e}')
            return
        c = wp.sample_counts()
        self.say(f'Đã lưu mẫu {p.name}. Tổng {c["images"]} ảnh: {c["plywood"]} ván ép, {c["pvc_foam"]} PVC, {c["khac"]} khác; {c["fix"]} ảnh cần sửa nhãn.')

    def eval_wp_samples(self):
        from robot.cam2 import workpiece as wp
        bar = QtWidgets.QProgressDialog('Đang chạy nhận diện trên các mẫu…', 'Dừng', 0, 1, self.win)
        bar.setWindowTitle('Kiểm độ chính xác')
        bar.setWindowModality(QtCore.Qt.WindowModal)
        bar.setMinimumDuration(0)

        def step(i, n):
            bar.setMaximum(n)
            bar.setValue(i)
            QtWidgets.QApplication.processEvents()
            return not bar.wasCanceled()
        try:
            rows, ok, n = wp.evaluate_samples(roi_fn=self._wp_rois, progress=step)
            stopped = bar.wasCanceled()
        finally:
            bar.reset()
            bar.deleteLater()
        fix = wp.sample_counts()['fix']
        if not n:
            self.say('Chưa có mẫu dùng được: bấm "Lưu mẫu phôi".' + (f' {fix} ảnh đang chờ sửa nhãn.' if fix else ''))
            return
        bad = [r for r in rows if not r[4]]
        txt = (f'Độ chính xác trên {n} phôi mẫu: {ok}/{n} = {ok / n * 100:.0f}%' + (' (DỪNG SỚM)' if stopped else '')
               + (f' (bỏ qua {fix} ảnh cần sửa nhãn)' if fix else '')
               + (' (ít mẫu: chưa đủ để tin; nên ≥ 10 mẫu mỗi vật liệu)' if n < 20 else ''))
        self.say(txt + ''.join(f'\n  SAI: {r[0]} nhãn {r[1]} → {r[2] or "không rõ"} ({r[3] * 100:.0f}%)' for r in bad))
        self.lbl_p6.setText(txt)

    def _dsp(self, lo, hi, val, suf, tip=''):
        s = QtWidgets.QDoubleSpinBox()
        s.setRange(lo, hi)
        s.setDecimals(2)
        s.setValue(val)
        s.setSuffix(suf)
        s.setToolTip(tip)
        return s

    # ================================================================== chung
    def say(self, s):
        self.log.appendPlainText(f'{time.strftime("%H:%M:%S")}  {s}')

    def _help_toggle(self, on):
        """Mo / thu gon huong dan: phan thao tac (duoi) nhuong / nhan lai cho; nho chieu cao nguoi dung da keo."""
        z = self.rs.sizes()
        if not on and self.help_sc.isVisible():
            self.help_h = max(120, z[1])
        h0 = self.b_help.sizeHint().height()
        self.help_sc.setVisible(on)
        self.help_box.setMaximumHeight(16777215 if on else h0)
        self.b_help.setArrowType(QtCore.Qt.DownArrow if on else QtCore.Qt.RightArrow)
        h = min(self.help_h, max(120, z[1] + z[2] - 120)) if on else h0
        self.rs.setSizes([z[0], h, max(z[1] + z[2] - h, 40), z[3]])
        self._help_title()

    def _help_title(self):
        i = max(0, self.steps.currentRow())
        self.b_help.setText(f'Hướng dẫn bước {STEPS[i]}' + ('  (bấm để thu gọn)' if self.b_help.isChecked() else '  (bấm để mở)'))

    def _step(self, i):
        self._help_title()
        self.stack.setCurrentIndex(i)
        self.help.setText(HELP[i].format(mm=self.cc.marker_mm, mx=self.cc.max_error_mm, dr=self.cc.drift_max_mm))
        if i == 3 and self.cur_id is None:
            self.next_id()
        self._overlay()

    def _refresh_state(self):
        """Dau tick ngay tren tung buoc cua danh sach: xanh = da xong, xam = chua."""
        from robot.cam2 import workpiece as wp
        m = _load(self.f('calib'), None)
        info = (m or {}).get('info') or {}
        n_ref = len(wp.reference_files())
        done = [(self.cc.index is not None, ''), (INTR.exists(), ''), (bool(self.detected), f'{len(self.detected)} marker'),
                (len(self.pairs) >= 6, f'{len(self.pairs)} cặp'), (bool(info.get('pass')), 'TẬP' if self.mode == 'tap' else ''),
                (bool(info.get('drift_ref')), ''), (n_ref > 0, f'{n_ref} ảnh')]
        for i, (ok, extra) in enumerate(done):
            it = self.steps.item(i)
            it.setText(f'{"✔" if ok else "○"}  {STEPS[i]}' + (f'  ({extra})' if extra else ''))
            it.setForeground(QtGui.QColor(GREEN if ok else '#777'))

    def _set_image(self, img, kind):
        self.img, self.kind = img, kind
        mode = 'tap' if kind == 'sim' else 'real'
        if mode != self.mode:
            self.mode = mode
            self._load_mode()
            self._fill_pairs()
            self._refresh_state()
            self.say('Chế độ TẬP: ghi *_tap.json, không đụng hiệu chuẩn thật.' if mode == 'tap' else 'Chế độ THẬT: file hiệu chuẩn thật.')
        self.view.set_image(img)
        self._set_img_label()
        self._overlay()
        self._wa_draw(img)

    def _set_img_label(self):
        img, kind = self.img, self.kind
        self.lbl_img.setText({'real': 'Ảnh camera 2 THẬT', 'file': 'Ảnh từ file', 'sim': 'ẢNH TẬP (giả lập) – chỉ để tập, không khoan theo'}.get(kind, 'Ảnh')
                             + f' · {img.shape[1]}x{img.shape[0]}')
        self.lbl_img.setStyleSheet('' if kind != 'sim' else f'color:{AMBER}; font-weight:bold')

    def grab(self):
        if self.sp_idx.value() < 0:
            QtWidgets.QMessageBox.information(self.win, 'Camera 2', 'Chọn chỉ số camera 2 ở bước 0 rồi bấm Lưu.')
            return False
        if not self.cam_ok:
            if QtWidgets.QMessageBox.question(self.win, 'Camera 2', f'Mở camera chỉ số {self.sp_idx.value()} để chụp?') != QtWidgets.QMessageBox.Yes:
                return False
            self.cam_ok = True
        try:
            if self.live is not None:
                # dang xem truc tiep: lay trung binh khung tu luong do (MJPG). Do 2026-12-23 tren ban co:
                # lech goc MJPG so voi YUY2 0,12 px = bang do lap lai YUY2 (0,105 px) -> khong kem hon, nhanh hon ~5 s
                img = self.live.average()
                if self.stack.currentIndex() != 1:               # buoc 1 (ban co) chup lien tuc: giu xem truc tiep
                    self.stop_live('Đã dừng xem trực tiếp để giữ ảnh vừa chụp (bấm ▶ để xem lại).', restore=False)
                self._set_image(img, 'real')
                return True
            QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
            try:
                cc = load_cam2()
                cc.index = self.sp_idx.value()
                img = src.grab_real(cc)
            finally:
                QtWidgets.QApplication.restoreOverrideCursor()
            self._set_image(img, 'real')
            return True
        except Exception as e:                                   # noqa: BLE001
            QtWidgets.QMessageBox.warning(self.win, 'Camera 2', f'{type(e).__name__}: {e}')
            return False

    def open_image(self):
        fn, _ = QtWidgets.QFileDialog.getOpenFileName(self.win, 'Ảnh camera 2', str(CALIB_DIR), 'Ảnh (*.png *.jpg *.jpeg *.bmp)')
        if fn:
            self.stop_live()
            self._set_image(src.read_file(fn), 'file')
        return bool(fn)

    def _need_img(self):
        if self.img is None:
            QtWidgets.QMessageBox.information(self.win, 'Chưa có ảnh', 'Chụp camera 2 hoặc mở ảnh trước.')
            return False
        return True

    # ---- overlay
    def _clear_ov(self):
        for it in self.ov:
            self.view.scene().removeItem(it)
        self.ov = []

    def _ring(self, u, v, color, r=14, width=3, label=None):
        pen = QtGui.QPen(QtGui.QColor(color), width)
        pen.setCosmetic(True)
        it = self.view.scene().addEllipse(u + 0.5 - r, v + 0.5 - r, 2 * r, 2 * r, pen)
        it.setZValue(8)
        self.ov.append(it)
        if label:
            t = self.view.scene().addSimpleText(label)
            t.setBrush(QtGui.QColor(color))
            f = t.font()
            f.setBold(True)
            f.setPointSize(11)
            t.setFont(f)
            t.setPos(u + r + 2, v - r - 4)
            t.setZValue(8)
            self.ov.append(t)

    def _cross(self, u, v, color, r=7):
        pen = QtGui.QPen(QtGui.QColor(color), 2)
        pen.setCosmetic(True)
        for a, b, c, d in ((u - r, v, u + r, v), (u, v - r, u, v + r)):
            it = self.view.scene().addLine(a + 0.5, b + 0.5, c + 0.5, d + 0.5, pen)
            it.setZValue(9)
            self.ov.append(it)

    # ---- lop vung lam viec tren ga trang (robot/cam2/plate.py)
    def _clear_wa(self):
        for it in self.ov_wa:
            self.view.scene().removeItem(it)
        self.ov_wa = []

    def _wa_path(self, pts, color, width=2, fill=None, dash=False, closed=True):
        path = QtGui.QPainterPath()
        path.moveTo(*pts[0])
        for x, y in pts[1:]:
            path.lineTo(x, y)
        if closed:
            path.closeSubpath()
        pen = QtGui.QPen(QtGui.QColor(color), width)
        pen.setCosmetic(True)
        if dash:
            pen.setStyle(QtCore.Qt.DashLine)
        it = self.view.scene().addPath(path, pen, QtGui.QBrush(QtGui.QColor(fill)) if fill else QtGui.QBrush())
        it.setZValue(6)
        self.ov_wa.append(it)

    def _wa_toggled(self, on):
        self.lbl_wa.setVisible(on)
        self.wa_ctx = None                                       # doc lai cau hinh / intrinsics moi lan bat
        if not on:
            self._clear_wa()
            self.lbl_wa.setText('')
            return
        if self.live is None and self.img is not None:
            self._wa_draw(self.img)
        elif self.live is None:
            self.lbl_wa.setText('Chụp / mở ảnh hoặc bật xem trực tiếp để vẽ vùng làm việc.')

    def _wa_draw(self, img, keep_old=False):
        """Tim ga trong anh, ve vung lam viec (pixel anh, da tinh meo ong kinh). keep_old: giu lop cu neu khung nay khong tim thay."""
        if not self.cb_wa.isChecked() or img is None:
            return
        from robot.cam2 import plate as pl
        try:
            if self.wa_ctx is None:
                pc = pl.load_plate_cfg()
                self.wa_ctx = (pc, pl.load_intrinsics(), pl.work_polys(pc))
            pc, intr, pg = self.wa_ctx
            res = pl.find_plate(img, intr, pc)
            proj, srcn = pl.projector(res)
        except Exception as e:                                   # noqa: BLE001
            self._clear_wa()
            self.lbl_wa.setText(f'Vùng làm việc: lỗi {type(e).__name__}: {e}')
            self.lbl_wa.setStyleSheet(f'color:{RED}')
            return
        if proj is None:
            if not (keep_old and self.ov_wa):
                self._clear_wa()
            self.lbl_wa.setText(f'Không vẽ được vùng làm việc: {res.msg}' + (' (đang giữ hình cũ)' if keep_old and self.ov_wa else ''))
            self.lbl_wa.setStyleSheet(f'color:{AMBER}; font-weight:bold')
            return
        self._clear_wa()
        if res.ok and res.corners_px is not None:
            self._wa_path(res.corners_px.tolist(), '#e040fb', 2)
        if len(pg['area']):
            self._wa_path(proj(pl.densify(pg['area'])).tolist(), '#1b8f1b', 3, fill=QtGui.QColor(60, 200, 60, 80))
        if pg.get('inner') is not None and len(pg['inner']):
            self._wa_path(proj(pl.densify(pg['inner'], 3.0)).tolist(), '#ff9800', 2, dash=True)
        for k, (x, y) in enumerate(pg['suggest']):
            sq = [[x - 19, y - 19], [x + 19, y - 19], [x + 19, y + 19], [x - 19, y + 19]]
            self._wa_path(proj(pl.densify(sq, 4)).tolist(), '#1565c0', 2)
            c = proj([[x, y]])[0]
            t = self.view.scene().addSimpleText(str(k))
            t.setBrush(QtGui.QColor('#1565c0'))
            fnt = t.font()
            fnt.setBold(True)
            fnt.setPointSize(14)
            t.setFont(fnt)
            t.setPos(c[0] + 20, c[1] - 40)
            t.setZValue(6)
            self.ov_wa.append(t)
        if srcn == 'calib':
            txt = 'Vùng làm việc theo HIỆU CHUẨN robot–camera (bước 4).'
        else:
            txt = (f'Vùng làm việc ƯỚC LƯỢNG theo gá (giả định gá đúng vị trí CAD) · kẹp tím {res.purple}/4 · '
                   f'cam cao {res.cam_height_mm:.0f} mm trên mặt gá · nghiêng {res.tilt_deg:.1f}° · {res.mm_per_px:.2f} mm/px · '
                   f'khớp {res.fit_px:.1f} px')
        if res.msg and srcn == 'calib':
            txt += f' · gá: {res.msg}'
        self.lbl_wa.setText('▦ ' + txt)
        self.lbl_wa.setStyleSheet(f'color:{GREEN}')

    def _overlay(self):
        self._clear_ov()
        if self.img is None:
            return
        done = {p['id'] for p in self.pairs}
        for i, (u, v) in self.detected.items():
            if i in self.cc.fixed_ids:
                self._ring(u, v, '#1565c0', label=str(i))
            elif i == self.cur_id and self.stack.currentIndex() == 3:
                self._ring(u, v, '#f9a825', r=22, width=4, label=f'{i} ← chạm')
            else:
                self._ring(u, v, GREEN if i in done or self.stack.currentIndex() != 3 else '#9e9e9e', label=f'{i}{" ✓" if i in done else ""}')
        m = self._model()
        if m is not None and self.stack.currentIndex() == 4:
            for p in self.pairs:
                uv = m.project([[p['x'], p['y'], p['z']]])[0]
                if np.isfinite(uv).all():
                    self._cross(uv[0], uv[1], RED)

    # ================================================================== buoc 0
    def make_sheets(self):
        import cv2  # noqa: F401
        _save_png(PRINT_DIR / 'markers_cham.png', mk.make_sheet(self.cc.touch_ids, self.cc.marker_mm, dict_name=self.cc.dictionary))
        _save_png(PRINT_DIR / 'markers_co_dinh.png', mk.make_sheet(self.cc.fixed_ids, self.cc.marker_mm, dict_name=self.cc.dictionary))
        _save_png(PRINT_DIR / 'charuco.png', mk.charuco_image(self.cc.charuco, dict_name=self.cc.dictionary))
        self.say(f'Đã tạo 3 tờ in trong {PRINT_DIR}')
        QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(str(PRINT_DIR)))

    def save_index(self):
        v = self.sp_idx.value()
        save_camera_index(None if v < 0 else v)
        self.cc = load_cam2()
        self.say(f'Đã lưu camera.index = {self.cc.index} vào cam2_config.yaml')
        self._refresh_state()

    def _lock_status(self):
        c = self.cc
        f = 'tự động' if c.focus is None else f'KHÓA {c.focus:g}'
        e = 'tự động' if c.exposure is None else f'KHÓA {c.exposure:g}'
        self.lbl_lock.setText(f'Camera {c.index if c.index is not None else "chưa chọn"} · nét: <b>{f}</b> · phơi sáng: <b>{e}</b>'
                              '<br>Dời camera / đổi độ cao / đổi đèn → bấm lại "Khóa nét + sáng" rồi làm lại bước 1 trở đi.')

    def _cam_job(self, title, fn):
        """Chay viec mo camera that (dong bo, con tro cho; log day ra o nhat ky)."""
        if QtWidgets.QMessageBox.question(self.win, 'Camera 2', f'{title}: mở camera thật (đóng app Camera Windows trước). Tiếp tục?') \
                != QtWidgets.QMessageBox.Yes:
            return None
        self.cam_ok = True
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)

        def log(m):
            self.say(m)
            QtWidgets.QApplication.processEvents()
        try:
            return fn(log)
        except Exception as e:                                   # noqa: BLE001
            QtWidgets.QMessageBox.warning(self.win, 'Camera 2', f'{type(e).__name__}: {e}')
            return None
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()

    # ---- xem truc tiep
    def toggle_live(self, on):
        if not on:
            self.stop_live()
            return
        if self.live is not None:
            return
        if self.sp_idx.value() < 0:
            QtWidgets.QMessageBox.information(self.win, 'Camera 2', 'Chọn / tìm camera 2 ở bước 0 trước.')
            self._live_btn(False)
            return
        if not self.cam_ok:
            if QtWidgets.QMessageBox.question(self.win, 'Camera 2', f'Mở camera chỉ số {self.sp_idx.value()} để xem trực tiếp?') \
                    != QtWidgets.QMessageBox.Yes:
                self._live_btn(False)
                return
            self.cam_ok = True
        try:
            cc = load_cam2()
            cc.index = self.sp_idx.value()
            self.live = src.LiveCamera(cc)
        except Exception as e:                                   # noqa: BLE001
            self.live = None
            self._live_btn(False)
            QtWidgets.QMessageBox.warning(self.win, 'Camera 2', f'{type(e).__name__}: {e}')
            return
        self.live_n, self.live_k = -1, 0
        self.b_live.setText('■ Dừng xem trực tiếp')
        self.t_live.start(50)
        f = 'tự động' if cc.focus is None else f'khóa {cc.focus:g}'
        e = 'tự động' if cc.exposure is None else f'khóa {cc.exposure:g}'
        self.say(f'Xem trực tiếp camera {cc.index} · nét {f} · phơi sáng {e}.')

    def _live_btn(self, on):
        self.b_live.blockSignals(True)
        self.b_live.setChecked(on)
        self.b_live.blockSignals(False)
        self.b_live.setText('■ Dừng xem trực tiếp' if on else '▶ Xem trực tiếp')

    def stop_live(self, msg='', restore=True):
        self.t_live.stop()
        lv, self.live = self.live, None
        if lv is None:
            return
        lv.stop()
        self._live_btn(False)
        if msg:
            self.say(msg)
        self._clear_ov()
        self._clear_wa()
        if not restore:
            return
        if self.img is not None:                                 # tra lai anh tinh (dung de tim marker / bam chon)
            self.view.set_image(self.img)
            self._set_img_label()
            self._overlay()
            self._wa_draw(self.img)
        else:
            self.lbl_img.setText('Chưa có ảnh')

    def _live_tick(self):
        lv = self.live
        if lv is None:
            return
        if not lv.running:
            err = lv.error
            self.stop_live()
            self.say(f'Xem trực tiếp dừng: {err}')
            return
        if not self.view.isVisible():                           # roi tab: nha camera cho viec khac (vd. tab khoan)
            self.stop_live('Đã tắt xem trực tiếp (rời tab Camera 2).')
            return
        f, n = lv.latest()
        if f is None or n == self.live_n:
            return
        first = self.live_n < 0
        self.live_n = n
        h, w = f.shape[:2]
        qi = QtGui.QImage(np.ascontiguousarray(f).data, w, h, 3 * w, QtGui.QImage.Format_BGR888).copy()
        self.view.pix.setPixmap(QtGui.QPixmap.fromImage(qi))
        if first or self.view.scene().sceneRect().size() != QtCore.QSizeF(w, h):
            self.view.scene().setSceneRect(0, 0, w, h)
            self.view.fitInView(self.view.pix, QtCore.Qt.KeepAspectRatio)
        self.live_k += 1
        if self.live_k % 3 == 1:                                 # tim marker 1/3 so khung (do nang may)
            det = mk.detect(f, self.cc.dictionary)
            self._clear_ov()
            for i, (u, v) in det.items():
                col = '#1565c0' if i in self.cc.fixed_ids else GREEN if i in self.cc.touch_ids else '#9e9e9e'
                self._ring(u, v, col, label=str(i))
            sh = src.sharpness(f, self.cc.dictionary)[0]
            self.lbl_img.setText(f'● TRỰC TIẾP · {w}x{h} · {len(det)} marker {sorted(det)} · nét {sh:.0f}')
            self.lbl_img.setStyleSheet('color:#c62828; font-weight:bold')
        if self.cb_wa.isChecked() and self.live_k % 10 == 2:      # tim ga ~2 lan/giay (~60 ms moi lan)
            self._wa_draw(f, keep_old=True)

    def find_cam(self):
        self.stop_live()
        r = self._cam_job('Tự tìm camera', lambda log: src.find_camera(load_cam2(), log=log))
        if r is None:
            return
        best, _ = r
        if best is None:
            self.say('Không camera nào thấy marker chạm / cố định: đặt tờ marker vào khung hình rồi thử lại.')
            return
        save_camera_keys({'index': best})
        self.cc = load_cam2()
        self.sp_idx.setValue(best)
        self._lock_status()
        self.say(f'Camera 2 = chỉ số {best} (đã lưu).')
        self.grab()

    def lock_cam(self):
        if self.sp_idx.value() < 0:
            QtWidgets.QMessageBox.information(self.win, 'Camera 2', 'Chọn / tìm camera trước.')
            return
        self.stop_live()
        cc = load_cam2()
        cc.index = self.sp_idx.value()
        r = self._cam_job('Khóa nét + sáng', lambda log: src.auto_lock(cc, log=log))
        if r is None:
            return
        if r['markers'] < 2:
            self.say('Cảnh báo: thấy ít marker, độ nét đo trên giữa ảnh. Nên đặt tờ marker trên mặt gá rồi làm lại.')
        save_camera_keys({'index': cc.index, 'focus': r['focus'], 'exposure': r['exposure']})
        self.cc = load_cam2()
        self._lock_status()
        self.say(f"Đã khóa: focus {r['focus']} (nét {r['sharp']:.0f}; tự động {r['sharp_auto']:.0f}), phơi sáng {r['exposure']}.")
        self.grab()

    def unlock_cam(self):
        save_camera_keys({'focus': None, 'exposure': None})
        self.cc = load_cam2()
        self._lock_status()
        self.say('Nét / phơi sáng về tự động.')

    # ================================================================== buoc 1
    def _charuco_files(self):
        return sorted(CHARUCO_DIR.glob('*.png'))

    def _p1_status(self):
        n = len(self._charuco_files())
        it = _load(INTR, None)
        s = f'Ảnh bàn cờ đã lưu: <b>{n}</b> (cần ≥ 15)'
        if it:
            s += (f'<br>Ống kính đã tính: rms <b>{it["rms"]:.3f} px</b> '
                  f'{"<b style=color:%s>ĐẠT</b>" % GREEN if it["rms"] < 0.5 else "<b style=color:%s>CHƯA ĐẠT</b>" % RED}'
                  f' · fx {it["K"][0][0]:.1f} · {it["n"]} ảnh · {it["W"]}x{it["H"]}')
        else:
            s += '<br>Chưa tính ống kính.'
        self.lbl_p1.setText(s)

    def _charuco_add(self, img):
        board = mk.charuco_board(self.cc.charuco, self.cc.dictionary)
        corners, ids, stray = mk.charuco_corners(img, board, self.cc.dictionary)
        n = 0 if ids is None else len(ids)
        self._set_image(img, self.kind or 'file')
        if n < 8:
            self.say(f'Ảnh bị bỏ: chỉ thấy {n} góc ô cờ (cần ≥ 8). Bàn cờ phải nằm trọn trong ảnh, phẳng, không bị che, không lóa.')
            return False
        for c in corners.reshape(-1, 2):
            self._cross(c[0], c[1], GREEN, 4)
        k = len(self._charuco_files()) + 1
        _save_png(CHARUCO_DIR / f'{k:03d}.png', img)
        self.say(f'Ảnh bàn cờ {k}: {n} góc → lưu' + (f' (bỏ qua {stray} marker rời trùng số với bàn cờ)' if stray else ''))
        return True

    def charuco_grab(self):
        if self.grab():
            self._charuco_add(self.img)
            self._p1_status()

    def charuco_files(self):
        fns, _ = QtWidgets.QFileDialog.getOpenFileNames(self.win, 'Ảnh bàn cờ', str(CALIB_DIR), 'Ảnh (*.png *.jpg *.jpeg *.bmp)')
        for fn in fns:
            self.kind = 'file'
            self._charuco_add(src.read_file(fn))
        self._p1_status()

    def charuco_clear(self):
        fs = self._charuco_files()
        if fs and QtWidgets.QMessageBox.question(self.win, 'Xóa', f'Xóa {len(fs)} ảnh bàn cờ đã lưu?') == QtWidgets.QMessageBox.Yes:
            for f in fs:
                f.unlink()
            self._p1_status()

    def charuco_solve(self):
        fs = self._charuco_files()
        try:
            K, dist, rms, n, size = cal.intrinsics_charuco([src.read_file(f) for f in fs], self.cc)
        except Exception as e:                                   # noqa: BLE001
            QtWidgets.QMessageBox.warning(self.win, 'Ống kính', str(e))
            return
        _dump(INTR, dict(K=K.tolist(), dist=dist.tolist(), rms=rms, n=n, W=size[0], H=size[1], files=len(fs)))
        self.say(f'Ống kính: rms {rms:.3f} px, {n}/{len(fs)} ảnh')
        self._p1_status()
        self._refresh_state()

    # ================================================================== buoc 2
    def detect(self):
        if not self._need_img():
            return
        found = mk.detect(self.img, self.cc.dictionary)
        self.detected = {int(k): tuple(map(float, v)) for k, v in found.items()}
        _dump(self.f('detected'), {str(k): v for k, v in sorted(self.detected.items())})
        _save_png(CALIB_DIR / ('markers_anh_tap.png' if self.mode == 'tap' else 'markers_anh.png'), self.img)
        miss_t = [i for i in self.cc.touch_ids if i not in found]
        miss_f = [i for i in self.cc.fixed_ids if i not in found]
        ok = not miss_t
        self.lbl_p2.setText(f'Thấy <b>{len(found)}</b> marker. Marker chạm thiếu: <b style="color:{RED if miss_t else GREEN}">{miss_t or "không"}</b>'
                            f' · cố định thiếu: <b style="color:{AMBER if miss_f else GREEN}">{miss_f or "không"}</b>'
                            + ('<br><b style="color:%s">ĐỦ – sang bước 3</b>' % GREEN if ok else '<br>Dán lại / chỉnh đèn rồi chụp lại.'))
        self.say(f'Tìm marker: {len(found)} (thiếu chạm {miss_t}, cố định {miss_f})')
        self.cur_id = None
        self._fill_pairs()
        self._overlay()
        self._refresh_state()

    # ================================================================== buoc 3
    def _todo(self):
        return [i for i in self.cc.touch_ids if i in self.detected]

    def select_id(self, i):
        self.cur_id = i
        p = next((q for q in self.pairs if q['id'] == i), None)
        if p:
            self.sp_x.setValue(p['x'])
            self.sp_y.setValue(p['y'])
            self.sp_z.setValue(p['z_read'])
            self.sp_pin.setValue(p['pin'])
        self.lbl_cur.setText(f'Đang chạm marker id {i}' + ('  (đã có cặp – ghi lại sẽ thay)' if p else ''))
        self._overlay()

    def next_id(self):
        todo = self._todo()
        if not todo:
            self.lbl_cur.setText('Chưa có marker: làm bước 2 trước')
            return
        done = {p['id'] for p in self.pairs}
        rest = [i for i in todo if i not in done]
        if self.cur_id in todo and rest:
            after = [i for i in rest if i > self.cur_id]
            nxt = after[0] if after else rest[0]
        else:
            nxt = rest[0] if rest else todo[0]
        self.select_id(nxt)
        if not rest:
            self.lbl_cur.setText(f'Đã ghi đủ {len(done)} cặp → sang bước 4 (Tính)')

    def goto_jog(self):
        tabs = getattr(self.win, 'tabs', None)
        jp = getattr(getattr(self.win, 'pulse', None), 'jogp', None)
        if tabs is None or jp is None:
            return
        for k in range(tabs.count()):
            if tabs.tabText(k) == 'VẬN HÀNH':
                tabs.setCurrentIndex(k)
                inner = tabs.widget(k).findChildren(QtWidgets.QTabWidget)
                for t in inner:
                    for j in range(t.count()):
                        if 'JOG' in t.tabText(j):
                            t.setCurrentIndex(j)
                break

    def take_jog(self):
        jp = getattr(getattr(self.win, 'pulse', None), 'jogp', None)
        lp = getattr(jp, 'last_point', None) if jp is not None else None
        if not lp:
            QtWidgets.QMessageBox.information(self.win, 'JOG', 'Chưa đọc điểm nào ở tab JOG (bấm "Đọc điểm" ở VẬN HÀNH › JOG).')
            return
        age = time.time() - lp['t']
        if 'thật' not in lp['src'] and self.kind == 'real':
            QtWidgets.QMessageBox.warning(self.win, 'JOG', f'Điểm vừa đọc là từ "{lp["src"]}", không phải PLC thật. Bật PLC thật ở JOG rồi đọc lại.')
        x, y, z = lp['p']
        self.sp_x.setValue(x)
        self.sp_y.setValue(y)
        self.sp_z.setValue(z)
        self.say(f'Lấy điểm JOG ({lp["src"]}, {age:.0f} s trước): {x:.2f}, {y:.2f}, {z:.2f}')

    def paste(self):
        t = QtWidgets.QApplication.clipboard().text()
        try:
            x, y, z = [float(a) for a in t.replace(';', ',').split(',')[:3]]
        except ValueError:
            QtWidgets.QMessageBox.information(self.win, 'Clipboard', f'Không đọc được "x, y, z" từ clipboard: {t[:60]!r}')
            return
        self.sp_x.setValue(x)
        self.sp_y.setValue(y)
        self.sp_z.setValue(z)

    def record(self):
        i = self.cur_id
        if i is None or i not in self.detected:
            QtWidgets.QMessageBox.information(self.win, 'Ghi cặp', 'Chưa chọn marker (làm bước 2, rồi chọn id trong bảng).')
            return
        if self.sp_x.value() == 0 and self.sp_y.value() == 0:
            QtWidgets.QMessageBox.information(self.win, 'Ghi cặp', 'Chưa có X, Y: lấy điểm từ JOG hoặc gõ tay.')
            return
        u, v = self.detected[i]
        p = dict(id=i, u=u, v=v, x=self.sp_x.value(), y=self.sp_y.value(), z=self.sp_z.value() - self.sp_pin.value(),
                 z_read=self.sp_z.value(), pin=self.sp_pin.value())
        self.pairs = sorted([q for q in self.pairs if q['id'] != i] + [p], key=lambda q: q['id'])
        _dump(self.f('pairs'), self.pairs)
        self.say(f'Ghi cặp id {i}: px ({u:.1f}, {v:.1f}) ↔ đầu chốt ({p["x"]:.2f}, {p["y"]:.2f}, {p["z"]:.2f})')
        self._fill_pairs()
        self._refresh_state()
        self.next_id()

    def drop_pair(self):
        r = self.tb.currentRow()
        if r < 0:
            return
        i = int(self.tb.item(r, 0).text())
        self.pairs = [q for q in self.pairs if q['id'] != i]
        _dump(self.f('pairs'), self.pairs)
        self._fill_pairs()
        self._refresh_state()
        self._overlay()

    def _fill_pairs(self):
        if not hasattr(self, 'tb'):
            return
        ids = sorted(set(self._todo()) | {p['id'] for p in self.pairs})
        by = {p['id']: p for p in self.pairs}
        self.tb.setRowCount(len(ids))
        for r, i in enumerate(ids):
            p = by.get(i)
            uv = self.detected.get(i, (p['u'], p['v']) if p else (np.nan, np.nan))
            e = self.errs.get(i)
            vals = [str(i), f'{uv[0]:.1f}', f'{uv[1]:.1f}'] + ([f'{p["x"]:.2f}', f'{p["y"]:.2f}', f'{p["z_read"]:.2f}', f'{p["pin"]:g}', f'{p["z"]:.2f}']
                                                            if p else ['–'] * 5) + ['' if e is None else f'{e[0]:.2f}{" (kiểm tra)" if e[1] else ""}']
            for c, t in enumerate(vals):
                it = QtWidgets.QTableWidgetItem(t)
                if c == 8 and e is not None:
                    it.setForeground(QtGui.QColor(RED if e[0] > self.cc.max_error_mm else GREEN))
                if p is None:
                    it.setForeground(QtGui.QColor('#999'))
                self.tb.setItem(r, c, it)
        n = len(self.pairs)
        self.lbl_p3.setText(f'<b>{n}</b> cặp đã ghi (cần ≥ 6; nên 12 để có điểm kiểm tra)'
                            + (' · <b style="color:%s">CHẾ ĐỘ TẬP (pairs_tap.json)</b>' % AMBER if self.mode == 'tap' else ''))

    # ================================================================== buoc 4
    def _model(self):
        """Mo hinh cua che do hien tai (file *_tap.json khi tap). Ban KHONG DAT vua tinh: giu trong bo nho de ve, khong cai dat."""
        if getattr(self, 'm_fail', None) is not None:
            return self.m_fail
        p = self.f('calib')
        try:
            return CameraModel.load(p) if p.exists() else None
        except Exception:                                        # noqa: BLE001
            return None

    def solve(self):
        if len(self.pairs) < 6:
            QtWidgets.QMessageBox.information(self.win, 'Tính', f'Mới có {len(self.pairs)} cặp, cần ≥ 6.')
            return
        practice = self.mode == 'tap'
        it = _load(INTR, None)
        if it and not practice:
            K, dist, W, H = it['K'], it['dist'], it['W'], it['H']
            note = 'ống kính đã hiệu chuẩn'
        else:
            s = CameraModel.from_sim()
            K, dist, W, H = s.K, None, s.W, s.H
            note = 'ống kính GIẢ LẬP' + (' (ảnh tập)' if practice else ' – CHƯA làm bước 1, sai số sẽ lớn')
        if self.img is not None and (self.img.shape[1], self.img.shape[0]) != (int(W), int(H)):
            self.say(f'CẢNH BÁO: ảnh {self.img.shape[1]}x{self.img.shape[0]} khác ống kính {W}x{H}')
        try:
            m, rep = cal.solve_extrinsics(self.pairs, K, dist, W, H, self.cc)
        except Exception as e:                                   # noqa: BLE001
            QtWidgets.QMessageBox.warning(self.win, 'Tính', str(e))
            return
        m.info['practice'] = practice
        ok = rep['pass']
        self.m_fail = None
        if practice:
            m.source = 'practice'                                # tab Khoan coi nhu CHUA hieu chuan, chay that bi tu choi
            m.save(self.f('calib'))
            where = self.f('calib').name
        elif ok:
            old = _load(CALIB_JSON, None)
            if old:
                _dump(PREV_JSON, old)
            m.save()
            where = CALIB_JSON.name
        else:                                                    # KHONG DAT: khong cai dat, giu ban dang dung
            m.save(CALIB_DIR / 'cam2_calib_khongdat.json')
            self.m_fail = m
            where = 'cam2_calib_khongdat.json (KHÔNG cài đặt, giữ bản đang dùng)'
        self.errs = {}
        hold = set(rep['holdout'])
        for k, p in enumerate(self.pairs):
            xy = m.to_robot(np.array([[p['u'], p['v']]]), p['z'], trim=False)[0]
            self.errs[p['id']] = (float(np.hypot(*(xy - [p['x'], p['y']]))), k in hold)
        hm = rep['holdout_mm']
        self.lbl_p4.setText(
            f'<span style="font-size:16px; color:{GREEN if ok else RED}"><b>{"ĐẠT" if ok else "KHÔNG ĐẠT"}</b></span>'
            + (' <b style="color:%s">(ẢNH TẬP – không dùng để khoan)</b>' % AMBER if practice else '') + '<br>'
            f'{rep["n"]} cặp · dùng tính {len(rep["fit"])} · loại {[self.pairs[k]["id"] for k in rep["outliers"]] or "không"} · '
            f'giữ kiểm tra id {[self.pairs[k]["id"] for k in rep["holdout"]]}<br>'
            f'Sai số chiếu lại {rep["reproj_px"]:.2f} px · khớp max {rep["fit_mm"]["max"]:.2f} mm<br>'
            + (f'<b>Kiểm tra: rms {hm["rms"]:.2f} mm · max {hm["max"]:.2f} mm</b> (ngưỡng {self.cc.max_error_mm:g})<br>' if hm else
               'Không có điểm kiểm tra (cần ≥ 9 cặp)<br>')
            + self._model_line(rep)
            + f'Mặt gá z {rep["plate_z"]:.2f} mm · {rep["mm_per_px"]:.2f} mm/px · bù affine {"có" if rep["affine"] else "không"} · {note}'
            + f'<br>Lưu: {where}')
        self.say(f'Tính: {"ĐẠT" if ok else "KHÔNG ĐẠT"}, kiểm tra max {hm["max"] if hm else float("nan"):.2f} mm → {where}')
        self.sp_vz.setValue(rep['plate_z'])
        self._fill_pairs()
        self._overlay()
        self._refresh_state()
        if ok and not practice:
            self._reload_drill()

    @staticmethod
    def _model_line(rep):
        """Dong so sanh 2 mo hinh: PHANG (homography mat ga + thi sai) va KHONG GIAN (PnP)."""
        def hm(r):
            h = r.get('holdout_mm') or r.get('fit_mm')
            return f'{h["max"]:.2f}' if h else '?'
        txt = 'Mô hình: <b>' + ('PHẲNG (homography mặt gá + thị sai)' if rep.get('model') == 'plane' else 'KHÔNG GIAN (PnP)') + '</b>'
        if 'plane' in rep and 'pose' in rep:
            txt += f' · kiểm tra max: phẳng {hm(rep["plane"])} / không gian {hm(rep["pose"])} mm'
        if rep.get('model') == 'plane':
            txt += f' · camera cao {rep.get("cam_height_mm", float("nan")):.0f} mm trên mặt gá'
            if rep.get('mirror'):
                txt += (' · <b style="color:#ef6c00">hệ X robot bị GƯƠNG so với camera</b> '
                        '(kiểm tra chiều trục X / J1 của robot)')
        elif rep.get('plane_error'):
            txt += f' · phẳng lỗi: {rep["plane_error"]}'
        return txt + '<br>'

    def _reload_drill(self):
        dp = getattr(self.win, 'drillp', None)
        if dp is not None:
            try:
                dp.reload_model()
                dp._draw_region()
                dp.refresh()
            except Exception as e:                               # noqa: BLE001
                self.say(f'Tab Khoan chưa nạp lại được: {e}')

    def restore(self):
        if not PREV_JSON.exists():
            QtWidgets.QMessageBox.information(self.win, 'Khôi phục', 'Không có bản trước.')
            return
        cur = _load(CALIB_JSON, None)
        prev = _load(PREV_JSON, None)
        _dump(CALIB_JSON, prev)
        if cur:
            _dump(PREV_JSON, cur)
        self.m_fail = None
        self.say('Đã khôi phục bản hiệu chuẩn trước (bản vừa rồi đổi chỗ sang cam2_calib_truoc.json)')
        self._refresh_state()
        self._reload_drill()

    # ================================================================== buoc 5
    def drift_ref(self):
        p = self.f('calib')
        if not p.exists() or self.m_fail is not None or not self._need_img():
            QtWidgets.QMessageBox.information(self.win, 'Mốc trôi', 'Cần hiệu chuẩn ĐẠT (bước 4) và có ảnh.')
            return
        m = CameraModel.load(p)
        ref = cal.drift_reference(m, self.img, self.cc)
        m.save(p)
        self.lbl_p5.setText(f'Đã lưu mốc trôi: {len(ref)}/{len(self.cc.fixed_ids)} marker cố định {sorted(int(k) for k in ref)}')
        self.say(self.lbl_p5.text())
        self._refresh_state()

    def drift_check(self):
        m = self._model()
        if m is None or not self._need_img():
            return
        try:
            vec, miss, inf = cal.drift_vectors(m, self.img, self.cc)
        except ValueError as e:
            QtWidgets.QMessageBox.information(self.win, 'Trôi', str(e))
            return
        dmax = max((float(np.hypot(*d)) for d in vec.values()), default=float('nan'))
        lim, few = self.cc.drift_max_mm, len(vec) < 2
        ok = dmax <= lim and not few
        if not vec:
            head = 'KHÔNG THẤY marker cố định nào → không kiểm tra được'
        elif inf['swap']:
            head = 'MARKER DÁN NHẦM GÓC → số lệch bên dưới không phải do camera'
        elif ok:
            head = 'OK – trôi trong ngưỡng cho phép'
        elif few and dmax <= lim:
            head = 'CHỈ THẤY 1 marker → chưa đủ để kết luận'
        elif inf['resid'] > lim:
            head = 'CÁC MARKER LỆCH KHÔNG ĐỀU → có marker bị dán lại / bong; làm lại bước 2–5'
        else:
            head = 'CAMERA HOẶC GÁ BỊ XÊ DỊCH → làm lại bước 2–5'
        rows = ''.join(f'<br>id {k}: dX {d[0]:+.2f} · dY {d[1]:+.2f} · tổng {np.hypot(*d):.2f} mm'
                       + (f' (đang nằm ở góc của id {inf["swap"][k]})' if k in inf['swap'] else '') for k, d in sorted(vec.items()))
        avg = ''
        if vec and not inf['swap']:
            avg = f'dX {inf["mean"][0]:+.2f} · dY {inf["mean"][1]:+.2f} mm' + (f' · xoay {inf["rot_deg"]:+.2f}°' if np.isfinite(inf['rot_deg']) else '')
        self.lbl_p5.setText(f'<b style="color:{GREEN if ok else RED}">{head}</b>'
                            f' (max {dmax:.2f} mm, ngưỡng {self.cc.drift_max_mm:g})' + (f'<br><b>Trung bình: {avg}</b>' if avg else '') + rows
                            + (f'<br>không thấy: {miss}' if miss else '') + '<br><small>Trục robot; dấu = vị trí hiện tại trừ mốc.</small>')
        self.say(f'Kiểm tra trôi: max {dmax:.2f} mm' + (f' ({avg})' if avg else '') + (' – marker dán nhầm góc' if inf['swap'] else ''))

    def _clicked(self, sx, sy):
        if self.stack.currentIndex() != 5 or self.img is None:
            return
        m = self._model()
        if m is None:
            self.lbl_p5.setText('Chưa hiệu chuẩn (bước 4).')
            return
        uv = np.array([[sx - 0.5, sy - 0.5]])
        x, y = m.to_robot(uv, self.sp_vz.value(), trim=False)[0]
        self._overlay()
        self._cross(uv[0, 0], uv[0, 1], '#ff00ff', 10)
        self.lbl_p5.setText(f'Điểm bấm u {uv[0, 0]:.1f}, v {uv[0, 1]:.1f} → <b>X {x:.2f}  Y {y:.2f} mm</b> trên z {self.sp_vz.value():g}. '
                            'JOG chốt tới X, Y này để đối chiếu.')
