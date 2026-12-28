"""Khoan (1 class, 2 ban - GD3 2026-12-25): mode='real' = VAN HANH > Khoan (chi camera 2 that, chi chay THAT);
mode='sim' = MO PHONG > Khoan tu dong (anh + mo hinh camera GIA LAP, PLC gia, file job rieng, khong dung toi cau hinh / trang thai that).
Ca hai cung dung tools/drill_run.py va cung kiem tra job. Chon diem khoan tren anh camera 2 bang cach KEO THA icon mui (tron / vuong / tam giac / sao = G1..G4),
xem pixel (u, v) va toa do robot (X, Y) tung diem, chon do sau (hop thoai ve mui nho ra khoi kep), vat lieu -> n, F;
chinh tay camera 2 (dich x y, xoay z; chi ban that).

GUI chi la ban phim: drill_run tu kiem override_max, D325 = 3, chay thu PLC gia, precheck PLC; cau hoi 'yes' do cong chay that
tra loi (gui/real_gate.py, GD2 2026-12-24).
Pixel: quy uoc OpenCV (tam pixel = so nguyen); toa do scene Qt = u + 0.5.
"""
from dataclasses import replace
from pathlib import Path

import numpy as np
from qtpy import QtCore, QtGui, QtWidgets

from gui.proc_console import ProcConsole, free_plc_for_cli, guard_step_box, plc_blocked
from gui.tighten_info import TightenInfo
from robot.config import N_SLOT
from robot.cam2 import drill as dr
from robot.cam2.config import CAM2_YAML, Trim, load_cam2, load_drill, save_trim
from robot.cam2.model import CameraModel, load_model

ROOT = Path(__file__).resolve().parents[1]
TOOL = ROOT / 'tools' / 'drill_run.py'
JOB_FILE = ROOT / 'jobs' / 'cam2_job.json'
JOB_FILE_SIM = ROOT / 'jobs' / 'cam2_sim_job.json'          # ban mo phong: khong ghi de job that
OVR_MAX_GUI = 0.45      # 2026-12-28 nguoi van hanh yeu cau nang tran 0.35 -> 0.45 (= override_max); mac dinh van 0.35
OVR_DEFAULT_GUI = 0.35
MIME = 'application/x-thuanman-drillicon'
COLORS = {1: '#1565c0', 2: '#2e7d32', 3: '#ef6c00', 4: '#ad1457'}
ICON_BY_SLOT = {1: 'circle', 2: 'square', 3: 'triangle'}


# ------------------------------------------------------------------ ve icon ----
def icon_path(icon, r):
    p = QtGui.QPainterPath()
    if icon == 'circle':
        p.addEllipse(QtCore.QPointF(0, 0), r, r)
    elif icon == 'square':
        p.addRect(-r * 0.85, -r * 0.85, 1.7 * r, 1.7 * r)
    elif icon == 'triangle':
        p.addPolygon(QtGui.QPolygonF([QtCore.QPointF(0, -r), QtCore.QPointF(r * 0.95, r * 0.7), QtCore.QPointF(-r * 0.95, r * 0.7)]))
        p.closeSubpath()
    else:
        pts = []
        for k in range(10):
            a = -np.pi / 2 + k * np.pi / 5
            rr = r if k % 2 == 0 else r * 0.45
            pts.append(QtCore.QPointF(rr * np.cos(a), rr * np.sin(a)))
        p.addPolygon(QtGui.QPolygonF(pts))
        p.closeSubpath()
    return p


def icon_pixmap(slot, size=34):
    pm = QtGui.QPixmap(size, size)
    pm.fill(QtCore.Qt.transparent)
    qp = QtGui.QPainter(pm)
    qp.setRenderHint(QtGui.QPainter.Antialiasing)
    qp.translate(size / 2, size / 2)
    qp.setPen(QtGui.QPen(QtGui.QColor('white'), 2))
    qp.setBrush(QtGui.QColor(COLORS[slot]))
    qp.drawPath(icon_path(ICON_BY_SLOT[slot], size * 0.42))
    qp.end()
    return pm


class IconSource(QtWidgets.QLabel):
    """O trong bang icon: bam giu + keo tha len anh."""

    def __init__(self, slot, text):
        super().__init__()
        self.slot = slot
        self.setPixmap(icon_pixmap(slot))
        self.setToolTip(text + '\nKéo thả lên ảnh camera 2 để thêm điểm khoan')
        self.setCursor(QtCore.Qt.OpenHandCursor)

    def mousePressEvent(self, e):
        if e.button() != QtCore.Qt.LeftButton:
            return
        md = QtCore.QMimeData()
        md.setData(MIME, str(self.slot).encode())
        drag = QtGui.QDrag(self)
        drag.setMimeData(md)
        drag.setPixmap(self.pixmap())
        drag.setHotSpot(QtCore.QPoint(17, 17))
        drag.exec(QtCore.Qt.CopyAction)


class PointItem(QtWidgets.QGraphicsObject):
    moved = QtCore.Signal(object)

    def __init__(self, slot, num):
        super().__init__()
        self.slot, self.num, self.bad = slot, num, False
        self.setFlags(QtWidgets.QGraphicsItem.ItemIsMovable | QtWidgets.QGraphicsItem.ItemIsSelectable
                      | QtWidgets.QGraphicsItem.ItemSendsGeometryChanges | QtWidgets.QGraphicsItem.ItemIgnoresTransformations)
        self.setCursor(QtCore.Qt.SizeAllCursor)
        self.setZValue(10)

    def boundingRect(self):
        return QtCore.QRectF(-16, -16, 50, 32)

    def paint(self, qp, *_):
        qp.setRenderHint(QtGui.QPainter.Antialiasing)
        sel = self.isSelected()
        qp.setPen(QtGui.QPen(QtGui.QColor('#ffeb3b' if sel else ('#ff1744' if self.bad else 'white')), 3 if sel else 2))
        c = QtGui.QColor(COLORS[self.slot])
        c.setAlpha(170)
        qp.setBrush(c)
        qp.drawPath(icon_path(ICON_BY_SLOT[self.slot], 11))
        qp.setPen(QtGui.QPen(QtGui.QColor('black'), 1))
        qp.drawLine(-3, 0, 3, 0)
        qp.drawLine(0, -3, 0, 3)
        f = qp.font()
        f.setBold(True)
        f.setPointSize(9)
        qp.setFont(f)
        qp.setPen(QtGui.QColor('#ff1744' if self.bad else '#ffffff'))
        qp.drawText(QtCore.QPointF(13, -4), str(self.num))

    def itemChange(self, change, value):
        if change == QtWidgets.QGraphicsItem.ItemPositionHasChanged:
            self.moved.emit(self)
        return super().itemChange(change, value)


class ImageView(QtWidgets.QGraphicsView):
    dropped = QtCore.Signal(int, float, float)          # slot, scene x, scene y
    hover = QtCore.Signal(float, float)
    menu = QtCore.Signal(object, QtCore.QPoint)         # PointItem hoac None, vi tri man hinh

    def __init__(self):
        super().__init__()
        self.setScene(QtWidgets.QGraphicsScene(self))
        self.setAcceptDrops(True)
        self.setMouseTracking(True)
        self.setRenderHint(QtGui.QPainter.SmoothPixmapTransform)
        self.setDragMode(QtWidgets.QGraphicsView.RubberBandDrag)
        self.setTransformationAnchor(QtWidgets.QGraphicsView.AnchorUnderMouse)
        self.setMinimumSize(240, 180)
        self.pix = self.scene().addPixmap(QtGui.QPixmap())

    def set_image(self, bgr):
        h, w = bgr.shape[:2]
        img = QtGui.QImage(np.ascontiguousarray(bgr).data, w, h, 3 * w, QtGui.QImage.Format_BGR888).copy()
        self.pix.setPixmap(QtGui.QPixmap.fromImage(img))
        self.scene().setSceneRect(0, 0, w, h)
        self.fitInView(self.pix, QtCore.Qt.KeepAspectRatio)

    def wheelEvent(self, e):
        k = 1.2 if e.angleDelta().y() > 0 else 1 / 1.2
        self.scale(k, k)

    def dragEnterEvent(self, e):
        if e.mimeData().hasFormat(MIME):
            e.acceptProposedAction()
        else:
            super().dragEnterEvent(e)

    def dragMoveEvent(self, e):
        if e.mimeData().hasFormat(MIME):
            e.acceptProposedAction()
        else:
            super().dragMoveEvent(e)

    def dropEvent(self, e):
        if not e.mimeData().hasFormat(MIME):
            return super().dropEvent(e)
        pos = e.position().toPoint() if hasattr(e, 'position') else e.pos()
        p = self.mapToScene(pos)
        self.dropped.emit(int(bytes(e.mimeData().data(MIME)).decode()), p.x(), p.y())
        e.acceptProposedAction()

    def mouseMoveEvent(self, e):
        p = self.mapToScene(e.pos())
        self.hover.emit(p.x(), p.y())
        super().mouseMoveEvent(e)

    def contextMenuEvent(self, e):
        it = self.itemAt(e.pos())
        self.menu.emit(it if isinstance(it, PointItem) else None, e.globalPos())


# ------------------------------------------------------------------ hop thoai do sau ----
class DepthDrawing(QtWidgets.QWidget):
    """So do mat cat: kep ER11, mui nho ra protrusion, phoi 15 mm tren mat ga, duong do sau."""

    def __init__(self):
        super().__init__()
        self.setMinimumSize(260, 330)
        self.prot, self.depth, self.thick, self.dia, self.slot = 45.0, 8.0, 15.0, 3.5, 2

    def paintEvent(self, _):
        qp = QtGui.QPainter(self)
        qp.setRenderHint(QtGui.QPainter.Antialiasing)
        W, H = self.width(), self.height()
        s = (H - 40) / (self.prot + self.thick + 30)              # px / mm
        cx = W * 0.42
        y_surf = 20 + (self.prot - self.depth + 22) * s           # mat phoi
        y_tip = y_surf + self.depth * s
        y_clamp = y_tip - self.prot * s
        y_plate = y_surf + self.thick * s
        qp.fillRect(QtCore.QRectF(10, y_plate, W - 20, 12), QtGui.QColor('#9e9e9e'))               # mat ga
        qp.fillRect(QtCore.QRectF(10, y_surf, W - 20, y_plate - y_surf), QtGui.QColor('#d7b98e'))  # phoi
        qp.fillRect(QtCore.QRectF(cx - 22, 10, 44, y_clamp - 10), QtGui.QColor('#607d8b'))         # kep
        bw = max(4.0, self.dia * s)
        qp.fillRect(QtCore.QRectF(cx - bw / 2, y_clamp, bw, self.prot * s), QtGui.QColor(COLORS[self.slot]))
        pen = QtGui.QPen(QtGui.QColor('#c62828'), 1, QtCore.Qt.DashLine)
        qp.setPen(pen)
        qp.drawLine(QtCore.QPointF(10, y_tip), QtCore.QPointF(W - 10, y_tip))
        qp.setPen(QtGui.QPen(QtGui.QColor('black'), 1))

        def dim(x, y0, y1, text):
            qp.drawLine(QtCore.QPointF(x, y0), QtCore.QPointF(x, y1))
            for y in (y0, y1):
                qp.drawLine(QtCore.QPointF(x - 5, y), QtCore.QPointF(x + 5, y))
            qp.drawText(QtCore.QPointF(x + 8, (y0 + y1) / 2 + 4), text)
        dim(cx + 40, y_clamp, y_tip, f'nhô {self.prot:g} mm')
        dim(cx - 70, y_surf, y_tip, f'sâu {self.depth:g}')
        dim(W - 95, y_tip, y_plate, f'còn {self.thick - self.depth:g}')
        qp.drawText(QtCore.QPointF(14, y_plate + 26), f'mặt gá · phôi {self.thick:g} mm')
        qp.drawText(QtCore.QPointF(cx + 26, 24), 'kẹp ER11')
        qp.drawText(QtCore.QPointF(14, y_clamp + (y_surf - y_clamp) / 2),
                    f'khe kẹp–phôi {self.prot - self.depth:g} mm')
        qp.end()


class DepthDialog(QtWidgets.QDialog):
    """Chon do sau cho 1 diem (hoac ca nhom). Hien chieu dai mui nho ra khoi kep."""

    def __init__(self, parent, slot, depth, table, job, apply_choices=True):
        super().__init__(parent)
        self.table, self.job = table, job
        self.setWindowTitle('Độ sâu khoan')
        v = QtWidgets.QHBoxLayout(self)
        self.draw = DepthDrawing()
        v.addWidget(self.draw)
        r = QtWidgets.QVBoxLayout()
        v.addLayout(r)
        self.lbl_bit = QtWidgets.QLabel()
        self.lbl_bit.setWordWrap(True)
        r.addWidget(self.lbl_bit)
        self.cb_slot = QtWidgets.QComboBox()
        for b in table.bits:
            self.cb_slot.addItem(QtGui.QIcon(icon_pixmap(b.slot, 20)), f'G{b.slot}  Ø{b.diameter_mm:g}  · nhô {b.protrusion_mm:g} mm', b.slot)
        self.cb_slot.setCurrentIndex(max(0, self.cb_slot.findData(slot)))
        r.addWidget(QtWidgets.QLabel('Mũi:'))
        r.addWidget(self.cb_slot)
        r.addWidget(QtWidgets.QLabel(f'Độ sâu (mm, tính từ lúc đầu mũi chạm phôi; {table.depth_min:g}…{table.depth_max:g}):'))
        self.sl = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.sl.setRange(int(table.depth_min * 2), int(table.depth_max * 2))
        self.sp = QtWidgets.QDoubleSpinBox()
        self.sp.setRange(table.depth_min, table.depth_max)
        self.sp.setSingleStep(0.5)
        self.sp.setDecimals(1)
        self.sp.setSuffix(' mm')
        hb = QtWidgets.QHBoxLayout()
        hb.addWidget(self.sl, 1)
        hb.addWidget(self.sp)
        r.addLayout(hb)
        self.lbl_info = QtWidgets.QLabel()
        self.lbl_info.setWordWrap(True)
        self.lbl_info.setTextFormat(QtCore.Qt.RichText)
        r.addWidget(self.lbl_info)
        self.cb_scope = QtWidgets.QComboBox()
        self.cb_scope.addItems(['Chỉ điểm này', 'Mọi điểm cùng mũi', 'Mọi điểm'])
        if apply_choices:
            r.addWidget(QtWidgets.QLabel('Áp dụng cho:'))
            r.addWidget(self.cb_scope)
        r.addStretch(1)
        bb = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Ok | QtWidgets.QDialogButtonBox.Cancel)
        bb.accepted.connect(self.accept)
        bb.rejected.connect(self.reject)
        r.addWidget(bb)
        self.sl.valueChanged.connect(lambda k: self.sp.setValue(k / 2))
        self.sp.valueChanged.connect(self._upd)
        self.cb_slot.currentIndexChanged.connect(self._upd)
        self.sp.setValue(depth)
        self._upd()

    def slot(self):
        return int(self.cb_slot.currentData())

    def depth(self):
        return float(self.sp.value())

    def _upd(self, *_):
        d, b = self.depth(), self.table.bit(self.slot())
        self.sl.blockSignals(True)
        self.sl.setValue(int(round(d * 2)))
        self.sl.blockSignals(False)
        p = dr.point_params(dr.DrillPoint(b.slot, 0, 0, d), self.job, self.table)
        self.draw.prot, self.draw.depth, self.draw.thick, self.draw.dia, self.draw.slot = b.protrusion_mm, d, self.job.thickness, b.diameter_mm, b.slot
        self.draw.update()
        self.lbl_bit.setText(f'<b>Mũi G{b.slot} · Ø{b.diameter_mm:g} mm · icon {dr.ICON_VI[b.icon]}</b><br>'
                             f'<span style="font-size:15px; color:#c62828"><b>Nhô ra khỏi kẹp: {b.protrusion_mm:g} mm</b></span>')
        bad = p['problems']
        self.lbl_info.setText(
            f'Mặt phôi z = {p["z_top"]:g} → đáy lỗ z = {p["z_bottom"]:g} mm<br>'
            f'Còn {p["floor_gap"]:g} mm tới mặt gá<br>Mặt kẹp cách mặt phôi khi khoan hết: {p["clamp_gap"]:g} mm<br>'
            f'Mặt kẹp (EEF) xuống tới z = {p["eef_bottom"]:g} mm<br>'
            f'Vật liệu {self.job.material}: n = {p["rpm"]:.0f} v/ph, F = {p["feed_mm_min"]:g} mm/ph'
            + ('<br><b style="color:#c62828">' + '<br>'.join(bad) + '</b>' if bad else ''))


class SampleDialog(QtWidgets.QDialog):
    """Xac nhan nhan cua 1 mau: anh + vien danh so, vat lieu tung phoi. Phoi 'khong ro' phai chon tay moi luu duoc."""
    KINDS = (('– chọn –', ''), ('Ván ép', 'plywood'), ('PVC foam', 'pvc_foam'), ('Vật liệu khác', 'khac'), ('Không phải phôi (bỏ)', 'bo'))

    def __init__(self, img, pieces, err='', parent=None):
        super().__init__(parent)
        import cv2
        self.setWindowTitle('Lưu mẫu')
        self.polys = [np.asarray(q, float) for q, _ in pieces]
        lay = QtWidgets.QVBoxLayout(self)
        k = 960 / img.shape[1]
        v = cv2.resize(img, None, fx=k, fy=k, interpolation=cv2.INTER_AREA)
        for i, q in enumerate(self.polys, 1):
            cv2.polylines(v, [(q * k).round().astype(np.int32)], True, (0, 0, 255), 2)
            cv2.putText(v, str(i), tuple(int(t) for t in (q.mean(0) * k - (8, -8)).round()), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
        h, w = v.shape[:2]
        pic = QtWidgets.QLabel()
        pic.setPixmap(QtGui.QPixmap.fromImage(QtGui.QImage(np.ascontiguousarray(v).data, w, h, 3 * w, QtGui.QImage.Format_BGR888).copy()))
        lay.addWidget(pic)
        t = QtWidgets.QLabel(f'Nhận diện lỗi: {err}' if err else f'Thấy {len(pieces)} phôi. Kiểm tra vật liệu từng phôi:' if pieces
                             else 'Không thấy phôi nào. Gá đang có phôi thì tích ô bên dưới.')
        t.setWordWrap(True)
        lay.addWidget(t)
        form = QtWidgets.QFormLayout()
        lay.addLayout(form)
        self.cbs = []
        for i, (_, m) in enumerate(pieces, 1):
            cb = QtWidgets.QComboBox()
            for a, b in self.KINDS:
                cb.addItem(a, b)
            cb.setCurrentIndex(max(0, cb.findData(m)))
            cb.currentIndexChanged.connect(self._upd)
            form.addRow(f'Phôi {i}:', cb)
            self.cbs.append(cb)
        self.cb_fix = QtWidgets.QCheckBox('Viền chưa sát hoặc còn sót phôi (cần khoanh lại sau)')
        self.cb_fix.setChecked(bool(err))
        lay.addWidget(self.cb_fix)
        bb = QtWidgets.QDialogButtonBox()
        self.b_ok = bb.addButton('Lưu', QtWidgets.QDialogButtonBox.AcceptRole)
        bb.addButton('Hủy', QtWidgets.QDialogButtonBox.RejectRole)
        bb.accepted.connect(self.accept)
        bb.rejected.connect(self.reject)
        lay.addWidget(bb)
        self._upd()

    def _upd(self, *_):
        self.b_ok.setEnabled(all(cb.currentData() for cb in self.cbs))

    def pieces(self):
        return [(q, cb.currentData()) for q, cb in zip(self.polys, self.cbs) if cb.currentData() != 'bo']

    def fix(self):
        return self.cb_fix.isChecked()


class _WpJob(QtCore.QThread):
    """Chay workpiece.detect o luong nen (~0,5 s / anh 1920x1080) de khong dung anh truc tiep."""
    done = QtCore.Signal(object, object, str)            # [WpResult], anh, nguon ('live' / 'still')

    def __init__(self, img, src, rois, parent=None):
        super().__init__(parent)
        self.img, self.src, self.rois = img, src, rois

    def run(self):
        from robot.cam2 import workpiece as wp
        try:
            r = wp.detect_all(self.img, None, None, *self.rois)
        except Exception as e:                                       # noqa: BLE001
            r = [wp.WpResult(False, f'{type(e).__name__}: {e}')]
        self.done.emit(r, self.img, self.src)


# ------------------------------------------------------------------ panel ----
class DrillPanel(QtCore.QObject):
    COLS = ['#', 'Mũi', 'u (px)', 'v (px)', 'X (mm)', 'Y (mm)', 'Độ sâu', 'Nhô (mm)', 'Đáy z', 'n (v/ph)', 'F (mm/ph)', 'Vật liệu', 'Trạng thái']

    def __init__(self, win, mode='real'):
        super().__init__(win)
        self.win = win
        self.sim = mode == 'sim'
        self.job_file = JOB_FILE_SIM if self.sim else JOB_FILE
        self.table_d = load_drill()
        self.items = []                   # PointItem, theo thu tu
        self.depths = {}                  # id(item) -> do sau
        self.mats = {}                    # id(item) -> vat lieu chon TAY cho diem (chuot phai); khong co = tu dong
        self.wp_mixed = False             # lan nhan dien gan nhat co >= 2 loai vat lieu: moi diem lay vat lieu theo phoi chua no
        self.model = None
        self.img_scale = 1.0              # model.W / rong anh
        self.region_item = None
        self.img_kind = 'none'            # none / sim / file / real (anh chup giu) / live
        self.frame = None                 # anh tinh dang hien (BGR) - anh chup that dung cho job
        self.live, self.live_n, self.live_resume = None, -1, False
        self.t_live = QtCore.QTimer(self)
        self.t_live.timeout.connect(self._live_tick)
        app = QtWidgets.QApplication.instance()
        if app is not None:
            app.aboutToQuit.connect(self.stop_live)

    # -------------------------------------------------------------- dung giao dien
    def build(self):
        w = QtWidgets.QWidget()
        outer = QtWidgets.QHBoxLayout(w)
        outer.setContentsMargins(4, 4, 4, 4)
        split = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        split.setChildrenCollapsible(False)
        split.setHandleWidth(8)
        split.setStyleSheet('QSplitter::handle { background: #c9ced6 } QSplitter::handle:hover { background: #7aa7e0 }')
        outer.addWidget(split)

        # --- trai: anh + bang icon
        left = QtWidgets.QWidget()
        lv = QtWidgets.QVBoxLayout(left)
        lv.setContentsMargins(0, 0, 0, 0)
        pal = QtWidgets.QHBoxLayout()
        pal.addWidget(QtWidgets.QLabel('<b>Kéo thả mũi:</b>'))
        for b in self.table_d.bits:
            src = IconSource(b.slot, f'G{b.slot} · Ø{b.diameter_mm:g} mm · nhô {b.protrusion_mm:g} mm')
            pal.addWidget(src)
            pal.addWidget(QtWidgets.QLabel(f'G{b.slot}<br><small>Ø{b.diameter_mm:g} · {b.protrusion_mm:g}</small>'))
        pal.addStretch(1)
        self.cb_ask = QtWidgets.QCheckBox('Hỏi độ sâu khi thả')
        self.cb_ask.setChecked(True)
        lv.addLayout(pal)
        lv.addWidget(self.cb_ask)                        # dong rieng: hang icon khong ep be rong toi thieu cua nua trai
        self.view = ImageView()
        self.view.dropped.connect(self._dropped)
        self.view.hover.connect(self._hover)
        self.view.menu.connect(self._menu)
        self.view.scene().selectionChanged.connect(self._scene_sel)
        self.view.installEventFilter(self)               # vao tab: tu mo camera that; roi tab: nha camera
        lv.addWidget(self.view, 1)
        self.lbl_src = QtWidgets.QLabel('–')
        lv.addWidget(self.lbl_src)
        self.lbl_hover = QtWidgets.QLabel('–')
        self.lbl_hover.setStyleSheet('font-family: Consolas, monospace')
        lv.addWidget(self.lbl_hover)
        for x in (self.lbl_src, self.lbl_hover):         # chu dai thay doi luc chay: khong day thanh chia
            x.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Preferred)
        src = QtWidgets.QHBoxLayout()
        self.b_live = self._btn('▶ Xem trực tiếp', None, '#00695c',
                                tip='Camera 2 THẬT (cam2_config.yaml camera.index, khóa nét / sáng, MJPG). Tự tắt khi rời tab.')
        self.b_live.setCheckable(True)
        self.b_live.toggled.connect(self.toggle_live)
        src.addWidget(self.b_live)
        self.b_grab = self._btn('📷 Chụp camera 2', self.grab_real, '#1565c0',
                                tip='Lấy ảnh camera THẬT (trung bình average_frames khung) và GIỮ ảnh để đặt điểm khoan.\n'
                                    'Sau khi chụp KHÔNG xê dịch phôi.')
        src.addWidget(self.b_grab)
        fit = lambda *_: self.view.fitInView(self.view.pix, QtCore.Qt.KeepAspectRatio)   # noqa: E731
        if self.sim:
            src.addWidget(self._btn('Vẽ lại ảnh giả lập', self.load_sim))
        src.addWidget(self._btn('Vừa khung', fit))
        split.splitterMoved.connect(fit)
        src.addStretch(1)
        lv.addLayout(src)
        split.addWidget(left)

        # --- phai: thong so, bang diem, chay
        right = QtWidgets.QWidget()
        rv = QtWidgets.QVBoxLayout(right)
        rv.setContentsMargins(0, 0, 0, 0)
        self.lbl_model = QtWidgets.QLabel()
        self.lbl_model.setWordWrap(True)
        rv.addWidget(self.lbl_model)

        g = QtWidgets.QGroupBox('Phôi / mũi / chạy')
        f = QtWidgets.QGridLayout(g)
        self.cb_mat = QtWidgets.QComboBox()
        for k, m in self.table_d.materials.items():
            self.cb_mat.addItem(m.name, k)
        self.sp_plate = self._dsp(0, 300, 103.0, ' mm', 'Mặt gá phôi z (robot). Mặc định = mô hình camera 2 / CAD 103.')
        self.sp_thick = self._dsp(1, 60, self.table_d.thick(self.cb_mat.currentData()), ' mm', 'Độ dày phôi của vật liệu đang chọn. Tự đổi theo vật liệu (drill_materials.yaml).\n'
                                  'Nhiều loại phôi một lúc: phôi loại khác dùng độ dày riêng của nó.')
        self.cb_mat.currentIndexChanged.connect(lambda *_: self.sp_thick.setValue(self.table_d.thick(self.cb_mat.currentData())))
        self.cb_held = QtWidgets.QComboBox()
        self.cb_held.addItem('Trống', 0)
        for b in self.table_d.bits:
            self.cb_held.addItem(f'G{b.slot} (Ø{b.diameter_mm:g})', b.slot)
        self.cb_held.setToolTip('Mũi gắn lúc đầu của lần mô phỏng.' if self.sim else 'Theo ô "Mũi đang gắn" chung ở đầu tab.')
        self.cb_held.currentIndexChanged.connect(self.refresh)
        self.cb_keep = QtWidgets.QCheckBox('Giữ mũi trên spindle sau khi khoan')
        self.sp_ov = self._dsp(0.05, OVR_MAX_GUI, OVR_DEFAULT_GUI, '', f'Tối đa {OVR_MAX_GUI:g}; drill_run còn kiểm override_max trong config.ini. '
                               'Lưu ý: tốc độ tiến khoan thực = F × override.', 2, 0.05)
        self.cb_step = QtWidgets.QCheckBox('Từng bước (chạy thật)')
        guard_step_box(self.cb_step, self.win)
        self.cb_step.setToolTip('--step. Mặc định TẮT, bấm bật phải xác nhận. Nên bật cho lần khoan thật đầu tiên.')
        f.addWidget(QtWidgets.QLabel('Vật liệu:'), 0, 0)
        f.addWidget(self.cb_mat, 0, 1)
        f.addWidget(QtWidgets.QLabel('Mặt gá z:'), 0, 2)
        f.addWidget(self.sp_plate, 0, 3)
        f.addWidget(QtWidgets.QLabel('Mũi đang gắn:'), 1, 0)
        f.addWidget(self.cb_held, 1, 1)
        f.addWidget(QtWidgets.QLabel('Dày phôi:'), 1, 2)
        f.addWidget(self.sp_thick, 1, 3)
        f.addWidget(self.cb_keep, 2, 0, 1, 2)
        f.addWidget(QtWidgets.QLabel('Override:'), 2, 2)
        f.addWidget(self.sp_ov, 2, 3)
        f.addWidget(self.cb_step, 3, 0, 1, 2)
        self.b_wp = self._btn('🔍 Nhận diện phôi', self.detect_workpiece, '#6a1b9a',
                              'So ảnh đang hiện với ảnh GÁ TRỐNG: khoanh phôi trên gá trắng, gợi ý vật liệu (ván ép / PVC foam). '
                              'Chỉ GỢI Ý: kiểm tra lại ô Vật liệu (sai vật liệu = sai n, F).')
        self.b_wpref = self._btn('Chụp gá trống', self.save_wp_reference,
                                 tip='Gá KHÔNG có phôi: THÊM 1 ảnh nền (calibration/cam2/material_empty/, tối đa 20; không ghi đè). '
                                     'Chụp mỗi điều kiện ánh sáng 1–2 ảnh, lúc nhận diện tự chọn ảnh giống nhất. '
                                     'Chụp lại khi dời camera / đổi đèn nhiều.')
        self.cb_wp_auto = QtWidgets.QCheckBox('Tự nhận diện (sau khi chụp + ~2 s/lần khi xem trực tiếp)')
        self.cb_wp_auto.setChecked(True)
        self.b_wpsave = self._btn('Lưu mẫu', self.save_wp_sample,
                                  tip='Lưu ảnh camera 2 + viền và vật liệu TỪNG phôi (xác nhận / sửa trước khi lưu) vào calibration/cam2/material_samples/. '
                                      'Dùng để đo độ chính xác và làm dữ liệu học YOLO. Nên lưu cả ca nhận SAI, nhiều vị trí và ánh sáng khác nhau.')
        self.b_wpeval = self._btn('Kiểm độ chính xác', self.eval_wp_samples,
                                  tip='Chạy nhận diện trên mọi mẫu đã lưu -> % đúng (độ chính xác THẬT trên mẫu của máy này).')
        self.lbl_wp_big = QtWidgets.QLabel('Vật liệu: –')
        self.lbl_wp_big.setAlignment(QtCore.Qt.AlignCenter)
        self.lbl_wp_big.setStyleSheet('font-size: 20px; font-weight: bold; color: #777; padding: 4px; border: 2px solid #ccc; border-radius: 4px')
        self.lbl_wp_big.setToolTip('Độ tin cậy = xác suất loại thắng (ngưỡng mềm, cả vùng + chia ô ~40 mm) × mức ô đồng ý. '
                                   'Khi xem trực tiếp: trung bình 5 lần gần nhất. KHÔNG phải độ chính xác đo trên mẫu: xem nút "Kiểm độ chính xác".')
        f.addWidget(self.b_wp, 4, 0, 1, 2)
        f.addWidget(self.b_wpref, 4, 2, 1, 2)
        f.addWidget(self.cb_wp_auto, 5, 0, 1, 2)
        f.addWidget(self.b_wpsave, 5, 2)
        f.addWidget(self.b_wpeval, 5, 3)
        f.addWidget(self.lbl_wp_big, 6, 0, 1, 4)
        self.lbl_wp = QtWidgets.QLabel('Nhận diện phôi: chưa chạy.')
        self.lbl_wp.setWordWrap(True)
        f.addWidget(self.lbl_wp, 7, 0, 1, 4)
        self.wp_items = []
        self.wp_pieces, self.wp_img_w, self.wp_zone_item = [], 0, None        # [(vien phoi (anh goc), vat lieu)] + vung lam viec tren phoi
        self.wp_job = None
        self.live_chk = None              # trang thai doi camera on dinh (_live_settled)
        self.wp_track = None              # workpiece.PieceTracker khi xem truc tiep (giu vien + vat lieu on dinh)
        self.wp_last_t = 0.0
        rv.addWidget(g)
        for x in (self.cb_mat, self.sp_plate, self.sp_thick):
            (x.currentIndexChanged if isinstance(x, QtWidgets.QComboBox) else x.valueChanged).connect(self.refresh)
        for x in (self.sp_plate, self.sp_thick):
            x.valueChanged.connect(lambda *_: self._draw_wp_zone())

        gt = QtWidgets.QGroupBox('Chỉnh tay camera 2 (áp lên X, Y sau hiệu chuẩn)')
        ft = QtWidgets.QGridLayout(gt)
        tr = Trim() if self.sim else load_cam2().trim
        self.sp_dx = self._dsp(-50, 50, tr.offset_x_mm, ' mm', 'Dịch X. Lỗ thật lệch +0,4 mm theo X so với điểm chọn → nhập -0,4', 2, 0.1)
        self.sp_dy = self._dsp(-50, 50, tr.offset_y_mm, ' mm', 'Dịch Y', 2, 0.1)
        self.sp_rz = self._dsp(-10, 10, tr.rot_z_deg, ' °', 'Xoay quanh trục z (dương = ngược chiều kim đồng hồ nhìn từ trên)', 3, 0.05)
        self.sp_px = self._dsp(-600, 600, tr.pivot_x_mm, ' mm', 'Tâm xoay X', 1, 5)
        self.sp_py = self._dsp(-600, 800, tr.pivot_y_mm, ' mm', 'Tâm xoay Y', 1, 5)
        for i, (t, s) in enumerate((('dX', self.sp_dx), ('dY', self.sp_dy), ('Xoay z', self.sp_rz), ('tâm X', self.sp_px), ('tâm Y', self.sp_py))):
            ft.addWidget(QtWidgets.QLabel(t), i // 3 * 2, i % 3)
            ft.addWidget(s, i // 3 * 2 + 1, i % 3)
            s.valueChanged.connect(self._trim_changed)
        ft.addWidget(self._btn('Lưu vào cam2_config.yaml', self.save_trim), 3, 2)
        rv.addWidget(gt)

        self.tb = QtWidgets.QTableWidget(0, len(self.COLS))
        self.tb.setHorizontalHeaderLabels(self.COLS)
        self.tb.verticalHeader().setVisible(False)
        self.tb.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.tb.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.tb.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.ResizeToContents)
        self.tb.horizontalHeader().setStretchLastSection(True)
        self.tb.itemSelectionChanged.connect(self._table_sel)
        self.tb.cellDoubleClicked.connect(lambda r, c: self.edit_depth(self.items[r]))
        self.tb.setMinimumHeight(170)
        rv.addWidget(self.tb, 1)
        tl = QtWidgets.QHBoxLayout()
        tl.addWidget(self._btn('Độ sâu…', lambda: self.edit_depth(self._cur())))
        tl.addWidget(self._btn('Xóa điểm', lambda: self.delete(self._cur())))
        tl.addWidget(self._btn('Xóa hết', self.clear))
        tl.addWidget(self._btn('Lưu job…', self.save_job))
        tl.addWidget(self._btn('Mở job…', self.open_job))
        rv.addLayout(tl)
        self.lbl_sum = QtWidgets.QLabel()
        self.lbl_sum.setWordWrap(True)
        rv.addWidget(self.lbl_sum)

        run = QtWidgets.QHBoxLayout()
        self.b_run = (self._btn('▶ Chạy mô phỏng (PLC giả) → XEM TRƯỚC', self.run, '#2e7d32',
                                'Cùng kế hoạch và kiểm tra với VẬN HÀNH › Khoan (tools/drill_run.py), chạy trên PLC giả.') if self.sim
                      else self._btn('CHẠY THẬT (PLC)', self.run, '#b00020'))
        self.b_next = self._btn('▶ Bước tiếp', lambda: self.con.send(''), '#1f4e8c')
        self.b_stop = self._btn('■ STOP', lambda: self.con.stop_now(), '#d50000')
        for b in (self.b_run, self.b_next, self.b_stop):
            run.addWidget(b)
        rv.addLayout(run)
        self.lbl_state = QtWidgets.QLabel('Chưa chạy')
        rv.addWidget(self.lbl_state)
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont))
        self.log.setStyleSheet('font-size: 11px')
        self.log.setMinimumHeight(140)
        rv.addWidget(self.log, 1)
        self.con = ProcConsole(self.win, self.log, ROOT)
        self.con.state.connect(self._on_state)
        self.con.line.connect(self._on_line)
        self.tq_info = TightenInfo(self.con, lambda: (sorted({i.slot for i in self.items}) or list(range(1, N_SLOT + 1)), []), self.sim)
        rv.insertWidget(rv.indexOf(run), self.tq_info)                # ngay tren hang nut chay
        sc = QtWidgets.QScrollArea()                     # nua phai cuon rieng: khong ep be rong, keo thanh chia duoc het
        sc.setWidgetResizable(True)
        sc.setFrameShape(QtWidgets.QFrame.NoFrame)
        sc.setMinimumSize(200, 200)
        sc.setWidget(right)
        split.addWidget(sc)
        split.setSizes([700, 560])
        split.setStretchFactor(0, 1)
        split.setStretchFactor(1, 1)
        if self.sim:                                     # tab mo phong xep chong voi camera_console: giu chieu cao
            split.setMinimumHeight(720)

        if self.sim:                                                 # ban mo phong: khong camera that, khong ghi cau hinh that
            for x in (self.b_live, self.b_grab, self.b_wp, self.b_wpref, self.cb_wp_auto, self.b_wpsave, self.b_wpeval,
                      self.lbl_wp_big, self.lbl_wp, gt, self.cb_step, self.b_next):
                x.setVisible(False)
        self.reload_model()
        self._first_image()
        self._on_state(False)
        if not self.sim:
            self.win.gate.changed.connect(self._sync_held)
            self._sync_held()
        return w

    def _sync_held(self):
        """Ban that: mui dang gan theo trang thai chung (RealGate.held)."""
        i = self.cb_held.findData(self.win.gate.held or 0)
        if i != self.cb_held.currentIndex():
            self.cb_held.setCurrentIndex(max(0, i))

    def _btn(self, text, slot, color=None, tip=''):
        b = QtWidgets.QPushButton(text)
        if slot is not None:
            b.clicked.connect(slot)
        if color:
            b.setStyleSheet(f'QPushButton {{ background: {color}; color: white; font-weight: bold; padding: 6px }}'
                            'QPushButton:disabled { background: #bbb; }')
        if tip:
            b.setToolTip(tip)
        return b

    def _dsp(self, lo, hi, val, suf, tip='', dec=1, step=0.5):
        s = QtWidgets.QDoubleSpinBox()
        s.setRange(lo, hi)
        s.setDecimals(dec)
        s.setSingleStep(step)
        s.setValue(val)
        s.setSuffix(suf)
        s.setToolTip(tip)
        return s

    # -------------------------------------------------------------- camera / anh
    def reload_model(self):
        self.model = CameraModel.from_sim(Trim()) if self.sim else load_model()   # anh gia lap phai di voi mo hinh gia lap
        self._trim_changed()
        cal = self.model.source == 'calib'
        self.sp_plate.blockSignals(True)
        self.sp_plate.setValue(self.model.plate_z)
        self.sp_plate.blockSignals(False)
        if self.sim:
            self.lbl_model.setText('<b style="color:#2e7d32">MÔ PHỎNG</b> · camera 2 giả lập (config.ini [camera_work]), không dùng hiệu chuẩn thật. '
                                   'X, Y ở đây không phải số để khoan thật.')
        elif cal:
            hm = (self.model.info.get('holdout_mm') or {}).get('max')
            self.lbl_model.setText(f'<b style="color:#2e7d32">Camera 2: ĐÃ HIỆU CHUẨN</b> · {self.model.mm_per_px(self.job().z_top):.2f} mm/px'
                                   + (f' · kiểm tra max {hm:.2f} mm' if hm is not None else ''))
        else:
            self.lbl_model.setText('<b style="color:#b00020">Camera 2: CHƯA HIỆU CHUẨN – đang dùng mô hình GIẢ LẬP '
                                   '(config.ini [camera_work]). X, Y chỉ để thử, KHÔNG khoan thật theo số này.</b>')

    def _first_image(self):
        """Ban mo phong: anh gia lap. Ban that: da hieu chuan + co camera -> tu mo camera khi vao tab; chua -> khung trong."""
        if self.sim:
            self.load_sim()
            return
        if self.model.source == 'calib' and load_cam2().index is not None:
            self._set_image(np.full((self.model.H, self.model.W, 3), 60, np.uint8), 'none')
            self.live_resume = True
            self.say('Camera 2 đã hiệu chuẩn: vào tab sẽ tự mở camera thật (▶). Bấm 📷 Chụp để giữ ảnh rồi kéo thả điểm.')
        else:
            self._set_image(np.full((self.model.H, self.model.W, 3), 60, np.uint8), 'none')
            self.say('Camera 2 chưa sẵn sàng (chưa chọn camera hoặc chưa hiệu chuẩn): làm ở CALIBRATION › Camera 2. '
                     'Muốn thử không cần máy: MÔ PHỎNG › Khoan tự động.')

    def _src_label(self):
        t = {'none': ('Chưa có ảnh – bấm ▶ Xem trực tiếp hoặc 📷 Chụp camera 2', '#777'),
             'sim': ('Ảnh GIẢ LẬP – chỉ để thử, không khoan thật theo ảnh này', '#b00020'),
             'real': ('Ảnh camera 2 THẬT (đã chụp, giữ) – không xê dịch phôi', '#2e7d32'),
             'live': ('● TRỰC TIẾP camera 2 – bấm 📷 Chụp để giữ ảnh trước khi khoan', '#c62828')}[self.img_kind]
        self.lbl_src.setText(t[0])
        self.lbl_src.setStyleSheet(f'color:{t[1]}; font-weight:bold')

    def _set_image(self, bgr, kind):
        if kind != 'live' or self.img_kind != 'live':
            self._clear_wp()
            self.wp_track = None
            self.wp_pieces = []
            self._draw_wp_zone()
        self.frame, self.img_kind = bgr, kind
        self._src_label()
        self.view.set_image(bgr)
        self.img_scale = self.model.W / bgr.shape[1]
        if abs(bgr.shape[0] * self.img_scale - self.model.H) > 2:
            self.say(f'CẢNH BÁO: tỉ lệ ảnh {bgr.shape[1]}x{bgr.shape[0]} khác mô hình {self.model.W}x{self.model.H}.')
        self._draw_region()
        self.refresh()

    def load_sim(self):
        try:
            from robot.cam2.source import sim_image
            self.stop_live()
            self.live_resume = False
            self._set_image(sim_image(), 'sim')
        except Exception as e:                                       # noqa: BLE001
            self.say(f'Không tạo được ảnh giả lập: {type(e).__name__}: {e}')
            self._set_image(np.full((self.model.H, self.model.W, 3), 90, np.uint8), 'sim')

    def _cam_cfg(self):
        cc = load_cam2()
        if cc.index is None:
            QtWidgets.QMessageBox.information(self.win, 'Camera 2', 'cam2_config.yaml: camera.index = null.\nChọn camera 2 ở '
                                              'HIỆU CHUẨN › Camera 2 bước 0 trước.')
            return None
        return cc

    def grab_real(self):
        """Anh tinh camera that: lay tu luong truc tiep neu dang xem, khong thi mo camera chup 1 lan."""
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        try:
            if self.live is not None:
                img = self.live.average()
                cc = self.live.cc
            else:
                cc = self._cam_cfg()
                if cc is None:
                    return
                from robot.cam2.source import grab_real
                img = grab_real(cc)
        except Exception as e:                                       # noqa: BLE001
            QtWidgets.QApplication.restoreOverrideCursor()
            QtWidgets.QMessageBox.warning(self.win, 'Camera 2', f'Không chụp được (tab Camera 2 đang xem trực tiếp?): '
                                          f'{type(e).__name__}: {e}')
            return
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()
        self.stop_live()
        self.live_resume = False
        self._set_image(img, 'real')
        try:
            path = JOB_FILE.with_suffix('.png')
            path.parent.mkdir(parents=True, exist_ok=True)
            import cv2
            cv2.imwrite(str(path), img)
            saved = f' · lưu {path.name}'
        except Exception:                                            # noqa: BLE001
            saved = ''
        self.say(f'Đã chụp camera {cc.index} ({img.shape[1]}x{img.shape[0]}, TB {cc.average_frames} khung){saved}. '
                 'Kéo thả điểm khoan; KHÔNG xê dịch phôi.')
        if self.cb_wp_auto.isChecked():
            self._wp_start(img, 'still')

    # ---- xem truc tiep (camera that)
    def eventFilter(self, obj, ev):
        if obj is self.view:
            if ev.type() == QtCore.QEvent.Show and self.live_resume and self.live is None:
                QtCore.QTimer.singleShot(200, self._auto_live)
            elif ev.type() == QtCore.QEvent.Hide and self.live is not None:
                self.stop_live('Đã tắt xem trực tiếp (rời tab Khoan).', resume=True)
        return False

    def _auto_live(self):
        if self.view.isVisible() and self.live_resume and self.live is None and self.b_live.isEnabled():
            self.b_live.setChecked(True)

    def toggle_live(self, on):
        if not on:
            self.stop_live(resume=False)
            return
        if self.live is not None:
            return
        cc = self._cam_cfg()
        if cc is None:
            self._live_btn(False)
            return
        try:
            from robot.cam2.source import LiveCamera
            self.live = LiveCamera(cc)
        except Exception as e:                                       # noqa: BLE001
            self.live = None
            self._live_btn(False)
            self.live_resume = False
            self.say(f'Không mở được camera {cc.index}: {type(e).__name__}: {e} (tab Camera 2 đang xem trực tiếp?)')
            return
        self.live_n = -1
        self.live_resume = True
        self._live_btn(True)
        self.t_live.start(50)
        f = 'tự động' if cc.focus is None else f'khóa {cc.focus:g}'
        e = 'tự động' if cc.exposure is None else f'khóa {cc.exposure:g}'
        self.say(f'Xem trực tiếp camera {cc.index} · nét {f} · phơi sáng {e}.')

    def _live_btn(self, on):
        self.b_live.blockSignals(True)
        self.b_live.setChecked(on)
        self.b_live.blockSignals(False)
        self.b_live.setText('■ Dừng xem trực tiếp' if on else '▶ Xem trực tiếp')

    def stop_live(self, msg='', resume=None):
        """Nha camera. Anh cuoi giu tren man hinh (kieu 'real' neu da co khung). resume: tu mo lai khi vao tab."""
        self.t_live.stop()
        if resume is not None:
            self.live_resume = resume
        lv, self.live = self.live, None
        if lv is None:
            return
        f, _ = lv.latest()
        lv.stop()
        self._live_btn(False)
        if f is not None and self.img_kind == 'live':
            self.frame, self.img_kind = f, 'real'
            self._src_label()
        if msg:
            self.say(msg)

    def _live_tick(self):
        lv = self.live
        if lv is None:
            return
        if not lv.running:
            err = lv.error
            self.stop_live(resume=False)
            self.say(f'Xem trực tiếp dừng: {err}')
            return
        f, n = lv.latest()
        if f is None or n == self.live_n:
            return
        first = self.live_n < 0
        self.live_n = n
        h, w = f.shape[:2]
        if first or self.frame is None or self.frame.shape[:2] != (h, w):
            self._set_image(f, 'live')                               # lan dau: dat ti le + ve vung khoan
        else:
            qi = QtGui.QImage(np.ascontiguousarray(f).data, w, h, 3 * w, QtGui.QImage.Format_BGR888).copy()
            self.view.pix.setPixmap(QtGui.QPixmap.fromImage(qi))
            self.frame = f
            if self.img_kind != 'live':
                self.img_kind = 'live'
                self._src_label()
        import time
        gap = 2.0 if self.wp_track is not None and not self.wp_track.pending else 0.5   # dang cho xac nhan: lam nhanh hon
        if self.cb_wp_auto.isChecked() and self._live_settled(lv) and time.time() - self.wp_last_t > gap and (self.wp_job is None or not self.wp_job.isRunning()):
            from robot.cam2 import workpiece as wp
            if wp.reference_files():
                self.wp_last_t = time.time()
                self._wp_start(lv.recent(), 'live')                  # TB cac khung vua doc: bot nhieu, vien do nhay

    def _live_settled(self, lv):
        """Camera vua mo: sang / mau con troi -> ca mat ga khac anh nen -> nhan dien ra rac. Doi 2 lan so (cach 1 s) lien tiep
        ca khung lech trung vi < 1 muc xam; qua 10 s thi thoi doi."""
        import time
        import cv2
        t = time.time()
        if self.live_chk is None or self.live_chk['lv'] is not lv:
            self.live_chk = dict(lv=lv, t0=t, t=t, im=None, n=0, ok=False)
            self.lbl_wp_big.setText('Đợi camera ổn định…')
            self.lbl_wp_big.setStyleSheet('font-size: 20px; font-weight: bold; padding: 4px; border-radius: 4px; color: #777; border: 2px solid #ccc')
        c = self.live_chk
        if not c['ok'] and t - c['t'] >= 1.0:
            im = cv2.resize(lv.recent(), None, fx=1 / 16, fy=1 / 16, interpolation=cv2.INTER_AREA).astype(np.float32)
            if c['im'] is not None:
                c['n'] = c['n'] + 1 if np.median(np.abs(im - c['im']), axis=(0, 1)).max() < 1.0 else 0
            c['t'], c['im'] = t, im
            c['ok'] = c['n'] >= 2 or t - c['t0'] > 10
        return c['ok']

    # ---- nhan dien phoi (robot/cam2/workpiece.py)
    def _real_still(self, why):
        """Anh camera that de nhan dien: dang xem truc tiep -> lay TB tu luong; anh tinh that -> dung luon; khac -> None."""
        if self.live is not None:
            try:
                return self.live.average()
            except Exception as e:                                   # noqa: BLE001
                self.say(f'{why}: không lấy được khung hình: {e}')
                return None
        if self.img_kind == 'real' and self.frame is not None:
            return self.frame
        QtWidgets.QMessageBox.information(self.win, why, 'Cần ảnh camera 2 THẬT: bấm ▶ Xem trực tiếp hoặc 📷 Chụp camera 2.')
        return None

    def save_wp_reference(self):
        img = self._real_still('Chụp gá trống')
        if img is None:
            return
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
            return
        ok, msg = wp.save_reference(img)
        self.lbl_wp.setText(('✔ ' if ok else '✖ ') + msg)
        self.lbl_wp.setStyleSheet(f'color:{"#2e7d32" if ok else "#b00020"}')
        self.say(f'Gá trống: {msg}')

    def _clear_wp(self):
        for it in self.wp_items:
            self.view.scene().removeItem(it)
        self.wp_items = []

    def detect_workpiece(self):
        img = self._real_still('Nhận diện phôi')
        if img is None:
            return
        self._wp_start(img, 'still')

    def _wp_rois(self, shape):
        """Vung xet vat lieu = vung khoan robot (net dut xanh la), theo hieu chuan + mat phoi hien tai. Chua hieu chuan -> khong gioi han."""
        from robot.cam2 import workpiece as wp
        if self.model is None or self.model.source != 'calib':
            return None, None
        return wp.roi_masks(self.model, self.job().z_top, shape)

    def _wp_start(self, img, src):
        if self.wp_job is not None and self.wp_job.isRunning():
            if src == 'live':
                return
            self.wp_job.wait(3000)
        self.wp_job = _WpJob(img, src, self._wp_rois(img.shape), self)
        self.wp_job.done.connect(self._wp_done)
        self.wp_job.start()
        if src == 'still':
            self.lbl_wp.setText('Đang nhận diện…')

    @staticmethod
    def _wp_judge(r, tr=None):
        """1 phoi -> (vat lieu, do tin, p_ply, so lan TB). Xem truc tiep (tr = track): TB toi da 5 lan gan nhat."""
        if tr is not None:
            ps, agree = tr.p_ply, tr.agree
        else:
            ps, agree = ([r.feats['p_ply']] if r.material else []), r.feats.get('agree', 1.0)
        n = len(tr.hist) if tr is not None else 0
        if not ps:
            return '', 0.0, r.feats.get('p_ply'), n
        pp = float(np.mean(ps))
        cand = 'plywood' if pp >= 0.5 else 'pvc_foam'
        conf = (pp if cand == 'plywood' else 1 - pp) * (0.5 + 0.5 * agree)
        return (cand if conf >= 0.6 else ''), conf, pp, min(n, 5)

    def _wp_done(self, rs, img, src):
        from robot.cam2 import workpiece as wp
        if src == 'live' and self.img_kind != 'live':
            return                                                   # da chup giu anh khac: bo ket qua cu
        if src == 'live':
            self.wp_track = self.wp_track or wp.PieceTracker()
            trs = self.wp_track.update(rs, img.shape)
            if not trs and self.wp_track.pending:                    # moi thay 1 lan: chua hien
                self.lbl_wp_big.setText('Đang nhận diện…')
                return
            ok, js = [t.shown for t in trs], [self._wp_judge(t.shown, t) for t in trs]
        else:
            self.wp_track = None
            ok = [r for r in rs if r.ok]
            js = [self._wp_judge(r) for r in ok]
        self._clear_wp()
        k = self.view.scene().sceneRect().width() / img.shape[1]
        cols = {'plywood': '#ff8f00', 'pvc_foam': '#2962ff'}         # vien + chu theo vat lieu: go CAM, PVC XANH DUONG; chua ro: DO
        for i, (r, (mat, conf, _, _)) in enumerate(zip(ok, js)):
            pen = QtGui.QPen(QtGui.QColor(cols.get(mat, '#d50000')), 3)   # vien phoi (sat canh, workpiece._refine_poly)
            pen.setCosmetic(True)
            path = QtGui.QPainterPath()
            path.addPolygon(QtGui.QPolygonF([QtCore.QPointF(x * k + 0.5, y * k + 0.5) for x, y in r.poly_px]))
            path.closeSubpath()
            if self.region_item is not None and self.model.source == 'calib':   # chi VE phan trong vung khoan; wp_pieces giu nguyen (kiem mep)
                path = path.intersected(self.region_item.path())
            it = self.view.scene().addPath(path, pen)
            it.setZValue(6)
            tx = self.view.scene().addSimpleText((f'{i + 1}. ' if len(ok) > 1 else '') + (f'{wp.LABELS.get(mat, mat)} {conf * 100:.0f}%' if mat else 'không rõ'))
            tx.setBrush(QtGui.QColor(cols.get(mat, '#d50000')))
            f_ = tx.font()
            f_.setPointSize(28 if len(ok) == 1 else 20)
            f_.setBold(True)
            tx.setFont(f_)
            q = path.boundingRect().center()
            tx.setPos(q.x() - tx.boundingRect().width() / 2, q.y() - tx.boundingRect().height() / 2)
            tx.setZValue(7)
            self.wp_items += [it, tx]
        self.wp_pieces = [(np.asarray(r.poly_px, float).copy(), j[0]) for r, j in zip(ok, js)]
        self.wp_img_w = img.shape[1]
        self._draw_wp_zone()
        mats = [j[0] for j in js]
        kinds = sorted({m for m in mats if m})
        if ok:
            self.wp_mixed = len(kinds) > 1
        n_avg = min((j[3] for j in js), default=0)
        if kinds and len(kinds) == 1 and all(mats):
            mat, conf = kinds[0], min(j[1] for j in js)
            big = (f'{len(ok)} phôi · ' if len(ok) > 1 else '') + f'{wp.LABELS.get(mat, mat)}: {conf * 100:.0f}%'
            col = cols.get(mat, '#d50000')
            sty = f'color: white; background: {col}; border: 2px solid {col}'
            if src == 'still' or n_avg >= 3:                         # truc tiep: doi it nhat 3 lan cho on dinh moi doi o Vat lieu
                i = self.cb_mat.findData(mat)
                if i >= 0 and i != self.cb_mat.currentIndex() and self.cb_mat.isEnabled():
                    old = self.cb_mat.currentText()
                    self.cb_mat.setCurrentIndex(i)
                    self.say(f'Vật liệu: {old} → {self.cb_mat.currentText()} (nhận diện {conf * 100:.0f}%, KIỂM TRA LẠI).')
        elif len(kinds) > 1:                                         # nhieu loai: moi diem theo phoi chua no (job()), khong doi o Vat lieu
            big = f'{len(ok)} phôi · ' + ' + '.join(wp.LABELS.get(m, m) for m in kinds)
            sty = 'color: white; background: #6a1b9a; border: 2px solid #6a1b9a'
        elif ok:
            big, sty = 'Vật liệu: không rõ – chọn tay', 'color: #b00020; border: 2px solid #b00020'
        else:
            big, sty = 'Không thấy phôi', 'color: #777; border: 2px solid #ccc'
        self.lbl_wp_big.setText(big + (f'  ·  TB {n_avg} lần' if src == 'live' and n_avg else ''))
        self.lbl_wp_big.setStyleSheet('font-size: 20px; font-weight: bold; padding: 4px; border-radius: 4px; ' + sty)
        txt = []
        for i, r in enumerate(ok or rs[:1]):
            ft, det = r.feats, ''
            if r.ok and js[i][2] is not None:
                pp = js[i][2]
                det = (f'ván ép {pp * 100:.0f}% · PVC {(1 - pp) * 100:.0f}%' + (f' · {ft["agree"] * 100:.0f}% của {ft["tiles"]} ô đồng ý'
                                                                               if 'tiles' in ft else ''))
            txt.append((f'{i + 1}. ' if len(ok) > 1 else '') + r.msg + (f'<br><small>{det}</small>' if det else ''))
        if len(kinds) > 1:
            txt.append('<b>Nhiều loại vật liệu: mỗi điểm khoan tự lấy n, F theo phôi chứa nó (cột Vật liệu; chuột phải lên điểm để chọn tay).</b>')
        note = rs[0].note if rs else ''
        self.lbl_wp.setText('<br>'.join(txt) + (f' ({note})' if note else ''))
        self.lbl_wp.setStyleSheet(f'color:{"#2e7d32" if ok and all(mats) else "#ef6c00" if ok else "#b00020"}')
        self.refresh()
        if src == 'still':
            for i, r in enumerate(ok or rs[:1]):
                ft = r.feats
                fd = (f' · C {ft["C"]:.1f}, b {ft["b"]:.1f}, L {ft["L"]:.0f}, vân {ft["tex"]:.1f}, hướng {ft["coh"]:.2f}' if 'C' in ft else '')
                self.say(f'Nhận diện phôi{f" {i + 1}/{len(ok)}" if len(ok) > 1 else ""}: {r.msg}{fd}' + (f' [{r.note}]' if r.note else ''))

    # ---- vung lam viec tren phoi (xanh nuoc) = phoi lui vao edge_margin_mm  GIAO  vung khoan robot (in_region)  GIAO  khung anh
    def _piece_xy(self, z):
        """[(dinh da giac phoi, toa do robot (mm) tai mat phoi z; vat lieu)] moi phoi; rong = chua nhan dien / khong quy doi duoc."""
        if not self.wp_pieces or not self.wp_img_w:
            return []
        out = [(self.model.to_robot(p * (self.model.W / self.wp_img_w), z), m) for p, m in self.wp_pieces]
        return [(xy, m) for xy, m in out if np.isfinite(xy).all()]

    def _piece_own(self, j):
        """Nhu _piece_xy nhung moi phoi tinh o DUNG mat cua no (do day theo vat lieu). -> [(z, [(vien, vat lieu)])]."""
        out = {}
        for p, m in self.wp_pieces if self.wp_img_w else []:
            z = j.plate_z + self._thick_of(j, m)
            xy = self.model.to_robot(p * (self.model.W / self.wp_img_w), z)
            if np.isfinite(xy).all():
                out.setdefault(z, []).append((xy, m))
        return list(out.items())

    def _thick_of(self, j, m):
        return self.table_d.thick(m) if self.wp_mixed and m and m != j.material else j.thickness

    def _pieces_dist(self, P, pcs):
        """(khoang cach vao trong phoi chua / gan diem nhat, chi so phoi do) cho tung diem."""
        d = np.array([self._inside_dist(P, xy) for xy, _ in pcs])
        return d.max(0), d.argmax(0)

    @staticmethod
    def _inside_dist(P, poly):
        """Khoang cach (mm) tu diem toi mep da giac BAT KY (loi hoac lom, vd. chu L), duong = ben trong.
        = khoang cach toi doan canh gan nhat, dau theo phep thu tia (chan / le)."""
        poly = np.asarray(poly, float)
        P = np.asarray(P, float)
        d = np.full(len(P), np.inf)
        inside = np.zeros(len(P), bool)
        for i in range(len(poly)):
            a, b = poly[i], poly[(i + 1) % len(poly)]
            ab = b - a
            t = np.clip(((P - a) @ ab) / max(ab @ ab, 1e-12), 0.0, 1.0)
            d = np.minimum(d, np.linalg.norm(P - (a + t[:, None] * ab), axis=1))
            cross = (a[1] > P[:, 1]) != (b[1] > P[:, 1])
            with np.errstate(divide='ignore', invalid='ignore'):
                xi = a[0] + (P[:, 1] - a[1]) * ab[0] / ab[1]
            inside ^= cross & (P[:, 0] < xi)
        return np.where(inside, d, -d)

    def _edge_margin(self):
        from robot.cam2 import workpiece as wp
        return float(wp.load_wp_cfg().edge_margin_mm)

    def _draw_wp_zone(self):
        if self.wp_zone_item is not None:
            self.view.scene().removeItem(self.wp_zone_item)
            self.wp_zone_item = None
        pcs = self._piece_own(self.job()) if self.model is not None else []
        if not pcs:
            return
        try:
            import cv2
            from robot.vision_work import in_region
            step = 3
            k = self.wp_img_w / self.model.W                            # pixel mo hinh -> pixel anh
            x0, y0 = np.floor(np.vstack([p for p, _ in self.wp_pieces]).min(0)).astype(int) - 4
            x1, y1 = np.ceil(np.vstack([p for p, _ in self.wp_pieces]).max(0)).astype(int) + 4
            x0, y0 = max(x0, 0), max(y0, 0)
            x1, y1 = min(x1, self.wp_img_w - 1), min(y1, int(round(self.model.H * k)) - 1)
            us, vs = np.meshgrid(np.arange(x0, x1 + 1, step), np.arange(y0, y1 + 1, step))
            uv = np.column_stack([us.ravel(), vs.ravel()]).astype(float)
            m = np.zeros(len(uv), bool)
            for z, grp in pcs:
                xy = self.model.to_robot(uv / k, z)
                ok = np.isfinite(xy).all(1)
                m[ok] |= in_region(xy[ok], margin=0.0) & (self._pieces_dist(xy[ok], grp)[0] >= self._edge_margin())
            mask = m.reshape(us.shape).astype(np.uint8) * 255
            cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            path = QtGui.QPainterPath()
            for c in cs:
                c = c.reshape(-1, 2) * step + np.array([x0, y0]) + 0.5
                path.addPolygon(QtGui.QPolygonF([QtCore.QPointF(*p) for p in c]))
                path.closeSubpath()
            pen = QtGui.QPen(QtGui.QColor('#00bcd4'), 2)
            pen.setCosmetic(True)
            self.wp_zone_item = self.view.scene().addPath(path, pen, QtGui.QBrush(QtGui.QColor(0, 188, 212, 60)))
            self.wp_zone_item.setZValue(5.5)
            self.wp_zone_item.setToolTip(f'Vùng làm việc trên phôi: cách mép phôi ≥ {self._edge_margin():g} mm, trong vùng khoan robot, '
                                         'trong khung camera')
            self.wp_area = float(m.sum()) * step * step
        except Exception as e:                                       # noqa: BLE001
            self.say(f'(không vẽ được vùng làm việc trên phôi: {e})')

    def _piece_probs(self, j):
        """-> list van de theo diem (chuoi rong = trong vung phoi) neu da nhan dien phoi, nguoc lai None."""
        pcs = self._piece_own(j)
        if not j.points:
            return None
        if not pcs:                                                  # truoc do thay nhieu loai, anh moi chua nhan dien: khong am tham dung 1 vat lieu
            return ['' if p.material else 'chưa nhận diện lại phôi (lần trước có nhiều loại)' for p in j.points] if self.wp_mixed else None
        P = np.array([[p.x, p.y] for p in j.points])
        d = np.max([self._pieces_dist(P, grp)[0] for _, grp in pcs], axis=0)
        mg = self._edge_margin()
        out = []
        for v, p in zip(d, j.points):
            w = '' if v >= mg else (f'ngoài phôi ({v:.1f} mm)' if v < 0 else f'sát mép phôi {v:.1f} < {mg:g} mm')
            if not w and self.wp_mixed and not p.material:
                w = 'phôi này chưa rõ vật liệu (chuột phải lên điểm → Vật liệu)'
            out.append(w)
        return out

    def save_wp_sample(self):
        img = self._real_still('Lưu mẫu')
        if img is None:
            return
        from robot.cam2 import workpiece as wp
        img = img.copy()                                             # vien do lai tren DUNG anh se luu (khong lay vien live cua khung khac)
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
            self.say('Chưa có mẫu dùng được: bấm "Lưu mẫu".' + (f' {fix} ảnh đang chờ sửa nhãn.' if fix else ''))
            return
        bad = [r for r in rows if not r[4]]
        txt = (f'Độ chính xác trên {n} phôi mẫu: {ok}/{n} = {ok / n * 100:.0f}%' + (' (DỪNG SỚM)' if stopped else '')
               + (f' (bỏ qua {fix} ảnh cần sửa nhãn)' if fix else '')
               + (' (ít mẫu: chưa đủ để tin; nên ≥ 10 mẫu mỗi vật liệu)' if n < 20 else ''))
        self.say(txt + ''.join(f'\n  SAI: {r[0]} nhãn {r[1]} → {r[2] or "không rõ"} ({r[3] * 100:.0f}%)' for r in bad))
        self.lbl_wp.setText(txt)

    def _draw_region(self):
        """Ve bien vung khoan (mat phoi) len anh."""
        if self.region_item is not None:
            self.view.scene().removeItem(self.region_item)
            self.region_item = None
        try:
            import cv2
            from robot.vision_work import in_region
            step = 6
            W, H = self.model.W, self.model.H
            us, vs = np.meshgrid(np.arange(0, W, step), np.arange(0, H, step))
            xy = self.model.to_robot(np.column_stack([us.ravel(), vs.ravel()]), self.job().z_top)
            ok = np.isfinite(xy).all(1)
            m = np.zeros(len(xy), bool)
            m[ok] = in_region(xy[ok], margin=0.0)
            mask = m.reshape(us.shape).astype(np.uint8) * 255
            cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            path = QtGui.QPainterPath()
            k = step / self.img_scale
            for c in cs:
                c = c.reshape(-1, 2) * k + 0.5
                path.addPolygon(QtGui.QPolygonF([QtCore.QPointF(*p) for p in c]))
                path.closeSubpath()
            pen = QtGui.QPen(QtGui.QColor('#00e676'), 2, QtCore.Qt.DashLine)
            pen.setCosmetic(True)
            self.region_item = self.view.scene().addPath(path, pen)
            self.region_item.setZValue(5)
        except Exception as e:                                       # noqa: BLE001
            self.say(f'(không vẽ được vùng khoan: {e})')

    # -------------------------------------------------------------- toa do
    def _uv(self, it):
        return np.array([[(it.pos().x() - 0.5) * self.img_scale, (it.pos().y() - 0.5) * self.img_scale]])

    def _xy(self, it):
        return self.model.to_robot(self._uv(it), self.job().z_top)[0]

    def _hover(self, sx, sy):
        uv = np.array([[(sx - 0.5) * self.img_scale, (sy - 0.5) * self.img_scale]])
        xy = self.model.to_robot(uv, self.job().z_top)[0]
        self.lbl_hover.setText(f'u {uv[0, 0]:7.1f}  v {uv[0, 1]:7.1f} px   →   X {xy[0]:8.2f}  Y {xy[1]:8.2f} mm  (z mặt phôi {self.job().z_top:g})')

    def _trim_changed(self, *_):
        if self.model is None or not hasattr(self, 'sp_dx'):
            return
        t = self.model.trim
        t.offset_x_mm, t.offset_y_mm, t.rot_z_deg = self.sp_dx.value(), self.sp_dy.value(), self.sp_rz.value()
        t.pivot_x_mm, t.pivot_y_mm = self.sp_px.value(), self.sp_py.value()
        if hasattr(self, 'tb'):
            self.refresh()

    def save_trim(self):
        save_trim(self.model.trim, CAM2_YAML)
        self.say(f'Đã lưu trim vào {CAM2_YAML.name}: dX {self.sp_dx.value():g}, dY {self.sp_dy.value():g}, xoay {self.sp_rz.value():g}°')

    # -------------------------------------------------------------- diem
    def _dropped(self, slot, sx, sy):
        if not self.view.sceneRect().contains(sx, sy):
            return
        d = self.default_depth()
        if self.cb_ask.isChecked():
            j = self.job()
            uv = np.array([[(sx - 0.5) * self.img_scale, (sy - 0.5) * self.img_scale]])
            m = self._mats_at(self.model.to_robot(uv, j.z_top), j.z_top)[0] if self.wp_mixed else ''
            dlg = DepthDialog(self.win, slot, d, self.table_d, replace(j, material=m or j.material, thickness=self._thick_of(j, m)), apply_choices=False)
            if dlg.exec() != QtWidgets.QDialog.Accepted:
                return
            slot, d = dlg.slot(), dlg.depth()
        self.add_point(slot, sx, sy, d)

    def default_depth(self):
        return self.depths[id(self.items[-1])] if self.items else 8.0

    def add_point(self, slot, sx, sy, depth, material=''):
        it = PointItem(slot, len(self.items) + 1)
        it.setPos(sx, sy)
        it.moved.connect(lambda *_: self.refresh())
        self.view.scene().addItem(it)
        self.items.append(it)
        self.depths[id(it)] = float(depth)
        if material:
            self.mats[id(it)] = material
        self.refresh()
        return it

    def delete(self, it):
        if it is None:
            return
        self.view.scene().removeItem(it)
        self.items.remove(it)
        self.depths.pop(id(it), None)
        self.mats.pop(id(it), None)
        for k, x in enumerate(self.items, 1):
            x.num = k
            x.update()
        self.refresh()

    def clear(self):
        for it in list(self.items):
            self.view.scene().removeItem(it)
        self.items.clear()
        self.depths.clear()
        self.mats.clear()
        self.refresh()

    def edit_depth(self, it):
        if it is None:
            return
        j = self.job()
        dlg = DepthDialog(self.win, it.slot, self.depths[id(it)], self.table_d, (lambda p: replace(j, material=j.mat(p), thickness=j.thick(p)))(j.points[self.items.index(it)]))
        if dlg.exec() != QtWidgets.QDialog.Accepted:
            return
        scope = dlg.cb_scope.currentIndex()
        old_slot = it.slot
        it.slot = dlg.slot()
        it.update()
        for x in self.items:
            if x is it or scope == 2 or (scope == 1 and x.slot == old_slot):
                self.depths[id(x)] = dlg.depth()
        self.refresh()

    def _menu(self, it, gpos):
        m = QtWidgets.QMenu(self.win)
        if it is None:
            m.addAction('Vừa khung', lambda: self.view.fitInView(self.view.pix, QtCore.Qt.KeepAspectRatio))
        else:
            m.addAction(f'Điểm {it.num}: độ sâu…', lambda: self.edit_depth(it))
            sub = m.addMenu('Đổi mũi')
            for b in self.table_d.bits:
                sub.addAction(QtGui.QIcon(icon_pixmap(b.slot, 18)), f'G{b.slot} Ø{b.diameter_mm:g}',
                              lambda s=b.slot: (setattr(it, 'slot', s), it.update(), self.refresh()))
            sub = m.addMenu('Vật liệu')
            cur = self.mats.get(id(it), '')
            for k, name in [('', 'Tự động (theo phôi / ô Vật liệu)')] + [(k, x.name) for k, x in self.table_d.materials.items()]:
                a = sub.addAction(name, lambda k=k: self._set_mat(it, k))
                a.setCheckable(True)
                a.setChecked(k == cur)
            m.addAction('Xóa điểm', lambda: self.delete(it))
        m.exec(gpos)

    def _cur(self):
        r = self.tb.currentRow()
        return self.items[r] if 0 <= r < len(self.items) else None

    def _scene_sel(self):
        sel = [k for k, it in enumerate(self.items) if it.isSelected()]
        if sel and self.tb.currentRow() != sel[0]:
            self.tb.blockSignals(True)
            self.tb.selectRow(sel[0])
            self.tb.blockSignals(False)

    def _table_sel(self):
        r = self.tb.currentRow()
        self.view.scene().blockSignals(True)
        for k, it in enumerate(self.items):
            it.setSelected(k == r)
        self.view.scene().blockSignals(False)

    # -------------------------------------------------------------- job
    def job(self):
        j = dr.Job(material=self.cb_mat.currentData() if hasattr(self, 'cb_mat') else 'plywood',
                   plate_z=self.sp_plate.value() if hasattr(self, 'sp_plate') else 103.0,
                   thickness=self.sp_thick.value() if hasattr(self, 'sp_thick') else 15.0,
                   held=int(self.cb_held.currentData()) if hasattr(self, 'cb_held') else 0,
                   keep_tool=self.cb_keep.isChecked() if hasattr(self, 'cb_keep') else False,
                   camera=self.model.source if self.model is not None else '')
        for it in getattr(self, 'items', []):
            uv = self._uv(it)[0]
            x, y = self.model.to_robot(uv[None], j.z_top)[0]
            j.points.append(dr.DrillPoint(it.slot, round(float(x), 3), round(float(y), 3), self.depths[id(it)],
                                          round(float(uv[0]), 2), round(float(uv[1]), 2), self.mats.get(id(it), '')))
        if j.points and self.wp_mixed:
            for p, m in zip(j.points, self._mats_at([[p.x, p.y] for p in j.points], j.z_top)):
                p.material = p.material or m
        for it, p in zip(getattr(self, 'items', []), j.points):          # phoi loai khac: do day rieng -> X, Y tinh lai o dung mat phoi do
            if p.material and p.material != j.material:
                t = self.table_d.thick(p.material)
                if abs(t - j.thickness) > 1e-6:
                    p.thickness = t
                    p.x, p.y = (round(float(c), 3) for c in self.model.to_robot(self._uv(it), j.z_at(p))[0])
        return j

    def _mats_at(self, P, z):
        """Vat lieu nhan dien duoc cua phoi chua / gan nhat tung diem; '' = khong ro / chua nhan dien."""
        pcs = self._piece_xy(z)
        if not pcs:
            return [''] * len(P)
        return [pcs[i][1] for i in self._pieces_dist(np.asarray(P, float), pcs)[1]]

    def _set_mat(self, it, m):
        if m:
            self.mats[id(it)] = m
        else:
            self.mats.pop(id(it), None)
        self.refresh()

    def refresh(self, *_):
        if not hasattr(self, 'tb'):
            return
        j = self.job()
        rows, probs = dr.check_job(j, self.table_d) if j.points else ([], [])
        pp = self._piece_probs(j) if rows else None
        if pp:
            for i, (row, w) in enumerate(zip(rows, pp)):
                if w:
                    row['problems'] = list(row['problems']) + [w]
                    probs = list(probs) + [f'điểm {i + 1}: {w}']
        seen = self._mats_at(self.model.to_robot(np.vstack([self._uv(it) for it in self.items]), j.z_top), j.z_top) if j.points and self.model is not None else []
        names = {k: m.name for k, m in self.table_d.materials.items()}
        self.tb.setRowCount(len(j.points))
        for r, (p, it, row) in enumerate(zip(j.points, self.items, rows)):
            mt = names.get(row['material'], row['material'])
            if id(it) in self.mats:
                mt += ' (tay' + (f'; nhận diện: {names.get(seen[r], seen[r])})' if seen[r] and seen[r] != row['material'] else ')')
            elif self.wp_mixed and not p.material:
                mt = '?'
            vals = [str(r + 1), f'G{p.slot} Ø{row["diameter"]:g}', f'{p.u:.1f}', f'{p.v:.1f}', f'{p.x:.2f}', f'{p.y:.2f}',
                    f'{p.depth:g} mm', f'{row["protrusion"]:g}', f'{row["z_bottom"]:g}', f'{row["rpm"]:.0f}', f'{row["feed_mm_min"]:g}', mt,
                    'OK' if not row['problems'] else '; '.join(row['problems'])]
            for c, v in enumerate(vals):
                cell = QtWidgets.QTableWidgetItem(v)
                if c == 1:
                    cell.setIcon(QtGui.QIcon(icon_pixmap(p.slot, 16)))
                if c == 11 and '(tay; nhận diện' in v:
                    cell.setForeground(QtGui.QColor('#ef6c00'))
                if c == 12:
                    cell.setForeground(QtGui.QColor('#2e7d32' if not row['problems'] else '#c62828'))
                if c == 6:
                    cell.setToolTip('Bấm đúp để chọn độ sâu')
                self.tb.setItem(r, c, cell)
            bad = bool(row['problems'])
            if it.bad != bad:
                it.bad = bad
                it.update()
        n_by = {b.slot: sum(1 for p in j.points if p.slot == b.slot) for b in self.table_d.bits}
        warn = '' if self.sim or self.model.source == 'calib' else ' · <b style="color:#b00020">camera CHƯA hiệu chuẩn</b>'
        self.lbl_sum.setText(f'{len(j.points)} điểm (' + ', '.join(f'G{k}: {v}' for k, v in n_by.items() if v) + f') · mặt phôi z = {" / ".join(f"{z:g}" for z in sorted({j.z_at(p) for p in j.points} or {j.z_top}))} mm'
                             + (f' · <b style="color:#c62828">{len(probs)} vấn đề</b>' if probs else (' · hợp lệ' if j.points else '')) + warn)

    def save_job(self, path=None):
        if not path:
            path, _ = QtWidgets.QFileDialog.getSaveFileName(self.win, 'Lưu job khoan', str(self.job_file), 'Job (*.json)')
            if not path:
                return None
        p = self.job().save(path)
        self.say(f'Đã lưu job: {p}')
        return p

    def open_job(self):
        fn, _ = QtWidgets.QFileDialog.getOpenFileName(self.win, 'Mở job khoan', str(self.job_file.parent), 'Job (*.json)')
        if not fn:
            return
        try:
            j = dr.Job.load(fn)
        except Exception as e:                                       # noqa: BLE001  (file khac kieu / hong)
            QtWidgets.QMessageBox.warning(self.win, 'Không mở được job', f'{type(e).__name__}: {e}')
            return
        self.load_job(j)

    def load_job(self, j):
        if not self.sim and j.camera != 'calib':                     # job mo phong: X, Y cua camera gia lap, khong duoc thanh 'calib'
            QtWidgets.QMessageBox.warning(self.win, 'Không mở job này', f'Job này không lập từ camera 2 đã hiệu chuẩn (camera = "{j.camera or "?"}"): '
                                          'tọa độ không dùng được để khoan thật. Mở ở MÔ PHỎNG › Khoan tự động.')
            return
        self.clear()
        self.cb_mat.setCurrentIndex(max(0, self.cb_mat.findData(j.material)))
        self.sp_plate.setValue(j.plate_z)
        self.sp_thick.setValue(j.thickness)
        if self.sim:
            self.cb_held.setCurrentIndex(max(0, self.cb_held.findData(j.held)))
        self.cb_keep.setChecked(j.keep_tool)
        for p in j.points:
            uv = np.array([[p.u, p.v]]) if p.u is not None and j.camera == self.model.source else self.model.robot_to_pixel([[p.x, p.y]], j.z_at(p))
            self.add_point(p.slot, uv[0, 0] / self.img_scale + 0.5, uv[0, 1] / self.img_scale + 0.5, p.depth, p.material)
        for s in j.thick_notes(self.table_d):
            self.say(f'⚠ Độ dày phôi: {s}. Kiểm tra ô "Dày phôi" trước khi chạy.')

    # -------------------------------------------------------------- chay
    def say(self, s):
        self.log.appendPlainText(s)

    def run(self, *_):
        real = not self.sim
        if real:
            why = self.win.gate.held_block()
            if why:
                QtWidgets.QMessageBox.warning(self.win, 'Chưa chạy được', why)
                return
        j = self.job()
        rows, probs = dr.check_job(j, self.table_d)
        pp = self._piece_probs(j)
        if pp:
            probs = list(probs) + [f'điểm {i + 1}: {w}' for i, w in enumerate(pp) if w]
        if probs:
            QtWidgets.QMessageBox.warning(self.win, 'Job chưa hợp lệ', '\n'.join(probs[:15]))
            return
        path = self.save_job(self.job_file)
        args = ['--job', str(path), '--override', f'{self.sp_ov.value():g}']
        if real:
            if self.live is not None:                                # dong bang khung hien tai lam anh job
                self.grab_real()
            if self.img_kind not in ('real',):
                QtWidgets.QMessageBox.warning(self.win, 'Không chạy thật', 'Ảnh đang hiện không phải ảnh camera 2 THẬT vừa chụp.\n'
                                              'Bấm 📷 Chụp camera 2, đặt điểm rồi chạy.')
                return
            if j.camera != 'calib':
                QtWidgets.QMessageBox.warning(self.win, 'Không chạy thật', 'Camera 2 CHƯA hiệu chuẩn: tọa độ X, Y là từ mô hình giả lập.\n'
                                              'Hiệu chuẩn trước (docs/vision/camera2_huong_dan.md).')
                return
            why = plc_blocked(self.win)
            if why:
                QtWidgets.QMessageBox.warning(self.win, 'Không chạy được', why)
                return
            if self.cb_step.isChecked():
                args.append('--step')
            held = f'Spindle đang gắn G{j.held}' if j.held else 'Đầu kẹp spindle TRỐNG'
            title = f'Khoan THẬT {len(j.points)} lỗ'
            if not self.win.gate.before_start(title, [
                    'Robot đang ở HOME (các khớp về 0)', held + '; các lỗ gá còn lại chứa đúng mũi G1..G3',
                    f'Phôi {" + ".join(self.table_d.materials[m].name for m in j.mats())} (dày {j.thick_text()}) đã kẹp chặt, KHÔNG xê dịch sau khi chụp ảnh',
                    'Đã chạm thử 1 điểm để đối chiếu X, Y, z (d_tool + độ nhô mũi)',
                    'Có che chắn, kính bảo hộ',
                    'GX Works2 monitor / chương trình khác đã ngắt khỏi PLC']):
                return
            ok, why = free_plc_for_cli(self.win)
            if not ok:
                QtWidgets.QMessageBox.warning(self.win, 'Không chạy được', why)
                return
            args += ['--real', '--stdin-keys']                       # khong --confirm-home: CLI doi D325 = 3
            self.con.start(TOOL, args, real=True, title=title)
            return
        self.con.start(TOOL, args, real=False, title='Khoan giả lập')

    def _on_state(self, on):
        real = on and self.con.real
        self.lbl_state.setText('ĐANG CHẠY THẬT · PLC thật' if real else ('Đang chạy giả lập' if on else 'Chưa chạy'))
        self.lbl_state.setStyleSheet('color: white; font-weight: bold; padding: 3px; background: '
                                     + ('#b00020' if real else ('#2e7d32' if on else '#777')))
        self.b_next.setEnabled(real and self.cb_step.isChecked())
        self.b_stop.setEnabled(on)
        for x in (self.b_run, self.cb_mat, self.sp_plate, self.sp_thick, self.cb_keep, self.sp_ov, self.cb_step):
            x.setEnabled(not on)
        self.cb_held.setEnabled(self.sim and not on)
        ps = getattr(self.win, 'pulse', None)
        if ps is not None and hasattr(ps, 'b_live'):
            ps.b_live.setEnabled(not real)
            if getattr(ps, 'jogp', None) is not None:
                ps.jogp.chk_real.setEnabled(not real)
            if getattr(ps, 'spinp', None) is not None and not ps.spinp.real_active():
                ps.spinp.chk_real.setEnabled(not real)

    def _on_line(self, ln):
        import re
        m = re.search(r'\[(\d+)/(\d+)\] (.*)', ln)
        if m:
            self.lbl_state.setText(f'Bước {m.group(1)}/{m.group(2)}: {m.group(3)}')

    def shutdown(self):
        self.stop_live()
        if self.wp_job is not None:
            self.wp_job.wait(3000)
        self.con.shutdown()
