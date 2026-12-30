"""GUI chup mau phoi huan luyen YOLO bang camera 2 (vung khoan), dung thong so trong cam2_config.yaml. KHONG noi PLC, khong dieu khien robot.

    GUI_camera2.bat   (nhap dup)      hoac      .venv\\Scripts\\python.exe GUI_camera2.py

Moi phien 40 muc (5 phien) chi cach dat phoi. CHUP -> chuong trinh ve vien tung phoi -> chon vat lieu -> "vien sat" / "chua sat".
Luu vao calibration/cam2/material_samples/ (cung dinh dang nut "Luu mau phoi": .png + .json LabelMe, them muc "meta": phien, muc).
Xuat len Roboflow: xuat_roboflow.bat. Huong dan: docs/vision/chup_mau_phoi.md.
"""
import json
import os
import sys

os.environ.setdefault('QT_API', 'pyside6')
import cv2  # noqa: E402
import numpy as np  # noqa: E402
from qtpy import QtCore, QtGui, QtWidgets  # noqa: E402

from robot.cam2 import devices, source as src, workpiece as wp  # noqa: E402
from robot.cam2.config import load_cam2  # noqa: E402
from robot.cam2.model import load_model  # noqa: E402

SESSIONS = ['1 · Ánh sáng bình thường', '2 · Tối hơn (tắt bớt đèn)', '3 · Sáng hơn / có nắng', '4 · Đèn lệch một bên (có bóng đổ)',
            '5 · Ngày khác, miếng CHƯA từng chụp (để kiểm tra)']
TEST_SESSION = 5
THICK_MM = 20.0                                                  # do day phoi gia dinh khi tinh vung tim
KINDS = (('– chọn –', ''), ('Ván ép', 'plywood'), ('PVC foam', 'pvc_foam'), ('Vật liệu khác', 'khac'), ('Không phải phôi (bỏ)', 'bo'))
NAMES = {'plywood': 'Ván ép', 'pvc_foam': 'PVC foam', 'khac': 'Vật liệu khác'}
COLORS = {'plywood': (0, 140, 255), 'pvc_foam': (255, 90, 0), 'khac': (180, 0, 180), 'bo': (120, 120, 120), '': (0, 0, 220)}

SINGLE = ['miếng CHỮ NHẬT ở giữa gá, đặt thẳng', 'miếng CHỮ NHẬT ở giữa gá, xoay chéo khoảng 45°', 'miếng VUÔNG ở góc trên trái',
          'miếng VUÔNG ở góc dưới phải, xoay khoảng 30°', 'miếng TAM GIÁC ở giữa gá', 'miếng TAM GIÁC ở góc trên phải, quay ngược lại',
          'miếng CHỮ L ở giữa gá', 'miếng CHỮ L ở góc dưới trái, xoay 90°', 'miếng TRÒN hoặc bo góc, ở giữa',
          'miếng VÁT / hình bất kỳ, nằm sát mép gá', 'một miếng thò ra ngoài mép gá khoảng 2 cm', 'HAI miếng cùng loại, cách nhau ít nhất 2 cm',
          'miếng ĐÃ KHOAN / bẩn, hoặc lật mặt sau']
BOTH = ['gỗ và foam cạnh nhau, cách 2–3 cm', 'đổi chỗ: cái ở trên xuống dưới', 'gỗ và foam ở hai góc chéo nhau', 'gỗ TO, foam NHỎ',
        'foam TO, gỗ NHỎ', 'gỗ và foam CÙNG hình dạng', 'BA miếng: 2 gỗ + 1 foam', 'BA miếng: 2 foam + 1 gỗ']
EMPTY = ['bỏ thêm một tờ GIẤY TRẮNG nhỏ (giống foam, không phải phôi)', 'bỏ thêm miếng BÌA / giấy nâu (giống gỗ, không phải phôi)',
         'bỏ thêm DỤNG CỤ (tua vít, thước, bút)', 'bỏ thêm băng dính, ốc vít, mùn khoan']


def build_plan():
    """40 muc: (nhom, loi dan, tap vat lieu mong doi)."""
    p = [('Gá trống', 'KHÔNG đặt gì lên gá', set())]
    for mat, ten in (('plywood', 'GỖ ÉP'), ('pvc_foam', 'PVC FOAM')):
        p += [(f'Chỉ {ten}', t, {mat}) for t in SINGLE]
    p += [('Cả hai loại', t, {'plywood', 'pvc_foam'}) for t in BOTH]
    p += [('Không có phôi', 'gá trống, ' + t, set()) for t in EMPTY]
    p.append(('Vật liệu khác', 'một miếng MICA / NHÔM / nhựa khác (không phải gỗ ép, không phải PVC foam)', {'khac'}))
    return p


PLAN = build_plan()


class Cam2Window(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('Camera 2 – chụp mẫu phôi huấn luyện YOLO')
        self.cc, self.live, self.shown = load_cam2(), None, -1
        self.img, self.polys, self.cbs, self.crop = None, [], [], None
        self.done, self.saved, self.item = {}, [], 0
        try:
            self.model = load_model()
        except Exception:                                        # noqa: BLE001
            self.model = None
        c = QtWidgets.QWidget()
        self.setCentralWidget(c)
        h = QtWidgets.QHBoxLayout(c)
        left = QtWidgets.QVBoxLayout()
        h.addLayout(left, 3)
        self.lbl_task = QtWidgets.QLabel()
        self.lbl_task.setWordWrap(True)
        self.lbl_task.setStyleSheet('font-size: 19px; background: #fffbe6; border: 2px solid #e0c060; padding: 8px; color: #222')
        left.addWidget(self.lbl_task)
        self.view = QtWidgets.QLabel('Chưa có hình')
        self.view.setAlignment(QtCore.Qt.AlignCenter)
        self.view.setMinimumSize(640, 420)
        self.view.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Ignored)
        self.view.setStyleSheet('background: #222; color: #ddd')
        left.addWidget(self.view, 1)
        self.lbl_cam = QtWidgets.QLabel()
        self.lbl_cam.setWordWrap(True)
        left.addWidget(self.lbl_cam)

        right = QtWidgets.QVBoxLayout()
        h.addLayout(right, 2)
        top = QtWidgets.QHBoxLayout()
        self.cb_ses = QtWidgets.QComboBox()
        self.cb_ses.addItems(['Phiên ' + s for s in SESSIONS])
        self.cb_ses.setFocusPolicy(QtCore.Qt.NoFocus)
        self.cb_ses.currentIndexChanged.connect(self._session_changed)
        top.addWidget(self.cb_ses, 1)
        top.addWidget(self._btn('Mở lại camera', self.start_cam))
        right.addLayout(top)
        self.lbl_prog = QtWidgets.QLabel()
        self.lbl_prog.setWordWrap(True)
        right.addWidget(self.lbl_prog)
        self.lst = QtWidgets.QListWidget()
        self.lst.setFocusPolicy(QtCore.Qt.NoFocus)
        self.lst.currentRowChanged.connect(self._pick)
        right.addWidget(self.lst, 1)

        self.b_shot = self._btn('📷  CHỤP  (phím cách)', self.shoot, '#1565c0')
        right.addWidget(self.b_shot)
        self.box = QtWidgets.QGroupBox('Xem viền (đánh số trên hình) và chọn vật liệu')
        bl = QtWidgets.QVBoxLayout(self.box)
        self.form = QtWidgets.QFormLayout()
        bl.addLayout(self.form)
        self.b_ok = self._btn('✔  VIỀN SÁT – Lưu  (Enter)', lambda: self.save(False), '#2e7d32')
        self.b_fix = self._btn('✖  CHƯA SÁT / SÓT PHÔI – Lưu để sửa trên Roboflow  (X)', lambda: self.save(True), '#ef6c00')
        bl.addWidget(self.b_ok)
        bl.addWidget(self.b_fix)
        bl.addWidget(self._btn('Chụp lại  (Esc)', self.retake))
        right.addWidget(self.box)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self._btn('Bỏ qua mục này', self.skip))
        row.addWidget(self._btn('Xóa ảnh vừa lưu', self.undo))
        row.addWidget(self._btn('Chụp ảnh nền (gá trống)', self.save_reference))
        row.addWidget(self._btn('Mở thư mục', self.open_dir))
        right.addLayout(row)
        self.lbl_msg = QtWidgets.QLabel()
        self.lbl_msg.setWordWrap(True)
        right.addWidget(self.lbl_msg)

        for key, fn in (('Space', self.shoot), ('Return', lambda: self.save(False)), ('Enter', lambda: self.save(False)),
                        ('X', lambda: self.save(True)), ('Escape', self.retake)):
            QtGui.QShortcut(QtGui.QKeySequence(key), self, activated=fn)
        self.t_view = QtCore.QTimer(self, interval=80)
        self.t_view.timeout.connect(self._show_live)
        self.scan()
        self._session_changed()
        self.start_cam()

    def _btn(self, text, slot, color=None):
        b = QtWidgets.QPushButton(text)
        b.clicked.connect(lambda *_: slot())
        b.setFocusPolicy(QtCore.Qt.NoFocus)                      # phim cach / Enter luon theo phim tat
        if color:
            b.setStyleSheet(f'QPushButton {{ background: {color}; color: white; font-weight: bold; padding: 10px }} QPushButton:disabled {{ background: #bbb }}')
        return b

    def msg(self, t, color='#2e7d32'):
        self.lbl_msg.setText(t)
        self.lbl_msg.setStyleSheet(f'color: {color}; font-weight: bold')

    # ------------------------------------------------------------ camera
    def start_cam(self):
        self.stop_cam()
        self.cc = load_cam2()
        bad = ''
        try:
            devs = devices.devices()                             # chi so cv2 -> (ten, duong dan); camera ao khong co duong dan USB
        except Exception:                                        # noqa: BLE001
            devs = None
        if devs is not None and (self.cc.index is None or self.cc.index >= len(devs) or devs[self.cc.index][1].count('#') < 3):
            bad = f'Chỉ số {self.cc.index} không phải camera USB (camera 2 chưa cắm, hoặc đổi chỉ số).'
        if bad:
            self.lbl_cam.setText(f'<b style="color:#b00020">{bad}</b> Cắm camera 2, sửa camera.index ở CALIBRATION › Camera 2 bước 0 nếu cần, rồi bấm "Mở lại camera".')
            return
        try:
            self.live = src.LiveCamera(self.cc)
        except Exception as e:                                   # noqa: BLE001
            self.lbl_cam.setText(f'<b style="color:#b00020">Không mở được camera 2:</b> {e}. Tắt xem trực tiếp ở GUI chính / app Camera, rồi bấm "Mở lại camera".')
            return
        cal = 'đã hiệu chuẩn' if self.model is not None and self.model.source == 'calib' else 'CHƯA hiệu chuẩn (tìm trên cả ảnh)'
        refs = len(wp.reference_files())
        self.lbl_cam.setText(f'<b style="color:#2e7d32">● Camera 2</b> (chỉ số {self.cc.index}) · nét {self.cc.focus} · phơi sáng {self.cc.exposure} · '
                             f'cân bằng trắng {self.cc.wb_temp} K · {cal} · {refs} ảnh gá trống')
        self.shown = -1
        self.t_view.start()

    def stop_cam(self):
        self.t_view.stop()
        lv, self.live = self.live, None
        if lv is not None:
            lv.stop()

    def _show_live(self):
        lv = self.live
        if lv is None or self.img is not None:
            return
        if not lv.running:
            err = lv.error
            self.stop_cam()
            self.lbl_cam.setText(f'<b style="color:#b00020">Camera dừng:</b> {err}')
            return
        f, n = lv.latest()
        if f is not None and n != self.shown:
            self.shown = n
            self._paint(f)

    def _paint(self, bgr):
        k = min(self.view.width() / bgr.shape[1], self.view.height() / bgr.shape[0])
        v = np.ascontiguousarray(cv2.resize(bgr, (max(1, int(bgr.shape[1] * k)), max(1, int(bgr.shape[0] * k))),
                                            interpolation=cv2.INTER_AREA if k < 1 else cv2.INTER_CUBIC))
        h, w = v.shape[:2]
        self.view.setPixmap(QtGui.QPixmap.fromImage(QtGui.QImage(v.data, w, h, 3 * w, QtGui.QImage.Format_BGR888).copy()))

    # ------------------------------------------------------------ ke hoach
    def session(self):
        return self.cb_ses.currentIndex() + 1

    def scan(self):
        """Doc cac mau da luu -> {(phien, muc)}."""
        self.done = {}
        for p in wp.SAMPLE_DIR.glob('*.json') if wp.SAMPLE_DIR.exists() else []:
            try:
                m = json.loads(p.read_text(encoding='utf-8')).get('meta') or {}
            except (OSError, ValueError):
                continue
            if m and p.with_suffix('.png').exists():
                k = (m.get('phien'), m.get('muc'))
                self.done[k] = self.done.get(k, 0) + 1

    def _next_open(self, start=0):
        s = self.session()
        for i in list(range(start, len(PLAN))) + list(range(0, start)):
            if (s, i) not in self.done:
                return i
        return start % len(PLAN)

    def _session_changed(self, *_):
        self.retake()                                            # anh dang xem thuoc phien cu: bo, tranh ghi nham phien
        self.item = 0
        self.item = self._next_open()
        self.refresh()

    def refresh(self):
        s = self.session()
        self.lst.blockSignals(True)
        self.lst.clear()
        for i, (g, t, _) in enumerate(PLAN):
            ok = (s, i) in self.done
            it = QtWidgets.QListWidgetItem(f'{"✔" if ok else "○"} {i + 1:2d}. {g}: {t}')
            it.setForeground(QtGui.QColor('#2e7d32' if ok else '#444'))
            self.lst.addItem(it)
        self.lst.setCurrentRow(self.item)
        self.lst.blockSignals(False)
        g, t, _ = PLAN[self.item]
        self.lbl_task.setText(f'<b>Mục {self.item + 1}/{len(PLAN)} · {g}:</b> {t}<br><small>Phiên {SESSIONS[s - 1]} · đổi vị trí và góc so với ảnh trước, rút tay ra rồi chụp</small>')
        n = sum((s, i) in self.done for i in range(len(PLAN)))
        total = sum((a, i) in self.done for a in range(1, 6) for i in range(len(PLAN)))
        other = len(list(wp.SAMPLE_DIR.glob('*.png')) if wp.SAMPLE_DIR.exists() else []) - sum(self.done.values())
        self.lbl_prog.setText(f'Phiên này <b>{n}/{len(PLAN)}</b> · tổng <b>{total}/{5 * len(PLAN)}</b> · nên chụp phiên 1 và 4 rồi huấn luyện thử'
                              + (f' · {other} ảnh cũ ngoài kế hoạch' if other else ''))

    def _pick(self, row):
        if row >= 0 and row != self.item:
            self.item = row
            self.retake()
            self.refresh()

    def skip(self):
        self.item = self._next_open(self.item + 1)
        self.retake()
        self.refresh()

    # ------------------------------------------------------------ chup + xem vien
    def shoot(self):
        if self.img is not None:
            return
        if self.live is None:
            self.msg('Chưa mở được camera.', '#b00020')
            return
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        try:
            img = self.live.average()
            rs, err = self.detect(img)
        except Exception as e:                                   # noqa: BLE001
            self.msg(f'Chụp lỗi: {e}', '#b00020')
            return
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()
        self.review(img, rs, err)

    def detect(self, img):
        roi = roi_s = None
        if self.model is not None and self.model.source == 'calib':
            roi, roi_s = wp.roi_masks(self.model, self.model.plate_z + THICK_MM, img.shape)
        self.roi_s = roi_s
        rs = wp.detect_all(img, None, None, roi, roi_s)
        ok = [r for r in rs if r.ok]
        return ok, '' if ok or not rs else rs[0].msg

    def review(self, img, rs, err=''):
        self.img = img
        self.polys = [np.asarray(r.poly_px, float) for r in rs]
        want = PLAN[self.item][2]
        self.cbs = []
        while self.form.rowCount():
            self.form.removeRow(0)
        for i, r in enumerate(rs, 1):
            cb = QtWidgets.QComboBox()
            for a, b in KINDS:
                cb.addItem(a, b)
            guess = 'bo' if not want else 'khac' if want == {'khac'} else r.material
            cb.setCurrentIndex(max(0, cb.findData(guess)))
            cb.setFocusPolicy(QtCore.Qt.ClickFocus)
            cb.currentIndexChanged.connect(self._upd)
            self.form.addRow(f'Phôi {i}:', cb)
            self.cbs.append(cb)
        if not rs:
            self.form.addRow(QtWidgets.QLabel('Không thấy phôi nào.' + (f' ({err})' if err else '') + (' Gá có phôi thì bấm CHƯA SÁT.' if want else '')))
        self.box.setEnabled(True)
        self.b_shot.setEnabled(False)
        self._upd()
        self.msg('Phóng to mép phôi: sát thì bấm Enter, lệch / sót thì bấm X.', '#1565c0')

    def _upd(self, *_):
        """Ve lai vien theo vat lieu dang chon, cat quanh ga cho to."""
        ready = all(cb.currentData() for cb in self.cbs)
        self.b_ok.setEnabled(ready)
        self.b_fix.setEnabled(ready)
        if self.img is None:
            return
        v = self.img.copy()
        for i, (q, cb) in enumerate(zip(self.polys, self.cbs), 1):
            col = COLORS.get(cb.currentData(), COLORS[''])
            cv2.polylines(v, [q.round().astype(np.int32)], True, col, 2)
            cv2.putText(v, str(i), tuple(int(a) for a in q.mean(0)), cv2.FONT_HERSHEY_SIMPLEX, 1.2, col, 3)
        pts = list(self.polys)
        if getattr(self, 'roi_s', None) is not None and self.roi_s.any():
            ys, xs = np.nonzero(self.roi_s)
            pts.append(np.array([[xs.min(), ys.min()], [xs.max(), ys.max()]], float))
        if pts:
            a = np.vstack(pts)
            x0, y0 = np.maximum(a.min(0) - 40, 0).astype(int)
            x1, y1 = np.minimum(a.max(0) + 40, [v.shape[1], v.shape[0]]).astype(int)
            v = v[y0:y1, x0:x1]
        self._paint(v)

    def retake(self):
        self.img, self.polys, self.cbs, self.shown = None, [], [], -1
        while self.form.rowCount():
            self.form.removeRow(0)
        self.box.setEnabled(False)
        self.b_shot.setEnabled(True)

    def save(self, fix):
        if self.img is None or not all(cb.currentData() for cb in self.cbs):
            return
        pieces = [(q, cb.currentData()) for q, cb in zip(self.polys, self.cbs) if cb.currentData() != 'bo']
        want, got = PLAN[self.item][2], {m for _, m in pieces}
        if not fix and got != want:                              # "sat" ma thieu / thua loai: hoi lai, tranh nhan sai
            names = lambda s: ', '.join(NAMES[m] for m in sorted(s)) or 'không có phôi'   # noqa: E731
            if QtWidgets.QMessageBox.question(self, 'Khác với mục đang chụp', f'Mục này cần: {names(want)}\nĐang ghi: {names(got)}\n\n'
                                              'Vẫn lưu là "viền sát"?') != QtWidgets.QMessageBox.Yes:
                return
        s = self.session()
        try:
            p = wp.save_sample(self.img, pieces, fix)
            j = p.with_suffix('.json')
            d = json.loads(j.read_text(encoding='utf-8'))
            d['meta'] = dict(phien=s, muc=self.item, mo_ta=f'{PLAN[self.item][0]}: {PLAN[self.item][1]}')
            j.write_text(json.dumps(d, indent=1, ensure_ascii=False), encoding='utf-8')
        except OSError as e:
            self.msg(f'KHÔNG lưu được: {e}', '#b00020')
            return
        self.saved.append(p)
        self.scan()
        self.item = self._next_open(self.item + 1)
        self.retake()
        self.refresh()
        self.msg(f'✔ Đã lưu {p.name}' + (' (cần sửa viền trên Roboflow)' if fix else ''), '#ef6c00' if fix else '#2e7d32')

    def undo(self):
        """Chi xoa anh do lan mo GUI nay luu."""
        if not self.saved:
            self.msg('Không có ảnh nào vừa lưu trong lần mở này.', '#777')
            return
        p = self.saved.pop()
        try:
            m = json.loads(p.with_suffix('.json').read_text(encoding='utf-8')).get('meta') or {}
        except (OSError, ValueError):
            m = {}
        for x in ('.png', '.json'):
            p.with_suffix(x).unlink(missing_ok=True)
        self.scan()
        if m:
            self.retake()
            self.cb_ses.setCurrentIndex(m['phien'] - 1)
            self.item = m['muc']
        self.retake()
        self.refresh()
        self.msg(f'Đã xóa {p.name}. Chụp lại mục này.', '#ef6c00')

    def save_reference(self):
        """Them anh ga TRONG lam nen do vien (giong CALIBRATION > Camera 2 buoc 6). Nen dung anh sang -> vien sat hon."""
        if self.live is None:
            self.msg('Chưa mở được camera.', '#b00020')
            return
        if QtWidgets.QMessageBox.question(self, 'Ảnh nền', 'Gá đang TRỐNG HOÀN TOÀN?\nẢnh này dùng để tìm phôi, cả ở tab Khoan.') != QtWidgets.QMessageBox.Yes:
            return
        ok, m = wp.save_reference(self.live.average())
        self.msg(('✔ ' if ok else '✖ ') + m, '#2e7d32' if ok else '#b00020')

    def open_dir(self):
        wp.SAMPLE_DIR.mkdir(parents=True, exist_ok=True)
        QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(str(wp.SAMPLE_DIR)))

    def closeEvent(self, e):
        self.stop_cam()
        super().closeEvent(e)


def main():
    app = QtWidgets.QApplication(sys.argv)
    w = Cam2Window()
    w.resize(1500, 880)
    w.show()
    sys.exit(app.exec())


if __name__ == '__main__':
    main()
