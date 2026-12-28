"""Nguon anh camera 2: camera that (cv2 DirectShow), file, hoac anh GIA LAP (robot/sim_camera.py).
Camera that (2026-12-23 da quet tren may: camera 2 = chi so 0, 1920x1080, DirectShow cho chinh tay focus 0..250 va exposure).
Chi so co the doi khi cam lai USB: dung find_camera() (tim camera thay marker) roi luu `camera.index`.
`camera.focus` / `camera.exposure` khac null -> tat tu dong, khoa gia tri do moi lan mo camera (auto_lock() do va de xuat).
"""
import numpy as np

from .config import load_cam2


def _settle(cap, n):
    f = None
    for _ in range(n):
        ok, fr = cap.read()
        if ok:
            f = fr
    return f


def open_camera(cc=None, index=None, locks=True, fourcc=None):
    """Mo camera (DirectShow), dat do phan giai; locks=True: ap khoa focus / exposure trong cc (null = de tu dong).
    fourcc='MJPG': anh nen, may nay 1920x1080 duoc 30 hinh/s (mac dinh YUY2 khong nen chi 5 hinh/s). Phai dat SAU do phan giai."""
    import cv2
    cc = cc or load_cam2()
    idx = cc.index if index is None else index
    if idx is None:
        raise RuntimeError('cam2_config.yaml camera.index = null: chon chi so camera truoc (tools/cam2_tool.py find)')
    cap = cv2.VideoCapture(int(idx), cv2.CAP_DSHOW)
    if not cap.isOpened():
        cap.release()
        raise RuntimeError(f'khong mo duoc camera {idx} (dang mo o app khac, vd. app Camera Windows?)')
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, cc.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cc.height)
    if fourcc:
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
    if locks:
        if cc.focus is not None:
            cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
            cap.set(cv2.CAP_PROP_FOCUS, float(cc.focus))
        else:
            cap.set(cv2.CAP_PROP_AUTOFOCUS, 1)
        if cc.exposure is not None:
            cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)
            cap.set(cv2.CAP_PROP_EXPOSURE, float(cc.exposure))
        else:
            cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.75)
        if cc.wb_temp is not None:                       # khoa can bang trang: mau anh khong troi theo vat trong khung / den
            cap.set(cv2.CAP_PROP_AUTO_WB, 0)
            cap.set(cv2.CAP_PROP_WB_TEMPERATURE, float(cc.wb_temp))
        else:
            cap.set(cv2.CAP_PROP_AUTO_WB, 1)
    return cap


def grab_real(cc=None):
    """Mo camera, bo `drop_frames` khung dau, lay trung binh `average_frames` khung -> anh BGR uint8."""
    cc = cc or load_cam2()
    cap = open_camera(cc)
    try:
        _settle(cap, cc.drop_frames)
        acc, n = None, 0
        for _ in range(max(1, cc.average_frames)):
            ok, f = cap.read()
            if not ok:
                continue
            acc = f.astype(np.float32) if acc is None else acc + f
            n += 1
        if not n:
            raise RuntimeError('camera khong tra khung hinh')
        return (acc / n).round().astype(np.uint8)
    finally:
        cap.release()


def list_cameras(n=6):
    """Thu mo chi so 0..n-1 -> [(chi so, rong, cao)]. MO camera that: chi goi khi nguoi dung yeu cau."""
    import cv2
    out = []
    for i in range(n):
        cap = cv2.VideoCapture(i, cv2.CAP_DSHOW)
        if cap.isOpened():
            ok, f = cap.read()
            if ok:
                out.append((i, f.shape[1], f.shape[0]))
        cap.release()
    return out


def find_camera(cc=None, n=6, log=print):
    """MO lan luot camera 0..n-1 o do phan giai cc, dem marker cham + co dinh thay duoc.
    -> (chi so tot nhat hoac None, [(chi so, rong, cao, [id thay duoc])]). Camera 2 = camera thay nhieu marker nhat."""
    from . import markers as mk
    cc = cc or load_cam2()
    want = set(cc.touch_ids) | set(cc.fixed_ids)
    rows = []
    for i in range(n):
        try:
            cap = open_camera(cc, index=i, locks=False)
        except RuntimeError:
            continue
        try:
            f = _settle(cap, max(15, cc.drop_frames))
        finally:
            cap.release()
        if f is None:
            continue
        ids = sorted(k for k in mk.detect(f, cc.dictionary) if k in want)
        rows.append((i, f.shape[1], f.shape[0], ids))
        log(f'camera {i}: {f.shape[1]}x{f.shape[0]}, marker thay duoc {ids}')
    best = max(rows, key=lambda r: len(r[3]), default=None)
    return (best[0] if best and best[3] else None), rows


def sharpness(img, dict_name='DICT_4X4_50'):
    """Do net (phuong sai Laplacian) quanh vung co marker; khong thay marker -> nua giua anh."""
    import cv2
    from . import markers as mk
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
    c = np.array(list(mk.detect(img, dict_name).values()), float).reshape(-1, 2)
    H, W = g.shape
    if len(c):
        x0, y0 = np.maximum(c.min(0) - 80, 0).astype(int)
        x1, y1 = np.minimum(c.max(0) + 80, [W, H]).astype(int)
    else:
        x0, y0, x1, y1 = W // 4, H // 4, 3 * W // 4, 3 * H // 4
    return float(cv2.Laplacian(g[y0:y1, x0:x1], cv2.CV_64F).var()), len(c)


def _gray_mean(cap, k=3):
    """-> (do sang trung binh, ti le diem chay sang >= 250) trung binh k khung."""
    import cv2
    ms, cs = [], []
    for _ in range(k):
        ok, fr = cap.read()
        if ok:
            g = cv2.cvtColor(fr, cv2.COLOR_BGR2GRAY)
            ms.append(g.mean())
            cs.append((g >= 250).mean())
    return (float(np.mean(ms)), float(np.mean(cs))) if ms else (0.0, 0.0)


def _sharp_med(cap, dict_name, wait=15, k=3):
    """Cho ong kinh dung (bo `wait` khung) roi lay trung vi do net cua k khung (bot khung nhoe luc ong kinh dang chay)."""
    _settle(cap, wait)
    v = []
    for _ in range(k):
        ok, fr = cap.read()
        if ok:
            v.append(sharpness(fr, dict_name)[0])
    return float(np.median(v)) if v else 0.0


def auto_lock(cc=None, index=None, log=print):
    """MO camera that: de tu chinh sang -> chon muc exposure tay cho do sang bang luc tu dong; tat autofocus, quet focus tim net nhat (vung marker).
    -> dict(focus, exposure, sharp, sharp_auto, markers). KHONG ghi file: goi save_camera_keys neu muon khoa."""
    import cv2
    cc = cc or load_cam2()
    cap = open_camera(cc, index=index, locks=False)
    try:
        f = _settle(cap, 40)
        if f is None:
            raise RuntimeError('camera khong tra khung hinh')
        nm = sharpness(f, cc.dictionary)[1]
        s_auto = _sharp_med(cap, cc.dictionary, wait=0)
        mean_auto = float(_gray_mean(cap)[0])
        log(f'tu dong: net {s_auto:.0f}, {nm} marker, do sang trung binh {mean_auto:.0f}')
        # CAP_PROP_EXPOSURE doc luc dang tu dong KHONG dung (may nay: bao -4 nhung anh = muc -6) ->
        # quet muc tay, chon muc cho do sang gan luc tu dong nhat, khong chay sang (> 0,5 % diem >= 250)
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)
        exp, best_d = None, None
        for e in range(-11, 0):
            if not cap.set(cv2.CAP_PROP_EXPOSURE, float(e)):
                continue
            _settle(cap, 6)
            m, clip = _gray_mean(cap)
            log(f'  exposure {e:3d}: do sang {m:.0f}, chay {clip * 100:.2f} %')
            d = abs(m - mean_auto) + (1000 if clip > 0.005 else 0)
            if best_d is None or d < best_d:
                exp, best_d = e, d
        if exp is None:
            cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.75)
        else:
            cap.set(cv2.CAP_PROP_EXPOSURE, float(exp))
            _settle(cap, 6)
        cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
        fmax = 255.0                                       # dat ngoai dai -> camera tu choi, get tra gia tri cu: thu tu lon xuong
        for cand in (1023, 1000, 511, 500, 255, 250, 127, 100):
            if cap.set(cv2.CAP_PROP_FOCUS, float(cand)) and cap.get(cv2.CAP_PROP_FOCUS) == cand:
                fmax = float(cand)
                break
        score = {}

        def meas(v):
            v = int(round(min(max(v, 0), fmax)))
            if v not in score:
                cap.set(cv2.CAP_PROP_FOCUS, float(v))
                score[v] = _sharp_med(cap, cc.dictionary)
                log(f'  focus {v:4d}: net {score[v]:.0f}')
            return score[v]

        step = max(5, int(fmax // 25))
        best, v = 0, 0
        while v <= fmax:                                   # quet tho, dung khi da qua dinh ro rang
            meas(v)
            best = max(score, key=score.get)
            if v - best >= 3 * step and score[v] < 0.3 * score[best]:
                break
            v += step
        c = best
        for v in range(c - step, c + step + 1, max(1, step // 5)):   # quet min quanh dinh
            meas(v)
        best = max(score, key=score.get)
        return dict(focus=best, exposure=exp, sharp=score[best], sharp_auto=s_auto, markers=nm, focus_max=fmax, mean_auto=mean_auto)
    finally:
        cap.set(cv2.CAP_PROP_AUTOFOCUS, 1)
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.75)
        cap.release()


class LiveCamera:
    """Doc camera that lien tuc trong luong nen (de xem truc tiep, anh nen cc.live_fourcc). Ap khoa focus / exposure nhu grab_real.
    average() dung duoc cho hieu chuan: do 2026-12-23 goc ChArUco MJPG lech YUY2 0,12 px = bang do lap lai YUY2 0,105 px.
    latest() -> (khung moi nhat hoac None, so khung da doc); average(k) -> trung binh k khung MOI; stop() bat buoc goi."""

    def __init__(self, cc=None):
        import threading
        from collections import deque
        self.cc = cc or load_cam2()
        self.cap = open_camera(self.cc, fourcc=self.cc.live_fourcc or None)
        self._lock = threading.Lock()
        self._buf = deque(maxlen=max(1, self.cc.average_frames))
        self._n, self._run, self.error = 0, True, ''
        self._t = threading.Thread(target=self._loop, daemon=True)
        self._t.start()

    def _loop(self):
        import time
        fails = 0
        while self._run:
            ok, f = self.cap.read()
            if not ok:
                fails += 1
                if fails > 50:
                    self.error = 'camera khong tra khung hinh (rut cap? app khac chiem?)'
                    self._run = False
                time.sleep(0.02)
                continue
            fails = 0
            with self._lock:
                self._buf.append(f)
                self._n += 1

    @property
    def running(self):
        return self._run

    def latest(self):
        with self._lock:
            return (self._buf[-1] if self._buf else None), self._n

    def recent(self):
        """Trung binh cac khung dang co trong bo dem (khong cho) -> anh BGR uint8 hoac None. Bot nhieu cho nhan dien khi xem truc tiep."""
        with self._lock:
            fr = list(self._buf)
        return np.mean([f.astype(np.float32) for f in fr], axis=0).round().astype(np.uint8) if fr else None

    def average(self, k=None, timeout=5.0):
        """Cho k khung MOI (sau luc goi) roi lay trung binh -> anh BGR uint8."""
        import time
        k = max(1, min(k or self.cc.average_frames, self._buf.maxlen))
        n0, t0 = self._n, time.time()
        while self._n < n0 + k:
            if not self._run or time.time() - t0 > timeout:
                raise RuntimeError(self.error or 'het thoi gian cho khung hinh')
            time.sleep(0.01)
        with self._lock:
            fr = list(self._buf)[-k:]
        return (np.mean([f.astype(np.float32) for f in fr], axis=0)).round().astype(np.uint8)

    def stop(self):
        self._run = False
        if self._t.is_alive():
            self._t.join(timeout=2.0)
        self.cap.release()


def read_file(path):
    import cv2
    img = cv2.imdecode(np.fromfile(str(path), np.uint8), cv2.IMREAD_COLOR)   # duong dan co dau tieng Viet
    if img is None:
        raise RuntimeError(f'khong doc duoc anh {path}')
    return img


def sim_image(x=0.0, y=400.0, theta_deg=0.0):
    """Anh camera 2 GIA LAP (xam -> BGR), phoi theo config.ini [workpiece] tai (x, y, theta). Chi de thu GUI."""
    from ..vision_work import WorkVision
    img = WorkVision().render(x, y, theta_deg)
    if img.dtype != np.uint8:
        img = np.clip(img * (255.0 if img.max() <= 1.0 else 1.0), 0, 255).astype(np.uint8)
    return np.dstack([img] * 3) if img.ndim == 2 else img


def _warp_onto(img, gt, sheet, px_per_mm, origin_xy, z):
    """Dan to in `sheet` (goc tren-trai tai origin_xy, truc u theo +x, v theo -y robot) len mat z cua anh `img` (camera gt)."""
    import cv2
    h, w = sheet.shape[:2]
    src = np.array([[0, 0], [w, 0], [w, h], [0, h]], np.float32)
    P = np.array([[origin_xy[0] + u / px_per_mm, origin_xy[1] - v / px_per_mm, z] for u, v in src])
    H = cv2.getPerspectiveTransform(src - 0.5, gt.project(P).astype(np.float32))
    warped = cv2.warpPerspective(sheet, H, (img.shape[1], img.shape[0]), flags=cv2.INTER_AREA)
    mask = cv2.warpPerspective(np.full_like(sheet, 255), H, (img.shape[1], img.shape[0]), flags=cv2.INTER_AREA)
    a = mask.astype(np.float32) / 255.0
    return (img * (1 - a) + warped * a).astype(np.uint8)


def sim_marker_image(cc=None, plate_z=103.0, paper=0.1, seed=0):
    """Anh camera 2 GIA LAP co dan to marker cham (touch_ids) + to marker co dinh (fixed_ids) tren mat ga.
    -> (anh BGR, {id: (x, y, z) THAT cua tam marker}). Chi de TAP quy trinh hieu chuan trong GUI / tu kiem."""
    from . import markers as mk
    from .config import Trim
    from .model import CameraModel
    cc = cc or load_cam2()
    gt = CameraModel.from_sim(trim=Trim())
    rng = np.random.default_rng(seed)
    img = np.clip(rng.normal(70, 3, (gt.H, gt.W)), 0, 255).astype(np.uint8)
    dpi, gap = 150, 25.0
    pxmm = dpi / 25.4
    truth = {}
    z = plate_z + paper
    for ids, org in ((cc.touch_ids, (-120.0, 470.0)), (cc.fixed_ids, (-120.0, 590.0))):
        sheet = mk.make_sheet(ids, cc.marker_mm, dpi=dpi, cols=4, gap_mm=gap, dict_name=cc.dictionary)
        img = _warp_onto(img, gt, sheet, pxmm, org, z)
        m, g = int(round(cc.marker_mm * pxmm)), int(round(gap * pxmm))
        for k, i in enumerate(ids):
            r, c = divmod(k, 4)
            cx, cy = g + c * (m + g) + m / 2, g + r * (m + g + int(8 * pxmm)) + m / 2
            truth[int(i)] = (org[0] + cx / pxmm, org[1] - cy / pxmm, z)
    img = np.clip(img + rng.normal(0, 1.5, img.shape), 0, 255).astype(np.uint8)
    return np.dstack([img] * 3), truth
