"""Tim phoi tren ga trang + nhan dien vat lieu (2 loai truoc mat: van ep / PVC foam) tu anh camera 2.

1. Tham chieu: nhieu anh GA TRONG (save_reference, toi da REF_MAX) -> calibration/cam2/material_empty/*.png + .json (4 goc ga, pixel);
   tu chon anh co anh sang giong nhat.
2. Tim phoi (detect): chi xet BEN TRONG ga trang (ban go ben ngoai cung mau van go). Anh tham chieu duoc nan theo 4 goc ga hien tai
   (homography), can bang trang theo mat ga trong tham chieu, chinh do sang theo trung vi ty so tren mat ga.
   Mat na = (sai khac mau Lab > diff_thr) HOAC (canh moi: Canny anh hien tai, bo canh co san trong tham chieu) -> dong, lap lo,
   lay khoi lon nhat -> hinh chu nhat nho nhat (minAreaRect). PVC trang tren ga trang: chu yeu nho canh + bong do (day 15 mm).
3. Vat lieu (classify) tren vung phoi (co lai vao trong): sac do Lab (C), mau vang (b), do sang L, van (do lech sang sau khi bo
   thanh phan thap tan), huong van (tensor cau truc). Luat nguong (cam2_config.yaml workpiece:), khong can huan luyen:
   van ep = C cao + b > 0 hoac van ro co huong; PVC foam = C thap + min + sang. Khac -> 'khong ro'.
Nguong mac dinh dat tu anh ga trong 2026-12-23 (ga C 8.8 truoc can bang, ban go C 15..17, van 28) -> CAN chinh bang anh phoi that.
Phoi nho ra ngoai mep ga: chi phan nam tren ga duoc tim.
"""
import json
from dataclasses import dataclass, field

import numpy as np

from .config import CALIB_DIR, CAM2_YAML

REF_PNG = CALIB_DIR / 'material_empty.png'
REF_JSON = CALIB_DIR / 'material_empty.json'
REF_DIR = CALIB_DIR / 'material_empty'      # nhieu anh ga trong: empty_<ngay>_<gio>.png + .json
REF_MAX = 20
LABELS = {'plywood': 'Ván ép', 'pvc_foam': 'PVC foam', '': 'không rõ'}


@dataclass
class WpCfg:
    inset_px: int = 8                 # bo vien ga (px) khi tim phoi (ke tim / mep ga)
    diff_thr: float = 5.0             # sai khac mau Lab (dE) coi la phoi (do 2026-12-23: ga khong che dE ~1, PVC that dE ~7,7)
    edge_lo: int = 10                 # Canny (canh PVC tren ga trang chi ~11 muc xam)
    edge_hi: int = 30
    min_area_mm2: float = 1500.0      # phoi nho hon -> coi nhu khong co
    ply_chroma_min: float = 12.0      # van ep: sac do C (sau can bang trang) toi thieu
    ply_b_min: float = 6.0            # van ep: mau vang b toi thieu
    ply_tex_min: float = 3.0          # hoac van >= muc nay ...
    ply_coh_min: float = 0.30         # ... va co huong ro (0..1)
    pvc_chroma_max: float = 10.0      # PVC foam: sac do toi da
    pvc_tex_max: float = 6.0          # PVC foam: van toi da (be mat min)
    pvc_l_min: float = 55.0           # PVC foam: do sang L toi thieu (0..100)
    ext_mm: float = 60.0              # tim phoi ca NGOAI mep ga toi muc nay (phoi tho ra ngoai ga)
    diff_out_thr: float = 12.0        # nguong dE ngoai ga (nen ban go co van -> cao hon trong ga)
    refine_px: int = 30               # do lai canh: tim trong +- muc nay quanh canh da khop tu vien mat na
    yolo_model: str = ''              # duong dan .onnx (tinh tu PC_Code); '' = TAT. Co: vat lieu do YOLO quyet dinh (robot/cam2/yolo.py)
    yolo_conf: float = 0.5            # nguong tin cay cua YOLO
    edge_margin_mm: float = 10.0      # vung lam viec tren phoi: cach mep phoi toi thieu


def load_wp_cfg():
    c = WpCfg()
    try:
        import yaml
        y = (yaml.safe_load(CAM2_YAML.read_text(encoding='utf-8')) or {}).get('workpiece') or {}
        for k, v in y.items():
            if hasattr(c, k) and v is not None:
                setattr(c, k, type(getattr(c, k))(v))
    except Exception:                                              # noqa: BLE001
        pass
    return c


@dataclass
class WpResult:
    ok: bool
    msg: str
    poly_px: np.ndarray = None        # (4, 2) hinh chu nhat phoi tren anh goc
    contour_px: np.ndarray = None     # (n, 2) duong vien thuc
    size_mm: tuple = (float('nan'), float('nan'))
    material: str = ''                # plywood / pvc_foam / '' (khong ro)
    conf: float = 0.0                 # 0..1
    feats: dict = field(default_factory=dict)
    plate_px: np.ndarray = None       # 4 goc ga dung de tim
    note: str = ''

    @property
    def label(self):
        return LABELS.get(self.material, self.material)


# ------------------------------------------------------------------ tham chieu ----
# Nhieu anh ga trong (moi dieu kien sang 1-2 anh) trong REF_DIR, toi da REF_MAX; detect() tu chon anh sang giong nhat (pick_reference).
# Anh cu material_empty.png (2026-12-23) van dung chung, khong tinh vao REF_MAX, khong bi thay.
_thumbs = {}                              # duong dan -> (mtime, anh thu nho 1/8, goc, da do goc?)


def reference_files():
    """Cac anh ga trong dung duoc (.png co .json kem), cu -> moi."""
    fs = [REF_PNG] if REF_PNG.exists() and REF_JSON.exists() else []
    return fs + sorted(p for p in REF_DIR.glob('empty_*.png') if p.with_suffix('.json').exists())


def _ref_info(p):
    d = json.loads(p.with_suffix('.json').read_text(encoding='utf-8'))
    return np.asarray(d['corners_px'], np.float32), float(d.get('mm_per_px') or 0.47), bool(d.get('measured', True))


def _small(img):
    import cv2
    return cv2.resize(img, None, fx=1 / 8, fy=1 / 8, interpolation=cv2.INTER_AREA).astype(np.float32)


def _light_diff(a, b, corners):
    """Khac nhau ve anh sang giua 2 anh thu nho (muc xam): vanh ban quanh ga (trung vi) + mat ga (phan vi 10: phoi che toi ~90 % van dung),
    sau khi bu do sang chung (detect cung bu) + phat nhe khi phai bu nhieu."""
    import cv2
    full = np.zeros(a.shape[:2], np.uint8)
    cv2.fillConvexPoly(full, (np.asarray(corners) / 8).round().astype(np.int32), 255)
    k = np.ones((3, 3), np.uint8)
    ring = (cv2.dilate(full, k, iterations=8) > 0) & ~(cv2.dilate(full, k, iterations=3) > 0)
    inner = cv2.erode(full, k, iterations=2) > 0
    g = float(np.median(a[ring] / np.maximum(b[ring], 1.0)))
    d = np.abs(a - np.clip(b * g, 0, 255)).mean(2)
    return float(np.median(d[ring]) + np.percentile(d[inner], 10) + 10 * abs(np.log(max(g, 1e-3))))


def rank_references(img):
    """-> [(diem, duong dan)], giong nhat truoc. Chi anh cung kich thuoc."""
    import cv2
    a, out = _small(img), []
    for p in reference_files():
        mt = p.stat().st_mtime
        if p not in _thumbs or _thumbs[p][0] != mt:
            im = cv2.imread(str(p))
            if im is None:
                continue
            _thumbs[p] = (mt, _small(im), _ref_info(p)[0])
        _, b, c = _thumbs[p]
        if a.shape == b.shape:
            out.append((_light_diff(a, b, c), p))
    return sorted(out, key=lambda t: t[0])


def save_reference(img):
    """Them 1 anh ga TRONG (png + json goc ga) vao REF_DIR. Du REF_MAX -> thay anh co anh sang GIONG anh moi nhat. -> (ok, msg)."""
    import time
    import cv2
    from . import plate as pt
    r = pt.find_plate(img)
    if r.ok:
        corners, mmpp, how = np.asarray(r.corners_px), r.mm_per_px, f'{r.purple}/4 góc tím, khớp {r.fit_px:.1f} px'
    else:                                                         # vd. marker che mep ga: muon goc cua anh gan nhat da do duoc
        prev = [_ref_info(p) for p in reference_files()]
        prev = [q for q in prev if q[2]]
        if not prev:
            return False, f'không thấy gá trắng: {r.msg}'
        corners, mmpp, how = prev[-1][0], prev[-1][1], 'không tự nhận ra gá: dùng vị trí gá của ảnh trống trước, CHỈ đúng nếu camera / gá chưa xê dịch'
    REF_DIR.mkdir(parents=True, exist_ok=True)
    mine = [p for p in reference_files() if p != REF_PNG]
    drop = next((p for _, p in rank_references(img) if p in mine), mine[0]) if len(mine) >= REF_MAX else None
    base = REF_DIR / f'empty_{time.strftime("%Y%m%d_%H%M%S")}'
    p, k = base.with_suffix('.png'), 1
    while p.exists():
        k += 1
        p = base.with_name(f'{base.name}_{k}.png')
    if not cv2.imwrite(str(p), img):
        return False, f'không ghi được {p}'
    p.with_suffix('.json').write_text(json.dumps({'corners_px': np.asarray(corners).astype(float).round(2).tolist(), 'mm_per_px': float(mmpp),
                                                  'size': [img.shape[1], img.shape[0]], 'measured': bool(r.ok)}, indent=1), encoding='utf-8')
    if drop is not None:                                          # xoa SAU khi anh moi da ghi xong
        drop.unlink()
        drop.with_suffix('.json').unlink()
        _thumbs.pop(drop, None)
    n = len([q for q in reference_files() if q != REF_PNG])
    return True, (f'đã lưu {p.name} ({n}/{REF_MAX} ảnh; {how})' + (f'. Đủ {REF_MAX} ảnh: đã thay {drop.name} (ánh sáng giống nhất)' if drop else ''))


def load_reference(img=None):
    """-> (anh, goc (4,2), mm/px, goc do that?, ten file) hoac None. Co img -> anh trong co anh sang giong nhat, khong -> anh moi nhat."""
    import cv2
    if img is not None:
        rk = rank_references(img)
        p = rk[0][1] if rk else None
    else:
        p = None
    if p is None:
        fs = reference_files()
        if not fs:
            return None
        p = fs[-1]
    return (cv2.imread(str(p)), *_ref_info(p), p.name)


# ------------------------------------------------------------------ dac trung ----
def _gain(img, mask):
    """He so tung kenh lam vung mask thanh xam trung tinh."""
    m = img[mask > 0].reshape(-1, 3).astype(np.float32).mean(0)
    return m.mean() / np.maximum(m, 1.0)


def _apply(img, g):
    return np.clip(img.astype(np.float32) * g, 0, 255).astype(np.uint8)


def _maps(img_wb):
    """Ban do dung chung (tinh 1 lan cho ca anh): L, a, b (Lab), thanh phan cao tan, gradient."""
    import cv2
    lab = cv2.cvtColor(img_wb, cv2.COLOR_BGR2LAB).astype(np.float32)
    g = cv2.cvtColor(img_wb, cv2.COLOR_BGR2GRAY).astype(np.float32)
    gx = cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3)
    return dict(L=lab[..., 0] * 100 / 255, a=lab[..., 1] - 128, b=lab[..., 2] - 128,
                hp=g - cv2.GaussianBlur(g, (0, 0), 8),                 # bo thanh phan thap tan (bong, do doc sang)
                jxx=gx * gx, jyy=gy * gy, jxy=gx * gy)


def _feat(M, sel):
    """Van (tex, coh) do ben vung: vet but, vet xuoc, mep con sot = diem lech > 4 lan do lech thuong -> bo (ca lan can 4 px).
    Truoc day 1 vet but xanh tren PVC lam tex 4, coh 0,9 = 'van go' -> 'khong ro' (anh 2026-12-26). Van go that trai deu -> khong bi bo."""
    import cv2
    a, b = M['a'][sel], M['b'][sel]
    hp = M['hp'][sel]
    med = np.median(hp)
    tex = float(1.4826 * np.median(np.abs(hp - med)))
    odd = cv2.dilate(((np.abs(M['hp'] - med) > max(4 * tex, 3.0)) & sel).astype(np.uint8), np.ones((9, 9), np.uint8)) > 0
    keep = sel & ~odd
    if keep.sum() < 0.3 * sel.sum():
        keep = sel
    jxx, jyy, jxy = M['jxx'][keep].mean(), M['jyy'][keep].mean(), M['jxy'][keep].mean()
    coh = float(np.sqrt((jxx - jyy) ** 2 + 4 * jxy ** 2) / max(jxx + jyy, 1e-6))   # 0 = khong huong, 1 = van song song
    return dict(L=float(np.median(M['L'][sel])), a=float(np.median(a)), b=float(np.median(b)),
                C=float(np.median(np.hypot(a, b))), tex=tex, coh=coh, n=int(sel.sum()))


def features(img_wb, mask):
    """img_wb: anh da can bang trang (BGR). mask: vung phoi. -> dict dac trung."""
    return _feat(_maps(img_wb), mask > 0)


def _sig(x, w):
    return float(1.0 / (1.0 + np.exp(-np.clip(x / w, -30, 30))))


def scores(f, cfg=None):
    """Nguong MEM (sigmoid quanh tung nguong) -> (p_ply, p_pvc, muc khop tot nhat 0..1).
    p_ply + p_pvc = 1. Muc khop thap (< 0,3) = khong giong loai nao -> 'khong ro'."""
    c = cfg or load_wp_cfg()
    col = _sig(f['C'] - c.ply_chroma_min, 2.0) * _sig(f['b'] - c.ply_b_min, 2.0)
    tex = _sig(f['tex'] - c.ply_tex_min, 0.7) * _sig(f['coh'] - c.ply_coh_min, 0.06)
    dark = _sig(c.pvc_l_min - f['L'], 5.0)
    ply = 0.8 * max(col, tex) + 0.2 * dark
    pvc = (_sig(c.pvc_chroma_max - f['C'], 1.5) * _sig(c.pvc_tex_max - f['tex'], 1.0) * _sig(f['L'] - c.pvc_l_min, 5.0)
           * (0.7 + 0.3 * _sig(c.ply_coh_min - f['coh'], 0.06)))
    tot = ply + pvc + 1e-9
    return ply / tot, pvc / tot, max(ply, pvc)


def classify(f, cfg=None):
    """-> (material, conf, ly do). conf = xac suat loai thang (nguong mem)."""
    c = cfg or load_wp_cfg()
    p_ply, p_pvc, fit = scores(f, c)
    if fit < 0.3:
        return '', 0.0, f'không giống loại nào (khớp {fit * 100:.0f}%)'
    mat, conf = ('plywood', p_ply) if p_ply >= p_pvc else ('pvc_foam', p_pvc)
    if conf < 0.6:
        return '', conf, f'lưỡng lự (ván ép {p_ply * 100:.0f}%, PVC {p_pvc * 100:.0f}%)'
    if mat == 'plywood':
        cues = [n for n, ok in (('màu vàng nâu', f['C'] >= c.ply_chroma_min and f['b'] >= c.ply_b_min),
                                ('vân gỗ có hướng', f['tex'] >= c.ply_tex_min and f['coh'] >= c.ply_coh_min),
                                ('tối hơn gá', f['L'] < c.pvc_l_min)) if ok]
        return mat, conf, ', '.join(cues) or 'gần ngưỡng'
    return mat, conf, 'trắng, mịn, không màu'


def tile_vote(M, core, mmpp, cfg=None, tile_mm=40.0):
    """Chia vung phoi thanh o ~tile_mm, cham tung o (nguong mem) -> (p_ply trung binh, p_pvc, so o, ti le o dong y)."""
    c = cfg or load_wp_cfg()
    t = max(16, int(round(tile_mm / mmpp)))
    ys, xs = np.nonzero(core)
    if len(xs) == 0:
        return None
    pp, ww, win = [], [], []
    for y0 in range(ys.min(), ys.max() + 1, t):
        for x0 in range(xs.min(), xs.max() + 1, t):
            sub = core[y0:y0 + t, x0:x0 + t] > 0
            if sub.sum() < 0.6 * t * t:
                continue
            sel = np.zeros(core.shape, bool)
            sel[y0:y0 + t, x0:x0 + t] = sub
            a, b, _ = scores(_feat(M, sel), c)
            pp.append(a)
            ww.append(sub.sum())
    if not pp:
        return None
    pp, ww = np.array(pp), np.array(ww, float)
    p_ply = float((pp * ww).sum() / ww.sum())
    agree = float(((pp >= 0.5) == (p_ply >= 0.5)).mean())
    return p_ply, 1.0 - p_ply, len(pp), agree


# ------------------------------------------------------------------ tim phoi ----
def roi_masks(model, z, shape, cfg=None, step=4):
    """(roi, roi_s) bool cung co anh: roi = vung khoan robot (duong xanh la tren GUI) tai mat phoi z -> noi DUY NHAT xet vat lieu;
    roi_s = roi noi rong edge_margin + 10 mm -> do vien trong roi_s + ca mat ga (bien xanh khong bi coi nham la mep phoi)."""
    import cv2
    from ..vision_work import in_region
    c = cfg or load_wp_cfg()
    H, W = shape[:2]
    us, vs = np.meshgrid(np.arange(0, W, step), np.arange(0, H, step))
    k = model.W / W
    xy = model.to_robot(np.column_stack([us.ravel(), vs.ravel()]).astype(float) * k, z)
    ok = np.isfinite(xy).all(1)
    out = []
    for mg in (0.0, -(c.edge_margin_mm + 10.0)):
        m = np.zeros(len(xy), np.uint8)
        m[ok] = in_region(xy[ok], margin=mg)
        out.append(cv2.resize(m.reshape(us.shape), (us.shape[1] * step, us.shape[0] * step), interpolation=cv2.INTER_NEAREST)[:H, :W] > 0)
    return tuple(out)


def detect(img, ref=None, cfg=None, roi=None, roi_s=None):
    """Phoi LON NHAT (hoac WpResult ok=False). Nhieu phoi: detect_all."""
    return detect_all(img, ref, cfg, roi, roi_s)[0]


def detect_all(img, ref=None, cfg=None, roi=None, roi_s=None):
    """Nhu _detect_classic (vien do bang anh ga trong); neu cau hinh yolo_model thi vat lieu lay tu YOLO."""
    c = cfg or load_wp_cfg()
    rs = _detect_classic(img, ref, c, roi, roi_s)
    if c.yolo_model:
        from . import yolo
        rs = yolo.apply(img, rs, c)
    return rs


def _detect_classic(img, ref=None, cfg=None, roi=None, roi_s=None):
    """-> list WpResult, lon truoc; moi khoi roi nhau = 1 phoi, tach vien + nhan vat lieu RIENG. Khong co phoi -> [1 ket qua ok=False].
    Hai phoi cach nhau < ~10 mm bi dinh thanh 1 (MORPH_CLOSE 21 px).
    roi / roi_s (roi_masks): gioi han vung xet vat lieu / vung do vien. None = khong gioi han (nhu cu)."""
    import cv2
    from . import plate as pt
    c = cfg or load_wp_cfg()
    ref = ref if ref is not None else load_reference(img)
    if ref is None:
        return [WpResult(False, 'chưa có ảnh gá trống: chụp ở CALIBRATION › Camera 2, bước 6')]
    rimg, rc, mmpp = ref[:3]
    measured = ref[3] if len(ref) > 3 else True
    if rimg.shape != img.shape:
        return [WpResult(False, f'ảnh gá trống {rimg.shape[1]}x{rimg.shape[0]} khác ảnh hiện tại {img.shape[1]}x{img.shape[0]}')]
    note = ''
    r = pt.find_plate(img)
    if not measured:                                              # goc anh trong la uoc luong: khong nan anh (nan theo goc sai = lech ca anh)
        corners, note = rc, 'ảnh gá trống không đo được góc: so thẳng, không bù xê dịch'
    elif r.ok:
        corners = np.asarray(r.corners_px, np.float32)
        if np.abs(corners - rc).max() > 25:                       # nhan nham (phoi che ke tim) -> dung goc tham chieu
            corners, note = rc, 'góc gá lệch nhiều so với ảnh trống: dùng góc ảnh trống'
    else:
        corners, note = rc, f'không nhận được gá ({r.msg}): dùng góc ảnh trống'
    Hm, _ = cv2.findHomography(rc, corners)
    H_, W_ = img.shape[:2]
    rw = cv2.warpPerspective(rimg, Hm, (W_, H_), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    pm = np.zeros((H_, W_), np.uint8)
    cv2.fillConvexPoly(pm, corners.round().astype(np.int32), 255)
    pm = cv2.erode(pm, np.ones((3, 3), np.uint8), iterations=c.inset_px)
    g = _gain(rw, pm)                                             # mat ga trong tham chieu = trang trung tinh
    rw_b, cur_b = _apply(rw, g), _apply(img, g)
    sel = pm > 0
    # do sang chung (den, may): ty so tren VANH BAN ngoai ga (phoi lon che gan het ga -> khong lay tren mat ga, 2026-12-23 PVC)
    full = np.zeros((H_, W_), np.uint8)
    cv2.fillConvexPoly(full, corners.round().astype(np.int32), 255)
    ring = (cv2.dilate(full, np.ones((3, 3), np.uint8), iterations=60) > 0) & ~(cv2.dilate(full, np.ones((3, 3), np.uint8), iterations=20) > 0)
    ratio = np.median(cur_b[ring].astype(np.float32) / np.maximum(rw_b[ring].astype(np.float32), 1.0), axis=0) if ring.any() else np.ones(3)
    ratio = np.clip(ratio, 0.8, 1.25)
    from .config import load_cam2
    if load_cam2().wb_temp is not None:                           # WB da khoa: mau khong troi -> chi bu DO SANG chung (1 so);
        ratio = np.full(3, float(np.mean(ratio)))                 # bu tung kenh theo van ban go lam lech mat ga o anh live MJPG (2026-12-23 PVC)
    rw_b = _apply(rw_b, ratio)
    lc = cv2.cvtColor(cv2.GaussianBlur(cur_b, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    lr = cv2.cvtColor(cv2.GaussianBlur(rw_b, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    lc[..., 0] *= 100 / 255
    lr[..., 0] *= 100 / 255
    dE = np.linalg.norm(lc - lr, axis=2)
    mm0 = mmpp if mmpp > 0 else 0.47
    ext = cv2.dilate(full, np.ones((3, 3), np.uint8), iterations=max(1, int(round(c.ext_mm / mm0)))) > 0
    # ngoai ga: chi giu khoi DAY (phoi tran ra ngoai); vien mong quanh ke tim / lech anh bi mo bo (2026-12-23 plywood_2)
    m_out = ((dE > c.diff_out_thr) & ext & ~(full > 0)).astype(np.uint8) * 255
    m_out = cv2.morphologyEx(m_out, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15)))
    if roi_s is not None:
        ext &= roi_s | (full > 0)                                 # do vien CA MIENG tren mat ga: cat theo vung xanh roi moi khop canh -> vien lech
        m_out[:] = 0                                              # do trang / do vat tren ban sat ga luc dinh luc khong -> vien nhay; van ep tran ra ngoai: _color_seg tu noi
    m_diff = (((dE > c.diff_thr) & sel).astype(np.uint8) * 255) | m_out
    gc = cv2.GaussianBlur(cv2.cvtColor(cur_b, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    gr = cv2.GaussianBlur(cv2.cvtColor(rw_b, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    e_cur = cv2.Canny(gc, c.edge_lo, c.edge_hi)
    e_ref = cv2.dilate(cv2.Canny(gr, c.edge_lo, c.edge_hi), np.ones((7, 7), np.uint8))
    m_edge = cv2.dilate(((e_cur > 0) & (e_ref == 0) & sel).astype(np.uint8) * 255, np.ones((5, 5), np.uint8))
    m = cv2.morphologyEx(m_diff | m_edge, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (21, 21)))
    cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    fill = np.zeros_like(m)
    cv2.drawContours(fill, cs, -1, 255, -1)                      # lap lo (PVC: chi co vien)
    fill = cv2.morphologyEx(fill, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15)))
    fill[~ext] = 0
    # bo dai mong (~<40 px) dinh vao phoi (vien ke tim, mep ga lech) - khong thi minAreaRect phinh ra ca mat ga
    fill = cv2.morphologyEx(fill, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (41, 41)))
    mmpp = r.mm_per_px if (r.ok and np.isfinite(r.mm_per_px)) else mmpp

    def piece(fill, others):                                      # 1 khoi -> 1 phoi; others = vung cac khoi khac (khong lan sang)
        fill, seg = _color_seg(fill, lc, ext & ~others, full > 0, roi=roi, overhang=roi_s is None)
        cs, _ = cv2.findContours(fill, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cs = [q for q in cs if _overlap(q, pm)]                     # chi khoi cham vao ga (vat la tren ban: bo)
        feats_d = dict(diff_px=int((m_diff > 0).sum()), edge_px=int((m_edge > 0).sum()), color_seg=seg)
        if not cs:
            return WpResult(False, 'không thấy phôi trên gá (giống ảnh gá trống)', plate_px=corners, feats=feats_d, note=note)
        cnt = max(cs, key=cv2.contourArea)
        area_mm2 = cv2.contourArea(cnt) * mmpp ** 2
        if area_mm2 < c.min_area_mm2:
            return WpResult(False, f'vùng khác ảnh trống quá nhỏ ({area_mm2:.0f} mm²): không coi là phôi', plate_px=corners,
                            feats=feats_d, note=note)
        rect = cv2.minAreaRect(cnt)
        # do lai canh sat: sai khac MAU (a, b) - bong do chi lam toi, khong doi mau; yeu qua thi dung dE day du
        dab = cv2.GaussianBlur(np.linalg.norm(lc[..., 1:] - lr[..., 1:], axis=2), (0, 0), 1.5)
        dEs = cv2.GaussianBlur(dE, (0, 0), 1.5)
        box, shape = _fit_poly_contour(fill)                           # da giac bat ky: N canh khop ben vung tu vien mat na
        if box is None:
            box, shape = cv2.boxPoints(rect), 'poly'
        # giong-phoi: gan mau trung binh cua chinh phoi (anh hien tai) -> cao trong phoi, tut o mep du nen la ga trang hay ban go
        # (phoi tran ra ngoai ga: dab doi chieu anh trong tut o MEP GA, khong phai mep phoi). PVC trang ~ ga -> buoc nho -> dung dab/dE.
        reg0 = np.zeros_like(m)
        cv2.fillPoly(reg0, [box.round().astype(np.int32)], 255)
        reg0 = cv2.erode(reg0, np.ones((3, 3), np.uint8), iterations=15)
        sim = None
        if (reg0 > 0).sum() > 500:
            lcs = cv2.GaussianBlur(lc, (0, 0), 2.0)
            mu = np.median(lcs[reg0 > 0], 0)
            sim = np.clip(40.0 - np.linalg.norm(lcs - mu, axis=2), 0, 40)
        if others.any():                                          # phoi ben canh = muc mat ga: mep no tuong phan hon -> do canh bat nham sang no
            near = (cv2.dilate(others.astype(np.uint8), np.ones((3, 3), np.uint8), iterations=6) > 0) & ~(fill > 0)
            bare = sel & ~near & ~(cv2.dilate(fill, np.ones((3, 3), np.uint8), iterations=10) > 0)
            if bare.sum() > 500:
                for sg in (sim, dab, dEs):
                    if sg is not None:
                        sg[near] = np.median(sg[bare])
        sigs = ([(sim, 4.0)] if sim is not None else []) + [(dab, 0.15), (dEs, 0.15)]
        if shape == 'poly':
            box, nfit = _refine_poly(box, sigs, c.refine_px)          # do sat tung canh theo buoc nhay, trong +-refine_px
        else:
            nfit = 0                                                  # hinh tu do (canh cong): giu duong vien mat na
        feats_d['refined_sides'] = nfit
        feats_d['n_vertices'] = int(len(box))
        rr = cv2.minAreaRect(np.asarray(box, np.float32))
        w_mm, h_mm = max(rr[1]) * mmpp, min(rr[1]) * mmpp             # da giac bat ky: hop bao xoay nho nhat
        if shape == 'poly' and len(box) == 4:
            angs = [np.degrees(np.arccos(np.clip(np.dot(box[i - 1] - box[i], box[(i + 1) % 4] - box[i])
                    / max(np.linalg.norm(box[i - 1] - box[i]) * np.linalg.norm(box[(i + 1) % 4] - box[i]), 1e-9), -1, 1))) for i in range(4)]
            shape_vi = 'chữ nhật' if max(abs(a - 90) for a in angs) < 6 else 'tứ giác'
        elif shape == 'poly' and not cv2.isContourConvex(np.round(box).astype(np.int32).reshape(-1, 1, 2)):
            shape_vi = f'đa giác lõm {len(box)} cạnh'                 # vd. chu L
        elif shape == 'poly':
            shape_vi = SHAPES.get(len(box), f'đa giác {len(box)} cạnh')
        else:
            shape_vi = 'hình tự do'
        feats_d['shape'] = shape_vi
        if shape_vi == 'chữ nhật':                                    # chu nhat: trung binh 2 cap canh doi (it bi phoi canh lam phinh)
            w_mm = float(np.linalg.norm(box[1] - box[0]) + np.linalg.norm(box[3] - box[2])) / 2 * mmpp
            h_mm = float(np.linalg.norm(box[2] - box[1]) + np.linalg.norm(box[0] - box[3])) / 2 * mmpp
            w_mm, h_mm = max(w_mm, h_mm), min(w_mm, h_mm)
        reg = np.zeros_like(m)
        cv2.drawContours(reg, [cnt], -1, 255, -1)
        k = max(3, int(round(8 / mmpp)))                             # lui vao trong ~8 mm (bo canh, bong)
        core = cv2.erode(reg, np.ones((3, 3), np.uint8), iterations=k)
        if roi is not None:                                           # vat lieu: CHI trong vung khoan robot, khong bao gio lui ve ca vung
            core[~roi] = 0
            if (core > 0).sum() < 500:
                core = np.where(roi, reg, 0).astype(np.uint8)
            if (core > 0).sum() < 500:
                return WpResult(False, 'không thấy phôi trong vùng làm việc robot', plate_px=corners, feats=feats_d, note=note)
        elif (core > 0).sum() < 500:
            core = reg
        M = _maps(cur_b)
        bare = sel & ~(cv2.dilate(((fill > 0) | others).astype(np.uint8), np.ones((3, 3), np.uint8), iterations=12) > 0)
        if bare.sum() > 0.05 * sel.sum():                         # mau tinh so voi MAT GA dang thay: anh den nga vang / xanh khong doi ket qua
            for ch in 'ab':
                M[ch] = M[ch] - np.clip(np.median(M[ch][bare]), -8, 8)
        f = _feat(M, core > 0)
        f.update(feats_d, area_mm2=float(area_mm2), fill=float(cv2.contourArea(cnt) / max(rect[1][0] * rect[1][1], 1.0)),
                 dE_med=float(np.median(dE[core > 0])), ref=ref[4] if len(ref) > 4 else '')
        mat, conf, why = classify(f, c)
        f['p_ply'], f['p_pvc'], f['fit'] = scores(f, c)
        tv = tile_vote(M, core, mmpp, c)
        if tv is not None:                                            # bo phieu theo o: ket hop voi ca vung (trung binh), giam do tin neu o bat dong
            f['tiles'], f['agree'] = tv[2], tv[3]
            f['p_ply'] = 0.5 * f['p_ply'] + 0.5 * tv[0]
            f['p_pvc'] = 1.0 - f['p_ply']
            if mat:
                conf = (f['p_ply'] if mat == 'plywood' else f['p_pvc']) * (0.5 + 0.5 * tv[3])
                if conf < 0.6:
                    mat, why = '', f'ô không thống nhất ({tv[3] * 100:.0f}% ô đồng ý)'
                else:
                    why += f'; {tv[3] * 100:.0f}% của {tv[2]} ô đồng ý'
        size = f'phôi {f["shape"]} ~{w_mm:.0f} x {h_mm:.0f} mm' if roi_s is None else f'phôi ~{w_mm:.0f} x {h_mm:.0f} mm (phần trên mặt gá)'
        msg = f'{size} · {LABELS[mat]}' + (f' ({conf * 100:.0f}%, {why})' if mat else f' ({why})')
        return WpResult(True, msg, box, cnt.reshape(-1, 2), (w_mm, h_mm), mat, conf, f, corners, note)

    dab_ = cv2.GaussianBlur(np.linalg.norm(lc[..., 1:] - lr[..., 1:], axis=2), (0, 0), 1.0)
    lab, st = _split_colors(fill, lc, c.min_area_mm2 / mmpp ** 2, (c.ply_chroma_min + c.pvc_chroma_max) / 2, dab_)
    n = len(st)
    if n < 2:
        return [piece(fill, np.zeros((H_, W_), bool))]
    out = []
    for q in sorted(range(1, n), key=lambda q: -st[q, cv2.CC_STAT_AREA]):
        one = lab == q
        if n > 2 and (one & (full > 0)).sum() < 0.2 * one.sum():   # khoi phu gan nhu ngoai ga: vat la tren ban
            continue
        others = cv2.dilate(((lab > 0) & ~one).astype(np.uint8), np.ones((3, 3), np.uint8), iterations=3) > 0
        out.append(piece(one.astype(np.uint8) * 255, others & ~one))
    if not out:
        return [WpResult(False, 'không thấy phôi trên gá (chỉ có vật ngoài gá)', plate_px=corners, note=note)]
    good = _drop_enclosing(sorted((q for q in out if q.ok), key=lambda q: -q.feats['area_mm2']), (H_, W_))
    return good or out[:1]


def _drop_enclosing(rs, shape):
    """Phoi khong the trum len phoi khac: khoi trum > 30 % mot phoi nho hon = mat ga bi nhan nham (camera chua on dinh sang / mau) -> bo khoi trum."""
    import cv2
    ms = []
    for r in rs:
        m = np.zeros((shape[0] // 4, shape[1] // 4), np.uint8)
        cv2.fillPoly(m, [(np.asarray(r.poly_px) / 4).round().astype(np.int32)], 1)
        ms.append(m > 0)
    return [r for i, r in enumerate(rs)
            if not any((ms[i] & ms[j]).sum() > 0.3 * max(ms[j].sum(), 1) for j in range(len(rs)) if ms[j].sum() < ms[i].sum())]


def _split_gap(reg, dab, min_px, trim=False):
    """1 vung cung loai -> cac phoi roi nhau: khe giua 2 phoi la mat ga (mau a, b nhu anh nen, ke ca khi bi bong) trong khi phoi lech mau.
    Tach duoc khe tu ~4 mm; khong thay khe -> [reg] nguyen.
    trim: vung vua tach khoi phoi khac loai -> luon cat bo phan khe / bong dinh theo (khong thi vien an qua khe toi 11 mm)."""
    import cv2
    el = lambda k: cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))   # noqa: E731
    core = cv2.erode(reg.astype(np.uint8), np.ones((3, 3), np.uint8), iterations=12) > 0
    if core.sum() < 1000:
        return [reg]
    med = float(np.median(dab[core]))
    if med < 3.0:                                                 # mau phoi ~ mau ga: khong du co so de tach
        return [reg]
    t = cv2.morphologyEx((reg & (dab > 0.5 * med)).astype(np.uint8), cv2.MORPH_CLOSE, el(5))
    cs, _ = cv2.findContours(t, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    t = np.zeros_like(t)
    cv2.drawContours(t, cs, -1, 1, -1)
    t = cv2.morphologyEx(t, cv2.MORPH_OPEN, el(41))
    n, lab, st, _ = cv2.connectedComponentsWithStats(t)
    ps = [lab == i for i in range(1, n) if st[i, cv2.CC_STAT_AREA] >= min_px]
    return ps if len(ps) > 1 or (trim and ps) else [reg]


def _split_colors(fill, lc, min_px, c_mid, dab):
    """Khoi roi nhau -> (nhan, thong ke) nhu connectedComponentsWithStats; khoi chua CA vung go (vang nau, C >= c_mid) LAN vung gan khong mau
    (PVC) = 2 phoi khac loai dinh nhau qua bong / canh -> tach theo mau (anh 2026-12-26: van ep nuot mat PVC). Khoi 1 loai: giu nguyen."""
    import cv2
    n, lab, st, _ = cv2.connectedComponentsWithStats(fill)
    b_ = cv2.GaussianBlur(lc, (0, 0), 3.0)
    a, b = b_[..., 1] - 128, b_[..., 2] - 128
    wood = (np.hypot(a, b) >= c_mid) & (b > 3)
    gray = ~wood & (b > -6)                                       # b < -6: ke tim, bo
    el = lambda k: cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))   # noqa: E731
    out, m = np.zeros_like(lab), 0
    for q in range(1, n):
        one = lab == q
        lim = max(min_px, 0.05 * st[q, cv2.CC_STAT_AREA])
        parts = []
        for cl in (wood, gray):
            t = cv2.morphologyEx((one & cl).astype(np.uint8), cv2.MORPH_CLOSE, el(15))
            t = cv2.morphologyEx(t, cv2.MORPH_OPEN, el(41)) & one
            k, l2, s2, _ = cv2.connectedComponentsWithStats(t.astype(np.uint8))
            parts.append([l2 == i for i in range(1, k) if s2[i, cv2.CC_STAT_AREA] >= lim])
        both = bool(parts[0] and parts[1])
        for reg in (parts[0] + parts[1] if both else [one]):
            for sub in _split_gap(reg, dab, min_px, trim=both):
                m += 1
                out[sub] = m
    stats = np.zeros((m + 1, 5), np.int32)
    stats[:, cv2.CC_STAT_AREA] = np.bincount(out.ravel(), minlength=m + 1)
    return out, stats


class PieceTracker:
    """Giu vien on dinh khi xem truc tiep: moi phoi nho 7 lan nhan dien gan nhat, hien lan DAI DIEN nhat (IoU trung binh voi cac lan khac cao nhat),
    chi doi khi lan khac tot hon ro. Phoi bi dich that (2 lan lien tiep giong nhau, khac cai dang hien) -> theo ngay. Mat 1-2 lan: van giu.
    Phoi moi: 2 lan lien tiep trung nhau (IoU > 0,8) moi hien."""

    class Track:
        def __init__(self, r, mask):
            self.hist, self.shown, self.mask, self.miss, self.sure = [(r, mask)], r, mask, 0, False

        @property
        def p_ply(self):
            """p_ply cac lan da phan loai duoc (5 lan gan nhat); rong neu qua nua so lan la khong ro."""
            h = [r for r, _ in self.hist[-5:]]
            v = [r.feats['p_ply'] for r in h if r.material]
            return v if len(v) * 2 > len(h) else []

        @property
        def agree(self):
            return float(np.mean([r.feats.get('agree', 1.0) for r, _ in self.hist[-5:]]))

    def __init__(self):
        self.tracks = []

    @staticmethod
    def _iou(a, b):
        u = (a | b).sum()
        return float((a & b).sum() / u) if u else 0.0

    def update(self, results, shape):
        import cv2
        new = []
        for r in results:
            if r.ok:
                m = np.zeros((shape[0] // 4, shape[1] // 4), np.uint8)
                cv2.fillPoly(m, [(np.asarray(r.poly_px) / 4).round().astype(np.int32)], 1)
                new.append((r, m > 0))
        pairs = sorted(((self._iou(t.hist[-1][1], m), i, j) for i, t in enumerate(self.tracks) for j, (_, m) in enumerate(new)), reverse=True)
        ti, nj = set(), set()
        for v, i, j in pairs:
            if v < 0.3 or i in ti or j in nj:
                continue
            ti.add(i)
            nj.add(j)
            self._add(self.tracks[i], *new[j])
        for i, t in enumerate(self.tracks):
            if i not in ti:
                t.miss += 1
        self.tracks = [t for t in self.tracks if t.miss <= (2 if t.sure else 0)] + [self.Track(*new[j]) for j in range(len(new)) if j not in nj]
        self.tracks.sort(key=lambda t: -t.shown.feats['area_mm2'])
        return [t for t in self.tracks if t.sure]

    @property
    def pending(self):
        return any(not t.sure for t in self.tracks)

    def _add(self, t, r, m):
        t.miss = 0
        last = t.hist[-1][1]
        if not t.sure:
            if self._iou(last, m) <= 0.8:                         # chua on dinh: bat dau dem lai tu lan nay
                t.hist, t.shown, t.mask = [(r, m)], r, m
                return
            t.sure = True
        if self._iou(last, m) > 0.9 and self._iou(t.mask, m) < 0.8 and self._iou(t.mask, last) < 0.8:
            t.hist = t.hist[-1:]                                  # phoi da bi dich: quen lich su cu
            t.mask = None
        t.hist = (t.hist + [(r, m)])[-7:]
        ms = [q[1] for q in t.hist]
        sc = [np.mean([self._iou(a, b) for b in ms]) for a in ms]
        k = int(np.argmax(sc))
        cur = np.mean([self._iou(t.mask, b) for b in ms]) if t.mask is not None else -1.0
        if sc[k] > cur + 0.02:
            t.shown, t.mask = t.hist[k]


def _color_seg(fill, lc, ext, plate, min_chroma=10.0, roi=None, overhang=True):
    """Tach lai phoi theo MAU CUA CHINH NO trong anh hien tai (khong phu thuoc anh trong -> khong so lech can bang trang).
    Chi dung khi phoi khac han nen (van ep nau tren ga trang / ban go sang); PVC trang ~ ga -> giu mat na doi chieu.
    -> (mat na moi, 'mau' | '')."""
    import cv2
    core = cv2.erode(fill, np.ones((3, 3), np.uint8), iterations=25) > 0
    if roi is not None:                                           # mau phoi lay trong vung khoan robot: ban go khong lan vao
        core &= roi
    if core.sum() < 2000:
        return fill, ''
    lcs = cv2.GaussianBlur(lc, (0, 0), 2.0)
    w = np.array([1.0, 1.0, 1.0], np.float32)
    mu = np.median(lcs[core], 0)
    d = np.linalg.norm((lcs - mu) * w, axis=2)
    if np.hypot(mu[1] - 128, mu[2] - 128) < min_chroma:
        return (fill, '') if not overhang else _overhang_seg(fill, d, core, ext, plate)          # phoi gan khong mau (PVC trang ~ ga): chi tach o phan tho ra NGOAI ga
    bg = ext & ~(cv2.dilate(fill, np.ones((3, 3), np.uint8), iterations=5) > 0)
    bgp = plate & ~core                                           # nen tren mat ga (gom ca dai ga trang ma mat na cu an vao)
    if bg.sum() < 2000:
        return fill, ''
    p_in = float(np.percentile(d[core], 50))                      # trung vi (loi co the con dinh dai ga trang -> khong dung p95)
    thr = 2.0 * p_in + 3.0                                        # (nen sat nguong bi loai nho noi vao loi + mo 41)
    p_bg = float(np.percentile(d[bg], 5 if overhang else 25))     # khong co m_out: phan phoi tran ra ngoai ga nam trong bg -> khong lay 5 % thap nhat
    if p_bg < thr:
        return fill, ''
    m2 = ((d < thr) & ext).astype(np.uint8) * 255
    m2 = cv2.morphologyEx(m2, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15)))
    cs, _ = cv2.findContours(m2, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = np.zeros_like(fill)
    cv2.drawContours(out, cs, -1, 255, -1)
    out = cv2.morphologyEx(out, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (41, 41)))
    n, lab, st, _ = cv2.connectedComponentsWithStats(out)
    if n < 2:
        return fill, ''
    hit = np.bincount(lab[core], minlength=n)
    hit[0] = 0
    k = int(hit.argmax())
    out = (lab == k).astype(np.uint8) * 255
    if (out > 0).sum() < 0.5 * core.sum() or not bgp.any():
        return fill, ''
    return out, 'màu'


def _overhang_seg(fill, d, core, ext, plate):
    """PVC trang: tren mat ga khong tach duoc theo mau (giong ga) -> giu mat na doi chieu; NGOAI ga (ban go, ke tim) phoi khac han
    nen -> them diem giong mau phoi, noi lien voi mat na (phan tho ra ngoai ga ma mat na doi chieu bo sot, 2026-12-23 PVC)."""
    import cv2
    p_in = float(np.percentile(d[core], 50))
    thr = 2.0 * p_in + 3.0
    out_pl = ext & ~(cv2.dilate(plate.astype(np.uint8), np.ones((3, 3), np.uint8), iterations=3) > 0)
    band = cv2.dilate(fill, np.ones((3, 3), np.uint8), iterations=50) > 0   # chi trong dai ~50 px quanh mat na (ban go loa
    add = ((d < thr) & out_pl & band).astype(np.uint8) * 255                  # sang gan trang o xa: khong lan vao)
    if (add > 0).sum() < 500:
        return fill, ''
    un = cv2.morphologyEx(fill | add, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15)))
    cs, _ = cv2.findContours(un, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    un = np.zeros_like(fill)
    cv2.drawContours(un, cs, -1, 255, -1)
    un = cv2.morphologyEx(un, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (41, 41)))
    n, lab, _, _ = cv2.connectedComponentsWithStats(un)
    if n < 2:
        return fill, ''
    hit = np.bincount(lab[core], minlength=n)
    hit[0] = 0
    out = (lab == int(hit.argmax())).astype(np.uint8) * 255
    return out, 'màu ngoài gá'


def _robust_line(ep, n_min=5):
    """fitLine Huber + bo diem lac 3 lan -> (diem, huong) hoac None."""
    import cv2
    ep = np.asarray(ep, np.float32)
    keep = np.ones(len(ep), bool)
    ln = None
    for _ in range(3):
        if keep.sum() < n_min:
            break
        vx, vy, x0, y0 = cv2.fitLine(ep[keep], cv2.DIST_HUBER, 0, 0.01, 0.01).ravel()
        ln = (np.array([x0, y0], float), np.array([vx, vy], float))
        res = np.abs((ep[:, 0] - x0) * vy - (ep[:, 1] - y0) * vx)
        keep = res <= max(3.0, 2.5 * 1.4826 * np.median(res[keep]))
    return ln


def _intersect(lines, box, lim):
    out = np.asarray(box, np.float64).copy()
    N = len(out)
    for i in range(N):                                            # goc i = giao canh (i-1) va canh i
        la, lb = lines[(i - 1) % N], lines[i]
        if la is None or lb is None:
            continue
        A = np.column_stack([la[1], -lb[1]])
        if abs(np.linalg.det(A)) < 0.17:                          # 2 canh gan thang hang (< ~10 do): giao diem khong on dinh
            continue
        tt = np.linalg.solve(A, lb[0] - la[0])
        q = la[0] + tt[0] * la[1]
        if np.linalg.norm(q - out[i]) <= lim:
            out[i] = q
    return out.astype(np.float32)


SHAPES = {3: 'tam giác', 4: 'tứ giác', 5: 'ngũ giác', 6: 'lục giác'}


def _fit_poly_contour(mask, max_vert=8, good_min=0.85):
    """Da giac BAT KY tu vien mat na: approxPolyDP voi eps giam dan, lay da giac IT dinh nhat ma >= good_min diem vien
    nam sat no (<= max(4 px, 2 % canh tuong duong); goc bo tron / khoi la nho khong tao dinh), bo dinh gan thang hang (> 165 do); moi canh khop duong thang ben vung tren
    diem vien thuoc canh do (bo 12 % hai dau), giao cac canh ke -> dinh. Khong khop duoc (hinh cong) -> duong vien lam muot.
    -> (poly (N,2) float32, kieu 'poly' | 'free')."""
    import cv2
    cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not cs:
        return None, ''
    C = max(cs, key=cv2.contourArea)
    P = C.reshape(-1, 2).astype(np.float64)
    A = max(cv2.contourArea(C), 1.0)
    per = cv2.arcLength(C, True)
    H, W = mask.shape[:2]

    dtol = max(4.0, 0.02 * np.sqrt(A))

    def good(poly):
        d = np.full(len(P), np.inf)
        for i in range(len(poly)):
            a, b = poly[i], poly[(i + 1) % len(poly)]
            ab = b - a
            t = np.clip(((P - a) @ ab) / max(ab @ ab, 1e-9), 0, 1)
            d = np.minimum(d, np.linalg.norm(P - (a + t[:, None] * ab), axis=1))
        return float((d <= dtol).mean())

    M = len(P)
    lim = max(20.0, 0.25 * np.sqrt(A))

    def refit(ap):                                                # dinh DP nam TREN vien (goc bo tron, gon) -> khop lai tung canh
        vid = sorted(int(np.argmin(np.sum((P - v) ** 2, 1))) for v in ap)
        if len(set(vid)) < 3:
            return None
        ap = P[vid]
        lines = []
        for i in range(len(vid)):
            a, b = vid[i], vid[(i + 1) % len(vid)]
            seg = np.arange(a, b if b > a else b + M) % M
            cut = int(0.12 * len(seg))
            seg = seg[cut:len(seg) - cut]
            lines.append(_robust_line(P[seg], 10) if len(seg) >= 10 else None)
        return _intersect(lines, ap, lim)

    for f in (0.06, 0.045, 0.035, 0.025, 0.018, 0.012, 0.008):
        ap = _drop_flat(cv2.approxPolyDP(C, f * per, True).reshape(-1, 2).astype(np.float64))
        if len(ap) < 3 or len(ap) > max_vert:
            continue
        poly = refit(ap)
        if poly is not None and good(poly) >= good_min:
            return poly.astype(np.float32), 'poly'
    free = cv2.approxPolyDP(C, 2.0, True).reshape(-1, 2).astype(np.float32)
    return free, 'free'


def _drop_flat(poly, ang_max=165.0):
    """Bo dinh co goc trong > ang_max (gan thang hang) cho toi khi het."""
    poly = np.asarray(poly, np.float64)
    while len(poly) > 3:
        N = len(poly)
        angs = []
        for i in range(N):
            u, v = poly[i - 1] - poly[i], poly[(i + 1) % N] - poly[i]
            cs_ = np.dot(u, v) / max(np.linalg.norm(u) * np.linalg.norm(v), 1e-9)
            angs.append(np.degrees(np.arccos(np.clip(cs_, -1, 1))))
        k = int(np.argmax(angs))
        if angs[k] <= ang_max:
            break
        poly = np.delete(poly, k, 0)
    return poly


def _overlap(cnt, pm):
    import cv2
    m = np.zeros_like(pm)
    cv2.drawContours(m, [cnt], -1, 255, -1)
    return bool(((m > 0) & (pm > 0)).any())


def _profile(sig, pts):
    import cv2
    mx = pts[..., 0].astype(np.float32)
    my = pts[..., 1].astype(np.float32)
    return cv2.remap(sig.astype(np.float32), mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)


def _refine_poly(box, sigs, R=30, n=60):
    """Do lai 4 canh hinh chu nhat tho: moi canh lay n mat cat vuong goc (+-R px), vi tri doc xuong manh nhat (trong phoi cao
    -> ngoai thap) cua sig (du phong sig2), noi suy duoi pixel, khop duong thang (Huber), giao 4 duong -> 4 goc. -> (box, so canh do duoc)."""
    import cv2
    box = np.asarray(box, np.float64)
    N = len(box)
    sa = np.sum(box[:, 0] * np.roll(box[:, 1], -1) - np.roll(box[:, 0], -1) * box[:, 1])   # dau dien tich -> chieu da giac
    lines, ok = [], 0
    off = np.arange(-R, R + 1, dtype=np.float64)
    n_max = n
    for i in range(N):
        p0, p1 = box[i], box[(i + 1) % N]
        Ls = np.linalg.norm(p1 - p0)
        t = (p1 - p0) / max(Ls, 1e-9)
        nrm = np.array([t[1], -t[0]]) if sa > 0 else np.array([-t[1], t[0]])   # phap tuyen ra NGOAI (ca da giac lom)
        n = int(np.clip(Ls / 6, 0, n_max))
        if n < 8:                                                 # canh qua ngan: giu
            lines.append(None)
            continue
        ss = np.linspace(0.08, 0.92, n)
        base = p0[None] + ss[:, None] * (p1 - p0)[None]
        pts = base[:, None, :] + off[None, :, None] * nrm[None, None, :]
        hh, ww = sigs[0][0].shape[:2]
        if ((base[:, 0] < 4) | (base[:, 0] > ww - 5) | (base[:, 1] < 4) | (base[:, 1] > hh - 5)).mean() > 0.3:   # canh nam tren mep anh (phoi ra ngoai khung): giu
            lines.append(None)
            continue
        best = None
        for sg, amin in sigs:                                     # thu lan luot (tin hieu, bien do toi thieu)
            prof = _profile(sg, pts)                              # (n, 2R+1)
            d = prof[:, :-1] - prof[:, 1:]                        # giam dan ra ngoai -> duong
            k = d.argmax(1)
            amp = d[np.arange(n), k]
            noise = np.median(np.abs(d), 1) + 1e-6
            good = (amp > 4 * noise) & (amp > amin) & (k > 0) & (k < 2 * R - 1)
            if good.sum() >= n // 3:
                best = (prof, d, k, good)
                break
        if best is None:
            lines.append(None)
            continue
        prof, d, k, good = best
        idx = np.arange(n)[good]
        kk = k[good].astype(np.float64)
        y0, y1, y2 = d[idx, k[good] - 1], d[idx, k[good]], d[idx, k[good] + 1]
        den = y0 - 2 * y1 + y2
        sub = np.where(np.abs(den) > 1e-9, 0.5 * (y0 - y2) / den, 0.0).clip(-0.5, 0.5)
        o = off[0] + kk + 0.5 + sub
        ep = base[idx] + o[:, None] * nrm[None]
        vx, vy, x0, y0_ = cv2.fitLine(ep.astype(np.float32), cv2.DIST_HUBER, 0, 0.01, 0.01).ravel()
        res = np.abs((ep[:, 0] - x0) * vy - (ep[:, 1] - y0_) * vx)  # bo diem lac (khoi la dinh canh), khop lai
        keep = res <= max(3.0, 2.5 * 1.4826 * np.median(res))
        if keep.sum() >= max(5, n // 4) and not keep.all():
            vx, vy, x0, y0_ = cv2.fitLine(ep[keep].astype(np.float32), cv2.DIST_HUBER, 0, 0.01, 0.01).ravel()
        # chot: canh do lai chi duoc chinh nhe quanh canh dau vao (2 dau canh lech <= R), it nhat 60 % mat cat khop duong;
        # khong thi bo (anh live MJPG: nua mat cat bat nham duong ben trong phoi -> canh nghieng ~58 px, 2026-12-23)
        dd = [abs((q[0] - x0) * vy - (q[1] - y0_) * vx) for q in (p0, p1)]
        if max(dd) > R or keep.mean() < 0.6:
            lines.append(None)
            continue
        lines.append((np.array([x0, y0_], float), np.array([vx, vy], float)))
        ok += 1
    return _intersect(lines, box, 2 * R), ok


def draw(img, res):
    """Ve ket qua len ban sao anh."""
    import cv2
    out = img.copy()
    if res.plate_px is not None:
        cv2.polylines(out, [np.asarray(res.plate_px).round().astype(np.int32)], True, (200, 200, 200), 2)
    if res.ok:
        col = {'plywood': (0, 140, 255), 'pvc_foam': (255, 120, 0)}.get(res.material, (0, 0, 255))
        cv2.polylines(out, [res.contour_px.astype(np.int32)], True, col, 2)
        cv2.polylines(out, [res.poly_px.round().astype(np.int32)], True, (0, 0, 255), 2)          # vien phoi: do
        p = res.poly_px.mean(0).astype(int)
        cv2.putText(out, f'{res.label} {res.conf * 100:.0f}%' if res.material else 'khong ro', (int(p[0]) - 80, int(p[1])),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, col, 3)
    return out


# ------------------------------------------------------------------ mau co nhan + do chinh xac ----
SAMPLE_DIR = CALIB_DIR / 'material_samples'


def save_sample(img, pieces, fix=False):
    """Luu 1 mau: anh goc .png + nhan .json dinh dang LabelMe (mo / sua vien bang labelme; doi sang nhan YOLO-seg duoc).
    pieces: [(vien (n, 2) px anh goc, 'plywood' / 'pvc_foam' / 'khac')], rong = ga khong co phoi.
    fix=True: vien sai / sot phoi -> flags.can_sua, phai sua nhan truoc khi dung. -> duong dan png."""
    import time
    import cv2
    SAMPLE_DIR.mkdir(parents=True, exist_ok=True)
    base = f'mau_{time.strftime("%Y%m%d_%H%M%S")}'
    p, k = SAMPLE_DIR / f'{base}.png', 1
    while p.exists():
        k += 1
        p = SAMPLE_DIR / f'{base}_{k}.png'
    ok, buf = cv2.imencode('.png', img)
    if not ok:
        raise OSError('khong nen duoc anh png')
    p.write_bytes(buf.tobytes())                                  # cv2.imwrite loi (o day, quyen) chi tra False -> tu ghi de bao loi
    shapes = [{'label': m, 'points': np.asarray(q, float).round(2).tolist(), 'group_id': None, 'shape_type': 'polygon', 'flags': {}} for q, m in pieces]
    p.with_suffix('.json').write_text(json.dumps({'version': '5.0.0', 'flags': {'can_sua': bool(fix)}, 'shapes': shapes, 'imagePath': p.name, 'imageData': None,
                                                  'imageHeight': img.shape[0], 'imageWidth': img.shape[1]}, indent=1), encoding='utf-8')
    return p


def _sample_info(p):
    """Nhan LabelMe cua mau p (png) -> dict; khong co / hong -> None."""
    try:
        return json.loads(p.with_suffix('.json').read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return None


def sample_counts():
    """-> dict(images, fix = so anh con can sua nhan, plywood, pvc_foam, khac = so phoi)."""
    c = dict(images=0, fix=0, plywood=0, pvc_foam=0, khac=0)
    for p in SAMPLE_DIR.glob('*.png') if SAMPLE_DIR.exists() else []:
        d = _sample_info(p) or {}
        c['images'] += 1
        c['fix'] += bool(d.get('flags', {}).get('can_sua'))
        for q in d.get('shapes', []):
            if q.get('label') in c:
                c[q['label']] += 1
    return c


def _judge_sample(name, im, d, rs):
    """So ket qua detect_all voi nhan -> rows. Phoi khop khi IoU >= 0.5; thay vat khong co trong nhan = sai."""
    import cv2

    def fill(q):
        m = np.zeros(im.shape[:2], np.uint8)
        cv2.fillPoly(m, [np.asarray(q, float).round().astype(np.int32)], 1)
        return m > 0
    left, rows = [(r, fill(r.poly_px)) for r in rs if r.ok], []
    for i, q in enumerate(d['shapes'], 1):
        a = fill(q['points'])
        v = [(a & b).sum() / max((a | b).sum(), 1) for _, b in left]
        r = left.pop(int(np.argmax(v)))[0] if v and max(v) >= 0.5 else None
        got = r.material if r is not None else ''
        rows.append((f'{name} #{i}', q['label'], got, r.conf if r is not None else 0.0, got == '' if q['label'] == 'khac' else got == q['label']))
    rows += [(f'{name} (vật thừa)', 'nền', r.material, r.conf, False) for r, _ in left]
    return rows or [(name, 'gá trống', '', 0.0, True)]


def evaluate_samples(cfg=None, roi_fn=None, progress=None):
    """Chay nhan dien tren moi mau (mau_*.png + json: tung phoi; material_<vat lieu>_*.png trong calibration/cam2: phoi lon nhat) -> (rows, so dung, tong).
    rows: (ten, nhan, ket qua, conf, dung?). Mau con can_sua bi BO QUA (dem bang sample_counts). progress(i, n) -> False = dung som.
    Do chinh xac THAT = so dung / tong, chi co nghia khi co nhieu mau."""
    import cv2
    files = sorted(SAMPLE_DIR.glob('*.png')) if SAMPLE_DIR.exists() else []
    files += sorted(CALIB_DIR.glob('material_plywood_*.png')) + sorted(CALIB_DIR.glob('material_pvc_*.png'))
    rows = []
    for i, fp in enumerate(files):
        if progress is not None and progress(i, len(files)) is False:
            break
        d = _sample_info(fp)
        n = fp.stem.replace('material_', '')
        lab = 'plywood' if n.startswith('plywood') else 'pvc_foam' if n.startswith('pvc') else None
        if (d is None or 'shapes' not in d) and lab is None or d and d.get('flags', {}).get('can_sua'):
            continue
        im = cv2.imdecode(np.fromfile(str(fp), np.uint8), cv2.IMREAD_COLOR)
        if im is None:
            continue
        roi, roi_s = roi_fn(im.shape) if roi_fn else (None, None)
        if d and 'shapes' in d:
            rows += _judge_sample(fp.name, im, d, detect_all(im, None, cfg, roi, roi_s))
            continue
        r = detect(im, None, cfg, roi, roi_s)                      # moi mau tu chon anh ga trong giong anh sang nhat
        rows.append((fp.name, lab, r.material if r.ok else '', r.conf, r.ok and r.material == lab))
    return rows, sum(r[4] for r in rows), len(rows)
