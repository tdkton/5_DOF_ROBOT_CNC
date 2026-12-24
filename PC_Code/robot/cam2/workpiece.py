"""Tim phoi tren ga trang + nhan dien vat lieu (2 loai truoc mat: van ep / PVC foam) tu anh camera 2.

1. Tham chieu: anh GA TRONG (save_reference) -> calibration/cam2/material_empty.png + .json (4 goc ga, pixel).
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
def save_reference(img):
    """Anh ga TRONG -> luu png + json goc ga. -> (ok, msg)."""
    import cv2
    from . import plate as pt
    r = pt.find_plate(img)
    if not r.ok:
        return False, f'không thấy gá trắng: {r.msg}'
    CALIB_DIR.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(REF_PNG), img)
    REF_JSON.write_text(json.dumps({'corners_px': np.asarray(r.corners_px).round(2).tolist(), 'mm_per_px': r.mm_per_px,
                                    'size': [img.shape[1], img.shape[0]]}, indent=1), encoding='utf-8')
    return True, f'đã lưu ảnh gá trống ({r.purple}/4 góc tím, khớp {r.fit_px:.1f} px)'


def load_reference():
    """-> (anh, goc (4,2), mm/px) hoac None."""
    import cv2
    if not REF_PNG.exists() or not REF_JSON.exists():
        return None
    img = cv2.imread(str(REF_PNG))
    d = json.loads(REF_JSON.read_text(encoding='utf-8'))
    return img, np.asarray(d['corners_px'], np.float32), float(d.get('mm_per_px') or 0.47)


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
    a, b = M['a'][sel], M['b'][sel]
    jxx, jyy, jxy = M['jxx'][sel].mean(), M['jyy'][sel].mean(), M['jxy'][sel].mean()
    coh = float(np.sqrt((jxx - jyy) ** 2 + 4 * jxy ** 2) / max(jxx + jyy, 1e-6))   # 0 = khong huong, 1 = van song song
    return dict(L=float(np.median(M['L'][sel])), a=float(np.median(a)), b=float(np.median(b)),
                C=float(np.median(np.hypot(a, b))), tex=float(M['hp'][sel].std()), coh=coh, n=int(sel.sum()))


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
def detect(img, ref=None, cfg=None):
    import cv2
    from . import plate as pt
    c = cfg or load_wp_cfg()
    ref = ref if ref is not None else load_reference()
    if ref is None:
        return WpResult(False, 'chưa có ảnh gá trống: bấm "Chụp gá trống" khi gá không có phôi')
    rimg, rc, mmpp = ref
    if rimg.shape != img.shape:
        return WpResult(False, f'ảnh gá trống {rimg.shape[1]}x{rimg.shape[0]} khác ảnh hiện tại {img.shape[1]}x{img.shape[0]}')
    note = ''
    r = pt.find_plate(img)
    if r.ok:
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
    fill, seg = _color_seg(fill, lc, ext, full > 0)
    cs, _ = cv2.findContours(fill, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cs = [q for q in cs if _overlap(q, pm)]                     # chi khoi cham vao ga (vat la tren ban: bo)
    mmpp = r.mm_per_px if (r.ok and np.isfinite(r.mm_per_px)) else mmpp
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
    if (core > 0).sum() < 500:
        core = reg
    M = _maps(cur_b)
    f = _feat(M, core > 0)
    f.update(feats_d, area_mm2=float(area_mm2), fill=float(cv2.contourArea(cnt) / max(rect[1][0] * rect[1][1], 1.0)),
             dE_med=float(np.median(dE[core > 0])))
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
    msg = f'phôi {f["shape"]} ~{w_mm:.0f} x {h_mm:.0f} mm · {LABELS[mat]}' + (f' ({conf * 100:.0f}%, {why})' if mat else f' ({why})')
    return WpResult(True, msg, box, cnt.reshape(-1, 2), (w_mm, h_mm), mat, conf, f, corners, note)


def _color_seg(fill, lc, ext, plate, min_chroma=10.0):
    """Tach lai phoi theo MAU CUA CHINH NO trong anh hien tai (khong phu thuoc anh trong -> khong so lech can bang trang).
    Chi dung khi phoi khac han nen (van ep nau tren ga trang / ban go sang); PVC trang ~ ga -> giu mat na doi chieu.
    -> (mat na moi, 'mau' | '')."""
    import cv2
    core = cv2.erode(fill, np.ones((3, 3), np.uint8), iterations=25) > 0
    if core.sum() < 2000:
        return fill, ''
    lcs = cv2.GaussianBlur(lc, (0, 0), 2.0)
    w = np.array([1.0, 1.0, 1.0], np.float32)
    mu = np.median(lcs[core], 0)
    d = np.linalg.norm((lcs - mu) * w, axis=2)
    if np.hypot(mu[1] - 128, mu[2] - 128) < min_chroma:
        return _overhang_seg(fill, d, core, ext, plate)          # phoi gan khong mau (PVC trang ~ ga): chi tach o phan tho ra NGOAI ga
    bg = ext & ~(cv2.dilate(fill, np.ones((3, 3), np.uint8), iterations=5) > 0)
    bgp = plate & ~core                                           # nen tren mat ga (gom ca dai ga trang ma mat na cu an vao)
    if bg.sum() < 2000:
        return fill, ''
    p_in = float(np.percentile(d[core], 50))                      # trung vi (loi co the con dinh dai ga trang -> khong dung p95)
    thr = 2.0 * p_in + 3.0                                        # (nen sat nguong bi loai nho noi vao loi + mo 41)
    p_bg = float(np.percentile(d[bg], 5))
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


def save_sample(img, material):
    """Luu anh co nhan (vat lieu DUNG, nguoi van hanh xac nhan) -> duong dan."""
    import time
    import cv2
    SAMPLE_DIR.mkdir(parents=True, exist_ok=True)
    p = SAMPLE_DIR / f'{material}_{time.strftime("%Y%m%d_%H%M%S")}.png'
    cv2.imwrite(str(p), img)
    return p


def evaluate_samples(cfg=None):
    """Chay detect tren moi mau co nhan (+ material_<vat lieu>_*.png trong calibration/cam2) -> (rows, so dung, tong).
    rows: (ten file, nhan, ket qua, conf, dung?). Do chinh xac THAT = so dung / tong, chi co nghia khi co nhieu mau."""
    import cv2
    files = sorted(SAMPLE_DIR.glob('*.png')) if SAMPLE_DIR.exists() else []
    files += sorted(CALIB_DIR.glob('material_plywood_*.png')) + sorted(CALIB_DIR.glob('material_pvc_*.png'))
    ref = load_reference()
    rows = []
    for fp in files:
        n = fp.stem.replace('material_', '')
        lab = 'plywood' if n.startswith('plywood') else 'pvc_foam' if n.startswith('pvc') else None
        if lab is None:
            continue
        r = detect(cv2.imread(str(fp)), ref, cfg)
        rows.append((fp.name, lab, r.material if r.ok else '', r.conf, r.ok and r.material == lab))
    return rows, sum(r[4] for r in rows), len(rows)
