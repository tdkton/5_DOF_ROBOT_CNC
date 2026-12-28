"""Thi giac camera 1 (gia dao): do duong kinh mui khoan tren spindle (3,0 / 3,5 / 4,0 / 6,0 mm, [drill_set]) va kiem lo ga co dao hay khong.

Chay tren ANH GIA LAP tu robot/sim_camera.py (khong co camera that). Tat ca tham so camera la GIA DINH (xem sim_camera.py).

Thuat toan do duong kinh (chon vi phan biet 0,5 mm chi la ~2-3 pixel, nen can do CAP DUOI-PIXEL):
  1. Robot dung tai diem cho da biet -> biet vi tri mui trong anh (chieu 3D -> pixel) -> chi can tim trong vung nho quanh doan thanh khoan.
  2. Moi hang anh cat ngang thanh khoan: nen bt lay o hai ben (trung binh 5 pixel ngoai cung moi ben, noi suy tuyen tinh),
     muc "sang" cua dao lay tu muc cao nhat cua hang. Do rong = tong (I - nen) / (sang - nen) da cat [0, 1] = "do phu" theo pixel
     (tich phan, nen khong phu thuoc vi tri bien so voi luoi pixel; nhieu va mo quang hoc (doi xung) khong doi tong).
  3. Truc thanh khoan nghieng trong anh: fit duong thang tam tung hang, do rong vuong goc = do rong hang * cos(goc nghieng).
  4. Doi pixel -> mm bang hinh hoc chinh xac: chieu hai diem bien cua hinh tru (truc +- r * n, n vuong goc tia nhin) -> pixel/mm
     vuong goc truc (co ca phoi canh, do sau, lech ngoai truc). Khong dung tham chieu trong anh (dai kep chi khung do kiem).
  5. Gan vao duong kinh gan nhat trong bo dao ([drill_set]), do tin cay theo do lech / nua khoang cach giua cac co.
Khong phan loai chi bang camera: noi goi cung doi chieu voi dao DU KIEN cua lo (robot.camera_check.compare_state).
Gioi han that: anh gia lap sach (nen phang, anh sang deu, khong flare). Camera that se tre hon (lay net, anh sang, auto-exposure).
"""
from dataclasses import dataclass, field

import numpy as np

from . import camera_check as cck
from . import sim_camera as sc
from .config import N_SLOT, read_ini

DIAMETERS = (3.0, 3.5, 4.0)             # mm, bo mui khoan G1..G3 (nguoi dung 2026-12-26, = drill_materials.yaml); doi o config.ini [drill_set]
CONF_MIN = 0.35                         # duoi muc nay coi la KHONG CHAC (bao nguoi)
MIN_CONTRAST = 50.0                     # muc xam toi thieu giua dao va nen


def load_diameters():
    ini = read_ini()
    if ini.has_section('drill_set') and ini['drill_set'].get('diameters_mm', '').strip():
        v = tuple(float(x) for x in ini['drill_set']['diameters_mm'].split(','))
        if len(v) == N_SLOT:
            return v
    return DIAMETERS


def tool_bit(k):
    """Ga k (0..2 = G1..G3) -> cam2.config.Bit (diameter_mm, protrusion_mm) tu drill_materials.yaml.
    protrusion_mm = mui nho ra khoi mat kep ER11 (= EEF cua planner, d_tool). Loi neu duong kinh lech config.ini [drill_set]."""
    from .cam2 import config as c2
    k = int(k)
    if not 0 <= k < N_SLOT:
        raise ValueError(f'ga {k} khong hop le (chi dung 0..{N_SLOT - 1} = G1..G{N_SLOT}; -1 = chua gan mui)')
    b = c2.load_drill().bit(k + 1)
    d = load_diameters()
    if abs(d[k] - b.diameter_mm) > 1e-6:
        raise ValueError(f'G{k + 1}: config.ini [drill_set] = {d[k]:g} mm nhung drill_materials.yaml = {b.diameter_mm:g} mm: sua cho khop')
    return b


@dataclass
class BitResult:
    present: bool
    width_px: float = 0.0
    diameter_mm: float = 0.0
    contrast: float = 0.0
    frac_ok: float = 0.0
    note: str = ''


@dataclass
class Observation:
    seen_held: int                       # chi so dao 0..3 (theo ngan do), -1 = khong co dao tren spindle, -2 = khong chac
    seen_occ: set
    bit: BitResult
    diam_idx: int = -1
    confidence: float = 0.0
    margin_mm: float = 0.0
    slot_scores: dict = field(default_factory=dict)
    image: np.ndarray = None

    def summary(self):
        if self.bit.present:
            return (f'đo đường kính {self.bit.diameter_mm:.2f} mm (rộng {self.bit.width_px:.2f} px, tương phản {self.bit.contrast:.0f}) '
                    f'→ mũi khoan {self.diam_idx + 1 if self.diam_idx >= 0 else "?"} (tin cậy {self.confidence:.2f}); lỗ có mũi khoan: '
                    + (', '.join(f'G{k + 1}' for k in sorted(self.seen_occ)) or 'không'))
        return 'không thấy mũi khoan trên spindle; lỗ có mũi khoan: ' + (', '.join(f'G{k + 1}' for k in sorted(self.seen_occ)) or 'không')


# ------------------------------------------------------------------ hinh hoc ----
def pixels_per_mm_perp(cam, tip, bit_len, t_mid):
    """Pixel / mm do vuong goc truc thanh khoan (trong anh) o do cao t_mid (0..1 tu mui len), cho hinh tru co phoi canh."""
    P = np.asarray(tip, float) + np.array([0.0, 0.0, bit_len * t_mid])
    ray = (P - cam.O) / np.linalg.norm(P - cam.O)
    n = np.cross(ray, [0.0, 0.0, 1.0])
    n = n / np.linalg.norm(n)
    u, v, _ = cam.project(np.array([P + 0.5 * n, P - 0.5 * n, P - [0, 0, 1.0], P + [0, 0, 1.0]]))
    a = np.array([u[3] - u[2], v[3] - v[2]])
    a /= np.linalg.norm(a)
    d = np.array([u[0] - u[1], v[0] - v[1]])
    return float(abs(d[0] * a[1] - d[1] * a[0]))               # thanh phan vuong goc truc, pixel / mm


# ------------------------------------------------------------------ do thanh khoan ----
def measure_bit(img, cam, tip, bit_len=sc.BIT_LEN, t_range=(0.12, 0.55)):
    """Do rong thanh khoan o vung quanh `tip` (THUC) tren anh xam. -> BitResult (diameter_mm = 0 neu khong co)."""
    I = img.astype(np.float32)
    H, W = I.shape
    (u0, v0, _), (u1, v1, _) = (cam.project(np.asarray(tip, float) + np.array([0.0, 0.0, bit_len * t]))[0:3] for t in (0.0, 1.0))
    u0, v0, u1, v1 = float(u0[0]) - 0.5, float(v0[0]) - 0.5, float(u1[0]) - 0.5, float(v1[0]) - 0.5      # chi so pixel (tam = so nguyen)
    if not np.all(np.isfinite([u0, v0, u1, v1])):
        return BitResult(False, note='mui ngoai tam nhin')
    rows = np.arange(int(np.ceil(min(v0, v1) + 0)), int(np.floor(max(v0, v1))) + 1)
    lo, hi = sorted((v0 + (v1 - v0) * t_range[0], v0 + (v1 - v0) * t_range[1]))
    rows = rows[(rows >= lo) & (rows <= hi)]
    if len(rows) < 6:
        return BitResult(False, note='doan thanh khoan qua ngan trong anh')
    w_exp = max(3.0, 2.0 * pixels_per_mm_perp(cam, tip, bit_len, 0.35) * 3.5)       # rong toi da du kien (px), cho cua so
    half = int(np.ceil(w_exp + 14))
    xs, ws, con, ok = [], [], [], []
    fg_rows = []
    for r in rows:
        t = (r - v0) / (v1 - v0)
        xc = u0 + (u1 - u0) * t
        x0 = int(round(xc)) - half
        if x0 < 0 or x0 + 2 * half + 1 > W or r < 0 or r >= H:
            continue
        seg = I[r, x0:x0 + 2 * half + 1]
        bl, br = seg[:5].mean(), seg[-5:].mean()
        xx = np.arange(len(seg))
        bg = bl + (br - bl) * xx / (len(seg) - 1)
        d = seg - bg
        fg_rows.append((d.max(), r, x0, bg, d))
    if len(fg_rows) < 6:
        return BitResult(False, note='cua so ngoai anh')
    contrast = float(np.median([f[0] for f in fg_rows]))
    if contrast < MIN_CONTRAST:
        return BitResult(False, contrast=contrast, note='khong du tuong phan (khong co thanh khoan)')
    peak = float(np.median([f[0] for f in fg_rows]))                                # muc sang cua dao so voi nen
    for dm, r, x0, bg, d in fg_rows:
        cov = np.clip(d / peak, 0.0, 1.0)
        s = cov.sum()
        if s < 0.5:
            continue
        cx = float((cov * np.arange(len(cov))).sum() / s) + x0
        xs.append((r, cx))
        ws.append(float(s))
        con.append(dm)
    if len(xs) < 6:
        return BitResult(False, contrast=contrast, note='khong du hang hop le')
    rr, cxs = np.array(xs).T
    A = np.polyfit(rr, cxs, 1)
    res = cxs - np.polyval(A, rr)
    keep = np.abs(res) < 3 * max(np.median(np.abs(res)) * 1.4826, 0.15)
    if keep.sum() < 6:
        return BitResult(False, contrast=contrast, note='tam khong thang hang')
    A = np.polyfit(rr[keep], cxs[keep], 1)
    theta = np.arctan(A[0])
    w_row = float(np.median(np.array(ws)[keep]))
    w_perp = w_row * np.cos(theta)
    exp_slope = (u1 - u0) / (v1 - v0)
    frac = float(keep.sum() / len(rows))
    present = frac >= 0.5 and abs(A[0] - exp_slope) < 0.12 and w_perp > 1.0
    k = pixels_per_mm_perp(cam, tip, bit_len, 0.5 * (t_range[0] + t_range[1]))
    return BitResult(bool(present), w_perp, float(w_perp / k) if present else 0.0, contrast, frac,
                     '' if present else 'duong tam khong khop truc mong doi')


def classify(d_mm, diameters):
    """-> (chi so gan nhat, tin cay 0..1, khoang cach hai co gan nhat - 2 * lech)."""
    dm = np.asarray(diameters, float)
    dist = np.abs(dm - d_mm)
    order = np.argsort(dist)
    i, j = int(order[0]), int(order[1])
    half = (np.diff(np.sort(dm)).min() / 2.0)                         # nua khoang cach nho nhat giua hai co
    conf = float(max(0.0, 1.0 - dist[i] / half))
    return i, conf, float(dist[j] - dist[i])


# ------------------------------------------------------------------ lo ga co dao ----
def slot_score(img, cam, mouth, r=sc.STORED_D / 2, h=sc.STORED_H):
    """Diem (muc xam) = trung vi trong hinh chieu than dao du kien - trung vi vong quanh. Lon (> ~70) = co dao."""
    import cv2
    ang = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    ring = np.stack([mouth[0] + r * np.cos(ang), mouth[1] + r * np.sin(ang)], axis=1)
    P = np.vstack([np.column_stack([ring, np.full(24, mouth[2] - 5.0)]), np.column_stack([ring, np.full(24, mouth[2] + h)])])
    u, v, _ = cam.project(P)
    if not np.all(np.isfinite(u)):
        return -1e9
    pts = np.round(np.column_stack([u - 0.5, v - 0.5])).astype(np.int32)
    hull = cv2.convexHull(pts)
    m = np.zeros(img.shape, np.uint8)
    cv2.fillConvexPoly(m, hull, 1)
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
    inner = cv2.erode(m, k)
    outer = cv2.dilate(m, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (31, 31))) - cv2.dilate(m, k)
    if inner.sum() < 20 or outer.sum() < 20:
        return -1e9
    return float(np.median(img[inner > 0]) - np.median(img[outer > 0]))


SLOT_OCC_MIN = 70.0


# ------------------------------------------------------------------ cap cao ----
class ToolVision:
    """Camera 1: quan sat tai diem cho tren lo k (robot dung yen): dao tren spindle (duong kinh) + 4 lo co dao khong."""

    def __init__(self, cc=None, diameters=None, icfg=None):
        self.cc = cc or cck.load_cfg()
        self.cam = sc.Camera(self.cc, icfg)
        self.diameters = tuple(diameters or load_diameters())

    def render(self, tip, held, occupied, extra=()):
        """Anh gia lap cua trang thai THAT: dao `held` (0..3, -1 khong) tren spindle o mui `tip`, cac lo trong `occupied` co dao."""
        d = None if held < 0 else self.diameters[held]
        L = sc.BIT_LEN
        if held >= 0:
            try:
                L = tool_bit(held).protrusion_mm                # chieu dai mui that theo ga (drill_materials.yaml)
            except Exception:                                   # noqa: BLE001  (bo diameters tuy chinh: giu BIT_LEN gia dinh)
                pass
        items = (sc.scene_floor() + sc.scene_poles([self.cc]) + sc.scene_rack(occupied=sorted(occupied))
                 + sc.scene_spindle(tip, d, L) + list(extra))
        return sc.render(items, self.cam)

    def analyse(self, img, tip, mouths):
        """Xu ly anh -> Observation (khong biet trang thai that)."""
        b = measure_bit(img, self.cam, tip)
        scores = {k: slot_score(img, self.cam, mouths[k]) for k in range(N_SLOT)}
        occ = {k for k, s in scores.items() if s > SLOT_OCC_MIN}
        if not b.present:
            return Observation(-1, occ, b, -1, 1.0 if b.contrast < MIN_CONTRAST else 0.0, 0.0, scores, img)
        i, conf, margin = classify(b.diameter_mm, self.diameters)
        return Observation(i if conf >= CONF_MIN else -2, occ, b, i, conf, margin, scores, img)

    def observe(self, tip, mouths, held, occupied):
        img = self.render(tip, held, occupied)
        return self.analyse(img, tip, mouths)
