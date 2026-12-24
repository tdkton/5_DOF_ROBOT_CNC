"""Nhan dien ga phoi (mat TRANG hinh chu nhat + 4 ke goc TIM) trong anh camera 2, chieu vung lam viec len anh.

Thuat toan (find_plate):
  1. Mat na (anh thu nho 1/2): trang = S thap, V cao; tim = H trong [purple_h], S, V du lon (HSV OpenCV).
  2. Mat trang = thanh phan lien thong lon nhat gan giua anh, ti le dai/rong gan length/width cua ga.
  3. Lay diem bien 4 canh o 60 % giua moi canh (bo 2 dau: ke tim che goc), KHU MEO cac diem (cam2_intrinsics.json),
     khop duong thang (Huber) -> giao 4 duong = 4 goc tren anh khu meo (chinh xac duoi pixel, khong bi ke che).
  4. Xac nhan: dem ke tim nam gan moi goc (score = so goc co tim / 4). Khong du 3 goc -> canh bao.
  5. Tu the: solvePnP (IPPE) 4 goc <-> hinh chu nhat length x width tam (center_x, center_y), canh dai theo X robot,
     canh gan robot = canh o phia robot_side trong anh. Hai cach gan chieu X: chon cach camera nam PHIA TREN mat ga.
Chieu vung lam viec: neu co hieu chuan robot-camera (cam2_calib.json) thi dung no (dung that);
khong thi dung tu the ga o buoc 5 (UOC LUONG: gia dinh ga dat dung vi tri CAD).
Chi doc anh, khong mo camera, khong noi PLC.
"""
from dataclasses import dataclass, field, replace
import json

import numpy as np

from .config import CALIB_DIR, CALIB_JSON, load_cam2

INTR = CALIB_DIR / 'cam2_intrinsics.json'


@dataclass
class PlateCfg:
    length_mm: float = 400.0          # canh dai (theo X robot)
    width_mm: float = 200.0           # canh ngan (theo Y robot)
    center_x_mm: float = 0.0
    center_y_mm: float = 390.0
    robot_side: str = 'left'          # robot nam phia nao cua anh: left / right / top / bottom
    margin_mm: float = 15.0           # le an toan ben trong vung lam viec (net dut)
    # nguong do 2026-12-23 tren anh that: mat ga S <= 48, V >= 196 (ngả xanh khi WB tu dong); go ban S 106..130, V ~135;
    # ke tim H ~120, S 160..170, V ~88
    white_s_max: int = 75
    white_v_min: int = 160
    purple_h: tuple = (105, 140)
    purple_s_min: int = 80
    purple_v_min: int = 35


def load_plate_cfg(cc=None):
    import yaml
    from .config import CAM2_YAML
    try:
        y = yaml.safe_load(open(CAM2_YAML, encoding='utf-8')) or {}
    except FileNotFoundError:
        y = {}
    d = y.get('plate') or {}
    c = PlateCfg()
    for k in ('length_mm', 'width_mm', 'center_x_mm', 'center_y_mm', 'margin_mm'):
        if d.get(k) is not None:
            setattr(c, k, float(d[k]))
    for k in ('white_s_max', 'white_v_min', 'purple_s_min', 'purple_v_min'):
        if d.get(k) is not None:
            setattr(c, k, int(d[k]))
    if d.get('purple_h'):
        c.purple_h = tuple(int(v) for v in d['purple_h'])
    if d.get('robot_side'):
        c.robot_side = str(d['robot_side']).strip().lower()
    return c


def load_intrinsics(path=INTR):
    try:
        J = json.load(open(path, encoding='utf-8'))
        return np.array(J['K'], float), np.array(J['dist'], float), (int(J['W']), int(J['H']))
    except FileNotFoundError:
        return None


@dataclass
class PlateResult:
    ok: bool
    msg: str
    corners_px: np.ndarray = None     # 4 goc tren anh GOC (co meo), thu tu TL TR BR BL
    purple: int = 0                   # so goc co ke tim
    rvec: np.ndarray = None
    tvec: np.ndarray = None
    cam_height_mm: float = float('nan')   # tam camera cao hon mat ga
    tilt_deg: float = float('nan')
    mm_per_px: float = float('nan')
    fit_px: float = float('nan')      # loi khop goc (px) cua tu the
    extra: dict = field(default_factory=dict)


def _ordered(c):
    """4 diem -> TL TR BR BL."""
    c = np.asarray(c, float)
    s, d = c.sum(1), c[:, 0] - c[:, 1]
    return np.array([c[np.argmin(s)], c[np.argmax(d)], c[np.argmax(s)], c[np.argmin(d)]])


def find_plate(img, intr=None, pc=None):
    """img BGR (anh goc camera 2) -> PlateResult. intr = (K, dist, (W, H)) hoac None (doc cam2_intrinsics.json)."""
    import cv2
    pc = pc or load_plate_cfg()
    intr = intr if intr is not None else load_intrinsics()
    if intr is None:
        return PlateResult(False, 'chua co cam2_intrinsics.json (lam buoc 1 truoc)')
    K, dist, _ = intr
    H, W = img.shape[:2]
    f = 2                                                   # thu nho de nhanh
    sm = cv2.resize(img, (W // f, H // f), interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(sm, cv2.COLOR_BGR2HSV)
    h0, h1 = pc.purple_h
    purple = ((hsv[..., 0] >= h0) & (hsv[..., 0] <= h1) & (hsv[..., 1] >= pc.purple_s_min)
              & (hsv[..., 2] >= pc.purple_v_min)).astype(np.uint8)
    purple = cv2.morphologyEx(purple, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    white = ((hsv[..., 1] <= pc.white_s_max) & (hsv[..., 2] >= pc.white_v_min)).astype(np.uint8)
    roi = _purple_roi(purple)
    if roi is not None:
        # ke tim khoanh vung ga: chi xet trong bao loi cua ke; mau trang lay mau o giua vung (tu thich nghi WB)
        white = white & roi
        white = _adaptive_white(hsv, white, roi, pc)
    white = cv2.morphologyEx(white, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, lab, st, cen = cv2.connectedComponentsWithStats(white)
    want = pc.length_mm / pc.width_mm
    best, bscore = None, 0.0
    for i in range(1, n):
        x, y, w, h, a = st[i]
        if a < 0.01 * sm.shape[0] * sm.shape[1]:
            continue
        cnt = max(cv2.findContours((lab == i).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0], key=cv2.contourArea)
        a = cv2.contourArea(cnt)                            # lap lo (marker / phoi / giay tren mat ga)
        rect = cv2.minAreaRect(cnt)
        L, S = max(rect[1]), max(1.0, min(rect[1]))
        fill = a / max(1.0, L * S)
        ratio_err = abs(np.log((L / S) / want))
        if fill < 0.75 or ratio_err > 0.35:
            continue
        npur = _purple_near(purple, cv2.boxPoints(rect), 0.15 * S)
        score = a * fill / (1 + 3 * ratio_err) * (1 + npur)        # uu tien mat trang co ke tim o goc
        if score > bscore:
            best, bscore = i, score
    if best is None:
        return PlateResult(False, 'khong thay mat trang hinh chu nhat (ti le dai/rong ~%.1f)' % want)
    m = lab == best
    x, y, w, h, _ = st[best]
    box = _ordered(cv2.boxPoints(cv2.minAreaRect(np.column_stack(np.where(m)[::-1]).astype(np.float32))))
    # diem bien: quet theo phuong vuong goc tung canh cua hop xoay, lay 60 % giua
    lines, pts_all = [], []
    for k in range(4):
        a, b = box[k], box[(k + 1) % 4]
        u = (b - a) / np.linalg.norm(b - a)
        nrm = np.array([u[1], -u[0]])
        ctr = box.mean(0)
        if np.dot(ctr - a, nrm) < 0:
            nrm = -nrm                                      # nrm huong vao trong
        pts = []
        L = np.linalg.norm(b - a)
        for t in np.linspace(0.2 * L, 0.8 * L, 60):
            p0 = a + u * t - nrm * 12                       # bat dau ngoai bien 12 px (anh nho)
            for s in range(0, 60):
                q = p0 + nrm * s
                qi = int(round(q[1])), int(round(q[0]))
                if 0 <= qi[0] < m.shape[0] and 0 <= qi[1] < m.shape[1] and m[qi]:
                    pts.append(q - nrm * 0.5)
                    break
        if len(pts) < 15:
            return PlateResult(False, f'canh {k} cua mat trang khong ro ({len(pts)} diem)')
        P = (np.array(pts) + 0.5) * f - 0.5                 # ve toa do anh goc
        Pu = cv2.undistortPoints(P.reshape(-1, 1, 2).astype(np.float64), K, dist, P=K).reshape(-1, 2)
        vx, vy, x0, y0 = cv2.fitLine(Pu.astype(np.float32), cv2.DIST_HUBER, 0, 0.01, 0.01).ravel()
        lines.append((np.array([x0, y0], float), np.array([vx, vy], float)))
        pts_all.append(Pu)
    C = []
    for k in range(4):
        (p, u), (q, v) = lines[k - 1], lines[k]
        t = np.linalg.solve(np.array([u, -v]).T, q - p)[0]
        C.append(p + t * u)
    Cu = _ordered(C)                                        # goc tren anh khu meo (K)
    # chieu nguoc ve anh goc (co meo) de ve
    nrmz = np.column_stack([(Cu[:, 0] - K[0, 2]) / K[0, 0], (Cu[:, 1] - K[1, 2]) / K[1, 1], np.ones(4)])
    Cd = cv2.projectPoints(nrmz.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), K, dist)[0].reshape(-1, 2)
    # ke tim gan goc
    np_ = _purple_near(purple, Cd / f, 0.12 * min(w, h))
    if np_ < 2:
        return PlateResult(False, f'mat trang chi co {np_}/4 goc thay ke tim: khong phai ga (hoac ke bi che)', corners_px=Cd, purple=np_)
    res = PlateResult(True, '', corners_px=Cd, purple=np_)
    _pose(res, Cu, K, dist, pc)
    if res.ok and res.fit_px > 10.0:
        res.ok = False
        res.msg = (f'4 goc khong khop hinh chu nhat {pc.length_mm:g} x {pc.width_mm:g} (lech {res.fit_px:.0f} px): '
                   'mep ga bi che / giay de len mep / sai kich thuoc ga trong cam2_config.yaml')
        return res
    if res.ok and np_ < 4:
        res.msg = f'chi {np_}/4 goc thay ke tim'
    return res


def _purple_roi(purple, min_frac=2e-4):
    """Bao loi cac manh tim du lon (ke goc / ke canh) -> mat na uint8 hoac None (it hon 3 manh)."""
    import cv2
    n, lab, st, _ = cv2.connectedComponentsWithStats(purple)
    big = [i for i in range(1, n) if st[i][4] >= min_frac * purple.size]
    if len(big) < 3:
        return None
    amax = max(st[i][4] for i in big)
    big = [i for i in big if st[i][4] >= 0.4 * amax]       # ke that cung co (anh that: ke >= 985 px, vat tim la <= 544)
    if len(big) < 3:
        return None
    big = sorted(big, key=lambda i: -st[i][4])[:8]
    pts = np.column_stack(np.where(np.isin(lab, big))[::-1]).astype(np.int32)
    hull = cv2.convexHull(pts)
    roi = np.zeros_like(purple)
    cv2.fillPoly(roi, [hull], 1)
    return roi


def _adaptive_white(hsv, white, roi, pc):
    """Nguong trang theo mau mat ga lay o giua vung ke tim: |H - Hm| <= 20 (hoac S rat thap), S <= Sm + 20, V >= Vm - 20.
    V chat vi vet phan sang tren go gan nhu khong mau (S 6..14) va chi toi hon mat ga chut it (V ~178 so voi >= 196)."""
    import cv2
    core = cv2.erode(roi, np.ones((1, 1), np.uint8))
    ys, xs = np.where(core > 0)
    cy, cx = ys.mean(), xs.mean()
    hh, ww = (ys.max() - ys.min()) * 0.25, (xs.max() - xs.min()) * 0.25
    sel = (np.abs(ys - cy) < hh) & (np.abs(xs - cx) < ww)
    smp = hsv[ys[sel], xs[sel]]
    smp = smp[(smp[:, 1] <= pc.white_s_max) & (smp[:, 2] >= pc.white_v_min)]
    if len(smp) < 200:
        return white
    hm, sm_, vm = np.median(smp[:, 0]), np.median(smp[:, 1]), np.median(smp[:, 2])
    dh = np.abs(((hsv[..., 0].astype(int) - hm + 90) % 180) - 90)
    ok = (((dh <= 20) | (hsv[..., 1] <= 15)) & (hsv[..., 1] <= sm_ + 20) & (hsv[..., 2] >= vm - 20)).astype(np.uint8)
    return ok & roi


def _purple_near(purple, pts, rad):
    """So diem (anh nho) co du diem tim trong o vuong canh 2*rad quanh no."""
    n = 0
    for c in np.asarray(pts, float):
        y0, y1 = int(max(0, c[1] - rad)), int(min(purple.shape[0], c[1] + rad))
        x0, x1 = int(max(0, c[0] - rad)), int(min(purple.shape[1], c[0] + rad))
        if y1 > y0 and x1 > x0 and purple[y0:y1, x0:x1].sum() > 0.05 * rad * rad:
            n += 1
    return n


def _robot_corners(pc, Cu):
    """Gan 4 goc anh (TL TR BR BL) voi toa do robot: canh dai = X, canh phia robot_side = canh gan (Y nho).
    -> 2 phuong an (doi chieu X)."""
    hx, hy = pc.length_mm / 2, pc.width_mm / 2
    cx, cy = pc.center_x_mm, pc.center_y_mm
    side_idx = {'top': (0, 1), 'right': (1, 2), 'bottom': (2, 3), 'left': (3, 0)}[pc.robot_side]
    near = set(side_idx)
    out = []
    for sgn in (1, -1):
        P = np.zeros((4, 3))
        # 2 goc tren canh gan: Y = cy - hy; 2 goc doi dien: Y = cy + hy. X: theo thu tu quanh hinh
        a, b = side_idx
        P[a] = [cx + sgn * hx, cy - hy, 0]
        P[b] = [cx - sgn * hx, cy - hy, 0]
        # goc doi dien cua a la goc ke a khong thuoc canh gan
        for i in range(4):
            if i in near:
                continue
            nb = (i - 1) % 4 if (i - 1) % 4 in near else (i + 1) % 4
            P[i] = [P[nb][0], cy + hy, 0]
        out.append(P)
    return out


def _pose(res, Cu, K, dist, pc):
    import cv2
    best = None
    for P in _robot_corners(pc, Cu):
        ok, rv, tv = cv2.solvePnP(P.astype(np.float64), Cu.astype(np.float64), K, None, flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            continue
        R, _ = cv2.Rodrigues(rv)
        camz = float((-R.T @ tv).ravel()[2])
        e = float(np.linalg.norm(cv2.projectPoints(P, rv, tv, K, None)[0].reshape(-1, 2) - Cu, axis=1).max())
        if camz > 0 and (best is None or e < best[3]):
            best = (rv, tv, camz, e, R)
    if best is None:
        res.ok, res.msg = False, 'khong giai duoc tu the ga'
        return
    rv, tv, camz, e, R = best
    res.rvec, res.tvec, res.cam_height_mm, res.fit_px = rv, tv, camz, e
    res.tilt_deg = float(np.degrees(np.arccos(min(1.0, abs(R[2, 2])))))
    res.mm_per_px = camz / K[0, 0]


# ------------------------------------------------------------------ vung lam viec
def _clip_rect(poly, x0, x1, y0, y1):
    """Sutherland-Hodgman cat da giac theo hinh chu nhat."""
    def clip(pts, inside, inter):
        out = []
        for i in range(len(pts)):
            a, b = pts[i - 1], pts[i]
            if inside(b):
                if not inside(a):
                    out.append(inter(a, b))
                out.append(b)
            elif inside(a):
                out.append(inter(a, b))
        return out

    def ix(xv):
        return lambda a, b: a + (b - a) * ((xv - a[0]) / (b[0] - a[0]))

    def iy(yv):
        return lambda a, b: a + (b - a) * ((yv - a[1]) / (b[1] - a[1]))
    pts = [np.asarray(p, float) for p in poly]
    for ins, it in ((lambda p: p[0] >= x0, ix(x0)), (lambda p: p[0] <= x1, ix(x1)),
                    (lambda p: p[1] >= y0, iy(y0)), (lambda p: p[1] <= y1, iy(y1))):
        if not pts:
            break
        pts = clip(pts, ins, it)
    return np.array(pts)


def work_polys(pc=None, wc=None):
    """-> dict poly robot XY (mm): plate (mat ga), area (vung lam viec cat theo mat ga), inner (le margin), suggest (12 diem)."""
    from .. import work_area as wa
    pc = pc or load_plate_cfg()
    wc = wc or wa.load_cfg()
    hx, hy = pc.length_mm / 2, pc.width_mm / 2
    x0, x1, y0, y1 = pc.center_x_mm - hx, pc.center_x_mm + hx, pc.center_y_mm - hy, pc.center_y_mm + hy
    plate = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
    out = dict(plate=plate)
    if wc.shape == 'annulus':
        area = _clip_rect(wa._sector_pts(wc)[1], x0, x1, y0, y1)
        mg = pc.margin_mm
        xl, xr = wa.x_range(wc)
        wi = replace(wc, reach_rmin=wc.reach_rmin + mg, reach_rmax=wc.reach_rmax - mg,
                     x_min=(xl + mg) if np.isfinite(xl) else None, x_max=(xr - mg) if np.isfinite(xr) else None)
        inner = _clip_rect(wa._sector_pts(wi)[1], x0 + mg, x1 - mg, y0 + mg, y1 - mg)
        # 12 diem goi y: 4 cot X deu, 3 cung r (trong le)
        xa = max(x0, xl if np.isfinite(xl) else x0) + mg + 35
        xb = min(x1, xr if np.isfinite(xr) else x1) - mg - 35
        r_in, r_out = wi.reach_rmin + 10, wi.reach_rmax - 8
        sug = []
        for r in (r_in, (r_in + r_out) / 2, r_out):
            for xv in np.linspace(xa, xb, 4):
                yv = np.sqrt(max(r * r - xv * xv, 0.0))
                if y0 + mg <= yv <= y1 - mg:
                    sug.append((xv, yv))
        out.update(area=area, inner=inner, suggest=np.array(sug))
    else:
        out.update(area=_clip_rect(wa.corners(wc), x0, x1, y0, y1), inner=None, suggest=np.zeros((0, 2)))
    return out


def projector(res=None, plate_z=None):
    """-> (ham xy_robot (n,2) -> pixel (n,2), nguon 'calib' / 'plate'). Uu tien hieu chuan robot-camera that."""
    import cv2
    cc = load_cam2()
    if CALIB_JSON.exists():
        from .model import load_model
        m = load_model()
        if m.source != 'sim':
            z = plate_z if plate_z is not None else m.plate_z
            return (lambda xy: m.robot_to_pixel(np.asarray(xy, float).reshape(-1, 2), z)), 'calib'
    if res is None or not res.ok or res.rvec is None:
        return None, ''
    K, dist, _ = load_intrinsics()

    def f(xy):
        xy = np.asarray(xy, float).reshape(-1, 2)
        P = np.column_stack([xy, np.zeros(len(xy))])
        return cv2.projectPoints(P, res.rvec, res.tvec, K, dist)[0].reshape(-1, 2)
    del cc
    return f, 'plate'


def densify(poly, step=5.0):
    """Chen diem tren canh dai de duong cong dung sau khi chieu (meo ong kinh)."""
    poly = np.asarray(poly, float)
    out = []
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        n = max(1, int(np.linalg.norm(b - a) // step))
        out += [a + (b - a) * k / n for k in range(n)]
    return np.array(out)


def draw(img, res=None, pc=None):
    """Ve len ban sao anh: mat ga tim thay, vung lam viec, le, 12 diem goi y. -> (anh, thong bao)."""
    import cv2
    pc = pc or load_plate_cfg()
    res = res if res is not None else find_plate(img, pc=pc)
    out = img.copy()
    if res.ok and res.corners_px is not None:
        cv2.polylines(out, [res.corners_px.astype(np.int32)], True, (255, 0, 255), 2, cv2.LINE_AA)
    proj, src = projector(res)
    if proj is None:
        return out, res.msg or 'khong ve duoc vung lam viec'
    pg = work_polys(pc)
    if len(pg['area']):
        ov = out.copy()
        cv2.fillPoly(ov, [proj(densify(pg['area'])).astype(np.int32)], (60, 200, 60))
        out = cv2.addWeighted(ov, 0.35, out, 0.65, 0)
        cv2.polylines(out, [proj(densify(pg['area'])).astype(np.int32)], True, (0, 150, 0), 3, cv2.LINE_AA)
    if pg.get('inner') is not None and len(pg['inner']):
        pi = proj(densify(pg['inner'], 3.0)).astype(np.int32)
        for i in range(0, len(pi), 6):
            cv2.line(out, tuple(pi[i]), tuple(pi[min(i + 3, len(pi) - 1)]), (0, 200, 255), 2, cv2.LINE_AA)
    for k, (x, y) in enumerate(pg['suggest']):
        sq = proj(densify([[x - 19, y - 19], [x + 19, y - 19], [x + 19, y + 19], [x - 19, y + 19]], 4)).astype(np.int32)
        cv2.polylines(out, [sq], True, (255, 60, 0), 2, cv2.LINE_AA)
        c = proj([[x, y]])[0].astype(int)
        cv2.putText(out, str(k), (c[0] + 22, c[1] - 22), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 60, 0), 2, cv2.LINE_AA)
    msg = ('vung lam viec theo HIEU CHUAN robot-camera' if src == 'calib' else
           f'UOC LUONG theo ga (gia dinh ga dung vi tri CAD), camera cao {res.cam_height_mm:.0f} mm tren mat ga, '
           f'nghieng {res.tilt_deg:.1f} do, {res.mm_per_px:.2f} mm/px, ke tim {res.purple}/4')
    if res.msg:
        msg += ' | ' + res.msg
    return out, msg
