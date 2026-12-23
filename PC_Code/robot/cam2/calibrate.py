"""Hieu chuan camera 2.

Buoc 1 noi tham (1 lan / khi doi tieu cu): 15-25 anh bang ChArUco o nhieu goc -> K, meo.
Buoc 2 ngoai tham (moi khi camera / ga bi xe dich): marker dan tren mat ga, robot CHAM tam tung marker bang chot nhon gan o kep
  -> cap (pixel tam marker, diem robot x y z cua DAU chot) -> solvePnP (SQPNP + RANSAC, tinh chinh LM) -> R, t.
  Giu `holdout` diem de KIEM TRA (khong dung khi tinh): sai so mm tren mat phang. Du diem: them bu affine du A (chi giu neu kiem tra tot hon).
Buoc 3 troi camera: luu tam cac marker CO DINH (fixed_ids) luc vua hieu chuan; moi ca chay so lai, lech > drift_max_mm -> hieu chuan lai.
"""
import numpy as np

from .config import load_cam2
from .model import CameraModel


def intrinsics_charuco(images, cc=None):
    """images: list anh (BGR / xam) bang ChArUco. -> (K, dist, rms_px, so anh dung, (W, H))."""
    import cv2
    from . import markers as mk
    cc = cc or load_cam2()
    board = mk.charuco_board(cc.charuco, cc.dictionary)
    det = cv2.aruco.CharucoDetector(board)
    objs, imgs, size = [], [], None
    for im in images:
        g = mk.gray(im)
        size = g.shape[::-1]
        ch_c, ch_id, _, _ = det.detectBoard(g)
        if ch_id is None or len(ch_id) < 8:
            continue
        o, p = board.matchImagePoints(ch_c, ch_id)
        objs.append(o.astype(np.float32))
        imgs.append(p.astype(np.float32))
    if len(objs) < 5:
        raise ValueError(f'chi {len(objs)} anh thay du bang ChArUco (can >= 5, nen 15-25)')
    rms, K, dist, _, _ = cv2.calibrateCamera(objs, imgs, size, None, None)
    return K, dist.ravel(), float(rms), len(objs), size


def pick_holdout(xy, n):
    """Chon n diem KIEM TRA rai deu (khong phai cac diem goc ngoai cung): -> chi so."""
    if n <= 0 or len(xy) < 6 + n:
        return []
    c = xy.mean(0)
    order = np.argsort(np.hypot(*(xy - c).T))          # gan tam -> xa tam
    return sorted(order[np.linspace(0, len(xy) - 5, n).astype(int)].tolist())   # bo 4 diem xa nhat (giu cho tinh)


def solve_extrinsics(pairs, K, dist, W, H, cc=None, plate_z=None):
    """pairs: list dict(id, u, v, x, y, z) (x y z = DAU chot cham, mm robot). -> (CameraModel, bao cao dict)."""
    import cv2
    cc = cc or load_cam2()
    uv = np.array([[p['u'], p['v']] for p in pairs], float)
    P = np.array([[p['x'], p['y'], p['z']] for p in pairs], float)
    n = len(pairs)
    if n < 6:
        raise ValueError(f'can it nhat 6 diem cham (dang co {n}); nen 9-12 rai khap vung khoan')
    hold = pick_holdout(P[:, :2], cc.holdout)
    fit = [i for i in range(n) if i not in hold]
    K = np.asarray(K, float)
    dist = np.zeros(5) if dist is None else np.asarray(dist, float)
    ok, rv, tv, inl = cv2.solvePnPRansac(P[fit].reshape(-1, 1, 3), uv[fit].reshape(-1, 1, 2), K, dist,
                                         reprojectionError=cc.ransac_px, flags=cv2.SOLVEPNP_SQPNP)
    if not ok or inl is None or len(inl) < 6:
        raise ValueError('solvePnP khong hoi tu / qua it diem tot: kiem lai cap pixel - diem cham')
    inl = [fit[i] for i in inl.ravel()]
    rv, tv = cv2.solvePnPRefineLM(P[inl].reshape(-1, 1, 3), uv[inl].reshape(-1, 1, 2), K, dist, rv, tv)
    R = cv2.Rodrigues(rv)[0]
    pz = plate_z if plate_z is not None else (cc.plate_z_mm if cc.plate_z_mm is not None else float(np.median(P[:, 2]) - cc.paper_mm))
    m = CameraModel(K, dist, R, tv.ravel(), W, H, plate_z=pz, source='calib', trim=cc.trim)
    rep = dict(n=n, fit=inl, outliers=[i for i in fit if i not in inl], holdout=hold)
    rep['reproj_px'] = float(np.sqrt(np.nanmean(np.sum((m.project(P[inl]) - uv[inl]) ** 2, 1))))

    def err_mm(idx, model):
        if not idx:
            return None
        e = [np.hypot(*(model.to_robot(uv[[i]], P[i, 2], trim=False)[0] - P[i, :2])) for i in idx]
        return dict(rms=float(np.sqrt(np.mean(np.square(e)))), max=float(np.max(e)))
    rep['fit_mm'] = err_mm(inl, m)
    rep['holdout_mm'] = err_mm(hold, m)
    rep['affine'] = False
    if len(inl) >= cc.affine_min_points:
        raw = np.vstack([m.plane_raw(uv[[i]], P[i, 2]) for i in inl])
        X = np.column_stack([raw, np.ones(len(raw))])
        A = np.linalg.lstsq(X, P[inl, :2], rcond=None)[0].T
        m2 = CameraModel(K, dist, R, tv.ravel(), W, H, A=A, plate_z=pz, source='calib', trim=cc.trim)
        h2 = err_mm(hold, m2)
        if hold and h2['rms'] < rep['holdout_mm']['rms']:
            m, rep['affine'], rep['holdout_mm_no_affine'], rep['holdout_mm'] = m2, True, rep['holdout_mm'], h2
            rep['fit_mm'] = err_mm(inl, m)
    worst = (rep['holdout_mm'] or rep['fit_mm'])['max']
    rep['pass'] = bool(worst <= cc.max_error_mm)
    rep['plate_z'] = pz
    rep['mm_per_px'] = m.mm_per_px(pz)
    m.info = dict(rep, pairs=pairs)
    return m, rep


def drift_reference(model, img, cc=None):
    from . import markers as mk
    cc = cc or load_cam2()
    found = mk.detect(img, cc.dictionary)
    ref = {str(i): list(found[i]) for i in cc.fixed_ids if i in found}
    model.info['drift_ref'] = ref
    return ref


def drift_check(model, img, cc=None):
    """-> (lech toi da mm, {id: mm}, thieu id). Do tren mat ga, khong tinh trim."""
    from . import markers as mk
    cc = cc or load_cam2()
    ref = model.info.get('drift_ref') or {}
    if not ref:
        raise ValueError('chua co moc troi: chay "drift-ref" ngay sau khi hieu chuan')
    now = mk.detect(img, cc.dictionary)
    per, miss = {}, []
    for k, uv0 in ref.items():
        if int(k) not in now:
            miss.append(int(k))
            continue
        a = model.to_robot(np.array([uv0]), model.plate_z, trim=False)[0]
        b = model.to_robot(np.array([now[int(k)]]), model.plate_z, trim=False)[0]
        per[int(k)] = float(np.hypot(*(a - b)))
    return (max(per.values()) if per else float('nan')), per, miss
