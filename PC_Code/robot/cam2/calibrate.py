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
    # ---- mo hinh PHANG (homography mat ga + thi sai theo tam camera): so sanh, chon mo hinh kiem tra tot hon
    rep['model'] = 'pose'
    try:
        mp, rp = _plane_model(uv, P, fit, hold, K, dist, W, H, pz, m, cc, err_mm)
    except ValueError as e:
        rep['plane_error'] = str(e)
        mp = None
    if mp is not None:
        key = 'holdout_mm' if hold else 'fit_mm'
        rep['pose'] = {k: rep[k] for k in ('fit', 'outliers', 'reproj_px', 'fit_mm', 'holdout_mm', 'affine')}
        rep['plane'] = rp
        if rp[key]['max'] < rep['pose'][key]['max']:
            m = mp
            rep.update(rp, model='plane')
    worst = (rep['holdout_mm'] or rep['fit_mm'])['max']
    rep['pass'] = bool(worst <= cc.max_error_mm)
    rep['plate_z'] = pz
    rep['mm_per_px'] = m.mm_per_px(pz)
    m.info = dict(rep, pairs=pairs)
    return m, rep


PLANE_RANSAC_MM = 3.0      # mo hinh phang: diem cham lech hon chung nay (mm) bi loai khi tinh


def _plane_model(uv, P, fit, hold, K, dist, W, H, pz, pose, cc, err_mm):
    """Homography: toa do chuan hoa (khu meo) -> xy robot (mat cham), RANSAC theo mm roi binh phuong toi thieu tren diem tot.
    Tam camera Cpar cho thi sai: lay tu nghiem PnP; neu nghiem cho camera DUOI mat (he truc robot bi guong so voi camera)
    thi giai lai voi x dao dau roi dao lai (vi tri tam khong phu thuoc chieu truc). -> (CameraModel, bao cao)."""
    import cv2
    n = cv2.undistortPoints(uv.reshape(-1, 1, 2), K, dist).reshape(-1, 2)
    Hr, msk = cv2.findHomography(n[fit], P[fit, :2], cv2.RANSAC, PLANE_RANSAC_MM)
    if Hr is None or msk is None or int(msk.sum()) < 6:
        raise ValueError('homography: qua it diem tot')
    inl = [fit[i] for i in np.flatnonzero(msk.ravel())]
    Hp = cv2.findHomography(n[inl], P[inl, :2], 0)[0]
    mirror = False
    C = pose.center
    if C[2] <= pz + 50.0:                                      # nghiem camera nhin LEN: giai lai trong he x guong
        Q = P[inl] * np.array([-1.0, 1.0, 1.0])
        ok, rv, tv = cv2.solvePnP(Q.reshape(-1, 1, 3), uv[inl].reshape(-1, 1, 2), K, dist, flags=cv2.SOLVEPNP_SQPNP)
        rv, tv = cv2.solvePnPRefineLM(Q.reshape(-1, 1, 3), uv[inl].reshape(-1, 1, 2), K, dist, rv, tv)
        Cm = -cv2.Rodrigues(rv)[0].T @ tv.ravel()
        if not ok or Cm[2] <= pz + 50.0:
            raise ValueError('khong tim duoc tam camera phia tren mat ga')
        C, mirror = np.array([-Cm[0], Cm[1], Cm[2]]), True
    mp = CameraModel(K, dist, pose.R, pose.t, W, H, plate_z=pz, source='calib', trim=pose.trim, Hp=Hp, Cpar=C)
    rp = dict(fit=inl, outliers=[i for i in fit if i not in inl], affine=False, mirror=mirror,
              cam_center=[float(v) for v in C], cam_height_mm=float(C[2] - pz))
    rp['reproj_px'] = float(np.sqrt(np.nanmean(np.sum((mp.project(P[inl]) - uv[inl]) ** 2, 1))))
    rp['fit_mm'] = err_mm(inl, mp)
    rp['holdout_mm'] = err_mm(hold, mp)
    return mp, rp


def drift_reference(model, img, cc=None):
    from . import markers as mk
    cc = cc or load_cam2()
    found = mk.detect(img, cc.dictionary)
    ref = {str(i): list(found[i]) for i in cc.fixed_ids if i in found}
    model.info['drift_ref'] = ref
    return ref


def drift_check(model, img, cc=None):
    """-> (lech toi da mm, {id: mm}, thieu id). Do tren mat ga, khong tinh trim."""
    vec, miss, _ = drift_vectors(model, img, cc)
    per = {k: float(np.hypot(*d)) for k, d in vec.items()}
    return (max(per.values()) if per else float('nan')), per, miss


def drift_vectors(model, img, cc=None):
    """-> ({id: (dX, dY) mm, he robot, HIEN TAI - moc}, thieu id, info). info:
    swap {id: id moc} = marker dang nam o goc cua marker KHAC (dan nham goc);
    mean (dX, dY), rot_deg, resid mm = du lon nhat sau khi khop tinh tien + xoay chung (can >= 3 marker, khong swap; thieu -> nan).
    resid lon = tung marker lech rieng (dan lai / bong), khong phai camera / ga dich ca khoi."""
    from . import markers as mk
    cc = cc or load_cam2()
    ref = model.info.get('drift_ref') or {}
    if not ref:
        raise ValueError('chua co moc troi: chay "drift-ref" ngay sau khi hieu chuan')
    now = mk.detect(img, cc.dictionary)
    P, Q, miss = {}, {}, []
    for k, uv0 in ref.items():
        P[int(k)] = model.to_robot(np.array([uv0]), model.plate_z, trim=False)[0]
        if int(k) not in now:
            miss.append(int(k))
            continue
        Q[int(k)] = model.to_robot(np.array([now[int(k)]]), model.plate_z, trim=False)[0]
    vec = {k: (float(q[0] - P[k][0]), float(q[1] - P[k][1])) for k, q in Q.items()}
    swap = {}
    for k, q in Q.items():
        j = min(P, key=lambda i: np.hypot(*(q - P[i])))
        if j != k and np.hypot(*(q - P[j])) < 25.0:
            swap[k] = j
    info = dict(swap=swap, mean=(float('nan'),) * 2, rot_deg=float('nan'), resid=float('nan'))
    if vec and not swap:
        info['mean'] = tuple(float(t) for t in np.mean(list(vec.values()), 0))
        if len(vec) >= 3:
            a, b = np.array([P[k] for k in vec]), np.array([Q[k] for k in vec])
            a0, b0 = a - a.mean(0), b - b.mean(0)
            th = np.arctan2((a0[:, 0] * b0[:, 1] - a0[:, 1] * b0[:, 0]).sum(), (a0 * b0).sum())
            rot = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
            info.update(rot_deg=float(np.degrees(th)), resid=float(np.hypot(*(b0 - a0 @ rot.T).T).max()))
    return vec, miss, info
