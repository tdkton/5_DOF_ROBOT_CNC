"""Mo hinh camera 2: pixel (quy uoc OpenCV, tam pixel = so nguyen) <-> diem robot tren mat phang z = const.

    p_cam = R @ P_world + t ;  (u, v) = K * meo(p_cam / z)
    pixel -> tia -> cat mat phang z  -> (x, y) tho  -> bu affine du A (2x3, tinh tu diem cham)  -> trim (chinh tay)  -> (x, y) robot

Trim (cam2_config.yaml muc trim): p' = Rz(rot_z_deg) (p - pivot) + pivot + (offset_x, offset_y). Lam o toa do robot, sau cung.
Bu affine A chi dung TREN mat phang da do (mat ga / mat phoi): KHONG dung homography cua mat ga cho mat phoi cao hon (thi sai do
thi sai): luon cat tia voi dung mat z cua diem can tinh, A chi sua phan du nho.

Mo hinh PHANG (Hp != None, 2026-12-23): diem cham gan nhu dong phang -> PnP co 2 nghiem (camera tren / duoi mat) va khong
hap thu duoc sai so dong hoc robot / he truc guong. Khi do dung homography Hp: toa do chuan hoa (da khu meo) -> xy robot tren
mat plate_z (8 bac tu do, chap nhan ca he truc bi guong). Mat z khac: chinh thi sai theo tam camera Cpar (tam giac dong dang,
khong phu thuoc chieu truc):  xy(z) = C + (xy_plate - C) * (Cz - z) / (Cz - plate_z).
"""
import json
from dataclasses import asdict
from pathlib import Path

import numpy as np

from .config import CALIB_JSON, PLATE_Z_CAD, Trim, load_cam2


def rot2(deg):
    a = np.radians(deg)
    return np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])


def apply_trim(xy, trim):
    xy = np.atleast_2d(np.asarray(xy, float))
    pv = np.array([trim.pivot_x_mm, trim.pivot_y_mm])
    return (xy - pv) @ rot2(trim.rot_z_deg).T + pv + np.array([trim.offset_x_mm, trim.offset_y_mm])


def undo_trim(xy, trim):
    xy = np.atleast_2d(np.asarray(xy, float))
    pv = np.array([trim.pivot_x_mm, trim.pivot_y_mm])
    return (xy - pv - np.array([trim.offset_x_mm, trim.offset_y_mm])) @ rot2(trim.rot_z_deg) + pv


class CameraModel:
    def __init__(self, K, dist, R, t, W, H, A=None, plate_z=None, source='calib', info=None, trim=None, Hp=None, Cpar=None):
        self.K = np.asarray(K, float).reshape(3, 3)
        self.dist = np.zeros(5) if dist is None else np.asarray(dist, float).ravel()
        self.R = np.asarray(R, float).reshape(3, 3)
        self.t = np.asarray(t, float).ravel()
        self.W, self.H = int(W), int(H)
        self.A = np.array([[1.0, 0, 0], [0, 1.0, 0]]) if A is None else np.asarray(A, float).reshape(2, 3)
        self.plate_z = PLATE_Z_CAD if plate_z is None else float(plate_z)
        self.source = source              # 'calib' = da hieu chuan; 'sim' = mo hinh gia lap tu config.ini [camera_work]
        self.info = info or {}
        self.trim = trim if trim is not None else load_cam2().trim
        self.Hp = None if Hp is None else np.asarray(Hp, float).reshape(3, 3)          # mo hinh phang (xem docstring)
        self.Cpar = None if Cpar is None else np.asarray(Cpar, float).ravel()          # tam camera (he robot) cho thi sai

    @property
    def kind(self):
        return 'plane' if self.Hp is not None else 'pose'

    # ---------------------------------------------------------------- hinh hoc ----
    @property
    def center(self):
        if self.Hp is not None and self.Cpar is not None:
            return self.Cpar
        return -self.R.T @ self.t

    def _norm(self, uv):
        uv = np.atleast_2d(np.asarray(uv, float))
        if not np.any(self.dist):
            return (uv - self.K[:2, 2]) / np.diag(self.K)[:2]
        import cv2
        return cv2.undistortPoints(uv.reshape(-1, 1, 2), self.K, self.dist).reshape(-1, 2)

    def plane_raw(self, uv, z):
        """(n,2) pixel -> (n,2) xy tho tren mat z (chua A, chua trim). Tia song song mat -> nan."""
        n = self._norm(uv)
        d = np.column_stack([n, np.ones(len(n))]) @ self.R          # = (R.T @ d_cam).T
        C = self.center
        with np.errstate(divide='ignore', invalid='ignore'):
            s = (z - C[2]) / d[:, 2]
        s[s <= 0] = np.nan
        return C[:2] + s[:, None] * d[:, :2]

    def _par_k(self, z):
        """He so thi sai: xy(z) = C + (xy_plate - C) * k."""
        C = self.center
        return (C[2] - np.asarray(z, float)) / (C[2] - self.plate_z)

    def to_robot(self, uv, z, trim=True):
        """(n,2) pixel -> (n,2) xy robot tren mat z (da bu A + trim)."""
        if self.Hp is not None:
            import cv2
            n = self._norm(uv)
            xp = cv2.perspectiveTransform(n.reshape(-1, 1, 2), self.Hp).reshape(-1, 2)
            C = self.center
            p = C[:2] + (xp - C[:2]) * np.reshape(self._par_k(z), (-1, 1))
        else:
            p = self.plane_raw(uv, z)
        p = p @ self.A[:, :2].T + self.A[:, 2]
        return apply_trim(p, self.trim) if trim else p

    def project(self, P):
        """(n,3) diem robot -> (n,2) pixel (co meo). Diem sau camera -> nan."""
        P = np.atleast_2d(np.asarray(P, float))
        if self.Hp is not None:
            return self._plane_to_pixel(P[:, :2], P[:, 2])
        pc = P @ self.R.T + self.t
        bad = pc[:, 2] <= 1e-6
        import cv2
        uv, _ = cv2.projectPoints(P.reshape(-1, 1, 3), cv2.Rodrigues(self.R)[0], self.t, self.K, self.dist)
        uv = uv.reshape(-1, 2)
        uv[bad] = np.nan
        return uv

    def robot_to_pixel(self, xy, z, trim=True):
        """Nguoc cua to_robot: (n,2) xy robot tren mat z -> (n,2) pixel."""
        p = undo_trim(xy, self.trim) if trim else np.atleast_2d(np.asarray(xy, float))
        M = self.A[:, :2]
        p = np.linalg.solve(M, (p - self.A[:, 2]).T).T
        if self.Hp is not None:
            return self._plane_to_pixel(p, z)
        return self.project(np.column_stack([p, np.full(len(p), float(z))]))

    def _plane_to_pixel(self, xy, z):
        """Mo hinh phang: xy robot o mat z -> pixel (co meo). Diem cao hon tam camera -> nan."""
        import cv2
        xy = np.atleast_2d(np.asarray(xy, float))
        k = np.broadcast_to(np.asarray(self._par_k(z), float), (len(xy),)).copy()
        C = self.center
        bad = k <= 1e-6
        k[bad] = 1.0
        xp = C[:2] + (xy - C[:2]) / k[:, None]
        n = cv2.perspectiveTransform(xp.reshape(-1, 1, 2), np.linalg.inv(self.Hp)).reshape(-1, 2)
        P = np.column_stack([n, np.ones(len(n))]).reshape(-1, 1, 3)
        uv = cv2.projectPoints(P, np.zeros(3), np.zeros(3), self.K, self.dist)[0].reshape(-1, 2)
        uv[bad] = np.nan
        return uv

    def mm_per_px(self, z):
        return float(abs(self.center[2] - z) / self.K[0, 0])

    # ---------------------------------------------------------------- tao / luu ----
    @classmethod
    def from_sim(cls, trim=None, width=None):
        """Mo hinh camera 2 GIA LAP (config.ini [camera_work] + [camera_image]); chua hieu chuan, chi de thu GUI / tu kiem."""
        from .. import camera_check as cck, sim_camera as sc
        cc = cck.load_work_cfg()
        if cc is None:
            raise RuntimeError('config.ini khong co [camera_work]')
        icfg = sc.load_image_cfg()
        if width:
            icfg.width = int(width)
        cam = sc.Camera(cc, icfg)
        K = np.array([[cam.K.fx, 0, cam.K.cx - 0.5], [0, cam.K.fy, cam.K.cy - 0.5], [0, 0, 1]])   # sim: goc pixel -> OpenCV: tam
        R = np.vstack([cam.right, -cam.up, cam.f])
        return cls(K, None, R, -R @ cam.O, cam.K.W, cam.K.H, plate_z=PLATE_Z_CAD, source='sim',
                   info=dict(note='mo hinh gia lap, CHUA hieu chuan'), trim=trim)

    def to_dict(self):
        return dict(K=self.K.tolist(), dist=self.dist.tolist(), R=self.R.tolist(), t=self.t.tolist(), W=self.W, H=self.H,
                    A=self.A.tolist(), plate_z=self.plate_z, source=self.source, info=self.info,
                    Hp=None if self.Hp is None else self.Hp.tolist(), Cpar=None if self.Cpar is None else self.Cpar.tolist())

    def save(self, path=CALIB_JSON):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(self.to_dict(), indent=1, ensure_ascii=False), encoding='utf-8')
        return path

    @classmethod
    def load(cls, path=CALIB_JSON, trim=None):
        d = json.loads(Path(path).read_text(encoding='utf-8'))
        return cls(d['K'], d.get('dist'), d['R'], d['t'], d['W'], d['H'], d.get('A'), d.get('plate_z'), d.get('source', 'calib'),
                   d.get('info'), trim, d.get('Hp'), d.get('Cpar'))


def load_model(path=CALIB_JSON, allow_sim=True):
    """Mo hinh da hieu chuan neu co file, khong thi mo hinh gia lap (source = 'sim'). Trim luon doc moi tu cam2_config.yaml."""
    trim = load_cam2().trim
    if Path(path).exists():
        return CameraModel.load(path, trim)
    if not allow_sim:
        raise FileNotFoundError(f'chua hieu chuan camera 2: thieu {path}')
    return CameraModel.from_sim(trim)


def trim_dict(trim):
    return asdict(trim) if isinstance(trim, Trim) else dict(trim)
