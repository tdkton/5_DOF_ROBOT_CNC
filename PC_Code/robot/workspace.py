"""Vung lam viec (workspace) cua mui dung cu -> mat bao (PolyData) nhe de ve.

Mui dung cu phu thuoc q1..q4. J2, J3, J4 song song nen:
    p = Rz(q1) * (rho, -d2, z)   voi   rho = a1 + a2 cos t2 + a3 cos(t2 + t3) + d_tool cos(psi)
                                       z   = d1 + a2 sin t2 + a3 sin(t2 + t3) + d_tool sin(psi)
    t = goc DH, psi = t2 + t3 + t4 (goc nghieng dung cu trong mat phang tay)
1) Quet (q2, q3, q4) -> anh nhi phan 2D (rho, z): o nao mui dung cu toi duoc.
2) Moi voxel 3D (x, y, z): rho = +-sqrt(x^2 + y^2 - d2^2), q1 = atan2(y, x) - atan2(-d2, rho);
   voxel thuoc workspace neu (rho, z) toi duoc va q1 nam trong gioi han.
3) Mat dong muc 0.5 (marching cubes) -> luoi tam giac vai chuc nghin mat: tinh 1 lan, sau do chi bat / tat.
Chi xet mui dung cu: vung cam (de, ban) loai bo cac voxel nam trong hop bao cua part co dinh.
"""
import numpy as np
import pyvista as pv
from scipy import ndimage

CELL = 6.0        # o luoi 2D (mm)
VOXEL = 10.0      # voxel 3D (mm)


def planar(cfg, qmin, qmax, q34_min=None, step=np.radians(1.0), floor=None, z_min=-np.inf, rho_min=None, pitch=None):
    """-> (anh 2D bool [rho, z], goc luoi (rho0, z0)). qmin, qmax: goc thuc (rad).
    floor (robot.floor.FloorCheck): bo tu the co part nao cua robot thap hon z_min.
    rho_min (mm): khuyu J3, co tay J4 va mui dao khong duoc co huong kinh rho < rho_min (= -back_margin, [reach_limit]).
    pitch (rad, goc DH t2 + t3 + t4): neu co thi q4 bi rang buoc theo q2, q3 (vi du -pi/2 = mui thang dung xuong), chi quet (q2, q3)."""
    P, s, off = cfg.params, cfg.direction, cfg.home_offset
    L = P['a1'] + P['a2'] + P['a3'] + P['d_tool'] + 2 * CELL
    rho0, z0 = -L, P['d1'] - L
    n = int(np.ceil(2 * L / CELL)) + 1
    occ = np.zeros((n, n), bool)
    g2, g3, g4 = (np.arange(qmin[j], qmax[j] + 1e-9, step) for j in (1, 2, 3))
    Q3, Q4 = np.meshgrid(g3, g4, indexing='ij')
    keep = np.ones(Q3.shape, bool) if q34_min is None else Q3 + Q4 >= q34_min - 1e-9
    if q34_min is not None and cfg.q4_floor_q3 is not None:     # q3 am sau: q4 >= can duoi theo bang (spindle khong cham LINK2)
        fl = np.array([cfg.q4_floor_at(x) for x in g3])
        keep &= Q4 >= fl[:, None] - 1e-9
    t3 = s[2] * Q3[keep] + off[2]
    t34 = t3 + s[3] * Q4[keep] + off[3]
    if pitch is not None:
        fl3 = None if (q34_min is None or cfg.q4_floor_q3 is None) else np.array([cfg.q4_floor_at(x) for x in g3])
    for q2 in g2:
        t2 = s[1] * q2 + off[1]
        if pitch is not None:                                    # q4 theo q2, q3: t2 + t3 + t4 = pitch
            t3 = s[2] * g3 + off[2]
            t4 = pitch - t2 - t3
            q4 = (t4 - off[3]) / s[3]
            q4 = (q4 + np.pi) % (2 * np.pi) - np.pi
            ok = (q4 >= qmin[3] - 1e-9) & (q4 <= qmax[3] + 1e-9)
            if q34_min is not None:
                ok &= g3 + q4 >= q34_min - 1e-9
            if fl3 is not None:
                ok &= q4 >= fl3 - 1e-9
            t3, t34 = t3[ok], (t3 + t4)[ok]
        rho = P['a1'] + P['a2'] * np.cos(t2) + P['a3'] * np.cos(t2 + t3) + P['d_tool'] * np.cos(t2 + t34)
        z = P['d1'] + P['a2'] * np.sin(t2) + P['a3'] * np.sin(t2 + t3) + P['d_tool'] * np.sin(t2 + t34)
        if floor is not None:
            ok = floor.lowest(t2, t3, t34 - t3) >= z_min
            rho, z, t3k, t34k = rho[ok], z[ok], t3[ok], t34[ok]
        else:
            t3k, t34k = t3, t34
        if rho_min is not None:                                  # khong vuon ra sau truc de (khuyu, co tay, mui dao)
            r_elbow = P['a1'] + P['a2'] * np.cos(t2)
            r_wrist = r_elbow + P['a3'] * np.cos(t2 + t3k)
            ok = np.minimum(np.minimum(r_elbow, r_wrist), rho) >= rho_min - 1e-9
            rho, z = rho[ok], z[ok]
        occ[((rho - rho0) / CELL).astype(int), ((z - z0) / CELL).astype(int)] = True
    occ = ndimage.binary_closing(occ, np.ones((3, 3)), iterations=2)    # lap lo do buoc quet
    return occ, (rho0, z0)


def volume(cfg, occ, origin, q1min, q1max, zones=()):
    """Anh 2D -> khoi voxel 3D (float 0/1) + (goc, buoc) cho pv.ImageData. zones: [(xmin..zmax)] vung cam."""
    P, s, off = cfg.params, cfg.direction[0], cfg.home_offset[0]
    rho0, z0 = origin
    c = -P['d2']
    R = np.hypot(abs(rho0), c)
    xs = np.arange(-R, R + VOXEL, VOXEL)
    zs = np.arange(z0, z0 + occ.shape[1] * CELL, VOXEL)
    X, Y = np.meshgrid(xs, xs, indexing='ij')
    R2, phi = X**2 + Y**2, np.arctan2(Y, X)
    iz = ((zs - z0) / CELL).astype(int)
    V = np.zeros((len(xs), len(xs), len(zs)), bool)
    ok_r = R2 >= c * c
    for sign in (1.0, -1.0):
        rho = sign * np.sqrt(np.where(ok_r, R2 - c * c, 0.0))
        q1 = (s * (phi - np.arctan2(c, rho) - off) + np.pi) % (2 * np.pi) - np.pi     # goc thuc q1
        m = ok_r & (q1 >= q1min - 1e-9) & (q1 <= q1max + 1e-9)
        ir = np.clip(((rho - rho0) / CELL).astype(int), 0, occ.shape[0] - 1)
        V[m] |= occ[ir[m]][:, iz]
    for x0, x1, y0, y1, za, zb in zones:
        V[np.ix_((xs >= x0) & (xs <= x1), (xs >= y0) & (xs <= y1), (zs >= za) & (zs <= zb))] = False
    return ndimage.gaussian_filter(V.astype(np.float32), 1.0), (xs[0], xs[0], zs[0])


def surface(V, origin):
    """Khoi voxel -> mat bao tam giac (marching cubes muc 0.5)."""
    img = pv.ImageData(dimensions=V.shape, spacing=(VOXEL,) * 3, origin=origin)
    img.point_data['v'] = V.ravel(order='F')
    return img.contour([0.5], scalars='v').compute_normals(auto_orient_normals=True)


def build(cfg, limited, zones=(), margin=10.0, floor=None, generation=False, pitch=None):
    """Mat bao workspace. limited=False: gioi han [joint_limits];
    True: gioi han mem + q3 + q4 + mat phang z >= z_min (ca robot, can floor) + vung cam.
    generation=True (voi limited=True): them rang buoc sinh quy dao: [generation_limits] (q2, q3, q4 toi da)
    va [reach_limit] (khong vuon canh tay ra sau truc de), tuc la vung ma quy dao sinh ra duoc phep toi.

    zones: hop bao (xmin, xmax, ymin, ymax, zmin, zmax) cua part co dinh (de, ban). Part dat tren san nen
    vung cam keo tu mat tren xuong duoi cung (chi xet mui dung cu).
    pitch (rad) khac None: chi tinh cac diem toi duoc VOI goc nghieng dung cu = pitch (vd -pi/2 = mui thang dung).
    """
    if limited:
        lo, hi, q34 = cfg.soft_min, cfg.soft_max, cfg.q34_min
        rho_min = None
        if generation:
            hi = cfg.upper_limits()
            rho_min = -cfg.back_margin if cfg.reach_enabled else None
        zs = [(b[0] - margin, b[1] + margin, b[2] - margin, b[3] + margin, -np.inf, b[5] + margin) for b in zones]
        occ, origin = planar(cfg, lo, hi, q34, floor=floor, z_min=cfg.z_min, rho_min=rho_min, pitch=pitch)
    else:
        lo, hi, zs = cfg.q_min, cfg.q_max, []
        occ, origin = planar(cfg, lo, hi, pitch=pitch)
    V, org = volume(cfg, occ, origin, lo[0], hi[0], zs)
    return surface(V, org)
