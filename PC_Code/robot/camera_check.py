"""Camera kiem tra mui khoan: mo hinh 3D cay chu L, tu the kiem (mui khoan NAM NGANG), IK, khe ho robot - camera. GIA LAP, khong noi PLC.

Toa do THUC (mm), cung he voi tool_rack.py (mat ban z = 0, truc J1 o goc). Y nguoc voi CAD: dung cfg.from_world.
    - vung nhin cua camera: hinh chu nhat 4 goc (300,-200) (500,-400) (400,-500) (200,-300); tam anh = cham den (350,-350)
    - cay chu L: chan o (450,-450) (trong vung do), cot thang len 500 mm, doan tim nam ngang cua vao tren cham den,
      dau camera huong xuong. KICH THUOC TIET DIEN / DAU CAMERA la gia dinh de ve va kiem va cham, phai do lai tren may that.
    - tu the kiem: mui khoan nam ngang (pitch 0, song song mat ban) tai tip_xy (mac dinh (430,-350)), z_tip 450 mm, cot cao 676 mm, chan coc (275,-480).
      (Chan coc o (450,-450) nam ngay tren duong xuyen tam -> mui tai r 610 doc tia goc se cham coc; da quet chon diem khac.)

LUU Y GIOI HAN: voi gioi han hien tai (config.ini) mui nam ngang KHONG toi duoc: no doi q4 ~ 140..175 do, trong khi
[generation_limits] max_deg q4 = 80. Module nay IK voi gioi han mem (soft) + q3+q4 + vuon ra sau, NHUNG BO rang buoc
[generation_limits] (nguoi dung chon 2026-11-29, chi cho thao tac kiem nay, khong sua config.ini). Qua do cung phai
bao dong: neu QD75 con bac B thi may that chi toi +-45 do (thiet bi duoc bao da bac D 2026-11-30, chua kiem Pr.12/13/15). Xem docs/ga_dao.md muc 6f.
"""
import configparser
from dataclasses import dataclass

import numpy as np
import pyvista as pv
import trimesh

from . import config as robot_config

N_PTS = 3000                       # diem lay mau / part robot khi do khe ho


@dataclass
class CamCfg:
    enabled: bool = True
    foot_x: float = None           # mm; None -> tinh de TAM CAMERA trung tam vung nhin (xem snap_foot); config [camera] foot_x_mm / foot_y_mm thi dung nhu da cho
    foot_y: float = None
    yaw_deg: float = float(np.degrees(np.arctan2(130.0, 75.0)))   # huong tru nhua tren mat ban (giu nhu khao sat cu: chan (275,-480) -> tam anh)
    height: float = 676.0          # mm, cot thang
    pole: float = 20.0             # mm, tiet dien vuong cua cot nhom (do thuc te 2026-11-30: 20x20)
    arm: float = 20.0              # mm, tiet dien vuong tru nhua nam ngang (do thuc te: 20x20)
    arm_len: float = 150.0         # mm, chieu dai tru nhua tinh tu mat ben cot nhom (do thuc te: 15 cm)
    head: tuple = (77.0, 48.7, 45.0)  # mm, webcam Rapoo C260: (doc tru nhua, ngang, cao); than may tieu chuan 77 x 48.7 x 45
    head_off: float = 35.0         # mm, tam camera lech NGANG (vuong goc tru nhua, nam ngang) so voi truc tru nhua, ve phia +n (2026-11-30, theo mui ten do nguoi dung ve); z khong dang ke
    head_along: float = 65.0       # mm, tam camera doc tru nhua tinh tu tam tru nhua (+ = xa cot); pole/2 + arm_len/2 + 65 = 150 mm tu truc cot nhom toi tam camera (2026-11-30)
    corners: tuple = ((300.0, -200.0), (500.0, -400.0), (400.0, -500.0), (200.0, -300.0))
    tip_r: float = 610.0           # mm tu truc J1 doc duong thang goc -> tam vung nhin (chi dung khi tip_xy = None)
    tip_xy: tuple = (430.0, -350.0)  # mm THUC, diem mui khi chup (khao sat 2026-11-29: z 450, khe ho lon nhat, q4 151 do)
    tip_z: float = 450.0           # mm, do cao mui khi chup
    dwell: float = 1.0             # s dung chup


def load_cfg(path=robot_config.CONFIG_FILE):
    """Doc muc [camera] tuy chon trong config.ini (khong co thi dung mac dinh; config.ini KHONG duoc sua o day)."""
    cc = CamCfg()
    cp = configparser.ConfigParser(inline_comment_prefixes=(';',))
    try:
        cp.read(path, encoding='utf-8')
        if cp.has_section('camera'):
            s = cp['camera']
            cc.enabled = s.getboolean('enabled', fallback=cc.enabled)
            cc.foot_x = s.getfloat('foot_x_mm', fallback=cc.foot_x)
            cc.foot_y = s.getfloat('foot_y_mm', fallback=cc.foot_y)
            cc.height = s.getfloat('height_mm', fallback=cc.height)
            cc.tip_r = s.getfloat('tip_r_mm', fallback=cc.tip_r)
            if s.has_option('tip_x_mm') and s.has_option('tip_y_mm'):
                cc.tip_xy = (s.getfloat('tip_x_mm'), s.getfloat('tip_y_mm'))
            cc.tip_z = s.getfloat('tip_z_mm', fallback=cc.tip_z)
    except Exception:                                       # noqa: BLE001
        pass
    if cc.foot_x is None or cc.foot_y is None:
        snap_foot(cc)
    return cc


def snap_foot(cc):
    """Dat chan cot sao cho tam camera nam dung tai tam vung nhin (hinh chu nhat xanh)."""
    u, _ = arm_dir(cc)
    n = np.array([-u[1], u[0]])
    f = view_center(cc) - u * (cc.pole / 2 + cc.arm_len / 2 + cc.head_along) - n * cc.head_off
    cc.foot_x, cc.foot_y = float(f[0]), float(f[1])


def view_center(cc):
    return np.mean(np.asarray(cc.corners, float), axis=0)


def radial_unit(cc):
    c = view_center(cc)
    return c / np.linalg.norm(c)


def tip_pose(cc, z=None):
    """Mui khoan khi chup (THUC, mm), nam ngang, huong ra xa truc J1."""
    if cc.tip_xy is not None:
        return np.array([cc.tip_xy[0], cc.tip_xy[1], cc.tip_z if z is None else z])
    u = radial_unit(cc)
    return np.array([u[0] * cc.tip_r, u[1] * cc.tip_r, cc.tip_z if z is None else z])


def tip_in_view(cc, p):
    """True neu (x, y) cua p nam trong hinh chu nhat vung nhin."""
    c = np.asarray(cc.corners, float)
    a, b, d = c[0], c[1], c[3]                       # canh a->b va a->d vuong goc
    e1, e2 = b - a, d - a
    s, t = (np.asarray(p[:2], float) - a) @ e1 / (e1 @ e1), (np.asarray(p[:2], float) - a) @ e2 / (e2 @ e2)
    return bool(0 <= s <= 1 and 0 <= t <= 1)


# ------------------------------------------------------------------ hinh hoc camera ----
def obbs_world(cc):
    """Cac khoi (hop co huong quanh z) cua cay chu L: [(ten, tam(3), nua canh(3), yaw rad)], toa do THUC."""
    foot = np.array([cc.foot_x, cc.foot_y])
    u, yaw = arm_dir(cc)
    h = cc.height
    out = [('cam_base', np.array([*foot, 5.0]), np.array([60.0, 60.0, 5.0]), 0.0),
           ('cam_pole', np.array([*foot, h / 2]), np.array([cc.pole / 2, cc.pole / 2, h / 2]), 0.0)]
    mid = foot + u * (cc.pole / 2 + cc.arm_len / 2)          # tru nhua bat dau tu mat ben cot nhom
    out.append(('cam_arm', np.array([*mid, h - cc.arm / 2]), np.array([cc.arm_len / 2, cc.arm / 2, cc.arm / 2]), yaw))
    hx, hy, hz = cc.head
    cam = camera_center_xy(cc)
    out.append(('cam_head', np.array([*cam, h - cc.arm / 2]), np.array([hx / 2, hy / 2, hz / 2]), yaw))  # tam cao = tam tru nhua
    # doan noi ngang: tu truc tru nhua toi tam camera (dai head_off), cung tiet dien tru nhua
    n = np.array([-u[1], u[0]])
    ctr = mid + u * cc.head_along + n * (cc.head_off / 2)
    out.append(('cam_link', np.array([*ctr, h - cc.arm / 2]), np.array([cc.arm / 2, cc.head_off / 2, cc.arm / 2]), yaw))
    return out


def dim_segments(cc):
    """Cac doan do hien thi tuy chon (he THUC, mm): [(ma, p0, p1, mau, nhan)].
    Do dai tinh theo khoang cach 3D giua 2 dau. Tam tru nhom / tru nhua lay o CUNG do cao voi tam camera.
    'cam_to_pole' di tu tam tru nhom toi diem tren truc tru nhua gan camera nhat (doc tru nhua), ghep voi 'cam_to_arm' (ngang) tao chu L."""
    u, _ = arm_dir(cc)
    h = cc.height
    zc = h - cc.arm / 2                                     # do cao tam tru nhua = tam camera
    foot = np.array([cc.foot_x, cc.foot_y])
    cam = camera_center_xy(cc)
    arm_c = foot + u * (cc.pole / 2 + cc.arm_len / 2 + cc.head_along)   # tam tru nhua (diem gan camera nhat tren truc)
    c3, a3, p3 = np.array([*cam, zc]), np.array([*arm_c, zc]), np.array([*foot, zc])
    side = foot - u * (cc.pole / 2 + 25.0)                  # canh cot, phia xa tay: do cao khong bi che trong hop cot
    # (ma, p0, p1, mau, dz): dz > 0 = ve duong kich thuoc doi len cao dz (khong bi che trong than), kem 2 duong dong tro vao 2 dau
    segs = [('cam_to_arm', c3, a3, '#e11d48', 70.0),
            ('cam_to_pole', a3, p3, '#0891b2', 40.0),          # theo phuong tru nhua (thanh phan doc), khong phai duong cheo
            ('pole_h', np.array([*side, 0.0]), np.array([*side, h]), '#65a30d', 0.0),
            ('cam_down', c3, np.array([*cam, 0.0]), '#f59e0b', 0.0)]
    out = []
    for k, p0, p1, col, dz in segs:
        text = f'{np.linalg.norm(p1 - p0):.1f} mm'
        if dz > 0:
            up = np.array([0.0, 0.0, max(dz, h + dz - zc)])   # dua len tren dinh tay (h) it nhat dz
            q0, q1 = p0 + up, p1 + up
            out += [(k, q0, q1, col, text), (k + '_e0', p0, q0, col, ''), (k + '_e1', p1, q1, col, '')]
        else:
            out.append((k, p0, p1, col, text))
    return out


def arm_dir(cc):
    """(vector don vi huong tru nhua, yaw rad) theo yaw_deg."""
    yaw = float(np.radians(cc.yaw_deg))
    return np.array([np.cos(yaw), np.sin(yaw)]), yaw


def camera_center_xy(cc):
    """Tam than webcam (x, y THUC): tam tru nhua + head_along doc tru + head_off ngang (phia +n = (-u_y, u_x))."""
    u, _ = arm_dir(cc)
    n = np.array([-u[1], u[0]])
    return np.array([cc.foot_x, cc.foot_y]) + u * (cc.pole / 2 + cc.arm_len / 2 + cc.head_along) + n * cc.head_off


def obbs_cad(cfg, cc):
    """Nhu obbs_world nhung trong he CAD (Y lat): yaw doi dau."""
    return [(n, cfg.from_world(c), h, y * cfg.y_sign) for n, c, h, y in obbs_world(cc)]


def box_dist(W, obb):
    """Khoang cach (mm) tu moi diem W (n, 3, he CAD) toi hop obb (>= 0; 0 = trong hop / cham)."""
    _, c, half, yaw = obb
    ca, sa = np.cos(-yaw), np.sin(-yaw)
    d = W - c
    loc = np.stack([d[:, 0] * ca - d[:, 1] * sa, d[:, 0] * sa + d[:, 1] * ca, d[:, 2]], axis=1)
    return np.linalg.norm(np.maximum(np.abs(loc) - half, 0.0), axis=1)


def meshes_cad(cfg, cc):
    """[(ten, pv mesh, mau)] trong he CAD de ve trong GUI (cot, doan tim, dau camera, ong kinh, khung vung nhin, cham den)."""
    out = []
    colors = {'cam_base': '#374151', 'cam_pole': '#4b5563', 'cam_arm': '#7e22ce', 'cam_head': '#111827', 'cam_link': '#1f2937'}
    for name, c, half, yaw in obbs_cad(cfg, cc):
        m = pv.Cube(center=c, x_length=2 * half[0], y_length=2 * half[1], z_length=2 * half[2])
        m.rotate_z(np.degrees(yaw), point=c, inplace=True)
        out.append((name, m, colors[name]))
    cen = view_center(cc)
    cam = camera_center_xy(cc)
    lens_c = cfg.from_world(np.array([cam[0], cam[1], cc.height - cc.arm / 2 - cc.head[2] / 2 - 6.0]))
    out.append(('cam_lens', pv.Cylinder(center=lens_c, direction=(0, 0, 1), radius=14.0, height=12.0), '#38bdf8'))
    pts = [cfg.from_world(np.array([x, y, 2.0])) for x, y in list(cc.corners) + [cc.corners[0]]]
    out.append(('cam_fov', pv.lines_from_points(np.array(pts)), '#0ea5e9'))
    out.append(('cam_dot', pv.Sphere(radius=7.0, center=cfg.from_world(np.array([cen[0], cen[1], 4.0]))), '#111111'))
    return out


# ------------------------------------------------------------------ IK (bo rang buoc sinh quy dao) ----
def relaxed_issue(cfg, q):
    """'' neu q dat gioi han mem + q3+q4 + vuon ra sau (KHONG tinh [generation_limits]); nguoc lai la ly do."""
    q = np.asarray(q, float)
    if np.any(q < cfg.soft_min - 1e-9) or np.any(q > cfg.soft_max + 1e-9):
        return 'ngoai gioi han mem'
    if q[2] + q[3] < cfg.q34_min - 1e-9:
        return 'q3 + q4 qua nho'
    if cfg.reach_enabled and cfg.reach_back(q) < -cfg.back_margin - 1e-9:
        return 'vuon ra sau qua muc'
    return ''


def check_solutions(cfg, robot, cc, z=None, pitch=0.0, relax_gen=True):
    """Cac nghiem khop THUC (rad) dua mui ve tu the kiem. Mac dinh BO [generation_limits] (nguoi dung chon lai 2026-11-29); relax_gen=False thi giu."""
    p = tip_pose(cc, z)
    sols = []
    for s in robot.ik_all(cfg.from_world(p), pitch).values():
        if s is None:
            continue
        q = cfg.dh_to_joint(s)
        if not relaxed_issue(cfg, q) and (relax_gen or not generation_excess(cfg, q)):
            sols.append(q)
    return sols


def generation_excess(cfg, q):
    """Cac khop vuot [generation_limits] (de bao dong): [(chi so khop 1..4, goc do, gioi han do)]."""
    if cfg.gen_max is None:
        return []
    return [(i + 1, float(np.degrees(q[i])), float(np.degrees(cfg.gen_max[i]))) for i in range(len(q))
            if q[i] > cfg.gen_max[i] + 1e-9]


def tool_dir(robot, cfg, q):
    """Huong truc dung cu (vector don vi, he CAD) tai khop THUC q, huong ra mui khoan."""
    return robot.frames(cfg.joint_to_dh(q))[-1][:3, 2].copy()


# ------------------------------------------------------------------ khe ho ----
def surface_points(pvmesh, n, seed=0):
    f = pvmesh.faces.reshape(-1, 4)[:, 1:]
    tm = trimesh.Trimesh(np.asarray(pvmesh.points), f, process=False)
    return trimesh.sample.sample_surface(tm, n, seed=seed)[0]


def robot_parts(robot, cfg, n=N_PTS):
    """[(ten, khau, diem be mat (n,3) trong he part)] cho cac part co dinh voi khau 1..4 (bo de, ban)."""
    from .cad_model import load_link_meshes
    return [(name, fr, surface_points(m, n)) for name, fr, _, _, m in load_link_meshes(robot, cfg.cad_pose) if fr >= 1]


def move_clearance(robot, cfg, cc, parts, tr, step=20):
    """Khe ho nho nhat (mm) giua cac part robot va cay camera doc 1 quy dao tr (Trajectory). -> (khe ho, part, t)."""
    obbs = obbs_cad(cfg, cc)
    idx = np.unique(np.append(np.arange(0, len(tr.t), step), len(tr.t) - 1))
    best = (np.inf, '', 0.0)
    for i in idx:
        Ts = robot.frames(cfg.joint_to_dh(tr.q[i]))
        for name, fr, P in parts:
            W = P @ Ts[fr][:3, :3].T + Ts[fr][:3, 3]
            for ob in obbs:
                d = float(box_dist(W, ob).min())
                if d < best[0]:
                    best = (d, f'{name} / {ob[0]}', float(tr.t[i] - tr.t[0]))
    return best


# ------------------------------------------------------------------ duong thang toi / tu camera ----
def relaxed_ik(cfg, robot, q_start):
    """Giong trajectory.ik_solver nhung chi kiem relaxed_issue (BO [generation_limits]); chon nghiem gan nghiem truoc."""
    state = {'q': np.asarray(q_start, float)}

    def ik(p, pitch):
        best = None
        for s in robot.ik_all(cfg.from_world(p), pitch).values():
            if s is None:
                continue
            qj = cfg.dh_to_joint(s)
            if relaxed_issue(cfg, qj):
                continue
            d = np.sum(((qj - state['q'] + np.pi) % (2 * np.pi) - np.pi) ** 2)
            if best is None or d < best[0]:
                best = (d, qj)
        if best is None:
            return None
        state['q'] = best[1]
        return best[1]
    return ik


def relaxed_line(P, q0, p1, pitch1, name, k=1.0, rev=False):
    """Duong thang Descartes cua mui tu q0 toi p1, pitch doi tu pitch hien tai -> pitch1 theo s**k (k=1: tuyen tinh; rev=True: doi nhanh o dau, 1-(1-s)**k); IK BO [generation_limits].
    Tra Move (problems chua kiem: goi lai kiem tra o noi dung). ValueError neu IK that bai doc duong."""
    from dataclasses import replace  # noqa: F401
    from . import trajectory as tj
    from .planner import Move, seg_dist
    cfg, robot, pl = P.cfg, P.robot, P.plan
    p0 = P.tip(q0)
    pitch0 = float(robot.fk(cfg.joint_to_dh(q0))[1])
    p1 = np.asarray(p1, float)
    L = float(np.linalg.norm(p1 - p0))

    def f(sg):
        u = sg / L
        w = 1.0 - (1.0 - u) ** k if rev else u ** k
        return p0 + (p1 - p0) * u, pitch0 + (pitch1 - pitch0) * w
    tr = tj.cartesian((L, f), P.lim, relaxed_ik(cfg, robot, q0), pl.profile)
    v, tip = P.tip_speed(tr)
    dev = float(seg_dist(tip, p0, p1).max())
    m = Move(name, 'Thang ' + pl.profile, tr, info=dict(L=float(np.linalg.norm(p1 - p0)), vtip=float(v.max()), p0=p0, p1=p1,
                                                         k=tj.check(tr, P.lim_full)['k'], straight=dev))
    m.problems = []
    if dev > pl.straight_tol:
        m.problems.append(f'duong di lech duong thang ly tuong {dev:.2f} mm > {pl.straight_tol:g} mm')
    return m


STAGE_LAT = 20.0      # mm: diem cho cach diem chup theo phuong ngang vuong goc truc dao (quet 2026-11-29: khe ho tot nhat)


def stage_point(P, cc, qc, lat=STAGE_LAT):
    """(p_cho THUC, q_cho) cho kieu 'duong thang' toi camera: lech `lat` mm ngang vuong goc truc dao so voi diem chup, cung pitch 0.
    q_cho chon nghiem gan qc. ValueError neu IK that bai."""
    cfg, robot = P.cfg, P.robot
    p1 = tip_pose(cc)
    d = cfg.to_world(tool_dir(robot, cfg, qc)) - cfg.to_world(np.zeros(3))
    ps = p1 + lat * np.array([-d[1], d[0], 0.0])
    q = relaxed_ik(cfg, robot, qc)(ps, 0.0)
    if q is None:
        raise ValueError('khong co nghiem IK cho diem cho truoc camera (mui ngang)')
    return ps, q
