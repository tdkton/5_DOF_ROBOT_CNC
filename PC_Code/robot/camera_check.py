"""Camera kiem tra mui khoan (quy trinh MOI 2026-12-01): camera gan tren cot thap canh ga dao, nghieng xuong, nhin ve phia ga.
GIA LAP, khong noi PLC, chua co anh / thu vien thi giac that: "kiem tra" o day la so sanh trang thai MONG DOI voi trang thai
"quan sat" cua mo phong (co the chen loi gia lap de thu), kem kiem tra mui khoan co nam trong tam nhin gia dinh hay khong.

Toa do THUC (mm), cung he voi tool_rack.py (mat ban z = 0, truc J1 o goc). Y nguoc voi CAD: dung cfg.from_world.
    - tam camera: (600, 0), cao 350 mm, nghieng 50 do so voi phuong ngang (nhin xuong), huong ve tam ga dao (mac dinh -x)
    - cot nhom 20 x 20 dung thang, than camera nam tren dinh cot (khong con tru nhua nam ngang 150 mm nhu ban cu)
    - KICH THUOC than camera la so do thuc (77 x 48,7 x 45); THU TU canh (rong / cao / sau) la GIA DINH; FOV (fov_h / fov_v) la GIA DINH,
      chua co thong so Rapoo C260 trong du an -> phai do / tra lai. Ket qua "trong tam nhin" chi tin cay khi da chinh hai so nay.
    - mui khoan luon THANG DUNG, dung tai diem cho phia tren lo (z = mieng lo + h_cho). Khong con tu the mui nam ngang (cu: q4 ~ 151 do,
      phai bo [generation_limits]) nen quy dao dung gioi han mem + [generation_limits] binh thuong cua PC.
Ban cu (cay chu L, mui ngang tai (430,-350,450), vung nhin hinh chu nhat tren ban) da bo; tools/tool_camera_preview.py thuoc ban cu va da bi khoa.
"""
import configparser
from dataclasses import dataclass

import numpy as np
import pyvista as pv
import trimesh

from . import config as robot_config
from . import tool_rack

N_PTS = 3000                       # diem lay mau / part robot khi do khe ho
TOOL_LEN = 30.0                    # mm, chieu dai hinh tru dao dung de kiem tra tam nhin (cung gia dinh voi gui/operate.py)


@dataclass
class CamCfg:
    enabled: bool = True
    cam_x: float = 600.0           # mm THUC, tam than camera (nguoi dung dat 2026-12-01: x = 600, y = 0)
    cam_y: float = 0.0
    cam_z: float = 350.0           # mm, do cao tam camera (cot cao ~ 35 cm, camera nam tren dinh cot)
    pitch_deg: float = 50.0        # do, nghieng XUONG so voi phuong ngang (nguoi dung dat 30 do 2026-12-01, doi 50 do cung ngay de thay mui khoan o diem cho)
    yaw_deg: float = None          # huong ngang; None -> huong ve tam ga dao (tool_rack.load_cfg)
    pole: float = 20.0             # mm, tiet dien vuong cot nhom (do thuc te 2026-11-30)
    pole_gap: float = 25.0         # mm, dinh cot thap hon tam camera bay nhieu (than camera ngoi tren dinh cot) - GIA DINH
    pole_h: float = None           # mm, chieu cao cot (camera 2, 2026-12-14: 700). Chi dung khi arm_len > 0
    arm_len: float = 0.0           # mm, thanh ngang tren dinh cot (camera 2: 200). 0 -> camera ngoi tren dinh cot (camera 1)
    arm_dir_deg: float = None      # do, huong ngang tu cot toi camera (THUC); None -> theo yaw
    head: tuple = (77.0, 48.7, 45.0)   # mm, webcam Rapoo C260: (rong ngang, cao, sau doc truc quang) - THU TU la GIA DINH
    fov_h_deg: float = 60.0        # do, goc nhin ngang - GIA DINH, chua co thong so C260 trong du an
    fov_v_deg: float = 45.0        # do, goc nhin dung - GIA DINH
    dwell: float = 1.0             # s dung chup


def load_cfg(path=robot_config.CONFIG_FILE, section='camera'):
    """Doc muc [camera] (camera gia dao, tuy chon; khong co muc -> mac dinh cu (600, 0, cao 350, nghieng 50, nhin ve gia dao))."""
    cc = CamCfg()
    cp = configparser.ConfigParser(inline_comment_prefixes=(';',))
    try:
        cp.read(path, encoding='utf-8')
        if cp.has_section(section):
            s = cp[section]
            cc.enabled = s.getboolean('enabled', fallback=cc.enabled)
            cc.cam_x = s.getfloat('cam_x_mm', fallback=cc.cam_x)
            cc.cam_y = s.getfloat('cam_y_mm', fallback=cc.cam_y)
            cc.cam_z = s.getfloat('cam_z_mm', fallback=cc.cam_z)
            cc.pitch_deg = s.getfloat('pitch_deg', fallback=cc.pitch_deg)
            if s.get('yaw_deg', fallback='').strip():
                cc.yaw_deg = s.getfloat('yaw_deg')
            cc.fov_h_deg = s.getfloat('fov_h_deg', fallback=cc.fov_h_deg)
            cc.fov_v_deg = s.getfloat('fov_v_deg', fallback=cc.fov_v_deg)
            cc.arm_len = s.getfloat('arm_len_mm', fallback=cc.arm_len)
            if s.get('arm_dir_deg', fallback='').strip():
                cc.arm_dir_deg = s.getfloat('arm_dir_deg')
            if s.get('pole_h_mm', fallback='').strip():
                cc.pole_h = s.getfloat('pole_h_mm')
                if cc.arm_len > 0:                              # than camera treo DUOI thanh ngang (dinh thanh = dinh cot)
                    cc.cam_z = cc.pole_h - cc.pole - cc.head[2] / 2
    except Exception:                                       # noqa: BLE001
        pass
    return cc


def load_work_cfg(path=robot_config.CONFIG_FILE):
    """Camera THU HAI nhin vao vung khoan: muc [camera_work] (2026-12-01). Khong co muc -> None (chi co camera gia dao)."""
    cp = configparser.ConfigParser(inline_comment_prefixes=(';',))
    try:
        cp.read(path, encoding='utf-8')
    except Exception:                                       # noqa: BLE001
        return None
    if not cp.has_section('camera_work'):
        return None
    cc = load_cfg(path, 'camera_work')
    return cc if cc.enabled else None


# ------------------------------------------------------------------ hinh hoc ----
def cam_pos(cc):
    return np.array([cc.cam_x, cc.cam_y, cc.cam_z])


def yaw_rad(cc):
    """Huong ngang cua truc quang (rad, he THUC): theo yaw_deg, mac dinh huong ve tam ga dao."""
    if cc.yaw_deg is not None:
        return float(np.radians(cc.yaw_deg))
    rc = tool_rack.load_cfg()
    return float(np.arctan2(rc.cy - cc.cam_y, rc.cx - cc.cam_x))


def cam_frame(cc):
    """R (3x3, he THUC), cac COT la (f truc quang, e_y ngang, e_z len tren anh); f huong xuong pitch_deg so voi ngang."""
    yaw, pit = yaw_rad(cc), float(np.radians(cc.pitch_deg))
    f = np.array([np.cos(pit) * np.cos(yaw), np.cos(pit) * np.sin(yaw), -np.sin(pit)])
    ey = np.array([-np.sin(yaw), np.cos(yaw), 0.0])
    ez = np.cross(f, ey)
    return np.stack([f, ey, ez], axis=1)


def lens_point(cc):
    """Tam mat kinh (THUC): mat truoc than camera doc truc quang."""
    return cam_pos(cc) + cam_frame(cc)[:, 0] * (cc.head[2] / 2)


def look_at(cc, p):
    """Goc lech cua diem p (THUC) so voi truc quang: (lech ngang do, lech dung do, trong_tam_nhin bool). Diem sau mat kinh -> ngoai."""
    R = cam_frame(cc)
    v = (np.asarray(p, float) - lens_point(cc)) @ R
    if v[0] <= 1e-6:
        return 180.0, 180.0, False
    ah, av = float(np.degrees(np.arctan2(v[1], v[0]))), float(np.degrees(np.arctan2(v[2], v[0])))
    return ah, av, bool(abs(ah) <= cc.fov_h_deg / 2 and abs(av) <= cc.fov_v_deg / 2)


def tool_visibility(cc, tip):
    """Kiem tra mui khoan thang dung tai tip (THUC) va dau tren hinh tru dao (tip + TOOL_LEN): -> (tat ca trong tam nhin, lech ngang toi da, lech dung toi da)."""
    tip = np.asarray(tip, float)
    rs = [look_at(cc, tip), look_at(cc, tip + np.array([0.0, 0.0, TOOL_LEN]))]
    return all(r[2] for r in rs), max(abs(r[0]) for r in rs), max(abs(r[1]) for r in rs)


def arm_dir(cc):
    """Vector ngang don vi tu cot toi camera (THUC)."""
    a = np.radians(cc.arm_dir_deg) if cc.arm_dir_deg is not None else yaw_rad(cc)
    return np.array([np.cos(a), np.sin(a)])


def foot_xy(cc):
    """Tam chan cot (THUC). Camera ngoi tren dinh cot: = (cam_x, cam_y); co thanh ngang: lui ve phia sau arm_len."""
    c = np.array([cc.cam_x, cc.cam_y])
    return c - cc.arm_len * arm_dir(cc) if cc.arm_len > 0 else c


def pole_top(cc):
    """Cao dinh cot (mm)."""
    if cc.arm_len > 0:
        return cc.pole_h if cc.pole_h is not None else cc.cam_z + cc.head[2] / 2 + cc.pole
    return cc.cam_z - cc.pole_gap


def obbs_world(cc):
    """Cac khoi (hop co huong day du) cua cot + (thanh ngang) + camera: [(ten, tam(3), nua canh(3), R 3x3)], toa do THUC."""
    foot = foot_xy(cc)
    ztop = pole_top(cc)
    w, h, d = cc.head
    I3 = np.eye(3)
    out = [('cam_base', np.array([*foot, 5.0]), np.array([60.0, 60.0, 5.0]), I3),
           ('cam_pole', np.array([*foot, ztop / 2]), np.array([cc.pole / 2, cc.pole / 2, ztop / 2]), I3)]
    if cc.arm_len > 0:                                   # thanh ngang, mat tren bang dinh cot, mat duoi la cho treo than camera
        u = arm_dir(cc)
        a = float(np.arctan2(u[1], u[0]))
        Rz = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1.0]])
        mid = foot + u * cc.arm_len / 2
        out.append(('cam_arm', np.array([*mid, ztop - cc.pole / 2]),
                    np.array([(cc.arm_len + cc.pole) / 2, cc.pole / 2, cc.pole / 2]), Rz))
    out.append(('cam_head', cam_pos(cc), np.array([d / 2, w / 2, h / 2]), cam_frame(cc)))
    return out


def dim_segments(cc):
    """Cac doan do hien thi tuy chon (he THUC, mm): [(ma, p0, p1, mau, nhan)]: cao cot, tia xuong ban, tam camera -> tam ga (ngang)."""
    c = cam_pos(cc)
    rc = tool_rack.load_cfg()
    ft = foot_xy(cc)
    side = np.array([ft[0] + cc.pole / 2 + 25.0, ft[1]])
    gx = np.array([rc.cx, rc.cy, cc.cam_z])
    segs = [('pole_h', np.array([*side, 0.0]), np.array([*side, pole_top(cc)]), '#65a30d'),
            ('cam_down', c, np.array([c[0], c[1], 0.0]), '#f59e0b'),
            ('cam_to_rack', c, gx, '#e11d48')]
    if cc.arm_len > 0:
        z = pole_top(cc) + 15.0
        segs.append(('arm_len', np.array([*ft, z]), np.array([c[0], c[1], z]), '#7c3aed'))
    return [(k, p0, p1, col, f'{np.linalg.norm(p1 - p0):.1f} mm') for k, p0, p1, col in segs]


def obbs_cad(cfg, cc):
    """Nhu obbs_world nhung trong he CAD (Y lat): R_cad = F R F, F = diag(1, y_sign, 1)."""
    F = np.diag([1.0, cfg.y_sign, 1.0])
    return [(n, cfg.from_world(c), h, F @ R @ F) for n, c, h, R in obbs_world(cc)]


def box_dist(W, obb):
    """Khoang cach (mm) tu moi diem W (n, 3, he CAD) toi hop obb (>= 0; 0 = trong hop / cham)."""
    _, c, half, R = obb
    loc = (W - c) @ R
    return np.linalg.norm(np.maximum(np.abs(loc) - half, 0.0), axis=1)


def meshes_cad(cfg, cc, prefix=''):
    """[(ten, pv mesh, mau)] trong he CAD de ve trong GUI: de, cot, than camera, ong kinh, truc quang, hinh thap tam nhin."""
    out = []
    colors = {'cam_base': '#374151', 'cam_pole': '#4b5563', 'cam_arm': '#4b5563', 'cam_head': '#111827'}
    for name, c, half, R in obbs_cad(cfg, cc):
        m = pv.Cube(center=(0, 0, 0), x_length=2 * half[0], y_length=2 * half[1], z_length=2 * half[2])
        M = np.eye(4)
        M[:3, :3], M[:3, 3] = R, c
        m.transform(M, inplace=True)
        out.append((prefix + name, m, colors[name]))
    Rw = cam_frame(cc)
    f, ey, ez = Rw[:, 0], Rw[:, 1], Rw[:, 2]
    O = lens_point(cc)
    out.append((prefix + 'cam_lens', pv.Cylinder(center=cfg.from_world(O), direction=cfg.from_world(f), radius=14.0, height=6.0), '#38bdf8'))
    L = 450.0                                              # chieu dai ve hinh thap / truc quang (chi de nhin)
    th, tv = np.tan(np.radians(cc.fov_h_deg / 2)), np.tan(np.radians(cc.fov_v_deg / 2))
    cs = [O + L * (f + sh * th * ey + sv * tv * ez) for sh, sv in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    pts = np.array([cfg.from_world(p) for p in [O, *cs]])
    cells = [2, 0, 1, 2, 0, 2, 2, 0, 3, 2, 0, 4, 2, 1, 2, 2, 2, 3, 2, 3, 4, 2, 4, 1]
    out.append((prefix + 'cam_fov', pv.PolyData(pts, lines=np.array(cells)), '#0ea5e9'))
    out.append((prefix + 'cam_axis', pv.lines_from_points(np.array([cfg.from_world(O), cfg.from_world(O + L * f)])), '#ef4444'))
    return out


def tool_dir(robot, cfg, q):
    """Huong truc dung cu (vector don vi, he CAD) tai khop THUC q, huong ra mui khoan."""
    return robot.frames(cfg.joint_to_dh(q))[-1][:3, 2].copy()


# ------------------------------------------------------------------ so sanh trang thai + de xuat ----
STAGES = {'pre_release': 'trước khi nhả mũi khoan', 'post_release': 'sau khi nhả mũi khoan',
          'pre_load': 'trước khi nạp mũi khoan', 'post_load': 'sau khi nạp mũi khoan', 'single': 'kiểm mũi khoan đang gắn'}
FAULTS = [('none', 'Không (bình thường)'),
          ('release_fail', 'Không nhả được mũi khoan (mũi khoan còn trên spindle sau khi nhả)'),
          ('load_fail', 'Không nạp được mũi khoan (spindle trống sau khi nạp)'),
          ('new_empty', 'Lỗ cần nạp thực tế trống (không có mũi khoan)'),
          ('wrong_tool', 'Nạp nhầm mũi khoan (camera thấy mũi khoan khác)')]


def compare_state(e_held, e_occ, seen_held, seen_occ, k):
    """So trang thai MONG DOI voi QUAN SAT tai diem dung o lo k. -> [(ma_loi, mo ta)]; rong = khop.
    ma_loi: spindle_has_tool / spindle_empty / spindle_wrong / slot_empty / slot_full."""
    bad = []
    if e_held < 0 and seen_held >= 0:
        bad.append(('spindle_has_tool', f'mong đợi spindle trống, camera thấy mũi khoan G{seen_held + 1} trên spindle'))
    elif e_held >= 0 and seen_held < 0:
        bad.append(('spindle_empty', f'mong đợi mũi khoan G{e_held + 1} trên spindle, camera thấy spindle trống'))
    elif e_held >= 0 and seen_held != e_held:
        bad.append(('spindle_wrong', f'mong đợi mũi khoan G{e_held + 1} trên spindle, camera thấy mũi khoan khác (G{seen_held + 1})'))
    if (k in e_occ) and (k not in seen_occ):
        bad.append(('slot_empty', f'mong đợi lỗ G{k + 1} có mũi khoan, camera thấy lỗ trống'))
    elif (k not in e_occ) and (k in seen_occ):
        bad.append(('slot_full', f'mong đợi lỗ G{k + 1} trống, camera thấy lỗ có mũi khoan'))
    return bad


def propose(stage, codes, k, others, dwell_s):
    """Danh sach DE XUAT thay doi quy trinh (tu bang co dinh, khong phai ket qua thi giac). others = cac lo con mui khoan (khong tinh lo k)."""
    s = set(codes)
    kk = f'G{k + 1}'
    alt = ', '.join(f'G{j + 1}' for j in sorted(others)) or 'không còn lỗ nào có mũi khoan'
    out = []
    if 'spindle_has_tool' in s and stage == 'post_release':
        out += [f'KHÔNG đi tiếp sang nạp mũi khoan: spindle còn mũi khoan, nạp thêm sẽ va / hỏng mũi khoan.',
                f'Thử nhả lại: hạ vào lỗ {kk}, quay NGƯỢC lâu hơn (đang {dwell_s:g} s → {2 * dwell_s:g} s), rồi rút lên và chụp lại.',
                f'Nếu lỗ {kk} đã có mũi khoan khác hoặc chốt kẹt: đổi sang lỗ trống khác để nhả.',
                'Sau 2 lần thử vẫn lỗi: về home, dừng chu trình, gọi người kiểm tra collet / lực kẹp.']
    if 'slot_empty' in s and stage == 'post_release':
        out += [f'Lỗ {kk} không giữ mũi khoan sau khi nhả: kiểm tra mũi khoan có rơi ngoài lỗ không, rồi hạ sâu hơn (giảm "Độ cao cắm") khi nhả.']
    if 'spindle_empty' in s and stage == 'post_load':
        out += [f'Thử nạp lại: hạ vào lỗ {kk}, quay THUẬN lâu hơn (đang {dwell_s:g} s → {2 * dwell_s:g} s), rút lên và chụp lại.',
                f'Nếu lỗ {kk} vẫn còn mũi khoan sau khi rút: hạ sâu hơn (giảm "Độ cao cắm") rồi nạp lại.',
                'Sau 2 lần thử vẫn lỗi: về home, dừng chu trình, gọi người kiểm tra.']
    if 'spindle_wrong' in s and stage == 'post_load':
        out += ['Camera thấy mũi khoan khác mũi khoan cần nạp: nhả mũi khoan này vào ĐÚNG lỗ trống của nó, kiểm tra thứ tự mũi khoan trên gá, rồi nạp lại mũi khoan đúng.',
                'Không chạy khoan với mũi khoan sai: dừng chu trình cho tới khi người xác nhận.']
    if 'slot_full' in s and stage == 'post_load':
        out += [f'Lỗ {kk} vẫn còn mũi khoan sau khi nạp: coi như nạp chưa thành công, thử nạp lại hoặc dùng mũi khoan ở lỗ khác.']
    if 'slot_empty' in s and stage == 'pre_load':
        out += [f'Lỗ {kk} thực tế trống: BỎ bước hạ xuống lỗ {kk} (hạ vào lỗ trống sẽ không nạp được mũi khoan).',
                f'Đổi sang lỗ còn mũi khoan: {alt}.',
                f'Hoặc cập nhật bảng "mũi khoan đang gắn trên gá" cho khớp thực tế rồi lập lại quỹ đạo.',
                'Không cho phép nạp tiếp cho tới khi người xác nhận.']
    if 'spindle_has_tool' in s and stage == 'pre_load':
        out += ['Spindle còn mũi khoan trước khi nạp: quay lại bước nhả (xem đề xuất ở điểm "sau khi nhả"), không hạ xuống lỗ nạp.']
    if 'spindle_empty' in s and stage in ('pre_release', 'single'):
        out += ['Spindle không có mũi khoan như dự kiến: bỏ bước nhả, cập nhật trạng thái "mũi khoan đang gắn" = Trống rồi lập lại quỹ đạo (chỉ nạp).']
    if 'spindle_wrong' in s and stage in ('pre_release', 'single'):
        out += [f'Mũi khoan trên spindle khác mũi khoan đã khai báo: sửa lại "mũi khoan đang gắn" cho khớp, hoặc nhả đúng lỗ của mũi khoan thật.']
    if 'slot_full' in s and stage == 'pre_release':
        out += [f'Lỗ {kk} đã có mũi khoan khác: không nhả vào lỗ này; chọn lỗ trống khác ({alt} là các lỗ đang có mũi khoan).']
    if not out:
        out = ['Dừng chu trình, về home, gọi người kiểm tra.']
    return out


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
    """Khe ho nho nhat (mm) giua cac part robot va cot / than camera doc 1 quy dao tr (Trajectory). -> (khe ho, part, t)."""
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
