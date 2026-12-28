"""Doc / ghi config.ini o thu muc goc PC_Code.

Quy uoc (tung khop / tung diem):
    q_DH   = huong * q_thuc + offset_home
    p_thuc = (x, s_y * y, z)    voi s_y = -1 neu truc Y thuc te nguoc mo hinh CAD
"""
import configparser
import json
import re
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .kinematics import N_JOINTS, Robot, wrap

ROOT = Path(__file__).resolve().parents[1]
N_SLOT = 3                 # so lo ga dao dang dung: G1..G3 (nguoi dung bo G4 2026-12-28). Khoi ga that van co 4 lo (tool_rack.HOLE_STEP_Y)
CONFIG_FILE = ROOT / 'config.ini'
REPORT_FILE = ROOT / 'assets' / 'cad_report.json'
PARAM_KEYS = ('d1', 'a1', 'a2', 'd2', 'a3', 'd_tool')


def read_ini(path=CONFIG_FILE):
    cfg = configparser.ConfigParser(inline_comment_prefixes=(';', '#'))
    if not cfg.read(path, encoding='utf-8'):
        raise SystemExit(f'khong tim thay {path}')
    return cfg


def write_values(path, section, values):
    """Sua gia tri cac khoa trong mot section, giu nguyen chu thich va thu tu dong."""
    lines = Path(path).read_text(encoding='utf-8').splitlines(keepends=True)
    cur, done = None, set()
    for i, line in enumerate(lines):
        s = re.match(r'\s*\[([^\]]+)\]', line)
        if s:
            cur = s.group(1).strip()
            continue
        m = re.match(r'(\s*([\w]+)\s*=\s*)([^;#\r\n]*?)(\s*([;#].*)?)(\r?\n?)$', line)
        if cur == section and m and m.group(2) in values:
            k = m.group(2)
            lines[i] = f'{m.group(1)}{values[k]}{m.group(4)}{m.group(6)}'
            done.add(k)
    missing = set(values) - done
    if missing:
        raise SystemExit(f'config.ini [{section}] thieu khoa {sorted(missing)}')
    Path(path).write_text(''.join(lines), encoding='utf-8')


def _vec(cfg, section, key):
    v = np.array([float(x) for x in cfg[section][key].split(',')])
    if v.size != N_JOINTS:
        raise SystemExit(f'config.ini [{section}] {key}: can dung {N_JOINTS} gia tri (q1..q{N_JOINTS})')
    return v


@dataclass
class Config:
    step_file: Path          # file STEP lap rap dang dung
    params: dict             # tham so DH (mm)
    cad_pose: np.ndarray     # goc DH cua tu the CAD (rad)
    home_offset: np.ndarray  # goc DH tai home (rad)
    direction: np.ndarray    # +1 / -1
    q_min: np.ndarray        # gioi han goc thuc (rad)
    q_max: np.ndarray
    y_sign: float
    soft_min: np.ndarray     # gioi han mem chong va cham (rad, goc thuc)
    soft_max: np.ndarray
    q34_min: float           # rang buoc q3 + q4 >= q34_min (rad)
    z_min: float             # mat phang san (mm): robot khong xuong thap hon (khi bat gioi han mem)
    soft_enabled: bool
    table: tuple = None      # (size_x, size_y, day, tam_x, tam_y) mm, toa do thuc; None = dung ban trong CAD
    reach_enabled: bool = False   # han che vuon canh tay ra SAU truc de (chong gay canh tay), xem [reach_limit]
    back_margin: float = 30.0     # mm: khuyu J3, co tay J4, mui dao khong duoc o sau truc J1 qua so nay
    gen_max: np.ndarray = None    # goc khop thuc TOI DA khi sinh quy dao (rad, +inf = khong han che), xem [generation_limits]
    q4_floor_q3: np.ndarray = None   # bang q3 (rad, tang dan) cua can duoi q4 chong spindle cham LINK2 khi q3 am sau, xem [soft_limits]
    q4_floor_val: np.ndarray = None  # q4 toi thieu (rad) tuong ung

    def q4_floor_at(self, q3):
        """Can duoi cua q4 (rad) theo q3, thieu bang -> -inf. q3 duoi o bang: +inf (chan); q3 tren cuoi bang: giu gia tri cuoi.
        Giua hai moi bang lay gia tri LON hon (than trong)."""
        if self.q4_floor_q3 is None:
            return -np.inf
        t, v = self.q4_floor_q3, self.q4_floor_val
        if q3 >= t[-1] - 1e-9:                 # tren hoac dung moi cuoi (sai so lam tron): giu gia tri cuoi
            return float(v[-1])
        if q3 < t[0] - 1e-9:
            return np.inf
        i = int(np.searchsorted(t, q3))
        return float(v[i]) if abs(t[i] - q3) < 1e-9 else float(max(v[i - 1], v[i]))

    def upper_limits(self):
        """Can tren hieu dung khi sinh quy dao: min(gioi han mem, rang buoc sinh quy dao)."""
        return self.soft_max if self.gen_max is None else np.minimum(self.soft_max, self.gen_max)

    def joint_to_dh(self, q):
        """Goc khop thuc (rad) -> goc DH (rad)."""
        return self.direction * np.asarray(q) + self.home_offset

    def dh_to_joint(self, q):
        """Goc DH (rad) -> goc khop thuc (rad), trong [-pi, pi)."""
        return wrap(self.direction * (np.asarray(q) - self.home_offset))

    def to_world(self, p):
        """Diem / vector (3,) hoac (n,3) he CAD -> he thuc. Phep lat truc tu nghich dao."""
        return np.asarray(p, dtype=float) * np.array([1.0, self.y_sign, 1.0])

    from_world = to_world

    def reach_back(self, q_joint):
        """Toa do HUONG KINH nho nhat (mm) cua khuyu J3, co tay J4, mui dao so voi truc de J1, do trong mat phang canh tay.
        > 0: o phia truoc truc de; < 0: canh tay vuon ra SAU truc de."""
        q = self.joint_to_dh(q_joint)
        Ts = Robot(self.params).frames(q)
        x1 = np.array([np.cos(q[0]), np.sin(q[0]), 0.0])
        return float(min(Ts[i][:3, 3] @ x1 for i in (2, 3, 5)))

    def within_limits(self, q_joint, soft=False):
        """Trong gioi han khop; soft=True: gioi han mem chong va cham + rang buoc q3 + q4 + (neu bat) han che vuon ra sau."""
        lo, hi = (self.soft_min, self.soft_max) if soft else (self.q_min, self.q_max)
        ok = np.all(q_joint >= lo - 1e-9) and np.all(q_joint <= hi + 1e-9)
        ok = bool(ok and (not soft or q_joint[2] + q_joint[3] >= self.q34_min - 1e-9))
        if ok and soft and q_joint[3] < self.q4_floor_at(q_joint[2]) - 1e-9:
            ok = False
        if ok and soft and self.gen_max is not None:
            ok = bool(np.all(np.asarray(q_joint) <= self.gen_max + 1e-9))
        if ok and soft and self.reach_enabled:
            ok = self.reach_back(q_joint) >= -self.back_margin - 1e-9
        return ok

    def why_not_soft(self, q_joint):
        """Ly do q_joint khong dat gioi han mem (chuoi), '' neu dat."""
        if not self.within_limits(q_joint, soft=False):
            return 'ngoai gioi han khop'
        if not (np.all(q_joint >= self.soft_min - 1e-9) and np.all(q_joint <= self.soft_max + 1e-9)):
            return 'ngoai gioi han mem'
        if q_joint[2] + q_joint[3] < self.q34_min - 1e-9:
            return 'q3 + q4 qua nho'
        if q_joint[3] < self.q4_floor_at(q_joint[2]) - 1e-9:
            return (f'q4 = {np.degrees(q_joint[3]):.1f} < {np.degrees(self.q4_floor_at(q_joint[2])):.1f} do '
                    f'(spindle cham LINK2 khi q3 = {np.degrees(q_joint[2]):.1f} do)')
        if self.gen_max is not None:
            over = [f'q{i + 1} = {np.degrees(q_joint[i]):.1f} > {np.degrees(self.gen_max[i]):g}'
                    for i in range(N_JOINTS) if q_joint[i] > self.gen_max[i] + 1e-9]
            if over:
                return 'vuot rang buoc sinh quy dao (' + ', '.join(over) + ' do)'
        if self.reach_enabled and self.reach_back(q_joint) < -self.back_margin - 1e-9:
            return (f'canh tay vuon ra sau {-self.reach_back(q_joint):.0f} mm > {self.back_margin:g} mm '
                    '(xoay de J1 thay vi vuon ra sau)')
        return ''

    def assets_stale(self):
        """True neu mesh trong assets/ khong duoc tao tu step_file hien tai (doi file hoac file da sua)."""
        try:
            rep = json.loads(REPORT_FILE.read_text(encoding='utf-8'))
            return (Path(rep['step_file']) != self.step_file
                    or abs(rep['step_mtime'] - self.step_file.stat().st_mtime) > 1e-3)
        except (OSError, KeyError, ValueError):
            return True


def load(path=CONFIG_FILE):
    cfg = read_ini(path)
    hw = cfg['hardware_configuration']
    if not cfg.has_section('soft_limits'):                       # config cu: gioi han mem = gioi han khop
        cfg['soft_limits'] = {'enabled': 'false', 'min_deg': cfg['joint_limits']['min_deg'],
                              'max_deg': cfg['joint_limits']['max_deg'], 'q34_min_deg': '-360'}
    sl = cfg['soft_limits']
    table = None
    if cfg.has_section('table'):
        t = cfg['table']
        table = tuple(t.getfloat(k, fallback=d) for k, d in (('size_x_mm', 2000.0), ('size_y_mm', 2000.0),
                                                             ('thickness_mm', 30.0), ('center_x_mm', 0.0),
                                                             ('center_y_mm', 0.0)))
    return Config(step_file=(ROOT / cfg['cad_model']['step_file']).resolve(),
                  params={k: hw.getfloat(k) for k in PARAM_KEYS},
                  cad_pose=np.radians(_vec(cfg, 'cad_model', 'cad_pose_deg')),
                  home_offset=np.radians(_vec(cfg, 'joint_zero', 'home_offset_deg')),
                  direction=_vec(cfg, 'joint_zero', 'direction'),
                  q_min=np.radians(_vec(cfg, 'joint_limits', 'min_deg')),
                  q_max=np.radians(_vec(cfg, 'joint_limits', 'max_deg')),
                  y_sign=-1.0 if cfg['coordinate_frame'].getboolean('flip_y') else 1.0,
                  soft_min=np.radians(_vec(cfg, 'soft_limits', 'min_deg')),
                  soft_max=np.radians(_vec(cfg, 'soft_limits', 'max_deg')),
                  q34_min=np.radians(sl.getfloat('q34_min_deg')),
                  z_min=sl.getfloat('z_min_mm', fallback=-np.inf),
                  soft_enabled=sl.getboolean('enabled', fallback=False),
                  table=table,
                  reach_enabled=cfg.has_section('reach_limit') and cfg['reach_limit'].getboolean('enabled', fallback=False),
                  back_margin=cfg['reach_limit'].getfloat('back_margin_mm', fallback=30.0) if cfg.has_section('reach_limit') else 30.0,
                  gen_max=_gen_max(cfg),
                  **_q4_floor(sl))


def _q4_floor(sl):
    """[soft_limits] q4_floor_q3_deg / q4_floor_deg (hai day cung do dai, q3 tang dan) -> kwargs cua Config."""
    a, b = sl.get('q4_floor_q3_deg', fallback='').strip(), sl.get('q4_floor_deg', fallback='').strip()
    if not a and not b:
        return {}
    t = np.radians([float(x) for x in a.split(',')])
    v = np.radians([float(x) for x in b.split(',')])
    if len(t) != len(v) or len(t) < 2 or np.any(np.diff(t) <= 0):
        raise SystemExit('config.ini [soft_limits] q4_floor_q3_deg / q4_floor_deg: cung so phan tu (>= 2), q3 tang dan')
    return {'q4_floor_q3': t, 'q4_floor_val': v}


def _gen_max(cfg):
    """[generation_limits] max_deg = a, b, c, d ('none' = khong han che) -> rad, hoac None neu tat / khong co."""
    if not (cfg.has_section('generation_limits') and cfg['generation_limits'].getboolean('enabled', fallback=False)):
        return None
    vals = [x.strip().lower() for x in cfg['generation_limits']['max_deg'].split(',')]
    if len(vals) != N_JOINTS:
        raise SystemExit(f'config.ini [generation_limits] max_deg: can dung {N_JOINTS} gia tri')
    return np.array([np.inf if v in ('none', '') else np.radians(float(v)) for v in vals])


def limits_note(cfg):
    """Mot dong mo ta rang buoc sinh quy dao dang dung (hien tren GUI, chi doc)."""
    parts = []
    if cfg.gen_max is not None:
        parts += [f'q{i + 1} ≤ {np.degrees(m):g}°' for i, m in enumerate(cfg.gen_max) if np.isfinite(m)]
    if cfg.reach_enabled:
        parts.append(f'không vươn ra sau quá {cfg.back_margin:g} mm so với trục đế (xoay đế J1 thay vì gập tay ra sau)')
    return ', '.join(parts) if parts else 'không có'
