"""Doc config.ini: kich thuoc khau, vi tri 0 (home) cua khop, chieu truc toa do thuc te.

Quy uoc (tung khop / tung diem):
    q_DH   = huong * q_thuc + offset_home
    p_thuc = (x, s_y * y, z)    voi s_y = -1 neu truc Y thuc te nguoc mo hinh DH
"""
import configparser
from pathlib import Path

import numpy as np

from robot5dof_kinematics import wrap

CONFIG_FILE = Path(__file__).with_name('config.ini')


def _vec(text, name):
    v = np.array([float(x) for x in text.split(',')])
    if v.size != 5:
        raise SystemExit(f'config.ini: {name} can dung 5 gia tri (q1..q5)')
    return v


_cfg = configparser.ConfigParser(inline_comment_prefixes=(';', '#'))
if not _cfg.read(CONFIG_FILE, encoding='utf-8'):
    raise SystemExit(f'khong tim thay {CONFIG_FILE}')

_hw = _cfg['hardware_configuration']
PARAMS = {k: _hw.getfloat(k) / 1000.0 for k in ('d1', 'a1', 'a2', 'a3', 'd5')}   # mm -> m
HOME_OFFSET = np.deg2rad(_vec(_cfg['joint_zero']['home_offset_deg'], 'home_offset_deg'))
DIRECTION = _vec(_cfg['joint_zero']['direction'], 'direction')
Y_SIGN = -1.0 if _cfg['coordinate_frame'].getboolean('flip_y') else 1.0
_FLIP = np.array([1.0, Y_SIGN, 1.0])


def joint_to_dh(q):
    """Goc khop thuc (rad) -> goc DH (rad)."""
    return DIRECTION * np.asarray(q) + HOME_OFFSET


def dh_to_joint(q):
    """Goc DH (rad) -> goc khop thuc (rad), trong [-pi, pi)."""
    return wrap(DIRECTION * (np.asarray(q) - HOME_OFFSET))


def to_world(p):
    """Diem (3,) hoac (n,3) trong he DH -> he toa do thuc. Phep lat truc la tu nghich dao."""
    return np.asarray(p, dtype=float) * _FLIP


from_world = to_world
