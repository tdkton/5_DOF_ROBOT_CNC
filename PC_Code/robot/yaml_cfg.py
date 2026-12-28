"""Doc va kiem tra PC_Code/config.yaml: tham so QUY TRINH (khoan, thay khoan, spindle servo, jog) va ghi de tuy chon quy dao.

  from robot import yaml_cfg
  y = yaml_cfg.load()              # dung cache; yaml_cfg.reload() de doc lai sau khi sua file
  y.tool_change.thread(k), y.spindle.period_units, y.drill_params(2.5)

Nguyen tac:
  * CHI chua tham so quy trinh. Gioi han an toan ([safety_tier], [soft_limits], [generation_limits], speed_limit_pps) o lai config.ini.
  * Khoa sai (ngoai khoang, sai kieu, khoa la) -> ConfigError neu ro khoa nao. Khong doan, khong bo qua im lang.
  * Ghi de quy dao ([planning], [motion_limits]): null = giu config.ini; gioi han khop chi duoc GIAM tru khi allow_above_ini.
Tai lieu: docs/23_QUY_TRINH_THAY_KHOAN_JOG_CONFIG_YAML.md.
"""
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np
import yaml

from .config import N_SLOT, ROOT

YAML_FILE = ROOT / 'config.yaml'
INDEX_OK = (360, 180, 90, 45)              # chu ky can goc ma PLC ho tro (chu ky >= UPR / 8; UPR = 10000 -> 10000 / 5000 / 2500 / 1250 don vi, xem docs/22 muc 5)


class ConfigError(ValueError):
    pass


def _fail(path, msg):
    raise ConfigError(f'config.yaml: {path}: {msg}')


def _num(d, key, path, lo=None, hi=None, allow_none=False, integer=False):
    v = d.get(key)
    full = f'{path}.{key}'
    if v is None:
        if allow_none:
            return None
        _fail(full, 'thieu gia tri (khong duoc de null)')
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        _fail(full, f'phai la so, dang la {v!r}')
    if integer and float(v) != int(v):
        _fail(full, f'phai la so nguyen, dang la {v!r}')
    if lo is not None and v < lo or hi is not None and v > hi:
        _fail(full, f'{v} ngoai khoang cho phep [{lo}, {hi}]')
    return int(v) if integer else float(v)


def _bool(d, key, path):
    v = d.get(key)
    if not isinstance(v, bool):
        _fail(f'{path}.{key}', f'phai la true / false, dang la {v!r}')
    return v


def _only(d, allowed, path):
    if not isinstance(d, dict):
        _fail(path, f'phai la mot muc (khoa: gia tri), dang la {type(d).__name__}')
    extra = sorted(set(d) - set(allowed))
    if extra:
        _fail(path, f'khoa la {extra} (go sai ten? hop le: {sorted(allowed)})')


def _list(d, key, path, n=None, lo=None, hi=None, allow_none=True):
    v = d.get(key)
    if v is None and allow_none:
        return None
    if not isinstance(v, (list, tuple)) or (n is not None and len(v) != n):
        _fail(f'{path}.{key}', f'phai la danh sach {n if n else ""} so, dang la {v!r}')
    for x in v:
        if isinstance(x, bool) or not isinstance(x, (int, float)):
            _fail(f'{path}.{key}', f'phan tu {x!r} khong phai so')
        if lo is not None and x < lo or hi is not None and x > hi:
            _fail(f'{path}.{key}', f'{x} ngoai khoang [{lo}, {hi}]')
    return [float(x) for x in v]


# ---------------------------------------------------------------------- cac muc ----
@dataclass
class Drilling:
    default_rpm: float = 3000.0
    rpm_by_diameter_mm: dict = field(default_factory=dict)
    feed_per_rev_mm: float = 0.0
    feed_max_mm_s: float = 4.0
    spin_up_s: float = 1.0
    dwell_bottom_s: float = 0.2


@dataclass
class Spindle:
    units_per_rev: int = 10000
    gear_ratio: float = 1.0
    max_rpm: float = 3000.0
    accel_ms: float = 1000.0
    decel_ms: float = 1000.0
    index_deg: float = 360.0
    hex_offset_deg: float = 0.0
    align_tol_deg: float = 1.0
    align_rpm: float = 20.0
    forward_is_positive: bool = True
    qd75_speed_limit_units_s: float = 750000.0     # Pr.8 dang dat trong GX Works2 (don vi / s)
    qd75_jog_limit_units_s: float = 600000.0       # JOG speed limit value dang dat trong GX Works2 (don vi / s)

    # --- quy doi sang don vi QD75MH4 (chi la so hoc, PLC nhan cac so nay qua D) ---
    def deg_to_units(self, deg):
        return deg / 360.0 * self.units_per_rev

    @property
    def period_units(self):
        return int(round(self.units_per_rev * self.index_deg / 360.0))

    @property
    def offset_units(self):
        return int(round(self.deg_to_units(self.hex_offset_deg % self.index_deg))) % self.period_units

    @property
    def tol_units(self):
        return max(1, int(round(self.deg_to_units(self.align_tol_deg))))

    def rpm_to_units_s(self, rpm):
        """v/ph spindle -> don vi / giay (toc do lenh QD75MH4, 32 bit)."""
        return int(round(abs(rpm) * self.units_per_rev / 60.0))

    def ramp_s(self, rpm):
        """Thoi gian tang toc 0 -> rpm khi JOG (giay). GIA THIET (chua kiem tren thiet bi): thoi gian tang toc la tu 0 den JOG speed limit,
        nen lay co so la gia tri NHO hon (JOG limit / Speed limit) -> uoc luong du an toan (dai)."""
        base = min(self.qd75_jog_limit_units_s, self.qd75_speed_limit_units_s)
        return self.rpm_to_units_s(rpm) / base * self.accel_ms / 1000.0

    def revs_to_units(self, revs):
        return int(round(revs * self.units_per_rev))


@dataclass
class ToolChange:
    rack_center_x_mm: float = None
    rack_center_y_mm: float = None
    rack_rotate_deg: float = None
    hole_offset_mm: list = field(default_factory=lambda: [[0.0, 0.0]] * N_SLOT)
    approach_mm: float = 30.0
    press_mm: float = 10.0
    load_turns: list = field(default_factory=lambda: [6.5] * N_SLOT)      # tong vong SIET khi nap cua G1..G3, buoc 0,1
    tighten_mode: str = 'turns'       # 'turns' = du so vong load_turns; 'torque' = toi khi cham gioi han torque (can PLC D559 >= 2)
    tighten_torque_pct: float = 30.0  # gioi han torque khi siet, % dinh muc HF-KP13 (1..100)
    tighten_early_turns: float = 3.0  # cham som hon load_turns - so nay -> loi
    tighten_over_turns: float = 5.0   # het load_turns + so nay ma chua cham -> loi
    tighten_relax_deg: float = 5.0    # lui sau khi cham de het luc ep luc giac vao ga
    load_direction: str = 'forward'
    lift_mm: float = 50.0
    rpm: float = 60.0
    dwell_after_press_s: float = 0.3
    dwell_after_turn_s: float = 0.2
    align_before_descent: bool = True
    chuck_len_mm: float = 30.0
    clearance_min_mm: float = 2.0
    mouth_z_mm: float = None          # do cao mieng lo THAT so voi mat ban (mm); None = lay tu mo hinh tool_rack (120,5)

    def thread(self, k):
        """Lo k (0..2) -> (revs, extra_deg, release_revs): siet = revs vong NGUYEN (TURNS) + extra_deg (ALIGN thuan); nha = vong NGUYEN
        nguoc, lam tron LEN cua siet + 0,5 (PLC khong xoay nguoc phan le; nha thieu thi robot nhac khi ren con dinh). NOI TINH DUY NHAT."""
        t10 = round(self.load_turns[k] * 10)
        return t10 // 10, (t10 % 10) * 36.0, -(-(t10 + 5) // 10)

    TIGHTEN_HOLD = 2                  # x 0,1 s: cham lien tuc bao lau moi dung (khong phai truong dataclass)

    @property
    def by_torque(self):
        return self.tighten_mode == 'torque'

    def tighten_window(self, k):
        """(som nhat, toi da) vong khi siet theo torque. So vong nha tinh lai theo so vong siet THAT neu nhieu hon (Spindle.release_revs)."""
        return max(0.5, self.load_turns[k] - self.tighten_early_turns), self.load_turns[k] + self.tighten_over_turns

    @property
    def load_sign(self):
        return 1 if self.load_direction == 'forward' else -1


@dataclass
class Jog:
    steps_mm: list = field(default_factory=lambda: [0.2, 0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 50.0])
    default_step_mm: float = 10.0
    override: float = 0.35
    line: bool = True
    max_total_offset_mm: float = 200.0


@dataclass
class YamlCfg:
    trajectory: dict
    allow_above_ini: bool
    drilling: Drilling
    spindle: Spindle
    tool_change: ToolChange
    jog: Jog
    path: str = ''

    # ---- khoan: rpm va toc do an dao theo duong kinh ----
    def drill_params(self, diameter_mm):
        """-> (rpm, feed_mm_s hoac None). feed None = dung [planning] feed_mm_s."""
        dr, sp = self.drilling, self.spindle
        rpm = dr.default_rpm
        for k, v in dr.rpm_by_diameter_mm.items():
            if abs(float(k) - float(diameter_mm)) < 1e-6:
                rpm = float(v)
        rpm = min(rpm, sp.max_rpm)
        feed = min(dr.feed_per_rev_mm * rpm / 60.0, dr.feed_max_mm_s) if dr.feed_per_rev_mm > 0 else None
        return rpm, feed


# ----------------------------------------------------------------------- nap ----
_TRAJ_PLAN = ('profile', 'ptp_tool_v_mm_s', 'h_safe_mm', 'h_app_mm', 'peck_mm', 'feed_mm_s', 'feed_a_mm_s2', 'feed_j_mm_s3',
              'settle_s', 'straight_tol_mm')
_TRAJ_LIM = ('v_max_deg_s', 'a_max_deg_s2', 'j_max_deg_s3', 'tool_v_mm_s', 'tool_a_mm_s2', 'tool_j_mm_s3')


def parse(doc, path=''):
    if not isinstance(doc, dict):
        _fail('(goc)', 'file rong hoac khong phai dang khoa: gia tri')
    _only(doc, ('version', 'trajectory', 'drilling', 'spindle', 'tool_change', 'jog'), '(goc)')
    if doc.get('version') != 1:
        _fail('version', f'phai bang 1, dang la {doc.get("version")!r}')

    t = doc.get('trajectory') or {}
    _only(t, _TRAJ_PLAN + _TRAJ_LIM + ('allow_above_ini',), 'trajectory')
    traj = {}
    for k in _TRAJ_PLAN:
        if t.get(k) is None:
            continue
        if k == 'profile':
            if not isinstance(t[k], str):
                _fail('trajectory.profile', 'phai la chuoi')
            traj[k] = t[k].strip()
        else:
            traj[k] = _num(t, k, 'trajectory', 0.0001, 100000)
    for k in ('v_max_deg_s', 'a_max_deg_s2', 'j_max_deg_s3'):
        v = _list(t, k, 'trajectory', n=4, lo=0.001, hi=100000)
        if v is not None:
            traj[k] = v
    for k in ('tool_v_mm_s', 'tool_a_mm_s2', 'tool_j_mm_s3'):
        if t.get(k) is not None:
            traj[k] = _num(t, k, 'trajectory', 0.001, 1e6)
    above = _bool(t, 'allow_above_ini', 'trajectory') if 'allow_above_ini' in t else False

    d = doc.get('drilling') or {}
    _only(d, ('default_rpm', 'rpm_by_diameter_mm', 'feed_per_rev_mm', 'feed_max_mm_s', 'spin_up_s', 'dwell_bottom_s'), 'drilling')
    rb = d.get('rpm_by_diameter_mm') or {}
    if not isinstance(rb, dict):
        _fail('drilling.rpm_by_diameter_mm', 'phai la bang duong kinh: v/ph')
    rpm_tab = {}
    for k, v in rb.items():
        if isinstance(k, bool) or not isinstance(k, (int, float)) or isinstance(v, bool) or not isinstance(v, (int, float)):
            _fail('drilling.rpm_by_diameter_mm', f'muc {k!r}: {v!r} phai la so: so')
        if not 0.1 <= k <= 50 or not 1 <= v <= 20000:
            _fail('drilling.rpm_by_diameter_mm', f'muc {k!r}: {v!r} ngoai khoang (duong kinh 0,1..50 mm, 1..20000 v/ph)')
        rpm_tab[float(k)] = float(v)
    drill = Drilling(_num(d, 'default_rpm', 'drilling', 1, 20000), rpm_tab, _num(d, 'feed_per_rev_mm', 'drilling', 0, 5),
                     _num(d, 'feed_max_mm_s', 'drilling', 0.01, 50), _num(d, 'spin_up_s', 'drilling', 0, 30),
                     _num(d, 'dwell_bottom_s', 'drilling', 0, 30))

    s = doc.get('spindle') or {}
    _only(s, ('units_per_rev', 'gear_ratio', 'max_rpm', 'accel_ms', 'decel_ms', 'index_deg', 'hex_offset_deg', 'align_tol_deg',
              'align_rpm', 'forward_is_positive', 'qd75_speed_limit_units_s', 'qd75_jog_limit_units_s'), 'spindle')
    sp = Spindle(_num(s, 'units_per_rev', 'spindle', 1024, 16383, integer=True), _num(s, 'gear_ratio', 'spindle', 0.01, 100),
                 _num(s, 'max_rpm', 'spindle', 1, 20000), _num(s, 'accel_ms', 'spindle', 10, 10000),
                 _num(s, 'decel_ms', 'spindle', 10, 10000), _num(s, 'index_deg', 'spindle', 1, 360),
                 _num(s, 'hex_offset_deg', 'spindle', 0, 360), _num(s, 'align_tol_deg', 'spindle', 0.05, 30),
                 _num(s, 'align_rpm', 'spindle', 1, 200), _bool(s, 'forward_is_positive', 'spindle'),
                 _num(s, 'qd75_speed_limit_units_s', 'spindle', 1000, 2147483647), _num(s, 'qd75_jog_limit_units_s', 'spindle', 1000, 2147483647))
    lim = min(sp.qd75_speed_limit_units_s, sp.qd75_jog_limit_units_s)
    if sp.rpm_to_units_s(sp.max_rpm) > lim:
        _fail('spindle.max_rpm', f'{sp.max_rpm:g} v/ph = {sp.rpm_to_units_s(sp.max_rpm)} don vi/s vuot Speed limit / JOG limit cua QD75MH4 ({lim:g}): QD75MH4 se bao loi. Giam max_rpm hoac tang Pr.8 / JOG limit trong GX Works2 roi sua 2 khoa qd75_*')
    for r in [drill.default_rpm, *drill.rpm_by_diameter_mm.values()]:
        if sp.ramp_s(r) > drill.spin_up_s:
            _fail('drilling.spin_up_s', f'{drill.spin_up_s:g} s < thoi gian tang toc toi {r:g} v/ph ({sp.ramp_s(r):.2f} s = accel_ms {sp.accel_ms:g} ms): PC se ha dao khi spindle chua du toc do')

    if sp.index_deg not in INDEX_OK:
        _fail('spindle.index_deg', f'{sp.index_deg:g} khong ho tro; chon mot trong {INDEX_OK} (PLC rut gon mod bang vong lap <= 8 buoc)')
    if any(sp.units_per_rev * k % 360 for k in INDEX_OK):
        _fail('spindle.units_per_rev', f'{sp.units_per_rev} phai chia nguyen cho chu ky 360 / 180 / 90 / 45 do (PLC rut gon goc mod units_per_rev bang phep 16 bit, <= 16383; docs/27 muc 1A.4)')
    if sp.align_tol_deg >= sp.index_deg / 4:
        _fail('spindle.align_tol_deg', 'qua lon so voi chu ky can (phai < 1/4 chu ky)')
    if sp.period_units * 8 < sp.units_per_rev:
        _fail('spindle.index_deg', 'chu ky nho hon 1/8 vong: PLC khong rut gon du')
    if sp.hex_offset_deg >= sp.index_deg:
        _fail('spindle.hex_offset_deg', f'phai nho hon index_deg ({sp.index_deg:g}); lay hex_offset mod index')

    c = doc.get('tool_change') or {}
    keys = ('rack_center_x_mm', 'rack_center_y_mm', 'rack_rotate_deg', 'hole_offset_mm', 'approach_mm', 'press_mm', 'load_turns',
            'tighten_mode', 'tighten_torque_pct', 'tighten_early_turns', 'tighten_over_turns', 'tighten_relax_deg',
            'load_direction', 'lift_mm', 'rpm', 'dwell_after_press_s', 'dwell_after_turn_s', 'align_before_descent',
            'chuck_len_mm', 'clearance_min_mm', 'mouth_z_mm')
    _only(c, keys, 'tool_change')
    ho = c.get('hole_offset_mm')
    if not isinstance(ho, list) or len(ho) != N_SLOT or any(not isinstance(p, (list, tuple)) or len(p) != 2 for p in ho):
        _fail('tool_change.hole_offset_mm', f'phai la {N_SLOT} cap [dx, dy] (G1..G{N_SLOT})')
    for p in ho:
        for x in p:
            if isinstance(x, bool) or not isinstance(x, (int, float)) or abs(x) > 50:
                _fail('tool_change.hole_offset_mm', f'{p!r}: moi so phai trong [-50, 50] mm')
    if c.get('load_direction') not in ('forward', 'reverse'):
        _fail('tool_change.load_direction', f'phai la forward hoac reverse, dang la {c.get("load_direction")!r}')
    if c.get('tighten_mode') not in ('turns', 'torque'):
        _fail('tool_change.tighten_mode', f'phai la turns hoac torque, dang la {c.get("tighten_mode")!r}')
    lt = c.get('load_turns')
    if not isinstance(lt, list) or len(lt) != N_SLOT or any(isinstance(t, bool) or not isinstance(t, (int, float)) for t in lt):
        _fail('tool_change.load_turns', f'phai la {N_SLOT} so vong siet (G1..G{N_SLOT})')
    for t in lt:
        if not 1 <= t <= 11 or abs(t * 10 - round(t * 10)) > 1e-6:
            _fail('tool_change.load_turns', f'{t!r}: phai trong 1..11 vong, buoc 0,1')
    tc = ToolChange(
        _num(c, 'rack_center_x_mm', 'tool_change', -2000, 2000, True), _num(c, 'rack_center_y_mm', 'tool_change', -2000, 2000, True),
        _num(c, 'rack_rotate_deg', 'tool_change', -360, 360, True), [[float(x) for x in p] for p in ho],
        _num(c, 'approach_mm', 'tool_change', 5, 150), _num(c, 'press_mm', 'tool_change', 0, 40),
        [float(t) for t in lt], c['tighten_mode'], _num(c, 'tighten_torque_pct', 'tool_change', 1, 100, integer=True),
        _num(c, 'tighten_early_turns', 'tool_change', 0.5, 5), _num(c, 'tighten_over_turns', 'tool_change', 0.5, 5),
        _num(c, 'tighten_relax_deg', 'tool_change', 0, 30), c['load_direction'],
        _num(c, 'lift_mm', 'tool_change', 5, 200), _num(c, 'rpm', 'tool_change', 1, 300),
        _num(c, 'dwell_after_press_s', 'tool_change', 0, 30), _num(c, 'dwell_after_turn_s', 'tool_change', 0, 30),
        _bool(c, 'align_before_descent', 'tool_change'), _num(c, 'chuck_len_mm', 'tool_change', 0, 100),
        _num(c, 'clearance_min_mm', 'tool_change', -50, 50), _num(c, 'mouth_z_mm', 'tool_change', 50, 300, True))
    if tc.by_torque:
        if tc.load_direction != 'forward' or not sp.forward_is_positive or sp.index_deg != 360:
            _fail('tool_change.tighten_mode', 'torque chi dung duoc voi load_direction forward, forward_is_positive true, index_deg 360')
        if tc.rpm > 60:
            _fail('tool_change.tighten_mode', f'torque can rpm <= 60 (dang {tc.rpm:g}): nhanh hon thi do lech khi quay bi hieu nham la ket')
        far = max(tc.tighten_window(k)[1] for k in range(N_SLOT)) + 1.5
        if far * 60.0 / tc.rpm > 55.0:
            _fail('tool_change.tighten_over_turns', f'siet / nha toi {far:g} vong @ {tc.rpm:g} v/ph lau hon 55 s (PLC gioi han 60 s): giam so vong hoac tang rpm')
    for k in range(N_SLOT):
        _, extra, rel = tc.thread(k)
        if extra and sp.index_deg != 360:
            _fail('tool_change.load_turns', f'G{k + 1} co phan le vong: chi dung duoc khi spindle.index_deg = 360 (dang {sp.index_deg:g})')
        if rel * 60.0 / tc.rpm > 50.0:
            _fail('tool_change.load_turns', f'G{k + 1}: nha {rel} vong @ {tc.rpm:g} v/ph lau hon 50 s (PLC gioi han 60 s)')
    if tc.lift_mm <= 0 or tc.approach_mm <= 0:
        _fail('tool_change', 'approach_mm va lift_mm phai > 0')
    if tc.rpm > sp.max_rpm:
        _fail('tool_change.rpm', f'{tc.rpm:g} > spindle.max_rpm {sp.max_rpm:g}')
    if sp.align_rpm > sp.max_rpm:
        _fail('spindle.align_rpm', f'{sp.align_rpm:g} > spindle.max_rpm {sp.max_rpm:g}')

    j = doc.get('jog') or {}
    _only(j, ('steps_mm', 'default_step_mm', 'override', 'line', 'max_total_offset_mm'), 'jog')
    steps = _list(j, 'steps_mm', 'jog', lo=0.1, hi=200, allow_none=False)
    if not steps:
        _fail('jog.steps_mm', 'danh sach rong')
    jg = Jog(sorted(steps), _num(j, 'default_step_mm', 'jog', 0.1, 200), _num(j, 'override', 'jog', 0.01, 1.0), _bool(j, 'line', 'jog'),
             _num(j, 'max_total_offset_mm', 'jog', 1, 2000))
    if not jg.line:
        _fail('jog.line', 'chua ho tro jog PTP: dat true (jog luon di thang Descartes)')
    if jg.default_step_mm not in jg.steps_mm:
        _fail('jog.default_step_mm', f'{jg.default_step_mm:g} phai nam trong steps_mm {jg.steps_mm}')
    return YamlCfg(traj, above, drill, sp, tc, jg, str(path))


_CACHE = {}


def load(path=None):
    p = Path(path or YAML_FILE)
    key = (str(p), p.stat().st_mtime_ns if p.exists() else None)
    if key not in _CACHE:
        if not p.exists():
            _fail(str(p), 'khong tim thay file')
        with open(p, encoding='utf-8') as f:
            _CACHE.clear()
            _CACHE[key] = parse(yaml.safe_load(f), p)
    return _CACHE[key]


def reload(path=None):
    _CACHE.clear()
    return load(path)


# ------------------------------------------------------------ ghi de quy dao ----
def overlay_plan(plan, path=None):
    """PlanCfg (planner.py) sau khi ap cac khoa trajectory.* khac null cua config.yaml. Khong co file -> giu nguyen."""
    try:
        y = load(path)
    except ConfigError:
        if not Path(path or YAML_FILE).exists():
            return plan
        raise
    m = {'profile': 'profile', 'ptp_tool_v_mm_s': 'ptp_tool_v', 'h_safe_mm': 'h_safe', 'h_app_mm': 'h_app', 'peck_mm': 'peck',
         'feed_mm_s': 'feed', 'feed_a_mm_s2': 'feed_a', 'feed_j_mm_s3': 'feed_j', 'settle_s': 'settle', 'straight_tol_mm': 'straight_tol'}
    return replace(plan, **{m[k]: v for k, v in y.trajectory.items() if k in m})


def overlay_limits(lim, path=None):
    """Limits (trajectory.py): ap trajectory.v_max_deg_s... Mac dinh chi GIAM so voi config.ini (min); allow_above_ini: cho tang."""
    try:
        y = load(path)
    except ConfigError:
        if not Path(path or YAML_FILE).exists():
            return lim
        raise
    pick = (lambda new, old: new) if y.allow_above_ini else np.minimum
    out = {}
    for key, attr in (('v_max_deg_s', 'v'), ('a_max_deg_s2', 'a'), ('j_max_deg_s3', 'j')):
        if key in y.trajectory:
            out[attr] = pick(np.radians(np.asarray(y.trajectory[key], float)), getattr(lim, attr))
    for key, attr in (('tool_v_mm_s', 'tool_v'), ('tool_a_mm_s2', 'tool_a'), ('tool_j_mm_s3', 'tool_j')):
        if key in y.trajectory:
            out[attr] = pick(y.trajectory[key], getattr(lim, attr))
    return replace(lim, **out) if out else lim
