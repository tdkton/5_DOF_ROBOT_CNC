"""Doc cam2_config.yaml (camera 2, chinh tay) va drill_materials.yaml (mui + vat lieu). Thieu file -> gia tri mac dinh."""
from dataclasses import dataclass, field
from pathlib import Path

import yaml

PC = Path(__file__).resolve().parents[2]
CAM2_YAML = PC / 'cam2_config.yaml'
DRILL_YAML = PC / 'drill_materials.yaml'
CALIB_DIR = PC / 'calibration' / 'cam2'
CALIB_JSON = CALIB_DIR / 'cam2_calib.json'
PLATE_Z_CAD = 103.0          # mat ga phoi Ga_phoi1 (work_area.FIX_PLATE_TOP)


@dataclass
class Trim:
    offset_x_mm: float = 0.0
    offset_y_mm: float = 0.0
    rot_z_deg: float = 0.0
    pivot_x_mm: float = 0.0
    pivot_y_mm: float = 390.0


@dataclass
class Cam2Cfg:
    index: object = None
    width: int = 1920
    height: int = 1080
    exposure: object = None
    focus: object = None
    wb_temp: object = None                       # can bang trang (K); None = de camera tu chinh
    live_fourcc: str = 'MJPG'
    average_frames: int = 5
    drop_frames: int = 10
    dictionary: str = 'DICT_4X4_50'
    touch_ids: list = field(default_factory=lambda: list(range(12)))
    fixed_ids: list = field(default_factory=lambda: [40, 41, 42, 43])
    marker_mm: float = 30.0
    charuco: dict = field(default_factory=lambda: dict(squares_x=9, squares_y=6, square_mm=25.0, marker_mm=18.0))
    holdout: int = 3
    ransac_px: float = 3.0
    affine_min_points: int = 8
    max_error_mm: float = 1.5
    drift_max_mm: float = 0.5
    plate_z_mm: object = None
    paper_mm: float = 0.1
    trim: Trim = field(default_factory=Trim)


def _read(path):
    try:
        with open(path, encoding='utf-8') as f:
            return yaml.safe_load(f) or {}
    except FileNotFoundError:
        return {}


def load_cam2(path=CAM2_YAML):
    y, c = _read(path), Cam2Cfg()
    cam, mk, cal = y.get('camera', {}) or {}, y.get('markers', {}) or {}, y.get('calibration', {}) or {}
    c.index = cam.get('index', c.index)
    c.width = int(cam.get('width_px', c.width))
    c.height = int(cam.get('height_px', c.height))
    c.exposure = cam.get('exposure', c.exposure)
    c.focus = cam.get('focus', c.focus)
    c.wb_temp = cam.get('wb_temp', c.wb_temp)
    c.live_fourcc = cam.get('live_fourcc', c.live_fourcc) or ''
    c.average_frames = int(cam.get('average_frames', c.average_frames))
    c.drop_frames = int(cam.get('drop_frames', c.drop_frames))
    c.dictionary = mk.get('dictionary', c.dictionary)
    c.touch_ids = list(mk.get('touch_ids', c.touch_ids))
    c.fixed_ids = list(mk.get('fixed_ids', c.fixed_ids))
    c.marker_mm = float(mk.get('marker_mm', c.marker_mm))
    c.charuco = dict(c.charuco, **(mk.get('charuco') or {}))
    for k in ('holdout', 'affine_min_points'):
        setattr(c, k, int(cal.get(k, getattr(c, k))))
    for k in ('ransac_px', 'max_error_mm', 'drift_max_mm'):
        setattr(c, k, float(cal.get(k, getattr(c, k))))
    c.plate_z_mm = y.get('plate_z_mm', c.plate_z_mm)
    c.paper_mm = float(y.get('paper_mm', c.paper_mm))
    t = y.get('trim', {}) or {}
    c.trim = Trim(**{k: float(t.get(k, getattr(Trim(), k))) for k in Trim.__dataclass_fields__})
    return c


def save_trim(trim, path=CAM2_YAML):
    """Ghi lai 5 so trong muc trim: (giu nguyen moi dong khac, ke ca chu thich)."""
    lines = Path(path).read_text(encoding='utf-8').split('\n')
    vals = {k: getattr(trim, k) for k in Trim.__dataclass_fields__}
    inside = False
    for i, ln in enumerate(lines):
        if ln.startswith('trim:'):
            inside = True
            continue
        if inside and ln and not ln.startswith(' '):
            inside = False
        if inside:
            key = ln.strip().split(':')[0]
            if key in vals:
                rest = ln.split('#', 1)
                cmt = ('  #' + rest[1]) if len(rest) > 1 else ''
                pre = ln[:len(ln) - len(ln.lstrip())]
                body = f'{pre}{key}: {vals[key]:g}'
                lines[i] = (body.ljust(len(rest[0].rstrip())) + cmt) if cmt else body
    Path(path).write_text('\n'.join(lines), encoding='utf-8', newline='\n')


# ------------------------------------------------------------------ mui + vat lieu ----
@dataclass
class Bit:
    slot: int
    diameter_mm: float
    icon: str
    protrusion_mm: float
    length_mm: float = 0.0         # chieu dai tong (tra cuu; 0 = khong khai bao)


@dataclass
class Material:
    key: str
    name: str
    feed_mm_min: float
    rpm: dict                      # {duong kinh: v/ph}
    thickness: float = 15.0        # do day phoi (mm): thickness_mm rieng, khong co thi stock_thickness_mm


@dataclass
class DrillTable:
    max_rpm: float
    depth_min: float
    depth_max: float
    thickness: float
    min_floor: float
    bits: list
    materials: dict

    def thick(self, mat):
        """Do day phoi (mm) cua vat lieu; khong ro -> mac dinh."""
        m = self.materials.get(mat)
        return m.thickness if m else self.thickness

    def bit(self, slot):
        for b in self.bits:
            if b.slot == int(slot):
                return b
        raise KeyError(f'khong co mui G{slot} trong drill_materials.yaml')

    def bit_by_icon(self, icon):
        for b in self.bits:
            if b.icon == icon:
                return b
        raise KeyError(f'khong co icon {icon}')


def load_drill(path=DRILL_YAML):
    y = _read(path)
    d0, d1 = (y.get('depth_mm') or [5.0, 12.0])[:2]
    bits = [Bit(int(b['slot']), float(b['diameter_mm']), str(b['icon']), float(b['protrusion_mm']), float(b.get('length_mm') or 0.0)) for b in y.get('bits', [])]
    bits.sort(key=lambda b: b.slot)
    mats, th = {}, float(y.get('stock_thickness_mm', 15.0))
    for k, m in (y.get('materials') or {}).items():
        mats[k] = Material(k, str(m.get('name', k)), float(m['feed_mm_min']), {float(a): float(b) for a, b in m['rpm'].items()},
                           float(m.get('thickness_mm') or th))
    return DrillTable(float(y.get('max_drill_rpm', 1400)), float(d0), float(d1), th,
                      float(y.get('min_floor_mm', 2.0)), bits, mats)


def save_camera_keys(vals, path=CAM2_YAML):
    """Ghi cac khoa trong muc camera: cua cam2_config.yaml ({'index': 0, 'focus': 30, ...}; None -> null).
    Giu nguyen moi dong khac va cot comment. Khoa chua co thi them vao cuoi muc camera."""
    lines = Path(path).read_text(encoding='utf-8').split('\n')
    todo = dict(vals)

    def fmt(v):
        if v is None:
            return 'null'
        return str(int(v)) if float(v).is_integer() else f'{float(v):g}'

    start, end = None, None
    for i, ln in enumerate(lines):
        if ln.startswith('camera:'):
            start = i
            continue
        if start is not None and ln and not ln.startswith(' '):
            end = i
            break
        if start is not None:
            key = ln.strip().split(':', 1)[0]
            if key in todo:
                rest = ln.split('#', 1)
                body = f'  {key}: {fmt(todo.pop(key))}'
                if len(rest) > 1:                          # giu cot comment
                    col = len(rest[0])
                    body = body.ljust(col) if len(body) < col else body + ' '
                    lines[i] = body + '#' + rest[1]
                else:
                    lines[i] = body
    if start is None:
        raise RuntimeError(f'{path}: khong co muc camera:')
    if todo:
        end = end if end is not None else len(lines)
        while end > start + 1 and not lines[end - 1].strip():
            end -= 1
        lines[end:end] = [f'  {k}: {fmt(v)}' for k, v in todo.items()]
    Path(path).write_text('\n'.join(lines), encoding='utf-8', newline='\n')


def save_camera_index(index, path=CAM2_YAML):
    """Ghi camera.index trong cam2_config.yaml (giu nguyen moi dong khac)."""
    save_camera_keys({'index': index}, path)
