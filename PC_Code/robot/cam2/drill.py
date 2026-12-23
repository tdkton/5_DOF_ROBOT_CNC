"""Diem khoan chon tren anh camera 2: mui (icon -> G1..G4), do sau, thong so cat theo vat lieu, file job cho tools/drill_run.py.

Quy uoc z (mm robot, mat ban = 0):
  z_top    = mat phoi = plate_z (mat ga, mac dinh 103) + stock_thickness (15)       -> 118
  z_bottom = day lo (dau mui) = z_top - depth        ; depth 5..12 tinh tu luc DAU MUI CHAM mat phoi
  EEF      = mat dau kep ER11 (config.ini d_tool ket thuc o day) = dau mui + protrusion_mm cua mui
  khe kep  = protrusion - depth = khoang mat kep con cach mat phoi khi khoan het sau (phai >= CLAMP_GAP_MIN)
GIA DINH chua kiem tren may: d_tool = 217,27 dung toi mat kep that; protrusion do tu mat kep (nguoi dung do 2026-12-22).
"""
import json
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

from .config import PLATE_Z_CAD, load_drill

ICONS = ('circle', 'square', 'triangle', 'star')
ICON_VI = dict(circle='tròn', square='vuông', triangle='tam giác', star='sao')
CLAMP_GAP_MIN = 10.0        # mm, mat kep phai con cach mat phoi it nhat chung nay khi khoan het sau


@dataclass
class DrillPoint:
    slot: int                 # 1..4
    x: float                  # mm robot (da trim)
    y: float
    depth: float = 8.0
    u: float = None           # pixel tren anh camera 2 (de ve lai)
    v: float = None


@dataclass
class Job:
    material: str = 'plywood'
    plate_z: float = PLATE_Z_CAD
    thickness: float = 15.0
    points: list = field(default_factory=list)
    held: int = 0             # mui dang gan luc bat dau: 0 = trong, 1..4
    keep_tool: bool = False   # True: khoan xong giu mui tren spindle (khong tra ve ga)
    camera: str = ''          # 'calib' / 'sim': mo hinh camera da dung de tinh x y

    @property
    def z_top(self):
        return self.plate_z + self.thickness

    def save(self, path):
        d = asdict(self)
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        Path(path).write_text(json.dumps(d, indent=1, ensure_ascii=False), encoding='utf-8')
        return Path(path)

    @classmethod
    def load(cls, path):
        d = json.loads(Path(path).read_text(encoding='utf-8'))
        pts = [DrillPoint(**p) for p in d.pop('points', [])]
        return cls(points=pts, **d)


def point_params(p, job, table=None):
    """-> dict thong so 1 diem + 'problems' (list chuoi; rong = hop le)."""
    t = table or load_drill()
    b = t.bit(p.slot)
    out = dict(slot=b.slot, diameter=b.diameter_mm, icon=b.icon, protrusion=b.protrusion_mm, depth=p.depth, problems=[])
    m = t.materials.get(job.material)
    if m is None:
        out['problems'].append(f'vat lieu "{job.material}" khong co trong drill_materials.yaml')
        rpm, F = float('nan'), float('nan')
    else:
        rpm0 = m.rpm.get(b.diameter_mm)
        if rpm0 is None:
            out['problems'].append(f'{m.name}: khong co toc do cho mui {b.diameter_mm:g} mm')
            rpm0 = float('nan')
        rpm, F = min(rpm0, t.max_rpm), m.feed_mm_min
    out.update(rpm=rpm, feed_mm_min=F, feed_mm_s=F / 60.0, feed_per_rev=(F / rpm if rpm else float('nan')))
    z_top = job.z_top
    zb = z_top - p.depth
    out.update(z_top=z_top, z_bottom=zb, eef_top=z_top + b.protrusion_mm, eef_bottom=zb + b.protrusion_mm,
               clamp_gap=b.protrusion_mm - p.depth, floor_gap=zb - job.plate_z)
    if not t.depth_min - 1e-9 <= p.depth <= t.depth_max + 1e-9:
        out['problems'].append(f'do sau {p.depth:g} ngoai {t.depth_min:g}..{t.depth_max:g} mm')
    if p.depth > job.thickness - t.min_floor + 1e-9:
        out['problems'].append(f'day lo cach mat ga {zb - job.plate_z:.1f} mm < {t.min_floor:g} mm (phoi {job.thickness:g} mm)')
    if out['clamp_gap'] < CLAMP_GAP_MIN:
        out['problems'].append(f'mat kep chi con cach mat phoi {out["clamp_gap"]:.1f} mm < {CLAMP_GAP_MIN:g} mm')
    return out


def check_job(job, table=None, region=True):
    """-> (list params moi diem, list van de toan job)."""
    t = table or load_drill()
    probs, rows = [], []
    if not job.points:
        probs.append('chua co diem khoan nao')
    inside = None
    if region and job.points:
        from ..vision_work import in_region
        inside = in_region(np.array([[p.x, p.y] for p in job.points]), margin=5.0)
    for i, p in enumerate(job.points, 1):
        r = point_params(p, job, t)
        if inside is not None and not inside[i - 1]:
            r['problems'].append('ngoai vung khoan (cach bien < 5 mm)')
        rows.append(r)
        probs += [f'diem {i} (G{p.slot}): {s}' for s in r['problems']]
    if job.held not in (0, 1, 2, 3, 4):
        probs.append(f'held = {job.held} (phai 0..4)')
    return rows, probs


def groups(job):
    """Thu tu khoan: theo mui G1 -> G4 (it lan thay mui nhat), giu thu tu chon trong moi nhom; mui dang gan khoan truoc."""
    slots = sorted({p.slot for p in job.points})
    if job.held in slots:
        slots.remove(job.held)
        slots.insert(0, job.held)
    return [(s, [p for p in job.points if p.slot == s]) for s in slots]
