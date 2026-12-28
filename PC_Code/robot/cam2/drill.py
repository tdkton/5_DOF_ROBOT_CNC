"""Diem khoan chon tren anh camera 2: mui (icon -> G1..G3), do sau, thong so cat theo vat lieu, file job cho tools/drill_run.py.

Quy uoc z (mm robot, mat ban = 0):
  z_top    = mat phoi = plate_z (mat ga, mac dinh 103) + do day phoi (theo vat lieu, drill_materials.yaml: van ep / PVC foam 20 -> 123, con lai 15 -> 118)
  z_bottom = day lo (dau mui) = z_top - depth        ; depth 5..12 tinh tu luc DAU MUI CHAM mat phoi
  EEF      = mat dau kep ER11 (config.ini d_tool ket thuc o day) = dau mui + protrusion_mm cua mui
  khe kep  = protrusion - depth = khoang mat kep con cach mat phoi khi khoan het sau (phai >= CLAMP_GAP_MIN)
GIA DINH chua kiem tren may: d_tool = 217,27 dung toi mat kep that; protrusion do tu mat kep (nguoi dung do 2026-12-22).
"""
import json
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

from ..config import N_SLOT
from .config import PLATE_Z_CAD, load_drill

ICONS = ('circle', 'square', 'triangle')
ICON_VI = dict(circle='tròn', square='vuông', triangle='tam giác')
CLAMP_GAP_MIN = 10.0        # mm, mat kep phai con cach mat phoi it nhat chung nay khi khoan het sau


@dataclass
class DrillPoint:
    slot: int                 # 1..N_SLOT
    x: float                  # mm robot (da trim)
    y: float
    depth: float = 8.0
    u: float = None           # pixel tren anh camera 2 (de ve lai)
    v: float = None
    material: str = ''        # vat lieu cua phoi chua diem nay; '' = theo Job.material
    thickness: float = None   # do day phoi chua diem nay (mm); None = theo Job.thickness


@dataclass
class Job:
    material: str = 'plywood'
    plate_z: float = PLATE_Z_CAD
    thickness: float = 15.0   # do day phoi cua Job.material
    points: list = field(default_factory=list)
    held: int = 0             # mui dang gan luc bat dau: 0 = trong, 1..N_SLOT
    keep_tool: bool = False   # True: khoan xong giu mui tren spindle (khong tra ve ga)
    camera: str = ''          # 'calib' / 'sim': mo hinh camera da dung de tinh x y

    @property
    def z_top(self):
        return self.plate_z + self.thickness

    def thick(self, p):
        return self.thickness if p.thickness is None else float(p.thickness)

    def z_at(self, p):
        """z mat phoi tai diem p."""
        return self.plate_z + self.thick(p)

    @property
    def z_max(self):
        """Mat phoi CAO NHAT (kiem va cham, do cao di ngang)."""
        return max([self.z_at(p) for p in self.points] or [self.z_top])

    def thick_text(self):
        return ', '.join(f'{m} {t:g} mm' for m, t in dict.fromkeys((self.mat(p), self.thick(p)) for p in self.points)) or f'{self.thickness:g} mm'

    def thick_notes(self, table):
        """Do day trong job khac drill_materials.yaml (job cu / sua tay): [canh bao]."""
        return [f'{m}: job ghi day {t:g} mm, drill_materials.yaml = {table.thick(m):g} mm'
                for m, t in dict.fromkeys((self.mat(p), self.thick(p)) for p in self.points) if abs(t - table.thick(m)) > 0.01]

    def mat(self, p):
        """Vat lieu that dung cho diem p."""
        return p.material or self.material

    def mats(self):
        """Cac vat lieu trong job, theo thu tu diem."""
        return list(dict.fromkeys(self.mat(p) for p in self.points))

    def save(self, path):
        d = asdict(self)
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        Path(path).write_text(json.dumps(d, indent=1, ensure_ascii=False), encoding='utf-8')
        return Path(path)

    @classmethod
    def load(cls, path):
        d = json.loads(Path(path).read_text(encoding='utf-8'))
        pts = [DrillPoint(**p) for p in d.pop('points', [])]
        bad = sorted({p.slot for p in pts if not 1 <= p.slot <= N_SLOT} | ({d.get('held', 0)} - set(range(N_SLOT + 1))))
        if bad:
            raise ValueError(f'job dung ga {", ".join(f"G{b}" for b in bad)}: chi con G1..G{N_SLOT} (G4 da bo 2026-12-28). Sua hoac tao lai job')
        return cls(points=pts, **d)


def point_params(p, job, table=None):
    """-> dict thong so 1 diem + 'problems' (list chuoi; rong = hop le)."""
    t = table or load_drill()
    b = t.bit(p.slot)
    out = dict(slot=b.slot, diameter=b.diameter_mm, icon=b.icon, protrusion=b.protrusion_mm, depth=p.depth, problems=[])
    mat = out['material'] = job.mat(p)
    m = t.materials.get(mat)
    if m is None:
        out['problems'].append(f'vat lieu "{mat}" khong co trong drill_materials.yaml')
        rpm, F = float('nan'), float('nan')
    else:
        rpm0 = m.rpm.get(b.diameter_mm)
        if rpm0 is None:
            out['problems'].append(f'{m.name}: khong co toc do cho mui {b.diameter_mm:g} mm')
            rpm0 = float('nan')
        rpm, F = min(rpm0, t.max_rpm), m.feed_mm_min
    out.update(rpm=rpm, feed_mm_min=F, feed_mm_s=F / 60.0, feed_per_rev=(F / rpm if rpm else float('nan')))
    z_top, thick = job.z_at(p), job.thick(p)
    zb = z_top - p.depth
    out.update(z_top=z_top, z_bottom=zb, eef_top=z_top + b.protrusion_mm, eef_bottom=zb + b.protrusion_mm,
               clamp_gap=b.protrusion_mm - p.depth, floor_gap=zb - job.plate_z)
    if not t.depth_min - 1e-9 <= p.depth <= t.depth_max + 1e-9:
        out['problems'].append(f'do sau {p.depth:g} ngoai {t.depth_min:g}..{t.depth_max:g} mm')
    if p.depth > thick - t.min_floor + 1e-9:
        out['problems'].append(f'day lo cach mat ga {zb - job.plate_z:.1f} mm < {t.min_floor:g} mm (phoi {thick:g} mm)')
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
    if job.held not in range(N_SLOT + 1):
        probs.append(f'held = {job.held} (phai 0..{N_SLOT})')
    return rows, probs


def groups(job):
    """Thu tu khoan: theo mui G1 -> G3 (it lan thay mui nhat), giu thu tu chon trong moi nhom; mui dang gan khoan truoc."""
    slots = sorted({p.slot for p in job.points})
    if job.held in slots:
        slots.remove(job.held)
        slots.insert(0, job.held)
    return [(s, [p for p in job.points if p.slot == s]) for s in slots]


def by_material(job, pts):
    """Diem cung mui -> [(vat lieu, diem)]: moi vat lieu 1 toc do n + F rieng; giu thu tu chon."""
    return [(m, [p for p in pts if job.mat(p) == m]) for m in dict.fromkeys(job.mat(p) for p in pts)]
