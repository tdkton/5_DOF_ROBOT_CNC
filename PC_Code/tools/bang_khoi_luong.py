"""Bang khoi luong uoc luong tung chi tiet robot -> docs/hardware/robot_part/khoi_luong.json (+ in bang Markdown).

Chay (tu thu muc PC_Code):
    .venv\\Scripts\\python.exe tools\\bang_khoi_luong.py

Cach uoc luong:
  - Motor / bo giam toc co ma: khoi luong theo catalog (CATALOG).
  - Part gia cong CNC: nhom, the tich CAD x 2.70 g/cm3.
  - Part in 3D (LINK4, partlink4, than LINK3): nhua PLA/PETG 1.24 g/cm3 x he so dien day FILL (vo + infill).
  - Chi tiet khong co ma (hop so vuong goc J4, cum o quay J1): the tich CAD x mat do hieu dung cua bo giam toc
    (lay tu SHF-20: 1.0 kg catalog / the tich CAD) -> chi la uoc luong, can can.
  - Moi part 1 khoi trong CAD (BASE, LINK2, LINK3) duoc tach thanh cac vat the lien (solid) roi nhan dang theo
    the tich / kich thuoc (QUY_TAC ben duoi).
"""
import json
import sys
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import ConvexHull

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'tools'))
from ve_hinh_part import load_sub_parts  # noqa: E402
from robot import config  # noqa: E402

OUT = ROOT.parent / 'docs' / 'hardware' / 'robot_part' / 'khoi_luong.json'
RHO = {'nhom': 2.70, 'nhua in 3D': 1.24, 'thep': 7.85, 'cao su': 1.2}    # g/cm3
FILL = 0.6                     # he so dien day nhua in 3D (3-4 vach + infill ~30 %); khoang 0.4 .. 1.0
CATALOG = {'HG-KR43': 1.30, 'SHF-20-2UH': 1.00, 'HF-KP13': 0.66}         # kg
V_SHF20 = 219.4                # cm3, the tich CAD cua SHF-20 -> mat do hieu dung bo giam toc
RHO_GEAR = CATALOG['SHF-20-2UH'] * 1000 / V_SHF20                       # ~4.6 g/cm3
VAT_LIEU_PART = {'BASE': 'nhom', 'LINK1': 'nhom', 'LINK2': 'nhom',
                 'LINK3': 'nhua in 3D', 'LINK4': 'nhua in 3D', 'partlink4': 'nhua in 3D'}
KHAU = {'BASE': 0, 'LINK1': 1, 'LINK2': 2, 'LINK3': 3, 'LINK4': 4, 'partlink4': 4, 'HTNC 800W-1500W': 4}


def hull_volume(m):
    try:
        return ConvexHull(m.vertices).volume
    except Exception:
        return 0.0


def volume_cm3(m):
    h = hull_volume(m)
    return (m.volume if 0 < m.volume <= h * 1.01 else h) / 1000


def solids(m):
    """Tach mesh thanh cac vat the lien -> [(the tich cm3, kich thuoc bao giam dan)]."""
    m = m.copy()
    m.merge_vertices()
    comps = trimesh.graph.connected_components(m.face_adjacency, nodes=np.arange(len(m.faces)), engine='scipy')
    return [(volume_cm3(p), np.sort(p.extents)[::-1]) for p in m.submesh(comps, append=False, repair=False)]


def near(a, b, tol):
    return abs(a - b) <= tol


def classify(part, v, ext):
    """-> (ten chi tiet, loai) ; loai = ma catalog | 'giam toc khong ma' | vat lieu."""
    if near(v, 325.9, 3):
        return 'servo HG-KR43', 'HG-KR43'
    if near(v, V_SHF20, 3) and near(ext[0], 95, 2):
        return 'giảm tốc Harmonic SHF-20-2UH', 'SHF-20-2UH'
    if part == 'BASE':
        if near(ext[0], 115, 2) and near(ext[2], 56, 2):
            return 'cụm ổ quay / giảm tốc J1 (Ø115, không có mã)', 'giam toc khong ma'
        if near(ext[0], 150, 1) and near(ext[1], 30, 1):
            return 'chân nhôm định hình 30×30×150', 'nhom'
        if near(ext[0], 200, 2) and ext[2] < 12:
            return 'tấm đế 200×115×10', 'nhom'
        if ext[0] >= 80 and ext[2] <= 32:
            return 'vành / bích ổ J1', 'nhom'
        if v < 5:
            return 'bulông, chốt (thép)', 'thep'
        return 'chi tiết nhôm khác', 'nhom'
    if part == 'LINK2':
        if near(ext[0], 236, 3) and v < 25:
            return 'dây đai J3', 'cao su'
        if near(ext[0], 382, 3):
            return 'tấm tay trên', 'nhom'
        if near(ext[0], 35, 2) and v < 12:
            return 'puly đai', 'nhom'
        if v < 1:
            return 'bulông, chốt (thép)', 'thep'
        return 'chi tiết nhôm khác (bích / trục)', 'nhom'
    if part == 'LINK3':
        if near(ext[0], 178, 3) and near(ext[1], 134, 3):
            return 'thân cẳng tay (in 3D)', 'nhua in 3D'
        return 'hộp số vuông góc J4 (không có mã)', 'giam toc khong ma'
    return None


def mass_kg(kind, v):
    if kind in CATALOG:
        return None                                   # tinh theo so luong x catalog
    if kind == 'giam toc khong ma':
        return v * RHO_GEAR / 1000
    if kind == 'nhua in 3D':
        return v * RHO[kind] * FILL / 1000
    return v * RHO[kind] / 1000


def main():
    cfg = config.load()
    subs = load_sub_parts(cfg.step_file)
    rows = []                                          # (khau, part, chi tiet, vat lieu, so luong, the tich, kg)

    def add(part, name, kind, n, v, kg):
        rows.append(dict(khau=KHAU[part], part=part, chi_tiet=name, loai=kind, so_luong=n,
                         the_tich_cm3=round(v, 1), kg=round(kg, 3)))

    for (top, sub), m in subs.items():
        if top == 'bottom':
            continue
        if top == 'HTNC 800W-1500W':
            add(top, 'spindle BS52 400 W – 48 VDC (thay part HTNC phi 65 trong CAD)', 'spindle', 1, volume_cm3(m), 1.5)
            continue
        if top == 'LINK1':
            v = volume_cm3(m)
            if sub == 'hg-kr43_ joint1':
                add(top, 'servo HG-KR43 (motor J2)', 'HG-KR43', 1, v, CATALOG['HG-KR43'])
            elif sub == 'shf-20-xxx-2uh':
                add(top, 'giảm tốc Harmonic SHF-20-2UH (J2)', 'SHF-20-2UH', 1, v, CATALOG['SHF-20-2UH'])
            else:
                add(top, sub, 'nhom', 1, v, v * RHO['nhom'] / 1000)
            continue
        if top in ('LINK4', 'partlink4'):
            v = volume_cm3(m)
            add(top, {'LINK4': 'đĩa nối cổ tay', 'partlink4': 'giá kẹp spindle'}[top], 'nhua in 3D', 1, v,
                v * RHO['nhua in 3D'] * FILL / 1000)
            continue
        groups = {}
        for v, ext in solids(m):                        # BASE, LINK2, LINK3: tach vat the lien
            if v < 1e-3:
                continue
            name, kind = classify(top, v, ext)
            g = groups.setdefault((name, kind), [0, 0.0])
            g[0] += 1
            g[1] += v
        for (name, kind), (n, v) in groups.items():
            if kind in CATALOG:
                kg = n * CATALOG[kind]
                if top == 'BASE':
                    name += ' (motor J1)'
                elif top == 'LINK2':
                    name += ' (motor J3)' if kind == 'HG-KR43' else ' (J3, ở khuỷu)'
            else:
                kg = mass_kg(kind, v)
            add(top, name, kind, n, v, kg)
    add('LINK3', 'servo HF-KP13 100 W (motor J4) – KHÔNG có trong CAD, đặt ở đầu vào hộp số vuông góc', 'HF-KP13',
        1, 0.0, CATALOG['HF-KP13'])

    rows.sort(key=lambda r: (r['khau'], r['part'], -r['kg']))
    tong = {}
    for r in rows:
        tong[r['khau']] = tong.get(r['khau'], 0) + r['kg']
    res = dict(gia_thiet=dict(khoi_luong_rieng_g_cm3=RHO, he_so_dien_day_in_3D=FILL, catalog_kg=CATALOG,
                              mat_do_hieu_dung_giam_toc_khong_ma=round(RHO_GEAR, 2)),
               chi_tiet=rows, tong_theo_khau_kg={k: round(v, 3) for k, v in tong.items()},
               tong_phan_quay_kg=round(sum(v for k, v in tong.items() if k >= 1), 3),
               tong_robot_kg=round(sum(tong.values()), 3))
    OUT.write_text(json.dumps(res, indent=2, ensure_ascii=False), encoding='utf-8')
    vl = {'nhom': 'nhôm (CNC)', 'nhua in 3D': f'nhựa in 3D ({int(FILL * 100)} %)', 'thep': 'thép',
          'cao su': 'cao su', 'giam toc khong ma': 'giảm tốc (ước lượng)', 'spindle': 'spindle'}
    print('| Khâu | Part | Chi tiết | Vật liệu / mã | SL | Thể tích CAD | Khối lượng |')
    print('|---|---|---|---|---|---|---|')
    for r in rows:
        kind = vl.get(r['loai'], f"catalog {r['loai']}")
        vol = f"{r['the_tich_cm3']:.0f} cm³" if r['the_tich_cm3'] else '—'
        print(f"| {r['khau']} | {r['part']} | {r['chi_tiet']} | {kind} | {r['so_luong']} | {vol} | {r['kg']:.2f} kg |")
    print(res['tong_theo_khau_kg'], res['tong_phan_quay_kg'], res['tong_robot_kg'])


if __name__ == '__main__':
    main()
