"""Thi nghiem do tin cay co cau thay mui + xac nhan kep (docs/ops/thi_nghiem_kep_mui.md).
KHONG noi PLC, KHONG dieu khien robot: nguoi van hanh nap / nha bang GUI, cong cu nay chi doc file ket qua va hoi ket qua kiem tay.

    python tools\\thi_nghiem_kep.py ghi                  # bat dau / lam tiep (mac dinh 3 luot x G1..G3 = 9 lan nap)
    python tools\\thi_nghiem_kep.py ghi --them-luot 1    # chay them luot THAT (3 chu ky) vao bo dang co
    python tools\\thi_nghiem_kep.py ghi --moi            # cat bo cu sang thu_so_bo_<gio>, bat dau lai
    python tools\\thi_nghiem_kep.py tong_hop             # bang + bieu do

Chi ghi so do that: thieu file vet thi de trong, khong tu dien so."""
import argparse
import csv
import json
import math
import random
import re
import statistics as stt
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from robot import yaml_cfg                                        # noqa: E402

RA = ROOT / 'thi_nghiem' / 'kep_mui'
VET = ROOT / 'logs' / 'siet_ren'
GOC = ROOT / 'calibration' / 'thread_angle.json'
FMT = '%Y-%m-%d %H:%M:%S'
COT = ('stt', 'loai', 'luot', 'mui', 'nhac_luc', 'ghi_luc', 'plc_ket_qua', 'nguon', 'vong_that', 'dinh_torque_pct', 't_siet_s', 'trong_khoang',
       'so_lan_siet', 'kiem_tay', 'do_nho_mm', 'nap', 'nha', 'ghi_chu', 'file_vet')
LOI_NAP = {'1': 'dat', '2': 'cham_som', '3': 'chua_chat', '4': 'dinh_ga', '5': 'roi_mui', '6': 'loi_khac'}
LOI_NHA = {'1': 'dat', '2': 'khong_nha', '3': 'sai_vi_tri', '4': 'loi_khac', '5': 'khong_thu'}
MAU = {1: ('#257de0', 'o'), 2: ('#f47230', 's'), 3: ('#00b894', '^')}


# ------------------------------------------------------------------ thong ke ----
def _cdf(k, n, p):
    return sum(math.comb(n, i) * p ** i * (1 - p) ** (n - i) for i in range(k + 1))


def _bis(f):
    lo, hi = 0.0, 1.0                                             # f giam theo p
    for _ in range(80):
        m = (lo + hi) / 2
        lo, hi = (m, hi) if f(m) > 0 else (lo, m)
    return (lo + hi) / 2


def clopper(k, n, a=0.05):
    """Khoang tin cay hai phia Clopper-Pearson cho ti le k/n."""
    lo = 0.0 if k == 0 else _bis(lambda p: a / 2 - (1 - _cdf(k - 1, n, p)))
    hi = 1.0 if k == n else _bis(lambda p: _cdf(k, n, p) - a / 2)
    return lo, hi


def can_duoi(k, n, a=0.05):
    """Can duoi mot phia."""
    return 0.0 if k == 0 else _bis(lambda p: a - (1 - _cdf(k - 1, n, p)))


# ------------------------------------------------------------------ doc / ghi ----
def dieu_kien_may():
    y = yaml_cfg.load().tool_change
    return dict(tighten_mode=y.tighten_mode, tighten_torque_pct=y.tighten_torque_pct, tighten_relax_deg=y.tighten_relax_deg, rpm=y.rpm,
                load_turns=[float(x) for x in y.load_turns], khoang_vong=[list(y.tighten_window(k)) for k in range(3)])


def mot_luot(i, rnd):
    m = [1, 2, 3]
    rnd.shuffle(m)
    return [dict(loai='thuong', luot=i, mui=k) for k in m]


def luu(ra, dk):
    ra.mkdir(parents=True, exist_ok=True)
    t = ra / 'dieu_kien.tmp'
    t.write_text(json.dumps(dk, indent=1, ensure_ascii=False), encoding='utf-8')
    t.replace(ra / 'dieu_kien.json')


def doc(ra):
    f = ra / 'so_lieu.csv'
    if not f.exists():
        return []
    with open(f, newline='', encoding='utf-8-sig') as h:
        return list(csv.DictReader(h))


def them_dong(ra, r):
    f = ra / 'so_lieu.csv'
    moi = not f.exists()
    with open(f, 'a', newline='', encoding='utf-8-sig' if moi else 'utf-8') as h:
        w = csv.DictWriter(h, COT)
        if moi:
            w.writeheader()
        w.writerow({c: r.get(c, '') for c in COT})


def tim_vet(vet, mui, tu, da_dung):
    """File vet cua mui ghi SAU luc nhac va chua dung, cu -> moi."""
    out = []
    for f in Path(vet).glob(f'G{mui}_*.csv'):
        m = re.fullmatch(r'G\d_(\d{8}_\d{6})', f.stem)
        if m and f.name not in da_dung and time.strptime(m[1], '%Y%m%d_%H%M%S') >= time.strptime(tu, FMT):
            out.append(f)
    return sorted(out)


def doc_vet(f):
    with open(f, newline='', encoding='utf-8') as h:
        r = [{k: float(v) for k, v in x.items()} for x in csv.DictReader(h)]
    if not r:
        raise ValueError('file vet rong')
    return r


def so_may(vet, goc, mui, khoang, tu, da_dung):
    """So lieu tu file. Nhieu lan siet cho 1 chu ky: lay lan DAU (khong giau lan loi)."""
    fs = tim_vet(vet, mui, tu, da_dung)
    if not fs:
        return {}
    v = doc_vet(fs[0])
    o = dict(file_vet=' '.join(f.name for f in fs), so_lan_siet=len(fs), nguon='vet', vong_that=round(v[-1]['vong_that'], 3),
             dinh_torque_pct=round(max(x['torque_pct'] for x in v), 1), t_siet_s=round(v[-1]['t_s'], 1))
    if len(fs) == 1:                                              # so chot cua PLC (sau khi lui), dung hon vet lay mau
        try:
            g = json.loads(Path(goc).read_text(encoding='utf-8')).get(f'G{mui}') or {}
        except (OSError, ValueError):
            g = {}
        if g.get('time', '') >= tu and g.get('state') in ('ok', 'loi'):
            o['plc_ket_qua'] = 'dat' if g['state'] == 'ok' else 'loi'
            o['vong_that'] = g.get('turns', o['vong_that'])
            if 'peak_pct' in g:
                o.update(dinh_torque_pct=g['peak_pct'], nguon='PLC')
    o['trong_khoang'] = 'co' if khoang[0] <= float(o['vong_that']) <= khoang[1] else 'khong'
    return o


# ------------------------------------------------------------------ hoi ----
def chon(cau, ds, hoi):
    while True:
        s = hoi(f'{cau} [' + ', '.join(f'{k} = {v}' for k, v in ds.items()) + ']: ').strip()
        if s in ds:
            return ds[s]
        print('  Go mot trong: ' + ', '.join(ds))


def so_mm(cau, hoi):
    while True:
        s = hoi(cau).strip().replace(',', '.')
        if not s:
            return ''
        try:
            v = float(s)
        except ValueError:
            v = -1
        if 5 <= v <= 150:
            return v
        print('  Nhap so mm trong 5..150, hoac Enter de bo trong')


def ghi(ra, vet, goc, luot=3, them=0, moi=False, override=0.40, hoi=input, seed=None):
    may = dieu_kien_may()
    if may['tighten_mode'] != 'torque':
        raise SystemExit('config.yaml tighten_mode khong phai torque: bat "Theo torque" truoc.')
    f = ra / 'dieu_kien.json'
    if moi and f.exists():
        ra.rename(ra.with_name(ra.name + time.strftime('_thu_so_bo_%Y%m%d_%H%M%S')))
    if f.exists():
        dk = json.loads(f.read_text(encoding='utf-8'))
        if dk['may'] != may or dk['override'] != override:
            raise SystemExit(f'Dieu kien da doi so voi luc bat dau:\n  cu:  {dk["may"]}, override {dk["override"]}\n  moi: {may}, override {override}\n'
                             'Dat lai nhu cu, hoac "ghi --moi" (bo cu duoc giu rieng, khong gop).')
    else:
        rnd = random.Random(seed)
        ds = [x for i in range(1, luot + 1) for x in mot_luot(i, rnd)]
        dk = dict(bat_dau=time.strftime(FMT), override=override, may=may, thu_tu=ds, nhac={})
        luu(ra, dk)
    for _ in range(them):
        dk['thu_tu'] += mot_luot(max(x['luot'] for x in dk['thu_tu']) + 1, random.Random(seed))
    luu(ra, dk)
    while True:
        rows = doc(ra)
        i = len(rows)
        if i >= len(dk['thu_tu']):
            print(f'Da du {i} lan. Chay: python tools\\thi_nghiem_kep.py tong_hop')
            return
        x, n = dk['thu_tu'][i], str(i + 1)
        if n not in dk['nhac']:
            dk['nhac'][n] = time.strftime(FMT)
            luu(ra, dk)
        tu, mui, trong = dk['nhac'][n], x['mui'], x['loai'] == 'lo_trong'
        print(f'\n===== Lan {n}/{len(dk["thu_tu"])}: ' + (f'LO TRONG G{mui} (kiem PLC co phat hien kep hong)' if trong else f'mui G{mui}, luot {x["luot"]}') + ' =====')
        print(f'Tren GUI: NAP G{mui}, override {override:g}. ' + ('Lo phai TRONG, dau kep TRONG.' if trong else 'Xong, robot ve HOME va dung yen moi kiem mui. KHONG xoay mui.'))
        print('CHUA NHA: so lieu PLC mat khi nha.' if not trong else 'PLC phai bao loi "chua chat", robot khong duoc nhac.')
        if hoi('Nap xong bam Enter (q = thoat, lam tiep sau): ').strip().lower() == 'q':
            return
        r = dict(x, stt=n, nhac_luc=tu)
        try:
            m = so_may(vet, goc, mui, may['khoang_vong'][mui - 1], tu, ' '.join(q['file_vet'] for q in rows).split())
        except (OSError, ValueError, KeyError) as e:
            print(f'  Khong doc duoc file vet: {e}')
            m = {}
        r.update(m)
        if m:
            print(f'  PLC: {m.get("plc_ket_qua", "?")} | {m["vong_that"]} vong | dinh {m["dinh_torque_pct"]} % | trong khoang: {m["trong_khoang"]}. So voi dong GUI in ra.')
            if m['so_lan_siet'] > 1:
                print(f'  CHU Y: co {m["so_lan_siet"]} lan siet, ghi theo lan DAU.')
        else:
            print('  KHONG co file vet moi cua mui nay: cac cot so lieu de trong.')
            if hoi('  Enter = tim lai, b = bo trong va di tiep: ').strip().lower() != 'b':
                continue
        if not r.get('plc_ket_qua'):
            r['plc_ket_qua'] = chon('GUI bao siet ren', {'1': 'dat', '2': 'loi'}, hoi)
        if trong:
            r.update(nap='phat_hien' if r['plc_ket_qua'] == 'loi' else 'khong_phat_hien')
        else:
            r['nap'] = chon('Ket qua NAP', LOI_NAP, hoi)
            r['kiem_tay'] = chon('Kiem tay', {'1': 'chat', '2': 'long', '3': 'khong_kiem'}, hoi)
            r['do_nho_mm'] = so_mm('Do nho mui so voi mat dau kep, mm (Enter = khong do): ', hoi)
            print(f'Gio NHA mui ve G{mui} tren GUI.')
            r['nha'] = chon('Ket qua NHA', LOI_NHA, hoi)
        r['ghi_chu'] = hoi('Ghi chu / ten anh (Enter = khong): ').strip()
        r['ghi_luc'] = time.strftime(FMT)
        them_dong(ra, r)
        print('  Da ghi.')


# ------------------------------------------------------------------ tong hop ----
def _pc(v):
    return f'{100 * v:.1f}'.replace('.', ',') + ' %'


def _num(rows, c):
    return [float(r[c]) for r in rows if r[c] != '']


def tong_hop(ra, vet):
    rows = doc(ra)
    th = [r for r in rows if r['loai'] == 'thuong']
    if not th:
        raise SystemExit('Chua co so lieu.')
    dk = json.loads((ra / 'dieu_kien.json').read_text(encoding='utf-8'))
    L = ['# Kết quả thí nghiệm thay mũi và xác nhận kẹp', '',
         f'Số đo thật: **{len(th)} chu kỳ** nạp nhả. Bắt đầu {dk["bat_dau"]}, override {dk["override"]:g}, '
         f'ngưỡng {dk["may"]["tighten_torque_pct"]:g} %, {dk["may"]["rpm"]:g} v/ph.', '',
         '## Tỉ lệ đạt', '', '| Thao tác | Đạt / n | Tỉ lệ | Khoảng tin cậy 95 % (hai phía) | Cận dưới 95 % (một phía) |', '|---|---|---|---|---|']
    nha = [r for r in th if r['nha'] != 'khong_thu']
    for ten, ds, c in (('Nạp', th, 'nap'), ('Nhả', nha, 'nha')):
        k, n = sum(r[c] == 'dat' for r in ds), len(ds)
        if n:
            a, b = clopper(k, n)
            L.append(f'| {ten} | {k} / {n} | {_pc(k / n)} | {_pc(a)} – {_pc(b)} | {_pc(can_duoi(k, n))} |')
    L += ['', '## Số đo theo mũi', '', '| Mũi | Đại lượng | n | Trung bình | Độ lệch chuẩn | Nhỏ nhất – lớn nhất |', '|---|---|---|---|---|---|']
    for g in ('1', '2', '3'):
        for c, ten in (('vong_that', 'Số vòng'), ('dinh_torque_pct', 'Đỉnh torque (%)'), ('t_siet_s', 'Thời gian siết (s)'), ('do_nho_mm', 'Độ nhô (mm)')):
            v = _num([r for r in th if r['mui'] == g], c)
            if v:
                sd = f'{stt.stdev(v):.3f}' if len(v) > 1 else '–'
                L.append(f'| G{g} | {ten} | {len(v)} | {stt.mean(v):.2f} | {sd} | {min(v):.2f} – {max(v):.2f} |')
    c4 = lambda p, t: sum(r['plc_ket_qua'] == p and r['kiem_tay'] == t for r in th)                 # noqa: E731
    L += ['', '## Xác nhận kẹp: PLC so với kiểm tay', '', '| | Tay: chặt | Tay: lỏng |', '|---|---|---|',
          f'| PLC: đạt | {c4("dat", "chat")} | **{c4("dat", "long")}** (nguy hiểm) |', f'| PLC: lỗi | {c4("loi", "chat")} | {c4("loi", "long")} |', '']
    tr = [r for r in rows if r['loai'] == 'lo_trong']
    L.append(f'Lỗ trống: PLC phát hiện {sum(r["nap"] == "phat_hien" for r in tr)} / {len(tr)} lần.' if tr else 'Chưa thử lỗ trống: chưa kiểm khả năng phát hiện kẹp hỏng.')
    loi = [f'- Lần {r["stt"]}, G{r["mui"]}: nạp {r["nap"]}, nhả {r["nha"]}. {r["ghi_chu"]}' for r in th if r['nap'] != 'dat' or r['nha'] != 'dat']
    L += ['', '## Các lần lỗi', ''] + (loi or ['Không có.'])
    L += ['', f'Với n = {len(th)}, kết quả chỉ là đánh giá ban đầu. Không lỗi lần nào thì cần 29 lần thật để kết luận ≥ 90 %, 59 lần để kết luận ≥ 95 %.', '']
    (ra / 'tong_hop.md').write_text('\n'.join(L), encoding='utf-8')
    print('\n'.join(L))
    ve(ra, vet, th, dk)


def ve(ra, vet, th, dk):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10, 'text.color': '#191919', 'axes.labelcolor': '#666666', 'xtick.color': '#666666',
                         'ytick.color': '#666666', 'axes.edgecolor': '#c2c2c2', 'axes.spines.top': False, 'axes.spines.right': False})
    fig, ax = plt.subplots(1, 3, figsize=(14, 4.6), layout='constrained')
    lim = dk['may']['tighten_torque_pct']
    for a, c, ten in ((ax[0], 'vong_that', 'Số vòng siết thật'), (ax[1], 'dinh_torque_pct', 'Đỉnh torque (% định mức)')):
        for g, (mau, mk) in MAU.items():
            p = [(int(r['stt']), float(r[c])) for r in th if r['mui'] == str(g) and r[c] != '']
            if p:
                a.plot(*zip(*p), mk, color=mau, ms=9, mec='white', mew=1.5, ls='none', label=f'G{g}')
        a.set_title(ten, loc='left', fontsize=11)
        a.set_xlabel('Lần thứ')
        a.set_xticks([int(r['stt']) for r in th])
        a.margins(y=0.3)
    for g, (mau, _) in MAU.items():
        for r in th:
            f = Path(vet) / (r['file_vet'].split() or ['-'])[0]
            if r['mui'] == str(g) and f.is_file():
                v = doc_vet(f)
                ax[2].plot([x['vong_that'] for x in v], [x['torque_pct'] for x in v], color=mau, lw=1.5, alpha=0.8)
    ax[2].set_title('Torque theo số vòng', loc='left', fontsize=11)
    ax[2].set_xlabel('Số vòng thật')
    ax[2].set_ylabel('Torque (%)')
    for a in ax[1:]:
        a.axhline(lim, color='#666666', lw=1, ls='--')
        a.annotate(f'Ngưỡng {lim:g} %', (0.01, lim), xycoords=('axes fraction', 'data'), xytext=(0, 4), textcoords='offset points', color='#666666', fontsize=9)
    for a in ax:
        a.grid(axis='y', color='#e7e7e7', lw=0.8)
        a.set_axisbelow(True)
    h = ax[0].get_legend_handles_labels()
    if h[0]:
        fig.legend(*h, loc='outside upper right', ncols=3, frameon=False)
    fig.suptitle(f'Siết mũi khoan theo torque, n = {len(th)} lần thật', x=0.01, ha='left', fontsize=13)
    fig.savefig(ra / 'bieu_do.png', dpi=150)
    plt.close(fig)
    print(f'Bieu do: {ra / "bieu_do.png"}')


def main():
    for s in (sys.stdout, sys.stderr):
        s.reconfigure(encoding='utf-8', errors='replace')
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('lenh', choices=('ghi', 'tong_hop'))
    ap.add_argument('--them-luot', type=int, default=0, help='them N luot that (moi luot G1..G3) vao bo dang co')
    ap.add_argument('--moi', action='store_true', help='giu rieng bo cu, bat dau bo moi')
    ap.add_argument('--override', type=float, default=0.40, help='override DUNG TREN GUI (chi de ghi lai)')
    a = ap.parse_args()
    if a.lenh == 'ghi':
        try:
            ghi(RA, VET, GOC, them=a.them_luot, moi=a.moi, override=a.override)
        except (KeyboardInterrupt, EOFError):
            print('\nDung. Lan chua ghi xong se duoc hoi lai khi chay "ghi" lan sau.')
    else:
        tong_hop(RA, VET)


if __name__ == '__main__':
    main()
