"""Ghi ket qua chinh diem (calib diem, truong `apply`) vao config.yaml tool_change: chi sua dung cac so can doi, giu nguyen chu thich.
Sao luu truoc vao _backup/config_yaml/, doc lai qua yaml_cfg, sai -> tra file cu."""
import re
import time
from pathlib import Path

from robot import yaml_cfg

KEYS = ('mouth_z_mm', 'approach_mm', 'press_mm', 'lift_mm')


def changes(v, path=None):
    """-> [(ten, cu, moi)] chi nhung so khac (> 0,005)."""
    y = yaml_cfg.load(path).tool_change
    k = int(v['slot']) - 1
    out = []
    old = [float(x) for x in y.hole_offset_mm[k]]
    if any(abs(a - b) > 0.005 for a, b in zip(old, v['hole_offset'])):
        out.append((f'hole_offset_mm[G{k + 1}]', old, [float(x) for x in v['hole_offset']]))
    for n in KEYS:
        o = getattr(y, n)
        if o is None or abs(o - v[n]) > 0.005:
            out.append((n, o, float(v[n])))
    return out


def write(v, path=None, backup=None):
    """-> (danh sach da doi, file sao luu). Loi -> ValueError, config.yaml giu nguyen."""
    p = Path(path or yaml_cfg.YAML_FILE)
    ch = changes(v, p)
    if not ch:
        return [], None
    raw = p.read_bytes()
    y = yaml_cfg.load(p).tool_change
    subs = []
    for n, _, new in ch:
        if n.startswith('hole_offset_mm'):
            ho = [[float(x) for x in q] for q in y.hole_offset_mm]
            ho[int(v['slot']) - 1] = new
            n, txt, pat = 'hole_offset_mm', '[' + ', '.join(f'[{a:g}, {b:g}]' for a, b in ho) + ']', r'\[\[.*?\]\]'
        else:
            txt, pat = f'{new:g}', r'[^\s#]+'
        subs.append((n, txt, pat))
    return ch, _save(p, raw, subs, lambda: changes(v, p), backup)


def _save(p, raw, subs, left_fn, backup=None):
    """Thay cac dong `  ten: so` trong khoi tool_change, sao luu, ghi, doc lai (left_fn() phai rong). -> file sao luu."""
    s = raw.decode('utf-8')
    i = s.index('\ntool_change:') + 1
    m = re.search(r'^\S', s[i + 12:], re.M)                          # het khoi tool_change = dong khong thut le ke tiep
    j = i + 12 + m.start() if m else len(s)
    blk = s[i:j]
    for n, txt, pat in subs:
        blk, c = re.subn(rf'^(  {n}:[ \t]*){pat}', lambda g, t=txt: g.group(1) + t, blk, flags=re.M)
        if c != 1:
            raise ValueError(f'config.yaml: khong tim dung 1 dong {n} (thay {c}); chua ghi gi')
    bdir = Path(backup) if backup else p.resolve().parents[1] / '_backup' / 'config_yaml'
    bdir.mkdir(parents=True, exist_ok=True)
    b = bdir / f'config_{time.strftime("%Y%m%d_%H%M%S")}.yaml'
    if not b.exists():                                              # bam nhieu lan trong 1 giay: giu ban cu nhat
        b.write_bytes(raw)
    p.write_bytes((s[:i] + blk + s[j:]).encode('utf-8'))
    try:
        yaml_cfg._CACHE.clear()
        left = left_fn()
        if left:
            raise ValueError(f'ghi xong doc lai khong khop: {left}')
    except Exception as e:
        p.write_bytes(raw)
        yaml_cfg._CACHE.clear()
        raise ValueError(f'{e} (da tra lai config.yaml cu)') from e
    return b


# ---- cach siet: theo so vong / theo torque ----
def write_tighten(mode, pct, path=None, backup=None):
    """tighten_mode ('turns' | 'torque') + tighten_torque_pct (1..100). -> file sao luu, None neu khong doi. Loi -> file giu nguyen."""
    p, want = Path(path or yaml_cfg.YAML_FILE), (mode, float(int(pct)))

    def cur():
        y = yaml_cfg.load(p).tool_change
        return y.tighten_mode, float(y.tighten_torque_pct)
    if cur() == want:
        return None
    return _save(p, p.read_bytes(), [('tighten_mode', mode, r'\w+'), ('tighten_torque_pct', f'{int(pct)}', r'\d+')], lambda: cur() != want, backup)


# ---- so vong siet ren (rieng tung lo) ----
def write_turns(k, t, path=None, backup=None):
    """Dat so vong siet cua lo k (0..3), buoc 0,1; nha tinh theo ToolChange.thread. -> file sao luu, None neu khong doi. Loi -> file giu nguyen."""
    p = Path(path or yaml_cfg.YAML_FILE)
    want = list(yaml_cfg.load(p).tool_change.load_turns)
    want[k] = round(float(t), 1)
    if yaml_cfg.load(p).tool_change.load_turns == want:
        return None
    txt = '[' + ', '.join(f'{x:g}' for x in want) + ']'
    return _save(p, p.read_bytes(), [('load_turns', txt, r'\[.*?\]')], lambda: yaml_cfg.load(p).tool_change.load_turns != want, backup)
