"""Bang mau giao dien mo phong: model robot, mat ban, luoi, nen (chi doi mau hien thi, khong dung toi hinh hoc).

apply_theme(win, theme) doi mau luc chay. Khoa mau: BASE, LINK1..LINK4, partlink4, spindle (part 'HTNC 800W-1500W'),
table, motor (dong co), gear (hop so). Theme 'goc' = mau trong assets/cad_report.json + mau ban mac dinh.

Dong co / hop so nam chung trong mesh cua khau (khong co part rieng) -> split_parts() tach theo THANH PHAN LIEN THONG,
nhan dien bang (ten part, so o luoi cua thanh phan). So o luoi lay tu mesh hien tai; doi file CAD -> kiem tra lai SPLIT_RULES.
Phan loai la SUY LUAN tu kich thuoc / so o luoi (cung mau dong co 5966 o o BASE, LINK1; dia 56x95x95 ~ 24,7k o = Harmonic).
"""
import numpy as np
import pyvista as pv

DEFAULT_THEME = 'steel'
PART_KEY = {'HTNC 800W-1500W': 'spindle', 'bottom': 'table', 'Motor_100w_separate': 'motor',                 # ten part CAD -> khoa mau (con lai: khoa = ten part)
            'spindel': 'LINK2', 'ER11 Collect': 'spindle', 'hg-kr13_': 'motor'}                           # ROBOT_2: khung nhua spindle (mau LINK2) + kep ER11 + dong co J4 (HG-KR13)

# part -> {nhom: {so o luoi cua cac thanh phan}}.
SPLIT_RULES = {
    'BASE': {'motor': {5966},                       # J1: dong co duoi de
             'gear': {9096, 8432, 2452}},           # J1: cum hop so / mam xoay tren de (thanh phan hinh tru xep chong)
    'LINK1': {'motor': {5966},                      # J2: dong co
              'gear': {24648}},                     # J2: hop so Harmonic (dia 56 x 95 x 95)
    'LINK2': {'motor': {6002},                      # J3: dong co
              'gear': {24748}},                     # J3: hop so Harmonic (dia 56 x 95 x 95)
    'LINK3': {'motor': {10396},                     # J4: dong co + hop so vuong goc (97 x 75 x 75)
              'gear': {12468}},                     # J4: hop so o cong co tay (dia 72), ROBOT_3
    'spindel': {'motor': {1674}},                   # dong co spindle HF-KP13 (khoi ~40 x 40 x 148 doc truc mui); phan con lai
                                                    # (2 khoi 14642 + 6227 o) = khung nhua -> mau LINK2 qua PART_KEY
}


# part -> {nhom: (ban kinh trong, ban kinh ngoai)}: them cac o nam tren mat tam de trong ban kinh trong (vo hop so J1)
ZONE_RULES = {'BASE': {'gear': (62.0, 70.0)}}


def _t(key, name, bg, top, table, grid3d, grid2d, text, spec, parts, motor, gear):
    p = dict(zip(('BASE', 'LINK1', 'LINK2', 'LINK3', 'LINK4', 'partlink4', 'spindle'), parts))
    p['motor'], p['gear'] = motor, gear
    return dict(key=key, name=name, bg=bg, top=top, table=table, grid3d=grid3d, grid2d=grid2d, text=text, spec=spec,
                parts=p)


THEMES = [
    dict(key='goc', name='0. Gốc (màu CAD)', bg='#ffffff', top=None, table=None, grid3d='#8f7d58', grid2d='#d0d4da',
         text='#333333', spec=0.3, parts=None),
    _t('industrial', '1. Công nghiệp - Trắng & Cam', '#d9dee4', '#f7f8fa', '#c3c9d1', '#a9b0ba', '#d3d8de', '#2b2f36', 0.45,
       ('#2e343b', '#ff6a13', '#f1f3f5', '#e0e4e8', '#ff6a13', '#f1f3f5', '#9aa4ae'), '#2b2f36', '#aeb6c1'),
    _t('steel', '2. Xanh thép - Công nghệ', '#dbe3ee', '#f8fafd', '#cdd6e3', '#aab6c8', '#d5dde9', '#1f2a44', 0.45,
       ('#1f2a44', '#eeb3f5', '#e8eef8', '#c5d2e8', '#eeb3f5', '#e8eef8', '#8fa1bd'), '#74eded', '#aeb8c6'),
    _t('graphite', '3. Xám than - Tối (dark)', '#0f1217', '#232a33', '#323945', '#4c5767', '#252b33', '#d3dae3', 0.6,
       ('#4a5260', '#20c9a8', '#9aa5b5', '#7b8696', '#20c9a8', '#8b95a5', '#e6e9ee'), '#1b1f26', '#c9d1db'),
    _t('teal', '4. Teal - Phòng thí nghiệm', '#d3e2df', '#f4f9f8', '#c4d6d2', '#9db7b1', '#cfdedb', '#243532', 0.4,
       ('#2c3e3a', '#14b8a6', '#f1f5f4', '#cfdad7', '#14b8a6', '#f1f5f4', '#94a3a0'), '#26332f', '#b3c0bd'),
    _t('yellow', '5. Vàng - Đen công nghiệp', '#d5d8dc', '#f5f6f7', '#b9bec4', '#9ea4ab', '#cfd3d7', '#26292d', 0.4,
       ('#2b2b2b', '#ffc20e', '#ffc20e', '#ffd23f', '#ffc20e', '#ffd23f', '#b0b6bd'), '#3a3a3a', '#c8ccd2'),
    _t('violet', '6. Graphite & Tím', '#dcd8e8', '#f7f6fb', '#cfcadf', '#b0aac8', '#d8d4e6', '#2d2a38', 0.45,
       ('#2d2a38', '#7c4dff', '#ece9f5', '#cfc9e0', '#7c4dff', '#ece9f5', '#a39db8'), '#2d2a38', '#bdb7d0'),
]


def split_parts(meshes):
    """[(ten, khau, mau, do mo, mesh)] -> tach dong co / hop so thanh actor rieng 'TEN#motor', 'TEN#gear' (cung khau,
    cung mau goc). Phan con lai giu ten part. Khong dung toi mesh dau vao."""
    out = []
    for name, i, color, op, m in meshes:
        rule = SPLIT_RULES.get(name)
        if not rule:
            out.append((name, i, color, op, m))
            continue
        c = m.connectivity('all')
        rid = np.asarray(c.cell_data['RegionId'])
        counts = np.bincount(rid)
        taken = np.zeros(len(rid), bool)                              # mask theo o luoi
        for grp, sizes in rule.items():
            sel = np.array([n in sizes for n in counts])[rid] & ~taken
            zone = ZONE_RULES.get(name, {}).get(grp)
            if zone:                                                  # tach them phan dinh lien voi thanh phan lon nhat
                sel |= _zone_mask(c, rid, counts, *zone) & ~taken
            if sel.any():
                taken |= sel
                out.append((f'{name}#{grp}', i, color, op, c.extract_cells(np.where(sel)[0]).extract_surface(algorithm=None)))
        out.append((name, i, color, op, c.extract_cells(np.where(~taken)[0]).extract_surface(algorithm=None)))
    return out


def _zone_mask(c, rid, counts, radius, outer):
    """O luoi cua thanh phan lon nhat nam trong ban kinh `radius` quanh truc z va CAO HON mat tren cua phan o ngoai
    ban kinh `outer` (vd. vo hop so J1 hinh tru dung tren tam de, cung mot khoi voi tam de)."""
    ctr = np.asarray(c.cell_centers().points)
    big = rid == int(np.argmax(counts))
    rad = np.hypot(ctr[:, 0], ctr[:, 1])
    far = big & (rad > outer)
    if not far.any():
        return np.zeros(len(rid), bool)
    return big & (rad <= radius) & (ctr[:, 2] > ctr[far, 2].max() + 0.5)


def apply_theme(win, t):
    """Doi mau actor robot / ban / luoi / nen / chu theo theme t (win = MainWindow, da dung canh)."""
    parts = t['parts']
    for name, a in win.part_actors.items():
        key = name.split('#')[1] if '#' in name else PART_KEY.get(name, name)
        if parts is None:
            col = win.base_colors[name]
        elif key == 'table':
            col = t['table']
        else:
            col = parts.get(key, win.base_colors[name])
        a.prop.color = col
        a.prop.specular = t['spec']
        flat = parts is not None and key == 'table'                               # ban: it bong, sang deu (mau gan voi mau dat)
        a.prop.ambient, a.prop.diffuse = (0.55, 0.65) if flat else (0.0, 1.0)
        if flat:
            a.prop.specular = 0.0
        elif parts is not None and key == 'gear':
            a.prop.specular = 0.7                                                 # hop so: kim loai bong
        k = a.GetAddressAsString('vtkObject')
        win.actor_info[k] = (win.actor_info[k][0], col)                           # _highlight tra ve dung mau moi
    rgb = lambda c: pv.Color(c).float_rgb
    for i, ren in enumerate(win.plotter.renderers):
        ren.SetBackground(*rgb(t['bg']))
        if i == 0 and t['top']:                                                   # khung 3D: nen chuyen mau doc
            ren.SetBackground2(*rgb(t['top']))
            ren.GradientBackgroundOn()
        else:
            ren.GradientBackgroundOff()
    for idx, a in win.grid_actors.items():
        a.prop.color = t['grid3d'] if (idx == 0 and win.table_bounds is not None) else t['grid2d']
    for ren in win.plotter.renderers:                                             # tieu de khung nhin (vtkTextActor)
        acts = ren.GetActors2D()
        acts.InitTraversal()
        for _ in range(acts.GetNumberOfItems()):
            a = acts.GetNextActor2D()
            if hasattr(a, 'GetTextProperty'):
                a.GetTextProperty().SetColor(*rgb(t['text']))
    for a in win.axis_label_actors:                                               # nhan X / Y / Z [mm]
        try:                                                                      # vtkLabelPlacementMapper <- hierarchy
            a.GetMapper().GetInputConnection(0, 0).GetProducer().GetTextProperty().SetColor(*rgb(t['text']))
        except (AttributeError, TypeError):
            pass
    win.plotter.render()
