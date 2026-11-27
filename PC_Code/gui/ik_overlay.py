"""Lop phu minh hoa DO DAI CAC KHAU (tuy chon, MAC DINH TAT).

Chi DOC robot.kinematics (khong sua). Ve bang actor rieng (ten bat dau 'ikv_'), cap nhat tai cho.
He toa do: he CAD / DH. Cac doan duoc ve tu robot.frames(q) nen khop 100% voi bang DH:

    d1 (dung) -> a1 (ngang) -> d2 (doc truc J2, DAU AM = nguoc +z1) -> a2 (canh tay tren) -> a3 (cang tay) -> d_tool
"""
import numpy as np
import pyvista as pv

# Bang mau: tranh do / xanh la / xanh duong (dung cho he truc khop X, Y, Z) va mau cac khau robot -> khong bi lan.
# Moi do dai mot mau rieng, nhan co chu cung mau voi duong de doi chieu nhanh.
LINK_COL = {'d1': '#1e3a8a', 'a1': '#d6249f', 'd2': '#111111', 'a2': '#ea580c', 'a3': '#0d9488', 'd_tool': '#7e22ce'}
ZPLUS_COL = '#6b7280'                                    # mui ten +z1 (xam, phu)
FADE = 0.30                                              # do dac toi da cua cac khau khi bat lop phu (de thay duong ve ben trong)
ZPLUS = 70.0                                             # chieu dai mui ten +z1 (mm)


def _rgb(h):
    return [int(h[i:i + 2], 16) for i in (1, 3, 5)]


class IKOverlay:
    def __init__(self, win):
        self.win = win
        self.on = False
        self.built = False
        self.actors = []
        self.lab_names = []
        self.lab_actors = []
        self.saved_opacity = {}
        self.report_lines = []

    # ------------------------------------------------------------ tao actor ----
    def _build(self):
        pl = self.win.plotter
        cols = [LINK_COL[k] for k in LINK_COL] + [ZPLUS_COL]          # 6 khau + mui ten +z1
        n = len(cols)
        self.P = np.zeros((2 * n, 3))
        self.mesh = pv.PolyData()                          # khong dung PolyData(points): no tu them o dinh (vertex)
        self.mesh.points = self.P.copy()
        k = np.arange(n)
        self.mesh.lines = np.column_stack([np.full(n, 2), 2 * k, 2 * k + 1]).ravel()
        self.mesh.cell_data['rgb'] = np.array([_rgb(c) for c in cols], np.uint8)
        pl.subplot(0)
        a = pl.add_mesh(self.mesh, scalars='rgb', rgb=True, line_width=7.0, lighting=False, name='ikv_chain',
                        pickable=False, reset_camera=False)
        for i in (1, 2, 3):
            pl.subplot(i)
            pl.add_actor(a, reset_camera=False, name='ikv_chain', pickable=False)
        pl.subplot(0)
        self.actors = [a]
        self.built = True

    # ------------------------------------------------------------ bat / tat ----
    def set_enabled(self, on):
        w = self.win
        self.on = bool(on)
        if on:
            if not self.built:
                self._build()
            for a in self.actors:
                a.SetVisibility(True)
            self.saved_opacity = {}
            for a, i in w.link_actors:                     # lam mo robot de thay do dai nam trong khau
                self.saved_opacity[id(a)] = (a, a.prop.opacity)
                a.prop.opacity = min(a.prop.opacity, FADE)
            self.update(w.q)
        else:
            for a in self.actors:
                a.SetVisibility(False)
            for a, op in self.saved_opacity.values():
                a.prop.opacity = op
            self.saved_opacity = {}
            self._clear_labels()
            self.report_lines = []

    def _clear_labels(self):
        for n in self.lab_names:
            self.win.plotter.remove_actor(n, render=False)
        self.lab_names, self.lab_actors = [], []

    # ------------------------------------------------------------- cap nhat ----
    def update(self, q):
        """Dat lai cac doan + nhan cho tu the DH q. KHONG render (apply() render sau)."""
        w = self.win
        P = w.robot.P
        Ts = w.robot.frames(np.asarray(q, float))
        O1, z1 = Ts[1][:3, 3], Ts[1][:3, 2]
        P1 = np.array([0.0, 0.0, P['d1']])
        S = O1 + P['d2'] * z1                              # truc vai J2 (sau khi lech d2)
        E, W, Tip = Ts[2][:3, 3], Ts[3][:3, 3], Ts[5][:3, 3]
        segs = [(np.zeros(3), P1), (P1, O1), (O1, S), (S, E), (E, W), (W, Tip), (O1, O1 + ZPLUS * z1)]
        for k, (a, b) in enumerate(segs):
            self.P[2 * k], self.P[2 * k + 1] = a, b
        self.mesh.points = self.P.copy()

        mid = lambda a, b: (a + b) / 2
        up = np.array([0.0, 0.0, 12.0])
        pts = [(mid(np.zeros(3), P1), f"d1 = {P['d1']:.1f}"),
               (mid(P1, O1) + up, f"a1 = {P['a1']:.1f}"),
               (mid(O1, S) + up, f"d2 = {P['d2']:+.1f} (nguoc +z1)"),
               (mid(S, E) + up, f"a2 = {P['a2']:.1f}"),
               (mid(E, W) + up, f"a3 = {P['a3']:.1f}"),
               (mid(W, Tip) + up, f"d_tool = {P['d_tool']:.1f}"),
               (O1 + (ZPLUS + 5.0) * z1, '+z1')]
        if not self.lab_names:                             # chu nhan la hang so (do dai khau) -> tao 1 lan
            cols = list(LINK_COL.values()) + [ZPLUS_COL]
            pl = w.plotter
            for idx in range(4):
                pl.subplot(idx)
                for k, ((p, t), c) in enumerate(zip(pts, cols)):           # moi nhan mot mau (cung mau voi duong)
                    n = f'ikv_lab{idx}_{k}'
                    self.lab_actors.append(pl.add_point_labels(
                        np.array([p]), [t], text_color=c, font_size=10, shape_color='white', shape_opacity=0.85,
                        show_points=False, always_visible=True, name=n, pickable=False, render=False))
                    self.lab_names.append(n)
            pl.subplot(0)
        else:                                              # chi dich vi tri nhan tai cho
            for j, a in enumerate(self.lab_actors):
                src = a.GetMapper().GetInputConnection(0, 0).GetProducer()
                ptsv = src.GetInput().GetPoints()
                ptsv.SetPoint(0, *pts[j % len(pts)][0])
                ptsv.Modified()
                src.GetInput().Modified()
        self.report_lines = ['Do dai khau (mm): ' + '  '.join(f"{k}={P[k]:.1f}" for k in LINK_COL),
                             'd2 am: mat phang canh tay lech ve phia -z1 (z1 = truc khop J2).']
