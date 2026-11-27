"""Khoi lap phuong chon goc nhin (giong ViewCube trong phan mem CAD) o goc tren phai khung 3D.

- Renderer rieng nam o lop tren cung cua cua so, xoay dong bo voi camera khung 3D moi lan ve.
- Click vao MAT -> nhin thang (truoc / sau / trai / phai / tren / duoi); click gan CANH hoac GOC
  -> nhin xien 45 do (tong cong 26 huong).
- Ten mat theo huong THUC cua robot: TRUOC = phia +Y thuc (canh tay o home huong ve day, trung voi
  khung "XZ - nhin tu truoc"); PHAI = ben phai nguoi dung o phia TRUOC nhin vao robot.
"""
import numpy as np
import vtk


class ViewCube:
    SIZE_PX = (90, 150)          # kich thuoc khoi (pixel): nho nhat / lon nhat theo co khung 3D

    def __init__(self, plotter, main_idx, y_sign):
        self.plotter = plotter
        self.main = plotter.renderers[main_idx]
        self.ren_win = plotter.ren_win
        self.ren = vtk.vtkRenderer()
        n = self.ren_win.GetNumberOfLayers()
        self.ren_win.SetNumberOfLayers(n + 1)            # lop tren cung: ve de len khung 3D
        self.ren.SetLayer(n)
        self.ren.InteractiveOff()
        self.ren.GetActiveCamera().ParallelProjectionOn()
        self.ren.AddActor(self._cube(y_sign))
        light = vtk.vtkLight()
        light.SetLightTypeToHeadlight()
        self.ren.AddLight(light)
        self.ren_win.AddRenderer(self.ren)
        self.ren_win.AddObserver('StartEvent', self.sync)

    @staticmethod
    def _cube(ys):
        c = vtk.vtkAnnotatedCubeActor()
        # Mat cua khoi theo truc CAD. Huong TRUOC (thuc +Y) = CAD (0, ys, 0); PHAI = CAD (-ys, 0, 0).
        front_minus = ys < 0
        c.SetYMinusFaceText('TRUOC' if front_minus else 'SAU')
        c.SetYPlusFaceText('SAU' if front_minus else 'TRUOC')
        c.SetXPlusFaceText('PHAI' if front_minus else 'TRAI')
        c.SetXMinusFaceText('TRAI' if front_minus else 'PHAI')
        c.SetZPlusFaceText('TREN')
        c.SetZMinusFaceText('DUOI')
        c.SetFaceTextScale(0.19)
        c.SetZFaceTextRotation(90 if front_minus else 270)   # chu TREN doc xuoi khi nhin tu tren (TRUOC o duoi)
        cp = c.GetCubeProperty()
        cp.SetColor(0.91, 0.93, 0.96)
        cp.SetAmbient(0.35)
        cp.SetDiffuse(0.7)
        ep = c.GetTextEdgesProperty()
        ep.SetColor(0.45, 0.5, 0.58)
        ep.SetLineWidth(1.5)
        for get in (c.GetXPlusFaceProperty, c.GetXMinusFaceProperty, c.GetYPlusFaceProperty,
                    c.GetYMinusFaceProperty, c.GetZPlusFaceProperty, c.GetZMinusFaceProperty):
            p = get()
            p.SetColor(0.12, 0.23, 0.45)
            p.SetInterpolationToFlat()
        return c

    # ---------------------------------------------------------------- ve ----
    def sync(self, *_):
        """Dat vi tri khoi (goc tren phai khung 3D) + quay camera khoi theo camera khung 3D."""
        W, H = self.ren_win.GetSize()
        if W < 2 or H < 2:
            return
        vp = self.main.GetViewport()
        side = min((vp[2] - vp[0]) * W, (vp[3] - vp[1]) * H)
        s = float(np.clip(0.16 * side, *self.SIZE_PX))
        x1, y1 = vp[2] - 10.0 / W, vp[3] - 10.0 / H
        self.ren.SetViewport(x1 - s / W, y1 - s / H, x1, y1)
        mc = self.main.GetActiveCamera()
        d = np.array(mc.GetDirectionOfProjection())
        c = self.ren.GetActiveCamera()
        c.SetFocalPoint(0, 0, 0)
        c.SetPosition(*(-3.0 * d))
        c.SetViewUp(mc.GetViewUp())
        c.SetParallelScale(0.95)
        c.SetClippingRange(0.5, 6.0)

    # ------------------------------------------------------------- click ----
    def contains(self, x, y):
        W, H = self.ren_win.GetSize()
        vp = self.ren.GetViewport()
        return vp[0] <= x / W <= vp[2] and vp[1] <= y / H <= vp[3]

    def pick(self, x, y):
        """Pixel (x, y) -> huong nhin (vector tu tam toi camera, he CAD) hoac None.
        Giao tia qua pixel voi khoi [-0.5, 0.5]^3 (vtkAnnotatedCubeActor khong pick duoc bang picker).
        Thanh phan nao cua diem giao co |.| > 0.3 thi tham gia -> mat / canh / goc."""
        p0, p1 = [], []
        for z, out in ((0.0, p0), (1.0, p1)):
            self.ren.SetDisplayPoint(x, y, z)
            self.ren.DisplayToWorld()
            w = np.array(self.ren.GetWorldPoint())
            out.extend(w[:3] / w[3])
        o, d = np.array(p0), np.array(p1) - np.array(p0)
        with np.errstate(divide='ignore', invalid='ignore'):
            t1, t2 = (-0.5 - o) / d, (0.5 - o) / d
        t_in = np.nanmax(np.minimum(t1, t2))
        t_out = np.nanmin(np.maximum(t1, t2))
        if not np.isfinite(t_in) or t_in > t_out:
            return None
        p = o + t_in * d
        v = np.where(np.abs(p) > 0.3, np.sign(p), 0.0)
        return v if v.any() else None
