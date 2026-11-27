"""Gioi han mat phang z >= z_min: diem thap nhat cua tung khau (mesh CAD) theo goc khop.

J1 quay quanh truc dung nen khong doi do cao z. J2, J3, J4 song song nen hang z cua ma tran quay R0k
chi phu thuoc tong goc DH trong mat phang tay: phi_2 = t2, phi_3 = t2 + t3, phi_4 = t2 + t3 + t4. Vi vay:
    z_thap_nhat(khau k) = z(O_k) + f_k(phi_k),     f_k(phi) = min_v  R0k(phi)[2, :] . v
voi v la dinh bao loi cua cac part gan vao khau k. f_k lap bang 1 lan (buoc 0.25 deg), sau do kiem tra
1 tu the (giao dien) hay hang trieu tu the (workspace) deu chi la tra bang.
"""
import numpy as np
from scipy.spatial import ConvexHull

STEP = np.radians(0.25)


class FloorCheck:
    def __init__(self, robot, link_meshes):
        """link_meshes: ket qua robot.cad_model.load_link_meshes (mesh trong he khau)."""
        P = robot.P
        self.P = P
        pts = {}
        for _, fr, _, _, m in link_meshes:
            if fr >= 1:
                pts.setdefault(fr, []).append(np.asarray(m.points))
        hull = {k: (lambda p: p[ConvexHull(p).vertices])(np.vstack(v)) for k, v in pts.items()}
        phi = np.arange(0, 2 * np.pi, STEP)
        self.table = {}
        for k, h in hull.items():
            col = []
            for a in phi:                                    # hang z cua R0k chi phu thuoc tong goc
                q = np.zeros(4)
                q[1] = a
                col.append((h @ robot.frames(q)[k][2, :3]).min())
            self.table[k] = np.array(col)
        self.n = len(phi)

    def _f(self, k, phi):
        return self.table[k][np.round(np.asarray(phi) / STEP).astype(int) % self.n]

    def lowest(self, t2, t3, t4):
        """Goc DH (so hoac mang) -> z thap nhat (mm) cua toan bo khau 1..4."""
        P = self.P
        z2 = P['d1'] + P['a2'] * np.sin(t2)
        z3 = z2 + P['a3'] * np.sin(t2 + t3)
        zs = [P['d1'] + self.table[1][0] + 0 * z3,           # khau 1: khong phu thuoc q2..q4
              z2 + self._f(2, t2) + 0 * z3,
              z3 + self._f(3, t2 + t3),
              z3 + self._f(4, t2 + t3 + t4)]
        return np.minimum.reduce([np.broadcast_to(z, np.shape(z3)) for z in zs])

    def lowest_q(self, q):
        """Tu the DH q (4,) -> z thap nhat (mm)."""
        return float(self.lowest(q[1], q[2], q[3]))
