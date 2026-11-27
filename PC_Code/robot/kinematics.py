"""Dong hoc robot 4 bac tu do (4 dong co) theo cau truc THAT do tu CAD (CAD_Design/ROBOT_2.STEP).

    J1: xoay de (truc dung)       J2: vai        J3: khuyu        J4: gap co tay
    (J2, J3, J4 song song -> canh tay chuyen dong trong mot mat phang thang dung)
    Spindle (BS52 400 W - 48 VDC) gan cung vao khau 4, chay rieng (khong phai khop robot):
    truc spindle = truc dung cu, mui dung cu cach truc J4 mot doan d_tool doc truc spindle.

Bang DH classic (mm, rad) + he dung cu co dinh:

    i | theta      | d  | a  | alpha
    1 | q1         | d1 | a1 |  +90
    2 | q2         | d2 | a2 |    0      d2: lech ngang mat phang canh tay so voi truc de
    3 | q3         | 0  | a3 |    0
    4 | q4 + 90deg | 0  | 0  |  +90      offset +90 de goc nghieng dung cu = q2 + q3 + q4; z4 = truc spindle
    T | -          | Tz(d_tool)            he mui dung cu (co dinh voi khau 4), goc = mui dung cu

IK: cho mui dung cu (x, y, z) va goc nghieng pitch (so voi huong ngang ra ngoai, -90 = chi xuong)
-> toi da 4 nghiem (2 nhanh vai x 2 nhanh khuyu). 4 khop <-> 4 bien (x, y, z, pitch): robot du bac tu do
cho phay (spindle doi xung truc nen goc xoay quanh truc dung cu khong can dieu khien).
"""
import numpy as np

N_JOINTS = 4


def dh(theta, d, a, alpha):
    ct, st, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
    return np.array([[ct, -st * ca, st * sa, a * ct],
                     [st, ct * ca, -ct * sa, a * st],
                     [0, sa, ca, d],
                     [0, 0, 0, 1]])


def wrap(x):
    return (np.asarray(x) + np.pi) % (2 * np.pi) - np.pi


class Robot:
    def __init__(self, P):
        self.P = dict(P)

    def rows(self, q):
        p = self.P
        return [(q[0], p['d1'], p['a1'], np.pi / 2), (q[1], p['d2'], p['a2'], 0.0),
                (q[2], 0.0, p['a3'], 0.0), (q[3] + np.pi / 2, 0.0, 0.0, np.pi / 2)]

    def frames(self, q):
        """[T00, T01, T02, T03, T04, T0T] (4x4, mm). T0T: he mui dung cu (co dinh voi khau 4)."""
        Ts = [np.eye(4)]
        for r in self.rows(q):
            Ts.append(Ts[-1] @ dh(*r))
        tool = np.eye(4)
        tool[2, 3] = self.P['d_tool']
        Ts.append(Ts[-1] @ tool)
        return Ts

    def fk(self, q):
        """q -> (mui dung cu p (mm), pitch (rad))."""
        T = self.frames(q)[-1]
        p, t = T[:3, 3], T[:3, 2]
        x1 = np.array([np.cos(q[0]), np.sin(q[0]), 0.0])
        rho = p @ x1                                             # >0: mui dung cu o phia truoc truc de
        pitch = np.arctan2(t[2], np.sign(rho or 1.0) * (t @ x1))
        return p, pitch

    def ik(self, p, pitch, front=True, elbow=-1):
        """Mui dung cu p (mm), pitch (rad) -> q (4,) rad hoac None neu ngoai tam voi."""
        P = self.P
        r2 = p[0]**2 + p[1]**2 - P['d2']**2
        if r2 < 0:
            return None
        rho = np.sqrt(r2) * (1 if front else -1)
        q1 = np.arctan2(p[1], p[0]) - np.arctan2(-P['d2'], rho)
        psi = np.arctan2(np.sin(pitch), np.sign(rho or 1.0) * np.cos(pitch))   # goc dung cu trong mat phang tay
        r = rho - P['a1'] - P['d_tool'] * np.cos(psi)                           # tam khop J4
        h = p[2] - P['d1'] - P['d_tool'] * np.sin(psi)
        D = (r**2 + h**2 - P['a2']**2 - P['a3']**2) / (2 * P['a2'] * P['a3'])
        if abs(D) > 1:
            return None
        q3 = np.arctan2(elbow * np.sqrt(1 - D**2), D)
        q2 = np.arctan2(h, r) - np.arctan2(P['a3'] * np.sin(q3), P['a2'] + P['a3'] * np.cos(q3))
        return wrap([q1, q2, q3, psi - q2 - q3])

    def ik_all(self, p, pitch):
        """Ca 4 to hop nhanh: {(front, elbow): q hoac None}."""
        return {(f, e): self.ik(p, pitch, f, e) for f in (True, False) for e in (-1, +1)}
