"""Dong hoc thuan / nghich robot 5 bac tu do (RRRRR) trong anh SolidWorks.

q1: xoay de (truc Z dung)          q2: vai (nghieng)
q3: khuyu                          q4: co tay (nghieng)
q5: xoay quanh truc dung cu (xi lanh)

Cac kich thuoc ben duoi la GIA TRI MAU (m) - thay bang so do tu SolidWorks.
"""
import numpy as np
import sympy as sp

# ---------------------------------------------------------------- tham so
P = dict(d1=0.12, a1=0.0, a2=0.28, a3=0.08, d5=0.15)


def dh(theta, d, a, alpha):
    ct, st, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
    return np.array([[ct, -st * ca, st * sa, a * ct],
                     [st, ct * ca, -ct * sa, a * st],
                     [0, sa, ca, d],
                     [0, 0, 0, 1]])


def fk(q, p=P):
    """q = [q1..q5] (rad) -> T05 (4x4)."""
    q1, q2, q3, q4, q5 = q
    rows = [(q1, p['d1'], p['a1'], np.pi / 2),
            (q2, 0, p['a2'], 0),
            (q3, 0, p['a3'], 0),
            (q4 + np.pi / 2, 0, 0, np.pi / 2),   # offset +90 de phi = q2+q3+q4
            (q5, p['d5'], 0, 0)]
    T = np.eye(4)
    for r in rows:
        T = T @ dh(*r)
    return T


def wrap(x):
    return (x + np.pi) % (2 * np.pi) - np.pi


def ik(T, elbow=+1, front=True, p=P):
    """T05 -> q. elbow=+1/-1 chon khuyu, front=False: q1 + pi (ra sau).
    Tra ve None neu ngoai tam voi."""
    pos, a = T[:3, 3], T[:3, 2]
    q1 = np.arctan2(pos[1], pos[0])
    if not front:
        q1 += np.pi
    u = np.array([np.cos(q1), np.sin(q1), 0])
    r, z = pos @ u, pos[2]
    phi = np.arctan2(a[2], a @ u)                       # goc nghieng dung cu
    rw = r - p['a1'] - p['d5'] * np.cos(phi)
    zw = z - p['d1'] - p['d5'] * np.sin(phi)
    D = (rw**2 + zw**2 - p['a2']**2 - p['a3']**2) / (2 * p['a2'] * p['a3'])
    if abs(D) > 1:
        return None
    q3 = np.arctan2(elbow * np.sqrt(1 - D**2), D)
    q2 = np.arctan2(zw, rw) - np.arctan2(p['a3'] * np.sin(q3), p['a2'] + p['a3'] * np.cos(q3))
    q4 = phi - q2 - q3
    R04 = fk([q1, q2, q3, q4, 0.0], dict(p, d5=0))[:3, :3]
    M = R04.T @ T[:3, :3]
    q5 = np.arctan2(M[1, 0], M[0, 0])
    return wrap(np.array([q1, q2, q3, q4, q5]))


def symbolic():
    q1, q2, q3, q4, q5, d1, a1, a2, a3, d5 = sp.symbols('q1 q2 q3 q4 q5 d1 a1 a2 a3 d5')

    def A(t, d, a, al):
        return sp.Matrix([[sp.cos(t), -sp.sin(t) * sp.cos(al), sp.sin(t) * sp.sin(al), a * sp.cos(t)],
                          [sp.sin(t), sp.cos(t) * sp.cos(al), -sp.cos(t) * sp.sin(al), a * sp.sin(t)],
                          [0, sp.sin(al), sp.cos(al), d], [0, 0, 0, 1]])
    pi2 = sp.pi / 2
    T = A(q1, d1, a1, pi2) * A(q2, 0, a2, 0) * A(q3, 0, a3, 0) * A(q4 + pi2, 0, 0, pi2) * A(q5, 0, 0, 0)
    T = T * sp.Matrix([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, d5], [0, 0, 0, 1]])
    return sp.simplify(T.applyfunc(sp.trigsimp)), (q1, q2, q3, q4, q5)


if __name__ == '__main__':
    T, qs = symbolic()
    print('--- FK symbolic: vi tri ---')
    for e in T[:3, 3]:
        print(sp.simplify(e))
    print('--- truc dung cu a = z5 ---')
    for e in T[:3, 2]:
        print(sp.simplify(e))

    rng = np.random.default_rng(0)
    worst_pose, ok_orig, n = 0.0, 0, 0
    for _ in range(2000):
        q = np.array([rng.uniform(-2.5, 2.5), rng.uniform(0.2, 1.6), rng.uniform(-2.2, -0.2),
                      rng.uniform(-1.5, 1.5), rng.uniform(-3, 3)])
        Td = fk(q)
        for el in (+1, -1):
            for fr in (True, False):
                s = ik(Td, el, fr)
                if s is None:
                    continue
                n += 1
                worst_pose = max(worst_pose, np.abs(fk(s) - Td).max())
        s = ik(Td, elbow=np.sign(np.sin(q[2])) or 1, front=abs(q[0]) < np.pi / 2 or True)
    print(f'\nSo nghiem IK da kiem tra: {n}, sai so pose FK(IK(T)) - T lon nhat = {worst_pose:.2e}')

    q0 = np.deg2rad([30, 50, -70, 20, 40])
    T0 = fk(q0)
    np.set_printoptions(precision=4, suppress=True)
    print('\nVi du q (do) =', np.rad2deg(q0))
    print('T05 =\n', T0)
    for el in (+1, -1):
        for fr in (True, False):
            s = ik(T0, el, fr)
            print(f'elbow={el:+d} front={fr!s:5}:', None if s is None else np.rad2deg(s))
