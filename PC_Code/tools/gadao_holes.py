import sys, numpy as np, trimesh
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
sc = trimesh.load(sys.argv[1])
T, g = sc.graph['NAUO1']
m = sc.geometry[g].copy(); m.apply_transform(T); m.apply_scale(1000.0)
print('bounds', np.round(m.bounds, 2))
N, C = m.face_normals, m.triangles_center
fa = m.face_adjacency
for axis, nm in enumerate('XYZ'):
    d = [i for i in range(3) if i != axis]
    sel = np.abs(N[:, axis]) < 0.03
    idx = np.where(sel)[0]
    pos = -np.ones(len(N), int); pos[idx] = np.arange(len(idx))
    ok = sel[fa[:, 0]] & sel[fa[:, 1]]
    a, b = pos[fa[ok, 0]], pos[fa[ok, 1]]
    n = len(idx)
    G = coo_matrix((np.ones(len(a)), (a, b)), shape=(n, n))
    _, lab = connected_components(G, directed=False)
    for L in np.unique(lab):
        f = idx[lab == L]
        if len(f) < 24: continue
        P = C[f][:, d]
        Nn = N[f][:, d]
        A = np.c_[2 * P, np.ones(len(P))]
        sol = np.linalg.lstsq(A, (P ** 2).sum(1), rcond=None)[0]
        ctr = sol[:2]
        r = np.sqrt(sol[2] + ctr @ ctr)
        res = np.abs(np.linalg.norm(P - ctr, axis=1) - r).max()
        if res > 0.3 or r > 40: continue
        inward = ((ctr - P) * Nn).sum(1).mean() > 0   # normals toward axis = hole
        ang = np.degrees(np.arctan2(P[:, 1] - ctr[1], P[:, 0] - ctr[0]))
        lo = C[f][:, axis].min(); hi = C[f][:, axis].max()
        print(f'axis {nm}: {"HOLE " if inward else "BOSS "} faces={len(f):5d} r={r:6.2f} (D={2*r:5.2f}) '
              f'centre({"XYZ"[d[0]]},{"XYZ"[d[1]]})=({ctr[0]:8.2f},{ctr[1]:8.2f}) '
              f'{nm} range {lo:7.2f}..{hi:7.2f} len={hi-lo:6.2f} ang_cover={len(np.unique(np.round(ang/10)))*10}deg')
