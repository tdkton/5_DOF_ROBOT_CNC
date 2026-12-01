import sys, numpy as np, trimesh
sc = trimesh.load(sys.argv[1]); T, g = sc.graph['NAUO1']
m = sc.geometry[g].copy(); m.apply_transform(T); m.apply_scale(1000.0)
cx, cy = -69.23, 206.67
v = m.vertices; r = np.hypot(v[:, 0] - cx, v[:, 1] - cy)
near = r < 16
print('vertices within r<16 of hole axis: z levels'); print(np.unique(np.round(v[near, 2], 1)))
for z0, z1 in ((156.8, 158.3), (155.2, 156.8), (140, 155.2), (100, 140)):
    s = (v[:, 2] >= z0) & (v[:, 2] <= z1) & (r < 40)
    if s.any(): print(f'z {z0}-{z1}: radii present', np.unique(np.round(r[s], 0))[:25])
# faces facing up/down near axis
N, C = m.face_normals, m.triangles_center
rc = np.hypot(C[:, 0] - cx, C[:, 1] - cy)
for nz, name in ((1, 'up'), (-1, 'down')):
    f = (N[:, 2] * nz > 0.99) & (rc < 33)
    zs = np.round(C[f, 2], 1)
    for z in np.unique(zs):
        rr = rc[f][zs == z]; print(name, 'z', z, 'r range', round(rr.min(), 1), round(rr.max(), 1), 'n', len(rr))
