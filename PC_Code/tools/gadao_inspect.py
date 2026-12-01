import sys, numpy as np, trimesh, cascadio
from pathlib import Path
step = Path(sys.argv[1]); out = Path(sys.argv[2])
cascadio.step_to_glb(str(step), str(out), tol_linear=0.05, tol_angular=0.3)
sc = trimesh.load(out)
print('nodes geometry:', list(sc.graph.nodes_geometry))
allm = []
for node in sc.graph.nodes_geometry:
    T, g = sc.graph[node]
    m = sc.geometry[g].copy(); m.apply_transform(T); m.apply_scale(1000.0)
    allm.append((node, m))
    print(node, g, 'faces', len(m.faces), 'bounds(mm)\n', np.round(m.bounds, 2), 'size', np.round(m.extents, 2))
tot = trimesh.util.concatenate([m for _, m in allm])
print('TOTAL bounds', np.round(tot.bounds, 2), 'size', np.round(tot.extents, 2))
