import sys, numpy as np, trimesh, pyvista as pv
S = sys.argv[2]
sc = trimesh.load(sys.argv[1])
T, g = sc.graph['NAUO1']
m = sc.geometry[g].copy(); m.apply_transform(T); m.apply_scale(1000.0)
p = pv.wrap(m)
cx, cy = -69.23, 208.32
def shot(mesh, pos, up, name, ps=None):
    pl = pv.Plotter(off_screen=True, window_size=(1000, 900))
    pl.add_mesh(mesh, color='#c0c8d0', show_edges=False, smooth_shading=False)
    pl.camera_position = [pos, (cx, cy, 98), up]
    pl.camera.parallel_projection = True
    pl.camera.parallel_scale = ps or 75
    pl.add_axes()
    pl.screenshot(f'{S}/{name}.png'); pl.close()
shot(p, (cx, cy, 600), (0, 1, 0), 'top')
shot(p, (cx - 600, cy, 98), (0, 0, 1), 'side_x')
shot(p, (cx, cy - 600, 98), (0, 0, 1), 'front_y')
iso = (cx - 300, cy - 300, 350)
pl = pv.Plotter(off_screen=True, window_size=(1000, 900)); pl.add_mesh(p, color='#c0c8d0'); pl.camera_position = [iso, (cx, cy, 98), (0, 0, 1)]; pl.add_axes(); pl.screenshot(f'{S}/iso.png'); pl.close()
# sections
c1 = p.clip(normal=(1, 0, 0), origin=(cx, cy, 98), crinkle=False)
shot(c1, (cx - 600, cy, 98), (0, 0, 1), 'sec_x')
c2 = p.clip(normal=(0, 1, 0), origin=(cx, 206.67, 98))
shot(c2, (cx, 206.67 - 600, 98), (0, 0, 1), 'sec_y')
