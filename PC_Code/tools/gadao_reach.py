import sys, numpy as np
from pathlib import Path; sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot import config as rc
from robot.kinematics import Robot
from robot import trajectory as tj
cfg = rc.load(); rob = Robot(cfg.params)
PITCH = np.radians(-90.0)
H = 120.5                         # chieu cao ga (mm) khi dat tren ban
OFF = np.array([73.35, 23.35, -26.65, -76.65])   # lech Y lo so voi tam cum ga (CAD, Y tang)
print('soft_min', np.degrees(cfg.soft_min), 'soft_max', np.degrees(cfg.soft_max), 'gen_max', np.degrees(cfg.gen_max), 'z_min', cfg.z_min)
def solve(p, q0=np.zeros(4)):
    return tj.ik_solver(cfg, rob, q0)(np.asarray(p, float), PITCH)
def holes(xc, yc, flip=False):
    s = -1 if flip else 1
    return [(xc, yc + s * o) for o in OFF]
def report(xc, yc, dz=(0, 60)):
    for k, (x, y) in enumerate(holes(xc, yc)):
        row = []
        for d in dz:
            q = solve((x, y, H + d))
            row.append('KHONG TOI' if q is None else np.round(np.degrees(q), 1).tolist())
        print(f'  lo {k+1}: x={x:7.2f} y={y:8.2f}  mieng z={H}: {row[0]}   tren +{dz[1]}: {row[1]}')
print('--- tam cum ga (450, 0)'); report(450, 0)
# ban do kha thi: tat ca 4 lo, o z = H va H+60
ok = {}
xs = np.arange(422.5, 477.6, 5.0); ys = np.arange(-98.0, 98.1, 7.0)
print('--- ban do (X: cot, Y: hang) 4=ca 4 lo toi duoc, so = so lo toi duoc')
print('      ' + ' '.join(f'{x:5.0f}' for x in xs))
for yc in ys[::-1]:
    row = []
    for xc in xs:
        n = sum(1 for (x, y) in holes(xc, yc) if solve((x, y, H)) is not None and solve((x, y, H + 60)) is not None)
        row.append(f'{n:5d}')
    print(f'{yc:6.0f} ' + ' '.join(row))
# xem tung ly do tai (450, 0) neu khong toi
for k, (x, y) in enumerate(holes(450, 0)):
    for s in rob.ik_all(cfg.from_world(np.array([x, y, H])), PITCH).items():
        (f, e), qd = s
        if qd is None: print('lo', k+1, (f, e), 'ngoai tam voi'); continue
        qj = cfg.dh_to_joint(qd)
        print('lo', k+1, (f, e), np.round(np.degrees(qj), 1), 'why:', cfg.why_not_soft(qj) or 'OK')
