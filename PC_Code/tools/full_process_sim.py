"""Mo phong TRUC QUAN ca quy trinh khoan tu dong tren robot (khong noi PLC that, khong co --real).

    python tools/full_process_sim.py                       # job mau, phoi (20,410,10), dao G3 dang gan
    python tools/full_process_sim.py --wp 0,420,0 --held0 -1 --speed 10
    python tools/full_process_sim.py --fault wrong_tool    # camera 1 bao sai -> quy trinh DUNG, khong co gi de phat
    python tools/full_process_sim.py --shot anh.png --at 0.4   # chup 1 khung hinh roi thoat (de kiem)

Thu tu: camera 2 tim phoi -> kiem trong vung -> lap ke hoach (nhom theo mui, 2-opt, kiem va cham) -> camera 1 tai moi diem thay dao
-> quy dao qua PLC GIA LAP -> mo cua so 3D (GUI mo phong that) phat lai: robot khoan tung lo, nha / nap dao, o tung diem chup camera
hien anh va tam dung. Cua so phu: dieu khien phat, anh camera 2 / camera 1, nhat ky buoc.
Tat ca la MO PHONG: anh la anh ve, PLC la PLC gia lap, thoi gian chi xap xi. Anh + nhat ky luu o PC_Code/logs/.
"""
import argparse
import os
import re
import sys
import time
from pathlib import Path

os.environ.setdefault('QT_API', 'pyside6')
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'plc_link'))

import numpy as np                                              # noqa: E402
import pyvista as pv                                            # noqa: E402
import trimesh                                                  # noqa: E402
import vtk                                                      # noqa: E402
from qtpy import QtCore, QtGui, QtWidgets                       # noqa: E402

import ptp_list as pt                                           # noqa: E402  (them Shared, PLC_Simulation vao sys.path)
import qd75_trajectory as qt                                    # noqa: E402
from robot import (auto_job, camera_check as cck, config as robot_config, drill_plan as dp, planner as pl,   # noqa: E402
                   sim_camera as sc,
                   tool_rack, vision_log as vlog, vision_work as vw, work_area as wa)
from robot.kinematics import Robot                              # noqa: E402

COLORS = ['#ef4444', '#f59e0b', '#22c55e', '#3b82f6']           # G1..G4 (giong tab VAN HANH)
TOOL_H, TOOL_R, TOOL_DZ = 30.0, 4.0, 5.0
SPEEDS = [1, 2, 5, 10, 20, 50]
PAUSE_SHOT_S = 1.6                                              # tam dung (giay thuc) o moi lan chup camera 1
MOVE_RE = re.compile(r'^L(\d+)\.')
TOOLCH_RE = re.compile(r'^(Nhả|Nạp) G(\d)')


# ------------------------------------------------------------------ du lieu ----
def segment_ends(moves, sim, drive):
    """Chi so khung (trong sim) ket thuc tung chuyen dong: khop xung cuoi cua move voi xung PLC gia lap, di tuan tu.
    Khong khop duoc (hiem) thi roi ve chia theo ty le thoi gian ke hoach. -> (mang chi so, so move khop duoc)."""
    puls, n = sim['pulses'], len(sim['pulses'])
    ends, cur, ok = [], 0, 0
    for m in moves:
        if m.tr is None:                                        # cho (dwell): khong co quy dao, ranh gioi = ranh gioi truoc
            ends.append(cur)
            ok += 1
            continue
        e = drive.to_pulse(m.tr.q[-1])
        d = np.abs(puls[cur:] - e).max(axis=1)
        hit = np.flatnonzero(d <= 3)
        if len(hit):
            cur += int(hit[0])
            ok += 1
        ends.append(cur)
    if ok < len(moves):
        cum = np.cumsum([m.T for m in moves])
        ends = np.minimum((cum / cum[-1] * (n - 1)).astype(int), n - 1).tolist()
    return np.array(ends, int), ok


def tool_states(plan, ends, n, held0):
    """held[j], occ[j] (bitmask) cho tung khung: nha / nap dao xay ra o cuoi chuyen dong 'xuong cam' (move thu 2 cua cum thay dao)."""
    held = np.full(n, held0, int)
    occ = np.full(n, 0b1111 & ~((1 << held0) if held0 >= 0 else 0), int)
    for ev in plan.events:
        if ev['stage'] not in ('post_release', 'post_load'):
            continue
        mi = max(ev['move_idx'] - 1, 0)                         # post_*: move_idx = 'len cho' (cuoi cum) -> 'xuong cam' la move truoc
        j = int(ends[mi]) + 1
        if ev['stage'] == 'post_release':
            held[j:] = -1
            occ[j:] |= 1 << ev['k']
        else:
            held[j:] = ev['k']
            occ[j:] &= ~(1 << ev['k'])
    return held, occ


def shot_frames(plan, ends):
    """[(khung, nhan, stage, k)] cho camera 1: chup xong chuyen dong move_idx."""
    out = []
    for ev in plan.events:
        out.append((int(ends[min(ev['move_idx'], len(ends) - 1)]), ev['stage'], ev['k']))
    return out


def build(args):
    cfg = robot_config.load()
    planner = pl.Planner(cfg, Robot(cfg.params), override=args.override)
    job = dp.load_job(args.job)
    x, y, th = (float(s) for s in args.wp.split(','))
    log = vlog.RunLog('fullsim')
    print(f'Job {job.name}: {len(job.holes)} lo. Nhat ky + anh: {log.dir}')
    res = auto_job.run(job, auto_job.SimState(x, y, th, args.held0, args.fault), planner, log, cfg=cfg,
                       use_collision=not args.no_collision, check_tools=True)
    for name, why in (res.plan.skipped if res.plan else []):
        print(f'BO QUA {name}: {why}')
    if res.status != 'ok':
        print(f'\nDUNG TAI "{res.stage}": {res.reason}')
        for i, p in enumerate(res.proposals, 1):
            print(f'  De xuat {i}) {p}')
        print('Quy trinh dung o day nen khong co quy dao de phat.')
        sys.exit(2)
    drive = qt.load_drive()
    print('Dua ke hoach qua PLC GIA LAP ...')
    sim = pt.simulate(drive, res.plan.moves, 'st', log=lambda *s: None)
    ends, ok = segment_ends(res.plan.moves, sim, drive)
    print(f'XONG: {sim["n"]} chuyen dong, {sim["T"]:.0f} s (PLC gia lap); khop ranh gioi {ok}/{len(res.plan.moves)} chuyen dong')
    return cfg, planner, job, res, sim, ends, log


# ------------------------------------------------------------------ cua so ----
def _ascii(s):
    """Bo dau tieng Viet cho chu ve trong 3D (font VTK)."""
    import unicodedata
    return unicodedata.normalize('NFD', s.replace('đ', 'd').replace('Đ', 'D')).encode('ascii', 'ignore').decode()


def _pix(path, w, h=250):
    pm = QtGui.QPixmap(str(path))
    return pm.scaled(w, h, QtCore.Qt.KeepAspectRatio, QtCore.Qt.SmoothTransformation) if not pm.isNull() else pm


class Player(QtCore.QObject):
    def __init__(self, win, cfg, planner, job, res, sim, ends, log, args):
        super().__init__(win)
        self.win, self.cfg, self.planner, self.job, self.res, self.sim, self.ends, self.log = win, cfg, planner, job, res, sim, ends, log
        self.plan = res.plan
        self.n = len(sim['t'])
        self.t = sim['t'] - sim['t'][0]
        self.held, self.occ = tool_states(self.plan, ends, self.n, args.held0)
        self.shots = shot_frames(self.plan, ends)
        self.shot_i = 0
        self.events = log.read()
        self.c1 = [e for e in self.events if e['kind'] == 'camera1_shot']
        self.c2 = next((e for e in self.events if e['kind'] == 'camera2_shot'), None)
        self.moves = self.plan.moves
        self.hole_rng = {}                                   # idx lo -> (move dau, move cuoi)
        for i, m in enumerate(self.moves):
            g = MOVE_RE.match(m.name)
            if g:
                a, b = self.hole_rng.get(int(g.group(1)), (i, i))
                self.hole_rng[int(g.group(1))] = (a, i)
        self.hole_by = {h.idx: h for h in job.holes}
        self.rc = tool_rack.load_cfg()
        self.mouths = tool_rack.hole_mouths(self.rc)
        self.play = None
        self.pause_until = 0.0
        self.j = 0
        self._scene()
        self._cam_views()
        self._panel(args)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.show_frame(0)
        if self.c2:
            self.lbl_c2.setPixmap(_pix(log.dir / self.c2['image'], 380, 270))
            self.lbl_c2_t.setText(f'Camera 2 (đầu quy trình): tìm được phôi ({self.c2["x"]:.1f}, {self.c2["y"]:.1f}) '
                                  f'θ={self.c2["theta"]:.1f}°, sai lệch so với thật {self.c2["err_mm"]:.2f} mm')

    # ---- 3D ----
    def _add(self, name, mesh, **kw):
        pl_ = self.win.plotter
        pl_.subplot(0)
        a = pl_.add_mesh(mesh, name=name, pickable=False, reset_camera=False, **kw)
        for idx in (1, 2, 3):
            pl_.subplot(idx)
            pl_.add_actor(a, reset_camera=False)
        pl_.subplot(0)
        return a

    def _scene(self):
        w, cfg = self.win, self.cfg
        pose = self.res.work
        wp = vw.load_workpiece()
        z_top = wa.load_cfg().fixture_h
        L, Wd, Th = wp.length, wp.width, wp.thickness
        uv = np.array([[-L / 2, -Wd / 2], [L / 2, -Wd / 2], [L / 2, Wd / 2], [-L / 2, Wd / 2]])
        xy = vw.holes_to_world(uv, pose)
        top = np.c_[xy, np.full(4, z_top)]
        bot = np.c_[xy, np.full(4, z_top - Th)]
        pts = cfg.from_world(np.vstack([top, bot]))
        faces = np.array([4, 0, 1, 2, 3, 4, 4, 5, 6, 7, 4, 0, 1, 5, 4, 4, 1, 2, 6, 5, 4, 2, 3, 7, 6, 4, 3, 0, 4, 7])
        self._add('fp_work', pv.PolyData(pts, faces), color='#d6b98c', smooth_shading=False, show_edges=True, edge_color='#7c5e2f')
        self.hole_actors = {}
        for h in self.job.holes:
            if h.idx not in self.hole_rng:
                continue                                       # lo bi bo qua (khong khoan): khong ve
            c = cfg.from_world(np.array([h.xy[0], h.xy[1], z_top + 0.4]))
            cyl = pv.Cylinder(center=c, direction=(0, 0, 1), radius=max(h.d, 2.0) * 0.9, height=0.8)
            self.hole_actors[h.idx] = self._add(f'fp_hole{h.idx}', cyl, color=COLORS[h.tool])
        self.slot_actors = []
        for k in range(4):
            c = cfg.from_world(self.mouths[k] + np.array([0.0, 0.0, TOOL_DZ]))
            self.slot_actors.append(self._add(f'fp_slot{k}', pv.Cylinder(center=c, direction=(0, 0, 1), radius=TOOL_R, height=TOOL_H),
                                              color=COLORS[k]))
        self.held_actor = self._add('fp_held', pv.Cylinder(center=(0, 0, 0), direction=(0, 0, 1), radius=TOOL_R, height=TOOL_H),
                                    color=COLORS[0])
        c = cfg.from_world(np.array([pose.x, pose.y, z_top]))
        ren = w.plotter.renderers[0]
        cam = ren.GetActiveCamera()
        cam.SetFocalPoint(*(c * 0.55))                         # nhin ve phoi va robot (nghieng tu tren xuong)
        cam.SetPosition(*(c * 0.55 + np.array([-1000.0, -1000.0, 1050.0])))
        cam.SetViewUp(0, 0, 1)
        ren.ResetCameraClippingRange()
        self.txt = w.plotter.add_text('', name='fp_txt', position='lower_right', font_size=10, color='black')
        w.plotter.render()

    # ---- khung nhin camera truc tiep (2 khung phu cua cua so 3D) ----
    def _cam_views(self):
        """Doi 2 khung hinh chieu (XY, XZ) thanh khung nhin TRUC TIEP tu camera 2 va camera 1: phoi canh, cung vi tri / huong / goc nhin
        doc nhu anh mo phong (sim_camera). Mau la mau cua canh 3D (anh xam de nhan dang van o bang ben phai). Khong luu cai dat an / hien."""
        w, cfg = self.win, self.cfg
        self.cams = {}
        c2, c1 = cck.load_work_cfg(), cck.load_cfg()
        if c2 is not None:
            self.cams[1] = ('CAMERA 2 - vung khoan (nhin truc tiep)', sc.Camera(c2))
        if c1.enabled:
            self.cams[2] = ('CAMERA 1 - gia dao (nhin truc tiep)', sc.Camera(c1))
        for idx in (1, 2, 3):
            w.view_vis[idx] = idx in self.cams
        w.proj_x = 0.56
        pl_ = w.plotter
        for idx, (title, _) in self.cams.items():
            ren = pl_.renderers[idx]
            for name, a in list(ren.actors.items()):              # bo luoi / truc / so do / tieu de cua hinh chieu cu
                if name.startswith(('grid', 'ax', 'tick')) or isinstance(a, (vtk.vtkCornerAnnotation, vtk.vtkTextActor)):
                    a.SetVisibility(False)
            pl_.subplot(idx)
            pl_.add_text(title, position='upper_left', font_size=9, color='#1e3a8a', name=f'fp_camtitle{idx}')
            pl_.set_background('#e8edf5')
        pl_.subplot(0)
        self.flip = vtk.vtkTransform()
        self.flip.Scale(-1.0, 1.0, 1.0)                          # he CAD la anh guong cua he THUC (lat Y) -> lat ngang anh lai
        self._size = None
        self._apply_cam_views()

    def _frame_actor(self, ren):
        """Khung chu nhat 2D (toa do chuan hoa cua khung nhin) danh dau dung bien anh camera 60 x 45 do."""
        pts = vtk.vtkPoints()
        pts.SetNumberOfPoints(4)
        poly = vtk.vtkPolyData()
        poly.SetPoints(pts)
        ln = vtk.vtkCellArray()
        ln.InsertNextCell(5, [0, 1, 2, 3, 0])
        poly.SetLines(ln)
        co = vtk.vtkCoordinate()
        co.SetCoordinateSystemToNormalizedViewport()
        m = vtk.vtkPolyDataMapper2D()
        m.SetInputData(poly)
        m.SetTransformCoordinate(co)
        a = vtk.vtkActor2D()
        a.SetMapper(m)
        a.GetProperty().SetColor(0.86, 0.15, 0.15)
        a.GetProperty().SetLineWidth(2.0)
        ren.AddViewProp(a)
        return pts, poly

    def _apply_cam_views(self):
        """Dat camera VTK cua khung phu = camera mo phong (vi tri, huong, goc nhin). Khung phu lap day o cua no; goc nhin chon sao cho
        TOAN BO anh 60 x 45 do nam trong khung, phan du hien them xung quanh, khung do = bien anh that. Goi lai moi khung hinh (re)."""
        w, cfg = self.win, self.cfg
        pl_ = w.plotter
        W, H = pl_.ren_win.GetSize()
        if W < 50 or H < 50:
            return
        xs = w.proj_x
        pl_.renderers[0].SetViewport(0, 0, xs, 1)
        n = max(len(self.cams), 1)
        F = np.array([1.0, cfg.y_sign, 1.0])
        if not hasattr(self, 'frames'):
            self.frames = {idx: self._frame_actor(pl_.renderers[idx]) for idx in self.cams}
        for k, (idx, (_, cam)) in enumerate(sorted(self.cams.items())):
            ren = pl_.renderers[idx]
            ren.SetViewport(xs, 1 - (k + 1) / n, 1, 1 - k / n)
            ren.SetDraw(True)
            a_img = cam.K.W / cam.K.H
            a_vp = ((1 - xs) * W) / (H / n)
            vc = ren.GetActiveCamera()
            vc.SetParallelProjection(False)
            O = cfg.from_world(cam.O)
            vc.SetPosition(*O)
            vc.SetFocalPoint(*(O + F * cam.f * 500.0))
            vc.SetViewUp(*(F * cam.up))
            tv = (cam.K.H / 2) / cam.K.fy                        # tan(nua goc doc) cua anh
            th = (cam.K.W / 2) / cam.K.fx
            if a_vp >= a_img:                                     # khung rong hon anh: khop chieu doc, du hai ben
                vc.SetViewAngle(float(np.degrees(2 * np.arctan(tv * 1.04))))
                fw, fh = a_img / a_vp / 1.04, 1 / 1.04
            else:                                                 # khung hep hon: khop chieu ngang, du tren duoi
                vc.SetViewAngle(float(np.degrees(2 * np.arctan(th * 1.04 / a_vp))))
                fw, fh = 1 / 1.04, a_vp / a_img / 1.04
            vc.SetClippingRange(5.0, 6000.0)
            if cfg.y_sign < 0:
                vc.SetUserTransform(self.flip)
            ren.camera_set = True
            pts, poly = self.frames[idx]
            x0, x1, y0, y1 = (1 - fw) / 2, (1 + fw) / 2, (1 - fh) / 2, (1 + fh) / 2
            for i_, (x_, y_) in enumerate(((x0, y0), (x1, y0), (x1, y1), (x0, y1))):
                pts.SetPoint(i_, x_, y_, 0.0)
            pts.Modified()
            poly.Modified()
        for idx in (1, 2, 3):
            if idx not in self.cams:
                pl_.renderers[idx].SetDraw(False)

    # ---- bang dieu khien ----
    def _panel(self, args):
        p = self.panel = QtWidgets.QWidget()
        p.setWindowTitle('Mô phỏng quy trình khoan tự động (giả lập)')
        scr = QtWidgets.QApplication.primaryScreen().availableGeometry()
        p.resize(420, min(scr.height() - 40, 1000))
        g = QtWidgets.QVBoxLayout(p)
        g.setSpacing(4)
        t = QtWidgets.QLabel(f'<b>{self.job.name}</b> · {len(self.hole_rng)}/{len(self.job.holes)} lỗ sẽ khoan · '
                             f'{self.plan.tool_changes} lần thay khoan · ~{self.sim["T"]:.0f} s (PLC giả lập)')
        t.setWordWrap(True)
        g.addWidget(t)
        self.lbl_c2_t = QtWidgets.QLabel('')
        self.lbl_c2_t.setWordWrap(True)
        self.lbl_c2 = QtWidgets.QLabel()
        self.lbl_c2.setFixedHeight(275)
        self.lbl_c2.setAlignment(QtCore.Qt.AlignCenter)
        self.lbl_c2.setStyleSheet('background: #1f2937')
        g.addWidget(self.lbl_c2_t)
        g.addWidget(self.lbl_c2)
        self.lbl_c1_t = QtWidgets.QLabel('Camera 1: chưa chụp (chụp khi tới điểm chờ trước / sau mỗi lần nhả / nạp dao)')
        self.lbl_c1_t.setWordWrap(True)
        self.lbl_c1 = QtWidgets.QLabel('(ảnh camera 1 hiện ở lần chụp đầu tiên)')
        self.lbl_c1.setFixedHeight(275)
        self.lbl_c1.setAlignment(QtCore.Qt.AlignCenter)
        self.lbl_c1.setStyleSheet('background: #1f2937; color: #cbd5e1')
        g.addWidget(self.lbl_c1_t)
        g.addWidget(self.lbl_c1)
        self.lbl_step = QtWidgets.QLabel('')
        self.lbl_step.setWordWrap(True)
        self.lbl_step.setStyleSheet('font-size: 13px; font-weight: bold')
        self.lbl_tool = QtWidgets.QLabel('')
        self.lbl_holes = QtWidgets.QLabel('')
        self.lbl_time = QtWidgets.QLabel('')
        for x in (self.lbl_step, self.lbl_tool, self.lbl_holes, self.lbl_time):
            g.addWidget(x)
        row = QtWidgets.QHBoxLayout()
        self.b_play = QtWidgets.QPushButton('▶ Phát')
        self.b_play.clicked.connect(self.toggle)
        self.cb = QtWidgets.QComboBox()
        for s_ in SPEEDS:
            self.cb.addItem(f'×{s_}', s_)
        self.cb.setCurrentIndex(SPEEDS.index(args.speed) if args.speed in SPEEDS else 3)
        self.b_prev = QtWidgets.QPushButton('⏮ Về đầu')
        self.b_prev.clicked.connect(lambda: self.seek(0))
        for x in (self.b_play, self.cb, self.b_prev):
            row.addWidget(x)
        g.addLayout(row)
        self.sl = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.sl.setRange(0, self.n - 1)
        self.sl.valueChanged.connect(self._scrub)
        g.addWidget(self.sl)
        self.chk_pause = QtWidgets.QCheckBox('Tạm dừng ở mỗi lần chụp camera 1')
        self.chk_pause.setChecked(True)
        g.addWidget(self.chk_pause)
        self.log_view = QtWidgets.QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setStyleSheet('font-size: 10px')
        self.log_view.setMinimumHeight(90)
        g.addWidget(self.log_view, 1)
        self.log_view.setPlainText('Thứ tự khoan: ' + ', '.join(f'L{i}' for i, _ in self.plan.order) + '\n'
                                   + f'Nhóm theo mũi: {[(f"G{t_ + 1}", ids) for t_, ids in self.plan.groups]}\n'
                                   + f'Mô hình chọn thứ tự: {self.plan.est_s:.0f} s so với {self.plan.naive_s:.0f} s nếu khoan theo file\n'
                                   + f'Nhật ký + ảnh: {self.log.dir}')
        p.show()
        p.move(scr.right() - p.width() - 8, scr.top() + 30)

    # ---- phat ----
    def seg(self, j):
        return min(int(np.searchsorted(self.ends, j)), len(self.moves) - 1)

    def _describe(self, m):
        g = MOVE_RE.match(m.name)
        if g:
            h = self.hole_by[int(g.group(1))]
            return f'Khoan lỗ {h.idx} (Ø{h.d:g}, mũi G{h.tool + 1}): {m.name.split(" ", 1)[1] if " " in m.name else m.name}'
        g = TOOLCH_RE.match(m.name)
        if g:
            return f'{"Nhả mũi vào lỗ gá" if g.group(1) == "Nhả" else "Nạp mũi từ lỗ gá"} G{g.group(2)}: {m.name.split(" ", 1)[1]}'
        return m.name

    def show_frame(self, j):
        self.j = j
        w, cfg = self.win, self.cfg
        q = self.sim['q'][j]
        for rw, v in zip(w.fk_rows, np.degrees(q)):
            rw.set(v)
        self._apply_cam_views()                                 # (GUI co the da dat lai goc nhin / bo cuc)
        w.apply(cfg.joint_to_dh(q), target=None)
        held, occ, si = int(self.held[j]), int(self.occ[j]), self.seg(j)
        for k, a in enumerate(self.slot_actors):
            a.SetVisibility(bool(occ >> k & 1))
        self.held_actor.SetVisibility(held >= 0)
        if held >= 0:
            self.held_actor.GetProperty().SetColor(*pv.Color(COLORS[held]).float_rgb)
            d = cck.tool_dir(self.planner.robot, cfg, q)
            M = trimesh.geometry.align_vectors([0.0, 0.0, 1.0], d)
            M[:3, 3] = cfg.from_world(self.planner.tip(q)) + d * (TOOL_H / 2)
            vm = vtk.vtkMatrix4x4()
            for r_ in range(4):
                for c_ in range(4):
                    vm.SetElement(r_, c_, float(M[r_, c_]))
            self.held_actor.SetUserMatrix(vm)
        done = 0
        for idx, a in self.hole_actors.items():
            m0, m1 = self.hole_rng[idx]
            if si > m1 or (si == m1 and j >= self.ends[m1]):
                a.GetProperty().SetColor(0.07, 0.07, 0.07)
                done += 1
            elif si >= m0:
                a.GetProperty().SetColor(1.0, 1.0, 0.2)
            else:
                a.GetProperty().SetColor(*pv.Color(COLORS[self.hole_by[idx].tool]).float_rgb)
        desc = self._describe(self.moves[si])
        self.txt.SetText(1, _ascii(desc))
        self.lbl_step.setText(f'Bước {si + 1}/{len(self.moves)}: {desc}')
        self.lbl_tool.setText('Mũi khoan trên spindle: ' + (f'<span style="color:{COLORS[held]}">●</span> G{held + 1}' if held >= 0 else 'trống')
                              + ' · Lỗ gá: ' + ' '.join(f'<span style="color:{COLORS[k]}">{"●" if occ >> k & 1 else "○"}</span>G{k + 1}'
                                                      for k in range(4)))
        self.lbl_holes.setText(f'Đã khoan {done}/{len(self.hole_actors)} lỗ')
        self.lbl_time.setText(f't = {self.t[j]:.1f} / {self.t[-1]:.1f} s (xấp xỉ)')
        self.sl.blockSignals(True)
        self.sl.setValue(j)
        self.sl.blockSignals(False)
        w.plotter.render()

    def _show_shot(self, i):
        fr, stage, k = self.shots[i]
        e = self.c1[i] if i < len(self.c1) else None
        if e:
            self.lbl_c1.setPixmap(_pix(self.log.dir / e['image'], 380, 270))
            self.lbl_c1_t.setText(f'Camera 1 – {cck.STAGES[stage]} G{k + 1}: đo Ø{e["diameter_mm"]:.2f} mm · '
                                  + ('KHỚP trạng thái mong đợi' if e['ok'] else 'SAI: ' + '; '.join(e['bad'])))
            self.log_view.appendPlainText(f't={self.t[fr]:.0f}s camera 1 {cck.STAGES[stage]} G{k + 1}: Ø{e["diameter_mm"]:.2f} mm '
                                          + ('khớp' if e['ok'] else 'SAI'))

    def toggle(self):
        if self.play:
            self.stop()
            return
        j0 = self.j if self.j < self.n - 1 else 0
        self.shot_i = sum(1 for s in self.shots if s[0] < j0)
        self.play = dict(t0=time.perf_counter(), ts=self.t[j0])
        self.b_play.setText('■ Dừng')
        self.timer.start(33)

    def stop(self):
        self.timer.stop()
        self.play = None
        self.b_play.setText('▶ Phát')

    def seek(self, j):
        was = self.play is not None
        self.stop()
        self.show_frame(int(j))
        self.shot_i = sum(1 for s in self.shots if s[0] < j)
        if was:
            self.toggle()

    def _scrub(self, j):
        if not self.play:
            self.show_frame(int(j))
            self.shot_i = sum(1 for s in self.shots if s[0] < j)

    def _tick(self):
        if not self.play:
            return
        now = time.perf_counter()
        if now < self.pause_until:                              # dang tam dung de xem anh: doi dong ho phat
            self.play['t0'] += 0.033
            return
        tp = self.play['ts'] + (now - self.play['t0']) * self.cb.currentData()
        j = min(int(np.searchsorted(self.t, tp)), self.n - 1)
        while self.shot_i < len(self.shots) and self.shots[self.shot_i][0] <= j:
            if self.chk_pause.isChecked():
                j = self.shots[self.shot_i][0]
                self.pause_until = now + PAUSE_SHOT_S
                self.play['ts'], self.play['t0'] = self.t[j], now
            self._show_shot(self.shot_i)
            self.shot_i += 1
            break
        self.show_frame(j)
        if j >= self.n - 1:
            self.stop()
            self.log_view.appendPlainText('--- Xong quy trình (giả lập) ---')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--job', default='sample_plate.json')
    ap.add_argument('--wp', default='20,410,10', help='tu the THAT cua phoi trong mo phong: x,y,theta_do')
    ap.add_argument('--held0', type=int, default=2, help='mui dang gan luc dau: -1 trong, 0..3 = G1..G4')
    ap.add_argument('--fault', default='none', choices=['none', 'release_fail', 'load_fail', 'new_empty', 'wrong_tool'])
    ap.add_argument('--override', type=float, default=0.35)
    ap.add_argument('--no-collision', action='store_true')
    ap.add_argument('--speed', type=int, default=10, help='toc do phat: ' + ', '.join(map(str, SPEEDS)))
    ap.add_argument('--no-autoplay', action='store_true')
    ap.add_argument('--autoquit', type=float, metavar='GIAY', help='kiem: phat roi tu thoat sau N giay, in khung da toi')
    ap.add_argument('--shot', metavar='FILE', help='chup 1 khung hinh (cua so 3D + bang dieu khien) roi thoat')
    ap.add_argument('--at', type=float, default=0.5, help='--shot: vi tri 0..1 trong quy trinh')
    args = ap.parse_args()

    data = build(args)                                          # tinh toan nang truoc, roi moi mo cua so
    from gui.main_window import MainWindow
    from main import ensure_assets
    app = QtWidgets.QApplication(sys.argv)
    win = MainWindow(ensure_assets(app))
    scr = QtWidgets.QApplication.primaryScreen().availableGeometry()
    win.showNormal()
    win.setGeometry(scr.x(), scr.y(), scr.width() - 440, scr.height())
    win.split.setSizes([scr.width() - 440, 0])                   # an bang dieu khien cua GUI (khong can khi xem quy trinh)
    win.show()
    player = Player(win, *data[0:2], data[2], data[3], data[4], data[5], data[6], args)
    win._fp_player = player                                     # giu tham chieu

    if args.shot:
        def shot():
            j = int(args.at * (player.n - 1))
            player.show_frame(j)
            player._show_shot(max(sum(1 for s in player.shots if s[0] <= j) - 1, 0))
            win.plotter.render()
            win.grab().save(args.shot)
            player.panel.grab().save(args.shot.rsplit('.', 1)[0] + '_panel.png')
            print(f'Da chup khung {j}/{player.n - 1} -> {args.shot}')
            app.quit()
        QtCore.QTimer.singleShot(1500, shot)
    elif args.autoquit:
        QtCore.QTimer.singleShot(1000, player.toggle)

        def bye():
            print(f'Phat {args.autoquit:g} s thuc (x{args.speed}) -> khung {player.j}/{player.n - 1}, buoc {player.seg(player.j) + 1}/{len(player.moves)}, '
                  f'camera 1 da hien {player.shot_i}/{len(player.shots)} lan')
            app.quit()
        QtCore.QTimer.singleShot(int(args.autoquit * 1000), bye)
    elif not args.no_autoplay:
        QtCore.QTimer.singleShot(1500, player.toggle)
    app.exec()


if __name__ == '__main__':
    main()
