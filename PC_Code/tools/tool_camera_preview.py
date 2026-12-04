"""Chuoi: thay dao Gx -> kiem tra mui khoan tai camera -> ve home. Mac dinh GIA LAP (khong noi PLC).
Them --real --confirm-home (2026-11-30, theo yeu cau nguoi dung) moi noi PLC THAT: chay thu gia lap truoc, ghi XEM TRUOC,
hoi XAC NHAN, STOP / Esc de huy va ve home. Chua chay thu tren may that.

Giong tab VAN HANH (gui/operate.py) nhung chay tu dong lenh, di qua PLC GIA LAP (FakeLink) nhu ptp_list.py.
Doan toi camera BO rang buoc [generation_limits] (q4 <= 80) co chu y, chi trong thao tac kiem camera (nguoi dung chon
2026-11-29); config.ini khong doi. Gioi han mem, q3 + q4, vuon ra sau, z_min van duoc kiem (camera_check.relaxed_issue).
May that: neu QD75 con bac B (+-45 do) se CHAN tu the camera (J1 ~114, q4 ~151); thiet bi duoc bao da bac D (2026-11-30, chua kiem Pr.12/13/15/Pr.8).
--real: override <= override_max, khong co --allow-fast, dung neu xung vuot Pr.12/13 bac D.

Vi du (PowerShell, tu thu muc PC_Code):
    .\\.venv\\Scripts\\python.exe tools\\tool_camera_preview.py                       # nap G2, camera (PTP), ve home
    .\\.venv\\Scripts\\python.exe tools\\tool_camera_preview.py --old 2 --new 3        # nha G2, nap G3, camera
    .\\.venv\\Scripts\\python.exe tools\\tool_camera_preview.py --camera-mode line     # toi diem truoc camera roi tinh tien vao
    .\\.venv\\Scripts\\python.exe tools\\tool_camera_preview.py --publish --clearance  # ghi file cho tab XEM TRUOC + do khe ho mesh (cham)

Thoi gian quay (dwell) nha / nap dao va chup camera la thoi gian cho (PLC khong dieu khien spindle va camera).
Khong kiem va cham mesh toan robot - ga dao (docs/ga_dao.md); khe ho camera chi do tren mo hinh hop / mesh mau thua.
"""
import argparse
import sys
from pathlib import Path

import numpy as np

PC = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PC))
sys.path.insert(0, str(PC / "plc_link"))
import ptp_list as pL                                       # noqa: E402  (them plc_link, PLC_Simulation, Shared vao sys.path)
import qd75_trajectory as qt                                # noqa: E402
from robot import camera_check as cam                       # noqa: E402
from robot import config as robot_config                    # noqa: E402
from robot import planner as pl                             # noqa: E402
from robot import tool_change as tc                         # noqa: E402
from robot import tool_rack                                 # noqa: E402
from robot.kinematics import Robot                          # noqa: E402
from robot.planner import Move                              # noqa: E402

CLEAR_WARN = 50.0       # mm, nguong canh bao khe ho robot - camera (giong gui/operate.py)


def relax_check(P, m):
    """Thay m.problems cua doan camera bang kiem tra BO [generation_limits] (giong operate._relax_check)."""
    cfg = P.cfg
    probs = []
    idx = np.unique(np.append(np.arange(0, len(m.tr.t), 8), len(m.tr.t) - 1))
    for i in idx:
        why = cam.relaxed_issue(cfg, m.tr.q[i])
        if why:
            probs.append(f"t = {m.tr.t[i]:.2f} s: {why} ({np.round(np.degrees(m.tr.q[i]), 1)} do)")
            break
    z = min(P.tip(m.tr.q[i])[2] for i in idx[::5])
    if z < cfg.z_min - 1e-6:
        probs.append(f"mui dao xuong z = {z:.1f} mm < z_min {cfg.z_min:g} mm")
    m.problems = probs
    return m


def go_home_relaxed(link, P):
    """Sau STOP: doc Md.20, lap PTP ve 0 bo [generation_limits] (tu the camera q4 > 80 se bi plc_job.go_home tu choi), chay."""
    pos = link.settle()
    print(f"  Vi tri sau STOP (xung, khop J1..J4): {[int(x) for x in pos]}, (do) "
          f"{[round(float(x), 2) for x in np.degrees(link.drive.to_rad(pos))]}")
    if np.abs(pos).max() <= 50:
        print("  Da o home (trong dung sai), khong can chay ve.")
        return False
    m = relax_check(P, P.ptp_q(link.drive.to_rad(pos), np.zeros(4), "Ve home sau STOP", vibration=False))
    if m.problems:
        raise pL.pj.JobError("Khong lap duoc duong ve home an toan: " + " | ".join(m.problems))
    link.reset()
    r = link.run_move(m.tr, log=print)
    print(f"  Ve home xong: {r['T']:.1f} s, lech xung cuoi {r['err'].max():.0f}")
    return True


def build(P, a):
    """-> (moves, cam_moves, qc, info). old/new: 0 = khong co, 1..4 = G1..G4."""
    cfg = P.cfg
    rc = tool_rack.load_cfg()
    cc = tc.ChangeCfg(a.cho, a.gap, a.dwell)
    cho, cam_in = tc.standby_insert(rc, cc)
    camc = cam.load_cfg()
    if a.tip_z is not None:
        camc.tip_z = a.tip_z
    if a.cam_dwell is not None:
        camc.dwell = a.cam_dwell
    home_q = np.zeros(4)
    moves, cam_moves = [], []
    q = home_q.copy()
    old, new = a.old - 1, a.new - 1                      # -1 = khong co

    def add(m):
        nonlocal q
        moves.append(m)
        if m.tr is not None:
            q = m.tr.q[-1]
        return m

    def go(kind, p, name):
        return add(P.line(q, p, name) if kind == "line" else P.ptp(q, p, name))

    def wait(name, s):
        if s > 0:
            add(Move(name, "cho", wait=float(s)))

    mv = "line" if a.change_mode == "line" else "ptp"
    if not a.no_change:
        if old >= 0:
            go(mv, cho[old], f"Home -> cho G{old + 1}")
            go("line", cam_in[old], f"Xuong lo G{old + 1}")
            wait(f"Quay NGUOC nha dao vao G{old + 1}", cc.dwell)
            go("line", cho[old], f"Len khoi G{old + 1}")
            go(mv, cho[new], f"Cho G{old + 1} -> cho G{new + 1}")
        else:
            go(mv, cho[new], f"Home -> cho G{new + 1}")
        go("line", cam_in[new], f"Xuong lo G{new + 1}")
        wait(f"Quay THUAN nap dao G{new + 1}", cc.dwell)
        go("line", cho[new], f"Len khoi G{new + 1}")

    qc = None
    if not a.no_camera:
        sols = cam.check_solutions(cfg, P.robot, camc)
        if not sols:
            raise ValueError("mui nam ngang khong toi duoc diem chup (ngoai gioi han mem); thu doi --tip-z")
        if np.abs(q).max() > 1e-6:                       # vua thay dao: ve home roi moi di kiem tra (giong tab VAN HANH)
            add(P.ptp_q(q, home_q, "Ve home truoc khi kiem camera (PTP)", vibration=False))
        cand = [P.ptp_q(q, s, "cam", vibration=True) for s in sols]
        qc, m = sols[int(np.argmin([x.T for x in cand]))], None
        if a.camera_mode == "line":
            ps, qs = cam.stage_point(P, camc, qc)
            seq = [P.ptp_q(q, qs, "Toi diem truoc camera (PTP)", vibration=True)]
            for m in seq:
                cam_moves.append(add(relax_check(P, m)))
            m = cam.relaxed_line(P, qs, cam.tip_pose(camc), 0.0, "Tinh tien vao diem chup (thang)")
            cam_moves.append(add(relax_check(P, m)))
            wait("Camera chup kiem tra mui khoan", camc.dwell)
            m = cam.relaxed_line(P, qc, ps, 0.0, "Ra diem truoc camera (thang)")
            cam_moves.append(add(relax_check(P, m)))
        else:
            m = P.ptp_q(q, qc, "Toi camera (PTP, mui nam ngang)", vibration=True)
            cam_moves.append(add(relax_check(P, m)))
            wait("Camera chup kiem tra mui khoan", camc.dwell)
        m = P.ptp_q(q, home_q, "Camera -> home (PTP)", vibration=False)
        cam_moves.append(add(relax_check(P, m)))
    elif np.abs(q).max() > 1e-6:
        add(P.ptp_q(q, home_q, "Ve home (PTP)", vibration=False))
    return moves, cam_moves, qc, camc, rc, cc


def main():
    # KHOA 2026-12-01: cong cu nay thuoc quy trinh camera CU (mui nam ngang tai (430,-350,450), bo [generation_limits]).
    # camera_check da doi sang camera moi (cot (600,0), nghieng 50 do, kiem tai 4 diem dung tren go). Chua port -> khong chay (ke ca --real).
    sys.exit("tool_camera_preview.py LOI THOI: camera da doi (cot (600,0), nghieng 50 do, kiem tai diem cho tren lo). "
             "Dung tab VAN HANH de mo phong; chua co lenh xem truoc moi cho ptp_list / --real. Xem docs/ga_dao.md muc 6g.")
    ap = argparse.ArgumentParser(description="Xem truoc GIA LAP: thay dao -> kiem camera -> ve home (khong noi PLC that)")
    ap.add_argument("--old", type=int, default=0, choices=range(0, 5), help="dao dang gan: 0 = trong (mac dinh), 1..4 = G1..G4")
    ap.add_argument("--new", type=int, default=2, choices=range(1, 5), help="dao can nap: 1..4 (mac dinh 2)")
    ap.add_argument("--no-change", action="store_true", help="bo qua buoc thay dao")
    ap.add_argument("--no-camera", action="store_true", help="bo qua buoc kiem camera")
    ap.add_argument("--change-mode", choices=["ptp", "line"], default="ptp", help="toi diem cho: PTP (mac dinh) hay duong thang")
    ap.add_argument("--camera-mode", choices=["ptp", "line"], default="ptp", help="toi camera: PTP (mac dinh) hay thang toi diem truoc roi tinh tien vao")
    ap.add_argument("--override", type=float, default=0.25)
    ap.add_argument("--cho", type=float, default=40.0, help="mm tren mat ga: do cao cho")
    ap.add_argument("--gap", type=float, default=20.0, help="mm tren mat ga: do cao cam (GIA DINH, chua do)")
    ap.add_argument("--dwell", type=float, default=2.0, help="s: quay nha / nap dao")
    ap.add_argument("--tip-z", type=float, default=None, help="mm: do cao mui khi chup (mac dinh theo camera_check)")
    ap.add_argument("--cam-dwell", type=float, default=None, help="s: thoi gian chup (mac dinh theo camera_check)")
    ap.add_argument("--variant", choices=["il", "st"], default="st")
    ap.add_argument("--clearance", action="store_true", help="do khe ho robot - camera (nap mesh, cham)")
    ap.add_argument("--publish", action="store_true", help="ghi file tam cho tab XEM TRUOC cua GUI (khong gui gi xuong PLC)")
    ap.add_argument("--real", action="store_true", help="noi PLC THAT (192.168.250.52): bat buoc di kem --confirm-home; mac dinh chi gia lap")
    ap.add_argument("--confirm-home", action="store_true", help="--real: NGUOI VAN HANH xac nhan robot dang o goc (xung = 0), go XAC NHAN khi duoc hoi")
    a = ap.parse_args()
    if a.no_change and a.no_camera:
        sys.exit("Chon it nhat mot viec (bo --no-change hoac --no-camera).")
    if not a.no_change and a.old == a.new:
        sys.exit("Dao dang gan va dao can nap trung nhau.")
    ini = robot_config.read_ini()
    tier = ini["safety_tier"] if ini.has_section("safety_tier") else {}
    if a.real:
        ov_max = float(tier.get("override_max", 0.1))
        if not a.confirm_home:
            sys.exit("--real bat buoc co --confirm-home (can buoc xac nhan goc + xem truoc).")
        if a.override > ov_max + 1e-9:
            sys.exit(f"--real voi override {a.override:g} > {ov_max:g} ([safety_tier] override_max). Script nay khong co --allow-fast.")

    cfg = robot_config.load()
    P = pl.Planner(cfg, Robot(cfg.params), override=a.override)
    try:
        moves, cam_moves, qc, camc, rc, cc = build(P, a)
    except Exception as e:                              # noqa: BLE001  (IK that bai ...)
        sys.exit(f"Khong lap duoc quy dao: {type(e).__name__}: {e}")

    print(f"{len(moves)} buoc, override {a.override:g}. Thay dao: "
          f"{'bo qua' if a.no_change else (f'G{a.old} -> G{a.new}' if a.old else f'nap G{a.new}')}; camera: "
          f"{'bo qua' if a.no_camera else a.camera_mode}")
    bad = [m for m in moves if m.problems]
    t_total = 0.0
    for i, m in enumerate(moves, 1):
        print(f"{i:2d}. {m.name:42s} {m.T:6.2f} s" + (f"   VAN DE: {'; '.join(m.problems)}" if m.problems else ""))
        t_total += m.T
    print(f"Tong ke hoach ~{t_total:.1f} s")
    if bad:
        sys.exit(f"{len(bad)} buoc co van de, khong chay gia lap.")

    allq = np.degrees(np.vstack([m.tr.q for m in moves if m.tr is not None]))
    mx = np.abs(allq).max(axis=0)
    print(f"Goc khop lon nhat (do): J1 {mx[0]:.1f}, J2 {mx[1]:.1f}, J3 {mx[2]:.1f}, J4 {mx[3]:.1f}")
    drive0 = qt.load_drive()
    pulses = np.vstack([drive0.to_pulse(np.radians(row)) for row in allq[::10]])   # xung theo thu tu khop
    lo = np.array([-566667, -311111, -97222, -19444.0])    # Pr.12/13 bac D (docs/11 muc 3), dao sang thu tu khop J1..J4; chua kiem tren thiet bi
    hi = np.array([566667, 291667, 486111, 97222.0])
    pmin, pmax = pulses.min(axis=0), pulses.max(axis=0)
    print("Xung khop min/max (J1..J4): " + ", ".join(f"{int(a)}/{int(b)}" for a, b in zip(pmin, pmax)))
    print("Pr.12/13 bac D (docs/11, chua kiem): " + ", ".join(f"{int(a)}/{int(b)}" for a, b in zip(lo, hi)))
    if mx.max() > 45.0:
        print("LUU Y: goc > 45 do: neu QD75 con bac B (+-45 do) se CHAN; chi dung duoc khi Pr.12/13/15/Pr.8 da la bac D (doi chieu GX Works2).")
    if np.any(pmin < lo) or np.any(pmax > hi):
        print("CANH BAO: co khop vuot Pr.12/13 bac D theo bang docs/11 (kiem dau / chieu quay).")
        if a.real:
            sys.exit("--real: dung vi xung vuot Pr.12/13 bac D.")
    if qc is not None:
        print(f"Tu the camera q = {np.round(np.degrees(qc), 1)} do, mui tai {np.round(cam.tip_pose(camc), 1)} mm")
        ex = cam.generation_excess(cfg, qc)
        if ex:
            print("Da BO [generation_limits] co chu y: " + ", ".join(f"q{j} = {x:.0f} > {y:g} do" for j, x, y in ex)
                  + " (chi khi kiem camera, khong sua config.ini)")
        if a.clearance:
            parts = cam.robot_parts(P.robot, cfg, 3000)
            worst = (np.inf, "", 0.0, "")
            for m in cam_moves:
                c, who, tt = cam.move_clearance(P.robot, cfg, camc, parts, m.tr)
                if c < worst[0]:
                    worst = (c, who, tt, m.name)
            print(f"Khe ho robot - camera nho nhat ~{worst[0]:.1f} mm ({worst[1]}, {worst[3]}, t = {worst[2]:.1f} s; mo hinh hop, chua kiem mesh mui khoan)")
            if worst[0] < CLEAR_WARN:
                print(f"CANH BAO: khe ho < {CLEAR_WARN:g} mm: sat camera.")
            rk = min(tc.path_clearance(P, cam_moves, rc, cc)[0], np.inf)
            print("Khe ho spindle - ga tren cac doan camera: " + ("khong xet (xa ga)" if not np.isfinite(rk) else f"{rk:.0f} mm (tho)"))

    drive = qt.load_drive()
    r = pL.simulate(drive, moves, a.variant, log=(lambda *x: None) if a.real else print)   # PLC GIA LAP: kiem Pr.8, chia doan, xung cuoi
    print(f"XONG (PLC gia lap): {r['n']} chuyen dong, {r['T']:.1f} s, ve goc dung.")
    if a.publish or a.real:                              # --real luon ghi xem truoc truoc khi hoi XAC NHAN
        pL.publish_preview(P, cfg, moves, [], r, a, tier, real=a.real)
    if not a.real:
        return

    # ---- PLC THAT (chi khi co --real --confirm-home; da qua gia lap, kiem override va Pr.12/13 o tren) ----
    print("Chay thu gia lap: dat. Xem tab XEM TRUOC (id o tren) roi moi xac nhan. Nguoi van hanh dung canh E-stop.")
    if input("Robot DANG O GOC (cac khop ve vi tri 0)? Go XAC NHAN de tiep tuc: ").strip() != "XAC NHAN":
        sys.exit("Khong xac nhan - dung.")
    from plc_comm import QPlc
    with QPlc() as plc:
        link = pL.pj.Link(plc.plc, drive)
        link.feed = pL.pj.udp_feed()
        link.cancel = pL.start_cancel_watch()
        try:
            n, T = pL.pj.run_moves(link, moves, np.zeros(4), confirm_home=True)
        except pL.pj.Cancelled:
            print("HUY: nhan STOP tu ban phim - gui STOP cho PLC")
            try:
                link.stop()
                link.cancel.clear()
                print("Cho 4 truc dung han roi ve home (go STOP / Esc de dung tiep, khong ve nua) ...")
                go_home_relaxed(link, P)
            except pL.pj.Cancelled:
                link.stop()
                sys.exit("DA DUNG lan 2: robot dung o giua duong, KHONG ve home nua. Dua robot ve goc roi chay lai.")
            except BaseException as e2:                  # noqa: BLE001
                print(f"Khong ve home duoc: {type(e2).__name__}: {e2} - gui STOP")
                try:
                    link.stop()
                except Exception as e3:                  # noqa: BLE001
                    print(f"Khong gui duoc STOP: {e3}")
                sys.exit("Robot co the dang o giua duong: kiem tra Md.20 truoc khi lam gi tiep.")
            sys.exit("DA HUY theo lenh STOP; robot da ve home (xem Md.20 de chac chan).")
        except BaseException as e:                       # noqa: BLE001  (ca Ctrl+C)
            print(f"LOI / NGAT: {type(e).__name__}: {e} - gui STOP")
            try:
                link.stop()
            except Exception as e2:                      # noqa: BLE001
                print(f"Khong gui duoc STOP: {e2}")
            raise
    print(f"XONG (PLC THAT): {n} chuyen dong, {T:.1f} s.")


if __name__ == "__main__":
    main()
