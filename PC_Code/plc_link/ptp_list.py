"""Chay mot DANH SACH diem PTP bat ky qua PLC GIA LAP (chay chuong trinh PLC that: ST hoac List) bang code PC hien tai.

    python ptp_list.py --variant st --random 6 --seed 1 --override 0.3     # 6 diem khop ngau nhien trong gioi han mem
    python ptp_list.py --variant st --joints "30,20,-40,10; -20,40,-30,0"  # danh sach goc khop (do)
    python ptp_list.py --variant il --xyz "150,350,120; -200,340,100"      # danh sach diem mui dao (mm, he the gioi)

Moi diem: lap PTP tu diem truoc (bat dau o goc), chia doan, kiem tra Pr.8 / chuyen toc, LOAD -> RUN qua D320, doi xong,
so xung cuoi voi ke hoach. Diem khong di duoc (ngoai gioi han mem, mui dao xuong qua z_min, IK that bai): gia lap bo qua va
ghi ro ly do; --real TU CHOI ca ke hoach (F1), va tu choi neu mo hinh bao va cham (F2, robot/run_check.py). Ket thuc ve goc. Mac dinh chi la gia lap. GUI (gui/pulse_sim.py) dung cac ham o day.

    python ptp_list.py --seq "J 5,-5,5,0; L ..." --override 0.25 --real --confirm-home     # PLC THAT (bac B; override toi da theo [safety_tier])

--real: chay thu truoc qua PLC gia lap (khong gui neu gia lap loi), roi noi PLC that (plc_comm.QPlc, 192.168.250.52:5010)
va chay qua giao thuc D320 cua plc_job.Link. Goc (xung = 0) la NGUOI VAN HANH xac nhan bang cach go yes; khong co
--confirm-home thi PLC phai o SAN SANG (D325 = 3) tu truoc. Loi / go STOP giua chung -> gui STOP, dung tai cho,
KHONG tu ve home (F4): rut bang tools/retract.py (GUI: nut "Rút an toàn").
"""
import argparse
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(REPO / "PLC_Simulation"))
import plc_job as pj                                        # noqa: E402  (them PC_Code va Shared vao sys.path)
import run_confirm as rc                                    # noqa: E402  (cau hoi 'yes' dung chung)
import qd75_trajectory as qt                                # noqa: E402
from fake_plc import FakeLink                               # noqa: E402
from robot import config as robot_config                    # noqa: E402
from robot import planner as pl                             # noqa: E402
from robot.kinematics import Robot                          # noqa: E402


def parse_list(text):
    return [[float(v) for v in item.split(",")] for item in text.replace("\n", ";").split(";") if item.strip()]


def random_joints(cfg, n, rng, planner):
    """n diem khop ngau nhien trong gioi han mem; bo diem mui dao xuong qua z_min."""
    out, tries = [], 0
    while len(out) < n and tries < 5000:
        tries += 1
        q = rng.uniform(cfg.soft_min, cfg.upper_limits())
        if cfg.within_limits(q, soft=True) and planner.tip(q)[2] >= cfg.z_min + 5:
            out.append(q)
    return out


KIND_NAME = {"J": "PTP khop", "P": "PTP xyz", "L": "Thang xyz", "H": "Trai tim", "W": "Cho dung"}


def parse_seq(text):
    """"J 30,20,-40,10; P 150,350,120; L 150,350,80; H 142,220,80" -> [(loai, [so])]. J = PTP goc khop (do), P = PTP mui dao
    xyz (mm), L = duong thang mui dao toi xyz (mm), H = ve trai tim: tam x,y (mm), rong (mm)[, z ve mm; mac dinh z hien tai - 25 mm],
    W = dung cho tai cho N giay (vd "W 60"; them 2026-12-14 de giu spindle o diem cho cho camera kiem tra)."""
    out = []
    for item in text.replace("\n", ";").split(";"):
        item = item.strip()
        if not item:
            continue
        kind, _, vals = item.partition(" ")
        kind = kind.upper()
        if kind not in KIND_NAME:
            raise ValueError(f"loai '{kind}' khong hop le (J, P, L, H hoac W): '{item}'")
        out.append((kind, [float(v) for v in vals.split(",")]))
    return out


def random_xyz(cfg, robot, n, rng, box=((-200, 200), (300, 400), (80, 220)), home=None):
    """n diem mui dao ngau nhien (mm, he the gioi) trong `box`, chi giu diem IK duoc voi mui dao huong xuong (PITCH).
    Neu `box` khong co diem nao toi duoc (vd. bac A, gioi han mem +-14 do) -> lay mau quanh vi tri home `home`
    (+-60 mm theo x, y; +-40 mm theo z): vung nay luon nam trong tam voi cua gioi han mem."""
    from robot import trajectory as tj
    ik = tj.ik_solver(cfg, robot, np.zeros(4))

    def draw(bx, tries_max):
        out, tries = [], 0
        while len(out) < n and tries < tries_max:
            tries += 1
            p = np.array([rng.uniform(*r) for r in bx])
            if p[2] >= cfg.z_min + 10 and ik(p, pl.PITCH) is not None:
                out.append(p)
        return out

    out = draw(box, 3000)
    if not out and home is not None:
        h = np.asarray(home, float)
        out = draw(tuple((h[i] - d, h[i] + d) for i, d in enumerate((60.0, 60.0, 40.0))), 3000)
    return out


def make_targets(cfg, planner, joints="", xyz="", n_random=0, seed=0, lines="", seq="", random_line=False):
    """-> [(ten, gia tri, loai)], loai: J (khop rad), P (PTP xyz mm), L (thang xyz mm).
    joints / xyz / lines: danh sach cung loai; seq: tron J / P / L theo thu tu; random_line: diem ngau nhien di bang
    duong thang (diem dau van PTP de dua mui dao vao tu the)."""
    rng = np.random.default_rng(seed)
    t = [(f"khop {i}", np.radians(j), "J") for i, j in enumerate(parse_list(joints), 1)]
    t += [(f"xyz {i}", np.array(p), "P") for i, p in enumerate(parse_list(xyz), 1)]
    t += [(f"thang {i}", np.array(p), "L") for i, p in enumerate(parse_list(lines), 1)]
    for i, (k, v) in enumerate(parse_seq(seq), 1):
        t.append((f"{KIND_NAME[k].lower()} {i}", np.radians(v) if k == "J" else np.array(v), k))
    if random_line:
        for i, p in enumerate(random_xyz(cfg, planner.robot, n_random, rng, home=planner.tip(np.zeros(4))), 1):
            t.append((f"ngau nhien {i}", p, "P" if i == 1 else "L"))
    else:
        t += [(f"ngau nhien {i}", q, "J") for i, q in enumerate(random_joints(cfg, n_random, rng, planner), 1)]
    return t


def heart_curve(cx, cy, width, n=4001):
    """Duong cong trai tim (x = 16 sin^3 t, y = 13 cos t - 5 cos 2t - 2 cos 3t - cos 4t) -> (t, x, y), tam hop bao = (cx, cy),
    rong `width` mm. Co 2 mui nhon: lom tren (t = 0) va dinh duoi (t = pi, o chi so giua) nen chia lam 2 cung tron tru."""
    t = np.linspace(0, 2 * np.pi, n)
    hx = 16 * np.sin(t) ** 3
    hy = 13 * np.cos(t) - 5 * np.cos(2 * t) - 2 * np.cos(3 * t) - np.cos(4 * t)
    k = width / (hx.max() - hx.min())
    return t, cx + hx * k, cy + (hy - (hy.max() + hy.min()) / 2) * k


def heart_moves(planner, q0, v, name):
    """Trai tim (v = [cx, cy, rong_mm(, z_ve_mm(, nang_mm))]), mui dao huong xuong. Khong co net nao chong len net khac:
    1) PTP toi tren dinh duoi cua tim (o do cao di chuyen z_ve + nang), 2) ha thang xuong mat ve z_ve,
    3) cung PHAI tu dinh duoi len mui lom tren (dung), 4) cung TRAI tu mui lom ve dinh duoi (dung, khep kin),
    5) nang thang len do cao di chuyen. Duong di/ve (PTP) nam tren mat ve nen khong cat qua hinh.
    Mac dinh: z_ve = z hien tai - 25, nang = 25 (tuc di chuyen o do cao z hien tai). Moi cung la MOT duong lien tuc."""
    from scipy.interpolate import CubicSpline
    from robot import trajectory as tj
    cx, cy, width = float(v[0]), float(v[1]), float(v[2])
    lift = float(v[4]) if len(v) > 4 else 25.0
    z = float(v[3]) if len(v) > 3 else float(planner.tip(q0)[2]) - lift
    t, x, y = heart_curve(cx, cy, width)
    mid = len(t) // 2
    moves, q = [], np.asarray(q0, float)

    def add(m):
        nonlocal q
        moves.append(m)
        if not m.problems and m.tr is not None:
            q = m.tr.q[-1]
        return not m.problems

    if not add(planner.ptp(q, np.array([x[mid], y[mid], z + lift]), f"{name}: toi tren dinh duoi")):
        return moves
    if not add(planner.line(q, np.array([x[mid], y[mid], z]), f"{name}: ha xuong mat ve")):
        return moves
    for tag, idx in (("cung phai", slice(mid, None, -1)), ("cung trai", slice(None, mid - 1, -1))):
        px, py = x[idx], y[idx]
        d = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(px), np.diff(py)))])
        keep = np.unique(np.append(np.arange(0, len(d), 20), len(d) - 1))          # spline C2 theo chieu dai cung (noi suy tuyen tinh
        sx, sy = CubicSpline(d[keep], px[keep]), CubicSpline(d[keep], py[keep])    # co goc nhon -> gia toc / giat vo han)
        path = (float(d[-1]), lambda sg, sx=sx, sy=sy: (np.array([float(sx(sg)), float(sy(sg)), z]), pl.PITCH))
        ik = tj.ik_solver(planner.cfg, planner.robot, q)
        tr = tj.cartesian(path, planner.lim, ik, planner.plan.profile)
        vt, _ = planner.tip_speed(tr)
        m = pl.Move(f"{name}: {tag}", "Cung " + planner.plan.profile, tr,
                    info=dict(L=path[0], vtip=float(vt.max()), k=tj.check(tr, planner.lim_full)["k"]))
        m.problems = planner.check_path(tr)
        if not add(m):
            return moves
    add(planner.line(q, np.array([x[mid], y[mid], z + lift]), f"{name}: nang len"))
    return moves


def build_moves(planner, targets):
    """Noi tiep tu goc qua tung diem, cuoi cung PTP ve goc. -> (moves, bo_qua [(ten, ly do)]).
    Duong thang giu nguyen goc chuc thuc te cua mui dao o diem bat dau (khong ep ve huong xuong)."""
    moves, skipped, q = [], [], np.zeros(4)
    for name, v, kind in targets:
        if kind == "W":                                     # cho dung tai cho (giu nguyen tu the), khong di chuyen
            moves.append(pl.Move(name, "cho", wait=float(v[0])))
            continue
        try:
            if kind == "H":
                ms = heart_moves(planner, q, v, name)
                bad = [x for x in ms if x.problems]
                if bad:
                    skipped.append((name, "; ".join(f"{x.name}: {', '.join(x.problems)}" for x in bad)))
                    continue
                moves += ms
                q = ms[-1].tr.q[-1]
                continue
            if kind == "J":
                m = planner.ptp_q(q, v, name)
            elif kind == "P":
                m = planner.ptp(q, v, name)
            else:
                pitch = planner.robot.fk(planner.cfg.joint_to_dh(q))[1]
                m = planner.line(q, v, name, pitch=pitch)
        except Exception as e:                              # noqa: BLE001  (IK that bai, ngoai tam voi, ...)
            skipped.append((name, f"{type(e).__name__}: {e}"))
            continue
        if m.problems:
            skipped.append((name, "; ".join(m.problems)))
            continue
        moves.append(m)
        q = m.tr.q[-1]
    if moves:
        home = planner.ptp_q(q, np.zeros(4), "ve goc", vibration=False)
        moves.append(home)
        if home.problems:
            skipped.append((home.name, "; ".join(home.problems)))
    return moves, skipped


def describe(moves):
    """Mo ta tung chuyen dong (loai, thoi gian ke hoach, do lech khoi duong thang ly tuong neu la duong thang)."""
    out = []
    for m in moves:
        if m.tr is None:
            continue
        extra = f", lech duong thang {m.info['straight']:.3f} mm" if "straight" in m.info else ""
        out.append(f"{m.name}: {m.kind}, {m.tr.T:.2f} s{extra}")
    return out


def simulate(drive, moves, variant="st", log=print):
    """Chay `moves` qua PLC gia lap. -> dict(n, T, t (s), q (rad, thu tu KHOP, nx4), pulses (thu tu khop, nx4))."""
    fl = FakeLink(drive, variant=variant)
    fl.set_pos(drive.to_pulse(np.zeros(4))[drive.axis_order])
    fl.trace = []
    link = pj.Link(fl.mc, drive, sleep=fl.sleep, now=lambda: fl.t)
    n, T = pj.run_moves(link, moves, np.zeros(4), confirm_home=True, log=log)
    t = np.array([x[0] for x in fl.trace])
    pos_axis = np.array([x[1] for x in fl.trace])
    pulses = pos_axis[:, drive.axis - 1]                    # theo thu tu khop (nhu qt.read_status)
    keep = np.append(np.flatnonzero(np.any(np.diff(pulses, axis=0) != 0, axis=1)) + 1, [0])
    keep = np.unique(np.concatenate([keep, np.arange(0, len(t), 20), [len(t) - 1]]))   # giu diem doi + moi 0,2 s
    t, pulses = t[keep], pulses[keep]
    return dict(n=n, T=T, t=t, pulses=pulses.astype(np.int64), q=drive.to_rad(pulses))


def publish_preview(planner, cfg, moves, skipped, sim, args, tier, real):
    """Ghi quy dao ke hoach (ket qua PLC gia lap) ra file tam cho tab XEM TRUOC cua GUI. KHONG gui gi xuong PLC.
    Loi o day chi in canh bao, khong chan viec chay. -> meta (co 'id') hoac None."""
    import preview_io
    try:
        meta = dict(
            real=bool(real), override=float(args.override), tier=str(tier.get("name", "A")),
            override_max=float(tier.get("override_max", 0.1)),
            soft_min_deg=[float(x) for x in np.degrees(cfg.soft_min)], soft_max_deg=[float(x) for x in np.degrees(cfg.soft_max)],
            q34_min_deg=float(np.degrees(cfg.q34_min)), z_min_mm=float(cfg.z_min), back_margin_mm=float(cfg.back_margin),
            n_moves=len(moves), T=float(sim["T"]), plan=describe(moves),
            skipped=[[str(a), str(b)] for a, b in skipped],
            cmd=" ".join(sys.argv[1:]))
        meta = preview_io.write(sim, planner.tip_path(sim["q"]), meta, phases=preview_io.plan_phases(planner, moves))
    except Exception as e:                                  # noqa: BLE001
        print(f"CANH BAO: khong ghi duoc quy dao xem truoc cho GUI: {type(e).__name__}: {e}")
        return None
    print(f"XEM TRUOC: id {meta['id']} ({meta['n_moves']} chuyen dong, ~{meta['T']:.0f} s) -> mo tab 'XEM TRUOC' trong GUI "
          f"({preview_io.PATH}). Kiem tra id trong GUI trung voi id nay.")
    return meta


def start_cancel_watch():
    """Luong nen doc ban phim (Windows): go STOP / S / HUY + Enter, hoac bam Esc -> dat Event (dung robot tai cho, khong ve home).
    Chi la phan mem: KHONG thay the nut E-stop that. Neu khong co msvcrt (khong phai Windows) thi Event khong bao gio duoc dat."""
    import threading
    ev = threading.Event()
    try:
        import msvcrt
    except ImportError:
        return ev

    def loop():
        buf = ""
        while True:
            if not msvcrt.kbhit():
                threading.Event().wait(0.02)
                continue
            ch = msvcrt.getwch()
            if ch == "\x1b":
                ev.set()
            elif ch in ("\r", "\n"):
                if buf.strip().upper() in ("STOP", "S", "HUY"):
                    ev.set()
                buf = ""
            elif ch == "\x08":
                buf = buf[:-1]
            else:
                buf += ch
    threading.Thread(target=loop, daemon=True).start()
    print(">>> DANG CHAY THAT. Go STOP + Enter (hoac bam Esc) de DUNG NGAY tai cho (KHONG tu ve home). E-stop that van la cach dung chinh.")
    return ev


def refusal(skipped, hits):
    """F1 + F2: ly do TU CHOI ca ke hoach khi chay THAT ('' = duoc chay)."""
    return f"{len(skipped)} diem loi, {len(hits)} chuyen dong va cham" if skipped or hits else ""


def run_guarded(link, drive, moves, confirm_home):
    """Chay moves qua `link`. STOP / loi: gui STOP, dung tai cho, KHONG ve home (F4). -> (n, T)."""
    try:
        return pj.run_moves(link, moves, np.zeros(4), confirm_home=confirm_home)
    except pj.Cancelled:
        print("HUY: nhan STOP tu ban phim - gui STOP cho PLC")
        link.cancel.clear()
        try:
            link.stop()
            pos = link.settle()
            print(f"  Vi tri sau STOP (do, J1..J4): {[round(float(x), 2) for x in np.degrees(drive.to_rad(pos))]}")
        except BaseException as e2:                         # noqa: BLE001
            sys.exit(f"KHONG chac 4 truc da dung ({type(e2).__name__}: {e2}): dung nut dung khan, kiem tra Md.20.")
        sys.exit("DA DUNG theo lenh STOP: robot dung TAI CHO, KHONG tu ve home. Rut ra: tools/retract.py "
                 "(GUI: nut 'Rut an toan') hoac JOG.")
    except BaseException as e:                              # noqa: BLE001  (ca Ctrl+C): dung 4 truc roi bao loi
        print(f"LOI / NGAT: {type(e).__name__}: {e} - gui STOP")
        try:
            link.stop()
        except Exception as e2:                             # noqa: BLE001
            print(f"Khong gui duoc STOP: {e2}")
        raise


def main():
    ap = argparse.ArgumentParser(description="Chay danh sach diem PTP qua PLC gia lap")
    ap.add_argument("--variant", choices=["il", "st"], default="st", help="chuong trinh PLC chay trong gia lap: st (dung GX Works2) hay il")
    ap.add_argument("--joints", default="", help='goc khop (do): "j1,j2,j3,j4; ..."')
    ap.add_argument("--xyz", default="", help='diem mui khoan (mm): "x,y,z; ..."')
    ap.add_argument("--lines", default="", help='duong thang toi cac diem xyz (mm): "x,y,z; ..." (diem dau nen la PTP --xyz)')
    ap.add_argument("--seq", default="", help='tron theo thu tu: "J j1,j2,j3,j4; P x,y,z; L x,y,z" (J khop do, P PTP xyz, L thang xyz)')
    ap.add_argument("--random", type=int, default=0, help="so diem khop ngau nhien")
    ap.add_argument("--random-line", action="store_true", help="diem ngau nhien di bang duong thang (diem dau PTP)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--override", type=float, default=0.3)
    ap.add_argument("--real", action="store_true", help="noi PLC THAT (mac dinh: PLC gia lap)")
    ap.add_argument("--confirm-home", action="store_true",
                    help="--real: NGUOI VAN HANH xac nhan robot dang o goc (xung = 0), xac nhan goc (gui CONFIRM). Khong co: PLC phai SAN SANG (D325 = 3)")
    ap.add_argument("--allow-fast", action="store_true", help="--real: cho phep override > override_max cua bac hien hanh ([safety_tier])")
    ap.add_argument("--preview", action="store_true",
                    help="ghi quy dao ke hoach cho tab XEM TRUOC cua GUI (gia lap; --real luon tu ghi truoc khi hoi 'yes')")
    ap.add_argument("--held", type=int, choices=[0, 1, 2, 3, 4], default=None,
                    help="mui dang gan tren spindle (0 = trong) de kiem va cham; khong co = tinh theo mui dai nhat")
    ap.add_argument("--ztop", type=float, default=None, help="cao do mat phoi (mm) de kiem va cham; mac dinh = mat ga phoi")
    a = ap.parse_args()
    tier = robot_config.read_ini()["safety_tier"] if robot_config.read_ini().has_section("safety_tier") else {}
    ov_max, tier_name = float(tier.get("override_max", 0.1)), tier.get("name", "A")
    if a.real and a.override > ov_max + 1e-9 and not a.allow_fast:
        sys.exit(f"--real voi override {a.override:g} > {ov_max:g}: bac {tier_name} chi chay toi {ov_max:g}. "
                 "Neu da len bac cao hon, sua [safety_tier] trong config.ini (hoac them --allow-fast).")

    cfg = robot_config.load()
    planner = pl.Planner(cfg, Robot(cfg.params), override=a.override)
    targets = make_targets(cfg, planner, a.joints, a.xyz, a.random, a.seed, a.lines, a.seq, a.random_line)
    if not targets:
        sys.exit("Khong co diem nao: dung --joints, --xyz, --lines, --seq hoac --random N")
    moves, skipped = build_moves(planner, targets)
    for name, why in skipped:
        print(f"BO QUA {name}: {why}")
    if not moves:
        sys.exit("Khong diem nao di duoc.")
    from robot.run_check import RunCheck
    hits = RunCheck(planner.robot, cfg, z_top=a.ztop).check([(m, a.held) for m in moves])
    if a.held is None:
        print("(kiem va cham: khong co --held, tinh theo mui DAI NHAT)")
    for h in hits:
        print("VA CHAM", h)
    why = refusal(skipped, hits)
    if why:
        if a.real:
            sys.exit(f"TU CHOI ca ke hoach ({why}): sua danh sach diem roi chay lai. Chua noi PLC, chua gui gi.")
        print(f"(gia lap van chay tiep; --real se TU CHOI: {why})")
    print(f"{len(moves)} chuyen dong, override {a.override:g}, "
          f"{'PLC THAT (da chay thu gia lap truoc)' if a.real else f'PLC gia lap chay ban {a.variant!r}'}")
    for line in describe(moves):
        print("  KE HOACH", line)
    drive = qt.load_drive()
    if not a.real:
        r = simulate(drive, moves, a.variant)
        print(f"XONG: {r['n']} chuyen dong, {r['T']:.1f} s PLC, ve goc dung. Bo qua {len(skipped)} diem.")
        if a.preview:
            publish_preview(planner, cfg, moves, skipped, r, a, tier, real=False)
        return
    sim = simulate(drive, moves, a.variant, log=lambda *x: None)    # loi o day (kiem tra, logic) -> khong gui xuong PLC that
    print("Chay thu gia lap: dat, bat dau noi PLC that.")
    publish_preview(planner, cfg, moves, skipped, sim, a, tier, real=True)     # GUI xem truoc; viec chay van do ban go o day
    ok = a.confirm_home                                 # chi quyet dinh co gui CONFIRM; cau hoi 'yes' LUON co khi --real
    head = f"Chay THAT {len(moves)} chuyen dong, override {a.override:g}. "
    if not rc.ask_yes(head + ("Se gui CONFIRM: robot DANG O GOC (cac khop ve vi tri 0)?" if ok else
                              "Khong --confirm-home: PLC phai SAN SANG (D325 = 3) tu truoc. Tay canh nut dung khan?")):
        sys.exit("Khong xac nhan - dung.")
    from plc_comm import QPlc
    with QPlc() as plc:
        link = pj.Link(plc.plc, drive)
        link.feed = pj.udp_feed()                       # GUI 'Nhan tu ptp_list' nhan xung qua UDP
        link.cancel = start_cancel_watch()
        n, T = run_guarded(link, drive, moves, ok)
    print(f"XONG (PLC THAT): {n} chuyen dong, {T:.1f} s.")


if __name__ == "__main__":
    main()
