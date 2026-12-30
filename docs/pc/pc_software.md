# PC software (Python) + sim tools
Src: old 03_LUU_DO_PC, PLC_CLI_Guide, PLC_Python_Communication_Guide, Matlab_Simulation/README (read 2026-12-19). Tags [read]=from docs/code, [run]=ran, [unv]. Python: `PC_Code\.venv\Scripts\python.exe` (never grep `.venv`). Live numbers: `PC_Code/config.ini` (Grep by `[section]`), process params `PC_Code/config.yaml`.

## 1. Modules (dependency order)
`config.ini` (safety, geometry) + `config.yaml` (process; `robot/yaml_cfg.py` strict key check, overlay only slows) →
- `robot/config.py`: DH params, soft limits, real↔DH angle, reach_back, z_min.
- `robot/kinematics.py`: `Robot.fk`, `Robot.ik(p,pitch)` analytic, 2 elbow solutions, `ik_all`.
- `robot/trajectory.py`: `ptp(q0,q1,lim)` (all 4 joints share one s(t)), `cartesian(path,lim,ik)`, `check()` (time-dilation k). Profile septic (order 7); feed segments S-curve.
- `robot/drive.py`: `Drive.to_pulse`, `axis_order`, `vlim_pps`, `gear_ok`. All pulse/axis-order issues live here.
- `robot/planner.py`: `Planner.ptp/ptp_q/line/hole`, anti-vibration, tool-speed cap, path checks.
- `robot/qd75_verify.py`: simulates QD75 from the very table sent to PLC; 8 pulse checks + straight-line check; exit code ≠0 on fail.
- `robot/tool_cycle.py` (`build_tool_cycle`, `build_drill`, `execute()` via Link+Spindle), `robot/jog.py` (`plan_jog`, `read_point`), `robot/workspace.py`, `floor.py`, `vision_*.py`, `drill_plan.py`, `collision.py`, `auto_job.py`.
- `plc_link/qd75_trajectory.py`: `segment`, `check_segments`, `stage_words` (16 words), `read_status`, `demo_trajectory`.
- `plc_link/plc_job.py`: `class Link` (D320 protocol, `run_move`, `run_moves`, `udp_feed`). **No soft-limit check, no override_max** (only ptp_list applies them).
- `plc_link/ptp_list.py`: CLI for J/P/L/H sequences, `--real`, `simulate`, `build_moves`. `plc_link/spindle_link.py`: `Spindle` RUN/STOP/ALIGN/TURNS/RESET/`rack_mode` over D500.. (same MC connection as Link).
- `plc_link/plc_comm.py`+`plc_cli.py`: OLD single-axis path (D100/D102 write, D200/D202 read, M20 ABS, M23 reset). Not for 4-axis trajectories.
- GUI: `main.py` (entry; rebuilds CAD mesh when STEP changes), `gui/main_window.py` (PyVista+Qt 3D, FK/IK, drag), `pulse_sim.py`, `drive_window.py`, `jog_panel.py` (zone ③ jog + read point), `camera_console.py`, `themes.py`, `ik_overlay.py`, `spindle_test_panel.py`. Sim vs real (2026-12-25): `DrillPanel(mode)`, `ToolChangePanel(mode)` = one class, `mode` real (VẬN HÀNH) / sim (MÔ PHỎNG); `calib_panel.py` real only; `operate.py` (MÔ PHỎNG > Thay khoan) replays steps of `tool_cycle_run.build_plan` / `drill_run.build_job_plan` unmodified. `real_gate.py`: yes gate + shared held bit (`logs/held_tool.json`; None = unknown → real drill/tool change refused; updated from CLI line `MUI DANG GAN:`). `tools/`: shapes, mass table, `joint_limits_check.py`, `build_cad_assets.py` (mesh build), `gadao_*.py`.

## 2. Flow: target → PLC done (`ptp_list.py`)
parse `--seq/--joints/--xyz/--random`. `--real` ∧ override > `[safety_tier] override_max` → STOP (unless `--allow-fast`, forbidden here). `build_moves`: J=`ptp_q`, P=`ptp` (IK), L=`line`, H=`heart_moves`; any `m.problems` (soft limits, z<z_min, IK fail, straightness >0.5 mm) → point skipped in sim; with `--real` ANY bad point or model collision (`--held 0..4`, default longest bit; `--ztop`) refuses the whole plan (2026-12-25); last move always return-to-home. `--real`: whole plan first dry-run through FakePLC; failure → nothing sent. Then `run_moves`: `link.start()` (heartbeat) → `reset()` → CONFIRM home (`--confirm-home`, operator types `yes`) OR D325 already 3; per move: wait, `run_move`.
**Every `--real` asks `yes` (since 2026-12-24). `--confirm-home` only sends CONFIRM; without it D325 must already be 3.** Exception (user, 2026-12-28): physical RESET button held 2 s = consent, GUI runs lift then home with no yes (`gui/button_watch.py`, `ProcConsole.auto_yes`).
`Link.run_move`: segment → `check_segments` (warnings → JobError "Khong gui vi: ...") → `load()` (staging table, D300, D327, D328 = 1.3·T+3 s, D340..349, LOAD, wait D210=1) → RUN → loop beat()+status(); D210=3 done; D210∈{0,9} → JobError; overdue → STOP + TimeoutError → final-pulse compare (>2 pulses = JobError).
Timeouts: `command()` waits ack 2 s (`TimeoutError "PLC khong ack"`; ack with D323≠1 → `Rejected(cmd,reason)`); `load()` ≤ 5 s + 0.02 s·segments; run ≤ 1.3·T_plan + 5 s.

## 3. Planner
`ptp(q0,p)`: IK(p, pitch −90°, tool down) → `ptp_q`. `ptp_q(q0,q1)`: (1) q1 rotated shortest way, other way if outside soft limits; (2) `tr0=ptp(q0,q1,lim)` bounded by slowest joint v/a/j; (3) anti-vibration: D = tool path length, N=n_robust(a_tol/D), T_rob=N/f_min; if T_rob>T stretch (v/k, a/k², j/k³); (4) tool speed > `ptp_tool_v`×override → stretch; (5) checks: sync_error (4 joints same ratio), `check_path` (soft limits, q3+q4, z_min).
`line(q0,p1,feed)`: S-curve on Cartesian line, IK per sample (2–10 ms); feed=True uses feed profile; check deviation ≤ `straight_tol_mm`. `hole(q0,x,y,z_top,depth)`: PTP above (z_top+h_safe) → descend (z_top+h_app) → wait `settle_s` → per `peck_mm`: [return to bottom −0.5 → feed to new depth → retract chip clear] → retract.
Units: joint angles rad internally (user enters deg); tip mm in world frame, z=0 table, robot at centre of 2 m×2 m table. Joint limits in `[motion_limits]` (J4 tightest: 30 °/s, 40 °/s², 200 °/s³). Theory: pc/trajectory.md.

## 4. Segmenting (`qd75_trajectory.segment`)
dt0 = max(`segment_dt_s`=0.05, T/590); try dt = dt0×{1,1.5,2,3,5}: sample q at t_k → absolute pulses; ref-axis candidate = joint with largest pulse travel; `_segments()` merges consecutive samples until ref axis moves ≥3 pulses; too-short last segment extends previous; no ref found → ValueError. Identifier ABS 4-axis linear (0x1A), continuous-path all segments, last = end. Segment speed = |Δpulse ref|/Δt.
`check_segments` (blocks before send): QD75 gear=1 (`qd75_ap=qd75_al×qd75_am`); ≤590 segments; every axis speed ≤ Pr.8 (`speed_limit_pps`) and ≤1.1×joint vmax (catches IK jump/angle wrap); ref axis ≤ own Pr.8; speed step feasible within one segment at `ACC1_MS=1000` ms (Pr.25/28).

## 5. Pulse simulation GUI (`gui/pulse_sim.py`)
Sources: (a) QD75 sim (trajectory→segments→table→`qd75_sim`→verify report; no PLC); (b) FakePLC + point list (runs the real ST via `fake_plc`, records 4-axis pulses, replays); (c) real PLC read-only (reads Md.20 via D220..227, writes nothing) or "Nhận từ ptp_list" via UDP `127.0.0.1:5599`. Only one MC connection: while `ptp_list --real` runs, GUI can't read PLC; ptp_list forwards pulses by UDP (`plc_job.udp_feed`); click "Nhận từ ptp_list" BEFORE running.

## 6. Fake PLC (`PLC_Simulation/`)
`FakeLink (fake_plc.py)` = `il_sim.PLC` (D/M/X/Y/G memory, scan) + `st_sim` (runs the `.st` files, 7 robot + `08_P_SPINDLE`; or ladder .txt as 'il') + `qd75_sim` (1 ms step, trapezoid) + `mc` (pymcprotocol-like batchread/batchwrite_wordunits/bitunits). `fl.sleep(s)` advances simulated clock. Safety inputs forced ON (bench). `plc_job.Link(fl.mc, drive, sleep=fl.sleep, now=lambda: fl.t)` → same code runs sim and real. Tests: `il_test.py` 29/29, `sp_test` 51/51.

## 7. Old single-axis path
`QPlc` Type3E binary, `192.168.250.52:5010`: reads D200..203 (pos, vel; 32-bit lo word first), writes D100..103 (dest, speed) + M20 pulse (ABS) / M23 (reset), `PULSE_TIME` 0.1 s, `VALUE_TYPE="dint"` (must match PLC; "real" for EMOV ladders). `plc_cli.py`: Windows-only live monitor (msvcrt; needs a real terminal), commands `go_pos <pos> <vel>`, `reset`, `help`, `quit`; options `--ip --port --period`; auto-reconnect every 2 s; single-threaded (pymcprotocol not thread-safe). Pure debug of Axis 1.
MC setup (GX Works2): built-in Ethernet IP 192.168.250.52/255.255.255.0, Binary, ☑ Enable online change (else read-only); Open Setting TCP/MC Protocol port entered in **HEX** `1392` (=5010 dec; if field shows 5010, real port 20496); one TCP client per Open row; write Parameter and RESET the CPU. PC adapter 192.168.250.x, `ping 192.168.250.52`, `pip install pymcprotocol`, allow Python in firewall. 32-bit packing: `struct.pack("<HH",lo,hi)`→`"<i"`. One MC request ≈5–20 ms; batch contiguous blocks; keep connection open. MX Component alternative: not used.
Troubleshoot: connects but all reads fail → binary/ASCII mismatch; reads ok writes fail → online change unchecked; works once then can't reconnect → stale TCP session; values huge → DINT/REAL mismatch; M20 ignored → ladder edge logic or axis in error (reset first).

## 8. Offline checks (run in `PC_Code`)
| Cmd | Checks |
|---|---|
| `python -m robot.planner --hole 150,350 --override 0.3` | hole plan, PTP sync, straightness, fake QD75 |
| `python -m robot.qd75_verify --demo ptp --override 0.2` | 8 pulse checks. NOTE demo drives J1 to 60° → FAILS soft-limit item at tier B (±44°); demo exceeds config, not an algorithm bug |
| `python plc_link/qd75_trajectory.py --demo line` | segmenting + warnings only |
| `python ../PLC_Simulation/il_test.py` | 29 PLC logic tests |
| `python tools/joint_limits_check.py` | joint-angle limit analysis |

## 9. MATLAB (Simscape Multibody, kinematics only) [read]
`Matlab_Simulation/`: `export_from_python.py` (meshes/*.stl in link DH frames + `robot_data.m` from config.ini + `assets/cad_report.json`; mass from mesh×density Al 2700, spindle 7000), `build_robot_model.m` (builds `Robot4DOF.slx`; absolute mesh paths → rerun after moving folder), `robot_fk/ik.m`, `make_trajectory.m`, `robot_setup.m`, `run_simulation.m` (kinematic verification), `run_dynamics.m` (optional torques). Input `q_ref` real deg; `q_DH = direction.*q + home_offset`; joints InputMotion so results independent of mass. `flip_y=true` handled via `R.y_sign`. Results: Simscape vs analytic FK ~1e-12 mm; trajectory tracking ≤0.31°/≤1 mm (5 ms input filter); peak torque J2≈18.3, J3≈8.0 N·m (estimate, no motor mass). Mesh still built from old CAD (`CAD_Design/ROBOT_2.STEP`); not rebuilt for current `man (1)/ROBOT_2.STEP`. Rebuild chain: `main.py`/`build_cad_assets.py` → `export_from_python.py` → MATLAB `build_robot_model`.
