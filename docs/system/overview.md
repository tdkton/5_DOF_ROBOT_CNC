# System overview
Written 2026-12-19. Sources: old docs 01, 09, README, PLANNING. Tags [read] code/doc read, [inf] inferred, [unv] unverified.

## 1. What it is
4-DOF drilling robot (J1..J4) + separate spindle servo (not a joint, no q5; folder name "5DOF" is a relic). Repo manager = Claude. Owner status does not lift physical-safety rules.

| Layer | Does | Does not |
|---|---|---|
| PC (Python) | kinematics, trajectory, limit checks, split into ~50 ms pulse segments (<=590), send, read result, compare end pulses | emit pulses, real-time safety |
| PLC Q10UDEH (8 ST programs) | hardware safety, command accept/reject with reason, copy trajectory to QD75, start/stop, latch faults | compute trajectory |
| QD75D4 | 4-axis interpolation, pulse out | |
| Drivers MR-JE-40A x3 (J1-J3), MR-J3-10A (J4) + motors + gears 1:120/100/100/20 | follow pulses, overload/droop protection (AL.5x) | |
| Spindle: MR-J3-10B on QD75MH4 U02 | own axis, PLC `08_P_SPINDLE` (POU `P_SPINDL`) | |

Link: MC protocol 3E TCP `192.168.250.52:5010`, **one connection only** (GX monitor, plc_cli, GUI "real PLC", ptp_list conflict).
PLC scan: `P_IN -> P_SAFE -> P_CMD -> P_TRAJ -> P_MANUAL -> P_FAULT -> P_OUT -> P_SPINDL`.

## 2. Joint <-> axis (most common mistake)
| Joint | QD75 axis | Gear |
|---|---|---|
| J1 base | Axis2 | 120 |
| J2 shoulder | Axis1 | 100 |
| J3 elbow | Axis4 | 100 |
| J4 wrist | Axis3 | 20 |
Python arrays are joint-ordered; reorder only at PLC read/write (`drive.axis_order` = 2,1,4,3). pulse = q * 10000*N/(2pi) * dir. QD75 electronic gear must be 1 (Pr.2=Pr.3=10000); `check_segments` blocks otherwise. PA05=10000.

## 3. Data flow of one move [read]
planner/trajectory (septic PTP, S-curve feed; q(t) 2 ms) -> `drive.to_pulse` -> `qd75_trajectory.segment()` (merge samples to ~50 ms segments) -> `check_segments` -> `stage_words` (16 words/segment, axis order, staging D1000+16k) -> `plc_job.Link.load/run_move` (D320 cmd, D321 seq, D322 ack, D323 result, D324 reason, D210 traj state, D325 system state) -> PLC `P_TRAJ` copies 50 segments/scan into QD75 buffer -> QD75 runs continuous path (reference axis D327 = 1..4, Pr.20=1 [unv]) -> `Link.run_move` compares end pulses. Line `L` is slower than J/P (e.g. 12.8 s vs 5.5 s); drill cycle: PTP above hole, down, peck feed, retract. Details: pc/trajectory.md, plc/plc_program.md.

## 4. Folder layout
```
CLAUDE.md README.md          root keeps only these 2 md
docs/                        ALL documentation (start: docs/INDEX.md)
PC_Code/                     robot/ gui/ plc_link/ tools/ jobs/ logs/(generated) assets/ config.ini config.yaml main.py
Mitsubishi_Code/             st/ (used) ladder/ (reference) gen_plc.py *.gxw
PLC_Simulation/              fake PLC + il_test.py
Shared/                      qd75_defs.py (single source of PLC constants)
Matlab_Simulation/
docs/                        documentation; also Robot_Operation/, hardware/ (images, driver files), media/, reference_report/
man (1)/                     CAD in use (ROBOT_2.STEP, not in git)
CAD_Design/                  old CAD + rack (tool_rack reads)
_backup/ _trash/             unused/backup (read-blocked)
```
Code-loaded paths never move/rename: `man (1)/ROBOT_2.STEP`, `CAD_Design/Assem_Ga_Dao_4c.STEP`, `Shared/`, `PLC_Simulation/`, `Mitsubishi_Code/`, `PC_Code/`, `Matlab_Simulation/`, `PC_Code/logs/`.

## 5. "Want to change X -> edit where"
| Change | Edit | Then |
|---|---|---|
| PLC logic | `Mitsubishi_Code/gen_plc.py` or `Shared/qd75_defs.py` (never `st/*.st`, `ladder/*` by hand) | backup to `_backup\`; run `gen_plc.py`; `il_test` must pass (>=29/29); paste into GX, Rebuild All; write Parameter+Program; bench test |
| Limits / tier | `config.ini` `[safety_tier]`, `[soft_limits]`, `[generation_limits]`, `speed_limit_pps`; QD75 Pr.12/13 + driver | list affected docs first; only when user asks |
| CAD model | `[cad_model]` + `cad_report.json`, d1/a1/a2/a3/d2/d_tool | GUI rebuilds mesh; recheck clearance |
| Spindle numbers | `PC_Code/config.yaml` + `qd75_defs` SPINDLE | `sp_test` |
Rule: number lives in one place (`config.ini`/`config.yaml`/`qd75_defs`); docs link, not copy. Changing a shared number: list affected docs before editing.

Test levels: (1) offline sim/`il_test`, (2) bench (PLC+drivers, no load), (3) real machine (tier B, override<=0.25).

## 6. Calibration list (19; status mostly open) [read]
nameplates; PA05; +10000 = 1 rev (done); direction (partly); gear ratios; Harmonic ratio; real home; droop; resonance; torque limit; hard limits; masses; d_tool (bit length open); identifier codes; scan time/WDT; time deviation of fake QD75 (trapezoid: geometry trusted, time off tens of %); brakes; spindle (partly done); home repeatability. Logbook templates: change log (date/what/why/docs), run log (command/result/D-values), incident log (D210,D212..D215,D324,D325,D323,M100/M103/M104/M139, AL code, command).

## 7. Roadmap and risks (from PLANNING) [read]
Planned 8 phases ending in a machine state machine OFF/SERVO_ON/READY/RUN/FAULT. Risks: J4 10A vs 10B; HG-KR with MR-JE; gear ratios unmeasured; arm stiffness; J2/J3 brakes missing; real safety pins absent. Work order: safety I/O -> tier-D verification -> spindle logging -> camera -> automatic drilling (see status_log.md section 4).

## 8. Known pitfalls (short; full list in ops/faults.md)
- Axis order != joint order. Single MC connection. `plc_job.py` skips soft-limit and `override_max` checks (only `ptp_list.py` applies them).
- `q34_min_deg = 0` not enough at tier B; do not raise it positive (loses home). PLC limits only Pr.12/13 per axis; q3+q4, `z_min`, `[reach_limit]` checked on PC only.
- Every `--real` asks `yes`; without `--confirm-home` D325 must already be 3 (2026-12-24).
- Fake QD75 is trapezoid-based.
