# Status log, open questions, pending work
Written 2026-12-19. Sources: old docs/20, past_work, confuse_work, future_work/*, Task_Mustdonext. Tags: [run] ran, [read] read code/image, [inf] inferred, [usr] user said, unlogged, [unv] unverified.
Live numbers: `PC_Code/config.ini` wins over anything here.

## 1. Current state (2026-12-19)
- Offline [run]: 3D sim, FK/IK, trajectory, segmentation, fake PLC, pulse check. `il_test` 29/29, `sp_test` 51/51, `test_spindle_session` 15/15, `test_jog` 8/8, `tool_cycle_run` 20/20 (last two: 2026-12-17).
- Real machine: tier B, override<=0.25, `ptp_list.py --real --confirm-home` [usr]. B1-B5 passed; B6 (random points) not reported real.
- Tier D: `config.ini` says D, `override_max=0.45`, but commands always `--override 0.25`. GX screenshots 2026-11-30 show QD75 already tier D [read]. Behaviour on machine [unv] (old try stopped at CONFIRM "reason 11").
- [usr] 2026-12-19: limits changed "at last tier", speed as latest command; `config.ini` limits unchanged since 2026-12-01 commit, new QD75/driver values have no numbers.
- Spindle [usr] 2026-12-19: `P_SPINDL` loaded, tested, real drilling done (no log). Tool-change points not precisely aligned.
- Not done: real safety pins (`IO_MAP` empty), servo-on logic for joints, tower lamp, OPR homing, J2/J3 brakes, real camera.
- Unverified on device: identifier codes, Pr.20=1/err 523, Md.44 address, ST syntax.
- Open risks: J4 is 10A or 10B?; HG-KR motor fits MR-JE?

## 2. Dated log
| Date | Event |
|---|---|
| pre-2026-11-27 | Tier B real runs, soft limits +-44 deg. |
| 2026-11-27 | PC to tier D (sim, PREVIEW tab). Permanent: `z_min_mm` 0->50; `back_margin_mm` 30->125.3; `[generation_limits]` q2 0->30 (`none,30,80,80`). Preview tab `--preview`. Heart-shape `H` traj sim OK. Backup `_backup/config.ini.2026-11-27.truoc_sua_limit.bak`. |
| 2026-11-30 | User: device is tier D. GX screenshots: Pr.8 = 131250/210000/18000/175000 (Axis1..4 = J2,J1,J4,J3), Pr.12/13 tier D, J1 soft limit -566667 (first read -556667, corrected, 10000 pulse = ~3 deg J1), Pr.15 Valid, pulse mode PULSE/SIGN, accel 1000 ms. `override_max` 0.25->0.45. J1 reversed at QD75 (Rotation direction Axis2=1, Axis1(J2)=1, Axis3/4=0); `[joint_zero] direction`=1,1,1,1; JOG +-5 deg check not done. CLI cancel: `STOP`+Enter or Esc after CONFIRM -> STOP, wait, PTP home; second cancel hard stop (sim-tested). |
| 2026-12-01 | `[soft_limits]` q3 min -35 -> -60 -> -27 -> **-36** (mesh clearance threshold K2-K4 30->20 mm); `q4_floor` table; `[generation_limits]` q4 max 80->120. Mesh measured on ROBOT_3, rechecked on ROBOT_2 2026-12-16: still safe, margin 0-5 deg. |
| 2026-12-14 | `ptp_list.py --seq` gets `W sec` (wait). Wait point above hole z=200 (`h_cho` 40->79.5 in `robot/tool_change.py`), insert point still 140.5. |
| 2026-12-16 | Model -> `man (1)/ROBOT_2.STEP`: d2 -141.89->-125.77, d_tool 250.10->217.27, `reach_rmax_mm` 495->490, `cad_pose_deg` -62.05/75.47/-43.49/-0.02; `z_min=50` now applies to chuck face (real bit ~33 mm lower). Backup `_backup/robot3_truoc_khi_doi_robot2_2026-12-16/`. Repo cleanup #2 (CLAUDE.md 18.8->13.5 KB). Work area annulus r345..490, y>=200 = 1296 cm2. |
| 2026-12-17 | Spindle chain: PLC `08_P_SPINDLE` (POU `P_SPINDL`, GX name max 8 chars), `qd75_defs` SPINDLE block, `config.yaml`, `spindle_link.py`, `tool_cycle.py`, `jog.py`, GUI box 4 + jog, `plc_reset.py` + "Reset robot" button. Servo wired to QD75MH4; Md.20 addr 800 confirmed; 10000 units = 1 rev measured (first 16384); JOG worked after STOP->Negative Logic (err 106) and Servo ON (err 108). Servo ON via `Y021`+Cd.100=0; Md.26->D523; reject reason 15 = servo not ON. Brake: 24 V permanent, no logic; PA04=0100h disables EM1 (chatbot source, [unv]). QD75MH4: speed limit 750000->500000, JOG limit 500000, accel/decel 1000 ms; `config.yaml` accel/decel 1000, spin_up_s 1.0. Review fixes S1 (M463 includes SVOK), S2 (`wait_servo_on(timeout=10)`), S3 (M466 NEEDAL; M463 includes NOT M466), S4 (GUI warning). GUI max_rpm 3000, table 3000/2700/2400/2100. Backups `_backup/s1s2_*`, `s3s4_*`. |
| 2026-12-19 | Doc consolidation (this rewrite). Limits vs config reconciled (no change). User report on spindle (see 1). |

## 3. Open questions
Group A (joints/safety):
- A1 which tier was last set; which QD75/driver values changed. A2 override actually used. A3 tier-D behaviour [unv].
- A4 J2 PC limits -115/+108 vs QD75 -112/+105; J3 -36 vs -35.
- A5 `ACC1_MS` 1000 vs proposed 600 (old note said 500). A6 SHF-20 code and torque values. A7 PA14 J1 vs J2 direction. A8 PA13 J1 reads 0100 vs doc 0111h. A9 Pr.15 and parameters written to PLC. A10 Pr number of Rotation direction. A11 J1 noise (PA09/PA08/PB06 changed). A12 last D325=9 read. A13 QD75 behaviour at soft limit mid-run.
- A14 rack insert height 140.5 assumed. A15 J2/J3 brakes, J4 10A/10B, HG-KR vs MR-JE. A16 stale `config.ini` comment "BAC B" above `speed_limit_pps`. A17 final override step. A18 bit protrusion beyond EEF (add to `d_tool` before real drilling). A19 planner zero-length PTP raises IndexError (code bug, report only). A20 workpiece top z 100 vs 150; pole 850 vs 750. A21 `man (1)/ROBOT_2.STEP` 152 MB not in git.
Group B (spindle):
- B1 motor/brake model. B2 Pr.2=262144 vs nameplate. B3 PA04=0100h. B4 EM1 substitute. B5 absolute vs incremental. B6 OPR before INC. B7 identifier Da.1..Da.4, Md.108/Cd.100/Y1 addresses. B8 Md.20 32-bit overflow (~72 min one-way; angle jump 7296 units). B9 external input selection. B10 JOG limit written + accel. B11 torque limit for threading. B12 `hex_offset_deg`, `chuck_len_mm`, `release_revs`. B13 forward direction. B14 module error 0862. B15 Axis 2..4 "unused". B16 real GX compile/ALIGN/TURNS results (no log).

## 4. Pending work (priority order)
1. Real safety I/O (E-stop, limit pins into `IO_MAP`), servo-on logic, tower lamp, OPR homing, J2/J3 brakes.
2. Tier D: verify on machine (JOG +-5 deg direction check first), then record real limits with numbers, then raise override stepwise (see safety.md).
3. Spindle: log real results (B16); align tool-change points (B12); torque limit for threading.
4. Measure bit protrusion -> `d_tool`; rack insert height; workpiece top z.
5. Real camera: buy/mount, calibrate, capture training images (vision.md); then closed-loop drilling.
6. Complete drilling process on real machine; put `ROBOT_2.STEP` under version control or document its source.
7. Fix reported code issues only when asked: A19, A16.
