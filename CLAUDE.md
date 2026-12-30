# CLAUDE.md - ThuanMan RobotCNC
Loaded every session; keep <= ~8 KB. Details live in `docs/` (start `docs/INDEX.md`). Never paste long content here.

## Language
User speaks Vietnamese: **reply in Vietnamese, short, state what was verified and what was not.** Docs are English, terse, written for Claude (human overviews: `docs/HUMAN_VI.md`, `docs/HUMAN_EN.md`).

## Role
Claude is the repo manager. The user being "owner" does NOT lift physical-safety rules below.

## System (1 paragraph)
4-DOF drilling robot J1..J4 (spindle = separate servo MR-J3-10B on QD75MH4, not a joint, no q5; "5DOF" in folder name is a relic). PC Python plans trajectory, splits into ~50 ms pulse segments (<=590) -> PLC Q10UDEH (MC protocol `192.168.250.52:5010`, 8 ST programs, one connection only) -> QD75D4 -> drivers (J1-J3 MR-JE-40A, J4 MR-J3-10A) -> gears 1:120/100/100/20. **Joint<->axis: Axis1=J2, Axis2=J1, Axis3=J4, Axis4=J3**; Python arrays are joint-ordered, reorder only at PLC read/write (`drive.axis_order`). Windows 11, PowerShell, Python `PC_Code\.venv\Scripts\python.exe`, git branch `main`, remote `origin` = `https://github.com/tdkton/5_DOF_ROBOT_CNC`.

## State (2026-12-19; full: `docs/system/status_log.md`)
- Real runs so far only at tier B, override <= 0.25 (`ptp_list.py --real --confirm-home`). `config.ini` says tier D / `override_max=0.45`. Defaults (GUI, CLI, JOG) 0.4 since 2026-12-28 (user); GUI cap raised to 0.45 on 2026-12-28 by user (real > 0.25 not logged); tier-D behaviour on machine unverified.
- Spindle `P_SPINDL` loaded and used for real drilling (user report, unlogged); tool-change points not aligned.
- 2026-12-27 torque thread tightening (PLC cmd 7 TIGHTEN, `tool_change.tighten_mode`, `turns` = old behaviour): ON since 2026-12-28 at 40 %, new PLC program loaded (first real G1 load OK: 6.6 turns, 30.3 % at limit 30); threshold not tuned. Unload stays by turns. **Rollback / old versions: next section.**
- Not done: real safety pins (`IO_MAP` empty), servo-on, tower lamp, OPR homing, J2/J3 brakes, real camera.
- Live numbers: `PC_Code/config.ini` (Grep by `[section]`), `PC_Code/config.yaml`, `Shared/qd75_defs.py`. Docs never override them.

## Rollback of torque tightening (keep the backup, never delete or overwrite)
Full pre-change set, same tree as repo: `_backup/truoc_siet_torque_20261227_du_bo/` (code, `st/`, `ladder/`, `config.yaml`, GUI, tests, `ThuanMan_RobotCNC_2.gxw`, `ThuanMan_RobotCNC_2_Readbyme.gxw`; git HEAD does NOT hold this state). Only when user asks; spindle must be EMPTY (torque-loaded bits need the angle in `PC_Code/calibration/thread_angle.json`).
1. Lightest: `tighten_mode: turns` (GUI: CALIBRATION > Thử nạp/nhả). New PLC program still runs all old commands.
2. PC back: copy only the affected files from the backup (check newer edits first; do not overwrite newer `config.yaml` numbers). Old PC code works with the new PLC program.
3. PLC back: user reloads the old .gxw / old `st/08_P_SPINDLE.st` in GX Works2. D559 may keep the stale value 2: set it to 0. New PC code then detects the old program (D559 = 0) and refuses torque mode only.

## RULES (mandatory)
1. Do not edit or add code (`.py .st .m .ini .yaml .bat`, ladder) unless the user clearly asks. Default = read + edit `.md` in `docs/`. Found a bug: report, do not fix.
2. Do not run `Mitsubishi_Code/gen_plc.py` unless asked; if asked, back up to `_backup\` first. Never hand-edit `st/*.st`, `ladder/*`; change `gen_plc.py` / `Shared/qd75_defs.py`, regenerate, run `PLC_Simulation/il_test.py`.
3. Never run `--real`, never write the real PLC, never open MC connection to `192.168.250.52` unless explicitly asked. Default = simulation.
4. Do not raise safety tier, use `--allow-fast`, or change `[safety_tier]`, `[soft_limits]`, `speed_limit_pps` unless asked.
5. Do not fabricate QD75 error codes, Pr/PA/PC numbers, X/Y addresses, device names. Not in project -> say "not in project".
6. Report with tags: ran / read code / inferred / unverified.
7. Changing a number in `config.ini` / `qd75_defs`: list affected docs first.
8. Commit/push only when asked. Commit messages end with `Co-Authored-By: Claude <noreply@anthropic.com>` when committing.
9. Do not spawn subagents unless the user asks.
10. Code comments: no diacritics. `config.ini` / `config.yaml`: Vietnamese with diacritics, UTF-8 no BOM, LF, `;` comments only in ini.
11. Docs go only in `docs/` (root keeps only `CLAUDE.md`, `README.md`). New doc: `docs/<area>/name.md`, add to `docs/INDEX.md`, header line with date + sources + confidence.
12. Do not write new docs unprompted. Only write docs that help Claude grasp the system, or when asked. State changes: one line in `docs/system/status_log.md`, no new files or report files.
13. Never read or grep `PC_Code/.venv`.

## Do not touch / move / rename (code loads them)
`man (1)/ROBOT_2.STEP`, `CAD_Design/Assem_Ga_Dao_4c.STEP`, `Shared/`, `PLC_Simulation/`, `Mitsubishi_Code/`, `PC_Code/`, `Matlab_Simulation/`, `PC_Code/logs/`. Read-blocked in `.claude/settings.json`: `_backup/ _trash/ un_use/ "man (1)/" CAD_Design/ PC_Code/logs/ assets/meshes|cache` and binaries (step, stl, glb, vtp, drawio, gif, zip, mp4, pkl, SLDPRT/SLDASM). Need CAD numbers: `PC_Code/assets/cad_report.json` or `docs/pc/limits_workspace.md`.

## Top traps (full: `docs/ops/faults.md`)
- Axis order != joint order. PLC allows 1 MC connection (GX monitor, plc_cli, GUI "real PLC", ptp_list conflict).
- `plc_job.py` skips soft-limit and `override_max` checks (only `ptp_list.py` applies them).
- Every `--real` asks `yes` (GUI: yes button / preview gate). Exception (user, 2026-12-28): physical RESET button held 2 s = consent, GUI runs lift then home with no yes. `--confirm-home` only sends CONFIRM; without it D325 must already be 3 or the run refuses.
- `q34_min_deg=0` insufficient at tier B; do not raise positive (loses home). PLC limits only Pr.12/13 per axis; q3+q4, `z_min`, `[reach_limit]` PC-only.
- PA05 = 10000 decided. Fake QD75 = trapezoid: geometry trusted, timing off by tens of %.
- EEF (`d_tool`) = ER11 face; bit protrusion per slot in `drill_materials.yaml`, added to z by all drill paths (`vision_tool.tool_bit`, 2026-12-24). Never pass raw z_top to `planner.hole`. Tool-change moves: collision without bit.

## Token saving
Grep headings (`^#`) then Read ranges on files >20 KB. Query `config.ini` by Grep `^\[section\]`. Verify by program (Grep -c, `git diff --stat`, `il_test.py`) instead of reading. Long runs: write results to file, reply 1-2 lines + path. Link `docs/<area>/file` instead of copying.

## Doc map
`docs/INDEX.md` (by task + legacy-name map) -> `system/overview.md`, `system/status_log.md`, `hardware/`, `plc/`, `pc/`, `spindle/`, `vision/`, `safety/`, `ops/`.
