# Spindle servo, tool load/unload, jog

> **2026-12-28: slot G4 (Ø6.0, protrusion 75 mm) removed from software.** Only G1..G3 exist (`N_SLOT = 3` in `robot/config.py`); G4 / "4 bits" / star icon below is history. The physical rack block keeps its 4th hole, so the mesh and collision boxes are unchanged. Unknown held bit is still treated as 75 mm long (`run_check.UNKNOWN_BIT`).

Updated 2026-12-19. Sources: old spindle_servo, 23, 24, 29, Quy_Trinh_De_Xuat (all read). Tags: [run]=simulated run, [read]=read from code/docs, [inf]=inferred, [unv]=unverified on hardware.
User report 2026-12-19 (no log, no numbers): `P_SPINDL` loaded, tested, ran real drilling. Tool-change points NOT precisely aligned yet (hex_offset_deg, chuck_len_mm, wait point).

## 1. Facts
- Spindle = MR-J3-10B (SSCNET) on QD75MH4 (I/O 020, U02), own axis (Axis 1 of the module). NOT a joint, no q5. 10000 units = 1 rev [measured 2026-12-17]. Brake: 24 V permanent, always released, no brake logic [inf: ok only because spindle is horizontal].
- PLC program `08_P_SPINDLE` (POU name in GX Works2 `P_SPINDL`, ≤8 chars). Scan order: P_IN→P_SAFE→P_CMD→P_TRAJ→P_MANUAL→P_FAULT→P_OUT→P_SPINDL. One `RUN` line in `03_P_CMD`. Free devices D500–D533, M450–M467.
- Sim tests [run 2026-12-19]: `sp_test.py` 51/51, `il_test.py` 29/29, `demo_tool_cycle.py` 42 steps (load G1→drill 2 holes→unload→home; home error 0 pulses, D520=0).

## 2. PLC interface (spindle block)
- Cmd D500, seq D501, ack D502, result D503 (1 ok / 9 rejected), reason D504, state D505 (0 stop,1 JOG fwd,2 JOG rev,3 decel,4 align/turns,9 fault), align error D506, angle D507 (0..9999), D510–513 speeds/turns/distance, D514 hex angle, D515 index period, D516 tol, D518–519 positioning speed, D520 RACKREQ (rack lock), D521/522 timeout/counter, D523 Md.26 (21 Servo OFF, 20 servo not connected, 3 JOG, 8 positioning, 0 wait, −1 error), D530–535 internal, M450–467 flags.
- Commands: 1 RUN_F, 2 RUN_R, 3 STOP, 4 ALIGN, 5 TURNS, 6 RESET, 7 TIGHTEN (forward INC, max D512, torque limit D540 %; 2026-12-27; on the real PLC since 2026-12-28, first G1 load OK).
- TIGHTEN regs: PC writes D540 limit 1..100 %, D541 hold x0.1 s, D542 relax units; PLC writes D543 phase, D544 counter, D545 result (1 touched, 2 max turns not touched, 3 droop not cleared), D546 Md.104 (0.1 %), D547 peak, D548 droop, D550-553 real pos start/end (Md.101), D554 end angle, D559 program version (>=2 has TIGHTEN, old = 0). Sets M466, so M463 = 0 until PC checks turns, writes D514 = end angle and ALIGNs (no move). End angle per bit: `PC_Code/calibration/thread_angle.json` (`plc_link/thread_store.py`); unload aligns to it, then reverse TURNS as before. Details: `siet_ren_theo_torque.md`.
- Reject reasons: 1 M100 unsafe; 2 M139 latch; 3 heartbeat lost; 4 QD75MH4 not READY; 5 spindle axis error; 6 speed≤0; 7 reverse while not stopped; 8 decel/align/turns busy; 9 robot running (D210=2); 10 bad distance; 11 already rotating; 12 unknown cmd; 13 bad period/angle; 14 rack mode forbids free rotation (in `03_P_CMD`: robot cannot RUN into rack unless hex aligned); 15 servo not ON; 16 bad torque limit / hold / relax.
- Servo ON: `U02\G1551 := 0` (Cd.100) and `Y021 := M100 ∧ ¬M139 ∧ X020`. `Spindle.wait_servo_on(timeout=10)` before first command in `tool_cycle.execute`.
- Buffer addr: Md.20=800 [confirmed]; Md.23=806, Cd.3=1500, Cd.5=1502, Cd.17=1518, data from 2000, READY +0, ERR +8, BUSY +C [unv, check manual].
- Python link: `plc_link/spindle_link.py`; sim: QD75MH4 fake in `fake_plc.py`/`il_sim.py`.

## 3. Hex alignment (drill-chuck align logic)
- `index_deg` ∈ {360,180,90,45} → period 10000/5000/2500/1250 units; 60° unsupported.
- ALIGN is forward only, ≤1 period. `e = (angle mod period) − hex_offset`. Aligned ⇔ stopped ∧ |e|≤tol ∧ servo ON ∧ ¬M466 → M463. TURNS = N whole revs keeping angle; angle re-checked after each rotation. Align BEFORE each rack entry (load and unload), since spindle stops at any angle after drilling.
- Md.20 is 32-bit: 2³² mod 10000 = 7296, so first wrap ≈72 min one-way at 3000 rpm [read]. Power loss resets Md.20 to 0 unless absolute position used (is machine absolute? unknown: test power cycle).
- `hex_offset_deg` = reference angle only, NO teaching [usr 2026-12-20: spindle outer thread is round; the hex is on the bit, which sits fixed in the rack socket during load]. Any constant value works (0.0 ok) if it is the SAME for load and unload: load = ALIGN to D514 then whole-rev TURNS (angle unchanged), so the bit leaves the rack at angle D514; drilling spins freely; unload ALIGNs forward (≤1 rev) to the same D514, so the bit hex matches the socket again [read `08_P_SPINDLE.st`, `tool_cycle.py`; not verified on machine]. Do not change `hex_offset_deg` between a load and its unload. Angle is lost on power cycle, servo OFF (M466) or thread slip while a bit is on the spindle: remove the bit by hand then. Tolerance `align_tol_deg` 1° may be too coarse for the socket: check by eye at G2 [unv]. No angle check at unload (user decided 2026-12-20).
- Do not use J2/J3 hand-lowering tricks: J2/J3 brakes not done; no one under arm.

## 4. Wiring QD75MH4 → MR-J3-10B [read, unv on device]
- Only SSCNET CN1→CN1A; CN3 unconnected. EM1 disabled by PA04=`0100h` (verify in manual; Notion "PA04=1" invalid). MBR/ALM unavailable. Dip: SW1=0, SW2-1 OFF, SW2-2 OFF. Look up: PA03 `*ABS`, PA02 `**REG`, PA14 `*POL`, PA19 `*BLK`. PA05/06/07 are manufacturer settings: do NOT copy PA05=10000 from J1–J3. PA15 stays 4000. Notion pin numbers conflict: do not use.
- **No E-stop at servo.** Before real spindle drilling need alternative cutoff: PLC M100/heartbeat decel stop + contactor on L1/L2/L3 in E-stop chain [inf]. Brake 24 V must be stable and present before servo.
- QD75MH4: Pr.22 FLS/RLS Positive, STOP Negative (Positive+unwired gave error 106). No OPR by DOG. Open: does QD75MH4 need OPR before INC?
- Notion pin numbers conflict: ignore.

## 5. QD75MH4 Axis 1 parameters [read]
- AP=262144, AL=10000, unit pulse; speed limit 500000 (3000 rpm = 500000 units/s); JOG limit must be written to module (was 600000, set 500000; confirm). Accel/decel 1000 ms (code matches; 300 proposed). OPR incomplete = "Execute positioning" (fixes error 547). In-position 100 pulse (want ≤10). Torque limit 300% (lower for thread loading). External input signal selection=1 (servo amp), 0 proposed. Current feed value = 0 (Md.20 updates during JOG; measured 0→5116). Forced stop=1 Invalid. Stroke limit ±2³¹.
- Errors met 2026-12-17: 108 (Servo OFF) → reset/Servo ON; 106 (STOP Positive unwired) → STOP Negative. After that JOG worked and +10000 = 1 rev measured. Pr.25/28: code 1000 ms wins over 500 in old note.

## 6. Speeds
- `config.yaml`: drilling `rpm_by_diameter_mm` = Bakelite row of drill_materials (Ø3.0→855, 3.5→730, 4.0→640, 6.0→425 [inf]; bit set 2026-12-26; was Ø2.0→3000 ... 3.5→2100), `default_rpm` 510 (`max_rpm` 3000), feed const 32 mm/min via `trajectory.feed_mm_s` 0.5333 (was 0.03 mm/rev; `feed_max_mm_s` 4), tool_change rpm 20 (was 60, then 10; user 2026-12-20; 5 revs ≈ 15 s + accel; PLC timeout 60 s), `align_rpm` 20. 2800–4000 rpm table and feed are starting hints, not from motor model or material [unv]: check motor nameplate.

## 7. `config.yaml` sections (UTF-8, diacritics, loaded by `robot/yaml_cfg.py`, strict check; bad yaml or missing PyYAML halts GUI and ptp_list)
`spindle`; `tool_change` (`mouth_z_mm` 130 = real rack mouth height, null = model 120.5; approach_mm 17, press_mm 23, lift_mm 27 [G2 trajectory fixed by user 2026-12-20: z 209.5/147/107/157], `load_turns` [G1..G4] = 6.8/6.5/6.5/6.5 per hole, step 0.1 [user 2026-12-26; GUI box in CALIBRATION > Thử nạp/nhả, `gui/turns_box.py`]; `ToolChange.thread(k)` → whole revs (TURNS) + remainder (ALIGN forward) + release = ceil(load + 0.5) whole revs (G1 8, others 7), because TURNS = whole revs and ALIGN = forward only; replaces revs / load_extra_deg / release_revs. Never change a hole's value while its bit is on the spindle (unload angle = load remainder), load_direction, release_revs, lift_mm 50, rpm 60, chuck_len_mm 30 [assumed, measure]); `jog` (steps_mm, default_step_mm, override, max_total_offset_mm; `jog.line=false` rejected); drilling params. `dwell_bottom_s` not yet wired to `planner.hole`. `planner.load_plan`/`trajectory.load_limits` read yaml (null keys = unchanged).

## 8. Tool change process
- Load cycle (G2, `mouth_z_mm` 130): wait z 209.5 (G4: 220, long bit) → approach 147 → align + lock D520 → press 107 (23 mm below rack face) → `load_turns` forward at 20 rpm (whole turns, then ALIGN for the remainder) → lift 157 → unlock → home. Run with jog + spindle via the `calib` command (`PC_Code/calibration/`, usage `ops/calib_command.md`; sim-tested only). G2: 6 whole turns + ALIGN +180 deg, unload ALIGN to 180 deg + 7 reverse turns; G1: 6 + 288 deg, unload at 288 deg + 8; same in `calib`, `tool_cycle_run`, `drill_run` since 2026-12-26 (the last two did no half turn before). Unload: align, reverse turns (load turns + 0.5, rounded up), lift. Rack: G1..G4 (see `pc/limits_workspace.md`), D520=1 locks rack mode.
- Run: `PC_Code/tools/tool_cycle_run.py --mode load|unload|swap --slot N [--from-slot M] --override 0.25 [--real --confirm-home --step --until K] [--drill]`. Gate: IK/limits → fake PLC → preview → read-only PLC check (M139=0, M100=1, Servo ON) → type `yes` → RESET → run. Error/cancel mid-run: tool stops spindle+axes, does NOT go home, does NOT release D520 → chuck may be inside rack: withdraw vertically, read Md.20, RESET before rerun. Joint angles at G1–G4 ≈79–84° exceed tier B ±45°: real runs only at tier D, verified [unv].
- GUI: zone ④ spindle (0–3000 rpm, "send to real PLC" + type `yes`), zone ③ jog ±X±Y±Z (0.2–5 cm, straight line, blocked + red when beyond z_min/reach), "Read point" button. Real-PLC jog branch written, never run on machine [unv] (via `run_moves`, RESET each step, needs D325=3). `PC_Code/tools/plc_reset.py [--check]` clears M139 latch.
- Do NOT: use `--allow-fast`, raise override over 0.25 first time, change `hex_offset_deg` between a load and its unload (hex teaching not needed, see §3), let others type `yes`, keep GX monitor open (single MC connection).

## 9. Real-run order (checklist, proposal [inf])
0. Guard area, hand by E-stop; ping PLC; close GX monitor/GUI live view; after PLC power/STOP→RUN force M110, M111, M116=1, RESET robot; `plc_reset.py --check` needs M139=0, M110=M111=M116=1, Y021=1, Md.26≠20/21; robot home, chuck EMPTY, G1 holds bit (unload slot empty).
1. Spin test no bit, outside rack: 60 rpm, note direction ("forward"= thread-tightening = Md.20 increasing; wrong → change QD75MH4 rotation direction or PA14, NOT config.yaml); 300→1000→2000→3000, listen for noise/vibration/heat; "holding N units/s" check (60 rpm=10000); STOP. Stop if wrong direction/odd Md.26/unexpected reject.
2. Measure `chuck_len_mm` (gap spindle body–rack top at press = z_tip+chuck_len−120.5 ≥ `clearance_min_mm` 2). Bit length only needed before `--drill` (add to `d_tool`).
3. Teach `hex_offset_deg` (section 3).
4. `--mode load --slot 1 --step --until 3 --real --confirm-home --override 0.25`: PTP above → wait point (30 mm above rack) → align; verify hex aligned (<~1° = `align_tol_deg`) by eye.
5. Full load with `--step`: lock D520 → press 10 mm → 5 turns → lift → unlock. Hex enters socket without force, thread direction right, no jam.
6. `--mode unload`, then `--mode swap --from-slot 2 --slot 1`. Remove `--step` only when trusted. `--drill` untried.
Log after: real direction, D507/hex_offset (and power-cycle result), chuck_len, each step result (tool step no., D505/D506/D504, Md.26, D520, joints, screenshot).

## 10. Open items (user to confirm)
Motor nameplate + brake 24 V; E-stop substitute for EM1; manual lookups (PA04/PA03/PA02, L1/L2/L3, Pr.22, errors 104/105, OPR before INC, X/Y and buffer addresses); J4 driver 10A or 10B (old note: only one MR-J3-10B?); JOG limit written to module; teach hex_offset_deg; chuck_len_mm; hole_offset_mm; whether 5 reverse turns unthread; bit length into d_tool; power-loss behaviour of Md.20. Compile `08_P_SPINDLE.st` and `03_P_CMD.st` in GX Works2 (ST syntax unverified, though user says loaded).

## 11. Old proposal (2026-11, historical)
Auto-drill flow: startup (safety, homing, tool check) → camera marks → HMI confirm → group holes by Ø → per group: spindle off, return old bit, load new, YOLO tool check (intact/Ø/length/runout, backlight) → per hole: spindle on (rpm by material), PTP, descend, dwell 0.3–0.5 s, peck drill, retract, every N holes break check → end: spindle off, return bit, blow chips, final photo, report. Reach annulus ≈350–505 mm when tool points down. Through-holes: depth = thickness + ~0.3·Ø, backing plate mandatory. Open: Ø from YOLO mark or operator; surface height manual or sensor; N per material. Old BS52 driver text obsolete (spindle is MR-J3-10B). See `vision/vision.md`.
