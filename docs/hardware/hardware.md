# Hardware: joints, drives, QD75D4, pulse chain
Sources merged (VN originals in ../ThuanMan_md_VN_2026-12-19.zip): Hardware_Design, Truyen_Dong_QD75_Driver_HopSo, driver_para_set, robot_part, QD75D4_Cau_Hinh. Tags: [run]=ran on HW/sim, [read]=read from code/image, [inf]=inferred, [unv]=unverified. Live numbers: PC_Code/config.ini ([drive],[safety_tier],[soft_limits]) wins over any number here.

## 1. Layout
- 4 joints J1..J4 + tool. PLC Q10UDEH + QD75D4 (I/O 0A0) -> 4 pulse drivers. 4 optical limit sensors PM-L25 for home. 2 cameras: work area, tool-check area.
- J1..J3 = MR-JE-40A (400 W, HG-K family; CAD says HG-KR43 [unv]); J4 = MR-J3-10A (100 W HF-KP13) [unv: 10A vs 10B; 10B = SSCNET, takes no pulses].
- Tool/spindle: servo MR-J3-10B via SSCNET on QD75MH4 (I/O 020, U02), own axis, not a joint (since 2026-12-17). See spindle/spindle.md. Old spindle BS52 400 W 48 VDC is gone.
- **Joint <-> QD75 axis (ALWAYS convert at PLC boundary):**

| joint | QD75 axis | driver | cabinet slot | gear N | motor |
|---|---|---|---|---|---|
| J1 base | Axis2 | MR-JE-40A | drv4 | 1:120 | 400W HG-K* |
| J2 shoulder | Axis1 | MR-JE-40A | drv3 | 1:100 | 400W HG-K* |
| J3 elbow | Axis4 | MR-JE-40A | drv2 | 1:100 | 400W HG-K* |
| J4 wrist | Axis3 | MR-J3-10A | drv1 | 1:20 | 100W HF-KP13 |
config.ini `qd75_axis = 2,1,4,3`; PC arrays are joint-ordered, PLC data axis-ordered (`drive.axis_order`).
- Encoders [unv]: HG-KN 17 bit=131072 (MR-JE) / HG-KR 22 bit (MR-J4 motor, doubtful with MR-JE) / HF-KP 18 bit=262144. MR Configurator2 shows "Motor encoder resolution" (Axis1 read: 131072).

## 2. Pulse chain
`QD75 cmd c --[gear AP/(AL*AM)]--> pulse p --[driver PA05: 10000 pulse/rev]--> motor rev --[1:N]--> joint q`
- p = dir * q[deg] * 10000*N/360 ; f[pps] = |qdot|*10000*N/360 ; n_motor[rpm] = |qdot|*N/6.
- Example J1 90deg = 300000 pulses = 30 motor rev.
- QD75 gear MUST be 1 (Pr.2=Pr.3=10000, Pr.4=1). History: Pr.3 was 20000 (gear 0.5, robot moved half); .gxw now 10000. PC refuses to send if qd75_ap/(qd75_al*qd75_am) != 1.

| | J1 | J2 | J3 | J4 |
|---|---|---|---|---|
| N | 120 | 100 | 100 | 20 |
| pulse/deg | 3333.33 | 2777.78 | 2777.78 | 555.56 |
| deg/pulse | 0.0003 | 0.00036 | 0.00036 | 0.0018 |
| pulse/joint rev | 1.2M | 1.0M | 1.0M | 200k |
| tip mm per pulse (arm ~500/450/330/250) | 0.0026 | 0.0028 | 0.0021 | 0.0079 |
Resolution is far finer than mechanics (backlash/elasticity dominate).

Speeds at config v_max (J1 60, J2 45, J3 60, J4 30 deg/s): 200000/125000/166667/16667 pps; motor 1200/750/1000/100 rpm (<=40% of 3000 rpm rated). v_max is set by mechanics/vibration (Harmonic, 3D-printed wrist), not motor.
With uniform Pr.8=200000 J4 could reach 360 deg/s (12x v_max) => QD75 gave no J4 speed protection; Pr.8 must be per axis. Initial accel 1000 ms trapezoid gave J4 360 deg/s^2 vs a_max 40 (9x).
Interpolation: Pr.20=1 (reference-axis speed) REQUIRED for 4-axis linear interpolation (else error 523). PC picks reference axis per move (largest joint travel); QD75 derives other axes by distance ratio so partner axes may exceed set speed -> `check_segments` checks Pr.8 of EACH axis.
Accel definition: trapezoid a=Pr.8/t; S-curve 100%: peak 2*Pr.8/t. Pr.9/Pr.10 (accel/decel time 0) for S-curve 100% from a_max: t = 2*Pr.8/(a_max*pulse/deg).

## 3. QD75D4 parameters (Axis order! Axis1=J2, Axis2=J1, Axis3=J4, Axis4=J3)
.gxw read (4 axes identical) [read]: Pr.1=3 pulse; Pr.2=10000; Pr.3=10000; Pr.4=1; PULSE/SIGN, negative logic (GX image 2026-11-30: pulse output mode 0 PULSE/SIGN on all 4); Pr.8=200000 (old); Pr.9/10=1000 ms; trapezoid; soft limit ±2^31 (=off); in-position 100; torque limit 300%; JOG limit 20000. Ladder program inside .gxw is compressed/unreadable. Connection: Ethernet 192.168.250.52:5010 (hex 1392 = 5010 dec).
GX screenshots 2026-11-30 (before/after Pr.8 edit): docs/img/qd75_pr_2026-11-30_*.png; GX showed params already at tier D [read], D behaviour on machine [unv].

Per-tier targets (Pr.8/Pr.12/13/JOG) live in safety/safety.md + config.ini. Tier A reference values (axis order 1,2,3,4):
| param | A | note |
|---|---|---|
| Pr.8 pps | 15000/24000/2000/20000 | old uniform value is 8..100x tier A |
| Pr.9/10 ms | 2400/1050/1620/1050 | S-curve 100% |
| Pr.25/28 ms | 1000 all (code `ACC1_MS=1000` in qd75_trajectory.py) | old doc proposed 500 for Axis1; code value 1000 wins |
| Pr.12/13 | ±41600/±50000/±8300/±41600 (±15 deg) | meaningful only after homing; "Sending current value" mode (Pr.14) advised |
| JOG limit | 13000/16000/1600/13000 | J4 JOG 20000 pps = 36 deg/s (too fast) |
| Pr.20 | 1 on all 4 | mandatory |
| S-curve | 100% | rapid-stop decel 600/300/400/300 ms |
Full-range soft limits (config [soft_limits], axis order): -115..108 / -170..170 / -35..175 / -35..175 deg => Pr.13 -319444/-566667/-19444/-97222, Pr.12 +300000/+566667/+97222/+486111 (assumes home=0 pulse at 0 deg, dir=+1; flip sign+swap if dir -1). q3+q4>=0 involves 2 joints: QD75 CANNOT check it, PC only.
JOG proposal ~10 deg/s: 27000/33000/5500/27000 pps. Sudden-stop 200..300 ms.
Names are certain, Pr numbers from memory [unv]: find by NAME in GX Works2.

### Positioning identifier [unv, check on module]
Assumed bits: Da.1 b1-0, Da.5 b3-2, Da.3 b5-4, Da.4 b7-6, Da.2 b15-8; ABS 1-axis = 0100H (G2000), ABS 4-axis linear = 1A53H (continuous path, middle) / 1A50H (end). 1-minute check: enter lines in Positioning data, read G2000 (also G8000,G14000,G20000) in Buffer Memory Monitor. Fix in `Shared/qd75_defs.py` CTRL_ABS1/CTRL_ABS4 then regen PLC.
Other unverified: Cd.17 JOG speed (1518), Md.44 (835), Cd.3 start-axis (G1500/1600/1700/1800 by ref axis); ST syntax (Z-index buffer writes, FOR with D reg, hex literal); QD75MH4 present at 020 (must be).

### Per-axis device table (single-axis/manual, axis order)
| | Ax1(J2) | Ax2(J1) | Ax3(J4) | Ax4(J3) |
|---|---|---|---|---|
| target D (32b) | D100 | D110 | D120 | D130 |
| speed D | D102 | D112 | D122 | D132 |
| JOG speed D | D104 | D114 | D124 | D134 |
| Md.20 pos | D200 | D240 | D250 | D260 |
| Md.22 speed | D202 | D242 | D252 | D262 |
| warn/err | D204/D205 | D244/D245 | D254/D255 | D264/D265 |
| M abs/stop/reset/JOG+/JOG- | M20/22/23/24/25 | M40/42/43/44/45 | M50/52/53/54/55 | M60/62/63/64/65 |
| X READY/err/BUSY/startdone | X0A0/X0A8/X0AC/X0B0 | X0A9/X0AD/X0B1 | X0AA/X0AE/X0B2 | X0AB/X0AF/X0B3 |
| Y stop/JOG+/JOG-/start | Y0A4/A8/A9/B0 | Y0A5/AA/AB/B1 | Y0A6/AC/AD/B2 | Y0A7/AE/AF/B3 |
Trajectory table (D1000+16k staging: Ax1 +6/7, Ax2 +8/9, Ax3 +10/11, Ax4 +12/13), err D212..D215, pos D220..D227, Md.20 buffer G800/900/1000/1100. Single-axis cmd writes positioning data No.600, trajectory uses No.1..590. Old single-axis cmds (D100/D102/M20 in plc_comm.py) control Axis1=J2 ONLY.

## 4. Drivers (MR-JE-40A x3, MR-J3-10A x1)
Names certain, PA/PB/PC numbers from memory & differ MR-JE vs MR-J3 [unv]; `*` params need driver power cycle.
- **DECIDED: PA05 = 10000** (no. of cmd input pulses per rev) on all 4. MR-JE: PA21 digit0=1 selects PA05 (0 = PA06/PA07). MR-J3: PA05!=0 makes PA06/PA07 ignored. Only ONE method. Reason: driver adapts to encoder, no need to know 17/22 bit; Axis1 image already 10000. Fallback CMX/CDV (PA06/PA07): 17bit 8192/625; 18bit 16384/625; 22bit 262144/625 (needs PA05=0 on MR-J3 / PA21 digit0=0 on MR-JE). Default PA06=PA07=1 => 10000 pulses = 0.076 rev (JOG barely moves).
- MR Configurator2 path: Parameter Setting > Position control > Electronic Gear; choose "No. of cmd input pulses per rev", enter 10000, OK, Write, power-cycle, Read back.
- Pulse form PA13: pulse train with sign, NEGATIVE logic, <=1 Mpps (hex 0111h in doc [unv]; J1 driver actually reads 0100 and works: 2 JOG directions OK, 10000 pulses=1 rev). Do not use positive logic. PA14 rotation dir: invert in ONE place only (PA14 | config.ini `dir` | QD75 rotation dir). Wiring: QD75D4 is line driver -> PP/PG, NP/NG of CN1, not OPC.
- Protection (tier A, then raise per tier by safety/safety.md): PA11/PA12 torque limits 15% (J2,J1,J3) / 30% (J4) — most important guard for Harmonic SHF-20 + 3D-printed parts; raise 5% at a time if AL.50/51 or sag. AL.52 error-excessive level: **MR-JE = PC43, MR-J3 = PC01** (MR-JE PC01 = accel time const [ms], never set 1); tier A 1 rev (J1,J2,J3) / 0.2 rev (J4, level unit 0.1 rev); never fixed 0.5 rev (lag at speed is 2..3 rev); set = 2.5 x measured Droop pulses. Default 0 ~ 3 rev = J1 9 deg, J2/J3 10.8, J4 54 deg. PA10 in-position 20 pulses (100 pulses = 0.18 deg J4 = 0.8 mm tip). PB03 position cmd filter ~50 ms (primary delay) removes 20 Hz stair of 50 ms segments. PA01 position mode (MR-JE 1000h, MR-J3 0000h). PA08 autotune keep default until tuned.
- Torque: T_joint = T_motor*N*eta (Harmonic eta .6-.8); HG-K 400W ~1.3 rated/3.8 peak Nm, HF-KP13 ~0.32/0.95; joint rated ~109/91/91/4.5 Nm; driver torque limit must stay BELOW Harmonic SHF-20 peak: T_lim% = 100*T_harm_peak/(T_motor_rated*N*eta). J4 gravity torque of spindle ~2.6 Nm ~ 50% rated.
- Signals required ON for motion: SON (PLC does NOT drive it; self-ON via PD01 or hardwire) [spindle has own Servo ON in P_SPINDL], EM2/EM1 closed, LSP/LSN ON (PD01 auto), RD/ALM to QD75 READY else QD75 may refuse start, CR optional.
- J1 driver values read 2026-11-30 (software labels column "Axis1" though it is J1=QD75 Axis2): PA01 1000, PA05 10000, PA08 0001->user set 0002, PA09 16->12->10 (quieter, more droop), PB06 7->24, PB03/04 0, PB07/08/09/10 15.0/37.0/823/33.7 (auto at mode1), PA10 100, PA11/12 15.0%, PA13 0100, PA14 0, PC01/02 0, PC43/PC73 0. Observed: noise at low speed in both Configurator2 JOG (loud 100 rpm, quiet 300) and GX (loud 10000 pps=60 rpm, quiet 50000 pps=300 rpm) => likely mechanical stick-slip [inf]. 1 rpm = 166.7 pps.
- Only Axis1 driver confirmed (PA05=10000, enc 131072). Axis2/3/4 + J4 MR-J3-10A PA05 NOT confirmed [unv] — fill after reading.

## 5. Bring-up/verification order (stop at first failure)
1 Read motor labels (encoder bits; J4 = 10A?). 2 Read & back up all driver params. 3 Set PA05, PA13, PA14, PA10/11/12, PC43|PC01, PB03; write; power-cycle; read back. 4 Motors off gearbox: +10000 pulses = EXACTLY 1 motor rev (each axis incl. J4; also "Cumulative command pulses" in Configurator2). Half rev => QD75 gear wrong. Inching amount in Positioning Test must be 0. 5 Direction vs sim. 6 Gearbox on: +10 deg/axis (J1 33333, J2/J3 27778, J4 5556 pulses) measured with angle gauge, error <1%. 7 Offline sim check (`python -m robot.qd75_verify --demo ptp --override 0.2`, 8 checks). 8 PLC loaded, servo off: `tools/qd75_live_compare.py` read-only. 9 Motors off: 4-axis run `--demo ptp --override 0.1 --run` compares Md.20 vs simulated pulse train (end pulses must match). 10 Tier A with load.
No-motion diagnostics: Cumulative pulses rising but motor still => PA05 not 10000; rises 1-2 pulses then stops => inching !=0; not rising => PLC overwriting JOG Y (Y0A8..AF)/stop Y (Y0A4..A7) every scan (set PLC STOP or remove programs for GX/Configurator test); JOG slower than set => Pr.8 < JOG speed (Axis3 only 5000 pps tier B, 2000 tier A).

## 6. Mechanical parts (OLD CAD model, not re-checked vs ROBOT_2) [unv]
Old model parts: BASE (fixed; J1 motor HG-KR43 hangs under plate, slewing bearing ~Ø115x56), bottom (table 800x600x30 display only), LINK1 assembly = shoulder J2 drive (servo HG-KR43 horizontal + coupling + Harmonic SHF-20-xxx-2UH Ø95x56; exact ratio unknown), LINK2 upper arm (belt channel, motor for J3 near shoulder, pulley at elbow => J3 belt-driven [inf]), LINK3 forearm (Ø134 flange; may house J4 drive [unv]), LINK4 wrist disc, partlink4 spindle clamp, HTNC spindle (CAD Ø65 vs real BS52 Ø52, now replaced). Sim treats all parts as solid Al; masses/inertias in trajectory/limits docs are estimates. Mass table to fill (volume cm3: BASE 1036, noi_base 167, bat_noi 80, servo 326, coupling 15, SHF 219, LINK2 844, LINK3 356, LINK4 59, partlink4 457). Tool `PC_Code/tools/ve_hinh_part.py` regenerates Hardware/robot_part/*.png + parts.json. Current model = man (1)/ROBOT_2.STEP (see pc/limits_workspace.md).
