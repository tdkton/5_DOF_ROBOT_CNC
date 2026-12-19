# I/O, device map, symbols
Src: old docs 06, 08, PLC_Device_Map (read 2026-12-19). Tags: [run] ran, [read] read from code/doc, [inf] inferred, [unv] unverified. Blank = truly blank, never invent addresses (rule 6).

## 1. PLC / QD75D4 link
CPU Q10UDEH `192.168.250.52:5010`, MC protocol 3E binary (`pymcprotocol` Type3E). **One MC connection only** (GX monitor, plc_cli, GUI "PLC thật", ptp_list conflict). QD75D4 at I/O 0A0 (U0A). QD75MH4 (spindle) at 020 (U02).
Positioning data: manual ABS = No.600; trajectory No.1..590. Staging table D1000+16k (16 words/segment): identifier, ref-axis speed, 4 target axes (32-bit each).

## 2. QD75D4 signals [read]
| Dir | Signal | Addr |
|---|---|---|
| X | READY (common) | X0A0 |
| X | axis error | X0A8/A9/AA/AB |
| X | BUSY | X0AC..AF |
| X | start complete | X0B0..B3 |
| X | positioning complete | X0B4..B7 (unused) |
| Y | PLC READY | Y0A0 (`:= SM400`) |
| Y | stop | Y0A4..A7 |
| Y | JOG+ | Y0A8/AA/AC/AE |
| Y | JOG- | Y0A9/AB/AD/AF |
| Y | start | Y0B0..B3 |
External connector: PULSE/SIGN, DOG (PM-L25, unused: no homing), FLS/RLS (not present), STOP/EMG, drive READY(RD), CR. Wiring-check table in old doc was blank.

## 3. Safety inputs `IO_MAP` (Shared/qd75_defs.py) — EMPTY [read]
No real pins. Bench: force M110, M111, M116 ON via Device Test (only with nobody/mech in path). M116 never rises unless all 6 mapped (then `M116 := SM400`).
| key | bit | meaning |
|---|---|---|
| estop_ok | M110 | 1=OK |
| door_closed | M111 | 1=closed |
| alarm_1..4 | M112..M115 | 1=alarm; alarm_1=Axis1(J2, drv3), alarm_2=Axis2(J1, drv4), alarm_3=Axis3(J4, drv1), alarm_4=Axis4(J3, drv2) |
To map: edit IO_MAP, back up to `_backup\`, run gen_plc.py (only when asked), il_test.py must stay 29/29. E-stop/door use NC contacts; measure ALM polarity, don't assume. Existing modules (PLANNING.md): QX42P in, QY82P out; start addresses unknown.
Unassigned I/O wishlist: Start/Stop/Reset buttons, mode switch, spindle ready/alarm, tool sensor, air pressure, SON x4, driver RES, tower light (idea for D325: 0/9 red, 1 yellow, 3 flash green, 4 solid green; not implemented), buzzer, valves.
**Hard safety chain (all UNDONE)**: E-stop cuts EMG/EM2 of 4 drivers independent of PLC; E-stop cuts spindle power; hard limit switches to FLS/RLS; fence+door switch; brakes J2/J3 or self-locking gearbox (else arm drops on power loss); ALM/RD wired back; 4 PM-L25 home sensors.

## 4. Joint/axis/cabinet
J1=Axis2=cabinet 4 (drv4); J2=Axis1=cabinet 3 (drv3); J3=Axis4=cabinet 2 (drv2); J4=Axis3=cabinet 1 (drv1). Python = joint order; PLC = axis order (`drive.axis_order`, `qd75_axis = 2,1,4,3`).

## 5. D devices [read]
| Dev | Meaning |
|---|---|
| D100/110/120/130 (+2 speed, +4 JOG speed) | manual dest/speed/JOG speed Axis1..4 |
| D200/240/250/260 (+0..5) | axis state: pos, speed, error, warning |
| D210 | trajectory state 0 empty,1 loaded,2 running,3 done,9 fault |
| D211 | Md.44 mirror [unv addr G835] |
| D212..215 | Md.23 axis error codes |
| D220..227 | positions Axis1..4 (low,high) |
| D300 | segment count N (1..590) |
| D320/D321 | command / seq (PC writes both in one MC cmd) |
| D322/323/324 | ack / result (1 ok, 9 rejected) / reason |
| D325 | system state 0 unsafe,1 safe not homed,3 ready,4 running,9 fault |
| D327/D328 | reference axis 1..4 / max run time (0.1 s, 0 = no check) |
| D330/D331 | heartbeat (PC increments) / internal copy |
| D332..336 | internals (copied count, per-scan count, mult result, FOR index) |
| D337/338/339 | 0.1 s counters: heartbeat lost / run timeout / reset wait |
| D340..347 | expected positions 4 axes (32-bit, axis order); D348/349 tolerance (default 50 pulses, ≤32767) |
| D350..365 | tolerance bounds; D370/371 compare temps |
| D500..D534 | spindle (P_SPINDL) |
| D1000..D10439 | staging table 590x16 |
Command codes (D320): 1 LOAD, 2 RUN, 3 STOP, 4 RESET, 5 CONFIRM (home). Reject reasons: see plc/plc_program.md.

## 6. M / SM devices [read]
Per axis (M20/40/50/60 base): +0 ABS run, +1 manual-stop latch, +2 stop, +3 reset, +4 JOG+, +5 JOG-, +6 start request (M26/46/56/66).
M100 HW safe; M101 auto-enable (computed, **unused**); M102 manual enable; M103 heartbeat lost; M104 home confirmed (lost when M100=0); M106 D330 changed; M107 stop latch; M108 stop request 1 scan; M109 run timeout; M110..M115 safety aliases; M116 all mapped; M118 waiting reset; M120..M128 latches (120 estop, 121 door, 122..125 alarm1..4, 126 axis error, 128 timeout); M139 any latch; M200..M205 cmd (200 new,201..205 LOAD/RUN/STOP/RESET/CONFIRM); M209 accepted; M210 loading; M216 any BUSY; M217 any axis error; M218 BUSY prev; M219 0.1 s one-scan pulse; M220 SM410 prev; M221 borrow bit; M230 all axes in position, M241..244 per axis; M300..M311 button prev (edge); M450..M467 spindle.
SM400 always ON; SM402 first scan after RUN; SM410 0.1 s clock.

## 7. Buffer memory (QD75, U0A) [read; Md.44 unv]
Md.20 pos `G800+100(i-1)` (2w); Md.22 speed G804; Md.23 error G806; Md.24 warning G807; Md.44 G835 [unv]. Cd.3 start data No. `G1500+100(i-1)`; Cd.5 error reset G1502+; Cd.17 JOG speed G1518+ (≤ Pr.31). Positioning data No.n at `2000+6000(i-1)+10(n-1)` (10 words). Pr.34 S-curve=1. Identifier codes 0100H (ABS 1 axis), 1A53H/1A50H (ABS4 mid/last) [unv].

## 8. Config symbols
`home_offset_deg` -90,90,-90,-90; drilling pitch -90°; world frame mm, z=0 table, `flip_y=true`; `d_tool` ≈250 mm (add drill length before real drilling); `MAX_SEG`=590; `MIN_REF_PULSE`=3; `ptp_tool_v_mm_s`=250 @override 1.0; anti-vibration `T ≥ N/f_min`, f_min=3 Hz; `straight_tol_mm`=0.5. Drill cycle: PTP above hole → descend → wait `settle_s` → (retract -0.5 → peck `peck_mm` → retract)* → lift.
Tiers: A override 0.1 soft ±14°; B 0.25, ±44° (QD75 ±45°); C 0.5; D 1.0. Tier B Pr.8 = 37500/60000/5000/50000 (axis order). Live numbers: `PC_Code/config.ini`.
Driver terms: PA05, PA06/07, PA11/12, PA13/14, PB03, PC43 (MR-JE)/PC01 (MR-J3) = AL.52 level, PD01, SON, EM2/EM1, LSP/LSN, RD, ALM, AL.50/51/52/35. FakeLink = `PLC_Simulation/fake_plc.py`; real-home confirm string `XAC NHAN`.
