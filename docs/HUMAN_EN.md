# ThuanMan RobotCNC in 5 minutes (for you, the owner)
As of 2026-12-19. Claude manages the repo now; the detailed docs are written for Claude. This page is the human version.

## What it is
A small 4-joint robot arm that drills holes. A separate servo motor spins the drill bit (it is not a joint). Python on the PC plans the motion; a Mitsubishi PLC (Q10UDEH) with a positioning module (QD75D4) turns it into pulses for four servo drivers; gearboxes (1:120, 100, 100, 20) move the joints.

## How a move happens
1. PC computes a smooth path (septic polynomial; S-curve while drilling) for all 4 joints at once.
2. PC cuts it into about 50 ms pieces (max 590) in motor pulses and checks limits.
3. PC writes the pieces to the PLC over Ethernet (one connection only).
4. PLC checks safety and the command, copies the pieces to the QD75, which drives the four axes together.
5. PC compares the final pulse count with the plan.
Watch out: joint order J1..J4 is not the QD75 axis order (J2, J1, J4, J3). Python hides this; PLC side does not.

## What works
- Done offline: 3D simulation, kinematics, trajectories, segmentation, fake PLC, PLC logic tests 29/29, spindle tests 51/51.
- Real machine: runs at speed tier B, override up to 0.25. The PLC spindle program is loaded and has drilled for real (your report, not logged).
- Tier D (faster, wider limits) is set in config and QD75, but not verified on the machine.

## What is missing (honest list)
Real safety inputs (E-stop pins not mapped), servo-on logic, tower lamp, homing, brakes on J2/J3, real camera, accurate tool-change points, measured bit length. Also unclear: whether J4's driver is 10A or 10B, and whether the motors suit the MR-JE drivers.

## Safety rules that always apply
- Nothing runs on the real PLC unless you ask explicitly. Simulation is the default.
- No raising speed tier, no `--allow-fast`, no limit edits without your request.
- Claude never invents alarm codes, parameter numbers or pin addresses; gaps are stated as gaps.
- Only you decide commit/push.

## Where things are
`docs/INDEX.md` is the map. Key files: `system/overview.md` (architecture), `system/status_log.md` (history, open questions, to-do), `safety/safety.md`, `ops/operations.md`. Live numbers: `PC_Code/config.ini`. Vietnamese originals: zip next to the repo (`ThuanMan_md_VN_2026-12-19.zip`).

## Next steps (suggested)
1. Wire and map real safety inputs. 2. Verify tier D on the machine with a small JOG test, then log real limits. 3. Log the spindle results. 4. Measure the bit length. 5. Mount and calibrate a real camera, then automatic drilling.
