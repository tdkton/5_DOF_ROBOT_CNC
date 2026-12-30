# 4-DOF drilling robot CNC (Python PC + Mitsubishi Q10UDEH PLC + QD75D4)

A 4-DOF drilling robot (joints J1..J4); the drill spindle is a separate servo axis (MR-J3-10B via QD75MH4), not a joint. A Python PC program plans trajectories, runs a 3D simulation and GUI, and streams ~50 ms pulse segments (<= 590) over MC protocol to a PLC (8 ST programs), which drives four servos through a QD75D4 positioning module. PLC logic passes 29/29 tests on a software PLC; the real machine has run at low speed (override <= 0.25).

```
PC (Python) --MC/Ethernet--> PLC Q10UDEH --> QD75D4 --> J1-J3 MR-JE-40A, J4 MR-J3-10A, gears 1:120/100/100/20
```

Drill cycle: PTP above hole -> down -> peck feed -> retract. PTP uses a septic profile, feed uses an S-curve.

## Demo
- Video: [docs/media/Video_Demo.mp4](docs/media/Video_Demo.mp4) (~49 MB)
- ![Real robot beside 3D simulation](docs/media/demo_img.png)
- ![Control cabinet](docs/media/Cabinet.jpg)

## Docs
All documentation is in [docs/](docs/INDEX.md) (English, terse). Human overviews: [docs/HUMAN_EN.md](docs/HUMAN_EN.md), [docs/HUMAN_VI.md](docs/HUMAN_VI.md). AI rules: [CLAUDE.md](CLAUDE.md).

## Quick run (simulation only)
See [docs/ops/operations.md](docs/ops/operations.md). Python: `PC_Code\.venv\Scripts\python.exe`. Never use `--real` without reading the safety doc ([docs/safety/safety.md](docs/safety/safety.md)).

## Setup on a new machine (Windows 10/11)
1. Install [Python 3.12](https://www.python.org/downloads/) (tick "Add python.exe to PATH") and Git.
2. `git clone https://github.com/tdkton/5_DOF_ROBOT_CNC.git`
3. In `PC_Code`:
```powershell
python -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements-lock.txt
.venv\Scripts\python.exe main.py
```
Simulation runs without any hardware. Camera indexes, camera calibration and PLC address are those of the original machine: recalibrate before using real hardware. YOLO training needs a separate environment (`PC_Code\yolo\setup_yolo.bat`, NVIDIA GPU).

## Folders
`PC_Code/` Python (robot, gui, plc_link, tools, config.ini/yaml) · `Mitsubishi_Code/` PLC ST generator and output · `PLC_Simulation/` fake PLC + tests · `Shared/` constants · `Matlab_Simulation/` · `docs/` (also `Robot_Operation/`, `hardware/` images + driver files, `media/`).
