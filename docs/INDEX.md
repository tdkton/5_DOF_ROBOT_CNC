# docs/INDEX (AI entry point)
Written 2026-12-19. All project documentation lives in `docs/`; the only other md files are `CLAUDE.md` and `README.md` at root. Language: English, terse, for the repo manager (Claude). Tags: [run] ran, [read] read, [inf] inferred, [unv] unverified.
The Vietnamese originals (328 files) are zipped at `d:\2_Work\1.project\ThuanMan_md_VN_2026-12-19.zip` (outside repo; only copy).

## Read order
1. `CLAUDE.md` (rules, auto-loaded) 2. `system/overview.md` 3. `system/status_log.md` 4. the one topic doc for the task.
Big files: Grep headings (`^#`) then Read a range.

## By task
| Task | Read |
|---|---|
| Architecture, joint/axis map, change-X-where | system/overview.md |
| State by date, open questions, pending work | system/status_log.md |
| Motors, drivers, QD75 params, wiring | hardware/hardware.md |
| X/Y/D/M device map, symbols | hardware/io_symbols.md |
| PLC ST programs, protocol D320.., gen_plc | plc/plc_program.md |
| PC modules, GUI, CLI, plc_link | pc/pc_software.md |
| Trajectory math, profiles, segmentation, tiers speed | pc/trajectory.md |
| Joint limits, work area, rack, direction, CAD swap | pc/limits_workspace.md |
| Spindle servo, tool change, jog, config.yaml | spindle/spindle.md |
| Camera, vision, auto drilling plan | vision/vision.md |
| Safety layers, tiers, limits, test D, raising override | safety/safety.md |
| How to run sim / real, power up/down, commands | ops/operations.md |
| Faults, alarms, traps | ops/faults.md |
| Casual overview for the owner | HUMAN_EN.md, HUMAN_VI.md |

## Other docs kept
`bao_cao/` (reports: docx/pdf/drawio), `img/` (GX Works2 screenshots, png). Code comments may cite old md names: use the map below.

## Legacy name -> new file
| Old (VN) | New |
|---|---|
| docs/00 MUC_LUC, 01 TONG_QUAN, 09 CAP_NHAT, 20 TRANG_THAI, past_work, confuse_work, future_work/*, Task_Mustdonext, README details | system/ |
| 02 LUU_DO_PLC_ST, Mitsubishi_Code/CAU_TRUC_CODE_PLC | plc/plc_program.md |
| 03 LUU_DO_PC, plc_link/*.md, Matlab_Simulation/README | pc/pc_software.md |
| 04 FAULT, 10 CAM_BAY | ops/faults.md |
| 05 CACH_CHAY, 07 BAT_TAT_MAY, LENH_CHAY_THAT, KET_NOI_PLC_THAT, command_collection | ops/operations.md |
| 06 BANG_GAN_CHAN_XY, 08 TU_DIEN_KY_HIEU, PLC_Device_Map | hardware/io_symbols.md |
| 11 limit, 12-15 (tier B/D), Safety.md, caution | safety/safety.md |
| 16, 17, 18 camera/auto-drill | vision/vision.md |
| 19 DOI_MODEL_ROBOT2, ga_dao, vung_lam_viec, direction, PC_Code/docs/GIOI_HAN_GOC_KHOP | pc/limits_workspace.md |
| PC_Code/docs/{LY_THUYET, QUY_DAO, QUY_HOACH, SO_SANH, TOC_DO}, Robot_Operation/PLANNING | pc/trajectory.md |
| 22-29 spindle, spindle_servo, Quy_Trinh_De_Xuat | spindle/spindle.md |
| Hardware/*.md, Mitsubishi_Code/QD75D4_Cau_Hinh | hardware/hardware.md |
| 21, 30 cleanup reports | dropped (history only; in VN zip) |

## Doc rules
- New doc: `docs/<area>/<name>.md`, add a row above. Header line: date + sources + confidence tags.
- Number lives once (`config.ini`/`config.yaml`/`Shared/qd75_defs.py`); docs link to it.
- Obsolete doc: delete (VN zip + git history keep it); no `un_use` shuffling for md.
- After doc edits: relative-link check.
