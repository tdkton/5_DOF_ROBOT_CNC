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
| Spindle servo MR-J3-B loses parameters after power cycle: cause, fix via QD75MH4 flash ROM (Vietnamese, to do 2026-12-28) | spindle/28_12_servo_mr_j3_b_mat_parameter.md |
| Physical STOP / START / RESET buttons on QD75D4 DOG pins (spare: CHG pins): pins, bits, behaviour, load + test order (Vietnamese; code done, fake PLC only) | spindle/28_12_servo_mr_j3_b_mat_parameter.md (section 8) |
| Torque-based thread tightening: design, GX load, threshold, staged real test (Vietnamese; ON since 2026-12-28 at 40 %, tuning not done) | spindle/siet_ren_theo_torque.md |
| Bit set G1..G3 (3.0/3.5/4.0; G4 removed 2026-12-28), materials, feed F + rpm table, 1400 rpm cap | spindle/drill_materials.md |
| Camera, vision, auto drilling plan | vision/vision.md |
| Repainting the workpiece fixture plate (dark matte grey): colour choice, paint, steps, what to retune after (Vietnamese; not done yet) | vision/son_ga_phoi.md |
| Camera 2: calibration (pixel->robot, trims rot z / dx / dy), drag-drop drill points, depth, drill_run CLI, GUI VẬN HÀNH > ⑤ Khoan | vision/camera2.md |
| Camera 2 workpiece sample capture (`GUI_camera2`) + Roboflow labelling guide (Vietnamese) | vision/chup_mau_phoi.md |
| YOLO26s-seg workpiece model: train env, scripts `PC_Code/yolo/`, augmentation, evaluate, enable in drill program (Vietnamese) | vision/huan_luyen_yolo.md |
| Camera 2 operator guide (Vietnamese): calibrate + drill step by step | vision/camera2_huong_dan.md |
| Safety layers, tiers, limits, test D, raising override | safety/safety.md |
| How to run sim / real, power up/down, commands | ops/operations.md |
| Faults, alarms, traps | ops/faults.md |
| calib command (nap/nha/test mui khoan, confirm/no_confirm), how to type it | ops/calib_command.md |
| Casual overview for the owner | HUMAN_EN.md, HUMAN_VI.md |
| Thesis report draft ch.1-4 (Vietnamese, LaTeX math, figures; vision part = proposal) | bao_cao/chuong_1_4/ (md per chapter + BaoCao_Chuong1-4.docx, 2026-12-22) |
| GUI screenshots, all tabs, numbered and explained (Vietnamese report; simulation, fake PLC) | bao_cao/giao_dien_gui/ (GiaoDien_GUI.docx + img/, 2026-12-25) |
| TN04 tool-change reliability + clamp confirmation report (Vietnamese; real data: 27 calibration runs + 2026-12-28 trial from logs + eye check: loads 7/8, unloads 7/7) | bao_cao/TN04_thaymuikhoan.md |
| TN05 homing + servo axis position repeatability report (Vietnamese; real data from logs, command pulses only; mechanical repeatability NOT measured) | bao_cao/TN05_homing_lap_lai_vi_tri.md |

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
