# Camera 2: calibration, drill-point picking, drilling run (for Claude)

2026-12-22. Sources: code written this day (`PC_Code/robot/cam2/`, `gui/drill_panel.py`, `tools/drill_run.py`, `tools/cam2_tool.py`, `tools/cam2_selftest.py`), user statements 2026-12-22. Confidence: code + sim/synthetic tests [ran]; NOTHING run on the real camera or the real PLC [unverified]. Operator guide (Vietnamese): `vision/camera2_huong_dan.md`.

## 1. User facts (confirmed 2026-12-22)
- Camera 2 looks straight down over the drilling area (`config.ini [camera_work]`: lens at (0, 400, ~635), pitch 90; sim ~0.48 mm/px at z 118, 1280x918 sim image).
- Jobs: (1) pixel -> robot XY for points the operator picks on the camera 2 image, (2) material recognition. No dedicated light; ambient light varies little.
- Icons circle / square / triangle / star = G1..G4 = Ø 3.0 / 3.5 / 4.0 / 5.0. Bit protrusion beyond the clamp face = 40 / 45 / 50 / 55 mm.
- Depth 5..12 mm, measured from first tip contact. Stock 15 mm for all materials. Max drilling rpm 1400. Cutting table: `spindle/drill_materials.md`.
- Operator wants manual trims in config: rotation about z, shift in x and y.

## 2. Files
| File | Role |
|---|---|
| `PC_Code/cam2_config.yaml` | camera index/resolution/exposure/focus (null = auto; 2026-12-23 locked index 0, focus 16, exposure -6 at camera ~65 cm), ArUco dict, touch ids 0-11, fixed ids 40-43, marker 30 mm, ChArUco 9x6/25/18, holdout 3, ransac 3 px, max_error 1.5 mm (was 1.0, raised 2026-12-22 by user: hardware cannot reach 1 mm), drift 0.5 mm, `plate_z_mm` (null = from touches), `trim:` offset_x/offset_y/rot_z_deg/pivot (0, 390) |
| `PC_Code/drill_materials.yaml` | bits (slot, Ø, icon, protrusion), materials (F mm/min, n per Ø), max 1400, depth 5..12, thickness 15, min_floor 2 |
| `robot/cam2/config.py` | loaders, `save_trim` (rewrites only the 5 trim values, keeps comments) |
| `robot/cam2/model.py` | `CameraModel`: K, dist, R, t, affine residual A (2x3), trim; `to_robot(uv, z)`, `robot_to_pixel`, `project`, `from_sim()`, JSON save/load; `load_model()` = calib JSON if present else sim (source='sim') |
| `robot/cam2/markers.py` | ArUco detect (centre = diagonal intersection, subpix corners), printable sheet, ChArUco board/image |
| `robot/cam2/calibrate.py` | `intrinsics_charuco`, `solve_extrinsics(pairs)` (SQPNP+RANSAC, LM refine, holdout, optional affine kept only if holdout improves), `drift_reference/drift_check` |
| `robot/cam2/drill.py` | `DrillPoint`, `Job` (JSON), `point_params`, `check_job` (depth range, floor, clamp gap >= 10, work region margin 5), `groups` (held bit first, then G1..G4) |
| `robot/cam2/material.py` | features (Lab mean/std after white-balance on a reference ROI, uniform LBP 10 bins, gradient coherence, log std) + per-class diagonal Gaussian, reject > 4.0 |
| `robot/cam2/source.py` | real camera grab (CAP_DSHOW, drop + average frames), file read (unicode path), sim image (`WorkVision.render`) |
| `tools/cam2_tool.py` | CLI: sheet, list, find [--save], lock [--save], unlock, grab, intrinsics, detect, touch, pairs, extrinsics, drift-ref, drift, px2robot. Data in `PC_Code/calibration/cam2/` (intrinsics, detected, pairs, cam2_calib.json, print/) |
| `tools/cam2_selftest.py` | synthetic/sim tests, 8 checks |
| `tools/drill_run.py` | drilling CLI on a job JSON; sim by default, `--real --confirm-home [--step] --stdin-keys` |
| `gui/drill_panel.py` | GUI VẬN HÀNH > ⑤ Khoan (CLI tab moved to ⑥) |
| `gui/cam2_calib_panel.py` | GUI CALIBRATION > ④ Camera 2: 6-step wizard (prep/print + camera index -> ChArUco intrinsics -> detect -> touch pairs, X/Y/Z taken from `jogp.last_point` set by JOG "Đọc điểm" -> solve -> drift ref/check + click-to-XY). Same files as `cam2_tool`. Installs `cam2_calib.json` ONLY on pass (backup `cam2_calib_truoc.json`, fail -> `cam2_calib_khongdat.json`). Practice mode (synthetic image `source.sim_marker_image`) writes `*_tap.json` with source='practice', so the drill tab still refuses real runs. Never moves the robot. |

## 3. Conventions
- Pixels: OpenCV centre convention (pixel centre = integer). The sim `Camera.project` uses the corner convention: `from_sim` shifts cx, cy by −0.5. Qt scene x = u + 0.5.
- Sim pose: R rows = [right; −up; f], t = −R·O.
- Pipeline: pixel -> undistort -> ray -> intersect plane z -> A (affine residual) -> trim -> robot XY. Always intersect at the real z of the surface (workpiece top 118). Using the plate plane (103) for points at 118 errs up to 6.5 mm in sim. That is why there is no homography.
- Trim: p' = Rz(rot)(p − pivot) + pivot + (dx, dy), in robot coordinates. Applied in GUI X/Y, job, `px2robot`. Not applied in calibration error metrics or drift.
- z: z_top = plate_z + thickness (103 + 15 = 118). z_bottom = z_top − depth. The planner moves the EEF (= clamp face, `d_tool` 217.27), so EEF z = tip z + protrusion. clamp_gap = protrusion − depth.
- Touch pairs: the JOG "Đọc toạ độ" value is the EEF. `cam2_tool touch --pin L` stores tip z = z_read − L. XY is valid only with the spindle vertical (drilling pitch).
- plate_z after extrinsics = median(touch tip z) − paper (0.1 mm) unless `plate_z_mm` is set.

## 4. drill_run plan
groups -> (unload held, load Gk via `tool_cycle.build_tool_cycle`) -> **lift_out**: straight vertical line to EEF z = max(standby 209.5, mouth + protrusion + 15). Needed because the load cycle ends at mouth + lift_mm = 157, where the bit tip is still 13 to 28 mm inside the rack hole. -> PTP to the first hole's P_safe -> spindle run n -> wait `drilling.spin_up_s` (the spindle never spins near the rack) -> `planner.hole(q, x, y, eef_top, depth)` per point with `plan.feed = F/60` -> spindle stop -> ... -> unload last bit (unless keep_tool) -> PTP home + rack clearance check. Safety flow is reused from `tool_cycle_run` (fake prerun, precheck read-only, XAC NHAN, KeyWatch, execute_guarded, no auto-home on error). Hole numbers in the step log follow the drilling order, not the GUI row number.
- `check_tip_heights`: for every PTP while a bit is held, the minimum tip z over the trajectory (EEF z − protrusion, sampled) must be ≥ max(rack mouth 130, z_top 118) + 5. A failure becomes a plan problem and blocks the run. `held_at` is tracked per step. A negative test with the lift removed flags L1.1 / L3.1 / next-load PTPs (tip down to 103-118). With the lift, the minimum tip is 148 on all PTPs.
- Pre-existing, not fixed (reported): `tool_cycle_run --drill` and the plain load → home PTP have the same pattern. After the load the bit is still in the hole at EEF 157 and the PTP moves sideways. It was written before bit lengths were known.
- Feed is scaled by override (planner `.scaled(k)` on the feed segment). At 0.35, plywood 70 mm/min becomes about 24.5 mm/min [inf from step times: 6 mm in 16.3 s]. Open question for the user.
- Peck = `config.ini [plan]` peck (holes 8-12 mm get 2-3 pecks). `dwell_bottom_s` is not used.
- The preview tip path is the EEF path, not the bit tip.

## 5. GUI (VẬN HÀNH > ⑤ Khoan)
- Left side:
  - icon palette (drag) over an image view;
  - drop = new point; points can be dragged to move; right-click = depth / change bit / delete;
  - wheel = zoom; the green dashed line is the work-region boundary at z_top (`vision_work.in_region` margin 0);
  - hover readout shows u, v -> X, Y;
  - image sources: sim image, open file, grab camera 2 (asks first).
- Right side:
  - model status: red "CHƯA HIỆU CHUẨN" when source = sim;
  - material, plate z, thickness, held bit, keep bit, override (max 0.35), step mode;
  - trim spinboxes + "Lưu vào cam2_config.yaml";
  - point table (#, bit, u, v, X, Y, depth, protrusion, bottom z, n, F, status);
  - job save/open;
  - Sim -> XEM TRƯỚC, CHẠY THẬT, Bước tiếp, STOP, log.
- DepthDialog: section drawing (clamp, protruding bit, stock 15, plate), a large red protrusion label, slider + spinbox 5..12 step 0.5, bottom z / floor gap / clamp gap / EEF z / n, F, problems. Scope: this point, all points with the same bit, or all points. It opens on drop when "Hỏi độ sâu khi thả" is ticked.
- Real run is refused when the model is sim (not calibrated) or the job has problems. It uses ConfirmRealDialog + `free_plc_for_cli` (one MC connection) and writes `PC_Code/jobs/cam2_job.json`.

## 6. Test results [ran 2026-12-22]
- `cam2_selftest.py`: 8/8 pass.
  - ChArUco intrinsics on 18 synthetic views: fx error 0.05 %, rms 0.17 px.
  - Extrinsics from 12 noisy touches (0.15 mm, 0.3 px): holdout max 0.46 mm; on z 118 grid max 0.34 mm.
  - Wrong plane (103) errs 6.5 mm.
  - Marker centre on warped sheet: max 0.58 px.
  - Trim round-trip OK.
  - Drift: 3 px shift -> 1.44 mm, flagged.
  - Material on SYNTHETIC textures: 100/100. This means nothing for real images.
  - Drill params checks OK.
- `cam2_tool` end-to-end on a synthetic marker image (detect -> 12 touch -> extrinsics): holdout 0.13 mm. Test outputs were deleted afterwards, so the GUI is again "CHƯA HIỆU CHUẨN".
- `drill_run` sim after the lift fix:
  - 3 points G1/G2/G1: prerun PASS;
  - 4 points G1/G4/G1/G3 (POM): 85 moves, prerun PASS, home, D520 = 0, tip ≥ 148 on held PTPs.
- GUI Sim button run: exit 0, "CHAY THU GIA LAP: DAT".
- `save_trim` was tested on a scratch copy: it writes the 5 values and keeps the comments.
- GUI offscreen: 4 dropped points map back to the robot XY they were placed at, trim dx shifts X, DepthDialog renders, the Sim button runs drill_run.

## 6a. Real camera 2 (measured 2026-12-23) [ran]
Live values: `PC_Code/cam2_config.yaml` camera:, `PC_Code/calibration/cam2/cam2_intrinsics.json`. Redo all below if the camera is moved / refocused.
- Device: Windows index 0 (index 2 = another camera), DirectShow, 1920x1080; YUY2 5 fps, MJPG 30 fps (set FOURCC after width/height). Model name not recorded.
- Mount: centre ~650 mm above table (user, raised from 620), looking straight down; real arm comes diagonally from the right (differs from config.ini [camera_work] model: pole (0,600), arm along -y).
- Locks: focus 16 (manual range 0..250, sharp 10..25), exposure -6 (auto reports -4 but image = -6), AF/AE off on every open.
- Intrinsics (ChArUco 9x6, square 21.7 mm / marker 15.62 mm as printed at ~86.8 %): 24/24 images, rms 0.186 px, per-image 0.12..0.27 px.
  fx 1146.9, fy 1149.3 (+-3.8), cx 1009.1, cy 569.5; dist k1 0.0059, k2 -0.1119, p1 0.0039, p2 0.0018, k3 0.2736.
- Coverage: board corners only in x ~640..1600 px (all y). Undistort shift <= 5.5 px inside; 60..105 px at image corners = extrapolation, untrusted. Fixture plate lies at x ~780..1240 px (covered).
- Scale cross-check: fx -> plate ~550 mm from camera, ~0.48 mm/px; touch-marker sheet also printed ~87 % (irrelevant: only centres used).
- Not done: steps 2-5 (touch pairs, extrinsics, holdout mm, drift ref).

## 7. Unverified / open
- Real camera (index, resolution, exposure lock), real intrinsics, real marker detection under shop light, real material samples.
- `d_tool` to the real clamp face and the protrusion values: touch a known point with each bit before drilling.
- Pointed touch pin: length, runout. The user asked what it is; it is a hardened pointed rod in the ER11 clamp, used only for calibration.
- `config.ini [drill_set]`, `config.yaml drilling`, `[workpiece] thickness 50`, `fixture_height_mm 100` are still old. drill_run does not read them for cutting data, but camera 1 / old drill paths do.
- Print sheets: deterministic (dict + ids + sizes from cam2_config.yaml), print once. Touch-marker size and print scale do NOT enter the math (only centres; XYZ comes from the touch); uniform ChArUco scale does not change K/dist. So the "measure the edge, fix marker_mm" hint (GUI step 0 HELP text, cam2_tool sheet message) is unnecessary; not yet removed from code. `markers_cham.png` is ~245 x 214 mm: taller than A4 (210). PNGs carry NO dpi metadata (checked), so "print 100 %" gives ~3x size at 96 dpi: the guide (§2.1a) says A4 landscape, fit to page, grayscale high quality, matte paper, keep ≥5 mm white quiet zone.
- ID clash [ran check]: ChArUco 9x6 board ids are 0..26 (OpenCV default), overlapping touch ids 0..11. Guide §3.0a says never have the board and touch markers in one frame. Proposed (needs user OK, before printing): `touch_ids` 27..38. Fixed markers 40–43 stay on the frame permanently.
- Focus/exposure lock (2026-12-23): `source.open_camera` applies `camera.focus` (AF off) and `camera.exposure` (AE manual) on every open. `source.auto_lock` picks exposure by matching auto-mode mean brightness (CAP_PROP_EXPOSURE read in auto mode is stale: reported -4, real image = -6), then sweeps focus (range found by probing: set out of range returns False and get keeps old value; this camera 0..250) maximizing Laplacian variance around markers (median of 3 frames after 15-frame settle). `source.find_camera` picks the index seeing most touch/fixed markers. GUI step 0 buttons: Tu tim camera / Khoa net + sang / Ve tu dong. Live view (2026-12-23): `source.LiveCamera` (background thread, `camera.live_fourcc` MJPG -> 30 fps at 1920x1080; YUY2 only 5 fps; FOURCC must be set AFTER width/height); GUI toggle "Xem truc tiep", QTimer 50 ms, aruco detect every 3rd tick; Grab while live = `LiveCamera.average()` (measured ChArUco corners MJPG vs YUY2 0.12 px mean = YUY2 repeatability 0.105 px); stops on leaving the tab / quit. Re-lock after moving camera, then redo intrinsics.
- First real-camera test planned by the user for 2026-12-23. Checklist in camera2_huong_dan.md §2.4 (camera model, autofocus, actual resolution, 16/16 detection, drift between two idle grabs, intrinsics rms, holdout mm).
- BUG reported, not fixed: `cam2_tool.py extrinsics` installs `cam2_calib.json` even when KHONG DAT (source='calib'), so the drill tab would accept real runs. GUI wizard installs only on pass.
- JOG steps (config.yaml jog.steps_mm, since 2026-12-22): 0.2, 0.5, 1, 2, 5, 10, 20, 50 mm (was 2..50; jog.py accepts 0.2..50). Guide section 3.5 still prefers 'slide the marker under the pin' + measured gap (Z entered = Z read - gap) because every real step needs XAC NHAN. 0.2 mm on the real robot untested; gear backlash unmeasured (approach from one side). GUI step-3 HELP 'buoc nho 0,2 mm' is now correct.
- Calibration wizard `gui/cam2_calib_panel.py` (CALIBRATION > ④ Camera 2): tested only on a synthetic image [ran], not on the real camera / JOG [unverified].
- Material recognition NOT usable (checked 2026-12-22): operator picks material manually in the drill tab (-> n, F). Have: `material.py` classifier, 100/100 on synthetic textures in cam2_selftest [ran]. Missing: real samples, trained model (`calibration/cam2/material_model.json` absent), capture/label/train tool (no GUI, no cam2_tool command), drill-tab "recognise" button. Plan if asked: 10-20 real images per material at several times of day; training tool; button only SUGGESTS material + confidence, operator confirms.
- Rack geometry vs the new bit lengths is unchecked: during load/unload the EEF goes down to the press point (mouth − 23 = 107). With G4 (55 mm) the tip would be about 78 mm below the mouth. Real hole depth / holder design is not in the project. Ask the user before real tool changes with long bits.
- Wizard step 3 has "Dua robot toi" (JogPanel.goto_point / plan_goto): line up to target z if lower, then PTP; tip default 100 mm above plate at work-area centre (0, 417.5); sim or real per JOG "Gui xuong PLC THAT" box (XAC NHAN, needs D325=3, no auto confirm-home). No collision check vs camera column (600, 0). Sim tested offscreen; real untested.
