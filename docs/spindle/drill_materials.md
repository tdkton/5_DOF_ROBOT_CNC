# Drill bits and materials (cutting data)

2026-12-22. Source: user message + table image 2026-12-22 [user data]. Derived columns [inf] (arithmetic only). Machine-readable copy: `PC_Code/drill_materials.yaml` (read by `robot/cam2/drill.py`, `tools/drill_run.py`, GUI VẬN HÀNH > ⑤ Khoan). `config.ini` / `config.yaml` still hold the OLD bit set (section 5).

## 1. Bit set (rack slots)
| Slot | G1 | G2 | G3 | G4 |
|---|---|---|---|---|
| Ø (mm) | 3.0 | 3.5 | 4.0 | 5.0 |
| Icon (GUI) | circle | square | triangle | star |
| Protrusion beyond clamp face (mm) | 40 | 45 | 50 | 55 |
- Rule (user): slots always sorted ascending, G1 = smallest ... G4 = largest. Any future set must keep this order.
- Replaces 2.0 / 2.5 / 3.0 / 3.5 (user 2026-12-10). No 2.5 mm bit any more, so the old 70 % rpm factor for it is dropped.
- Protrusion = bit length sticking out of the ER11 clamp face (user measured 2026-12-22: 4 / 4.5 / 5 / 5.5 cm). `d_tool` = 217.27 ends at the clamp face, so tip = EEF − protrusion along the spindle axis; drill_run plans EEF z = tip z + protrusion. Not yet cross-checked by a touch test on the machine.
- Smallest Ø gap = 0.5 mm (3.0/3.5, 3.5/4.0); 4.0/5.0 gap = 1.0 mm (matters for camera 1 snap, `vision/vision.md`).

## 2. Max drilling speed
- **Drilling spindle speed must not exceed 1400 rpm** (user). Separate from `spindle.max_rpm` = 3000 in `config.yaml` (motor/QD75 cap). All table values are <= 1240, so they are OK.

## 3. Cutting table (user)
One feed F per material, used for all 4 bits. Spindle speed n per bit = n(4.0) x 4.0/Ø. That keeps cutting speed constant; the user's rounding is to 5 rpm.
| Material | F (mm/min) | n Ø3.0 | n Ø3.5 | n Ø4.0 | n Ø5.0 |
|---|---|---|---|---|---|
| % vs Ø4.0 | | 133 % | 114 % | 100 % | 80 % |
| Plywood (ván ép) | 70 | 935 | 800 | 700 | 560 |
| Bakelite | 32 | 855 | 730 | 640 | 510 |
| POM | 80 | 1065 | 915 | 800 | 640 |
| PVC foam | 140 | 1240 | 1065 | 930 | 745 |

## 4. Derived [inf]
| Material | F (mm/s) | Vc at Ø4.0 (m/min) = π·4·n/1000 | feed/rev f = F/n (mm/rev) Ø3.0 / 3.5 / 4.0 / 5.0 |
|---|---|---|---|
| Plywood | 1.17 | 8.8 | 0.075 / 0.088 / 0.100 / 0.125 |
| Bakelite | 0.53 | 8.0 | 0.037 / 0.044 / 0.050 / 0.063 |
| POM | 1.33 | 10.1 | 0.075 / 0.087 / 0.100 / 0.125 |
| PVC foam | 2.33 | 11.7 | 0.113 / 0.131 / 0.151 / 0.188 |
- All F are below `drilling.feed_max_mm_s` = 4.0 mm/s.
- Spin-up: at accel 1000 ms per 3000 rpm, reaching 1240 rpm takes about 0.41 s. That is below `drilling.spin_up_s` = 1.2 s, so OK.

## 5. Gaps vs code/config (NOT changed; change only on request, rule 7)
| Item | Now | Needed |
|---|---|---|
| `config.ini [drill_set] diameters_mm` | 2.0, 2.5, 3.0, 3.5 | 3.0, 3.5, 4.0, 5.0 (camera 1 snaps to this list; `robot/vision_tool.py`, sim bit meshes) |
| `config.yaml drilling.rpm_by_diameter_mm` | 2.0:3000 ... 3.5:2100 (> 1400) | per material x Ø (table above); no material key exists |
| `config.yaml drilling.default_rpm` | 3000 | <= 1400 |
| Feed model | single `feed_per_rev_mm` 0.03 x rpm/60 | constant F per material: f varies by Ø, so one `feed_per_rev` cannot express it. Needs a code change (feed_mm_min per material). |
| Drill rpm cap 1400 | not enforced | separate cap from `spindle.max_rpm` |
| Material + depth selection | built 2026-12-22: GUI VẬN HÀNH > ⑤ Khoan + `tools/drill_run.py` (reads drill_materials.yaml, not config.yaml) | the old `drilling.*` path (`tool_cycle_run --drill`, `drill_job.py`) still uses config.yaml |

## 5b. Operator inputs (user 2026-12-22; GUI built, see `vision/camera2.md`)
- The operator clicks drill points on the **camera 2** image in the GUI (confirmed 2026-12-22).
- Bit per point is chosen by icon: circle / square / triangle / star = G1 / G2 / G3 / G4 = 3.0 / 3.5 / 4.0 / 5.0 mm (confirmed).
- Drill depth is chosen in **5 ... 12 mm** (confirmed; the user first wrote 0.5–1.2 mm, meant cm).
- Stock thickness = **15 mm for all 4 materials** (confirmed). Depth ≤ 12 < 15, so holes are blind; at least 3 mm stays under the hole [inf]. Depth is measured from the moment the bit tip touches the workpiece top, so depth = tip travel below the top face (confirmed). Tip z at the bottom = top − depth, i.e. 118 − 12 = 106 at worst, ≥ 3 mm above the plate [inf]. The full-Ø part of the hole is shallower by the tip cone, ≈ 0.3·Ø = 0.9 to 1.5 mm [inf].
- Workpiece top z = fixture plate top + 15. The CAD plate top is 103 (`work_area.FIX_PLATE_TOP`), giving 118 [inf]. config still says `fixture_height_mm` = 100 and `[workpiece] thickness_mm` = 50 (old, not changed).
- Camera 2 also has to recognise the material (one of the 4 in section 3) and choose F / n from it. **No dedicated light can be mounted**; user says ambient light varies little.

## 6. Open (ask user)
- Peck drilling for bakelite (low F) or for deep holes? `dwell_bottom_s` is not wired into the planner.
- Protrusion measured (section 1); still to verify by touching a known point with each bit before real drilling.
- Effective feed = F x override (planner scales the feed segment by override): at 0.35, plywood 70 -> ~24.5 mm/min. Ask whether feed should be exempt from override.
