# Drill bits and materials (cutting data)

> **2026-12-28: slot G4 (Ø6.0, protrusion 75 mm) removed from software.** Only G1..G3 exist (`N_SLOT = 3` in `robot/config.py`); G4 / "4 bits" / star icon below is history. The physical rack block keeps its 4th hole, so the mesh and collision boxes are unchanged. Unknown held bit is still treated as 75 mm long (`run_check.UNKNOWN_BIT`).

2026-12-22, bit set updated 2026-12-26. Source: user message + table image 2026-12-22 (F, n incl. Ø4.0), bit set + lengths user 2026-12-26 [user data]. Ø6.0 rpm and derived columns [inf] (arithmetic only). Machine-readable copy: `PC_Code/drill_materials.yaml` (read by `robot/cam2/drill.py`, `tools/drill_run.py`, `vision_tool.tool_bit`, GUI). `config.ini [drill_set]` and `config.yaml drilling` match it since 2026-12-24 (section 5).

## 1. Bit set (rack slots)
| Slot | G1 | G2 | G3 | G4 |
|---|---|---|---|---|
| Ø (mm) | 3.0 | 3.5 | 4.0 | 6.0 |
| Total length (mm, `length_mm`, reference only) | 61 | 69 | 75 | 94 |
| Icon (GUI) | circle | square | triangle | star |
| Protrusion from ER11-A nut face (mm) | 42 | 50 | 56 | 75 |
- Rule (user): slots always sorted ascending, G1 = smallest ... G4 = largest. Any future set must keep this order.
- History: 2.0 / 2.5 / 3.0 / 3.5 (2026-12-10) -> 3.0 / 3.5 / 4.0 / 5.0, protrusion 40..55 (2026-12-22) -> 3.0 / 3.5 / 5.0 / 6.0, protrusion 43 / 50 / 65 / 72 (2026-12-24) -> current set (2026-12-26).
- User wrote the 2026-12-26 protrusion as "out of the hex clamp"; total − protrusion = 19 mm for all 4 bits; taken as the same ER11-A nut-face reference as before [inf, not confirmed].
- Rack wait height W1 above the mouth = max(79.5, approach, lift, protrusion + 15) per slot (`tool_cycle.standby_height`): G1..G3 79.5, G4 90 (2026-12-26).
- Protrusion = bit length from the ER11-A nut face, bit clamped over its whole plain shank in the ER11 collet (user 2026-12-24). `d_tool` = 217.27 ends at the CAD ER11 clamp face; **assumed** = nut face. Tip = EEF − protrusion along the spindle axis; all drill paths plan EEF z = tip z + protrusion. Not yet cross-checked by a touch test on the machine.
- Ø gaps: 3.0/3.5 = 0.5 mm, 3.5/4.0 = 0.5 mm, 4.0/6.0 = 2.0 mm (camera 1 snap, `vision/vision.md`). `vision_selftest` all PASS with this set [ran 2026-12-26].
- Reach [ran 2026-12-26, IK at hole top z 100 + protrusion + h_safe 30 and bottom, pitch −90°]: max radius 492.1 (G1) / 490.1 (G2) / 488.5 (G3) / 483.0 (G4) mm vs work-area `reach_rmax` 490. Holes beyond that radius are skipped by the planner (not run). `reach_rmax` not changed.

## 2. Max drilling speed
- **Drilling spindle speed must not exceed 1400 rpm** (user). Separate from `spindle.max_rpm` = 3000 in `config.yaml` (motor/QD75 cap). All table values are <= 1240, so they are OK.

## 3. Cutting table (user)
One feed F per material, used for all 4 bits. Spindle speed n per bit keeps cutting speed constant (n·Ø const); the user's rounding is to 5 rpm. **Ø6.0 column is [inf] (2026-12-24): n6 = n5 x 5/6, rounded to 1 rpm (n5 = the former Ø5.0 bit), not cut-tested.** Ø4.0 column = user table 2026-12-22, restored 2026-12-26.
| Material | F (mm/min) | n Ø3.0 | n Ø3.5 | n Ø4.0 | n Ø6.0 [inf] |
|---|---|---|---|---|---|
| Plywood (ván ép) | 70 | 935 | 800 | 700 | 467 |
| Bakelite | 32 | 855 | 730 | 640 | 425 |
| POM | 80 | 1065 | 915 | 800 | 533 |
| PVC foam | 140 | 1240 | 1065 | 930 | 621 |

## 4. Derived [inf]
| Material | F (mm/s) | Vc at Ø4.0 (m/min) = π·4·n/1000 | feed/rev f = F/n (mm/rev) Ø3.0 / 3.5 / 4.0 / 6.0 |
|---|---|---|---|
| Plywood | 1.17 | 8.8 | 0.075 / 0.088 / 0.100 / 0.150 |
| Bakelite | 0.53 | 8.0 | 0.037 / 0.044 / 0.050 / 0.075 |
| POM | 1.33 | 10.1 | 0.075 / 0.087 / 0.100 / 0.150 |
| PVC foam | 2.33 | 11.7 | 0.113 / 0.131 / 0.151 / 0.225 |
- All F are below `drilling.feed_max_mm_s` = 4.0 mm/s.
- Spin-up: at accel 1000 ms per 3000 rpm, reaching 1240 rpm takes about 0.41 s. That is below `drilling.spin_up_s` = 1.2 s, so OK.

## 5. Code/config sync (changed only on request, rule 7)
| Item | Now | Needed |
|---|---|---|
| `config.ini [drill_set] diameters_mm` | **Done 2026-12-26**: 3.0, 3.5, 4.0, 6.0 (was 3.0, 3.5, 5.0, 6.0) | camera 1 snaps to this list (`robot/vision_tool.py`); `vision_tool.tool_bit(k)` errors if ini and yaml differ. Also synced: `vision_tool.DIAMETERS`, `tools/real_tool_detect.py` (now reads ini), `jobs/sample_plate.json` (remapped G1..G4) |
| `config.yaml drilling.rpm_by_diameter_mm` | **Done 2026-12-26**: Bakelite row 3.0:855 3.5:730 4.0:640 6.0:425 (was 2.0:3000 ... 3.5:2100, > 1400) | per material x Ø (table above); no material key exists, so the old paths run ONE material (Bakelite, slowest); swap by copying another row |
| `config.yaml drilling.default_rpm` | **Done 2026-12-24**: 510 = former Ø5.0 Bakelite, kept 2026-12-26 (only used for a Ø missing from the table) | <= 1400 |
| Feed model | **Done 2026-12-24 without code**: `drilling.feed_per_rev_mm: 0` + `trajectory.feed_mm_s: 0.5333` (= Bakelite F 32 mm/min / 60), constant F for all Ø (was 0.03 mm/rev x rpm/60) | constant F per material. Real feed = nominal x `override` (`planner.line`, feed=True scales `tool_v`): at override 0.35 Bakelite F is ~11 mm/min; applies to `drill_run` too |
| Drill rpm cap 1400 | not enforced | separate cap from `spindle.max_rpm` |
| Material + depth selection | built 2026-12-22: GUI VẬN HÀNH > ⑤ Khoan + `tools/drill_run.py` (reads drill_materials.yaml, not config.yaml) | the old `drilling.*` path (`tool_cycle_run --drill`, `drill_job.py`) still uses config.yaml |

## 5b. Operator inputs (user 2026-12-22; GUI built, see `vision/camera2.md`)
- The operator clicks drill points on the **camera 2** image in the GUI (confirmed 2026-12-22).
- Bit per point is chosen by icon: circle / square / triangle / star = G1 / G2 / G3 / G4 = 3.0 / 3.5 / 4.0 / 6.0 mm (set changed 2026-12-26).
- Drill depth is chosen in **5 ... 12 mm** (confirmed; the user first wrote 0.5–1.2 mm, meant cm).
- Stock thickness: **plywood and PVC foam 20 mm** (user 2026-12-26, `materials.<key>.thickness_mm`), others 15 mm (`stock_thickness_mm`). Mixed jobs: each point uses its own piece (`DrillPoint.thickness`, z and X/Y at that surface). Depth ≤ 12 < 15, so holes are blind; at least 3 mm stays under the hole [inf]. Depth is measured from the moment the bit tip touches the workpiece top, so depth = tip travel below the top face (confirmed). Tip z at the bottom = top − depth, i.e. 118 − 12 = 106 at worst (15 mm stock), ≥ 3 mm above the plate [inf]. The full-Ø part of the hole is shallower by the tip cone, ≈ 0.3·Ø = 0.9 to 1.5 mm [inf].
- Workpiece top z = fixture plate top + thickness. The CAD plate top is 103 (`work_area.FIX_PLATE_TOP`), giving 123 (plywood, PVC foam) / 118 (others) [inf]. config still says `fixture_height_mm` = 100 and `[workpiece] thickness_mm` = 50 (old, not changed).
- Camera 2 also has to recognise the material (one of the 4 in section 3) and choose F / n from it. **No dedicated light can be mounted**; user says ambient light varies little.

## 6. Open (ask user)
- Peck drilling for bakelite (low F) or for deep holes? `dwell_bottom_s` is not wired into the planner.
- Protrusion measured (section 1); still to verify by touching a known point with each bit before real drilling.
- Effective feed = F x override (planner scales the feed segment by override): at 0.4 (default), plywood 70 -> 28 mm/min. Ask whether feed should be exempt from override.
