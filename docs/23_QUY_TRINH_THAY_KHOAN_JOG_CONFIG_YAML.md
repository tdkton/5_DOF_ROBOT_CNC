# 23. Quy trình nạp / nhả mũi khoan, jog tọa độ và `config.yaml`

> **Ngày:** 2026-12-17. **Nguồn:** yêu cầu người dùng + code `PC_Code/robot/{yaml_cfg,tool_cycle,jog}.py`, `gui/{operate,jog_panel,pulse_sim}.py`, `plc_link/spindle_link.py`.
> **Mức tin cậy:** logic và hình học **[đã chạy]** trên PLC / robot *giả* (`demo_tool_cycle.py`, `test_jog.py`, GUI chạy không hiển thị); mọi giá trị trong `config.yaml` là **giả định chưa kiểm trên máy**. Spindle servo: [docs/22](22_SPINDLE_SERVO_MRJ3_QD75MH.md).

## 1. `PC_Code/config.yaml` – chỗ chỉnh tham số quy trình

- Chỉ chứa tham số **quy trình, quỹ đạo, spindle**. **Không** chứa giới hạn an toàn: `[safety_tier]`, `[soft_limits]`, `speed_limit_pps`, `override_max` vẫn chỉ ở `config.ini`. Yaml chỉ **được làm chậm / êm hơn** `config.ini` (trừ khi bạn đặt `allow_above_ini: true`, tự chịu trách nhiệm).
- Sai giá trị (ngoài khoảng, sai kiểu, khóa lạ gõ nhầm) → chương trình **dừng và nêu khóa sai** (`robot/yaml_cfg.py`). File thiếu / `null` → dùng `config.ini`.
- Mã đọc yaml: `from robot import yaml_cfg; y = yaml_cfg.load()` (tự nạp lại khi file đổi).
- Cần **PyYAML** (`PC_Code/requirements.txt`, đã cài trong `.venv`).

| Mục | Khóa | Tác dụng | Nơi dùng |
|---|---|---|---|
| `trajectory` | `profile`, `ptp_tool_v_mm_s`, `h_safe_mm`, `h_app_mm`, `peck_mm`, `feed_mm_s`, `settle_s`, `straight_tol_mm`, `v_max_deg_s`, `a_max_deg_s2`, `j_max_deg_s3`, `tool_v/a/j` | ghi đè tùy chọn `[planning]` / `[motion_limits]` | `planner.load_plan()`, `trajectory.load_limits()` |
| `drilling` | `default_rpm`, `rpm_by_diameter_mm`, `feed_per_rev_mm`, `feed_max_mm_s`, `spin_up_s` | tốc độ quay và ăn dao theo đường kính mũi (`drill_params(dia)`) | `tool_cycle.build_drill`, tab VẬN HÀNH |
| | `dwell_bottom_s` | **chưa nối** vào `planner.hole` (dự phòng) | – |
| `spindle` | `units_per_rev`, `max_rpm`, `accel_ms`, `decel_ms`, `index_deg`, `hex_offset_deg`, `align_tol_deg`, `align_rpm`, `forward_is_positive`, `qd75_speed_limit_units_s`, `qd75_jog_limit_units_s` (2 khóa cuối chép Pr.8 / JOG limit trong GX Works2; PC từ chối nếu `max_rpm` vượt, hoặc `drilling.spin_up_s` < thời gian tăng tốc) | đơn vị lệnh, trần tốc độ, căn góc lục giác | `spindle_link.Spindle` |
| | `gear_ratio` | chỉ ghi chú (đã nằm trong `units_per_rev`) | – |
| `tool_change` | `rack_center_x/y_mm`, `rack_rotate_deg` | ghi đè `[tool_rack]` (null = giữ ini) | `tool_rack.load_cfg()` |
| | `hole_offset_mm` | dịch tâm điểm chờ từng gá G1..G4 (dx, dy mm) | `tool_cycle.hole_points` |
| | **`approach_mm`** | (2) mũi cách mặt gá bao nhiêu mm khi chờ | |
| | **`press_mm`** | (3) ép xuống *dưới* mặt gá | |
| | **`revs`**, **`load_direction`**, `release_revs` | (4) số vòng và chiều nạp; nhả = chiều ngược, `release_revs` (null = `revs`) | |
| | **`lift_mm`** | (5) nâng lên *trên* mặt gá | |
| | `rpm`, `dwell_after_press_s`, `dwell_after_turn_s`, `align_before_descent` | tốc độ xoay chậm, thời gian chờ, bật căn góc | |
| | `chuck_len_mm`, `clearance_min_mm` | kiểm khe hở thân spindle – đỉnh gá | `tool_cycle.build_tool_cycle` |
| `jog` | `steps_mm`, `default_step_mm`, `override`, `max_total_offset_mm` | ô chọn bước, tốc độ jog, giới hạn tổng độ lệch | `gui/jog_panel.py` |
| | `line` | chỉ hỗ trợ `true` | |

Mặc định hiện tại: `approach_mm 30`, `press_mm 10`, `revs 5`, `lift_mm 50`, `rpm 60` (đúng yêu cầu 3 cm → ép 1 cm → 5 vòng thuận → nâng 5 cm).

## 2. Quy trình nạp mũi (5 bước của bạn)

Quy ước: **"mũi tool"** = đầu kẹp rỗng (lục giác ngoài + ren trong), **"mũi khoan"** = mũi đã gắn. Mặt gá = miệng lỗ (`tool_rack.hole_mouths`, z = 120,5 mm). "Mũi" của robot = **mặt đầu kẹp ER11** (điểm EEF); chiều dài mũi khoan chưa đo ([CLAUDE.md mục 2](../CLAUDE.md)).

| # | Bước | Cấu hình | z (mm) với số mặc định |
|---|---|---|---|
| 0 | từ **home**, PTP tới điểm chờ cao trên lỗ k (độ cao chờ chung 79,5 mm, như camera cũ) | – | 200,0 |
| 1 | hạ thẳng xuống **vị trí chờ** (bước 2 của bạn) | `approach_mm` | 150,5 |
| 2 | **căn góc** lục giác (PLC `ALIGN`, spindle dừng ở bội số 360°) rồi khóa liên động cụm gá (`D520 = 1`) | `align_before_descent` | 150,5 |
| 3 | hạ thẳng **ép** xuống dưới mặt gá (lò xo bị nén) | `press_mm` | **110,5** |
| 4 | xoay **5 vòng thuận** ở 60 v/ph (PLC `TURNS`) | `revs`, `load_direction`, `rpm` | 110,5 |
| 5 | nâng thẳng lên | `lift_mm` | **170,5** |

Tổng đi xuống bước 1→3 = 30 + 10 = 40 mm (mặc định); đi lên 3→5 = 50 + 10 = 60 mm.

**Nhả mũi** (suy luận đối xứng, chưa kiểm): lặp lại 0–3 (đến cả *căn góc*), xoay **ngược** `release_revs` (mặc định = `revs`), nâng lên `lift_mm`.

**Kiểm hình học trên PC (đã chạy):** IK + giới hạn mềm + z_min + khe hở: chuỗi `G1..G4` nạp đều **không có vấn đề**; khe hở thân spindle – đỉnh gá lúc ép = `z_mũi + chuck_len − 120,5 = 20 mm` (≥ `clearance_min_mm = 2`). Nếu bạn tăng `press_mm` lên > `chuck_len_mm`, kế hoạch **báo lỗi**. `chuck_len_mm = 30` là giả định, **cần đo**.

**Một lưu ý:** mô hình robot trong CAD chưa mô tả đầu kẹp / mũi, nên "khe hở" ở đây chỉ là phép trừ độ cao; **không** kiểm va chạm mesh toàn robot.

## 3. Chạy thử (giả lập, không nối PLC thật)

```powershell
# kế hoạch + kiểm (nhanh)
PC_Code\.venv\Scripts\python.exe PC_Code\tools\demo_tool_cycle.py --plan-only
# chạy hết trên PLC giả (ST) + QD75MH4 giả, ~1 phút
PC_Code\.venv\Scripts\python.exe PC_Code\tools\demo_tool_cycle.py --slot 1 --dia 2.5
# kiểm logic PLC
PC_Code\.venv\Scripts\python.exe PLC_Simulation\sp_test.py
PC_Code\.venv\Scripts\python.exe PLC_Simulation\il_test.py
# kiểm jog
PC_Code\.venv\Scripts\python.exe PC_Code\tools\test_jog.py
```

**Giao diện:** `PC_Code\.venv\Scripts\python.exe PC_Code\main.py` → tab **VẬN HÀNH** ④: chọn *Dao đang gắn = Trống*, *Dao cần nạp = G1*, bật "Quy trình nạp / thả theo config.yaml", "Khoan thử 2 lỗ", "Trả dao về đúng lỗ" → **Lập quỹ đạo** → **▶ Chạy mô phỏng**. Nhãn spindle đổi màu: THUẬN (nạp), NGƯỢC (nhả), **CĂN GÓC**, **KHOAN**, dừng.

## 4. Jog tọa độ và "Đọc điểm" (tab **PLC / THỰC TẾ**, khu ③)

- Chọn **bước** (0,2 / 0,5 / 1 / 2 / 5 cm) rồi bấm **−X +X −Y +Y −Z +Z**. Mỗi lần: mũi đi **thẳng** (nội suy Descartes) theo trục thế giới.
- **Kiểm trước khi đi, trên cả đường thẳng:** IK có nghiệm; giới hạn mềm từng khớp; q3 + q4; `[reach_limit]`; `z_min`; lệch thẳng; tổng độ lệch so với *gốc jog* ≤ `max_total_offset_mm`. Vi phạm → **báo đỏ + tiếng bíp, không tạo quỹ đạo** (không thể nạp xuống PLC). Đã kiểm bằng `test_jog.py` (8/8) và GUI.
- **Đọc điểm:** hiện X, Y, Z (mm) + 4 góc khớp, thêm vào ô nhật ký và **chép "x, y, z" vào clipboard** để dán vào `hole_offset_mm`, danh sách lỗ…
- **Đặt gốc jog = vị trí này** để cho phép đi xa hơn 200 mm so với gốc cũ.
- **Mặc định MÔ PHỎNG.** Chế độ PLC THẬT (hộp tích đỏ) *chưa thử trên máy*: mỗi bước hỏi gõ `XAC NHAN`, override ≤ `[safety_tier]`, cần PLC ở D325 = 3 (đã xác nhận gốc), **không dùng cùng "Theo dõi PLC thật"** (PLC chỉ cho 1 kết nối).
- Giới hạn đã biết: jog dùng cùng hệ tọa độ / `d_tool` như các chức năng khác (EEF = mặt đầu kẹp); mũi khoan nhô ra ngoài **chưa tính**.

## 4A. Test tốc độ mũi khoan (tab **PLC / THỰC TẾ**, khu ④) — thêm 2026-12-17

> **Mức tin cậy:** logic **đã chạy trên PLC giả** (`PC_Code/tools/test_spindle_session.py` 15/15; GUI chạy không hiển thị 13/13; `sp_test.py` 26/26, `il_test.py` 29/29, `test_jog.py` 8/8). **Chưa thử trên PLC thật, chưa thử với màn hình thật.**

- **Dùng để làm gì:** nhập tốc độ từ **0 đến `spindle.max_rpm`** (hiện 3000 v/ph, `config.yaml`) rồi bấm **▶ Chạy**; **■ DỪNG** luôn bấm được. Ô hiện luôn số **đơn vị/s** lệnh QD75MH4 tương ứng (3000 v/ph = 500 000).
- **Chỉ quay THUẬN** (chiều siết ren). Không có nút quay ngược vì ở tốc độ khoan có thể làm lỏng mũi / ống kẹp.
- **Đổi tốc độ khi đang quay = spindle DỪNG rồi chạy lại** ở tốc độ mới. Không đổi nóng vì chưa kiểm Cd.17 có đổi khi đang JOG (ghi chú trong `gen_plc.py`).
- **Mặc định MÔ PHỎNG** (PLC giả + QD75MH4 giả, chạy theo thời gian thật). **PLC THẬT** (hộp tích đỏ) cần gõ `XAC NHAN` mỗi lần chạy, và khi tăng tốc độ cao hơn mức đã xác nhận. Không bật được khi "Theo dõi PLC thật" / "JOG tọa độ PLC thật" đang giữ kết nối MC.
- **Một luồng giữ kết nối + heartbeat suốt lúc quay** (`plc_link/spindle_session.py`): PLC dừng spindle khi PC mất heartbeat (lý do 3) và chỉ cho 1 kết nối MC, nên **không** mở / đóng kết nối mỗi lần bấm. Bấm DỪNG → chờ dừng hẳn → mới ngắt. Đóng cửa sổ khi đang quay thì tự dừng rồi ngắt. Lệnh vẫn đi qua `Spindle` → `08_P_SPINDLE` (PLC kiểm M100, heartbeat, lý do từ chối), **không** điều khiển Y jog / Cd.17 trực tiếp.
- **PLC từ chối** thì giữ kết nối, hiện đúng lý do (`SP_WHY`). Lỗi giữa chừng (mất kết nối, timeout) thì phiên tự gửi STOP rồi ngắt; nếu **không xác nhận được dừng** thì báo đỏ "dùng nút dừng khẩn".
- **Nút DỪNG trên GUI không thay nút dừng khẩn của tủ.**
- **Điều kiện để chạy thật (hiện chưa đủ):** (1) `08_P_SPINDLE` đã nạp + biên dịch + RUN trong GX Works2 (chưa làm; nếu chưa, mọi lệnh báo "PLC không ack"); (2) servo phải **Servo ON** (từ 2026-12-17 `08_P_SPINDLE` tự bật qua Y021 + Cd.100 = 0, **chưa thử trên máy**; nếu chưa ON, PLC từ chối lý do 15 và GUI hiện "Servo (Md.26): Servo OFF" và nền cam; sau mỗi lần servo OFF → ON, GUI báo "cần ALIGN lại" và PLC khóa vào gá (`M466`) cho tới khi chạy `ALIGN`); (3) **Pr.8 và Pr.31** của QD75MH4 ≥ số đơn vị/s trong ô (GUI không đọc được Pr.31; ví dụ để 100 000 thì trên 600 v/ph sẽ lỗi); (4) GX Works2 / `ptp_list` không giữ kết nối MC; (5) `IO_MAP` rỗng nên M100 có thể = 0 (lý do 1): chưa kiểm.
- Lần đầu: **không gắn mũi khoan**, tăng dần 60 → 300 → 1000 → 2000 → tối đa; nghe rung, nhiệt.

## 5. Điểm cần người vận hành xác nhận

1. `chuck_len_mm`, độ cao thực của lỗ gá, `hole_offset_mm` (dùng **Đọc điểm** để dạy).
2. `hex_offset_deg` (docs/22 mục 5.3), chiều "thuận" ra đúng chiều ren không.
3. Chiều dài mũi khoan nhô ra → cộng vào `d_tool`.
4. Nhả = xoay ngược 5 vòng có đủ tháo ren không (`release_revs`).
5. **Góc khớp vượt ±45° của bậc B** (đo bằng `build_tool_cycle`, đã chạy): tới gá G1 ≈ 83,7°, G2 ≈ 77,2°, G3 ≈ 70,8°, G4 ≈ 68,4°; khoan 2 lỗ mặc định ≈ 79,2°. Tab VẬN HÀNH đã có cảnh báo sẵn. Chỉ chạy được thật khi QD75 đã bậc D (CLAUDE.md mục 2: tham số bậc D đã thấy trên ảnh GX Works2 nhưng **hành vi bậc D chưa kiểm trên máy**).
