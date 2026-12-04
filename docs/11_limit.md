# 11 – Tổng hợp các giới hạn (limit) hiện hành

Lập ngày 2026-11-27 bằng cách **đọc** `PC_Code/config.ini`, `PC_Code/robot/config.py`, `PC_Code/gui/main_window.py`, `Safety.md` (mục 8.4, 8.4a) và `Mitsubishi_Code/QD75D4_Cau_Hinh.md`. **Chưa chạy lại** mô phỏng hay mesh, **chưa đối chiếu** với GX Works2 / driver thật. Bậc safety hiện hành phía PC: **D** (giới hạn khớp, `speed_limit_pps`) nhưng **override cố định 0,25** (cập nhật 2026-11-27, xem ghi chú dưới).

> **Cập nhật mới nhất (2026-11-27, theo yêu cầu người vận hành): PC đã đổi sang bậc D để kiểm bằng tab XEM TRƯỚC trước khi chạy thật.** `[safety_tier] name = D`, `[soft_limits]` = `-170,-115,-35,-35` / `170,108,175,175`, `[drive] speed_limit_pps = 210000, 131250, 175000, 18000`. **OVERRIDE LUÔN DÙNG 0,25**: `override_max = 0.25` (không nâng lên 1,0), mô phỏng xung mặc định 25 %. **[Lỗi thời: đến 2026-11-30 ảnh GX Works2 cho thấy Pr.8, Pr.12, Pr.13, Pr.15 trên QD75 đã bậc D, xem mục 3a; PA11/PA12/PC01 chưa kiểm] Thiết bị (Pr.8, Pr.12/13 ±45°, PA11/PA12/PC01) vẫn ở bậc B**, nên quỹ đạo vượt ±45° sẽ bị QD75 chặn; cảnh báo "rộng hơn ±45°" của tab XEM TRƯỚC chỉ hiện khi bậc là B. Các mục "bậc B" bên dưới là giá trị cũ / phía thiết bị. Bản cũ ghi ngay dưới đây đã lỗi thời:
>
> **Đổi 2026-12-01:** `[generation_limits] max_deg` q4 80 → **120°** (`none, 30, 80, 120`); `[soft_limits] min_deg` q3 từng đổi −35 → −60 → −27, nay **−36°** (`-170, -115, -36, -35`) theo ràng buộc khoảng cách mesh bên dưới. Không đổi `speed_limit_pps`, `[safety_tier]`.
>
> **Ràng buộc khoảng cách mesh ≥ 20 mm (2026-12-01, ngưỡng đổi từ 30 mm theo yêu cầu):** đo trên mesh ROBOT_3 (cặp K2–K4, bước 1°, ngưỡng dùng 21 mm = 20 + 1 mm bù lấy mẫu). Khoảng cách tốt nhất đạt được theo q3: 34,6 mm (≥ −21°), 27,7 (−31°), 22,1 (−36°), 20,9 (−37°), 17,1 (−40°), 10,6 (−45°), 3,3 (−60°). **`[soft_limits] min_deg` q3 = −36°** (ngưỡng 30 mm thì −27°). Bảng `q4_floor_q3_deg / q4_floor_deg` (q3 −36…12°) cho q4 tối thiểu: 43° (q3 = −36), 33° (−30), 20° (−21), 0° (0), −10° (10), −16° (≥ 12); áp ở `Config.within_limits` (IK, planner, ptp_list), thanh trượt GUI, workspace. Chỉ áp cho cặp không kề nhau; cặp kề nhau (đế–K1, K1–K2, K2–K3, K3–K4) luôn chạm ở khớp nên giữ quy tắc không xuyên. Vùng khoan: vành r 345…495, hình chữ nhật **394 × 88 mm = 347 cm²** (tâm (0, 399)), 0 / 189 điểm lỗi, K2–K4 nhỏ nhất 23,5 mm. Chỉ kiểm ở PC, chưa kiểm trên máy; QD75 Pr.12 J3 còn −35° nên chặn q3 từ −36 đến −35°.
>
> **Đã trả về bậc B (2026-11-27, đã được thay bằng ghi chú trên):** `[soft_limits] min_deg / max_deg` từng được đặt tạm ở **bậc D** (`-170,-115,-35,-35` / `170,108,175,175`) để xem workspace và khảo sát, rồi đã sửa lại `-44,-44,-44,-44` / `44,44,44,44`. Không còn giá trị tạm nào. Ba thay đổi còn lại cùng ngày (`z_min_mm`, `back_margin_mm`, `[generation_limits]`) là **vĩnh viễn** theo yêu cầu. Bản sao lưu trước các thay đổi: `_backup/config.ini.2026-11-27.truoc_sua_limit.bak`.

Nguồn gốc các số: `config.ini` là nguồn cho phía PC; `Safety.md` 8.4a là bảng khuyến nghị cho QD75 (chưa kiểm chứng trên máy). Khi đổi bậc phải đổi đồng thời nhiều nơi (xem mục 6).

## 1. Lớp PC (`PC_Code/config.ini`)

| Mục | Khóa | Giá trị hiện hành | Ý nghĩa |
|---|---|---|---|
| `[safety_tier]` | `name` / `override_max` | `D` / `0.25` (override cố định 0,25; **`config.ini` đọc 2026-11-30: `override_max = 0.45`**, người dùng nâng để thử nấc 0,3 / 0,4; lệnh chuỗi camera vẫn gõ `--override 0.25`; Pr.8 đã bậc D, mục 3a) | Trần override khi `ptp_list.py --real`. Chỉ `ptp_list.py` áp; `--allow-fast` bỏ qua trần (không dùng khi chưa được phép) |
| `[soft_limits]` | `min_deg` | `-44, -44, -44, -44` | Giới hạn mềm từng khớp J1..J4 (góc thực, quanh home) |
| | `max_deg` | `44, 44, 44, 44` | Như trên |
| | `enabled` | `true` | Chỉ là trạng thái ô "Giới hạn mềm" trong GUI lúc khởi động. Planner (`check_path`) và `ptp_list` **luôn kiểm**, bất kể ô này |
| | `q34_min_deg` | `0` | Ràng buộc q3 + q4 ≥ 0: spindle không gập vào LINK2 |
| | `z_min_mm` | `50` (đổi vĩnh viễn 2026-11-27, trước là `0`) | Mọi khâu và mũi dao phải cao hơn mặt bàn ≥ 50 mm (hệ thế giới, z = 0 là mặt bàn). Hệ quả: mũi dao không xuống tới phôi trên bàn nên chu kỳ khoan thấp hơn 50 mm sẽ bị chặn |
| `[reach_limit]` | `enabled` / `back_margin_mm` | `true` / `125.3` (đổi vĩnh viễn 2026-11-27, trước là `30`) | Khuỷu J3, cổ tay J4, mũi dao không nằm sau trục J1 quá 125,3 mm (≈ q2 ngả sau ≤ 30°; trước đây ≤ 12,2°) |
| `[generation_limits]` | `enabled` / `max_deg` | `true` / `none, 30, 80, 120` (q4 max 80 → **120** đổi 2026-12-01 theo yêu cầu để mở vùng làm việc khoan; q2 30 đổi vĩnh viễn 2026-11-27, trước là `none, 0, 80, 80`) | Giới hạn thêm khi sinh quỹ đạo, IK, điểm ngẫu nhiên: q2 ≤ 30°, q3 ≤ 80°, q4 ≤ 120° |
| `[joint_limits]` | `min_deg` / `max_deg` | ±180° cả 4 khớp | Chế độ "chưa giới hạn", **không phải** giới hạn thật |

### Các bậc giới hạn mềm (`config.ini` dòng 88–91)

| Bậc | `min_deg` | `max_deg` | Ghi chú |
|---|---|---|---|
| A | -14, -14, -14, -14 | 14, 14, 14, 14 | Chạy thử lần đầu (QD75 ±15°) |
| B (đợt chạy thật trước) | -44, -44, -44, -44 | 44, 44, 44, 44 | Nằm trong giới hạn QD75 ±45° |
| **D (hiện hành ở PC; thiết bị báo bậc D 2026-11-30, chưa kiểm)** | -170, -115, **-60**, -35 (q3 từ -35 đổi 2026-12-01, xem dưới) | 170, 108, 175, 175 | Vận hành, `enabled` true hoặc false. Bậc C chưa có hàng riêng trong `config.ini` |

### Nơi code áp các giới hạn này (đã đọc)

- Nạp giá trị: `PC_Code/robot/config.py` dòng 145–170.
- Kiểm tra: `robot/config.py` dòng 107–128 (q3 + q4, `reach_back`), `planner.check_path`, `ptp_list.py`, IK, `robot/workspace.py`.
- GUI: `gui/main_window.py` dòng 872 (tooltip), 980–981 (đẩy q4 lên biên q3 + q4), 1121 (hiển thị).
- **`plc_job.py` không kiểm giới hạn mềm và không áp `override_max`.**

## 2. Giải thích từng ràng buộc

**q3 + q4 ≥ `q34_min_deg`.** J2, J3, J4 song song nhau nên q3 + q4 là hướng spindle so với tay trên (LINK2). q3 + q4 = 0 là tư thế home. Biên va chạm tính bằng mesh CAD (`GIOI_HAN_GOC_KHOP.md` mục 5): xấp xỉ q3 + q4 = hằng số, âm nhất −15° tại q3 = 0.

| q3 (độ) | −48 | −42 | −30 | −15 | 0 | +15 | +30 |
|---|---|---|---|---|---|---|---|
| q4 chạm (độ, chạm khi q4 ≤ giá trị) | +48 | +39 | +21 | +3 | −15 | −27 | −39 |

Lề tới va chạm thật: 12,5° tại home, nhỏ nhất 5,5° (tại q4 = −35°), 6,5° tại q3 = −35° (chỉ đúng khi q3, q4 ≥ −35°).

**`z_min_mm`.** Kiểm bằng điểm thấp nhất của bao lồi mesh từng khâu cộng kiểm mũi dao (`robot/floor.py`, `planner.check_path`). Lấy mẫu mỗi 8 ms, tối đa khoảng 2 mm giữa hai mẫu ở override 1 (0,5 mm ở override 0,25). Số liệu đã chạy tại home: mũi dao z = 363,8 mm; điểm thấp nhất khâu 1..4 z = 203,5 mm.

**`back_margin_mm`.** x = p · (cos q1, sin q1, 0), lấy giá trị nhỏ nhất trong 3 điểm (khuỷu, cổ tay, mũi dao); hợp lệ khi x_min ≥ −`back_margin_mm` (hiện −125,3 mm). Với khuỷu: x = 39,83 − 330,31 · sin(q2 thực) ⇒ q2 ≤ 29,996° (với giá trị cũ 30 mm thì ≤ 12,2°; với 0 thì ≤ 6,9°). Cách chọn 125,3: 330,31 · sin 30° − 39,83. Cổ tay và mũi dao bị kiểm cùng ngưỡng nên ở q3, q4 lớn thì góc q2 cho phép thực tế có thể nhỏ hơn 30°. Giá trị này **chưa kiểm bằng mô-men / cáp / tải thật**. `[generation_limits]` cũng đặt q2 ≤ 30° nên hai giới hạn trùng nhau cho khuỷu.

## 3. Lớp QD75 (Pr.12 / Pr.13, đơn vị xung, home = 0)

Thứ tự trục: Axis 1 = J2, Axis 2 = J1, Axis 3 = J4, Axis 4 = J3. Nguồn: `Safety.md` 8.4 / 8.4a (**chưa kiểm chứng trên máy**).

| Bậc | Axis 1 (J2) | Axis 2 (J1) | Axis 3 (J4) | Axis 4 (J3) |
|---|---|---|---|---|
| A (±15°) | ±41 600 | ±50 000 | ±8 300 | ±41 600 |
| **B (±45°)** | ±125 000 | ±150 000 | ±25 000 | ±125 000 |
| C (góc thực, đã trừ va chạm) | −319 444 / +300 000 | ±566 667 | −19 444 / +97 222 | −97 222 / +486 111 |
| D (J2 thu vào 3°: −112° … +105°) | −311 111 / +291 667 | ±566 667 | −19 444 / +97 222 | −97 222 / +486 111 |

- Giá trị bậc B đối xứng. Nếu chiều quay thực ngược mô phỏng thì đảo dấu và hoán đổi hai giá trị. **Không áp dụng khi đảo bằng Rotation direction của QD75** (J1, 2026-11-30): theo tên tham số "Increase Present Value by Reverse Pulse Output", giá trị hiện tại vẫn tăng theo lệnh dương, chỉ chiều xung đảo (suy luận, chưa kiểm bằng JOG).
- Cần **Pr.15 = 0 (Valid)**. `Safety.md` ghi hiện đang ±2³¹, tức **tắt**; tôi chưa kiểm trạng thái hiện tại trên PLC.
- Chỉ có nghĩa sau khi homing xong (hiện: người xác nhận gốc).
- Pr.14: giữ "Sending current value". Pr.20 = 1 (trục chuẩn) cả 4 trục.

### 3a. Ảnh GX Works2 người dùng gửi 2026-11-30 (đọc từ ảnh, chưa kiểm hành vi trên máy)

Hai ảnh, lưu trong dự án: **lần 1 (trước khi sửa)** [img/qd75_pr_2026-11-30_truoc_khi_sua_pr8.png](img/qd75_pr_2026-11-30_truoc_khi_sua_pr8.png); **lần 2 (sau khi sửa Pr.8 và soft limit dưới Axis #2)** [img/qd75_pr_2026-11-30_sau_khi_sua_pr8.png](img/qd75_pr_2026-11-30_sau_khi_sua_pr8.png). **Bảng dưới là giá trị ở ảnh lần 2** (hiện hành); cột cuối ghi thay đổi so với ảnh lần 1.

Cột Axis #1..#4 = J2, J1, J4, J3. Ảnh chỉ ghi tên tham số, không ghi số hiệu Pr. Việc ghi tham số xuống PLC và PLC READY tắt / bật chưa được ảnh chứng minh.

| Tham số | Axis #1 (J2) | Axis #2 (J1) | Axis #3 (J4) | Axis #4 (J3) | So với bảng trên |
|---|---|---|---|---|---|
| Soft stroke limit upper (Pr.12) | 291 667 | 566 667 | 97 222 | 486 111 | = bậc D |
| Soft stroke limit lower (Pr.13) | −311 111 | **−566 667** | −19 444 | −97 222 | = bậc D. Ảnh lần 1 ghi Axis #2 = −556 667 (lệch 10 000 xung ≈ 3° J1), **đã sửa** |
| Soft limit selection / valid | 0 (Sending Current Value) / 0 Valid | giống | giống | giống | Pr.15 = Valid (đạt) |
| Speed limit value (Pr.8) | **131 250** | **210 000** | **18 000** | **175 000** | = bậc D. Ảnh lần 1: 37 500 / 100 000 / 5 000 / 50 000 (chưa phải bậc D), **đã đổi** |
| Acceleration / Deceleration time 0 | 1 000 ms | 1 000 ms | 1 000 ms | 1 000 ms | chưa đổi sang 600 ms |
| Pulse output mode | 0 PULSE/SIGN | 0 | 0 | 0 | — |
| Rotation direction setting | 1 (Reverse) | 1 (Reverse) | 0 (Forward) | 0 (Forward) | J1 người dùng vừa đảo; xem [direction.md](direction.md) |
| Command in-position width | 100 pulse | 100 | 100 | 100 | — |

Hệ quả: sau khi sửa, Pr.8 (131 250 / 210 000 / 18 000 / 175 000 theo Axis #1..#4) **khớp** `speed_limit_pps = 210000, 131250, 175000, 18000` (thứ tự khớp J1..J4) trong `config.ini`, nên PC và QD75 cùng một trần tốc độ. Chuỗi thay dao + camera ở override 0,25 (PLC giả): tốc độ xung lớn nhất J1 31 000, J2 19 900, J3 11 400, J4 4 200 pps, J4 còn dư lớn so với 18 000 (suy luận). Còn lại khác bậc D: Pr.25 / Pr.28 (Accel/Decel Time 0) vẫn **1000 ms** (đề xuất 600), JOG speed limit chưa có trong ảnh.

### Tốc độ và JOG (xung/s)

| Tham số | Bậc | Axis 1 (J2) | Axis 2 (J1) | Axis 3 (J4) | Axis 4 (J3) |
|---|---|---|---|---|---|
| Pr.8 tốc độ lớn nhất | A (10 %) | 15 000 | 24 000 | 2 000 | 20 000 |
| | **B (25 %)** | 37 500 | 60 000 | 5 000 | 50 000 |
| | C (50 %) | 75 000 | 120 000 | 10 000 | 100 000 |
| | D (100 %) | 131 250 | 210 000 | 18 000 | 175 000 |
| JOG speed limit | A | 13 000 | 16 000 | 1 600 | 13 000 |
| | **B** | 27 000 | 33 000 | 2 800 | 27 000 |
| | C (suy luận, cần xác nhận) | 27 000 | 33 000 | 2 800 | 27 000 |
| | D | 27 000 | 33 000 | 5 500 | 27 000 |
| Pr.25 / Pr.28 (ms) | A, B | 1 000 | 1 000 | 1 000 | 1 000 |
| | C, D (đề xuất) | 600 | 600 | 600 | 600 |

`speed_limit_pps` trong `config.ini [drive]` (thứ tự **khớp** J1..J4), bậc B: `60000, 37500, 50000, 5000`.

Giữ nguyên ở mọi bậc: Pr.9 / Pr.10 = 2 400 / 1 050 / 1 620 / 1 050 ms; rapid stop deceleration = 600 / 300 / 400 / 300 ms; S-curve 100 %; AP / AL / AM = 10 000 / 10 000 / 1. Hằng `ACC1_MS` trong `plc_link/qd75_trajectory.py` (hiện 1 000) phải trùng Pr.25 / Pr.28 trong GX Works2.

## 4. Lớp driver (nguồn: `Safety.md` mục 8.5)

Giới hạn mô-men thuận / nghịch PA11 / PA12 (MR-JE) và PC01 phải khớp bậc; chạy thử 30 %. Số hiệu tham số giữa MR-JE-A và MR-J3-A **chưa chắc giống nhau** (`Safety.md` 8.8). Giá trị hiện đặt trên driver: **chưa có** trong tài liệu tôi đọc.

## 5. Lớp phần cứng

- Công tắc hành trình cứng FLS / RLS cho J2, J3: **chưa gán chân** (`IO_MAP` rỗng).
- Cữ chặn cơ khí J2, J3: `Safety.md` yêu cầu lắp trước khi chạy bậc B trở lên. Không thấy ghi là đã lắp.
- Phanh J2 / J3: chưa xác nhận.

## 6. Khoảng hở đã biết

1. **q3, q4 min = −44° ở bậc B rộng hơn bậc D (−35°).** Lề q3 ∈ [−44, −35] chỉ còn khoảng 2–6°. Tại q3 ≈ 42–44° thì q4 xuống −44° có thể nằm trong dải spindle đâm hub khuỷu (q4 ∈ [−138°, −42°], `GIOI_HAN_GOC_KHOP.md` mục 4.4), lề âm khoảng 2–3,5°. **Suy luận từ số của tài liệu, chưa chạy lại mesh.**
2. **PLC không kiểm q3 + q4, `z_min`, `[reach_limit]`, `[generation_limits]`.** PLC chỉ có Pr.12 / Pr.13 từng trục (±45°). PC lỗi thì không còn lớp nào chặn.
3. **`z_min_mm` giờ là 50 (trước là 0, lề 0).** Lề 50 mm chặn đáng kể, nhưng `d_tool = 250,10 mm` vẫn đo tới đầu part spindle trong CAD (HTNC Ø65), chưa tính collet và mũi khoan, chưa phải BS52 Ø52; nếu mũi nhô ra hơn 50 mm thì lề không còn. Hệ quả của mức 50 mm: **mũi dao không xuống được tới mặt bàn / phôi**, nên chu kỳ khoan thấp hơn 50 mm sẽ bị planner chặn; nếu sau này khoan thật phải nới lại.
4. `z_min` là mặt phẳng, không phải vùng cấm: phôi, đồ gá không được coi là vật cản.
5. Lề tính trên mesh CAD lý tưởng, chưa tính độ rơ hộp số, độ võng chi tiết in 3D, cáp, quãng dừng khẩn.
6. Giới hạn mềm Pr.12 / Pr.13 chỉ đúng sau homing.
7. `q34_min_deg` dương (ví dụ 5) bị loại vì làm mất tư thế home (q3 + q4 = 0). **Đừng nâng.**

Hướng cân nhắc (**chưa áp dụng**, quyết định của người vận hành): đặt `min_deg` của q3, q4 về −35° như bậc D (`min_deg = -44, -44, -35, -35`) và thêm kiểm q3 + q4 ở PLC (sửa `gen_plc.py`, chạy `il_test.py`).

## 7. Khi đổi giới hạn, phải đổi đồng thời

`name`, `override_max` (`[safety_tier]`), `speed_limit_pps` (`[drive]`), `[soft_limits]` ở `config.ini`; và trên thiết bị: Pr.8, Pr.12, Pr.13, Pr.25 / Pr.28 (QD75), PA11, PA12, PC01 (driver). Liệt kê tài liệu bị ảnh hưởng theo [09_CAP_NHAT_VA_CAN_CHINH.md](09_CAP_NHAT_VA_CAN_CHINH.md) mục 2, và cập nhật mục 2 của `CLAUDE.md`.

## 8. Tài liệu liên quan

`Safety.md` mục 8 · `PC_Code/docs/GIOI_HAN_GOC_KHOP.md` · `Hardware/Truyen_Dong_QD75_Driver_HopSo.md` mục 7 · `Mitsubishi_Code/QD75D4_Cau_Hinh.md` · [10_CAM_BAY_DA_BIET.md](10_CAM_BAY_DA_BIET.md)
