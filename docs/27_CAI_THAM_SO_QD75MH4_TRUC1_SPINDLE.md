# 27. Cài tham số QD75MH4 cho Axis 1 (spindle MR-J3-10B): hiện trạng, cần đổi gì, làm gì tiếp

> **Ngày:** 2026-12-17. **Nguồn:** 2 ảnh GX Works2 (tham số QD75MH4, Axis #1..#4) do người dùng chụp 2026-12-17; [docs/22](22_SPINDLE_SERVO_MRJ3_QD75MH.md), [docs/26](26_KET_NOI_QD75MH4_MRJ3_10B_KHONG_DUNG_CN3.md), `PC_Code/config.yaml` (mục `spindle`).
> **Mức tin cậy:** cột "Hiện trạng" = **[đã đọc từ ảnh]**. Cột "Cần đặt" = **[suy luận]** từ docs/22 + yaml. **Chưa kiểm trên thiết bị, chưa có sổ tay QD75MH4 trong dự án.** Tên tham số lấy theo **GX Works2** (tiếng Anh, như trong ảnh); số hiệu Pr chỉ ghi khi docs/22 đã có (CLAUDE.md mục 3.6). Code PLC / yaml đã đổi sang **10000 đơn vị / vòng** ngày 2026-12-17 (mục 1A.4; chạy PLC giả đạt, chưa nạp / chưa chạy máy). **Mọi con số "16384" còn sót lại ở mục 1 là phân tích ban đầu trước khi đổi; giá trị hiện hành là 10000 (mục 1A, 2).**
> **Đầu vào đã biết:** Axis 1 = spindle; Axis 2..4 không dùng; CN3 servo bỏ trống; FLS / RLS đặt **Positive Logic** cho Axis 1 (**STOP phải để Negative**, xem mục 5.1: Positive làm lỗi 106); PA04 = `0100h` (docs/26 mục 3.1).

## 0. Việc tiếp theo (tóm tắt, theo thứ tự)

1. **Đặt Pr.2 = 262144 (xác nhận lại với motor), Pr.3 = 10000 và đo "+10000 đơn vị = đúng 1 vòng"** (mục 1, 1A.2). Đây là rủi ro lớn nhất, làm trước khi chỉnh gì khác. Nếu không đúng 1 vòng, **dừng**: PLC / yaml đã tính theo 10000.
2. Đổi **Speed limit value** và **JOG speed limit value**: ảnh đang 200 000 và 20 000 pulse/s, **quá thấp** so với 3000 v/ph (`max_rpm`, mục 2).
3. Đổi **Acceleration / Deceleration time 0**: 1000 ms → 300 ms (mục 2).
4. Xem lại **External input signal selection** của Axis 1 (đang "Use Input of Servo Amplifier", trong khi CN3 bỏ trống) (mục 3.1).
5. Quyết **Software stroke limit** và **Current feed value during speed control** (mục 3.2, 3.3).
6. Đặt **Command in-position width** nhỏ hơn dung sai căn góc (mục 2).
7. Ghi xuống PLC, **bật lại PLC READY** (hoặc cấp nguồn lại khung), kiểm theo mục 5.

## 1. Việc phải chốt trước: "1 vòng spindle = bao nhiêu đơn vị lệnh"

> **ĐÃ ĐO TRÊN MÁY 2026-12-17: 10000 đơn vị = đúng 1 vòng** (người dùng báo "chuẩn rồi" sau khi inching 10000; **không kèm số đo chi tiết**: số lần lặp, sai số cộng dồn, cách đánh dấu trục). Giả thuyết S1 đúng, loại S2 (262144 đơn vị / vòng). Phần còn lại của mục 1 và các nhánh "nếu S2" giữ làm lịch sử, **không cần làm**.

**Hiện trạng ảnh:** Unit setting = `3: pulse`; No. of pulses per rotation = **20000**; Movement amount per rotation = **20000**; Unit magnification = `1: x1`. Đây là giá trị mặc định (AP = AL).

**Vì sao quan trọng:** toàn bộ PLC `08_P_SPINDLE` và `config.yaml` giả định **10000 đơn vị = 1 vòng** (`units_per_rev`, `SP_UPR`; bản đầu là 16384). Góc được tính bằng `Md.20 mod 10000` (docs/22 mục 3, 5.2). Nếu 1 vòng thực tế khác 10000 thì **góc, tốc độ v/ph và căn lục giác đều sai**, và PLC giả **không phát hiện được** vì giả lập chỉ biết `SP_UPR`.

**Điều tôi chưa biết (không có trong dự án):**

| Giả thuyết | Nghĩa | Hệ quả |
|---|---|---|
| **S1** | Với đơn vị `pulse`, QD75MH4 vẫn dùng AP / AL để quy đổi: 1 đơn vị lệnh = AL / AP vòng | docs/22 mục 3 đúng: AP = số xung encoder / vòng (262144 theo MR Configurator2), **AL = 10000** |
| **S2** | Với đơn vị `pulse`, AP / AL bị bỏ qua hoặc phải bằng nhau; 1 đơn vị lệnh = 1 xung encoder | 1 vòng = số xung encoder / vòng (ví dụ 262144), **không phải 10000**. Phải đổi thiết kế (xem dưới) |

**Cách chốt, ưu tiên theo thứ tự:**

1. **Tra sổ tay QD75MH4**: mục tham số Unit setting, "No. of pulses per rotation" và "Movement amount per rotation" cho đơn vị pulse (có bắt buộc AP = AL không?).
2. **Đo trên máy** (không có mũi, không tải, phanh đã nhả): gửi một lệnh dịch chuyển **tương đối** N đơn vị (ví dụ N = 20000), đánh dấu trục, đếm số vòng quay được. `đơn vị / vòng = N / số vòng`. Hoặc JOG chậm đúng 1 vòng (theo vạch) và đọc độ tăng của **Md.20**.
3. **Tra datasheet motor** để biết số xung encoder / vòng (docs/22 chỉ ghi "ví dụ 262144, **chưa kiểm**"; model motor còn chưa biết, docs/26 mục 1).

**Cần làm theo kết quả:**

- **S1:** đặt AP và AL như trên. `SP_UPR` và `units_per_rev` đã là 10000, không phải sửa code.
- **S2:** nếu 1 vòng = 262144 (hoặc số khác), `SP_UPR` hiện chỉ chấp nhận ≤ 16383 (phép 16 bit trong `mod_upr`), nên **phải đổi và cần yêu cầu sửa code** (CLAUDE.md mục 3.1/3.3): `SP_UPR`, cách tính góc trong `st_spindle()` của `gen_plc.py`, `config.yaml: spindle.units_per_rev`, rồi sinh lại PLC và chạy `sp_test.py` / `il_test.py`. Đến lúc đó **chưa chạy servo thật**. Tôi không tự sửa.

**Ghi chú:** cột servo `CMX` / `CDV` (PA06 / PA07) trong ảnh MR Configurator đang `1` / `1` và có nhãn "For manufacturer setting". **Không dùng chúng để đổi tỉ số.**

## 1A. Quyết định của người dùng (2026-12-17): 1 vòng spindle = **10000** đơn vị lệnh

> Giá trị hiện hành: **10000**. **Code PLC / yaml / test đã đổi theo (mục 1A.4); chạy trên PLC giả đạt; chưa nạp PLC, chưa kiểm trên máy.**

### 1A.1 Ở driver MR-J3-10B: không đặt gì cho tỉ số vòng

- Ảnh MR Configurator: **PA05** "For manufacturer setting" (đang `0`), **PA06 `*CMX`** và **PA07 `*CDV`** "For manufacturer setting" (đang `1` / `1`).
- **Đừng chép `PA05 = 10000` từ J1–J3** (CLAUDE.md mục 4: đó là MR-JE nhận xung). Trên MR-J3-B PA05 là tham số của hãng, **để nguyên**. PA06 / PA07 cũng để `1` / `1`.
- Tỉ số vòng của MR-J3-B + QD75MH4 đặt **ở QD75MH4** (mục 1A.2). Phía servo chỉ cần: PA04 `0100h` (docs/26 mục 3.1), PA14 chiều quay, PA03 nếu dùng tuyệt đối.
- **PA15 `*ENR` "Encoder output pulse"** (hộp thoại "Encoder Output Pulse Setting": đang chọn "Number of encoder output pulse = Encoder output pulse", **4000 pulse/rev**, "Upper speed limit" 69000 r/min): đây là **xung A/B/Z phát ra ngoài qua CN3** (LA/LB/LZ), mà CN3 bạn không dùng. **Không liên quan** tỉ số 10000 / vòng hay lệnh vị trí qua SSCNET. **Để nguyên 4000**. Con số 69000 r/min là giới hạn tần số xung ra (4,6 Mpulse/s), **không phải** tốc độ tối đa của motor. Cùng hộp thoại cho thấy **Encoder resolution = 262144 pulse/rev**, dùng làm AP ở bảng dưới.
- PA10 `INP` (in-position range, đơn vị "pulse", đang 100): **chưa biết là xung lệnh hay xung encoder**, tra sổ tay trước khi chỉnh; tạm để nguyên.

### 1A.2 Ở QD75MH4 (GX Works2 → QD75MH4 → Parameter → **Basic parameters 1**, cột Axis #1)

| Tham số | Giá trị | Ghi chú |
|---|---|---|
| Unit setting | `3: pulse` | giữ |
| No. of pulses per rotation (AP) | **= số xung encoder / vòng motor = 262144** | hộp thoại "Encoder Output Pulse Setting" của MR Configurator2 (ảnh 2026-12-17) ghi **Encoder resolution = 262144 pulse/rev**. Nếu ảnh chụp lúc **đã kết nối servo thật** thì đây là giá trị thật; nếu mở offline thì chỉ là giá trị mặc định → xác nhận lại bằng nhãn / datasheet motor (model motor vẫn chưa biết, docs/26 mục 1) |
| Movement amount per rotation (AL) | **10000** | 1 vòng = 10000 đơn vị lệnh |
| Unit magnification | `1: x1` | giữ |

**Giả thuyết S1 (mục 1):** đơn vị pulse vẫn quy đổi theo AL / AP. **Phải kiểm ngay sau khi ghi:** gửi 1 lệnh dịch tương đối **+10000 đơn vị** (Positioning test của GX Works2), motor phải quay **đúng 1 vòng** (đánh dấu trục). **Đã kiểm 2026-12-17: quay đúng 1 vòng (S1 đúng).** Nếu quay khác 1 vòng thì đo lại "đơn vị / vòng" và quay về mục 1 (S2). Với S2 không đặt được 10000 bằng AP / AL ở đơn vị pulse, các đơn vị khác (mm / degree) **đổi luôn đơn vị tốc độ** nên phải sửa PLC: không làm khi chưa tra sổ tay và chưa có yêu cầu.

Ghi xong, bật lại PLC READY (mục 5).

### 1A.3 Giá trị khác khi 1 vòng = 10000 (thay mục 2)

Đơn vị / s = v/ph × 10000 / 60.

| v/ph | đơn vị / s | dùng cho |
|---|---|---|
| 20 | 3 333 | căn góc (`align_rpm`) |
| 60 | 10 000 | nạp / nhả mũi |
| 2700 | 450 000 | khoan Ø2,5 |
| 3000 | 500 000 | khoan Ø2,0 / JOG tối đa / `max_rpm` (định mức nhãn HF-KP13) |

| Tham số | Hiện trạng | Đặt |
|---|---|---|
| Speed limit value | 200000 | **≥ 500 000** |
| JOG speed limit value | 20000 | **≥ 500 000** |
| Command in-position width | 100 | **≤ 10** (100 đơn vị = 3,6°; `align_tol_deg` = 1,0° ≈ 28 đơn vị) |
| Acceleration / Deceleration time 0 và 1 | 1000 ms | 300 ms |

### 1A.3b Cấu hình QD75MH4 Axis 1 thực tế (3 ảnh GX Works2 chiều 2026-12-17) và code đã khớp *[đã đọc từ ảnh]*

| Mục | Ảnh | Ghi chú |
|---|---|---|
| Unit / Pr.2 / Pr.3 / magnification | pulse / 262144 / 10000 / ×1 | khớp 1A.2 |
| Speed limit value | **500 000** pulse/s (ảnh lần 2, cuối chiều 2026-12-17; trước đó 750 000) | 500 000 = 3000 v/ph = `max_rpm`; module cũng chặn ở mức này. Đã chép vào `config.yaml` |
| JOG speed limit value | **600 000** pulse/s (ảnh) → **đặt 500 000** | 600 000 = 3600 v/ph > định mức 3000. Đã chép vào `config.yaml`. **Phải ghi vào module trong GX Works2** (người dùng tự làm) |
| Acceleration / Deceleration time 0 và JOG accel selection | **1000 ms** (`0:1000`) | chưa đổi sang 300 ms như mục 2; tăng tốc 0 → 3000 v/ph ≈ 0,83 s (suy luận) |
| JOG speed limit value | **chưa thấy**: ảnh lần 2 để "Detailed parameters 2" thu gọn | cần mở ra xác nhận = 500 000 (ảnh lần 1: 600 000) |
| Operation setting for incompletion of OPR | **`1: Execute positioning`** (ảnh lần 2) | đúng, hết lỗi 547 cho `ALIGN` / `TURNS` (chưa chạy thử lại) |
| OPR method / speed / creep | Near-point dog / 1 / 1 pulse/s | không dùng OPR cho spindle, bỏ qua |
| Command in-position width | 100 pulse (3,6°) | PLC không dùng (PLC tự kiểm sai số theo `align_tol_deg` = 28 đơn vị) |
| Input logic: Lower / Upper limit | Positive | |
| Input logic: Stop signal và các tín hiệu khác | Negative | đúng, tránh lỗi 106 |
| External input signal selection | `1: Use Input of Servo Amplifier` | chưa đổi sang `0` (mục 3.1) |
| Current feed value during speed control | `0: Not update` | **chưa kiểm** JOG có cập nhật Md.20 không (ảnh Positioning Test đã thấy 29183 sau JOG); PLC dùng Md.20 để căn góc (mục 3.3) |
| Forced stop valid/invalid | `1: Invalid` | |
| Software stroke limit | ±2³¹, Valid | mục 3.2 |

**Code đã khớp cấu hình này (2026-12-17):** `config.yaml` `spindle.accel_ms` / `decel_ms` = 1000 (trước 300), `drilling.spin_up_s` = 1,0 (trước 0,8), thêm `spindle.qd75_speed_limit_units_s` = 750000 và `qd75_jog_limit_units_s` = 600000; `yaml_cfg.py` từ chối nếu `max_rpm` (đổi ra đơn vị/s) vượt hai giới hạn này hoặc nếu `spin_up_s` nhỏ hơn thời gian tăng tốc tới rpm khoan (`Spindle.ramp_s`, giả định: tăng tốc tính theo JOG limit, **chưa kiểm**); `PLC_Simulation/fake_plc.py` QD75MH4 giả dùng accel 1000 ms tính theo Pr.8 / JOG limit. **Không sửa code PLC ST**: PLC không có giới hạn rpm hay thời gian tăng tốc. Nếu đổi Speed limit / JOG limit / accel trong GX Works2 thì sửa các khóa tương ứng trong `config.yaml`.

### 1A.4 Code đã đổi sang 10000 (2026-12-17) và hạn chế còn lại

**Vấn đề:** 10000 không phải lũy thừa của 2, nên mẹo bản 16384 ("chỉ đọc từ thấp của Md.20") không còn đúng: 65536 mod 10000 = 5536. Phải đọc **cả hai word** của Md.20, cả khi tính góc D507 lẫn khi kiểm `TURNS` là bội nguyên vòng (bản chỉ dùng từ thấp sẽ từ chối `TURNS 5` = 50000 với lý do 10).

**Đã sửa (có sao lưu ở `_backup/spindle_10000_2026-12-17/`):**

| Chỗ | Việc đã làm |
|---|---|
| `PC_Code/config.yaml: spindle.units_per_rev` | 16384 → **10000** |
| `PC_Code/robot/yaml_cfg.py` | mặc định 10000; trần 16383; bỏ kiểm "lũy thừa 2", thay bằng "chia nguyên cho chu kỳ 360 / 180 / 90 / 45" |
| `PC_Code/plc_link/spindle_link.py: configure()` | **từ chối chạy** nếu `units_per_rev` ≠ `SP_UPR` (chặn lệch giữa yaml và PLC) |
| `Shared/qd75_defs.py` | `SP_UPR = 10000`; `SP_PERIODS` tính từ `SP_UPR` = **10000 / 5000 / 2500 / 1250**; thêm `SP_D_HM / SP_D_LM` = **D534 / D535** (biến tạm); có `assert` điều kiện hợp lệ |
| `Mitsubishi_Code/gen_plc.py: st_spindle()` | hàm `mod_upr()`: rút gọn Md.20 (cao, thấp) mod 10000 **chỉ bằng phép 16 bit** (mọi giá trị trung gian < 20000 ≤ 32767, **không tràn trên Q CPU thật**). Dùng cho góc D507 và kiểm `TURNS`. Đã sinh lại; **chỉ `st/08_P_SPINDLE.st` đổi** (lint đạt, 7 chương trình còn lại giữ nguyên) |
| `PLC_Simulation/sp_test.py` | bỏ hằng 16384; chu kỳ không hợp lệ đổi 5000 → 4096; thêm 3 ca: `TURNS 7 vòng`, góc đúng ở 11 vị trí (word cao ≠ 0, âm, quanh 32767 / 65536), `TURNS 5` từ 4 vị trí lớn; viết lại ca "tràn 32 bit" |

**Kết quả chạy (PLC giả, 2026-12-17):** `sp_test.py` **26/26**; `il_test.py` **29/29**; `demo_tool_cycle.py` chạy hết 42 bước (robot về home lệch 0 xung, spindle dừng + căn góc, D520 = 0). Thêm kiểm riêng thuật toán `mod_upr` bằng mô phỏng 16 bit trên 200 014 giá trị Md.20 (kể cả biên ±2³¹, ±32768, 65536): **0 sai, không giá trị trung gian nào ra ngoài [-32768, 32767]**. **Chưa kiểm:** cú pháp ST trên GX Works2 (kể cả `FOR` lồng `IF` mới), thời gian quét thật.

**Hạn chế nội tại của 10000:** `2³² mod 10000 = 7296`. Khi **Md.20 tràn 32 bit** góc PLC nhảy **7296 đơn vị (≈ 262,7°)**; mốc đầu ở ≈ 214 748 vòng, tức **≈ 72 phút quay liên tục một chiều ở 3000 v/ph** (bản 16384 không bị).
- Nếu tràn xảy ra **trong lúc `TURNS`**: PLC **phát hiện** (trạng thái 9, sai số 2704 đơn vị, không báo "đã căn"). Đã kiểm trên PLC giả.
- Nếu tràn xảy ra **lúc JOG**: PLC **không phát hiện được**; góc lệch âm thầm cho tới khi dạy lại góc hoặc đặt lại current feed value. Chưa có cơ chế bảo vệ. Liên quan mục 3.2 (giới hạn mềm) và 3.3.
- QD75MH4 thật có tràn tự nhiên không: **chưa kiểm**.

## 2. Bảng tham số Axis #1

Cột "Cần đặt" tính cho **1 vòng = 10000 đơn vị** (S1). Phép đo ở mục 1A.2 đã cho **S1 (đúng 1 vòng) ngày 2026-12-17**; nếu sau này đổi motor / Pr.2 / Pr.3 thì đo lại.

| Tham số (tên trên GX Works2) | Hiện trạng (ảnh) | Cần đặt | Lý do / ghi chú |
|---|---|---|---|
| Unit setting | `3: pulse` | `3: pulse` | giữ (docs/22) |
| No. of pulses per rotation | 20000 | **262144** (MR Configurator2: Encoder resolution) | xác nhận lại với motor |
| Movement amount per rotation | 20000 | **10000** (nếu S1) | 1 vòng = 10000 đơn vị |
| Unit magnification | `1: x1` | `1: x1` | giữ |
| **Speed limit value** | 200000 pulse/s | **≥ 500 000** (3000 v/ph) | 200 000 = chỉ 1200 v/ph ở 10000/vòng; PC cho phép tới 3000 (`max_rpm`) |
| Acceleration time 0 | 1000 ms | **300 ms** | `config.yaml: accel_ms = 300` |
| Deceleration time 0 | 1000 ms | **300 ms** | `decel_ms = 300` |
| Backlash compensation amount | 0 | 0 | giữ |
| Software stroke limit upper / lower | +2147483647 / −2147483648 | xem mục 3.2 | spindle quay vô hạn |
| Software stroke limit selection | `0: Set Software Limit to Sending Current Value` | giữ | |
| Software stroke limit valid/invalid | `0: Valid` | xem mục 3.2 | |
| **Command in-position width** | 100 pulse | **≤ 10** (S1) | 100 đơn vị = 3,6°, lớn hơn `align_tol_deg = 1,0°` (≈ 28 đơn vị). Đặt nhỏ hơn dung sai căn |
| **Torque limit setting value** | 300 % | **thấp khi nạp ren** (giá trị cụ thể: chưa có) | docs/22 mục 6.3: nạp ren siết chặt cần giới hạn mô-men thấp. Có thể đặt thấp cố định khi thử, chỉnh lại sau; **chưa kiểm** cách đổi khi đang chạy |
| M code ON signal output timing | `0: WITH Mode` | giữ | không dùng M code |
| Speed switching mode | `0: Standard Speed Switch Mode` | giữ | |
| Interpolation speed designation method | `0: Composite Speed` | giữ | 1 trục, không nội suy |
| **Current feed value during speed control** | `0: Not update of sending current value` | xem mục 3.3 | liên quan **Md.20** khi JOG |
| Input signal logic: Lower limit / Upper limit | `1: Positive Logic` (Axis 1) | giữ | bỏ qua tín hiệu chưa đấu (docs/26 mục 8.3). Ảnh monitor: Lower limit Axis 1 = ON (Positive, chưa đấu), Axis 2 = OFF (Negative, chưa đấu) |
| **Input signal logic: Stop signal** | `1: Positive Logic` (Axis 1) | **`0: Negative Logic`** | Positive + chưa đấu làm STOP = ON ⇒ lỗi 106 khi start (mục 5.1) |
| Input signal logic: External command / Near-point signal / Manual pulse generator | `0: Negative Logic` | giữ | không dùng |
| **External input signal selection** | `1: Use Input of Servo Amplifier` (Axis 1) | xem mục 3.1 | CN3 servo bỏ trống |
| Manual pulse generator input selection | `0: A Phase/B Phase Mode (4 Multiply)` | giữ | không dùng |
| Speed-position function selection | `0: Speed-position switching control (INC Mode)` | giữ | không dùng |
| **Forced stop valid/invalid selection** | `1: Invalid` (một giá trị chung, không theo trục) | xem mục 3.4 | |
| Acceleration time 1 / 2 / 3 | 1000 ms | **300 ms** cho **Acceleration time 1** | `ALIGN` / `TURNS` dùng thời gian tăng/giảm tốc 1 (docs/22 mục 4.1: Pr.25 / Pr.28) |
| Deceleration time 1 / 2 / 3 | 1000 ms | **300 ms** cho **Deceleration time 1** | |
| **JOG speed limit value** | 20000 pulse/s | **≥ 500 000** (3000 v/ph, không lớn hơn Speed limit) | 20 000 = chỉ 120 v/ph; docs/22 mục 4.1: Pr.31 |
| JOG operation acceleration time selection | `0: 1000` | `0: 1000` nhưng xem ghi chú | chọn **nhóm thời gian nào** cho JOG; muốn JOG tăng tốc 300 ms thì chọn nhóm có 300 ms (**chưa kiểm** nhãn "0: 1000" là chỉ số hay giá trị) |

Phần "Detailed parameters 2" chỉ thấy một phần trong ảnh; các tham số cuộn bên dưới (JOG deceleration, OPR, v.v.) **chưa có ảnh**, chưa đọc.

**Tốc độ quy đổi:** xem bảng ở mục 1A.3 (đơn vị / s = v/ph × 10000 / 60; 3000 v/ph = 500 000, 2700 v/ph = 450 000, 60 v/ph = 10 000, 20 v/ph = 3 333).

Hiện trạng ảnh: Speed limit 200 000 = 1200 v/ph; JOG limit 20 000 = 120 v/ph. **Với những giá trị này `RUN` 3000 v/ph (500 000 đơn vị/s) sẽ bị chặn hoặc lỗi** (tôi không đoán mã lỗi).

Nếu S2 (1 vòng = 262144): 3000 v/ph = 13 107 200 đơn vị / s, có thể **vượt giá trị lớn nhất QD75MH4 cho phép** (chưa kiểm); đây là lý do thêm để ưu tiên S1 hoặc tra sổ tay.

## 3. Các điểm cần quyết

### 3.1 External input signal selection (Axis 1 đang "Use Input of Servo Amplifier")

- Giá trị này chọn FLS / RLS / DOG đọc **từ ngõ vào của servo (CN3)** hay **từ đầu nối 40 chân của QD75MH4**. Axis 2..4 đang `0: Use Input of QD75MH`.
- Bạn đã bỏ trống CN3. Nếu Axis 1 đọc từ servo, tín hiệu phải đi qua ngõ vào CN3 chưa đấu (không có DICOM / 24 V), và Notion nói cách này cần **chỉnh thêm tham số phía servo** (chưa biết tham số nào).
- **Đề xuất: đổi Axis 1 sang `0: Use Input of QD75MH`**: đọc từ đầu nối 40 chân (cũng bỏ trống) với Positive Logic, không phụ thuộc cấu hình CN3. **Suy luận, chưa kiểm.**
- Cách xác nhận: sau khi ghi, mở **External I/O signal monitor** của QD75MH4; FLS / RLS / STOP phải hiện trạng thái **bình thường** (không báo hành trình / dừng), và `READY` lên. Nếu giữ `1` mà vẫn báo lỗi hành trình thì đổi `0`.

### 3.2 Software stroke limit (đang Valid, ±2³¹ đơn vị)

- Spindle quay vô hạn một chiều. Ở 3000 v/ph và 10000 / vòng, tốc độ 500 000 đơn vị / s chạm 2³¹ sau khoảng **72 phút** quay liên tục cùng chiều nếu **Md.20** tích lũy.
- Hiệu ứng khi chạm giới hạn mềm lúc JOG: **chưa kiểm** (có thể lỗi dừng trục). docs/22 mục 5.2 cũng ghi "QD75MH4 thật có tràn tự nhiên không: chưa kiểm".
- **Đề xuất khởi đầu:** giữ nguyên khi thử ngắn. Khi đưa vào chạy thật, thử JOG dài qua mốc đó trên máy (hoặc đặt **Software stroke limit valid/invalid = `1: Invalid`**, vì spindle không có hành trình; khi đó cũng không còn lớp bảo vệ hành trình nào, FLS / RLS đã bị bỏ qua bằng Positive Logic).

### 3.3 Current feed value during speed control

- Đang `0: Not update of sending current value`. PLC `08_P_SPINDLE` **đọc góc từ Md.20** sau JOG (D507); nếu Md.20 **không cập nhật khi JOG** thì `ALIGN` tính sai.
- docs/22 mục 9 đã ghi "Md.20 có cập nhật khi JOG: chưa kiểm".
- **Kết quả đo (người dùng báo 2026-12-17, bằng Positioning Test, không có ảnh):** Current feed value trước JOG **A = 0**, sau JOG và dừng **B = 5116**. Md.20 **có cập nhật khi JOG** với giá trị `0: Not update` → **giữ nguyên `0`**, không cần đổi. Chưa ghi JOG speed / thời gian giữ nút, và chưa đối chiếu với góc quay thật (5116 / 10000 ≈ 0,51 vòng nếu S1 đúng).
- **Cách làm:** thử `RUN` rồi `STOP`; nếu Md.20 không đổi (hoặc D507 không đổi) thì đổi tham số này sang giá trị **cập nhật** (giá trị tiếp theo của danh sách; xem mô tả trong GX Works2). Chưa kiểm cái nào là đúng.

### 3.4 Forced stop valid/invalid selection (= `1: Invalid`)

- Một giá trị chung cho cả module (không theo trục). `Invalid` nghĩa là **QD75MH4 không dùng ngõ dừng khẩn của nó**. Ở docs/26 mục 3.1 servo cũng đã bỏ EM1 (PA04 `0100h`).
- Kết quả: **cả hai lớp dừng khẩn mặc định đều tắt**. Để thử không tải thì chấp nhận được, nhưng trước khi gắn mũi khoan thật phải có đường dừng khác (docs/26 mục 3.2, 4).
- Tôi chưa biết QD75MH4 truyền dừng khẩn này xuống servo qua SSCNET thế nào, và chưa biết bật `Valid` thì phải đấu chân nào. **Tra sổ tay QD75MH4.**

## 4. Axis 2, 3, 4 (không dùng)

- Ảnh: Axis 2..4 đang để mặc định, FLS / RLS / STOP `Negative Logic`, `Use Input of QD75MH`.
- Nếu GX Works2 / QD75MH4 báo lỗi vì trục 2..4 không có servo SSCNET thì cần đặt chúng là "không dùng" trong cấu hình hệ thống SSCNET (**cách làm chưa có trong dự án, tra sổ tay**). Chưa biết có lỗi hay không.
- Không dùng chung giá trị của Axis 1 cho Axis 2..4 để tránh vô tình điều khiển trục không tồn tại.

## 5. Ghi xuống và kiểm

1. **Ghi tham số** vào module. Ảnh cho biết các nhóm Basic 1 và Detailed 1 chỉ **có hiệu lực khi PLC READY (Y0)** chuyển ON. Cách làm: chuyển PLC RUN→STOP→RUN hoặc cấp nguồn lại khung (chi tiết thao tác: GX Works2).
2. Mở **Positioning Tool / External I/O Signal Monitor** (theo Notion):
   - READY của Axis 1 (X020 theo docs/22) = ON.
   - FLS, RLS, STOP ở trạng thái bình thường (không báo lỗi hành trình).
3. **JOG thử từ GX Works2** (không mũi khoan, phanh đã nhả, tay trên E-stop tủ):
   - 60 v/ph = 10 000 đơn vị / s (nếu S1) quay êm, đúng chiều ren?
   - Md.20 tăng? (mục 3.3)
   - Đo xem 1 vòng thực = bao nhiêu đơn vị (mục 1).
4. Nếu báo lỗi: ghi **mã lỗi hiển thị**, đừng đoán nghĩa. Notion nhắc lỗi **104 / 105** (lỗi hành trình phần cứng) và **AL.E6** của servo, cả hai là **chưa kiểm**.
5. Chỉ khi JOG ổn mới chạy `08_P_SPINDLE` (docs/22 mục 10, bước 4 trở đi). Nhớ `sp_test.py` chỉ kiểm giả lập.

### 5.1 Lỗi đã gặp trên máy (ảnh Positioning Test, 2026-12-17) *[đã đọc từ ảnh; nguyên nhân là suy luận]*

| Hiện tượng (ảnh) | Ý nghĩa |
|---|---|
| **Axis error number = 108** (Axis #1) | GX Works2 mô tả: "Impossible to start: start được yêu cầu khi trạng thái hoạt động của trục không cho phép start". Cách xử lý theo GX Works2: không yêu cầu start khi trạng thái trục khác "standby" |
| **Axis operation status** Axis #1 = **Servo OFF** | Servo chưa bật nên JOG bị từ chối với lỗi 108. Đây là nguyên nhân trực tiếp (ảnh) |
| Axis #2 = "Servo amplifier disconnected" | Bình thường, chỉ có 1 servo. Axis #1 **không** báo "disconnected", tức QD75MH4 thấy servo của Axis 1 qua SSCNET (suy luận từ ảnh) |
| Current feed value = 16 pulse, Warning = 0 | không phải lỗi |

Cách xử lý (thứ tự):
1. Bấm **Error/Warning Reset**; Axis error number phải về 0.
2. Xem **LED servo**: nếu hiện **AL.E6** thì chưa vô hiệu EM1 (docs/26 mục 3.1: PA04 `0100h`, rồi tắt/bật nguồn servo); nếu hiện mã **AL.xx** khác thì ghi lại, đừng đoán nghĩa; nếu không có alarm thì kiểm **mạch chính L1/L2/L3** đã có điện chưa (chỉ có L11/L21 thì servo chưa sẵn sàng; suy luận, tra sổ tay).
3. Cấp 24 V nhả phanh (thường trực, docs/26 mục 4.5), tay ở E-stop.
4. Bấm **Servo ON/OFF Request** (trong ảnh nút đang xám; xem có sáng lên sau bước 1 không). Khi Axis operation status đổi sang trạng thái sẵn sàng (không còn "Servo OFF") mới JOG.
5. JOG thử: 1000 pulse/s trong ảnh = 6 v/ph nếu 1 vòng = 10000 đơn vị. Đủ chậm để thử chiều quay.

**Lỗi 106 (ảnh thứ hai, sau khi bấm Servo ON/OFF Request):** "Stop signal ON at start: start được yêu cầu khi tín hiệu stop đang ON". GX Works2 chỉ hai nơi kiểm: **Y4** của Axis 1 (tín hiệu dừng từ PLC, địa chỉ thật `Y024` vì module ở I/O 0020) và **ngõ vào ngoài STOP** (đầu nối 40 chân).
- **Nguyên nhân khả dĩ nhất (suy luận có bằng chứng trong ảnh):** Pr.22 của **STOP** đang `1: Positive Logic` mà chân STOP **chưa đấu**. Với Positive Logic, chân để trống bị đọc là **ON**; ảnh monitor trước đó cũng cho thấy Lower limit Axis 1 (Positive, chưa đấu) = **ON** còn Axis 2 (Negative, chưa đấu) = **OFF**. FLS / RLS bật ON là "bình thường", nhưng **STOP bật ON là "đang dừng"**. Notion gom cả STOP vào Positive là sai.
- **Sửa:** đổi **Input signal logic: Stop signal** của **Axis 1** về **`0: Negative Logic`**, giữ Lower / Upper limit là Positive. Ghi tham số xuống module, **bật lại PLC READY** (hoặc cấp nguồn lại khung), **Error/Warning Reset**, rồi thử Servo ON lại.
- **Kiểm chứng:** trong cửa sổ Monitor kéo xuống dòng tín hiệu ngoài **Stop signal** của Axis 1; sau khi sửa phải **OFF**. Nếu vẫn ON hoặc vẫn lỗi 106 thì xem **Y024** (đang chương trình PLC nào ghi? `08_P_SPINDLE` ghi Y024 = `STOPL OR (NOT SAFE AND BUSY)`; chỉ có tác dụng nếu đã nạp) bằng Device Test / monitor.

**Kết quả (người dùng báo 2026-12-17): JOG bằng Positioning Test đã chạy được** sau các bước trên (STOP về Negative Logic, Servo ON). Chưa ghi lại: có phải chỉ đổi STOP là đủ hay còn bước khác (CPU RUN / PLC READY / Y020), tốc độ và chiều quay đã thử, và **đã đo "+10000 đơn vị = đúng 1 vòng" sau đó (cùng ngày): đúng** (mục 1A.2).

**Cập nhật 2026-12-17:** sổ tay QD75MH (trích qua NotebookLM) cho Servo ON = **Y1 "All axis servo ON" (Y021 với module ở I/O 0020) + Cd.100 "Servo OFF command" = 0** (Axis 1: buffer memory 1551); trạng thái đọc ở **Md.26** (809: 21 = Servo OFF, 20 = servo chưa nối / mất nguồn) và Md.108 (876 / 877: b0 READY, b1 Servo ON). `08_P_SPINDLE` đã thêm các bước này ([22](22_SPINDLE_SERVO_MRJ3_QD75MH.md) mục 6.3): **đã chạy trên PLC giả, chưa biên dịch GX Works2, chưa thử máy**. Lệnh 108 trong sổ tay: start khi trạng thái trục không phải chờ / dừng.

## 6. Việc mở

1. ~~Chốt S1 / S2 (mục 1)~~ **Đã chốt S1 ngày 2026-12-17** (đo trên máy: 10000 đơn vị = đúng 1 vòng); không phải sửa `SP_UPR` / `st_spindle()` / yaml.
2. Đọc sổ tay QD75MH4 cho: Unit pulse với AP / AL, giá trị tốc độ tối đa, hành vi giới hạn mềm khi JOG, tham số tín hiệu dừng khẩn, cách khai báo trục không dùng.
3. Chụp tiếp phần cuộn bên dưới của "Detailed parameters 2" và nhóm OPR để rà.
4. Phanh đã chốt 2026-12-17: luôn nhả (docs/26 mục 4.5). Còn chốt dừng khẩn thay EM1 (docs/26 mục 3.2).
5. Sau khi chốt, ghi các giá trị đã đặt thật vào mục 2 (thêm cột "Đã đặt") và cập nhật [docs/20](20_TRANG_THAI_HE_THONG.md).
