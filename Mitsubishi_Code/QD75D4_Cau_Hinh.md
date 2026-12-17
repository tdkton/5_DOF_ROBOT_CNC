# Cấu hình QD75D4, chương trình 4 trục và kiểm chứng xung

Tài liệu này đi cùng chương trình PLC V2 ([CAU_TRUC_CODE_PLC.md](CAU_TRUC_CODE_PLC.md), bộ `st/`) và chế độ
**Mô phỏng theo xung QD75** trong phần mềm mô phỏng. Số giới hạn theo bậc tốc độ lấy từ [Safety.md](../docs/Safety.md) mục 8,
không lặp lại ở đây.

## 1. Đọc được gì từ file `ThuanMan_RobotCNC.gxw`

File là kho OLE độc quyền của GX Works2. Tôi chỉ **đọc** (không ghi vào file). Phần chương trình ladder được nén nên
**không đọc được**: tôi không thấy code trục 1 của bạn, chỉ thấy comment thiết bị.

| Mục | Giá trị đọc được | Hệ quả |
|---|---|---|
| Slot 7 | **QD75D4, I/O bắt đầu 0A0, 32 điểm** | Tín hiệu là **X0A0…, Y0A0…**, bộ nhớ đệm **U0A\G…** (không phải X0 / U0 như bản ladder cũ) |
| Slot 2 | QD75MH4, I/O bắt đầu 020, có cả bộ tham số riêng | **Module THẬT** (từ 2026-12-17: điều khiển spindle MR-J3-10B qua SSCNET, docs/22). GIỮ trong I/O assignment. (Ghi chú cũ "xóa" đã bỏ.) Nếu khung không có module ở 020, CPU báo lỗi cấu hình I/O. Cũ: xóa khỏi I/O assignment nếu đúng như vậy (tôi không tự xóa) |
| Comment thiết bị | X0A0 READY, X0A8 lỗi, X0AC BUSY, X0B0 start complete, X0B4 positioning complete, Y0A0 PLC READY, Y0B0 start, M10 / M20–M23, D100 / D102 / D104, D200 / D204, U0A\G804 / 1500 / 1502 / 2000 | Khớp với bảng thiết bị trong [qd75_defs.py](../Shared/qd75_defs.py) |
| Kết nối | Ethernet 192.168.250.52, cổng 5010 (cấu hình trong project) | Python nối được song song với GX Works2 nếu GX dùng cổng khác (USB / nối tiếp) |
| QD75D4 tham số, **4 trục giống hệt nhau** | Pr.1 = 3 (pulse), **Pr.2 = 10 000, Pr.3 = 10 000, Pr.4 = 1** (gear = 1), Pr.8 = 200 000, Pr.9 / Pr.10 = 1 000 ms, giới hạn mềm ±2³¹ (tắt), JOG limit = 20 000, phần còn lại mặc định | Gear đã đúng. Các giá trị tốc độ, thời gian, hành trình **chưa an toàn** cho lần chạy đầu, xem mục 2 |

Cách đọc có thể sai nếu GX Works2 lưu khác dự kiến: hãy **mở lại Parameter trong GX Works2 và đối chiếu** các giá trị ở bảng mục 2 trước khi tin.

## 2. Hiện trạng so với bậc A (chạy từng trục, lần đầu)

Axis n là trục GX Works2: **Axis 1 = J2, Axis 2 = J1, Axis 3 = J4, Axis 4 = J3**.

| Tham số (tên trong GX Works2) | Hiện tại (4 trục) | Cần đặt Axis 1 (J2) / Axis 2 (J1) / Axis 3 (J4) / Axis 4 (J3) | Ghi chú |
|---|---|---|---|
| Unit setting | pulse | giữ | |
| Number of pulses per rotation (AP) / Movement amount per rotation (AL) / Unit magnification (AM) | 10 000 / 10 000 / 1 | giữ | Gear = 1; phải khớp **PA05 = 10 000** ở driver |
| Pulse output mode / Rotation direction setting | chưa đọc được | khớp **PA13** (dạng xung lệnh) ở driver | Sai chiều: đổi Rotation direction, **không** đổi dấu trong code |
| Speed limit value (Pr.8), xung/s | 200 000 | **15 000 / 24 000 / 2 000 / 20 000** | Bậc A. Giá trị hiện tại bằng 76 % tốc độ lớn nhất và gấp 8 đến 100 lần bậc A |
| Acceleration / deceleration time 0 (Pr.9 / Pr.10), ms | 1 000 | **2 400 / 1 050 / 1 620 / 1 050** | Safety.md 8.2 |
| Acceleration / deceleration time 1 (Pr.25 / Pr.28), ms | mặc định | **1 000** cho cả 4 trục | Quỹ đạo nối suy dùng thời gian số 1 (hằng `ACC1_MS`) |
| Software stroke limit upper / lower (Pr.12 / Pr.13) | ±2 147 483 647 | **±41 600 / ±50 000 / ±8 300 / ±41 600** (±15°) | Safety.md 8.4; chỉ có nghĩa sau khi homing |
| JOG speed limit value | 20 000 | **13 000 / 16 000 / 1 600 / 13 000** | Safety.md 8.3; J4 hiện chạy tay 36 °/s |
| Interpolation speed specification method (Pr.20) | mặc định (0) | **1: tốc độ trục chuẩn (reference axis)** | **Bắt buộc** với nội suy 4 trục: đặt 0 thì start báo lỗi 523. Đặt cho cả 4 trục |
| S-curve ratio / acceleration process | mặc định | **S-curve, 100 %** | |
| Rapid stop deceleration time | mặc định | **600 / 300 / 400 / 300 ms** | |

Tên tham số là chắc, số hiệu Pr.xx tôi nhớ theo manual nên có thể lệch. Dùng **tên** khi tìm trong GX Works2.

Khi nội suy 4 trục, **trục chuẩn do PC chọn** (khớp đi nhiều nhất trong chuyển động; ladder V2 start đúng trục đó). Tốc độ trong bảng tạm là tốc độ trục chuẩn, QD75 tự tính 3 trục kia theo tỉ lệ quãng đường và các trục đối tác có thể chạy nhanh hơn tốc độ đặt, vì vậy PC kiểm Pr.8 **từng trục**. Pr.8 từng trục theo cột "Cần đặt" ở bảng trên.

## 3. Bảng thiết bị

Trục 1 giữ nguyên thiết bị của bạn. Trục 2 đến 4 là khối mới, không trùng với trục 1 hay khối quỹ đạo.

| | Trục 1 (J2) | Trục 2 (J1) | Trục 3 (J4) | Trục 4 (J3) |
|---|---|---|---|---|
| Đích (32 bit, xung) | D100 | D110 | D120 | D130 |
| Tốc độ (32 bit, xung/s) | D102 | D112 | D122 | D132 |
| Tốc độ JOG | D104 | D114 | D124 | D134 |
| Vị trí Md.20 (32 bit) | D200 | D240 | D250 | D260 |
| Vận tốc Md.22 | D202 | D242 | D252 | D262 |
| Cảnh báo / mã lỗi | D204 / D205 | D244 / D245 | D254 / D255 | D264 / D265 |
| M: chạy tuyệt đối / dừng / reset lỗi / JOG+ / JOG− | M20 / M22 / M23 / M24 / M25 | M40 / M42 / M43 / M44 / M45 | M50 / M52 / M53 / M54 / M55 | M60 / M62 / M63 / M64 / M65 |
| Tín hiệu QD75: READY / lỗi / BUSY / start complete | X0A0 / X0A8 / X0AC / X0B0 | / X0A9 / X0AD / X0B1 | / X0AA / X0AE / X0B2 | / X0AB / X0AF / X0B3 |
| Y: dừng / JOG+ / JOG− / start | Y0A4 / Y0A8 / Y0A9 / Y0B0 | Y0A5 / Y0AA / Y0AB / Y0B1 | Y0A6 / Y0AC / Y0AD / Y0B2 | Y0A7 / Y0AE / Y0AF / Y0B3 |

Quỹ đạo, giao thức lệnh D320..D330 và trạng thái D210..D227: xem [PLC_Device_Map.md](../PC_Code/plc_link/PLC_Device_Map.md) và [CAU_TRUC_CODE_PLC.md](CAU_TRUC_CODE_PLC.md). Lệnh chạy 1 trục ghi positioning data **No.600**, quỹ đạo dùng **No.1 đến 590**.

## 4. Đưa chương trình vào GX Works2

Làm theo [CAU_TRUC_CODE_PLC.md](CAU_TRUC_CODE_PLC.md) mục 6 (bộ `st/`, Structured project, khai báo trong Program Setting). **Chưa ghi xuống PLC** cho tới khi xong mục 5.

## 5. Kiểm chứng mã positioning identifier (1 phút, làm trước khi chạy thiết bị)

Ladder và [qd75_defs.py](../Shared/qd75_defs.py) giả định: Da.1 ở b1–b0, Da.5 ở b3–b2, Da.3 ở b5–b4, Da.4 ở b7–b6,
Da.2 ở b15–b8, mã **ABS 1 trục = 01H, ABS 4 trục tuyến tính = 1AH**. Tôi **không kiểm chứng được** các mã này từ manual
(file quá lớn để đọc), nên hãy kiểm bằng chính module:

1. Trong **Positioning data** của trục 1, nhập một dòng: ABS linear 1, Operation pattern = Independent, Acceleration/Deceleration No. = 0. Ghi xuống module.
2. Mở **Buffer Memory Monitor** của QD75D4 (U0A), xem **G2000** dạng hex. Phải ra **0100H**. Khác đi thì ghi giá trị thật.
3. Lặp lại với dòng *ABS linear 4* (4-axis linear interpolation), pattern = Continuous path, Acc/Dec No. = 1. Phải ra **1A53H** (đúng với `identifier(CTRL_ABS4, PAT_PATH)`).
4. Nếu lệch: sửa `CTRL_ABS1` / `CTRL_ABS4` hoặc cách ghép bit trong `Shared/qd75_defs.py`, chạy lại `python Mitsubishi_Code/gen_plc.py`.

## 6. Mô phỏng và kiểm chứng xung (không cần PLC)

Đường đi của dữ liệu, mỗi bước kiểm chứng được độc lập:

```
quỹ đạo (PC) → đoạn QD75 → bảng tạm PLC (word) → QD75 giả lập → xung từng trục → góc khớp → mũi dụng cụ
```

- Kiểm tra bằng dòng lệnh: `python -m robot.qd75_verify --demo ptp --override 0.2` (chạy trong thư mục PC_Code). Mã thoát khác 0 nếu có kiểm tra không đạt.
- Trong phần mềm mô phỏng: nhóm **Mô phỏng theo xung QD75** → *Tính và kiểm chứng* → *Phát xung*. Mô hình robot quay theo đúng chuỗi xung, đường xanh lá là mũi dụng cụ dự định, bảng truyền động hiển thị tần số xung thật.

Bộ kiểm tra: (1) bảng tạm giải mã lại trùng đoạn (đúng hoán vị Axis 1 = J2…, tách 32 bit), (2) xung cuối đúng từng xung, (3) tổng xung mỗi trục khớp kế hoạch, (4) tốc độ xung mỗi trục ≤ Pr.8 và tốc độ trục chuẩn ≤ Pr.8 của chính trục đó, (5) góc khớp trong giới hạn mềm, (6) mũi dụng cụ lệch hình học < 1 mm so với quỹ đạo, (7) không tràn 32 bit, (8) các cảnh báo của `check_segments`. Thử âm bằng cách đổi `qd75_al` hoặc `speed_limit_pps` thì các mục tương ứng báo **LỖI**.

**Giới hạn của mô hình:** QD75 thật làm mượt chuyển tốc bằng S-curve và chạy theo chu kỳ 0,88 ms; mô hình dùng đoạn hình thang, bước 1 ms. Vì vậy **hình học đường đi** đáng tin (lệch dưới 1 mm), còn **thời gian** có thể lệch vài chục phần trăm. Chỉ số lệch mũi theo thời gian trong báo cáo là hệ quả của điều đó, không phải lỗi.

## 7. Kiểm chứng trên thiết bị thật (theo thứ tự, dừng ngay nếu một bước không đạt)

1. **Ngoại tuyến:** mục 6 đạt cho đúng quỹ đạo định chạy.
2. **Ghi PLC, chưa cấp lực:** kiểm tra mục 5 (identifier). Servo OFF, dùng `python tools/qd75_live_compare.py` (chỉ đọc) để xem Md.20 khớp điểm đầu quỹ đạo.
3. **QD75 phát xung, motor tháo khỏi hộp số (hoặc tháo khớp):** chạy lệnh 1 trục, so ba con số: **Md.20 trong PLC**, **số xung lệnh tích lũy trên driver** (MR Configurator2, *Cumulative command pulses*), **vòng quay motor thấy được**. +10 000 xung phải ứng với đúng 1 vòng motor. Kiểm được cáp, PA05, PA13 và chiều quay.
4. **Chạy quỹ đạo cả 4 trục, motor vẫn tháo:** `python tools/qd75_live_compare.py --demo ptp --override 0.1 --run`. Công cụ so Md.20 theo thời gian với chuỗi xung giả lập, in độ lệch lớn nhất từng khớp và xung cuối. Hai bên phải **trùng xung cuối** và lệch đường đi nhỏ. Nếu QD75 từ chối start khi chưa có tín hiệu drive unit READY, nối tín hiệu đó bằng tay.
5. **Lắp cơ cấu, bậc A** theo Safety.md 8.7, cùng quỹ đạo `--override 0.1`.

Chỉ chuyển sang bậc B khi bậc A chạy sạch, không cảnh báo và không lỗi AL.52.

## 8. Chưa kiểm chứng được

| Điều | Cách xác nhận |
|---|---|
| Mã identifier, mã kiểu điều khiển 4 trục (1AH) | Mục 5 |
| Số hiệu Pr.xx và địa chỉ bộ nhớ đệm Cd.17 (JOG speed, 1518), Md.44 (835) | So với manual SH-080058, hoặc dùng Buffer Memory Monitor |
| Cú pháp ST (gán bộ nhớ đệm có chỉ số Z, `FOR` dùng thanh ghi D, hằng hex) | Dán vào GX Works2, dòng nào báo lỗi thì sửa |
| QD75MH4 ở 020 có thật trên khung không | Nhìn khung: phải có (spindle). Cấu hình tham số Axis 1 theo docs/22 mục 3–4 |
