# 08 – Từ điển ký hiệu và thuật ngữ

Tra nhanh các ký hiệu xuất hiện trong code, tài liệu và màn hình. Mỗi mục kèm nơi định nghĩa gốc. Bản đồ thiết bị PLC đầy đủ nằm ở [`Shared/qd75_defs.py`](../Shared/qd75_defs.py) (nguồn duy nhất) và [01_TONG_QUAN_HE_THONG.md](01_TONG_QUAN_HE_THONG.md) mục 4.

## 1. Khớp, trục, driver (hay nhầm nhất)

| Ký hiệu | Nghĩa | Ghi chú |
|---|---|---|
| J1..J4 / q1..q4 | Khớp vật lý (đế, vai, khuỷu, cổ tay) | Mảng Python **theo thứ tự khớp** |
| Axis 1..4 | Trục QD75 trong GX Works2 | Phía PLC chỉ biết Axis |
| Ánh xạ | **Axis1=J2, Axis2=J1, Axis3=J4, Axis4=J3** | `config.ini` `qd75_axis = 2, 1, 4, 3` (theo thứ tự khớp J1..J4) |
| Tủ (cabinet) | J1 = tủ 4, J2 = tủ 3, J3 = tủ 2, J4 = tủ 1 | vị trí driver trong tủ điện |
| Driver | J1, J2, J3: MR-JE-40A; J4: MR-J3-10A | J4 phải là **10A** (nhận xung); 10B (SSCNET) không nhận xung, **chưa xác nhận bằng nhãn** |
| Tỉ số hộp số N | J1 1:120, J2 1:100, J3 1:100, J4 1:20 | `[drive] gear_ratio` |
| Spindle BS52 | 400 W, 48 VDC, chạy riêng | **không phải khớp**, không có q5 |
| TCP / mũi dao / EEF | Điểm dụng cụ ở cuối khâu 4 | cách trục J4 một đoạn `d_tool` ≈ 250 mm |

## 2. Góc, hệ toạ độ, đơn vị

| Ký hiệu | Nghĩa |
|---|---|
| Góc thực (encoder) | Góc robot thật, 0 = home. Dùng ở config, GUI, `Planner` |
| Góc DH | Góc trong bảng DH = góc thực + home_offset (`[joint_zero]`); chỉ dùng trong `kinematics.py` |
| home_offset_deg | −90, 90, −90, −90 |
| pitch | Góc nghiêng dụng cụ; khoan dùng **−90°** (dụng cụ chỉ xuống) |
| Hệ thế giới | mm; z = 0 mặt bàn; robot ở tâm bàn 2 m × 2 m; `flip_y = true` (trục Y thực ngược CAD) |
| rad / độ | Python (`Planner`, `Trajectory`) dùng **rad**; GUI và lệnh CLI nhập **độ**; toạ độ mũi dao **mm** |
| xung | Đơn vị lệnh QD75 (Pr.1 = pulse). Quy đổi: `xung = q_rad × pulses_per_rad × dir`, J1 = 3333,3 xung/° khớp (10000 × 120 / 360) |
| pps | xung/giây |
| ppr | xung lệnh / vòng motor = 10000 |
| DH | Denavit-Hartenberg. Tham số d1, a1, a2, d2, a3, d_tool trong `config.ini` (đo từ CAD) |
| FK / IK | Động học thuận / nghịch (`robot/kinematics.py`) |
| PTP | Điểm–điểm, 4 khớp cùng một s(t), đến đích cùng lúc |
| Septic | Đa thức bậc 7 (profile mặc định) |
| S-curve / DoubleS | Profile 7 đoạn giới hạn jerk; dùng cho ăn dao và đường thẳng Descartes |
| Jerk | Đạo hàm gia tốc (°/s³); `j_max_deg_s3` |
| override | Tỉ lệ tốc độ 0..1; bậc B tối đa 0,25 |
| `k` (hệ số giãn) | Thời gian giãn để giữ v/a/j trong giới hạn: v/k, a/k², j/k³ |

## 3. Quỹ đạo, đoạn, trục chuẩn

| Ký hiệu | Nghĩa |
|---|---|
| Move | Một chuyển động (`planner.Move`): có `tr` (quỹ đạo) hoặc chỉ chờ |
| Trajectory | `t, q, qd, qdd, qddd` mẫu 2 ms |
| Đoạn (segment) | Một điểm nội suy ~50 ms: xung tuyệt đối 4 khớp + tốc độ trục chuẩn |
| Trục chuẩn / reference axis | Trục QD75 quyết định tốc độ nội suy (Pr.20 = 1); do PC chọn (khớp đi nhiều nhất); ghi `D327` |
| MAX_SEG | 590 đoạn tối đa (data No.1..590); No.600 dành cho chạy tay 1 trục |
| MIN_REF_PULSE | 3: mỗi đoạn trục chuẩn phải dịch ≥ 3 xung, nếu không gộp đoạn |
| Bảng tạm | `D1000 + 16k`, 16 word/đoạn |
| `ptp_tool_v_mm_s` | Giới hạn tốc độ mũi dao khi PTP (250 mm/s ở override 100 %) |
| Chống rung | `T ≥ N / f_min`, `f_min = 3 Hz` |
| `straight_tol_mm` | Độ lệch cho phép so với đường thẳng lý tưởng (0,5 mm) |
| Chu kỳ khoan | PTP trên lỗ → hạ tiếp cận → chờ `settle_s` → (lùi đáy −0,5 → ăn dao `peck_mm` → rút) lặp → rút lên |

## 4. Tham số QD75D4 (Pr = Parameter, Cd = Control data, Md = Monitor data, Da = Positioning data)

| Ký hiệu | Nghĩa | Giá trị / ghi chú |
|---|---|---|
| Pr.1 | Đơn vị | 3 = pulse |
| Pr.2 / Pr.3 / Pr.4 | Số xung/vòng (AP) / lượng dịch/vòng (AL) / hệ số (AM) | **10000 / 10000 / 1** → điện tử gear = 1. Từng có Pr.3 = 20000 (sai, hệ số 0,5) |
| Pr.8 | Giới hạn tốc độ | theo bậc; B: Axis1..4 = 37500 / 60000 / 5000 / 50000 |
| Pr.9, Pr.10 | Thời gian tăng / giảm tốc | |
| Pr.12 / Pr.13 | Giới hạn mềm trên / dưới | bậc B ±45° |
| Pr.20 | Cách đặt tốc độ nội suy | **= 1** (trục chuẩn) bắt buộc cho 4 trục |
| Pr.25 / Pr.28 | Acc/Dec No.1 | `ACC1_MS = 1000` trong code |
| Pr.31 | JOG tốc độ tối đa | |
| Pr.34 | Kiểu tăng/giảm tốc | 1 = S-curve |
| Md.20 | Giá trị vị trí hiện hành | `G800 + 100(i−1)` (32 bit) |
| Md.22 | Tốc độ | `G804..` |
| Md.23 | Mã lỗi trục | `G806..` → `D205/D245/D255/D265` và `D212..D215` |
| Md.24 | Mã cảnh báo | `G807..` |
| Md.44 | (địa chỉ 835 trong code, **chưa kiểm chứng**) | `D211` |
| Cd.3 | Số hiệu positioning data cần start | `G1500 + 100(i−1)`; =1 (quỹ đạo, trục chuẩn), =600 (chạy tay) |
| Cd.5 | Reset lỗi trục | `G1502 + 100(i−1)` |
| Cd.17 | Tốc độ JOG | `G1518 + 100(i−1)` |
| Data No.n | Positioning data | địa chỉ `2000 + 6000(i−1) + 10(n−1)` (10 word) |
| Identifier | Word đầu của data: kiểu điều khiển + pattern + Acc/Dec | `0100H` = ABS 1 trục; `1A5xH` = ABS 4 trục (3 = continuous path, 0 = kết thúc) – **chưa kiểm trên thiết bị** |
| ABS / INC | Tuyệt đối / tương đối | quỹ đạo dùng ABS |
| OPR | Về gốc (homing) | **chưa làm** |
| Continuous path | Nối liên tục các đoạn không dừng | |

## 5. Tín hiệu I/O QD75D4 (module ở 0A0)

| X | Nghĩa | Y | Nghĩa |
|---|---|---|---|
| X0A0 | QD75 READY | Y0A0 | PLC READY (luôn bật) |
| X0A8..AB | Lỗi trục 1..4 | Y0A4..A7 | Stop trục 1..4 |
| X0AC..AF | BUSY trục 1..4 | Y0A8..AF | JOG +/− (cặp A8/A9 = trục 1, AA/AB = 2, …) |
| X0B0..B3 | Start complete 1..4 | Y0B0..B3 | Start trục 1..4 |
| X0B4..B7 | Positioning complete | | |

Chi tiết và dây đấu: [06_BANG_GAN_CHAN_XY.md](06_BANG_GAN_CHAN_XY.md).

## 6. Thiết bị PLC (D / M / SM)

### D (word)

| D | Nghĩa |
|---|---|
| D100/110/120/130 (+0,+2,+4) | Chạy tay: đích(32), tốc độ(32), tốc độ JOG(32) trục 1..4 |
| D200/240/250/260 (+0…+5) | Trạng thái trục: vị trí(32), vận tốc(32), cảnh báo, mã lỗi |
| D210 | Trạng thái quỹ đạo: 0 rỗng, 1 đã nạp, 2 chạy, 3 xong, 9 lỗi |
| D211 | Md.44 (số đoạn, **chưa kiểm chứng**) |
| D212..D215 | Mã lỗi trục 1..4 |
| D220..D227 | Vị trí 4 trục (thấp, cao) |
| D300 | Số đoạn N |
| D320 / D321 | Mã lệnh / số thứ tự |
| D322 / D323 / D324 | Ack / kết quả (1 OK, 9 từ chối) / lý do |
| D325 | Trạng thái hệ thống: 0 không an toàn, 1 an toàn chưa gốc, 3 sẵn sàng, 4 chạy, 9 lỗi |
| D327 / D328 | Trục chuẩn / thời gian tối đa (0,1 s) |
| D330 / D331 | Heartbeat (PC) / bản sao nội bộ |
| D332..D336 | Nội bộ: đã chép, số đoạn/chu kỳ, tạm, vòng FOR |
| D337 / D338 / D339 | Bộ đếm xung 0,1 s: heartbeat / quá thời gian / chờ reset |
| D340..D347 / D348 | Vị trí mong đợi 4 trục / dung sai |
| D350..D365 | Biên trên/dưới dung sai (nội bộ) |
| D370 / D371 | Tạm so sánh vị trí 32 bit |
| D1000.. | Bảng tạm đoạn |

### M (bit)

| M | Nghĩa |
|---|---|
| M20/40/50/60 + 0,2,3,4,5 | Chạy tay: ABS, dừng, reset, JOG+, JOG− (trục 1..4); +1 chốt dừng tay; +6 yêu cầu start |
| M100 / M101 / M102 | An toàn phần cứng / cho phép tự động (**chưa dùng**) / cho phép tay |
| M103 / M104 | Mất heartbeat / **đã xác nhận gốc** |
| M106 | D330 vừa đổi |
| M107 / M108 / M109 | Chốt dừng quỹ đạo / yêu cầu dừng (1 chu kỳ) / quá thời gian |
| M110..M115 | Alias an toàn: E-stop OK, cửa đóng, alarm driver trục 1..4 |
| M116 | Đã gán đủ đầu vào an toàn |
| M118 | Đang chờ lỗi trục hết sau RESET |
| M120..M128, M139 | Lỗi chốt: E-stop, cửa, alarm 1..4 (M122..M125), lỗi trục QD75 (M126), quá thời gian (M128); M139 = có lỗi |
| M200..M209 | Lệnh: có lệnh mới, LOAD/RUN/STOP/RESET/CONFIRM, được chấp nhận |
| M210 | Đang nạp quỹ đạo |
| M216 / M217 | Có trục BUSY / có trục lỗi |
| M218 / M219 / M220 / M221 | BUSY chu kỳ trước / xung 0,1 s / SM410 chu kỳ trước / bit "mượn" so sánh |
| M230, M241..M244 | Đúng vị trí đầu (cả 4, từng trục) |
| M300..M311 | Nút chạy tay chu kỳ trước (bắt cạnh) |

### SM (đặc biệt)
`SM400` luôn ON; `SM402` ON chu kỳ quét đầu sau RUN; `SM410` xung 0,1 s (50 ms bật/50 ms tắt).

### Mã lệnh, lý do từ chối
Mã lệnh: **1 LOAD, 2 RUN, 3 STOP, 4 RESET, 5 CONFIRM**. Lý do từ chối (`D324`): bảng 13 mã ở [04_FAULT_THUONG_GAP.md](04_FAULT_THUONG_GAP.md) mục 3.

## 7. Driver servo (Mitsubishi)

| Ký hiệu | Nghĩa |
|---|---|
| MR-JE-40A / MR-J3-10A | Driver nhận xung vị trí (A = analog/xung). **MR-J3-10B dùng SSCNET, không nhận xung** |
| PA05 | Số xung lệnh/vòng motor = **10000 (đã chốt)** |
| PA06 / PA07 | Tỉ số điện tử CMX/CDV – phương án dự phòng |
| PA11 / PA12 | Giới hạn mô-men chiều thuận/nghịch (bậc A 15 %) |
| PA13 / PA14 | Dạng xung (*with sign, negative logic*) / chiều quay |
| PB03 | Hằng số lọc lệnh vị trí (50 ms) |
| PC43 (MR-JE) / PC01 (MR-J3) | Mức báo lệch vị trí quá mức (AL.52). Ở MR-JE, PC01 là thời gian tăng tốc / JOG (ms) |
| PD01 | Tự bật các tín hiệu vào (SON, LSP, LSN …) |
| SON | Servo ON; EM2/EM1 dừng khẩn; LSP/LSN giới hạn hành trình; RD ready; ALM alarm |
| AL.50 / AL.51 | Quá tải |
| AL.52 | Lệch vị trí quá mức |
| AL.35 | Tần số xung lệnh quá cao (dòng MR-J) |
| Droop pulses | Độ trễ bám (xung) – đọc ở MR Configurator2 |
| Cumulative command pulses | Tổng xung lệnh driver nhận |

## 8. Bậc tốc độ (Safety.md mục 8)

| Bậc | override tối đa | Ghi chú |
|---|---|---|
| A | 0,1 | chạy thử lần đầu; giới hạn mềm ±14° |
| B (đợt chạy thật trước) | 0,25 | giới hạn mềm ±44° (QD75 ±45°) |
| C | 0,5 | |
| D | 1,0 | vận hành; chỉ lên khi bậc trước chạy sạch |

## 9. Thuật ngữ khác

| Thuật ngữ | Nghĩa |
|---|---|
| MC protocol 3E | Giao thức Ethernet của Mitsubishi; PC dùng `pymcprotocol` (Type3E, binary) |
| Heartbeat | PC tăng `D330` ≤ 0,5 s/lần; ~1 s đứng yên → `M103` |
| Chốt lỗi (latch) | Lỗi giữ nguyên tới khi RESET **và** nguyên nhân hết |
| Bench mode / chế độ bàn thử | Ép tay `M110/M111/M116` khi chưa gán chân thật |
| Variant `st` / `il` | Bộ chương trình PLC (ST dùng; Instruction List tham khảo) chạy trong PLC giả |
| FakeLink | PLC giả (`PLC_Simulation/fake_plc.py`) |
| GXW | File project GX Works2 |
| Structured project | Loại project GX Works2 (không có Instruction List) |
| CONFIRM | Lệnh xác nhận robot đang ở gốc (người vận hành) |
| `XAC NHAN` | Chuỗi người vận hành gõ để xác nhận gốc với `--confirm-home` |
