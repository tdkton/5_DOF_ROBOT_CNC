# Cấu trúc code PLC V2 (Q10UDEH + QD75D4) và cách triển khai

Bản này thay bản trước. Mục tiêu: **chạy PTP có nội suy và đường thẳng rõ ràng**, PLC lo an toàn và thực thi, PC lo lập kế hoạch.
Mọi thứ dưới đây được sinh từ một nguồn ([qd75_defs.py](../Shared/qd75_defs.py)) và đã chạy thử **trong PLC giả lập**
(chạy chính các file ladder đã sinh). Bộ ST mới biên dịch thử một phần trong GX Works2, chưa chạy trên thiết bị, xem mục 9.

## 1. Bức tranh tổng thể

```
 PC (Python)                                   PLC Q10UDEH                          QD75D4 (X/Y 0A0)
 ───────────                                   ───────────                          ────────────────
 planner.py   ptp / line / hole  ─┐
   septic, chống rung, kiểm tra   │
 qd75_trajectory.segment()        │  D1000..   bảng tạm (16 word / đoạn)
   chia đoạn 50 ms, chọn trục chuẩn├────────►  P_TRAJ / P10: chép 50 đoạn / chu kỳ ──► positioning data No.1..N
 plc_job.Link                     │  D320/321  lệnh + số thứ tự                       (nội suy 4 trục ABS4,
   LOAD → RUN → chờ → so xung cuối├────────►  P_CMD: kiểm tra, chấp nhận / từ chối      continuous path)
                                  │  D322..324 ack, kết quả, lý do   ◄──────────────
                                  │  D330      heartbeat             ────────────►  P_SAFE
                                  └◄─────────  D210..D227, D325: trạng thái, vị trí (Md.20)
```

Hai kiểu chuyển động, **cùng một đường truyền** (đoạn 50 ms theo xung):

| | PTP có nội suy | Đường thẳng |
|---|---|---|
| Quy hoạch (PC) | `Planner.ptp` / `ptp_q`: một hàm s(t) bậc 7 dùng chung cho cả 4 khớp, các khớp đến đích **cùng lúc** (kiểm tra `sync`) | `Planner.line`: bậc 7 trên đường thẳng Descartes, IK từng mẫu 10 ms; đoạn ăn dao dùng S-curve |
| Kiểm tra trước khi gửi | chống rung T ≥ N/f_min, tốc độ mũi dao, giới hạn mềm, z_min | như PTP, thêm **độ lệch so với đường thẳng lý tưởng** (`straight_tol_mm`, mặc định 0,5 mm) |
| Kiểm tra trên xung QD75 | 8 mục của `qd75_verify` | 8 mục + mục "Đường thẳng (từ xung QD75)": mũi dao dựng lại từ xung lệch đường lý tưởng bao nhiêu mm |
| QD75 làm gì | nội suy tuyến tính giữa các điểm 50 ms trong không gian khớp | như PTP (nên đường thẳng thật chỉ thẳng ở mức các điểm 50 ms; đo được 0,01 mm ở ví dụ hạ dao) |

**Tốc độ trục chuẩn (thay đổi quan trọng).** QD75D4 bắt buộc Pr.20 = 1 (tốc độ trục chuẩn) cho nội suy 4 trục; đặt tốc độ tổng hợp sẽ
báo lỗi 523 (tra từ trang mirror manual QD75, chưa đọc PDF gốc). Vì vậy:
- Tốc độ trong bảng tạm là |Δxung trục chuẩn| / Δt; QD75 tự suy ra 3 trục còn lại theo tỉ lệ quãng đường.
- **Trục chuẩn do PC chọn mỗi chuyển động** (khớp đi nhiều nhất, và mọi đoạn phải dịch ≥ 3 xung, nếu không thì gộp đoạn). Ladder start đúng trục đó
  (PC ghi `D327`), và chỉ trục chuẩn nhận identifier + tốc độ.
- Trục đối tác có thể chạy nhanh hơn tốc độ đặt, nên PC kiểm Pr.8 **từng trục**. Pr.8 Axis 1 không cần 35 000 nữa.

## 2. Các file ladder (mỗi khối một chương trình, thứ tự quét cố định)

Sinh bằng `python gen_plc.py` → thư mục [ladder/](ladder/): file dán được (chỉ lệnh) và [ladder/chu_thich/](ladder/chu_thich/) (cùng nội dung, có chú thích).

| # | File | Việc | Số lệnh |
|---|---|---|---|
| 1 | `01_P_IN` | Chép Md.20/22/23/24 từng trục sang D, mirror D210..D227 cho PC, cờ BUSY/lỗi tổng hợp, đầu vào an toàn thật → bit alias | 40 |
| 2 | `02_P_SAFE` | Heartbeat, **M100** an toàn phần cứng, **M102** cho phép tay, **M101** cho phép tự động, kiểm tra vị trí D340.. | 52 |
| 3 | `03_P_CMD` | Giao thức lệnh D320..D324: giải mã, kiểm tra theo thứ tự ưu tiên, chấp nhận / từ chối kèm lý do, ack | 130 |
| 4 | `04_P_TRAJ` | LOAD (chép theo miếng, subroutine `P10`), RUN, xong, lỗi, STOP, RESET, quá thời gian | 113 |
| 5 | `05_P_MANUAL` | Chạy tay từng trục: ABS (data No.600), dừng, reset, JOG | 164 |
| 6 | `06_P_FAULT` | Chốt lỗi, xóa bằng RESET, trạng thái hệ thống D325 | 70 |
| 7 | `07_P_OUT` | **Mọi Y start / stop của QD75 ở đây** (mỗi Y chỉ một nơi ghi) | 44 |
| 8 | `08_P_SPINDLE` | **Chỉ bản ST** (không có bản List). Spindle servo MR-J3-10B qua QD75MH4 `U02` (1 trục riêng, không phải khớp): quay JOG, dừng, căn góc, xoay N vòng, **Servo ON** (Y021 + Cd.100), khóa liên động cụm gá. **Sở hữu mọi Y của `U02`** và D500..D534 / M450..M467. Chưa biên dịch GX Works2. Xem [docs/22](../docs/22_SPINDLE_SERVO_MRJ3_QD75MH.md) | 46 khối |

Thứ tự quét: IN → SAFE → CMD → TRAJ → MANUAL → FAULT → OUT (→ SPINDLE, chỉ bản ST; thứ tự này là đề xuất, chưa kiểm GX Works2). `P10` nằm sau `FEND` trong `04_P_TRAJ`.
`gen_plc.py` có bước lint: mỗi Y, M, D chỉ được ghi từ một khối (trừ bit yêu cầu start `M26/M46/M56/M66` và Cd.3 / Cd.5, có chủ đích). Hiện **đạt**.

Chưa làm (cần bảng gán chân X/Y thật và thông tin cơ khí): servo-on, đèn tháp, homing OPR. (Spindle MR-J3-10B qua QD75MH4: `08_P_SPINDLE.st` đã sinh và chạy trên PLC giả, xem ../docs/22_SPINDLE_SERVO_MRJ3_QD75MH.md.) Bảng gán chân cần điền: [../docs/06_BANG_GAN_CHAN_XY.md](../docs/06_BANG_GAN_CHAN_XY.md).

### 2a. Hai bản: List (chỉ tham khảo) và ST (dùng)

`python gen_plc.py` sinh **hai bộ cùng logic**, cả hai đều chạy 29/29 kiểm tra trong PLC giả lập (`python il_test.py`):

| Bộ | Thư mục | Dự án GX Works2 cần | Cách dán |
|---|---|---|---|
| `st` | [st/](st/) (8 file `.st`, kể cả `08_P_SPINDLE`) | **Structured project** (dự án của bạn) | Tạo POU **Program**, Language = **ST**, dán nguyên file |
| `il` | [ladder/](ladder/) (7 file `.txt`) | Simple project | Instruction List (View → Instruction List). **Không dán được** vào Structured project |

Dự án của bạn là Structured và không có chế độ List, nên **dùng bộ `st/`**. Thứ tự quét (số trong tên file): IN → SAFE → CMD → TRAJ → MANUAL → FAULT → OUT.

Quy ước ST trong generator (đã kiểm bằng giả lập `PLC_Simulation/st_sim.py`, nên đừng đổi tay):
- Bit kiểu cuộn `OUT` (M200..M205, M209, M108, M100..M102, M216/217, Y...) được gán **không điều kiện** (`M201 := M200 AND (D320 = 1);`). Gán trong `IF` không có `ELSE` sẽ **giữ giá trị**, tức là thành `SET`.
- Thứ tự `ELSIF` = thứ tự ưu tiên lý do từ chối; các test kiểm đúng mã (ví dụ 9 trước 11).
- **Không dùng timer.** Dùng xung 0,1 s `SM410`: `M219` bật đúng 1 chu kỳ quét mỗi 0,1 s (tạo trong `01_P_IN`), các bộ đếm D337 (heartbeat, 10 xung ≈ 1 s), D338 (quá thời gian chạy, D328 xung), D339 (chờ reset, 5 xung) đếm xung này. Sai số tối đa 1 xung (0,1 s) ở mỗi bộ đếm, cho phép sớm hơn tới 0,1 s.
- Cạnh lên / xuống dùng bit nhớ chu kỳ trước: `M218` (BUSY), `M220` (SM410), `M300..M311` (nút chạy tay), không dùng `F_TRIG` / `LDP`.
- **Số 32 bit không dùng lệnh `DMOV`/`D+`.** Chép = hai phép gán (word thấp rồi word cao). So sánh vị trí 32 bit (`02_P_SAFE`) làm bằng phép 16 bit: hiệu word thấp (tràn quanh 65536), bit "mượn" `M221`, hiệu word cao; kiểm thử 6000 cặp ngẫu nhiên (số âm, qua ranh giới word, sát dung sai) đều đúng. Dung sai D348 chỉ dùng word thấp (≤ 32767 xung).
- Dùng địa chỉ thiết bị trực tiếp (`D320`, `M100`, `U0A\G1500`), **không khai báo nhãn** (label). Chỉ số `Z` dùng trong `04_P_TRAJ` để chép quỹ đạo (`Z0` = 16 × đoạn đã chép, `Z1` = 10 × đoạn, `Z2` = `Z1` + 6000 × (trục chuẩn − 1)).
- Mất ack-lệnh cũ: `SM402` (chu kỳ quét đầu sau RUN) ép `D322 := D321` ở `03_P_CMD`, nên lệnh còn lại trong `D321` không tự chạy lại. Ack `D322 := D321` là dòng **cuối cùng** của khối.
- **`M101` (cho phép tự động) có tính ở `02_P_SAFE` nhưng hiện không khối nào dùng**: RUN chỉ kiểm `M100`, `M139`, `M103`. Đừng dựa vào M101 khi thêm logic.
- Thiết bị bộ đếm xung 0,1 s: `D337` (heartbeat), `D338` (quá thời gian chạy), `D339` (chờ reset). Biến tạm: `D370/D371` (so vị trí), `M221` (bit "mượn"), `M218` (BUSY chu kỳ trước), `M220` (`SM410` chu kỳ trước), `M300..M311` (nút chạy tay chu kỳ trước).
- Mô tả từng khối bằng lưu đồ: [../docs/02_LUU_DO_PLC_ST.md](../docs/02_LUU_DO_PLC_ST.md).

## 3. Bản đồ thiết bị

| Vùng | Dùng cho |
|---|---|
| M20–M26, M40–M46, M50–M56, M60–M66 | Trục 1..4: +0 chạy ABS, +1 chốt dừng tay, +2 dừng, +3 reset, +4 JOG+, +5 JOG−, **+6 yêu cầu start** |
| M100 / M101 / M102 | An toàn phần cứng / cho phép tự động (**chưa khối nào dùng**) / cho phép tay |
| M103, M106 | Mất heartbeat, D330 vừa đổi |
| M104 | **Đã xác nhận gốc** (mất khi M100 mất) |
| M118 | Đang chờ lỗi trục hết sau RESET (Cd.5 ghi lại mỗi chu kỳ, tối đa 5 xung 0,1 s ≈ 0,5 s, đếm bằng `D339`) |
| M107, M108 | Chốt dừng quỹ đạo, yêu cầu dừng 1 chu kỳ; M109 = quá thời gian |
| M110–M115 | Alias đầu vào: E-stop OK, cửa đóng, alarm driver trục 1..4 |
| M116 | Đã gán đủ đầu vào an toàn |
| M120–M128, M139 | Lỗi chốt (E-stop, cửa, alarm 1..4, lỗi trục QD75, quá thời gian), M139 = có lỗi |
| M200–M209 | Lệnh: M200 có lệnh mới, M201..M205 LOAD/RUN/STOP/RESET/CONFIRM, M209 được chấp nhận |
| M210, M216, M217, M230, M241–M244 | Đang nạp, có trục BUSY, có trục lỗi, đúng vị trí, đúng vị trí từng trục |
| D337, D338, D339 | Bộ đếm xung 0,1 s (`M219`): mất heartbeat (≥ 10 → M103), quá thời gian chạy (≥ D328 → M109), chờ reset (≥ 5). Bản ST **không dùng timer T** |
| D100–D139, D200–D264 | Lệnh và trạng thái từng trục (giữ nguyên) |
| D210–D227 | Trạng thái quỹ đạo, đoạn, mã lỗi trục, vị trí 4 trục (PC đọc một lệnh) |
| D300 | Số đoạn N (1..590) |
| D320 / D321 | Mã lệnh / số thứ tự (PC ghi **cùng một lệnh MC**, 2 word liền) |
| D322 / D323 / D324 | Ack / kết quả (1 xong, 9 từ chối) / lý do |
| D325 | Trạng thái hệ thống: 0 không an toàn, 1 an toàn chưa gốc, 3 sẵn sàng, 4 đang chạy, 9 lỗi |
| D327, D328 | Trục chuẩn (1..4), thời gian chạy tối đa (0,1 s; 0 = không kiểm) |
| D330, D331 | Heartbeat (PC tăng), bản sao nội bộ |
| D332–D335, D350–D365 | Nội bộ: số đoạn đã chép, số đoạn mỗi chu kỳ, kết quả nhân, biên dung sai |
| D340–D347, D348–D349 | Vị trí mong đợi 4 trục (32 bit, theo trục QD75), dung sai (32 bit) |
| D1000–D10439 | Bảng tạm 590 đoạn × 16 word |

Mã lệnh: 1 LOAD, 2 RUN, 3 STOP, 4 RESET, 5 CONFIRM (xác nhận gốc).
Lý do từ chối (D324): 1 mất an toàn phần cứng, 2 có lỗi chốt, 3 mất heartbeat, 4 quỹ đạo đang chạy, 5 QD75 BUSY, 6 số đoạn sai, 7 trục chuẩn sai,
8 chưa nạp, 9 chưa xác nhận gốc, 10 có lỗi trục, 11 vị trí lệch mong đợi, 12 đang nạp, 13 mã lệnh lạ.

## 4. Giao thức một chuyển động

```
PC                                         PLC
ghi D1000.. (bảng tạm), D300, D327, D328, D340..D349
ghi [D320 = 1 (LOAD), D321 = n+1]  ─────►  M200 = 1; kiểm tra (an toàn, N, trục chuẩn, không BUSY…)
                                           chấp nhận → D323 = 1, D322 = n+1 (ack ghi CUỐI CÙNG)
                                           D210 = 0; mỗi chu kỳ P10 chép 50 đoạn; xong D210 = 1
đọc D210 == 1 ◄──────────────────────────
ghi [D320 = 2 (RUN), D321 = n+2]   ─────►  kiểm tra: M100, không lỗi, có heartbeat, D210 = 1,
                                           M104 (đã gốc), M230 (đúng vị trí đầu), không BUSY
                                           chấp nhận → Cd.3 = 1 trên trục chuẩn, yêu cầu start, D210 = 2
                                           QD75 chạy; BUSY tắt, không lỗi → D210 = 3
đọc D210 == 3, so xung cuối với kế hoạch ◄─
```

- PLC chỉ làm khi `D321 ≠ D322`. Lần quét đầu sau RUN, ack bị ép bằng D321, nên **lệnh cũ còn trong D321 không tự chạy lại**.
- Mất `M100` hoặc có lỗi chốt **khi đang chạy** → dừng 4 trục (Y stop), D210 = 9. Mất **heartbeat** khi đang chạy → chạy hết quỹ đạo hiện tại rồi mới không nhận lệnh mới
  (mỗi chuyển động là một quỹ đạo ngắn, không dừng giữa chừng).
- Không có BUSY sau start (ví dụ QD75 bỏ qua lệnh) → `D328` hết giờ → chốt lỗi `M128`, dừng.
- `RESET` (bị từ chối nếu đang chạy, lý do 4, hãy STOP trước) vào trạng thái chờ M118: ghi Cd.5 = 1 **mỗi chu kỳ** cho đến khi X lỗi trục tắt (tối đa 0,5 s), rồi xóa chốt lỗi và D210 = 0.
  Xác nhận gốc mất nếu có lúc M100 = 0 (cần CONFIRM lại).

## 5. Dùng PC

```
cd PC_Code/plc_link
python plc_job.py --hole 150,350 --hole=-200,340 --override 0.2        # PLC GIẢ LẬP (mặc định)
python plc_job.py --hole 150,350 --override 0.1 --real                 # PLC thật, ladder V2 đã nạp, robot ở gốc
```
`plc_job.Link.run_move()` làm đủ chuỗi: chia đoạn, kiểm tra (không gửi nếu có cảnh báo), nạp, RUN, chờ, so xung cuối (lệch > 2 xung là lỗi), chuyển động kế.
`run_moves()` chạy cả chu kỳ khoan từ `Planner.hole()`.

**Xác nhận gốc là việc của người vận hành.** Chưa có homing OPR thì Md.20 = 0 sau khi cấp điện ở bất kỳ đâu, nên PLC sẽ "đồng ý" robot ở gốc dù không phải. Vì thế `plc_job` với `--real` **không tự CONFIRM**: hoặc PLC đã SẴN SÀNG (D325 = 3) từ trước, hoặc bạn thêm `--confirm-home` và gõ `XAC NHAN` khi robot thật sự đang ở gốc. PLC giả lập tự xác nhận vì robot giả được đặt sẵn ở gốc.

Kiểm chứng ngoại tuyến (đều chạy được không cần PLC):

| Lệnh | Kiểm gì |
|---|---|
| `python -m robot.planner --hole 150,350 --override 0.3` (trong `PC_Code`) | kế hoạch, đồng bộ PTP, độ thẳng, QD75 giả lập |
| `python -m robot.qd75_verify --demo line --override 0.1` | 8 mục kiểm tra xung |
| `python Mitsubishi_Code/gen_plc.py` | sinh ladder + lint một nơi ghi |
| `python PLC_Simulation/il_test.py` | **29 kiểm tra logic ladder** (nạp đúng bộ nhớ đệm, từ chối có lý do, E-stop giữa chừng, lỗi trục + một RESET, STOP, quá thời gian, heartbeat, lệnh cũ, tay/JOG) |
| `python PC_Code/plc_link/plc_job.py ...` (không `--real`) | cả chu kỳ khoan 2 lỗ: 17 lần nạp / chạy qua chính ladder, xung cuối đúng từng xung |

## 6. Triển khai trong GX Works2 (làm từng bước, chụp ảnh gửi tôi)

Dự án của bạn là **Structured** (không có chế độ Instruction List), nên dùng bộ `st/` (mục 2a). Bộ `ladder/` chỉ để tham khảo. Dán hết một lần thì rất khó tìm lỗi, nên **đừng dán hết một lần**.

**Bước 0 (chuẩn bị).** Làm trên bản sao của `.gxw`. **Giữ QD75MH4 ở 020** (module thật, điều khiển spindle: docs/22). Kiểm tra QD75D4 đang ở `0A0`.
Đặt **Pr.20 = 1** cho cả 4 trục (và các tham số bậc A trong [QD75D4_Cau_Hinh.md](QD75D4_Cau_Hinh.md) mục 2). Nếu chương trình cũ trục 1 còn, **tắt hoặc xóa** nó:
nó ghi cùng Y start / stop và M20.. với khối mới.

**Bước 1 (Structured project, bộ nhỏ nhất, chụp ảnh).** Mỗi file `st/*.st` một POU: Data Type = **Program** (không phải Function Block), Language = **ST**, tên `P_IN`, `P_SAFE`, `P_CMD`, `P_TRAJ`, `P_MANUAL`, `P_FAULT`, `P_OUT`. Dán nguyên file (có chú thích `(* ... *)`). Dùng địa chỉ trực tiếp nên **không cần Global Label / Local Label**.
Chưa dán đủ 7 file thì chỉ dán `P_IN` và `P_SAFE` trước, Rebuild All, chụp kết quả.
**POU thứ 8 `P_SPINDL`** (từ `st/08_P_SPINDLE.st`; **Tên POU trong GX Works2 tối đa 8 ký tự**: `P_SPINDLE` (9 ký tự) không đặt được (người dùng gặp 2026-12-17), phải đặt **`P_SPINDL`**; con số 8 là suy từ lỗi này (các POU khác đều ≤ 8 ký tự). File `st/08_P_SPINDLE.st` **giữ nguyên tên**, nội dung không tham chiếu tên POU nên **không sinh lại**.): thêm **sau khi 7 POU robot đã biên dịch được**; Program Setting thêm `P_SPINDL` ở vị trí 8, Exec Type = Scan. Kế hoạch từng bước và kiểm Servo ON: [docs/28](../docs/28_KE_HOACH_TRIEN_KHAI_SPINDLE_VA_RA_SOAT_CODE_CU.md).

**Khai báo Program Setting.** Navigation → Parameter → **PLC Parameter** → thẻ **Program**. Chọn từng POU ở cột trái, bấm **Insert** sang cột Program Setting theo đúng thứ tự dưới đây, **Exec Type = Scan** cho cả 7:

| Thứ tự | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|
| Program | P_IN | P_SAFE | P_CMD | P_TRAJ | P_MANUAL | P_FAULT | P_OUT | (8) P_SPINDL |

**Xóa MAIN cũ** khỏi danh sách (nó ghi cùng Y start / stop và M20..). Sau đó Build → Rebuild All, rồi Online → Write to PLC, tick cả **Parameter** và **Program** (danh sách chạy nằm trong parameter), chuyển PLC về RUN hoặc reset CPU. Nếu một POU không chọn được, kiểm tra Data Type của nó là **Program**.

**Bước 2 (thử khi chưa nối robot / motor tháo khớp).**
1. Ghi vào PLC, chuyển RUN. Vào Device Test, ép **M110, M111, M116 = ON** (E-stop OK, cửa đóng, đã gán đủ đầu vào). Đây là chế độ bàn thử: **chỉ làm khi không có người / cơ khí trên đường chạy.**
   Muốn gán thật: sửa `IO_MAP` trong `Shared/qd75_defs.py` (ví dụ `estop_ok="X001"`), sinh lại, và M116 sẽ tự bật khi đủ cả 6 đầu vào.
2. **Hiệu chỉnh identifier:** Buffer Memory Monitor, module 0A0, địa chỉ `2000` (cũng `8000`, `14000`, `20000` cho trục 2..4), sau khi nạp một quỹ đạo.
   Mong đợi `0100H` cho ABS 1 trục (data No.600 ở `G2000+5990`…), và `1A53H` / `1A50H` cho ABS4 đoạn giữa / cuối. Sai mã thì sửa `CTRL_ABS4` trong `Shared/qd75_defs.py` rồi sinh lại.
3. Từ PC: chạy bằng `ptp_list.py` (**không** dùng `plc_job.py --demo ptp --real`: demo đi J1 tới 60°, vượt giới hạn mềm bậc B ±44° và Pr.12/13 ±45°; `plc_job.py` không kiểm giới hạn mềm khớp và không áp `override_max`). Ví dụ: `cd PC_Code\plc_link` rồi `..\.venv\Scripts\python.exe ptp_list.py --joints "20,0,0,0" --override 0.1 --real --confirm-home`. Các lệnh đã chạy đạt ở bậc B: [LENH_CHAY_THAT.md](../PC_Code/plc_link/LENH_CHAY_THAT.md).
4. **Ảnh cần chụp:** (a) kết quả biên dịch, (b) Buffer Memory Monitor `U0A\G2000..2020`, (c) Device Monitor D210..D227 và D320..D325 trong lúc chạy, (d) cửa sổ lỗi nếu QD75 báo lỗi (Md.23, `D212..D215`).

**Trước khi chạy thật:** xung đếm đúng (Md.20 so với *Cumulative command pulses* của driver; +10 000 xung = đúng 1 vòng motor), rồi mới nối cơ khí (xem [QD75D4_Cau_Hinh.md](QD75D4_Cau_Hinh.md) mục 7). Công cụ `tools/qd75_live_compare.py` được nhắc ở bản cũ hiện **nằm ở `_trash/`** (không có trong `PC_Code/tools/`); khi cần so Md.20 theo thời gian, đọc `D220..D227` bằng Device Monitor hoặc `Link.status()` rồi đối chiếu `python -m robot.qd75_verify`.

## 7. Việc cần làm

Tình trạng: ✅ xong và kiểm chứng ngoại tuyến · 🟡 viết xong, chưa thử trên thiết bị · ⬜ chưa làm.

| # | Việc | Ai | Tình trạng |
|---|---|---|---|
| A1 | Giữ QD75MH4 (020, spindle), ghi tham số PLC cho cả hai module | Bạn | ⬜ |
| A2 | Bảng gán chân X/Y thật (E-stop, cửa, alarm, servo-on, spindle), điền `IO_MAP` | Bạn + tôi | ⬜ |
| A3 | Pr.20 = 1, Pr.3 = 10 000, tham số bậc A, tham số driver | Bạn | ⬜ |
| A4 | Hiệu chỉnh mã identifier bằng Buffer Memory Monitor | Bạn | ⬜ |
| A5 | Chuỗi E-stop cứng cắt EMG 4 driver + nguồn spindle, công tắc hành trình cứng | Bạn | ⬜ |
| A6 | Nạp + thử `08_P_SPINDLE` theo docs/22 mục 10; xác nhận driver J4 là 10A hay MR-J3-10B có phải chính servo spindle | Bạn | ⬜ |
| B1 | 7 chương trình ladder V2 (+ `08_P_SPINDLE` bản ST) | Tôi | 🟡 (logic đạt 29/29 `il_test` và 51/51 `sp_test` trong giả lập, chưa biên dịch GX Works2) |
| B2 | Homing OPR (cần phương pháp home, DOG, tham số OPR) | Bạn + tôi | ⬜ (tạm dùng CONFIRM: robot đặt tay ở gốc) |
| B3 | Servo-on **robot J1..J4**, đèn tháp (`P_OUT` mở rộng) | Tôi | ⬜ (sau A2, A6). Spindle: `08_P_SPINDLE` (gồm **Servo ON spindle** = Y021 + Cd.100, giả lập đạt, chưa nạp) không còn nằm trong B3 |
| C1 | Planner bậc 7, chống rung, kiểm tra đường, đồng bộ PTP, độ thẳng | Tôi | ✅ |
| C2 | Chia đoạn theo trục chuẩn (Pr.20 = 1), QD75 giả lập, 8+1 kiểm tra | Tôi | ✅ |
| C3 | `plc_job.py`: giao thức, chu kỳ khoan, PLC giả lập | Tôi | ✅ giả lập, 🟡 PLC thật |
| C4 | GUI: mô phỏng theo xung (đã có), nút chạy qua PLC | Tôi | ⬜ (sau khi PLC thật chạy) |
| C5 | Bảng thông số cắt, nạp job (danh sách lỗ), vision, HMI | | ⬜ |

## 8. Đừng sửa tay file ladder
`Shared/qd75_defs.py` (một nguồn) → `gen_plc.py` → `ladder/` và `st/`. Sửa tay file ladder hay ST sẽ mất khi sinh lại. Muốn đổi, sửa generator hoặc báo tôi.

## 9. Điều chưa chắc (đã nhớ kỹ, không giấu)
- **Mã identifier (`0100H`, `1A53H`) và số hiệu Pr.xx / Cd.xx / Md.44** là theo trí nhớ manual, chưa kiểm chứng (mục 6, bước 3).
- **Pr.20 = 1 / lỗi 523** lấy từ trang mirror của manual QD75, chưa đọc PDF gốc. Hành vi QD75 khi trục chuẩn dịch rất ít trong một đoạn chưa rõ: code tránh bằng cách gộp đoạn để mỗi đoạn dịch ≥ 3 xung.
- QD75 giả lập là hình thang tuyến tính, không phải S-curve và chu kỳ 0,88 ms của QD75 thật: thời gian và tốc độ tức thời là gần đúng; logic (thứ tự, trạng thái, từ chối, dừng) mới là cái được kiểm.
- Lỗi "mất heartbeat" khi đang chạy cho chạy hết quỹ đạo hiện tại là chủ ý; nếu muốn dừng ngay thì đổi, nhưng dừng giữa chừng trong lỗ khoan có thể gây gãy dao.
- Alias an toàn chưa gán: khi `IO_MAP` thiếu, ladder **không bật** `M116`, nên máy không chạy (an toàn mặc định). Bạn tự ép M110/M111/M116 chỉ để thử bàn.
- **Khởi động nội suy từ trục bất kỳ:** thiết kế mới giả định start bằng Axis k (k = D327) thì Axis k thành trục chuẩn của nội suy 4 trục. Cả code PC lẫn QD75 giả lập đều cùng giả định này, nên **chưa được thử độc lập**. Dấu hiệu sai: lỗi trục QD75 khi RUN chỉ xảy ra lúc D327 ≠ 1. Cách lùi sẵn có: `segment(..., ref=drive.ref_joint)` ép trục chuẩn = Axis 1.
- **ST (bản `st/`) mới biên dịch thử một phần.** Đã gặp và sửa: `BMOV(...)` kèm chỉ số Z bị GX Works2 báo không hợp lệ (nay dùng phép gán từng word); tiếp điểm timer phải là `TS12` (nay bỏ hẳn timer). Chưa chắc, theo thứ tự: (1) gán trực tiếp bộ nhớ đệm có chỉ số Z (`U0A\G2006Z1 := D1006Z0;`); (2) kiểu của thiết bị trực tiếp (word có dấu hay không dấu; phần so sánh vị trí giả định 16 bit có dấu, tràn quanh); (3) `FOR D336 := 1 TO D333 DO` dùng thanh ghi D làm biến đếm; (4) hằng hex `16#0100`; (5) `SM410` có đúng là xung 0,1 s trên CPU của bạn. Giả lập `PLC_Simulation/st_sim.py` chỉ kiểm LOGIC, không kiểm cú pháp.
