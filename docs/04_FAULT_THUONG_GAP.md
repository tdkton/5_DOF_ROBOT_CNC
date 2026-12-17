# 04 – Fault thường gặp khi chạy thật và cách xử lý

Cách dùng: tìm theo **triệu chứng** hoặc **mã** (D324, D210, D325, AL.xx), rồi làm theo cột "Kiểm" và "Fix".
Nguồn: code ST/Python hiện tại, [Safety.md](Safety.md), [Hardware/driver_para_set.md](../Hardware/driver_para_set.md), [Hardware/Truyen_Dong_QD75_Driver_HopSo.md](../Hardware/Truyen_Dong_QD75_Driver_HopSo.md), [Mitsubishi_Code/QD75D4_Cau_Hinh.md](../Mitsubishi_Code/QD75D4_Cau_Hinh.md), hướng dẫn giao tiếp trong `PC_Code/plc_link/`.

**Mức tin cậy.** Mục có ghi *(code)* suy ra trực tiếp từ code hiện tại. Mục ghi *(tài liệu)* lấy từ tài liệu dự án nhưng **chưa kiểm trên máy thật** (mã identifier, một số số hiệu Pr.xx / PA/PC của driver). Chưa có bản ghi sự cố thực tế trong dự án; bảng này là danh sách **dự đoán có căn cứ**, hãy bổ sung khi gặp lỗi mới.

> **Quy tắc đầu tiên khi có sự cố thật:** nhấn E-stop cứng. PLC STOP và `Ctrl+C` trong `ptp_list` chỉ là lớp mềm. Không chạy lại ngay; ghi lại D210, D212..D215, D324, D325 và mã AL trên driver trước khi RESET (RESET xoá dấu vết).

---

## 0. Bảng tra nhanh

| Bạn thấy | Mở mục |
|---|---|
| `Rejected: PLC tu choi lenh X: ly do N` | 3 |
| `TimeoutError: PLC khong ack lenh ...` | 2.1 |
| Không kết nối được PLC | 1 |
| `D325 = 0` mãi không lên 3 | 2.2 – 2.4 |
| `JobError: PLC chua SAN SANG (D325 = ...)` | 2.4 |
| `D210 = 9` (LỖI) | 4 |
| Driver báo AL.xx, motor không chạy / chạy yếu | 5 |
| `Khong gui vi: ...` (PC từ chối gửi) | 6 |
| `Xung cuoi lech ke hoach` | 7.3 |
| Compile lỗi trong GX Works2 | 8 |
| Mô phỏng GUI không mở / chậm | 9 |

---

## 1. Kết nối PC ↔ PLC (MC protocol)

| # | Triệu chứng | Kiểm | Nguyên nhân | Fix |
|---|---|---|---|---|
| 1.1 | `ping 192.168.250.52` không thông | IP card mạng PC | PC không ở mạng `192.168.250.x/24`; cáp / adapter | Đặt IP tĩnh PC, ví dụ `192.168.250.10`, mask `255.255.255.0`; kiểm cáp |
| 1.2 | `DISCONNECTED (timed out)` / từ chối kết nối | GX Works2 → Built-in Ethernet → Open Setting | Chưa ghi tham số Ethernet; chưa reset CPU; cổng sai; tường lửa | Ghi **Parameter** xuống PLC rồi reset CPU; mở cổng; kiểm tường lửa |
| 1.3 | Nhầm cổng 5010 / 1392 | GX Works2 hiện cổng dạng **hex** | `1392` hex = 5010 thập phân. Nếu GX hiện `5010` thì phải dùng `20496` | Sửa `PLC_PORT` trong `plc_comm.py` (và `Shared/qd75_defs.py`) cho khớp |
| 1.4 | Kết nối được nhưng mọi lệnh đọc đều lỗi | Data code trong GX Works2 | PLC đặt ASCII, PC dùng binary | Chọn **Binary Code**; Python dùng `commtype="binary"` (đã đúng trong `plc_comm.py`) |
| 1.5 | Đọc được, **ghi** bị lỗi | Open Setting | Chưa bật **Enable online change (FTP, MC Protocol)** | Tick ô này, ghi lại Parameter |
| 1.6 | Chạy một lần được, lần sau không kết nối lại | Còn tiến trình Python cũ / GX monitor | **PLC chỉ cho 1 kết nối MC cho mỗi dòng Open Setting** | Tắt tiến trình cũ, chờ vài giây; hoặc thêm một dòng Open Setting nữa |
| 1.7 | Xung đột khi vừa chạy `ptp_list --real` vừa mở `plc_cli`, GX monitor hoặc GUI "PLC thật" | | Cùng giới hạn 1 kết nối | Đóng các chương trình đó; muốn xem GUI chạy theo robot thì dùng **Nhận từ ptp_list** (UDP) |
| 1.8 | Giá trị đọc lớn / sai | `VALUE_TYPE` trong `plc_comm.py` | `dint` ≠ `real`, hoặc PLC chỉ lưu 16 bit | Đặt `VALUE_TYPE` đúng kiểu ladder |
| 1.9 | `ModuleNotFoundError: pymcprotocol` | | Chưa cài | `PC_Code\.venv\Scripts\python.exe -m pip install pymcprotocol` |
| 1.10 | `ModuleNotFoundError: msvcrt` khi chạy `plc_cli.py` | | Chạy trên Linux/WSL | Dùng Python Windows |

---

## 2. PLC không lên "sẵn sàng" (D325 ≠ 3) hoặc lệnh không được ack

`D325`: 0 không an toàn · 1 an toàn chưa xác nhận gốc · 3 sẵn sàng · 4 đang chạy · 9 lỗi chốt.

### 2.1 Không có ack (`TimeoutError: PLC khong ack lenh ...`) *(code)*
D322 không bằng số thứ tự PC gửi trong 2 s. Nguyên nhân thường gặp, theo thứ tự nên kiểm:

| Kiểm | Nguyên nhân | Fix |
|---|---|---|
| PLC ở **RUN**? | PLC đang STOP | Chuyển RUN |
| Program Setting có đủ 7 POU, đúng thứ tự, Exec Type = Scan? | Chưa khai báo `P_CMD`..; Parameter chưa ghi (danh sách chạy nằm trong Parameter) | Ghi cả **Parameter + Program**, reset CPU |
| `MAIN` cũ / chương trình trục 1 cũ còn trong danh sách? | Nó ghi chung Y start/stop và M20.. với khối mới | Xoá khỏi Program Setting |
| Monitor D320..D324 | PC ghi nhưng ladder không phản hồi | Kiểm `SM402` / chu kỳ quét; có bị WDT không |
| PC có ghi `[D320, D321]` cùng một lệnh? | Hai lệnh riêng làm PLC thấy D321 đổi trước D320 | Giữ nguyên `Link.command()` |

### 2.2 `D325 = 0` (không an toàn, `M100 = 0`) *(code)*
`M100 = M116 ∧ M110 ∧ M111 ∧ ¬M112..M115 ∧ X0A0`. Kiểm từng thành phần trong Device Monitor:

| Bit sai | Nghĩa | Fix |
|---|---|---|
| `M116 = 0` | Chưa gán đủ đầu vào an toàn (**hiện luôn như vậy**, vì `IO_MAP` rỗng) | Thử bàn: Device Test ép **M110, M111, M116 = ON** (chỉ khi không có người và cơ khí trên đường chạy). Gán thật: điền `IO_MAP` trong `Shared/qd75_defs.py`, chạy lại `gen_plc.py` |
| `M110 = 0` | E-stop OK = 0 | Nhả E-stop, kiểm chuỗi E-stop |
| `M111 = 0` | Cửa mở | Đóng cửa |
| `M112..M115 = 1` | Alarm driver trục 1..4 | Xem driver (mục 5), xử lý rồi RESET |
| `X0A0 = 0` | QD75 chưa READY | Mục 2.3 |

### 2.3 `X0A0` (QD75 READY) không lên *(code + tài liệu)*
- `Y0A0` (PLC READY) luôn bật bằng `Y0A0 := SM400` trong `P_OUT`; thiếu `P_OUT` thì QD75 không READY.
- QD75D4 phải ở đúng I/O **0A0**. **QD75MH4 (ở 020) là module THẬT** (điều khiển spindle MR-J3-10B, từ 2026-12-17): giữ trong I/O assignment, đừng xoá. CPU báo lỗi cấu hình I/O nếu 020 không khớp khung thật.
- Lỗi cấu hình module: xem LED ERR của QD75, mở System Monitor.
- Nếu QD75 từ chối start vì thiếu tín hiệu *drive unit READY*: nối tín hiệu RD/READY từ driver về QD75 (xem `driver_para_set.md` mục 5).

### 2.4 `D325 = 1`, `Rejected ... 9`, hoặc `JobError: PLC chua SAN SANG (D325 = ...)` *(code)*
Chưa **xác nhận gốc** (`M104 = 0`). Hệ thống chưa có homing (OPR): sau cấp điện `Md.20 = 0` ở **bất kỳ vị trí nào**, nên PLC không thể tự biết robot đang ở gốc.
- Đưa robot về **gốc thật** (4 khớp ở 0, mũi dao ở trên phôi), rồi chạy lại với `--confirm-home` và gõ đúng `XAC NHAN`.
- **Đừng xác nhận khi robot không ở gốc**: mọi vị trí sau đó lệch, có thể va chạm hoặc vượt giới hạn mềm.
- `M104` bị xoá mỗi khi `M100` mất (E-stop, mở cửa, ...), nên sau mỗi sự cố an toàn phải CONFIRM lại.

---

## 3. Lệnh bị từ chối: mã `D324` (lý do) *(code, `Shared/qd75_defs.py` `WHY`)*

`Rejected: ... ly do N` — N là `D324`. Bảng theo thứ tự ưu tiên trong `P_CMD`.

| D324 | Ý nghĩa | Áp dụng cho | Kiểm | Fix |
|---|---|---|---|---|
| 1 | Mất an toàn phần cứng (`M100 = 0`) | LOAD, RUN, CONFIRM | Mục 2.2 | Khôi phục an toàn rồi gửi lại |
| 2 | Đang có lỗi chốt (`M139`) | LOAD, RUN | `M120..M128` | Loại bỏ nguyên nhân, **RESET** (mục 4) |
| 3 | Mất heartbeat PC (`M103`) | RUN | `D330` có tăng? | PC phải `beat()` đều ≤ 0,5 s (kể cả lúc chờ, dùng `Link.wait`). Treo lâu khi nạp quỹ đạo lớn cũng gây ra; xem 7.4 |
| 4 | Quỹ đạo đang chạy (`D210 = 2`) | LOAD, CONFIRM, RESET | | **STOP** trước, rồi mới LOAD / RESET |
| 5 | QD75 đang BUSY (`M216`) | LOAD, RUN | X0AC..X0AF | Chờ trục dừng; nếu kẹt BUSY: STOP, RESET |
| 6 | Số đoạn `D300` ngoài 1..590 | LOAD | `D300` | PC chia nhỏ hơn / tăng `segment_dt_s` |
| 7 | Trục chuẩn `D327` ngoài 1..4 | LOAD | `D327` | Lỗi ghi từ PC; kiểm `ref_axis` |
| 8 | Chưa nạp quỹ đạo (`D210 ≠ 1`) | RUN | | LOAD trước; STOP/RESET xoá nạp nên phải LOAD lại |
| 9 | Chưa xác nhận gốc (`M104 = 0`) | RUN | | Mục 2.4 |
| 10 | Có lỗi trục QD75 (`M217`) | RUN | `D212..D215` | Mục 4.2 |
| 11 | Vị trí hiện tại lệch vị trí mong đợi | RUN, CONFIRM | `D220..D227` so với `D340..D347`; dung sai `D348` (mặc định 50 xung) | Robot thực tế không ở điểm đầu quỹ đạo: về đúng điểm đầu, hoặc quỹ đạo kế không bắt đầu từ nơi chuyển động trước kết thúc. Đảm bảo **thứ tự trục** (Axis, không phải khớp) khi ghi `D340..` |
| 12 | Đang nạp quỹ đạo (`M210`) | LOAD, RUN | `D210 = 0` | Chờ `D210 = 1`; PC đã làm vậy trong `load()` |
| 13 | Mã lệnh lạ | mọi | `D320` | `D320` ngoài 1..5: lỗi ghi |

Thứ tự `ELSIF` là thứ tự ưu tiên: nếu nhiều nguyên nhân cùng có, bạn chỉ thấy lý do **đầu tiên**; sửa xong có thể gặp lý do kế tiếp.

---

## 4. `D210 = 9` (LỖI quỹ đạo) và chốt lỗi *(code)*

`D210 = 9` khi: mất an toàn / có lỗi chốt **lúc đang chạy** (`M108`), hoặc một trục QD75 báo lỗi (`M217`), hoặc quá thời gian. Cùng lúc `D325 = 9` nếu có chốt.

### 4.1 Xác định chốt nào (`M139 = 1`)

| Chốt | Nguyên nhân | Fix |
|---|---|---|
| `M120` | E-stop | Nhả E-stop |
| `M121` | Cửa mở | Đóng cửa |
| `M122..M125` | Alarm driver trục 1..4 | Đọc mã AL trên driver (mục 5), xử lý nguyên nhân |
| `M126` | Lỗi trục QD75 (`Md.23` ở `D212..D215`) | Mục 4.2 |
| `M128` | Quá thời gian (`D328` × 0,1 s mà `D210` vẫn là 2) | QD75 không BUSY sau start, hoặc chạy lâu hơn dự kiến; mục 4.3 |

### 4.2 Lỗi trục QD75
- Đọc mã: `D212` (Axis 1) .. `D215` (Axis 4) = `Md.23`; hoặc `D205/D245/D255/D265`.
- **523** (nội suy): tài liệu dự án ghi là do `Pr.20 ≠ 1` (tốc độ tổng hợp). Fix: `Pr.20 = 1` cho **cả 4 trục** *(tài liệu, chưa đọc PDF gốc)*.
- Các mã khác: tra **manual QD75 (SH-080058)** theo số `Md.23`. Chưa có bảng mã trong dự án; đừng đoán.
- Nguyên nhân thường gặp *(tài liệu)*: vượt giới hạn mềm Pr.12/13 (xem 6.2), vượt Pr.8, identifier sai (xem 7.1), đích ngoài hành trình.

### 4.3 Quá thời gian (`M128`)
- PC đặt `D328 = (1,3 × T_kế_hoạch + 3 s) × 10`. QD75 thật chậm hơn mô phỏng (mô hình hình thang, lệch thời gian vài chục %).
- Nếu `D210 = 2` mà **không BUSY**: QD75 bỏ qua start (thiếu READY, start sai trục, Cd.3 sai). Kiểm `Cd.3` (`G1500/1600/1700/1800` tuỳ trục chuẩn) và `Y0B0..Y0B3`.
- Fix: kiểm nguyên nhân, **không** chỉ tăng `D328`.

### 4.4 Cách **RESET** đúng *(code)*
1. **Tháo nguyên nhân** (nhả E-stop, đóng cửa, xử lý alarm driver, xử lý lỗi trục).
2. Gửi RESET (`link.reset()`, hoặc `Link` tự gọi ở đầu `run_moves`). RESET bị từ chối (lý do 4) nếu đang chạy: **STOP trước**.
3. PLC vào trạng thái chờ `M118`: ghi `Cd.5 = 1` mỗi chu kỳ tới khi lỗi trục hết (tối đa ~0,5 s), xoá chốt có nguyên nhân đã hết, `D210 = 0`.
4. Chốt còn ON ⇒ nguyên nhân còn. RESET **không** xoá được lỗi đang tồn tại.
5. Sau sự cố an toàn, cần CONFIRM gốc lại (`M104` đã bị xoá).

---

## 5. Driver servo báo lỗi hoặc motor không chạy

Driver: MR-JE-40A (J1, J2, J3) và MR-J3-10A (J4). Mã **dùng cho cả hai dòng nhưng số hiệu tham số có thể khác**; luôn đối chiếu bằng tên trong MR Configurator2.

### 5.1 Alarm *(tài liệu)*

| Alarm | Ý nghĩa | Nguyên nhân thường gặp | Fix |
|---|---|---|---|
| **AL.52** | Lệch vị trí quá mức (error excessive) | Kẹt cơ khí / va chạm; mức báo đặt quá chặt (0,5 vòng sẽ báo giả khi chạy nhanh: độ trễ bám 2–3 vòng motor ở tốc độ tối đa); motor bị giới hạn mô-men quá thấp (PA11/PA12 = 15 %) | Đọc *Droop pulses* ở bậc A, đặt mức = 2,5 × giá trị đo (**PC43 với MR-JE-40A, PC01 với MR-J3**); kiểm kẹt cơ khí; nâng mô-men giới hạn **từng bước** (Safety.md 8.5) |
| **AL.50 / AL.51** | Quá tải | Giữ tư thế nặng (spindle xa), tăng tốc lớn, giới hạn mô-men đặt không hợp | Giảm override/gia tốc; tăng giới hạn mô-men **mỗi lần 5 %**; kiểm cân bằng cơ khí |
| **AL.35** | Tần số xung lệnh quá cao (dòng MR-J) | `speed_limit_pps` / Pr.8 vượt khả năng driver | Hạ Pr.8; kiểm `check_segments` |
| Alarm khác | | | Tra bảng mã trong manual driver (MR-JE-A / MR-J3-A) |

Khi alarm: driver bật ALM → `M112..M115` → `M100 = 0` → PLC dừng 4 trục và chốt lỗi. Xử lý nguyên nhân, RESET alarm trên driver (nếu cần), rồi RESET PLC (mục 4.4).

### 5.2 Xung ra nhưng motor không quay / nhích *(tài liệu: `driver_para_set.md` mục 5, 7)*

| Dấu hiệu | Nguyên nhân | Fix |
|---|---|---|
| *Cumulative command pulses* trong MR Configurator2 tăng đều nhưng motor gần như đứng | **PA05 chưa đặt 10 000** (hoặc PA05 = 0 mà PA06/PA07 còn 1/1; MR-JE: PA21 chữ số 0 sai) | Đặt PA05 = 10 000 theo mục 2 của `driver_para_set.md`; tắt/bật nguồn driver |
| Chỉ tăng 1–2 xung rồi dừng | *Inching movement amount* ở màn hình Positioning Test ≠ 0 (inching thay JOG) | Đặt về 0 |
| *Cumulative command pulses* **không tăng** | Chương trình PLC ghi đè Y JOG (`Y0A8..Y0AF`) / Y stop (`Y0A4..Y0A7`) mỗi chu kỳ | Khi test bằng MR Configurator2/GX Test, chuyển PLC về STOP hoặc gỡ chương trình |
| JOG chậm hơn đặt | Pr.8 thấp hơn tốc độ JOG (Axis 3 chỉ 5000 pps ở bậc B, 2000 ở bậc A) | Đặt JOG ≤ Pr.8 (và ≤ Pr.31) |
| Không có xung cũng không alarm | Servo **chưa ON** (SON), EM2/EM1 hở, LSP/LSN hở | Bật SON (PLC chưa có logic servo-on): nối cứng hoặc đặt tự bật ở **PD01**; đóng EM2, LSP, LSN |
| QD75 từ chối start | Thiếu tín hiệu READY (RD) từ driver về QD75 | Nối tín hiệu theo thiết kế |
| Quay sai chiều | Chiều lệnh xung / `dir` | Đảo PA14 (hoặc `dir` trong `config.ini` **cho cả mô phỏng và chuyển đổi xung**) |
| +10 000 xung ≠ đúng 1 vòng motor | PA05, PA13 (dạng xung), QD75 Pr.3 ≠ Pr.2 | Kiểm theo `driver_para_set.md` mục 6 (trước khi lắp hộp số) |

---

## 6. PC từ chối gửi (`JobError: Khong gui vi: ...`) và quỹ đạo bị loại *(code)*

`check_segments` / `Planner.check_path` chặn **trước** khi chạm vào PLC. Đây là hành vi đúng; sửa dữ liệu đầu vào, không tắt kiểm tra.

### 6.1 Các thông báo của `check_segments`

| Thông báo | Nghĩa | Fix |
|---|---|---|
| `Dien tu gear QD75 != 1` | `qd75_ap/(qd75_al·qd75_am) ≠ 1` | Đặt **Pr.3 = Pr.2 = 10000** trong GX Works2, **ghi xuống module**; rồi cập nhật `qd75_al` trong `config.ini`. (Lịch sử: Pr.3 từng 20000 → hệ số 0,5, robot đi nửa quãng) |
| `QUA 590 doan` | Quỹ đạo quá dài | Tăng `segment_dt_s` hoặc chia quỹ đạo |
| `Toc do vuot Pr.8` | Một trục vượt `speed_limit_pps` | Giảm `--override`; kiểm bậc hiện hành |
| `Toc do vuot v_max khop (+10 %)` | Nhảy nhanh, thường do IK **đổi nhánh** hoặc quấn góc ±180° | Đổi điểm đích / điểm trung gian; kiểm giới hạn |
| `Toc do truc chuan ... > Pr.8 truc chuan` | QD75 sẽ cắt tốc độ | Giảm override / chọn trục chuẩn khác |
| `Buoc doi toc ... can N ms > 1 doan` | Đổi tốc giữa hai đoạn quá lớn so với thời gian tăng giảm tốc | Giảm `ACC1_MS` (Pr.25/28) hoặc quỹ đạo mượt hơn |
| `Khong chon duoc truc chuan` (ValueError) | Chuyển động quá ngắn / không trục nào dịch đủ 3 xung | Gộp với chuyển động khác hoặc bỏ |

### 6.2 Điểm bị bỏ qua (`BO QUA ...`) và các vấn đề `check_path`

| Thông báo | Nghĩa | Fix |
|---|---|---|
| `IK that bai tai [...]` (ngoài tầm với / giới hạn mềm) | Điểm không với tới ở tư thế dao chỉ xuống | Chọn điểm trong vùng làm việc ([QUY_HOACH_QUY_DAO_KY_DI_WORKSPACE.md](../PC_Code/docs/QUY_HOACH_QUY_DAO_KY_DI_WORKSPACE.md)); lùi z |
| `mui dao xuong z = ... < z_min` | Mũi/khâu chạm sàn | Nâng z |
| `... gioi han mem ...` / `q3 + q4 ...` | Góc khớp vượt giới hạn mềm hoặc spindle gập vào tay trên | Điểm/quỹ đạo khác; xem `[soft_limits]` |
| `duong di lech duong thang ly tuong ... mm` | Đường thẳng cong quá `straight_tol_mm` | Đoạn ngắn hơn, tránh vùng gần kỳ dị |
| `PTP khong dong bo cac khop` | Lỗi nội bộ profile | Báo lại, không chạy |
| Hạn chế vươn ra sau (`[reach_limit]`, `[generation_limits]`) | Khuỷu/cổ tay ra sau trục đế | Xoay đế (J1), không gập tay ra sau |

### 6.3 Lệnh `--real` bị chặn trước khi chạy

| Thông báo | Nghĩa | Fix |
|---|---|---|
| `--real voi override X > Y: bac B chi chay toi 0.25` | `ptp_list` giới hạn theo `[safety_tier] override_max` | Hạ `--override`; muốn nâng thì hoàn tất kiểm thử bậc rồi sửa `[safety_tier]` (không dùng `--allow-fast` để lách) |
| `Khong xac nhan - dung.` | Bạn không gõ đúng `XAC NHAN` | Đúng hành vi |

### 6.4 Cạm bẫy đã biết: demo `plc_job.py --demo ptp --real`

- `qd75_trajectory.demo_trajectory("ptp")` đưa **J1 tới 60°**, J3 tới 45°, J2 tới −30°, J4 tới −30°. Bậc B chỉ cho **±44°** (giới hạn mềm PC) và QD75 Pr.12/13 = **±45°**. Khi chạy `python -m robot.qd75_verify --demo ptp --override 0.2` bạn sẽ thấy mục *"Trong giới hạn mềm khớp"* báo **LỖI**.
- `plc_job.run_move()` **chỉ gọi `check_segments`**, không kiểm giới hạn mềm khớp, và `plc_job.py` **không áp** `override_max` của bậc (chỉ `ptp_list.py` áp).
- Hậu quả: `plc_job.py --demo ptp --real` nên được coi là sẽ chạm giới hạn hành trình mềm của QD75 (lỗi trục `D210 = 9`) hoặc đi tới sát mép an toàn.
- **Dùng thay thế**: các lệnh `ptp_list.py ... --real --confirm-home` ở [LENH_CHAY_THAT.md](../PC_Code/plc_link/LENH_CHAY_THAT.md) (bậc B, đã chạy đạt). Bản cũ của `CAU_TRUC_CODE_PLC.md` mục 6 bước 2.3 từng khuyên `plc_job.py --demo ptp --real`; mục đó đã được sửa sang `ptp_list.py`. `KET_NOI_PLC_THAT.md` (gốc dự án) mục 2 và 3 cũng từng khuyên lệnh này và đã được đổi sang `ptp_list.py --joints`.

---

## 7. Lỗi khi QD75 phát xung / quỹ đạo sai

### 7.1 Identifier / cấu hình QD75 sai *(tài liệu, chưa kiểm chứng trên thiết bị)*
- Giả định: ABS 1 trục = **0100H** (`G2000`), ABS 4 trục continuous path = **1A53H** (giữa) / **1A50H** (cuối). Nếu sai, QD75 báo lỗi dữ liệu positioning hoặc chạy sai kiểu.
- Kiểm: Buffer Memory Monitor, module 0A0, `G2000` (và `G8000`, `G14000`, `G20000`) sau khi nạp một quỹ đạo. Sai mã → sửa `CTRL_ABS1` / `CTRL_ABS4` trong `Shared/qd75_defs.py`, chạy lại `gen_plc.py`, nạp lại PLC.
- Đặt Pr.20 = 1 cho **cả 4 trục**; Pr.8, Pr.12/13, Pr.31 theo bậc ([Safety.md](Safety.md) 8.4a).

### 7.2 QD75 thực hiện khác kế hoạch
| Dấu hiệu | Nguyên nhân | Fix |
|---|---|---|
| Robot đi nửa/gấp đôi quãng | Điện tử gear QD75 ≠ 1 hoặc PA05 driver sai | Mục 6.1 dòng đầu; kiểm +10 000 xung = 1 vòng |
| Một khớp đi sai chiều / sai khớp | Hoán vị trục (Axis ≠ khớp), `dir` | `qd75_axis = 2, 1, 4, 3` trong `config.ini`; bảng ánh xạ ở [01_TONG_QUAN_HE_THONG.md](01_TONG_QUAN_HE_THONG.md) |
| Đường đi nhấp nhô/giật | Đoạn quá thưa hoặc đổi tốc nhiều | Giảm `--override`; xem PB03 (làm mượt driver) |
| Thời gian chạy khác kế hoạch hàng chục % | Giả lập QD75 chỉ là hình thang, không có S-curve và chu kỳ 0,88 ms của QD75 thật | Bình thường; **hình học** mới đáng tin |
| Trục đối tác chạy nhanh hơn tốc độ đặt | Hệ quả của Pr.20 = 1 | PC đã kiểm Pr.8 từng trục; không vượt |

### 7.3 `JobError: Xung cuoi lech ke hoach` (> 2 xung), hoặc `Rejected ... ly do 11` ở chuyển động kế tiếp
- Xung thật khác xung kế hoạch: QD75 bị chặn bởi giới hạn mềm hoặc Pr.8, nhận identifier sai, hoặc **có STOP/E-stop giữa chừng**.
- Kiểm `D220..D227` (Md.20) và mã lỗi trục; đối chiếu kết quả giả lập `qd75_verify` cho cùng quỹ đạo.
- Mỗi chuyển động bắt đầu phải đúng chỗ chuyển động trước kết thúc (dung sai 50 xung): nếu lỗi tích luỹ, đưa robot về gốc, CONFIRM lại.

### 7.4 `Heartbeat` / treo giữa chừng
- PC phải gọi `beat()` ít nhất mỗi ~0,5 s; PLC coi mất heartbeat sau ~1 s.
- Khi nạp bảng tạm lớn (hàng trăm đoạn, nhiều lệnh MC) mà PC bận, có thể trễ. Mất heartbeat **khi đang chạy** → PLC **chạy hết quỹ đạo hiện tại** rồi không nhận RUN mới (chủ ý, vì dừng giữa lỗ khoan dễ gãy mũi). Ngay sau đó, RUN mới bị từ chối lý do 3.
- Fix: `Ctrl+C`/STOP nếu cần dừng; khởi động lại `ptp_list` (nó tự `start()` heartbeat).

### 7.5 Dừng giữa chừng bằng `Ctrl+C`
`ptp_list --real` bắt cả `Ctrl+C`: gửi STOP rồi báo lỗi. Sau đó PLC ở `D210 = 0` (cần LOAD lại), robot **đang ở giữa đường** nên lần chạy tiếp CONFIRM gốc **không còn đúng**: phải đưa robot về gốc thật trước (hoặc JOG tay về).

---

## 8. Lỗi biên dịch / nạp chương trình GX Works2 *(tài liệu: CAU_TRUC_CODE_PLC.md mục 9)*

| Lỗi | Nguyên nhân | Fix |
|---|---|---|
| `BMOV(...)` với chỉ số Z "không hợp lệ" | GX Works2 không chấp nhận trong ST | Đã thay bằng phép gán từng word; **không** đưa BMOV lại |
| Tiếp điểm timer phải là `TS12` | Cú pháp timer trong ST | Đã bỏ hẳn timer |
| Dán file List vào Structured project không được | Project Structured không có Instruction List | Dùng bộ `st/`, không dùng `ladder/` |
| POU không chọn được trong Program Setting | Data Type không phải **Program** | Tạo lại POU kiểu Program |
| Lỗi gán `U0A\G2006Z1 := D1006Z0;` | Chưa chắc GX Works2 chấp nhận (chỉ số Z + bộ nhớ đệm) | Nếu báo lỗi: gửi ảnh thông báo, sửa generator, không sửa tay |
| `FOR D336 := 1 TO D333` lỗi | Dùng thanh ghi D làm biến vòng lặp chưa chắc được | Như trên |
| `16#0100` lỗi | Cú pháp hằng hex | Như trên |
| Báo lỗi so sánh 16 bit có dấu | Kiểu thiết bị trực tiếp có/không dấu | Như trên |
| `SM410` không là xung 0,1 s trên CPU của bạn | Khác đặc tả CPU | Kiểm đặc tả; mọi bộ đếm thời gian dựa vào `M219` sẽ sai nhịp |
| Ghi PLC xong nhưng chương trình cũ vẫn chạy | Chưa ghi **Parameter** hoặc chưa reset CPU | Tick cả Parameter + Program, reset CPU |
| Cảnh báo rớt WDT khi LOAD | Chép quá nhiều đoạn/chu kỳ | Hằng `CHUNK = 50` trong `qd75_defs.py` (giảm nếu cần), sinh lại |

Nếu sửa `Shared/qd75_defs.py` hoặc `gen_plc.py`, chạy `gen_plc.py` rồi `PLC_Simulation/il_test.py` (phải 29/29) trước khi nạp.

---

## 9. Phía mô phỏng / PC

| Triệu chứng | Nguyên nhân | Fix |
|---|---|---|
| `run.bat` báo thiếu `.venv` / cài mãi | Chưa tạo môi trường | Để `run.bat` tự tạo, hoặc `python -m venv .venv` rồi `pip install -r requirements.txt` |
| Cửa sổ "Chuyen doi CAD" ~1 phút | Đổi file STEP trong `[cad_model]` | Bình thường, chỉ một lần cho mỗi file STEP |
| GUI chậm / đứng hình | Không có GPU / driver đồ hoạ | Cập nhật driver; dùng cửa sổ nhỏ hơn |
| Model CAD xuyên nhau ở tư thế CAD | Tư thế CAD tự có xuyên part | Không phải lỗi mô phỏng; xem `GIOI_HAN_GOC_KHOP.md` mục 1.3 |
| `qd75_verify` báo LỖI giới hạn mềm | Demo đi quá ±44° (bậc B) | Mục 6.4 |
| Chạy `ptp_list` cho "không điểm nào đi được" | Mọi điểm bị loại (IK, giới hạn) | In `BO QUA ...` để thấy lý do |
| Xung GUI không theo robot thật | Quên bấm **Nhận từ ptp_list** trước khi chạy, hoặc GUI cũng mở kết nối MC | Bấm trước; không để GUI nối MC trực tiếp lúc `ptp_list` chạy |

---

## 10. Chưa làm (khoảng trống, **không phải lỗi**)

| Thiếu | Hệ quả khi chạy thật | Tạm thời |
|---|---|---|
| Gán chân thật cho E-stop, cửa, alarm driver (`IO_MAP`) | `M116 = 0` → `M100 = 0`; bắt buộc ép M110/M111/M116 | **Chỉ làm khi không người/cơ khí trên đường chạy**; chuỗi E-stop cứng cắt EMG driver phải có độc lập với PLC |
| Servo-on (SON) | Motor không giữ nếu driver không tự bật | PD01 tự ON hoặc nối cứng |
| Homing (OPR) | Phải CONFIRM bằng tay | Người vận hành đưa robot về gốc rồi gõ `XAC NHAN` |
| Điều khiển spindle MR-J3-10B qua QD75MH4 (`08_P_SPINDLE`, docs/22) | Đã viết (gồm Servo ON, lý do từ chối 15), chạy PLC giả, **chưa nạp / chưa thử trên máy** | Thử không tải, không mũi theo [docs/28](28_KE_HOACH_TRIEN_KHAI_SPINDLE_VA_RA_SOAT_CODE_CU.md) và docs/22 mục 10 |
| Đèn tháp, HMI, nút chạy trong GUI | | |
| Công tắc hành trình cứng, kiểm tra độc lập ở PLC trước khi chép đoạn | Chỉ có giới hạn mềm PC và Pr.12/13 | Xem [Safety.md](Safety.md) mục 7 |

---

## 11. Phụ lục: đọc nhanh trạng thái bằng PC

```powershell
cd D:\Desktop\ThuanMan_RobotCNC\PC_Code\plc_link
..\.venv\Scripts\python.exe plc_cli.py        # theo dõi D200/D202 (trục 1) + go_pos / reset
```
Để đọc D210..D227, D320..D325 đầy đủ hãy dùng **Device Monitor của GX Works2** (đóng khi chạy `ptp_list`, vì chỉ 1 kết nối MC).
Ghi lại khi sự cố: `D210`, `D211`, `D212..D215`, `D220..D227`, `D324`, `D325`, `M100/M103/M104/M139`, mã AL của từng driver, ảnh cửa sổ lỗi QD75.
