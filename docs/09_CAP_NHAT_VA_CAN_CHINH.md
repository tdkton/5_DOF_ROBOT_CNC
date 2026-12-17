# 09 – Cập nhật hệ thống, xem xét và cân chỉnh

Tài liệu này trả lời ba câu hỏi: **muốn đổi X thì sửa ở đâu và kiểm gì**, **cần đo gì trên máy thật để cân chỉnh**, và **ghi chép thế nào để không mất dấu**. Dự án **đã có git** (nhánh `main`; chỉ commit khi người dùng yêu cầu), nhưng git không chứa `_backup/`, `PC_Code/logs/`, `man (1)/`, nên mục 1 (sao lưu) là bắt buộc.

## 1. Quy tắc cập nhật

1. **Sao lưu trước khi sửa** (git không giữ `_backup/` và các file chưa theo dõi): sao chép thư mục `Mitsubishi_Code\st`, `Mitsubishi_Code\ladder`, `PC_Code\config.ini`, `Shared\qd75_defs.py` vào `_backup\YYYY-MM-DD\`. Cân nhắc chạy `git init` trong thư mục dự án để có lịch sử (việc này bạn quyết định; tôi chưa làm).
2. **Một nguồn sự thật**: địa chỉ thiết bị/mã lệnh/mã lỗi ở `Shared/qd75_defs.py`; tham số robot ở `PC_Code/config.ini`. Không sửa trùng ở nơi khác.
3. **Đừng sửa tay `.st` / `ladder/*.txt`** (sinh tự động từ `gen_plc.py`, sinh lại là mất). Muốn đổi logic PLC thì sửa generator.
4. Mọi thay đổi ảnh hưởng quỹ đạo, PLC hoặc tham số phải **qua kiểm tra ngoại tuyến trước, bàn thử sau, máy thật cuối** (mục 3).
5. Sau mỗi thay đổi `config.ini [drive]`, `[motion_limits]`, `[soft_limits]`, ladder hoặc tham số driver/QD75: **làm lại quy trình thử từ bước 3 của [Safety.md](Safety.md) mục 6** (chiều quay, tỉ số, giới hạn mềm).
6. Cập nhật tài liệu cùng lúc với thay đổi (bảng ở mục 2 chỉ ra tài liệu nào bị ảnh hưởng).

---

## 2. Muốn đổi X thì làm gì

| Muốn đổi | Sửa ở | Sinh lại / kiểm | Tài liệu cần cập nhật |
|---|---|---|---|
| Tỉ số hộp số, chiều quay, xung/vòng | `config.ini [drive]` (`gear_ratio`, `dir`, `pulse_per_rev`) | `qd75_verify`, đo thật +10 000 xung = 1 vòng | `Truyen_Dong_QD75_Driver_HopSo.md`, `driver_para_set.md` |
| Thứ tự trục QD75 ↔ khớp | `config.ini [drive] qd75_axis`; **và** `Shared/qd75_defs.py` (mô tả) | `il_test.py`; **kiểm kỹ vì mọi D theo trục đều đổi** | 01, 08, `PLC_Device_Map.md` |
| Bậc tốc độ A/B/C/D | `config.ini [safety_tier]`, `[drive] speed_limit_pps`, `[soft_limits]` **và** Pr.8, Pr.12/13 trong GX Works2, PA11/12/PC01 trong driver — cả bốn phải **khớp nhau** | `qd75_verify` + [Safety.md](Safety.md) 8.7 | `Safety.md` 8.4a, 05 |
| Giới hạn tốc/gia tốc/jerk khớp | `config.ini [motion_limits]` | `qd75_verify`, đo rung thật | `QUY_DAO_S_CURVE_PLC.md` |
| Profile (bậc 5/7/S-curve), chống rung | `config.ini [planning]` | `python -m robot.planner ...` | `QUY_HOACH_QUY_DAO_PC_PLC.md` |
| Tham số khoan (peck, h_safe, feed) | `config.ini [planning]` | `planner --hole`, giả lập | 05 |
| Giới hạn mềm, vùng cấm | `config.ini [soft_limits]`, `[reach_limit]`, `[generation_limits]`, `z_min_mm` | `joint_limits_check.py` (tạo số liệu) | `GIOI_HAN_GOC_KHOP.md` |
| Thay CAD / chiều dài khâu (d_tool, a1..) | `config.ini [cad_model]` (đổi file STEP) → chạy `main.py` (tự đo lại DH) | `main.py`, rồi MATLAB `export_from_python.py` | `robot_part.md`, `LY_THUYET...` |
| Vật liệu / khối lượng part | `Hardware/robot_part/` (`bang_khoi_luong.py`) và `Matlab_Simulation/export_from_python.py` (`DENSITY`) | `run_dynamics` (tách riêng) | `robot_part.md` mục 4 |
| Kích thước bàn / vị trí robot | `config.ini [table]` | `main.py` | 07 |
| Gán chân an toàn | `Shared/qd75_defs.py IO_MAP` | `gen_plc.py` → `il_test.py` 29/29 → nạp | [06](06_BANG_GAN_CHAN_XY.md) |
| Thêm logic PLC (servo-on, đèn tháp, spindle) | `Mitsubishi_Code/gen_plc.py` (+ `qd75_defs.py` nếu có thiết bị mới) | `gen_plc.py` (lint 1 nơi ghi), `il_test.py`; thêm kiểm thử mới trong `il_test.py` | 02, 08, `CAU_TRUC_CODE_PLC.md` |
| Mã lệnh / lý do từ chối mới | `Shared/qd75_defs.py` (`CMD`, `WHY`), generator, `plc_job.py` | giả lập; **cập nhật cả PC và PLC cùng lúc** | 04 mục 3, 08 |
| Địa chỉ kết nối PLC | `Shared/qd75_defs.py` (`PLC_IP/PLC_PORT`) và `plc_link/plc_comm.py` | `ping`, `plc_cli` | `PLC_Python_Communication_Guide.md` |

### Quy trình đổi logic PLC (từng bước)

1. Sao lưu `st/`, `ladder/`, `qd75_defs.py`, `gen_plc.py`.
2. Sửa `gen_plc.py` / `qd75_defs.py`.
3. `cd Mitsubishi_Code; ..\PC_Code\.venv\Scripts\python.exe gen_plc.py` (nó chạy lint "mỗi Y/M/D một nơi ghi"; lint phải đạt).
4. `cd PLC_Simulation; ..\PC_Code\.venv\Scripts\python.exe il_test.py` phải **không tụt** so với 29/29 (thêm test cho tính năng mới).
5. Dán file `st/*.st` mới vào GX Works2 (POU kiểu Program), Rebuild All. Lỗi cú pháp (ST giả lập không kiểm cú pháp): ghi lỗi và sửa **generator**, không sửa tay.
6. Ghi PLC (Parameter + Program), thử ở bàn (không robot/motor tháo khớp) theo [CAU_TRUC_CODE_PLC.md](../Mitsubishi_Code/CAU_TRUC_CODE_PLC.md) mục 6 bước 2, rồi mới lắp.
7. Cập nhật 02/08 và `CAU_TRUC_CODE_PLC.md`.

---

## 3. Ba cấp kiểm tra cho mọi thay đổi

| Cấp | Lệnh / việc | Đạt khi |
|---|---|---|
| 1. Ngoại tuyến | `python -m robot.qd75_verify --demo ptp --override 0.2` (ở PC_Code), `python -m robot.planner --hole 150,350 --override 0.3`, `PLC_Simulation/il_test.py` | Mọi mục xung ĐẠT (riêng demo ptp hiện báo LỖI giới hạn mềm vì J1 = 60°; xem [04](04_FAULT_THUONG_GAP.md) 6.4), il_test 29/29 |
| 2. Bàn thử | `ptp_list.py` không `--real`; PLC thật với **motor tháo khớp / không nối robot**: so Md.20 với *Cumulative command pulses* | +10 000 xung = 1 vòng, xung cuối đúng, không AL |
| 3. Máy thật | Bậc A → B → C → D, mỗi bậc chạy sạch mới lên ([Safety.md](Safety.md) mục 8.7) | Không AL.50/51/52, xung cuối ≤ 2 xung lệch |

---

## 4. Cần đo / cân chỉnh trên máy thật (danh sách việc)

Mỗi dòng: **đo gì → cập nhật ở đâu**. Đánh dấu ☑ khi xong và ghi ngày vào sổ (mục 6).

| # | Việc | Cách | Cập nhật vào | Trạng thái |
|---|---|---|---|---|
| 1 | Đọc nhãn motor và driver từng trục (HG-KN hay HG-KR; J4 là 10A hay 10B) | Nhìn nhãn, MR Configurator2 | `driver_para_set.md` mục 1 và 8, `PLANNING.md` mục 2 | ☐ |
| 2 | PA05 = 10 000 cả 4 driver, đọc lại | MR Configurator2 | bảng cuối `driver_para_set.md` | ☐ (Axis 1 có ảnh) |
| 3 | +10 000 xung = đúng 1 vòng motor, từng trục | JOG/ABS thấp, đánh dấu trục | | ☐ |
| 4 | Chiều quay mỗi khớp khớp với mô phỏng | JOG ±5° | `config.ini dir` **hoặc** PA14, chỉ **một** nơi | ☐ |
| 5 | Tỉ số truyền thật (sai số < 1 %) | Quay JOG vài độ, đo góc khớp | `gear_ratio` | ☐ |
| 6 | Tỉ số "xx" của Harmonic SHF-20 (J2/J3), hộp số J1/J4 | Nhãn, catalog | `config.ini`, `robot_part.md` | ☐ |
| 7 | **Home thật**: offset giữa gốc xung và tư thế cơ khí | Đưa tay về tư thế gốc, đo góc | `[joint_zero] home_offset_deg` (cẩn thận), ghi vào tài liệu | ☐ |
| 8 | Độ trễ bám (*Droop pulses*) từng trục, từng bậc | MR Configurator2 | AL.52 = 2,5 × đo (PC43 với MR-JE, PC01 với MR-J3); `Safety.md` 8.5.2 | ☐ |
| 9 | Tần số rung riêng (chuyển động J4, đầu spindle) | Gia tốc kế/quan sát; chạy S-curve | `[planning] f_min_hz`, `[motion_limits]` | ☐ |
| 10 | Mô-men giới hạn thật (PA11/PA12) để tay giữ tư thế | Tăng mỗi lần 5 % | `Safety.md` 8.5.1 | ☐ |
| 11 | Giới hạn hành trình mềm/ cứng thật của J2/J3; FLS/RLS | Chạy tay chậm tới sát | `[soft_limits]`, Pr.12/13 | ☐ |
| 12 | Khối lượng thật part, đầu khoan (BS52 cũ / servo MR-J3-10B mới, 2026-12-17: phải cân lại) | Cân | `Hardware/robot_part.md` mục 4, `export_from_python.py` | ☐ |
| 13 | `d_tool` thực (đầu khoan mới thay HTNC Ø65 trong CAD; **đo lại sau khi đổi động cơ**) | Đo từ trục J4 tới mũi | thay part CAD, chạy lại `main.py` | ☐ |
| 14 | Identifier QD75: `G2000` = 0100H, 1A53H/1A50H | Buffer Memory Monitor | `qd75_defs.py` (`CTRL_ABS1`, `CTRL_ABS4`) | ☐ |
| 15 | Chu kỳ quét PLC, có WDT khi LOAD 590 đoạn không | Monitor quét | `CHUNK` | ☐ |
| 16 | Độ lệch thời gian chạy thật so với giả lập | So `T` PLC thật và kế hoạch | `margin` (1,3) trong `plc_job.py` nếu cần | ☐ |
| 17 | Phanh / hộp số tự hãm J2/J3 | Nhãn motor (chữ B), thử tắt servo có đỡ tay | `07_QUY_TRINH_BAT_TAT_MAY.md`, `Safety.md` | ☐ |
| 18 | Spindle servo MR-J3-10B: tham số QD75MH4 + servo, dạy `hex_offset_deg`, chiều quay, mô-men nạp ren | Sổ tay MR-J3-B / QD75MH4, thử không tải | [22](22_SPINDLE_SERVO_MRJ3_QD75MH.md) mục 4, 5.3, 10 | ☐ |
| 19 | Độ lặp lại home (≤ 1 xung) | Homing 10 lần (sau khi có OPR) | | ☐ |

Mỗi khi một mục đổi `config.ini`, chạy lại mục 3 cấp 1 trước khi đụng robot.

---

## 5. Thăng bậc tốc độ (A → B → C → D)

Điều kiện lên bậc: bậc hiện tại chạy sạch (không AL, không lỗi trục, xung cuối đúng) trên toàn bộ chuỗi bài thử.

1. Chọn bậc mới theo bảng `Safety.md` 8.4a (Pr.8, Pr.12/13, Pr.31, PA11/12, PC01).
2. Ghi **QD75** (Pr.8 …) và **driver** (PA11/PA12, PC01) bằng giá trị bậc mới; đọc lại.
3. Sửa `config.ini`: `[safety_tier] name/override_max`, `[drive] speed_limit_pps`, `[soft_limits]` theo bậc.
4. Chạy cấp kiểm 1; rồi lặp lại các bài `B1…B5` ở override mới, **bắt đầu từ override thấp**.
5. Ghi vào sổ vận hành và cập nhật bảng bậc hiện hành ở `LENH_CHAY_THAT.md`, `CLAUDE.md`.

Không dùng `--allow-fast` để lách giới hạn bậc.

---

## 6. Sổ ghi chép (mẫu, copy ra file riêng khi dùng)

### 6.1 Nhật ký thay đổi

| Ngày | Ai | Đổi gì (file, giá trị cũ → mới) | Lý do | Đã kiểm cấp 1 / 2 / 3 | Tài liệu đã cập nhật |
|---|---|---|---|---|---|
| | | | | | |

### 6.2 Nhật ký chạy máy (mỗi buổi)

| Ngày | Bậc, override tối đa | Chuỗi lệnh đã chạy | Kết quả (xung cuối, thời gian) | Sự cố (D210, D324, AL) | Cách xử lý |
|---|---|---|---|---|---|
| | | | | | |

### 6.3 Nhật ký sự cố (nuôi bảng fault)

| Ngày | Triệu chứng | Trạng thái lúc đó (D210 / D212..215 / D324 / D325 / AL / M100 / M104 / M139) | Nguyên nhân thật | Cách sửa | Thêm vào 04? |
|---|---|---|---|---|---|
| | | | | | |

Mỗi sự cố mới được xác nhận nguyên nhân thì **thêm vào [04_FAULT_THUONG_GAP.md](04_FAULT_THUONG_GAP.md)** (đổi nhãn *(dự đoán)* thành *(đã gặp)*).

---

## 7. Gợi ý cải tiến hệ thống (xếp theo ưu tiên, cần bạn quyết)

| Ưu | Đề xuất | Lý do |
|---|---|---|
| 1 | Gán chân an toàn thật + chuỗi E-stop cứng | bỏ ép tay M110/M111/M116 |
| 1 | Chốt phần cứng còn nghi: J4 10A/10B, motor HG-KN/KR, phanh J2/J3 | rủi ro lớn nhất (`PLANNING.md` mục 2) |
| 2 | Homing OPR + sensor PM-L25 | bỏ xác nhận gốc bằng tay |
| 2 | Logic servo-on, đèn tháp, spindle trong `gen_plc.py` | cần cho khoan tự động |
| 2 | Chặn `plc_job.py --real` kiểm giới hạn mềm khớp và `override_max` (như `ptp_list.py`) | tránh demo vượt giới hạn |
| 3 | Khôi phục/viết lại công cụ so sánh Md.20 với xung giả lập (`qd75_live_compare`) | các tài liệu vẫn tham chiếu |
| 3 | `git init` | lịch sử thay đổi, an toàn khi sinh lại PLC |
| 3 | Nút chạy qua PLC trong GUI (C4), bảng thông số cắt, nạp job danh sách lỗ, vision, HMI | roadmap `PLANNING.md` |

Các mục "sửa code" ở trên là việc **riêng**, cần bạn đồng ý từng việc; tài liệu này chỉ liệt kê.
