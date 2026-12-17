# 01 – Tổng quan hệ thống và luồng dữ liệu

Tài liệu này giúp bạn đọc code mà không bị lạc. Đọc theo thứ tự: mục 1 (bức tranh lớn) → mục 2 (ai làm gì) → mục 3 (dữ liệu đi đâu) → mục 4 (bản đồ thiết bị).
Chi tiết từng khối: [02_LUU_DO_PLC_ST.md](02_LUU_DO_PLC_ST.md) (phía PLC) và [03_LUU_DO_PC.md](03_LUU_DO_PC.md) (phía PC). **Muốn thấy số thật của một chuyển động đi từ điểm → xung → PLC → QD75 → motor: xem mục 6; muốn hiểu các đoạn được nạp và chạy theo thời gian thế nào (vòng quét PLC, QD75): xem mục 7; muốn hiểu vì sao đích `L` (đường thẳng) khác J / P: xem mục 8.**

> Nguồn sự thật của tài liệu này là **code hiện tại** (`Mitsubishi_Code/st/*.st`, `PC_Code/`, `Shared/qd75_defs.py`). Một số tài liệu/phiên bản cũ từng mô tả timer T10/T11/T12 (`CAU_TRUC_CODE_PLC.md` đã được cập nhật cho khớp): bản ST **không dùng timer**, xem mục 5. Bảng gán chân: [06](06_BANG_GAN_CHAN_XY.md); quy trình bật/tắt máy: [07](07_QUY_TRINH_BAT_TAT_MAY.md); từ điển ký hiệu: [08](08_TU_DIEN_KY_HIEU.md).

---

## 1. Bức tranh lớn

Robot khoan 4 bậc tự do (4 servo). **Spindle** (từ 2026-12-17: servo MR-J3-10B qua QD75MH4, trục riêng do PLC điều khiển, xem [22](22_SPINDLE_SERVO_MRJ3_QD75MH.md); trước đó BS52 chạy riêng) không phải khớp. Phân công:

| Bên | Làm gì | Không làm gì |
|---|---|---|
| **PC (Python)** | Động học, quy hoạch quỹ đạo, kiểm tra giới hạn, chia quỹ đạo thành đoạn 50 ms theo xung, gửi xuống PLC, đọc kết quả, so xung cuối | Không phát xung, không đảm bảo an toàn thời gian thực |
| **PLC Q10UDEH (chương trình ST)** | An toàn phần cứng, kiểm tra lệnh (chấp nhận / từ chối kèm lý do), chép quỹ đạo vào QD75, start / stop, chốt lỗi | Không tính quỹ đạo |
| **QD75D4 (module định vị)** | Nội suy 4 trục, phát xung tới 4 driver | |
| **Driver servo + motor + hộp số** | Bám xung, bảo vệ quá tải / lệch vị trí (AL.5x) | |

```
 ┌──────────────── PC (Windows, Python) ────────────────┐
 │  config.ini ─► robot/ (động học, planner, trajectory)│
 │                 │ Trajectory q(t), 4 khớp, 2 ms      │
 │                 ▼                                    │
 │  plc_link/qd75_trajectory.py: segment() + check      │
 │      → N đoạn × 16 word  (đoạn ~50 ms, xung tuyệt đối)│
 │                 ▼                                    │
 │  plc_link/plc_job.py (Link): giao thức D320..D330    │
 │                 ▼                                    │
 │  plc_comm.QPlc / pymcprotocol  (MC protocol 3E, TCP) │
 └─────────────────┬────────────────────────────────────┘
                   │ Ethernet 192.168.250.52 : 5010
 ┌─────────────────▼────────── PLC Q10UDEH ─────────────┐
 │ 7 chương trình ST quét theo thứ tự:                   │
 │ P_IN → P_SAFE → P_CMD → P_TRAJ → P_MANUAL → P_FAULT → P_OUT │
 │   D1000.. bảng tạm ──(chép 50 đoạn/chu kỳ)──► bộ nhớ đệm QD75│
 └─────────────────┬────────────────────────────────────┘
                   │ bus nền (I/O 0A0)
 ┌─────────────────▼──── QD75D4 ─────┐
 │ positioning data No.1..N          │
 │ nội suy ABS 4 trục, continuous path│
 └──┬────────┬────────┬────────┬─────┘
 Axis1(J2) Axis2(J1) Axis3(J4) Axis4(J3)   ← xung + dấu
    ▼         ▼         ▼         ▼
 MR-JE-40A ×3 + MR-J3-10A → motor → hộp số → khớp
```

### Ánh xạ khớp ↔ trục QD75 ↔ hộp số (hay nhầm nhất)

| Khớp | Trục QD75 (GX Works2) | Tỉ số hộp số | Vùng D lệnh / trạng thái |
|---|---|---|---|
| J1 (đế) | **Axis 2** | 1:120 | lệnh D110.., trạng thái D240.. |
| J2 (vai) | **Axis 1** | 1:100 | D100.., D200.. |
| J3 (khuỷu) | **Axis 4** | 1:100 | D130.., D260.. |
| J4 (cổ tay) | **Axis 3** | 1:20 | D120.., D250.. |

Quy tắc ghi nhớ: **mọi mảng trong code Python theo thứ tự khớp (J1..J4)**; chỉ khi ghi/đọc PLC mới đổi sang thứ tự trục (Axis 1..4) bằng `drive.axis_order` (`PC_Code/robot/drive.py`). PLC chỉ biết "trục".

Quy đổi (với $q$ là góc khớp tính bằng rad, $N$ là tỉ số hộp số, $\text{dir} = \pm 1$ là chiều):

$$\text{xung} = q \cdot \frac{10000 \cdot N}{2\pi} \cdot \text{dir}$$

Ví dụ J1: $\dfrac{10000 \cdot 120}{360} = 3333{,}3$ xung/° khớp. QD75 phải đặt Pr.3 = Pr.2 = 10000 (điện tử gear = 1); `check_segments` chặn gửi nếu sai.

---

## 2. Cấu trúc thư mục (ai nằm ở đâu)

| Thư mục | Vai trò | Quan hệ |
|---|---|---|
| `PC_Code/robot/` | Lõi tính toán: `kinematics`, `trajectory`, `planner`, `drive`, `config`, `workspace`, `floor`, `qd75_verify` | không cần PLC |
| `PC_Code/gui/` | Giao diện PyVista + Qt (`main_window`, `pulse_sim`, `drive_window`) | gọi `robot/` và `plc_link/` |
| `PC_Code/plc_link/` | Cầu nối PLC: `qd75_trajectory` (chia đoạn), `plc_job` (giao thức), `ptp_list` (CLI chạy danh sách điểm), `plc_comm`/`plc_cli` (**đường cũ 1 trục**) | dùng `Shared/` |
| `Mitsubishi_Code/` | `st/` (dùng), `ladder/` (tham khảo), `gen_plc.py` (bộ sinh), `.gxw` | sinh từ `Shared/qd75_defs.py` |
| `PLC_Simulation/` | PLC giả: `il_sim` + `st_sim` (chạy chính file ladder/ST), `qd75_sim`, `fake_plc`, `il_test` (29 kiểm tra) | đọc `Mitsubishi_Code/` |
| `Shared/qd75_defs.py` | **Một nguồn** cho địa chỉ D/M/X/Y, mã lệnh, mã lỗi, identifier | PC, generator, giả lập cùng đọc |
| `Matlab_Simulation/` | Simscape Multibody: chỉ kiểm chứng động học (động lực học tách riêng `run_dynamics.m`) | độc lập |
| `Hardware/`, `Safety.md`, `Robot_Operation/` | Tài liệu phần cứng, an toàn, quy trình | |

Luồng sinh code PLC: `Shared/qd75_defs.py` → `Mitsubishi_Code/gen_plc.py` → `st/` + `ladder/`. **Đừng sửa tay file `.st`**: chạy lại generator là mất.

---

## 3. Luồng dữ liệu một chuyển động (từ góc khớp đến xung)

```
(1) Đích                 Planner.ptp / line / hole / ptp_q        PC_Code/robot/planner.py
        │ IK (kinematics.ik) + kiểm tra tầm với / giới hạn mềm
(2) Quỹ đạo q(t)        trajectory.ptp / cartesian               PC_Code/robot/trajectory.py
        │ profile bậc 7 (septic) / S-curve, 4 khớp CÙNG s(t), mẫu 2 ms
        │ kiểm: chống rung T ≥ N/f_min, tốc độ mũi dao, độ thẳng, z_min
(3) Chia đoạn           qd75_trajectory.segment()                PC_Code/plc_link/
        │ mẫu 50 ms → xung tuyệt đối 4 khớp; chọn TRỤC CHUẨN (Pr.20 = 1)
        │ gộp đoạn nếu trục chuẩn dịch < 3 xung; tối đa 590 đoạn
(4) Kiểm tra đoạn       check_segments()
        │ Pr.8 từng trục, bước đổi tốc, điện tử gear = 1, số đoạn
(5) Mã hoá 16 word/đoạn stage_words()  [ident, 0,0,0, tốc độ(32), đích Axis1..4 (4×32)]
(6) Ghi PLC             Link.load(): D1000.. + D300 (số đoạn) + D327 (trục chuẩn)
        │                 + D328 (thời gian tối đa) + D340..D349 (vị trí đầu mong đợi, dung sai)
        │               rồi lệnh LOAD: ghi [D320 = 1, D321 = seq]
(7) PLC chép            P_TRAJ: 50 đoạn / chu kỳ quét → bộ nhớ đệm QD75 (positioning data No.1..N)
(8) RUN                 ghi [D320 = 2, D321 = seq+1] → PLC set Cd.3 trục chuẩn + yêu cầu start
(9) QD75 chạy           nội suy tuyến tính giữa các điểm 50 ms → xung 4 driver
(10) Kết thúc           D210 = 3 → PC đọc D220..D227 (Md.20 4 trục), so với xung cuối kế hoạch (lệch > 2 xung là lỗi)
```

Một chuyển động = một quỹ đạo ngắn. Chu kỳ khoan 1 lỗ gồm nhiều chuyển động (xem [03_LUU_DO_PC.md](03_LUU_DO_PC.md) mục 3); mỗi chuyển động lặp lại LOAD → RUN → chờ.

### Cấu trúc 16 word của một đoạn (bảng tạm `D1000 + 16k`)

| Offset | Nội dung | Ghi vào QD75 |
|---|---|---|
| 0 | identifier (kiểu điều khiển 0x1A = ABS 4 trục tuyến tính, pattern continuous-path hoặc kết thúc, Acc/Dec No.1) | `G2000` của **trục chuẩn** |
| 1–3 | 0 | |
| 4–5 | tốc độ **trục chuẩn** (xung/s, 32 bit) | `G2004/05` trục chuẩn |
| 6–7 | đích Axis 1 | `G2006/07` |
| 8–9 | đích Axis 2 | `G8006/07` |
| 10–11 | đích Axis 3 | `G14006/07` |
| 12–13 | đích Axis 4 | `G20006/07` |
| 14–15 | đệm | |

Địa chỉ đệm trục $k$: positioning data No.$n$ bắt đầu tại

$$G = 2000 + 6000\,(k-1) + 10\,(n-1)$$

Chạy tay 1 trục dùng **No.600**, quỹ đạo dùng No.1..590.

---

## 4. Bản đồ thiết bị rút gọn

Nguồn đầy đủ: [Shared/qd75_defs.py](../Shared/qd75_defs.py) và [Mitsubishi_Code/CAU_TRUC_CODE_PLC.md](../Mitsubishi_Code/CAU_TRUC_CODE_PLC.md) mục 3.

### PC → PLC

| Thiết bị | Ý nghĩa |
|---|---|
| D320 / D321 | mã lệnh (1 LOAD, 2 RUN, 3 STOP, 4 RESET, 5 CONFIRM) / số thứ tự (PC +1 mỗi lệnh; **ghi cùng một lệnh MC**) |
| D300 | số đoạn N (1..590) |
| D327 | trục chuẩn (Axis 1..4) |
| D328 | thời gian chạy tối đa, đơn vị 0,1 s (0 = không kiểm) |
| D330 | heartbeat, PC tăng ≤ 0,5 s/lần |
| D340..D347 / D348 | vị trí đầu mong đợi 4 trục (32 bit, theo trục QD75) / dung sai |
| D1000.. | bảng tạm 590 đoạn × 16 word |
| D100.., D110.., D120.., D130.. | chạy tay: đích(32), tốc độ(32), tốc độ JOG(32) mỗi trục |
| M20/M40/M50/M60 +0,+2,+3,+4,+5 | chạy tay: ABS, dừng, reset, JOG+, JOG− |

### PLC → PC

| Thiết bị | Ý nghĩa |
|---|---|
| D322 / D323 / D324 | ack (= D321 khi xử lý xong) / kết quả (1 OK, 9 từ chối) / lý do từ chối (1..13) |
| D325 | trạng thái hệ thống: 0 không an toàn, 1 an toàn chưa gốc, 3 sẵn sàng, 4 đang chạy, 9 lỗi |
| D210 | trạng thái quỹ đạo: 0 rỗng, 1 đã nạp, 2 đang chạy, 3 xong, 9 lỗi |
| D211 | số đoạn (Md.44, **chưa kiểm chứng địa chỉ**) |
| D212..D215 | mã lỗi trục Axis 1..4 (Md.23) |
| D220..D227 | vị trí Md.20 Axis 1..4 (32 bit, thấp rồi cao): PC đọc D210..D227 một lệnh |
| D200.., D240.., D250.., D260.. | trạng thái từng trục: vị trí, vận tốc, cảnh báo, mã lỗi |

### Bit hệ thống chính

| Bit | Ý nghĩa |
|---|---|
| M100 | an toàn phần cứng OK (= M116 ∧ E-stop OK ∧ cửa đóng ∧ không alarm driver ∧ QD75 READY X0A0) |
| M101 / M102 | cho phép chạy tự động (cần heartbeat) / cho phép chạy tay |
| M103 | mất heartbeat |
| M104 | đã xác nhận gốc |
| M110..M115 | alias đầu vào: E-stop OK, cửa đóng, alarm driver trục 1..4 |
| M116 | đã gán đủ đầu vào an toàn (**hiện chưa gán → phải ép tay khi thử bàn**) |
| M120..M128, M139 | lỗi chốt: E-stop, cửa, alarm 1..4, lỗi trục QD75, quá thời gian; M139 = có lỗi chốt |
| M200..M209 | lệnh: có lệnh mới, LOAD/RUN/STOP/RESET/CONFIRM, được chấp nhận |
| M210 | đang nạp quỹ đạo |
| M216 / M217 | có trục BUSY / có trục lỗi |
| M219 | xung 0,1 s (1 chu kỳ quét mỗi 0,1 s) |
| M230, M241..M244 | đúng vị trí đầu (cả 4 / từng trục) |

---

## 5. Điểm khác giữa tài liệu/phiên bản cũ và code hiện tại

| Tài liệu cũ nói | Code ST thực tế |
|---|---|
| Dùng timer T10 (heartbeat), T11 (quá thời gian), T12 (chờ reset) | Không timer: đếm xung `M219` (0,1 s) vào `D337` (heartbeat, 10 xung ≈ 1 s), `D338` (quá thời gian, `D328` xung), `D339` (chờ reset, 5 xung) |
| Số 32 bit dùng `DMOV` / `D+` | Chỉ phép gán 16 bit (word thấp rồi cao); so sánh vị trí 32 bit bằng 16 bit + bit "mượn" `M221` |
| Chép quỹ đạo bằng `BMOV` | Vòng `FOR` gán từng word (GX Works2 báo `BMOV` kèm chỉ số Z không hợp lệ trong ST) |
| `plc_comm.py` / `plc_cli.py` là giao tiếp chính | Chỉ là **đường cũ 1 trục** (D100/D102, M20, M23, D200/D202). Chạy thật dùng `plc_job.py` / `ptp_list.py` (giao thức D320) |
| Dùng `tools/qd75_live_compare.py` | File này đang nằm ở `_trash/`, không còn trong `PC_Code/tools/` |

Còn **chưa làm** (không phải lỗi, là phần chưa viết): servo-on **robot J1..J4**, đèn tháp, homing OPR (spindle: đã viết `08_P_SPINDLE` gồm Servo ON spindle, chạy PLC giả, chưa nạp, xem [22](22_SPINDLE_SERVO_MRJ3_QD75MH.md)) (tạm thay bằng CONFIRM: người vận hành xác nhận robot đang ở gốc).

---

## 6. Ví dụ số thực: một chuyển động từ điểm đến điểm đi hết chuỗi PC → PLC → QD75 → motor

Mục 3 mô tả luồng dữ liệu bằng chữ. Mục này đi **một chuyển động cụ thể** qua từng bước, mỗi bước có số thật và file/hàm tính ra số đó.

**Nguồn số liệu (đã chạy, ngoại tuyến, 2026-11-27):** `config.ini` hiện hành (bậc B, override 0,25, `segment_dt_s = 0,05`), PLC giả chạy chính file ST. Lệnh tái hiện được (không `--real`, không nối PLC thật):

```powershell
cd D:\Desktop\ThuanMan_RobotCNC\PC_Code\plc_link
..\.venv\Scripts\python.exe ptp_list.py --joints "30,-20,20,10" --override 0.25
# KE HOACH khop 1: PTP septic, 5.52 s
# khop 1   105 doan, truc chuan = Axis2,  5.31 s (ke hoach 5.52), lech xung cuoi 0
```

**Chuyển động:** từ gốc `q = (0°, 0°, 0°, 0°)` tới `q = (J1 30°, J2 −20°, J3 20°, J4 10°)`. Đích này đã được chọn để hợp lệ với các rào của bậc B: `q2 ≤ 0`, `q3 + q4 ≥ 0`, trong ±44°, `z ≥ z_min` (*ví dụ viết khi `q2 ≤ 0` và `z_min = 0`; từ 2026-11-27 là `q2 ≤ 30` và `z_min = 50`, xem [11](11_limit.md); đích này vẫn hợp lệ với rào q2, chưa tính lại `z ≥ z_min`*). (Thử trước với `J2 +20°` hoặc `J3 −20°` thì bị loại ngay ở bước 1: vi phạm `q2 ≤ 0` hoặc `q3 + q4 ≥ 0`.)

### 6.0 Sơ đồ một dòng

```
(1) planner  : điểm đầu/cuối ──► q(t) 4 khớp, mẫu 2 ms           5,52 s, 2760 mẫu
(2) drive    : góc khớp ──► xung ra driver (số nguyên)            J1 100 000 xung ...
(3) segment  : q(t) ──► 105 đoạn ~50 ms, tốc độ trục chuẩn        Axis2 (J1), đỉnh 39 640 xung/s
(4) check    : Pr.8 từng trục, bước đổi tốc, gear = 1             0 cảnh báo
(5) stage    : mỗi đoạn ──► 16 word (thứ tự TRỤC)                 105 × 16 = 1680 word
(6) Link     : ghi D1000.. + D300/D327/D328/D340.. + LOAD, RUN    3 lệnh ghi MC + 2 lệnh D320
(7) P_TRAJ   : chép 50 đoạn/chu kỳ quét ──► positioning data      3 chu kỳ (50 + 50 + 5)
(8) QD75     : nội suy 4 trục ──► xung ──► 4 driver ──► motor ──► hộp số ──► khớp
(9) kết thúc : D210 = 3, đọc Md.20 (D220..D227), so với kế hoạch   lệch 0 xung
```

**Input / Output từng bước** (thứ tự mảng ghi rõ trong ngoặc: *khớp* = [J1,J2,J3,J4], *trục* = [Axis1..4] = [J2,J1,J4,J3]):

| # | Bước | Input (kiểu, đơn vị, nguồn) | Output (kiểu, đơn vị, kích thước) | Giá trị trong ví dụ |
|---|---|---|---|---|
| 1 | Lập quỹ đạo<br>`Planner.ptp_q` → `trajectory` | `q_đầu` (4 số, **rad**, khớp), `q_cuối` (4 số, rad, khớp); giới hạn v/a/j × override từ `config.ini [motion_limits]`, `[safety_tier]`; rào `[soft_limits]`, `[generation_limits]` | `Move`: `tr.t` (n mẫu, s), `tr.q` (n×4, **rad**, khớp), `tr.qd/qdd/qddd`; `tr.T` (s); `problems` (danh sách chuỗi, rỗng = hợp lệ) | `q_đầu` = 0; `q_cuối` = (0,5236; −0,3491; 0,3491; 0,1745) rad; **n = 2760**, T = 5,518 s, `problems = []` |
| 2 | Góc → xung<br>`Drive.to_pulse` | `tr.q` (n×4, rad, khớp); `pulse_per_rev`, `gear_ratio`, `dir` từ `[drive]` | mảng **số nguyên** `int64` (n×4, **xung ra driver**, *khớp*) | điểm cuối: [100 000, −55 556, 55 556, 5 556] |
| 3 | Chia đoạn<br>`qd75_trajectory.segment` | `tr` (bước 1) + `drive`; `segment_dt_s` = 0,05 s, `MAX_SEG` = 590, `MIN_REF_PULSE` = 3 | danh sách `Segment`; mỗi đoạn: `ident` (int), `speed` (xung/s, **chỉ trục chuẩn**), `addr` (4 số nguyên, xung **tuyệt đối**, *khớp*), `dt` (s), `ref` (khớp chuẩn) | **105 đoạn**, tổng 5,45 s; trục chuẩn = J1 (Axis2); đoạn 53: speed 39 640, addr (51 628; −28 682; 28 682; 2 868) |
| 4 | Kiểm tra<br>`check_segments` | danh sách `Segment`, `drive`, `p_start` (xung khớp lúc xuất phát = `to_pulse(tr.q[0])`), `v_max` từ `[motion_limits]`; `Pr.8` từ `speed_limit_pps` | `(msg, v_axis, t_tr)`: `msg` danh sách lỗi (rỗng = đạt), `v_axis` (4, xung/s, khớp), `t_tr` (s) | `msg = []`; `v_axis` = (39 640; 22 020; 22 020; 2 200); `t_tr` = 0,021 s. **Nếu `msg` không rỗng → dừng, không ghi PLC** |
| 5 | Mã hoá<br>`stage_words` | danh sách `Segment` (đã qua kiểm tra); `drive.axis_order` | danh sách **word 16 bit có dấu**, 16 word/đoạn, `[ident,0,0,0, tốc độ(2), đích Axis1(2), Axis2(2), Axis3(2), Axis4(2), 0,0]`, **đổi sang thứ tự trục** | 105 × 16 = **1680 word**; đoạn 1 = `[6739,0,0,0,30,0,−3,−1,6,0,0,0,3,0,0,0]` |
| 6 | Ghi PLC<br>`plc_job.Link.load` / `run_move` (MC protocol 3E) | 1680 word (bước 5); `len(segs)`; `ref_axis`; thời gian tối đa; xung đầu mong đợi (4 trục) + dung sai | **Giá trị trong thanh ghi PLC**: `D1000..D2679` = bảng tạm; `D300` = số đoạn; `D327` = trục chuẩn; `D328` = thời gian tối đa (0,1 s); `D340..D347` = vị trí đầu; `D348` = dung sai; rồi `D320/D321` = (1, seq) LOAD, sau đó (2, seq+1) RUN. PLC trả lời `D322` (ack), `D323` (1 = OK, 9 = từ chối), `D324` (lý do 1..13) | `D300 = 105`, `D327 = 2`, `D328 = 101`, `D340..347 = 0`, `D348 = 50`; ack khớp seq, `D323 = 1` |
| 7 | PLC chép<br>`04_P_TRAJ.st` | `D1000..` (bảng tạm), `D300`, `D327`; bit lệnh `M201∧M209` (LOAD), `M202∧M209` (RUN) | **Positioning data No.1..105** trong bộ nhớ đệm QD75 (`G2000+6000(k−1)+10(n−1)`); `D210` = 1 (đã nạp) sau LOAD; sau RUN: `Cd.3` trục chuẩn `G1600` = 1, `M46` = TRUE, `D210` = 2 | chép 3 chu kỳ quét (50 + 50 + 5); đoạn 105 ở `G9040` (Axis2), `G3046` (Axis1), `G15046` (Axis3), `G21046` (Axis4) |
| 8 | Nội suy → driver → motor → khớp<br>QD75D4, MR-JE/J3, hộp số | positioning data No.1..105, lệnh start (`Cd.3`, Y start); `Pr.8`, `Pr.20 = 1`, `Pr.25/28` | **Xung phát ra 4 trục** (xung/s, theo thời gian) → driver (`PA05` = 10 000 xung/vòng motor) → vòng quay motor → hộp số → **góc khớp**; QD75 cập nhật `Md.20` (vị trí hiện tại 4 trục, xung) | đoạn 53: 39 640 / 22 020 / 22 020 / 2 200 xung/s (J1/J2/J3/J4) = motor 237,8 / −132,1 / 132,1 / 13,2 v/p = khớp 11,89 / −7,93 / 7,93 / 3,96 °/s |
| 9 | Kết thúc, đối chiếu<br>`P_TRAJ` + `Link.run_move` | `D210..D227` (một lệnh đọc): trạng thái, số đoạn, mã lỗi 4 trục, `Md.20` 4 trục (32 bit, thấp rồi cao); xung đích đoạn cuối | `D210` = 3 (xong) hoặc 9 (lỗi); `status` (dict): `state`, `err` (4), `pos` (4 số nguyên, xung, đã đổi lại thứ tự **khớp**); `err` = \|pos − đích\|, nếu > 2 xung → `JobError`; kết quả `dict(T, T_plan, segs, ref, pos, err)` | `D210 = 3`; Md.20 theo trục = [−55 556, 100 000, 5 556, 55 556] → theo khớp [100 000, −55 556, 55 556, 5 556]; `err` = 0; T = 5,31 s (PLC giả) |

Quy tắc đọc bảng: **output của dòng k chính là input của dòng k+1** (3 → 4 và 5 dùng cùng danh sách `Segment`; 5 → 6 là 1680 word; 6 → 7 là nội dung D1000.. trên PLC; 7 → 8 là positioning data; 8 → 9 là `Md.20`). Thứ tự khớp → trục chỉ đổi **một lần ở bước 5** (và đổi ngược ở bước 9).

### 6.1 Bước 1 – Điểm → quỹ đạo q(t) (`robot/planner.py`, `robot/trajectory.py`)

**Ký hiệu dùng trong mục này:** $i = 1,\dots,4$ là chỉ số khớp; $q_{0,i}$, $q_{1,i}$ là góc đầu và góc cuối (rad); $\Delta q_i = q_{1,i} - q_{0,i}$; $T$ là thời gian chuyển động (s); $x = t/T \in [0,1]$; $k$ là override; $v_i, a_i, j_i$ là trần vận tốc, gia tốc, jerk của khớp $i$.

#### 6.1.1 Giới hạn và override

Giới hạn lấy từ `config.ini [motion_limits]`, nhân override $k = 0{,}25$ theo `Limits.scaled`: $v \times k$, $a \times k^2$, $j \times k^3$.

| | J1 | J2 | J3 | J4 |
|---|---|---|---|---|
| $v$ gốc (°/s) | 60 | 45 | 60 | 30 |
| $v \times 0{,}25$ | **15** | **11,25** | **15** | **7,5** |
| $a$ gốc (°/s²) | 120 | 90 | 120 | 40 |
| $a \times 0{,}0625$ | 7,5 | 5,625 | 7,5 | 2,5 |
| $j$ gốc (°/s³) | 1200 | 900 | 1200 | 200 |
| $j \times 0{,}015625$ | 18,75 | 14,06 | 18,75 | 3,125 |

**Nguồn các số $v$, $a$, $j$ gốc:** là số đặt tay trong `config.ini [motion_limits]` (`v_max_deg_s`, `a_max_deg_s2`, `j_max_deg_s3`), không tính ra. Chú thích trong file ghi đây là "giá trị khởi đầu an toàn, tinh chỉnh sau khi đo rung thật". Giá trị $a$ và $j$ chọn theo quy tắc

$$T_j = \frac{a}{j} \ge \frac{1}{f_{\text{rung}}}$$

J1–J3: $T_j = 0{,}1$ s ứng với $f_{\text{rung}} \approx 10$ Hz; J4: $T_j = 0{,}2$ s ứng với $\approx 5$ Hz. Cả hai tần số này đều là **ước tính**, chưa đo.

**Vì sao $v \times k$, $a \times k^2$, $j \times k^3$ (`Limits.scaled`).** Override $k$ là hệ số **kéo giãn thời gian**: quỹ đạo giữ nguyên hình dạng nhưng chạy chậm đi $k$ lần, tức

$$q'(t) = q(kt), \qquad T' = \frac{T}{k}$$

Mỗi lần đạo hàm theo $t$, quy tắc đạo hàm hàm hợp nhân thêm một thừa số $k$:

| Đại lượng | Công thức | Hệ số |
|---|---|---|
| Vận tốc | $\dot q'(t) = k\,\dot q(kt)$ | $k$ |
| Gia tốc | $\ddot q'(t) = k^2\,\ddot q(kt)$ | $k^2$ |
| Jerk | $\dddot q'(t) = k^3\,\dddot q(kt)$ | $k^3$ |

Nên trần của quỹ đạo gốc $(v, a, j)$ trở thành $(kv,\ k^2 a,\ k^3 j)$ khi chạy với override $k$. Nếu chỉ nhân $k$ cho cả ba thì quỹ đạo vẫn chậm hơn nhưng **không còn giống hình dạng cũ**. Hệ quả thực tế: lực quán tính tỉ lệ với $a$ nên ở $k = 0{,}25$ giảm $1/k^2 = 16$ lần (không phải 4 lần), jerk giảm $1/k^3 = 64$ lần. Đây là lý do bậc A và B dùng override thấp mà rung giảm rất mạnh. Chứng minh là toán thuần (đã đối chiếu với code `scaled`); các con số 16 và 64 suy ra từ công thức, **chưa đo trên phần cứng**.

#### 6.1.2 Công thức quỹ đạo (`trajectory.SepticProfile`, `trajectory.ptp`)

Mỗi khớp $i$:

$$q_i(t) = q_{0,i} + \Delta q_i \cdot s(x), \qquad x = \frac{t}{T}$$

Cả 4 khớp dùng **chung một hàm $s(x)$**: đa thức bậc 7

$$s(x) = 35x^4 - 84x^5 + 70x^6 - 20x^7$$

thỏa 8 điều kiện: $s(0) = 0$, $s(1) = 1$, và vận tốc, gia tốc, jerk đều bằng 0 ở hai đầu. Các đạo hàm (theo $t$) và giá trị lớn nhất:

| Đại lượng | Công thức | Giá trị lớn nhất (trị tuyệt đối) |
|---|---|---|
| $s(x)$ | $35x^4 - 84x^5 + 70x^6 - 20x^7$ | $1$ |
| $\dot s$ | $\dfrac{140\,x^3(1-x)^3}{T}$ | $\dfrac{2{,}1875}{T}$ (tại $x = 0{,}5$) |
| $\ddot s$ | $\dfrac{420\,x^2(1-x)^2(1-2x)}{T^2}$ | $\dfrac{7{,}5132}{T^2}$ |
| $\dddot s$ | $\dfrac{840\,x(1-x)(1-5x+5x^2)}{T^3}$ | $\dfrac{52{,}5}{T^3}$ (tại $x = 0{,}5$) |

Ở khớp $i$ các giá trị lớn nhất nhân thêm $\lvert\Delta q_i\rvert$:

$$\lvert\dot q_i\rvert_{\max} = \frac{2{,}1875\,\lvert\Delta q_i\rvert}{T}, \qquad \lvert\ddot q_i\rvert_{\max} = \frac{7{,}5132\,\lvert\Delta q_i\rvert}{T^2}, \qquad \lvert\dddot q_i\rvert_{\max} = \frac{52{,}5\,\lvert\Delta q_i\rvert}{T^3}$$

(Đã kiểm: tại $x = 0{,}5$ code cho $s = 0{,}5$; $\dot s\,T = 2{,}1875$; $\ddot s = 0$; $\dddot s\,T^3 = -52{,}5$.)

**Vì sao đây là đa thức bậc 7 duy nhất thỏa 8 điều kiện.** Đạo hàm theo $x$ của $s$ thu gọn được:

$$\frac{ds}{dx} = 140\,x^3(1-x)^3$$

Kiểm tra: $140x^3(1-x)^3 = 140x^3 - 420x^4 + 420x^5 - 140x^6$; tích phân từ 0 ra đúng $35x^4 - 84x^5 + 70x^6 - 20x^7$.

- $\dfrac{ds}{dx}$ có **nghiệm bội 3** tại $x = 0$ và $x = 1$. Nghiệm bội 3 làm $\dot s$, $\ddot s$, $\dddot s$ đều bằng 0 tại đó: đó là **6 điều kiện**.
- Cộng $s(0) = 0$ và $s(1) = 1$ là 2 điều kiện nữa, tổng **8 điều kiện**.
- Hệ số 140 là duy nhất vì $\displaystyle\int_0^1 x^3(1-x)^3\,dx = \frac{3!\,3!}{7!} = \frac{1}{140}$, nên $c \cdot \frac{1}{140} = 1$ buộc $c = 140$.

#### 6.1.3 Chứng minh: 4 khớp cùng bắt đầu, cùng kết thúc, và luôn cùng tiến độ

Công thức của khớp $i$ có $T$ và $s(x)$ **không phụ thuộc $i$**. Do đó:

- **Tại $t = 0$** ($x = 0$): $s(0) = 0$ nên $q_i(0) = q_{0,i}$. Cả 4 khớp ở điểm đầu của mình đúng lúc $t = 0$.
- **Tại $t = T$** ($x = 1$): $s(1) = 1$ nên $q_i(T) = q_{0,i} + \Delta q_i = q_{1,i}$. Cả 4 khớp tới điểm cuối của mình đúng lúc $t = T$.
- Kiểm $s(1)$ từ đa thức: $35 - 84 + 70 - 20 = 1$.

**Mạnh hơn:** định nghĩa tiến độ của khớp $i$ là tỉ lệ quãng đường đã đi so với tổng quãng đường của nó:

$$p_i(t) = \frac{q_i(t) - q_{0,i}}{\Delta q_i}$$

Thay công thức quỹ đạo vào tử số:

$$p_i(t) = \frac{q_{0,i} + \Delta q_i\, s(t/T) - q_{0,i}}{\Delta q_i} = \frac{\Delta q_i\, s(t/T)}{\Delta q_i} = s\!\left(\frac{t}{T}\right) \qquad (\Delta q_i \ne 0)$$

Hai số $q_{0,i}$ triệt tiêu nhau, thừa số $\Delta q_i$ ở tử và mẫu giản ước. Vế phải chỉ chứa $t$, $T$ và $s$ (đều chung cho mọi khớp) nên kết quả **không còn chỉ số $i$**:

$$p_1(t) = p_2(t) = p_3(t) = p_4(t) = s\!\left(\frac{t}{T}\right)$$

**Ví dụ số** ở $t = T/4$ ($x = 0{,}25$, $s = 0{,}0706$ chạy ra từ `SepticProfile`):

| Khớp | $q_0$ | $\Delta q$ | $q(t) = q_0 + \Delta q \cdot 0{,}0706$ | Tiến độ $(q - q_0)/\Delta q$ |
|---|---|---|---|---|
| J1 | 0° | 30° | 2,118° | 2,118 / 30 = **0,0706** |
| J2 | 0° | −20° | −1,412° | −1,412 / −20 = **0,0706** |
| J3 | 0° | 20° | 1,412° | 1,412 / 20 = **0,0706** |
| J4 | 0° | 10° | 0,706° | 0,706 / 10 = **0,0706** |

Góc của 4 khớp khác nhau, nhưng mỗi khớp đều đã đi được 7,06 % quãng đường của riêng nó.

**Số đo thực** (đã chạy ngoại tuyến): điểm cuối $q = (30, -20, 20, 10)°$ đúng bằng $q_1$, hàng đầu $q = 0$; hàm `sync_error` của planner so tiến độ các khớp ở **mọi** mẫu cho kết quả $0{,}0$ (ngưỡng báo lỗi $10^{-6}$), `problems = []`.

**Giới hạn của kết luận (đừng hiểu rộng hơn):**
- Chỉ áp dụng cho **PTP trong không gian khớp** (`tj.ptp` / `ptp_q`). Với đường thẳng hoặc cung tròn của mũi dao (`tj.cartesian`), các khớp đi theo IK từng mẫu, **không** theo cùng một $s(x)$ nên không đồng bộ theo cách này.
- Đây là **quỹ đạo lệnh (tham chiếu)**. Nó chưa chứng minh motor thật đi đúng sát lệnh: servo có độ trễ bám, chưa đo trên phần cứng.
- Khi đổi sang xung, mỗi khớp lệch tối đa $0{,}5$ xung do làm tròn: đó là sai số lượng tử hóa, không phải lệch thời gian.
- Ở đoạn cuối gửi QD75, cả 4 trục nhận đích trong một lệnh nội suy 4 trục nên đến đích cùng lúc theo thiết kế của QD75: đây là suy luận từ cách dùng `Pr.20 = 1`, **chưa kiểm trên thiết bị**.

#### 6.1.4 Các khớp còn lại "tỉ lệ theo" tỉ lệ gì

Vì chung $s(x)$, tại mọi thời điểm

$$\frac{q_i - q_{0,i}}{q_j - q_{0,j}} = \frac{\Delta q_i}{\Delta q_j}$$

tức tỉ lệ **quãng đường góc của từng khớp**. Ở ví dụ: $\Delta q = 30 : -20 : 20 : 10 = \mathbf{3 : -2 : 2 : 1}$; vận tốc đỉnh đo được $11{,}893 : -7{,}929 : 7{,}929 : 3{,}964$ cũng đúng $3 : -2 : 2 : 1$. Mọi khớp xuất phát và về đích cùng lúc, đường đi trong không gian khớp là **đường thẳng**. Tỉ lệ góc giữa các khớp **không đổi suốt chuyển động** ($q_2/q_1 = -20/30$, $q_3/q_1 = 20/30$, $q_4/q_1 = 10/30$).

#### 6.1.5 T = 5,518 s tính ra sao

Khớp $i$ không vượt trần khi:

$$\frac{2{,}1875\,\lvert\Delta q_i\rvert}{T} \le v_i, \qquad \frac{7{,}5132\,\lvert\Delta q_i\rvert}{T^2} \le a_i, \qquad \frac{52{,}5\,\lvert\Delta q_i\rvert}{T^3} \le j_i$$

Code (`tj.ptp`) lấy hệ số chặt nhất qua mọi khớp rồi chọn $T$ lớn nhất trong ba ràng buộc:

$$s_v = \min_i \frac{v_i}{\lvert\Delta q_i\rvert}, \quad s_a = \min_i \frac{a_i}{\lvert\Delta q_i\rvert}, \quad s_j = \min_i \frac{j_i}{\lvert\Delta q_i\rvert}$$

$$T = \max\!\left(\frac{2{,}1875}{s_v},\ \sqrt{\frac{7{,}5132}{s_a}},\ \sqrt[3]{\frac{52{,}5}{s_j}}\right)$$

Với trần đã nhân override 0,25 (đơn vị 1/s, 1/s², 1/s³):

| | J1 | J2 | J3 | J4 | nhỏ nhất |
|---|---|---|---|---|---|
| $v_i / \lvert\Delta q_i\rvert$ | 15/30 = 0,5 | 11,25/20 = 0,5625 | 15/20 = 0,75 | 7,5/10 = 0,75 | **0,5** (J1) |
| $a_i / \lvert\Delta q_i\rvert$ | 7,5/30 = 0,25 | 5,625/20 = 0,281 | 7,5/20 = 0,375 | 2,5/10 = 0,25 | **0,25** (J1, J4) |
| $j_i / \lvert\Delta q_i\rvert$ | 18,75/30 = 0,625 | 14,06/20 = 0,703 | 18,75/20 = 0,9375 | 3,125/10 = 0,3125 | **0,3125** (J4) |

| Ràng buộc | Công thức | $T$ ứng viên |
|---|---|---|
| Vận tốc | $2{,}1875 / 0{,}5$ | 4,375 s |
| Gia tốc | $\sqrt{7{,}5132 / 0{,}25}$ | 5,482 s |
| **Jerk** | $\sqrt[3]{52{,}5 / 0{,}3125} = \sqrt[3]{168}$ | **5,5178 s** |

$T = \max = 5{,}5178$ s: ràng buộc quyết định là **jerk của J4** (không phải "khớp chậm nhất" nói chung; J1 là khớp đi nhiều nhất nhưng không bị siết). Kiểm lại: jerk đỉnh đo của J4 là $3{,}12499$ °/s³ = 100 % trần; gia tốc đỉnh của J1 và J4 = 98,7 % trần.

Planner còn hai điều kiện có thể kéo dài $T$, **đều không kích hoạt** ở ví dụ này:
- **Chống rung** $T \ge N / f_{\min}$: $D = 151{,}1$ mm, $N = 9{,}12$, $f_{\min} = 3$ Hz, nên $T_{\text{rob}} = 9{,}12/3 = 3{,}04$ s $< 5{,}518$ s.
- **Trần tốc độ mũi dao:** đỉnh mũi dao $60{,}9$ mm/s $\le 250 \times 0{,}25 = 62{,}5$ mm/s.

#### 6.1.6 2760 mẫu, mẫu 2 ms là gì

Code: `t = linspace(0, T, ceil(T/dt) + 1)` với $\Delta t = 0{,}002$ s:

$$n = \left\lceil \frac{T}{\Delta t} \right\rceil + 1 = \lceil 2758{,}92 \rceil + 1 = 2759 + 1 = 2760$$

(2759 khoảng, gồm cả hai đầu). Khoảng cách thực là $T/2759 = 1{,}99994$ ms (nhỏ hơn 2 ms một chút để mẫu cuối trùng đúng $T$).

**Mẫu ở đây là mẫu của quỹ đạo tham chiếu tính trên PC**: mỗi hàng gồm $t$, $q_1..q_4$, $\dot q$, $\ddot q$, $\dddot q$; không phải lấy mẫu từ PLC hay driver. `segment()` sau đó nội suy các hàng này xuống mốc 50 ms (25 mẫu / đoạn).

**Lý do chọn 2 ms: tài liệu và code không nêu**, chỉ là tham số mặc định `dt = 0.002` của `ptp` / `cartesian` / `trapezoid`. Suy luận (chưa kiểm) là độ phân giải đủ mịn cho đạo hàm số, kiểm tra đường đi và nội suy xuống đoạn 50 ms, không phải ràng buộc phần cứng.

#### 6.1.7 Vận tốc đỉnh thực tế ở đâu

Là $\max\lvert\dot q_i\rvert$ trên 2760 mẫu (`tr.qd`$= \Delta q \cdot \dot s$, đổi rad/s → °/s), đạt tại $x = 0{,}5$, tức $t = T/2 = 2{,}759$ s (đo trên lưới mẫu: 2,758 s):

| Khớp | $2{,}1875\,\lvert\Delta q\rvert / T$ (°/s) | Đo từ mẫu | Trần $v \times 0{,}25$ | Mức dùng |
|---|---|---|---|---|
| J1 | 11,893 | 11,893 | 15 | 79 % |
| J2 | 7,929 | 7,929 | 11,25 | 70 % |
| J3 | 7,929 | 7,929 | 15 | 53 % |
| J4 | 3,964 | 3,964 | 7,5 | 53 % |

Đỉnh $11{,}893$ °/s của J1 chính là 39 640 xung/s ở đoạn 53 của bước 3: $11{,}893 \times 3333{,}3 \approx 39\,644$ xung/s. Mức tin cậy: các số trên đã chạy lại ngoại tuyến với `config.ini` hiện hành; riêng lý do chọn 2 ms là suy luận.

#### 6.1.8 Khi đích cho bằng xyz

Nếu đích cho bằng **xyz** (`P`, `L`) thì có thêm bước IK (`kinematics.ik`) trước khi lập quỹ đạo, và IK có nhiều nghiệm. Ví dụ đã chạy: mũi dao ở gốc $= (142{,}2;\ 159{,}62;\ 363{,}8)$ mm; mũi dao ở đích khớp trên $= (281{,}16;\ 202{,}58;\ 347{,}68)$ mm. Nếu đưa xyz đó cho `planner.ptp`, nó chọn nghiệm **khác**: $q = (30°, -28{,}8°, 40{,}6°, -11{,}9°)$, $T = 6{,}38$ s. Tức đích xyz không đồng nghĩa đích khớp.

### 6.2 Bước 2 – Góc khớp → xung (`robot/drive.py`, `Drive.to_pulse`)

$$\text{xung} = \operatorname{round}\!\left(q_{\text{rad}} \cdot \text{pulses\_per\_rad}\right), \qquad \text{pulses\_per\_deg} = \frac{\text{pulse\_per\_rev} \cdot N}{360}$$

(`config.ini [drive]`: `pulse_per_rev = 10000`, `gear_ratio` $N = 120, 100, 100, 20$.)

| Khớp | Xung / 1° khớp | Góc đích | Xung đích (thứ tự khớp) | 1 xung ≈ |
|---|---|---|---|---|
| J1 | $\dfrac{10000 \cdot 120}{360} = \mathbf{3333{,}33}$ | +30° | **+100 000** | 0,0003° |
| J2 | $\dfrac{10000 \cdot 100}{360} = \mathbf{2777{,}78}$ | −20° | **−55 556** | 0,00036° |
| J3 | **2777,78** | +20° | **+55 556** | 0,00036° |
| J4 | $\dfrac{10000 \cdot 20}{360} = \mathbf{555{,}56}$ | +10° | **+5 556** | 0,0018° |

Ở đây đã cố tình chưa đổi sang thứ tự trục: mảng Python vẫn theo khớp `[J1, J2, J3, J4] = [100000, −55556, 55556, 5556]`.

### 6.3 Bước 3 – Quỹ đạo → 105 đoạn (`plc_link/qd75_trajectory.py`, `segment()` và `_segments()`)

Đầu vào là $q(t)$ gồm 2760 mẫu cách nhau 2 ms. Đầu ra là danh sách đoạn, mỗi đoạn gồm đích tuyệt đối của 4 khớp, tốc độ của **một** khớp chuẩn và thời gian $\Delta t$. Có hai phép biến đổi: **lấy mẫu thưa** (2 ms → 50 ms) rồi **gộp** các khoảng mà khớp chuẩn đi quá ít xung. Kết quả: 111 khoảng nháp → **105 đoạn**.

#### 6.3.1 Các bước thực tế (đã chạy lại đúng hàm này)

| Bước | Việc làm | Giá trị trong ví dụ |
|---|---|---|
| 1 | Chọn bước thời gian $\Delta t_0 = \max\!\left(\Delta t_{\text{seg}},\ T/590\right)$ | $\max(0{,}05;\ 5{,}518/590 = 0{,}0094) = \mathbf{0{,}05}$ s. Phần $T/590$ chỉ để không vượt 590 đoạn ($T > 29{,}5$ s mới có tác dụng). |
| 2 | Tạo mốc $t_k$ = `arange(0, T, 0.05)` rồi thêm $T$ | $0;\ 0{,}05;\ \dots;\ 5{,}5$ (111 mốc) $+\ 5{,}518$ = **112 mốc, 111 khoảng**. Khoảng cuối chỉ ngắn 0,0178 s. |
| 3 | Nội suy tuyến tính $q$ tại các mốc từ 2760 mẫu, rồi đổi sang xung $p_k = \operatorname{round}\!\big(q(t_k)\cdot \text{xung/rad}\big)$ | `pk` = ma trận $112 \times 4$ xung nguyên, theo thứ tự khớp. |
| 4 | Chọn **trục chuẩn** = khớp có tổng quãng đường xung $\sum_k \lvert \Delta p_k \rvert$ lớn nhất (giải thích ở 6.3.6) | J1 = 100 000; J2 = J3 = 55 556; J4 = 5 556 → **J1** (Axis2). |
| 5 | Duyệt các mốc và **gộp** khoảng mà trục chuẩn dịch $< $ `MIN_REF_PULSE` $= 3$ xung | xem 6.3.2 |
| 6 | Mỗi đoạn lấy tốc độ trục chuẩn, đích tuyệt đối 4 khớp và identifier | $v_{\text{đoạn}} = \operatorname{round}\!\big(\lvert\Delta p_{\text{ref}}\rvert / \Delta t\big)$; đích $= p_k$ tại mốc kết thúc đoạn. |

#### 6.3.2 Gộp mẫu: chỗ làm 111 thành 105

Quy tắc: so mốc hiện tại với **mốc của đoạn đã phát ra gần nhất** (không phải với mốc ngay trước). Nếu khớp chuẩn mới đi được dưới 3 xung thì bỏ qua mốc đó và đi tiếp; thời gian của đoạn là tổng các khoảng đã gộp.

**Đầu chuyển động.** $\Delta p_{J1}$ của 4 khoảng đầu là 0, 0, 2, 4:

| Mốc $t$ (s) | $\Delta p_{J1}$ so với mốc trước | Tích lũy từ đoạn trước | Quyết định |
|---|---|---|---|
| 0,05 | 0 | 0 | $< 3$, bỏ qua |
| 0,10 | 0 | 0 | $< 3$, bỏ qua |
| 0,15 | 2 | 2 | $< 3$, bỏ qua |
| 0,20 | 4 | **6** | $\ge 3$: **tạo đoạn 1**, $\Delta t = 0{,}2$ s, $v = 6/0{,}2 = \mathbf{30}$, đích J1 = 6 |

Đó là lý do đoạn 1 dài 0,2 s (gộp 4 khoảng) và đích của nó là 6 xung.

**Cuối chuyển động.** $\Delta p_{J1}$ của các khoảng cuối là $\dots, 5, 2, 1, 0, 0$:
- Mốc 5,35 có $\Delta = 5$ → tạo đoạn.
- Mốc 5,40 có $\Delta = 2$ → bỏ qua.
- Mốc 5,45 có tích lũy $2 + 1 = 3$ → tạo **đoạn 105**: $\Delta t = 0{,}1$ s, đích J1 = 100 000.
- Các mốc 5,5 và 5,518 có $\Delta = 0$ (robot đã đứng yên ở đúng đích) nên **bỏ luôn**. Vì vậy tổng thời gian các đoạn là 5,45 s, nhỏ hơn $T = 5{,}518$ s.

**Cộng lại:** $111 - 3$ (gộp đầu) $- 1$ (gộp mốc 5,40) $- 2$ (bỏ đuôi) $= \mathbf{105}$ đoạn. Cơ cấu $\Delta t$ thực đo: 103 đoạn $\times$ 0,05 s, một đoạn 0,2 s, một đoạn 0,1 s, tổng $103 \times 0{,}05 + 0{,}2 + 0{,}1 = 5{,}45$ s.

#### 6.3.3 Một số đoạn tiêu biểu

Xung tuyệt đối J1 và $\Delta p$ so với đoạn trước, theo thứ tự khớp **J1, J2, J3, J4**:

| Đoạn | $t$ kết thúc (s) | $\Delta t$ (s) | Tốc độ trục chuẩn (xung/s) | J1 tuyệt đối (xung / °) | $\Delta p$ (J1, J2, J3, J4) | Ghi chú |
|---|---|---|---|---|---|---|
| 1 | 0,20 | 0,20 | 30 | 6 / 0,002° | 6, −3, 3, 0 | gộp 4 mẫu, đang tăng tốc |
| 2 | 0,25 | 0,05 | 140 | 13 | 7, −4, 4, 1 | |
| 5 | 0,40 | 0,05 | 660 | 81 | 33, −18, 18, 1 | |
| 10 | 0,65 | 0,05 | 2 580 | 502 / 0,15° | 129, −72, 72, 7 | |
| 20 | 1,15 | 0,05 | 10 860 | 3 840 / 1,15° | 543, −301, 301, 30 | |
| 30 | 1,65 | 0,05 | 22 760 | 12 478 / 3,74° | 1138, −632, 632, 63 | |
| 40 | 2,15 | 0,05 | 33 700 | 27 002 / 8,10° | 1685, −936, 936, 93 | |
| **53** | **2,80** | 0,05 | **39 640 (đỉnh)** | 51 628 / 15,49° | **1982, −1101, 1101, 110** | giữa chuyển động |
| 66 | 3,45 | 0,05 | 33 100 | 75 742 / 22,72° | 1655, −920, 920, 92 | đang giảm tốc |
| 80 | 4,15 | 0,05 | 17 060 | 93 137 / 27,94° | 853, −474, 474, 47 | |
| 90 | 4,65 | 0,05 | 6 340 | 98 566 / 29,57° | 317, −176, 176, 18 | |
| 100 | 5,15 | 0,05 | 720 | 99 941 | 36, −20, 20, 2 | |
| 105 | 5,45 | 0,10 | 30 | **100 000 / 30,000°** | 3, −2, 2, 1 | đoạn **cuối** |

Kiểm tra bằng tay đoạn 53: $\dfrac{1982\ \text{xung}}{0{,}05\ \text{s}} = \mathbf{39\,640}$ xung/s; tỉ lệ $\dfrac{-1101}{1982} = -0{,}5555 = \dfrac{-55\,556}{100\,000}$ (đúng tỉ lệ đã nêu ở 6.1.4). Đoạn 1 và đoạn 105 cùng có tốc độ $\approx 30$ xung/s: robot **xuất phát và dừng êm** (vận tốc $\approx 0$ ở hai đầu).

#### 6.3.4 Tại sao thiết kế như vậy

- **Gộp theo ngưỡng 3 xung.** Code ghi lý do là tránh "chia cho 0 / làm tròn tốc độ". Ở đầu chuyển động J1 chỉ nhích 0–4 xung mỗi 50 ms nên tốc độ bị làm tròn rất thô (ví dụ $\Delta p = 2$ xung ra 40 xung/s, sai số làm tròn lớn so với giá trị). Gộp thì $\Delta p$ lớn hơn, tốc độ chính xác hơn.
- **Đích tuyệt đối, không cộng dồn.** Đích mỗi đoạn tính trực tiếp từ $q$ tại mốc đó, nên sai số làm tròn mỗi đoạn tối đa $0{,}5$ xung và **không tích lũy**. Đoạn cuối dừng đúng $100\,000 / -55\,556 / 55\,556 / 5\,556$.
- **Tốc độ trong đoạn là tốc độ trung bình** của khoảng đó $\lvert\Delta p\rvert / \Delta t$, không phải tức thời. Giữa hai đoạn tốc độ nhảy bậc, nên `check_segments` kiểm bước đổi tốc (bước 4).
- **Identifier.** Mọi đoạn trừ đoạn cuối là `0x1A53` (nối tiếp), đoạn cuối `0x1A50` (kết thúc). Đã kiểm trên 105 đoạn.
- **Trục chuẩn khớp với `Pr.20 = 1`.** QD75 chỉ nhận **một** tốc độ (của trục chuẩn) khi nội suy 4 trục, rồi tự tính tốc độ ba trục kia theo tỉ lệ quãng đường. Chọn khớp đi nhiều nhất làm trục chuẩn cũng làm tốc độ này tròn chính xác nhất. Ý thứ hai là **suy luận**, code không ghi lý do.

#### 6.3.5 Các lối rẽ ít gặp (chưa kích hoạt ở ví dụ này)

- Nếu $T/\Delta t_0$ làm số đoạn vượt 590, `segment()` thử $\Delta t_0 \times \{1;\ 1{,}5;\ 2;\ 3;\ 5\}$ cho đến khi vừa.
- Nếu một khớp trục chuẩn không dịch đủ xung, code thử lần lượt các khớp theo quãng đường giảm dần. Nếu cả 4 khớp đều không đủ thì ném lỗi "Không chọn được trục chuẩn".

**Mức tin cậy:** các số trên đều đã chạy lại ngoại tuyến với `config.ini` hiện hành. Chưa tính ở đây: độ lệch hình học do nội suy thẳng giữa các điểm 50 ms (việc đó do bước kiểm `straight_tol_mm` trong `qd75_verify` đảm nhiệm).

#### 6.3.6 "Tốc độ của khớp chuẩn" là gì (`Pr.20 = 1`)

**Khớp chuẩn** (trục chuẩn, *reference axis*) là một khớp được chọn làm đại diện để **đặt tốc độ cho cả đoạn**. Nguồn: `qd75_trajectory.py` (`_segments`, `ref_axis`), `Mitsubishi_Code/QD75D4_Cau_Hinh.md` (dòng về `Pr.20`), `04_P_TRAJ.st`.

**Vấn đề cần giải quyết.** Mỗi đoạn nội suy 4 trục có 4 trục cùng đi tới đích cùng lúc, nhưng QD75 chỉ nhận **một con số tốc độ** cho mỗi đoạn (2 word ở offset 4–5 của 16 word), không nhận 4 tốc độ riêng. Con số đó được hiểu theo `Pr.20`:

| `Pr.20` | Ý nghĩa của con số tốc độ | Kết quả với nội suy 4 trục |
|---|---|---|
| 0 (mặc định) | tốc độ tổng hợp (độ dài vector chuyển động, mọi trục cộng lại) | QD75 báo **lỗi 523 khi start** (theo `QD75D4_Cau_Hinh.md`) |
| **1** (dùng ở đây) | tốc độ của **trục chuẩn** | chạy được |

Với `Pr.20 = 1` ta nói cho QD75: "trục $r$ chạy với tốc độ $V_r$ xung/s". Ba trục còn lại QD75 **tự tính** theo tỉ lệ quãng đường.

**Công thức.** Gọi $\Delta p_i$ là số xung trục $i$ phải đi trong đoạn đó, $r$ là chỉ số trục chuẩn. PC ghi tốc độ của trục chuẩn:

$$V_r = \frac{\lvert\Delta p_r\rvert}{\Delta t}$$

QD75 tính tốc độ các trục còn lại, tỉ lệ với quãng đường:

$$V_i = V_r \cdot \frac{\lvert\Delta p_i\rvert}{\lvert\Delta p_r\rvert}$$

nên cả 4 trục cùng đi xong sau $\Delta t = \lvert\Delta p_i\rvert / V_i$ (cùng một giá trị với mọi $i$).

**Ví dụ số: đoạn 53** ($\Delta t = 0{,}05$ s, $\Delta p = (1982,\ -1101,\ 1101,\ 110)$ xung cho J1..J4; khớp chuẩn là J1 = Axis2 vì đi nhiều nhất):

| Khớp (trục) | $\lvert\Delta p\rvert$ | Ai đặt | Tốc độ |
|---|---|---|---|
| **J1 (Axis2) = chuẩn** | 1982 | **PC ghi vào bảng tạm** | $1982 / 0{,}05 = \mathbf{39\,640}$ xung/s |
| J2 (Axis1) | 1101 | QD75 tự tính | $39\,640 \times \frac{1101}{1982} = 22\,020$ xung/s |
| J3 (Axis4) | 1101 | QD75 tự tính | $22\,020$ xung/s |
| J4 (Axis3) | 110 | QD75 tự tính | $39\,640 \times \frac{110}{1982} = 2\,200$ xung/s |

Trong 16 word của đoạn này chỉ có **một** con số tốc độ (39 640); ba con số còn lại không được ghi ở đâu cả.

**Tại sao chọn khớp đi nhiều nhất.**
- `segment()` lấy khớp có tổng quãng đường xung lớn nhất (ví dụ: J1, 100 000 xung); nếu khớp đó không dịch đủ `MIN_REF_PULSE` xung ở mọi đoạn thì thử khớp kế tiếp theo thứ tự giảm dần.
- Khớp đi nhiều xung nhất cho tốc độ làm tròn chính xác nhất: nếu chọn khớp đi ít (J4 chỉ 1–2 xung mỗi đoạn) thì tốc độ bị làm tròn thô và các trục kia nhân theo tỉ lệ cũng sai theo. Đây là **suy luận**; code không ghi lý do này.
- Chỉ có **một trục chuẩn cho cả chuyển động**, không đổi giữa các đoạn: `ref_axis(segs)` lấy từ đoạn đầu và `D327` chỉ ghi một giá trị.

**Trục chuẩn còn làm gì khác.**
- **Nhận dữ liệu riêng:** theo `04_P_TRAJ.st`, chỉ trục chuẩn nhận identifier và tốc độ (6 word `G…000–005`); ba trục kia chỉ nhận đích (2 word mỗi trục).
- **Là trục được start:** khi RUN, PLC đặt `Cd.3` của trục chuẩn (`G1600 := 1` cho Axis2), không phải 4 trục; `D327` cho PLC biết trục nào.
- **Kiểm `Pr.8` vẫn phải làm cho cả 4 trục**, không chỉ trục chuẩn: trục đối tác có thể chạy **nhanh hơn** tốc độ đặt (khi đoạn của nó đi nhiều xung hơn khớp chuẩn), nên `check_segments` kiểm tốc độ từng trục so với `Pr.8` của chính nó, và chặn gửi nếu vượt.

**Hai điều dễ nhầm.**
- Tốc độ chuẩn **không phải** tốc độ mũi dao hay tốc độ của cả cánh tay: chỉ là tốc độ xung/s của riêng một trục động cơ (ở đây J1).
- Nó cùng một đại lượng với vận tốc đỉnh ở 6.1.7 nhưng khác đơn vị: $11{,}893\ ^\circ\!/\text{s} \times 3333{,}3\ \text{xung}/^\circ \approx 39\,644$ xung/s. Con số 39 640 là dạng xung/s của 11,89 °/s, đã làm tròn theo từng đoạn 50 ms.

**Mức tin cậy.** Đã đọc: công thức trong code, `QD75D4_Cau_Hinh.md`, `04_P_TRAJ.st`. Đã chạy: các số của đoạn 53. **Chưa kiểm trên thiết bị:** `Pr.20 = 1` và lỗi 523 đúng như tài liệu viết (CLAUDE.md mục 2).

### 6.4 Bước 4 – Kiểm tra trước khi gửi (`check_segments()`)

Kết quả của ví dụ này: **không có cảnh báo**. Số đo:

| Phép kiểm | Giá trị đo | Giới hạn | Đạt |
|---|---|---|---|
| Số đoạn | 105 | $\le 590$ | ✔ |
| Tốc độ J1 / J2 / J3 / J4 (xung/s) | 39 640 / 22 020 / 22 020 / 2 200 | Pr.8 = 60 000 / 37 500 / 50 000 / 5 000 (`speed_limit_pps`, bậc B) | ✔ (66 % / 59 % / 44 % / 44 %) |
| Bước đổi tốc lớn nhất giữa 2 đoạn | $t_{tr} = \dfrac{\Delta v_{\max}}{V_{\text{Pr.8, ref}}} \cdot \text{ACC1} \approx 0{,}021$ s | $t_{tr} \le \Delta t$ (0,05 s), với $\text{ACC1} = 1000$ ms cho 0 → Pr.8 | ✔ |
| Điện tử gear QD75 | $\dfrac{\text{Pr.2}}{\text{Pr.3} \cdot \text{Pr.4}} = 1$ | $= 1$ | ✔ |

Nếu một dòng không đạt thì `Link.run_move` ném `JobError("Khong gui vi: ...")` và **không ghi gì xuống PLC**.

### 6.5 Bước 5 – Mã hoá 16 word / đoạn, **đổi sang thứ tự trục** (`stage_words()`)

Từ đây mới đổi thứ tự `[J1, J2, J3, J4]` → `[Axis1, Axis2, Axis3, Axis4] = [J2, J1, J4, J3]` (`drive.axis_order`, `qd75_axis = 2, 1, 4, 3`). Số 32 bit tách thành 2 word có dấu (thấp rồi cao).

| Word | Nội dung | Đoạn 1 | Đoạn 105 (cuối) |
|---|---|---|---|
| 0 | identifier | **6739 = 0x1A53** (pattern nối tiếp) | **6736 = 0x1A50** (pattern kết thúc) |
| 1–3 | 0 | 0, 0, 0 | 0, 0, 0 |
| 4–5 | tốc độ trục chuẩn (xung/s) | 30, 0 | 30, 0 |
| 6–7 | đích **Axis1 = J2** | −3, −1 (= −3) | 9980, −1 (= −55 556) |
| 8–9 | đích **Axis2 = J1** | 6, 0 (= 6) | −31072, 1 (= 100 000) |
| 10–11 | đích **Axis3 = J4** | 0, 0 | 5556, 0 (= 5 556) |
| 12–13 | đích **Axis4 = J3** | 3, 0 (= 3) | −9980, 0 (= 55 556) |
| 14–15 | đệm | 0, 0 | 0, 0 |

Ghép hai word có dấu 16 bit (thấp $w_L$, cao $w_H$) thành số 32 bit: $x = w_H \cdot 65\,536 + (w_L \bmod 65\,536)$. Đọc ngược đoạn 105:

- Axis2: $w_L = -31072$, $w_H = 1$: $x = 1 \cdot 65\,536 + (65\,536 - 31\,072) = 65\,536 + 34\,464 = \mathbf{100\,000}$ ✔
- Axis1: $w_L = 9980$, $w_H = -1$: $x = -65\,536 + 9\,980 = \mathbf{-55\,556}$ ✔

Một đoạn có tốc độ $39\,640$ (đoạn 53) được ghi thành word thấp $-25\,896$ ($= 39\,640 - 65\,536$), word cao $0$.

Mã identifier **chưa kiểm trên thiết bị** (xem CLAUDE.md mục 2); ở đây chỉ nêu giá trị `qd75_trajectory.identifier()` sinh ra.

### 6.6 Bước 6 – PC ghi xuống PLC (`plc_link/plc_job.py`, `Link.load` / `Link.run_move`)

Toàn bộ qua MC protocol 3E (`pymcprotocol`), tối đa 960 word / lệnh ghi:

| # | Ghi vào | Giá trị trong ví dụ | Ý nghĩa |
|---|---|---|---|
| 1 | `D1000..D1959` | 960 word đầu (60 đoạn) | bảng tạm, đoạn 1..60 |
| 2 | `D1960..D2679` | 720 word còn lại (45 đoạn) | đoạn 61..105; tổng $105 \times 16 = \mathbf{1680}$ word |
| 3 | `D300` | **105** | số đoạn |
| 4 | `D327` | **2** | trục chuẩn = Axis2 |
| 5 | `D328` | **101** | thời gian chạy tối đa 10,1 s: $\left\lceil (5{,}45 \times 1{,}3 + 3) \times 10 \right\rceil = 101$ (đơn vị 0,1 s) |
| 6 | `D340..D347`, `D348` | 0 ×8, 50 | vị trí đầu mong đợi (4 trục, xung) = 0 vì xuất phát từ gốc; dung sai 50 xung |
| 7 | `D320, D321` = `1, seq` | LOAD | **một lệnh MC ghi cả hai** để PLC không thấy mã cũ với số thứ tự mới |
| – | đợi `D210 = 1` | | PLC đã chép xong |
| 8 | `D320, D321` = `2, seq+1` | RUN | |

Trong lúc chờ, PC ghi `D330` (heartbeat) ≥ mỗi 0,5 s; mất heartbeat thì PLC chặn RUN mới.

### 6.7 Bước 7 – PLC chép vào bộ nhớ đệm QD75 (`Mitsubishi_Code/st/04_P_TRAJ.st`, **đã đọc**; chạy thật trên PLC **chưa kiểm**)

- Khi LOAD được chấp nhận (M201 ∧ M209): `D210 := 0`, `M210 := TRUE`. Mỗi chu kỳ quét chép tối đa **50 đoạn** (`D333 := D300 − D332`, kẹp ≤ 50) từ `D1000 + 16k` sang positioning data No.`k+1`. Với 105 đoạn: chu kỳ 1 chép 50, chu kỳ 2 chép 50, chu kỳ 3 chép 5 → `D332 = 105 ≥ D300` → **`D210 := 1`**.
- Địa chỉ đệm của đoạn thứ $n$ ($n = 1..105$) của trục $k$: $G = 2000 + 6000\,(k-1) + 10\,(n-1)$. Ví dụ Axis2 ($k = 2$), đoạn 105: $2000 + 6000 + 10 \cdot 104 = 9040$.

| Trục | Nhận gì | Đoạn 1 | Đoạn 105 |
|---|---|---|---|
| Axis1 (J2) | đích (2 word) | G2006–G2007 | G3046–G3047 |
| **Axis2 (J1, trục chuẩn)** | identifier + tốc độ (6 word, G…000–005) và đích (2 word, G…006–007) | G8000–G8007 | G9040–G9047 |
| Axis3 (J4) | đích | G14006–G14007 | G15046–G15047 |
| Axis4 (J3) | đích | G20006–G20007 | G21046–G21047 |

  Chỉ **trục chuẩn** nhận identifier và tốc độ (vì `Pr.20 = 1`); 3 trục còn lại chỉ nhận địa chỉ đích.
- Dùng gán từng word trong vòng `FOR` (không dùng `BMOV`/`DMOV`, xem mục 5).
- Khi RUN được chấp nhận (M202 ∧ M209) và `D327 = 2`: **`U0A\G1600 := 1`** (Cd.3 trục 2 = bắt đầu từ No.1), `M46 := TRUE` (yêu cầu start), `D210 := 2`. Khối `07_P_OUT.st` đưa M46 ra chân Y start của Axis2 (số chân Y cụ thể: **chưa có** trong dự án, xem docs/06).

### 6.8 Bước 8 – QD75 → driver → motor → khớp (suy ra từ cấu hình; **chưa đo trên phần cứng cho đúng chuyển động này**)

QD75 nội suy tuyến tính 4 trục theo thứ tự No.1 → No.105 **không dừng** giữa các đoạn (pattern nối tiếp), rồi dừng ở No.105 (pattern kết thúc). Lấy **đoạn 53 (đỉnh tốc độ, t = 2,80 s)**:

**PC (trục chuẩn, ghi vào G8004–G8005):**

$$f_{\text{ref}} = \frac{\Delta p_{J1}}{\Delta t} = \frac{1982}{0{,}05} = 39\,640 \ \text{xung/s}$$

**QD75 (`Pr.20 = 1`)** tự tính 3 trục còn lại theo tỉ lệ quãng đường:

$$f_{J2} = 39\,640 \cdot \frac{1101}{1982} = 22\,020 \ \text{xung/s}, \qquad f_{J3} = 22\,020 \ \text{xung/s}, \qquad f_{J4} = 2\,200 \ \text{xung/s}$$

**Driver** (`PA05` = 10 000 xung/vòng motor), J1:

$$n_{\text{motor}} = \frac{f}{\text{PA05}} = \frac{39\,640}{10\,000} = 3{,}964 \ \text{vòng/s} = 237{,}8 \ \text{vòng/phút}$$

**Hộp số** 1:120, J1:

$$\dot q_{J1} = \frac{n_{\text{motor}}}{N} \cdot 360 = \frac{3{,}964}{120} \cdot 360 = 11{,}89 \ ^\circ\!/\text{s}$$

| Khớp (trục QD75) | Xung/s ra driver | Vòng/phút motor | Tốc độ khớp (°/s) | % Pr.8 | % tốc độ định mức (3000 v/p) |
|---|---|---|---|---|---|
| J1 (Axis2) | 39 640 | 237,8 | 11,89 | 66 % | 7,9 % |
| J2 (Axis1) | 22 020 | −132,1 | −7,93 | 59 % | 4,4 % |
| J3 (Axis4) | 22 020 | +132,1 | 7,93 | 44 % | 4,4 % |
| J4 (Axis3) | 2 200 | 13,2 | 3,96 | 44 % | 0,4 % |

(Dấu − là chiều ngược: J2 đi về phía q2 âm.) Motor chỉ chạy ở **≤ 8 % tốc độ định mức** và ≤ 66 % Pr.8: bậc B / override 0,25 rất dè dặt.

**Vị trí cuối:** Axis2 (J1) phát đủ $100\,000$ xung. Số vòng motor $= \dfrac{100\,000}{10\,000} = 10$; số vòng khớp $= \dfrac{10}{120} = 0{,}0833$, tức $0{,}0833 \times 360° = 30°$.

### 6.9 Bước 9 – Kết thúc và đối chiếu (`P_TRAJ`, `Link.run_move`)

- BUSY của các trục tắt, không có lỗi → **`D210 := 3`**. PC đọc `D210..D227` bằng một lệnh.
- Vị trí đọc về là **thứ tự trục**: Md.20 = `D220..D227` = Axis1..4 = `[−55 556, 100 000, 5 556, 55 556]`. PC đổi lại thứ tự khớp: `[J1, J2, J3, J4] = [100 000, −55 556, 55 556, 5 556]`.
- So với xung đích của đoạn cuối: sai lệch **0 xung** (ngưỡng báo lỗi: $> 2$ xung → `JobError`).
- Thời gian: kế hoạch 5,45 s (chia đoạn) / 5,52 s (quỹ đạo); PLC giả đo **5,31 s**. QD75 giả là hình thang chứ không phải S-curve, nên **hình học đáng tin, thời gian lệch** (xem CLAUDE.md mục 6).

### 6.10 Ai tính cái gì, ở file nào

| Bước | File / hàm | Vào → ra | Giá trị trong ví dụ |
|---|---|---|---|
| Đích, rào an toàn | `robot/planner.py` `ptp_q` / `ptp` / `line`, `robot/workspace.py`, `config.ini [soft_limits] [generation_limits]` | điểm → hợp lệ? | `problems = []` |
| Quỹ đạo | `robot/trajectory.py` | q đầu, q cuối, giới hạn × override → q(t) | 2760 mẫu, T = 5,518 s |
| Góc → xung | `robot/drive.py` `to_pulse` | rad → xung nguyên | 100 000 / −55 556 / 55 556 / 5 556 |
| Chia đoạn | `plc_link/qd75_trajectory.py` `segment` | q(t) → 105 đoạn | trục chuẩn Axis2, đỉnh 39 640 xung/s |
| Kiểm | `check_segments` | đoạn → thông điệp lỗi | rỗng |
| Mã hoá | `stage_words` | đoạn → 1680 word | đoạn 1 = `[6739,0,0,0,30,0,−3,−1,6,0,0,0,3,0,0,0]` |
| Giao thức | `plc_link/plc_job.py` `Link` | ghi D1000.., D300, D327, D328, D340.., LOAD, RUN | 2 lệnh ghi bảng + 4 lệnh ghi tham số (D300, D327, D328, D340..) + 2 lệnh D320 (LOAD, RUN) |
| Chép đệm | `Mitsubishi_Code/st/04_P_TRAJ.st` | D1000.. → G…(No.1..105) | 3 chu kỳ quét |
| Nội suy, phát xung | QD75D4 (cấu hình `QD75D4_Cau_Hinh.md`) | positioning data → xung 4 trục | 39 640 / 22 020 / 22 020 / 2 200 xung/s |
| Servo, hộp số | driver (PA05 = 10000) + hộp số 120/100/100/20 | xung → vòng motor → góc khớp | 237,8 v/p ↔ 11,89 °/s (J1) |

### 6.11 Mức tin cậy của mục này

- **Đã chạy (2026-11-27):** bước 1 – 5 và 9 phía PC (số đoạn, tốc độ, word, xung, kết quả `ptp_list.py` ở trên) và toàn bộ chuỗi trên **PLC giả** chạy ST thật (`il_sim` / `st_sim`).
- **Đã đọc code:** bước 6 (`plc_job.py`) và bước 7 (`04_P_TRAJ.st`); địa chỉ đệm theo công thức `2000 + 6000(k−1) + 10(n−1)` đã tính tay.
- **Suy luận từ cấu hình, chưa đo cho đúng chuyển động này:** bước 8 (vòng/phút motor, % Pr.8). Các phép tính quy đổi lấy từ `config.ini`, nhưng Pr.xx thực trong QD75 và PA05 thực trong driver phải kiểm bằng GX Works2 / MR Configurator2 (xem [`config.ini`](../PC_Code/config.ini) cuối `[drive]`).
- **Chưa kiểm trên thiết bị:** mã identifier, `Pr.20 = 1` / lỗi 523, địa chỉ Md.44, chân Y start thật (CLAUDE.md mục 2).
- Đích `(30, −20, 20, 10)°` chỉ là ví dụ: đã chọn để lọt rào bậc B. Chạy thật phải theo [LENH_CHAY_THAT.md](../PC_Code/plc_link/LENH_CHAY_THAT.md) và `--confirm-home`.

---

## 7. Luồng thực thi theo thời gian: PC nạp đoạn → vòng quét PLC → QD75 chạy từng đoạn

Mục này giải thích **theo thứ tự thời gian** điều gì xảy ra sau khi PC đã tính xong các đoạn ở mục 6. Dùng lại đúng ví dụ đó: 105 đoạn, tổng khoảng 5,45 s, trục chuẩn Axis2 (J1). Công thức chi tiết nằm ở mục 6; ở đây tập trung vào **ai làm gì, lúc nào, theo đồng hồ nào**.

### 7.1 Hình dung nhanh bằng một ẩn dụ

| Vai | Ẩn dụ | Thực tế |
|---|---|---|
| **PC** | người soạn bản nhạc | tính 105 "nốt" (đoạn): mỗi nốt ghi "đi tới vị trí nào (4 trục) và nhanh bao nhiêu" |
| **PLC** | người chép nhạc kiêm gác cổng | chép bản nhạc từ "giấy nháp" (`D1000..`) vào "hộp nhạc" (bộ nhớ đệm QD75), **50 nốt mỗi vòng quét**; khi PC bấm RUN thì bấm nút Play (Y start) rồi đứng canh |
| **QD75** | hộp nhạc | tự chơi từ nốt 1 đến nốt 105 theo đồng hồ riêng của nó và phát xung cho 4 driver |

**Điều quan trọng nhất:** toàn bộ 105 đoạn đã nằm **sẵn trong QD75 trước khi start**. Không có chuyện PC hay PLC đưa tiếp từng đoạn theo thời gian thực khi robot đang chạy. Sau khi bấm Play, QD75 tự chạy hết dãy; PLC chỉ **theo dõi** và **dừng khẩn** khi cần.

### 7.2 Ba "đồng hồ" chạy riêng, không đồng bộ với nhau

| Bên | Đồng hồ | Giá trị | Mức tin cậy |
|---|---|---|---|
| **Kế hoạch** | độ dài mỗi đoạn $\Delta t$ | 50 ms (`segment_dt_s`); đây là **thời gian của kế hoạch**, không phải chu kỳ của PLC hay QD75 | đã đọc code |
| **PC** | tính quỹ đạo: không thời gian thực. Lúc chờ PLC: vòng lặp `beat()` + đọc trạng thái mỗi `poll` | $0{,}05$ s (`Link.poll`); heartbeat `D330` phải tăng ít nhất mỗi 0,5 s | đã đọc code |
| **PLC** | chu kỳ quét: chạy 7 khối theo thứ tự `P_IN → P_SAFE → P_CMD → P_TRAJ → P_MANUAL → P_FAULT → P_OUT` rồi lặp | thời gian quét thật của Q10UDEH với bản ST này **chưa đo** (dự án không ghi); PLC giả dùng **10 ms / vòng** (giả định). Xung 0,1 s `M219` dùng cho các bộ đếm | thời gian thật: **chưa có** |
| **QD75** | chu kỳ vận hành, phát xung | $\approx 0{,}88$ ms theo `QD75D4_Cau_Hinh.md` | lấy từ tài liệu, **chưa kiểm** |

Vì vậy các con số "mỗi bao nhiêu mili giây" của PLC và QD75 dưới đây là **thứ tự và tỉ lệ**, không phải thời gian đo trên máy thật.

### 7.3 Giai đoạn A: PC tính ra các đoạn (không cần PLC)

Tóm tắt mục 6 thành một dòng thời gian của PC:

```
điểm đầu/cuối ─► q(t) 2760 mẫu (2 ms) ─► xung nguyên ─► 105 đoạn (50 ms, đã gộp) ─► kiểm tra ─► 1680 word
```

Kết quả đưa xuống PLC gồm: bảng tạm 1680 word (`D1000..D2679`), số đoạn `D300 = 105`, trục chuẩn `D327 = 2`, thời gian tối đa `D328 = 101` (10,1 s), vị trí đầu mong đợi `D340..D349`. Thời gian PC tính phần này: **chưa đo**.

### 7.4 Giai đoạn B: nạp (LOAD). PC ghi, PLC chép 50 đoạn mỗi vòng quét

**PC ghi** (`Link.load`): 2 lệnh MC ghi bảng tạm (960 + 720 word), 4 lệnh ghi tham số (`D300`, `D327`, `D328`, `D340..`), rồi **một lệnh ghi cả `D320 = 1` (LOAD) và `D321 = số thứ tự`**. Sau đó PC lặp (mỗi 0,05 s) `beat()` và đọc `D210` cho tới khi `D210 = 1`.

**PLC chép** (`04_P_TRAJ.st`). Mỗi vòng quét, nếu đang nạp (`M210`), chép tối đa 50 đoạn:

$$D333 = \min(D300 - D332,\ 50)$$

trong đó `D332` là số đoạn đã chép. Với 105 đoạn:

| Vòng quét | Khối làm việc | Việc xảy ra | `D332` sau vòng | `D210` |
|---|---|---|---|---|
| 0 | (PC ghi) | bảng tạm và tham số nằm trong `D` | 0 | 0 hoặc cũ |
| **1** | `P_CMD` rồi `P_TRAJ` | `P_CMD` thấy `D321 ≠ D322`, kiểm tra điều kiện LOAD, chấp nhận (`M209`), ack `D322 := D321`. `P_TRAJ` **trong cùng vòng**: `D210 := 0`, `M210 := TRUE`, rồi chép **50 đoạn đầu** | 50 | 0 |
| **2** | `P_TRAJ` | chép đoạn 51..100 | 100 | 0 |
| **3** | `P_TRAJ` | chép đoạn 101..105 (5 đoạn) → `D332 ≥ D300` | 105 | **1**, `M210 := FALSE` |

Tức **3 vòng quét** cho 105 đoạn (tối đa 590 đoạn thì cần 12 vòng). Lý do chép từng phần: tránh **watchdog** nếu chép 590 đoạn × 14 word trong một vòng quét (theo `docs/02`).

Mỗi đoạn được chép như sau (đoạn thứ $n$, trục chuẩn $k_r$):

```
bảng tạm  D1000+16(n-1) ... +15    (16 word)
   ├─ 6 word đầu (identifier, tốc độ)  ──► G[2000+6000(kr-1)+10(n-1)] ... +5   (CHỈ trục chuẩn)
   └─ 4 cặp word đích                  ──► đích Axis1, Axis2, Axis3, Axis4       (cả 4 trục)
```

PC phát hiện `D210 = 1` trễ tối đa một chu kỳ poll (≤ 0,05 s), rồi chờ thêm 0,1 s (`sleep(0.1)`) trước khi gửi RUN.

### 7.5 Giai đoạn C: RUN và nhấn Start (diễn ra trong một vòng quét)

**PC** ghi một lệnh `D320 = 2` (RUN), `D321 = số thứ tự mới`. Sau đó PLC làm **theo thứ tự các khối trong cùng một vòng quét**:

```
P_CMD   : D321 ≠ D322 → kiểm tra RUN (an toàn, đã nạp D210=1, đã xác nhận gốc, đúng vị trí đầu, không BUSY, không lỗi)
          → chấp nhận (M209), ack D322 := D321
P_TRAJ  : thấy M202 ∧ M209 và D327 = 2  →  Cd.3 (G1600) := 1     (trục 2 bắt đầu từ positioning data No.1)
                                           M46 := TRUE            (yêu cầu start)
                                           D210 := 2              (đang chạy)
P_OUT   : Y0B1 := M46                                          (đưa ra chân Y start của Axis2)
```

Vì `P_OUT` chạy sau `P_TRAJ` trong cùng vòng quét nên **Cd.3 và Y start được đặt cùng một vòng**. QD75 đọc Y start theo chu kỳ riêng của nó, thấy yêu cầu, rồi bật tín hiệu **start complete** (`X0B1`) và **BUSY** (`X0AD`) và bắt đầu chạy.

Vòng quét sau: `P_OUT` thấy `X0B1` (hoặc lỗi) thì `M46 := FALSE`, **nhả Y start** (start chỉ là một xung, không giữ).

Chỉ **trục chuẩn** được start (trục 2 ở ví dụ). Ba trục còn lại tự chạy theo vì đoạn là nội suy 4 trục.

### 7.6 Giai đoạn D: QD75 chạy các đoạn theo thời gian

#### 7.6.1 Quy tắc chạy

- QD75 chạy **tuần tự No.1 → No.2 → … → No.105**, mỗi mục là một đoạn đã chép ở 7.4.
- **Không dừng ở ranh giới** giữa hai đoạn: đoạn giữa dùng pattern *continuous path* (identifier `0x1A53`); đoạn cuối `0x1A50` mang pattern *kết thúc* nên QD75 giảm tốc về 0 tại đích.
- Mỗi đoạn có **một tốc độ riêng** (tốc độ trục chuẩn, mục 6.3.6). Đổi đoạn thì đổi tốc độ.

#### 7.6.2 Trong một đoạn

Cả 4 trục xuất phát và đến đích của đoạn **cùng lúc**: trục chuẩn chạy ở $V_r = \lvert\Delta p_r\rvert/\Delta t$, các trục khác ở $V_i = V_r \cdot \lvert\Delta p_i\rvert / \lvert\Delta p_r\rvert$ (mục 6.3.6). Thời gian của đoạn:

$$\Delta t_{\text{đoạn}} \approx \frac{\lvert\Delta p_r\rvert}{V_r}$$

Với các đoạn 50 ms, giá trị này đúng bằng 0,05 s (cộng thêm thời gian chuyển tốc ngắn bên dưới).

#### 7.6.3 Giữa hai đoạn: đổi tốc độ

QD75 không nhảy tốc độ tức thời mà tăng/giảm theo thời gian gia tốc số 1 (`Pr.25` / `Pr.28` $= \text{ACC1} = 1000$ ms cho đoạn $0 \to \text{Pr.8}$ trục chuẩn). Thời gian chuyển tốc theo mô hình của dự án (`check_segments`):

$$t_{tr} = \frac{\lvert\Delta V\rvert}{\text{Pr.8}_{\text{ref}}} \cdot \text{ACC1}$$

Ví dụ: đoạn 1 → 2 đổi từ 30 sang 140 xung/s: $t_{tr} = \dfrac{110}{60\,000} \cdot 1\ \text{s} = 0{,}0018$ s. Bước đổi tốc **lớn nhất** của ví dụ là khoảng 1240 xung/s (suy ra từ $t_{tr} = 0{,}0207$ s ở mục 6.4): $\dfrac{1240}{60\,000} \cdot 1\ \text{s} = 0{,}0207$ s, nhỏ hơn 0,05 s. Vì $t_{tr} \le \Delta t$ nên đoạn nào cũng kịp đạt tốc độ của nó trước khi sang đoạn sau. Đó là lý do bước 4 (6.4) chặn gửi nếu $t_{tr} > \Delta t$.

#### 7.6.4 Các đoạn lần lượt chạy theo thời gian (ví dụ thật)

$t = 0$ là lúc QD75 bắt đầu chạy. J1 là trục chuẩn. Cột cuối là số xung phát ra mỗi chu kỳ 0,88 ms của QD75, tính $V \times 0{,}00088$ (suy ra từ tài liệu, **chưa kiểm**).

| Đoạn | Chạy từ → đến (s) | Tốc độ trục chuẩn $V$ (xung/s) | Xung J1 trong đoạn | J1 tích lũy (xung) | Xung / chu kỳ 0,88 ms |
|---|---|---|---|---|---|
| 1 | 0,00 → 0,20 | 30 | 6 | 6 | 0,03 |
| 2 | 0,20 → 0,25 | 140 | 7 | 13 | 0,12 |
| 5 | 0,35 → 0,40 | 660 | 33 | 81 | 0,58 |
| 10 | 0,60 → 0,65 | 2 580 | 129 | 502 | 2,3 |
| 20 | 1,10 → 1,15 | 10 860 | 543 | 3 840 | 9,6 |
| 30 | 1,60 → 1,65 | 22 760 | 1 138 | 12 478 | 20,0 |
| 40 | 2,10 → 2,15 | 33 700 | 1 685 | 27 002 | 29,7 |
| **53** | **2,75 → 2,80** | **39 640 (đỉnh)** | 1 982 | 51 628 | **34,9** |
| 66 | 3,40 → 3,45 | 33 100 | 1 655 | 75 742 | 29,1 |
| 80 | 4,10 → 4,15 | 17 060 | 853 | 93 137 | 15,0 |
| 90 | 4,60 → 4,65 | 6 340 | 317 | 98 566 | 5,6 |
| 100 | 5,10 → 5,15 | 720 | 36 | 99 941 | 0,63 |
| **105** | 5,35 → 5,45 | 30 | 3 | **100 000** | 0,03 |

Đọc bảng này như một đồ thị tốc độ theo thời gian: tăng dần từ 30 lên đỉnh 39 640 xung/s ở giữa (t ≈ 2,8 s), rồi giảm dần về 30. Hình dạng này là đạo hàm của đa thức bậc 7 ở mục 6.1.2 (hình chuông), được "bậc thang hóa" thành 105 đoạn. Ở hai đầu, tốc độ dưới 1 xung mỗi chu kỳ QD75: cách QD75 thật xử lý phần lẻ xung ở tốc độ thấp **chưa kiểm**.

#### 7.6.5 Cuối quỹ đạo

Đến đoạn 105 (identifier `0x1A50`), QD75 đi tới đích rồi giảm tốc về 0 và dừng. Tín hiệu BUSY (`X0AD` với Axis2, hoặc `X0AC..X0AF` cho từng trục) tắt. Mô hình QD75 giả của dự án giảm tốc về 0 theo cùng gia tốc. QD75 thật làm mượt bằng S-curve, nên thời gian lệch vài chục phần trăm so với mô hình (hình học vẫn đáng tin).

### 7.7 PLC làm gì trong lúc QD75 chạy (mỗi vòng quét)

PLC **không đưa thêm dữ liệu** trong lúc chạy; mỗi vòng quét nó chỉ làm các việc theo dõi sau:

| Khối | Việc làm mỗi vòng |
|---|---|
| `P_IN` | chép `Md.20` (vị trí hiện tại) của 4 trục ra `D220..D227` để PC đọc; cập nhật cờ BUSY `M216`, cờ lỗi `M217` |
| `P_SAFE` | tính lại `M100` (an toàn). Nếu mất an toàn: `M100 = 0` |
| `P_TRAJ` | theo dõi BUSY; nếu `M100 = 0` hoặc có lỗi chốt khi đang chạy thì chốt dừng `M108` → `M107` |
| `P_FAULT` | mỗi 0,1 s (`M219`) đếm `D338`; nếu `D338 ≥ D328` (10,1 s trong ví dụ) thì báo quá thời gian `M109` → dừng |
| `P_OUT` | nếu mất an toàn khi đang BUSY thì bật Y stop |

Song song, **PC** mỗi 0,05 s: `beat()` (heartbeat), đọc `D210..D227` một lệnh, đẩy vị trí sang giao diện (UDP). Nó dừng vòng lặp khi `D210 = 3` (xong), hoặc báo lỗi nếu `D210` là 9 hay 0, hoặc quá thời gian PC $= t_{\exp} \times 1{,}3 + 5$ s.

### 7.8 Giai đoạn E: kết thúc

1. QD75 hết BUSY.
2. Vòng quét kế tiếp, `P_IN` cập nhật `M216 = 0`. Trong `P_TRAJ`: $\neg M216 \wedge M218 \wedge (D210 = 2) \wedge \neg M217$ (`M218` nhớ BUSY của vòng trước) → **`D210 := 3`**.
3. PC (trễ tối đa 0,05 s) thấy `D210 = 3`, đọc `Md.20` ở `D220..D227`, đổi về thứ tự khớp và so với đích đoạn cuối. Sai lệch $> 2$ xung là lỗi (`JobError`). Ví dụ: 0 xung.

### 7.9 Dòng thời gian tổng hợp

| Mốc | Ai | Việc | Thời lượng của ví dụ |
|---|---|---|---|
| A | PC | tính quỹ đạo, chia 105 đoạn, kiểm tra, mã hoá 1680 word | chưa đo |
| B1 | PC → PLC | ghi bảng tạm, tham số, lệnh LOAD | 7 lệnh MC (2 + 4 + 1) |
| B2 | PLC | chép 105 đoạn vào QD75 | **3 vòng quét** (50 + 50 + 5) |
| B3 | PC | phát hiện `D210 = 1` rồi chờ 0,1 s | ≤ 0,05 s + 0,1 s |
| C | PC → PLC → QD75 | RUN; `Cd.3`, `M46`, `Y start` trong 1 vòng quét; QD75 bắt đầu | 1 vòng quét + chu kỳ QD75 |
| D | QD75 | chạy No.1 → No.105 | kế hoạch **5,45 s**; PLC giả đo **5,31 s** |
| E1 | PLC | BUSY tắt → `D210 := 3` | 1 vòng quét |
| E2 | PC | phát hiện, đọc `Md.20`, so với đích | ≤ 0,05 s; sai lệch 0 xung |

### 7.10 Hỏi nhanh, đáp nhanh

- **PLC có đưa từng đoạn xuống QD75 theo thời gian khi robot chạy không?** Không. 105 đoạn được chép hết trước khi start (3 vòng quét). Khi chạy, QD75 tự đi hết.
- **Đoạn 50 ms có phải là một vòng quét PLC không?** Không. 50 ms là thời gian của kế hoạch. Vòng quét PLC và chu kỳ QD75 là hai đồng hồ riêng (7.2).
- **Nếu PC dừng giữa chừng (mất heartbeat)?** Theo `docs/02` mục 9: PLC **chạy hết quỹ đạo hiện tại** rồi mới không nhận RUN mới (chủ ý, dừng giữa lỗ khoan dễ gãy mũi).
- **Nếu mất an toàn (E-stop, mở cửa, alarm driver) khi đang chạy?** `M100 = 0` → `M108` → chốt `M107` → Y stop 4 trục, `D210 = 9`.
- **Nếu QD75 báo lỗi trục?** `M217 = 1` → `D210 = 9`, chốt `M126`.
- **Vì sao PC phải kiểm Pr.8 trước khi gửi?** Vì khi chạy, các đoạn đã nằm trong QD75; PLC không có bước nào tính lại tốc độ, nên chặn ngay từ PC (`check_segments`, 6.4).

### 7.11 Mức tin cậy của mục này

- **Đã đọc code:** thứ tự các khối, cách chép 50 đoạn mỗi vòng, `Cd.3`/`M46`/Y start, điều kiện `D210 := 3` (`04_P_TRAJ.st`, `07_P_OUT.st`, `06_P_FAULT.st`), chu kỳ `poll` của PC (`plc_job.py`).
- **Đã chạy:** số liệu các đoạn (mục 6.3) và tổng thời gian 5,31 s trên **PLC giả** chạy ST thật.
- **Suy ra từ công thức:** cột xung mỗi chu kỳ 0,88 ms và $t_{tr}$ giữa các đoạn.
- **Chưa đo trên thiết bị:** thời gian quét thật của PLC, chu kỳ 0,88 ms của QD75, cách QD75 thật chuyển tốc (S-curve) và xử lý tốc độ dưới 1 xung mỗi chu kỳ, trễ thật giữa Y start và BUSY. Con số 3 vòng quét tính theo logic ST, không phải thời gian đo.

---

## 8. Đường thẳng `L`: khác J / P ở đâu và vì sao vẫn "thẳng"

Mục 6 và 7 đi theo đích **J** (góc khớp) và **P** (xyz qua IK rồi PTP khớp). Mục này giải thích đích **L** (đường thẳng của mũi dao, `planner.line`), và so sánh với J / P bằng cùng một ví dụ: từ gốc đến điểm đích $q = (30°, -20°, 20°, 10°)$, mũi dao đi từ $p_0 = (142{,}2;\ 159{,}6;\ 363{,}8)$ mm đến $p_1 = (281{,}2;\ 202{,}6;\ 347{,}7)$ mm, cách nhau $L = 146{,}34$ mm, override 0,25.

### 8.1 Tóm tắt

1. **J / P:** PC vạch một đường **thẳng trong không gian khớp** (nội suy tuyến tính theo góc). Mũi dao vẽ ra đường **cong**.
2. **L:** PC vạch một đường **thẳng trong không gian xyz**, rồi hỏi "tại mỗi điểm trên thước thẳng đó, 4 khớp phải ở góc nào" (IK). Trong không gian khớp, đường đi này **cong nhẹ**.
3. Từ bước đổi sang xung trở đi (mục 6, bước 2 đến 9), **hai loại chạy cùng một quy trình**. Chỉ khác bước 1 (cách tạo $q(t)$) và các số liệu hệ quả.
4. Phép "nội suy tuyến tính trong không gian khớp" **không** xảy ra giữa hai mẫu 2 ms của PC, mà xảy ra trong **QD75**, giữa hai điểm được gửi xuống (mỗi 50 ms trở lên). Với `L`, đó chính là nguồn lệch rất nhỏ khỏi đường thẳng (đo được dưới 0,005 mm).

### 8.2 So sánh dễ hiểu: "thanh trượt" và "thước thẳng"

Hình dung bạn muốn dời đầu bút từ điểm A đến điểm B trên bàn, bằng một cánh tay 4 khớp.

- **J / P là "thanh trượt trong không gian khớp":** bạn bảo mỗi khớp "quay từ góc đầu đến góc cuối, cùng tỉ lệ, cùng lúc". Khớp nào cũng đi được 7 % quãng đường thì cùng lúc đó, 20 % thì cùng lúc đó. Tay cánh tay quay đều theo tỉ lệ cố định, nên **góc khớp** là đường thẳng. Nhưng đầu bút (một hàm phi tuyến của các góc: có $\sin$, $\cos$) lại vẽ ra **đường cong**: ví dụ lệch tới 16 đến 20 mm so với đoạn thẳng AB.
- **L là "thước thẳng trên bàn":** bạn đặt một cây thước nối A và B, rồi ở mỗi điểm trên thước hỏi "để đầu bút đúng ở đây thì 4 khớp phải ở góc nào?" (IK). Đầu bút đi **đúng thước** (lệch dưới 0,005 mm), nhưng 4 khớp phải quay **không đều**: có lúc khớp này nhanh hơn, có lúc chậm hơn.

| Câu hỏi | **J / P** | **L** |
|---|---|---|
| Cái gì đi thẳng? | góc khớp (không gian khớp) | mũi dao (không gian xyz) |
| Mũi dao đi thế nào? | **cong** (ví dụ lệch 16,2 mm / 20,1 mm) | **thẳng** (lệch $\le 0{,}005$ mm) |
| 4 khớp đi thế nào? | cùng tiến độ, cùng lúc tới đích | không đồng bộ: tiến độ lệch nhau tới 0,32 |
| Tính bằng gì? | một công thức: $q = q_0 + \Delta q\, s(t/T)$ | giải IK **ở từng mẫu 2 ms** |
| Vận tốc bị giới hạn bởi | trần khớp (v, a, j từng khớp) và tốc độ mũi dao tối đa 250 mm/s | tốc độ mũi dao 100 mm/s **trước** rồi mới kiểm trần khớp |
| Thời gian ví dụ | 5,52 s (J), 6,38 s (P) | **12,81 s** |
| Có thể thất bại giữa đường? | ít (chỉ IK một lần ở điểm cuối) | có: một điểm trên đường không có nghiệm IK hợp lệ thì báo "IK thất bại" |
| Dùng khi | di chuyển tự do, bay giữa các điểm, mũi dao còn xa phôi | cần thẳng thật: hạ vào lỗ, ăn dao, rút ra |

### 8.3 Cách PC tạo $q(t)$ cho `L` (`planner.line` → `trajectory.cartesian`)

**(1) Đường đi trong xyz.** Với độ dài cung $\sigma \in [0, L]$:

$$p(\sigma) = p_0 + (p_1 - p_0)\,\frac{\sigma}{L}, \qquad L = \lVert p_1 - p_0 \rVert$$

**(2) Chạy dọc đường theo cùng đa thức bậc 7.** Thay vì áp $s$ lên góc khớp, áp lên **quãng đường mũi dao**:

$$\sigma(t) = L \cdot s\!\left(\frac{t}{T}\right), \qquad s(x) = 35x^4 - 84x^5 + 70x^6 - 20x^7$$

**Ý nghĩa:** $\sigma(t)$ là quãng đường mũi dao đã đi dọc đường thẳng tính từ $p_0$ (mm) tại thời điểm $t$; $L$ là tổng độ dài đường; $s(t/T)$ là tỉ lệ quãng đường đã đi (0 → 1), tăng chậm lúc đầu, nhanh ở giữa, chậm lúc cuối. Tức quãng đường đã đi = tổng quãng đường × tỉ lệ đã đi. Ví dụ ở $t = T/2$: $s = 0{,}5$ nên $\sigma = 73{,}2$ mm. Giải thích đầy đủ ở mục 8.8.

**Vì sao có công thức này:** công thức không đến từ đâu "thần kỳ", mà là kết quả của vài yêu cầu đặt ra cho chuyển động, rồi chọn cách viết gọn nhất thỏa các yêu cầu đó.

*Bước 1: các yêu cầu.* Với đường thẳng `L`, ta muốn:
1. mũi dao đi **đúng đường thẳng** từ $p_0$ đến $p_1$;
2. **xuất phát và dừng ở trạng thái đứng yên**: vận tốc bằng 0 ở hai đầu;
3. **không giật**: gia tốc và jerk cũng bằng 0 ở hai đầu (theo ghi chú trong `config.ini`, cổ tay J4 in 3D và khe hở hộp số vuông góc dễ gây rung);
4. không vượt trần vận tốc, gia tốc, jerk của mũi dao;
5. thời gian $T$ càng ngắn càng tốt mà vẫn thỏa các điều trên.

*Bước 2: tách "đường đi" khỏi "thời gian".* Đường đi là hình học cố định, chỉ phụ thuộc $p_0$, $p_1$:

$$p(\sigma) = p_0 + \hat u\,\sigma, \qquad \hat u = \frac{p_1 - p_0}{L}, \quad \sigma \in [0, L]$$

Dùng **độ dài cung $\sigma$** (mm) làm tham số vì $\hat u$ có độ dài 1, nên tốc độ mũi dao đúng bằng $\dot\sigma$ (xem (c) bên dưới) và các trần của mũi dao (mm/s, mm/s², mm/s³) áp dụng trực tiếp lên $\sigma$. Sau bước này, bài toán chỉ còn **một ẩn**: tìm hàm $\sigma(t)$ với $\sigma(0) = 0$, $\sigma(T) = L$.

*Bước 3: chuẩn hóa để không phụ thuộc $L$ và $T$.* Mọi hàm $\sigma(t)$ tăng từ 0 đến $L$ trong khoảng $[0, T]$ đều viết được dưới dạng

$$\sigma(t) = L \cdot s(x), \qquad x = \frac{t}{T}, \qquad s(x) = \frac{\sigma(Tx)}{L} \in [0, 1]$$

Nhân $L$ để có đơn vị mm; chia $t$ cho $T$ để thời gian chạy từ 0 đến 1. Hệ quả quan trọng: các điều kiện của bước 1 chuyển thành điều kiện **không chứa $L$ hay $T$**. Thật vậy, từ $\sigma^{(k)} = \dfrac{L}{T^k}\,s^{(k)}(x)$:

$$\sigma^{(k)} = 0 \iff s^{(k)} = 0 \quad (k = 1, 2, 3)$$

nên cần $s(0) = 0$, $s(1) = 1$ và $s' = s'' = s''' = 0$ tại $x = 0$ và $x = 1$. Đó là **8 điều kiện cho một hàm $s$ duy nhất**, dùng lại cho mọi đường thẳng ở mọi độ dài và mọi $T$.

*Bước 4: chọn $s$.* Cần 8 điều kiện thì cần đa thức có 8 hệ số, tức **bậc 7**; nghiệm duy nhất là $s(x) = 35x^4 - 84x^5 + 70x^6 - 20x^7$ (chứng minh ở mục 6.1.2). Đa thức bậc 5 (6 điều kiện, chỉ ép $s$, $s'$, $s''$) rẻ hơn nhưng để jerk khác 0 ở hai đầu (theo ghi chú trong `trajectory.py`: jerk đỉnh $60/T^3$ ở hai đầu), nên dự án chốt bậc 7. `trajectory.py` ghi lý do: bậc 7 "êm nhất khi chưa biết tần số rung".

*Bước 5: lợi ích của cách viết này.* Vì $s$ đã cố định, các giá trị lớn nhất của $\sigma$ có dạng đóng, tỉ lệ với $L$ và $1/T^k$:

$$\dot\sigma_{\max} = K_v\,\frac{L}{T}, \qquad \ddot\sigma_{\max} = K_a\,\frac{L}{T^2}, \qquad \dddot\sigma_{\max} = K_j\,\frac{L}{T^3}, \qquad (K_v, K_a, K_j) = (2{,}1875;\ 7{,}5132;\ 52{,}5)$$

Nên chọn $T$ nhỏ nhất thỏa các trần chỉ là giải ba bất đẳng thức đơn giản, không cần tối ưu số:

$$T = \max\!\left(\frac{K_v L}{v_{\text{tool}}},\ \sqrt{\frac{K_a L}{a_{\text{tool}}}},\ \sqrt[3]{\frac{K_j L}{j_{\text{tool}}}}\right)$$

Đây là công thức ở bước (3) bên dưới. Muốn đổi override $k$ thì chỉ cần co trần theo $k, k^2, k^3$ (mục 6.1.1), $s$ không đổi.

*Tóm lại:* công thức $\sigma(t) = L\,s(t/T)$ là cách viết cho thấy **hình học** (cần đi bao xa: $L$), **thời gian** (cần mất bao lâu: $T$) và **hình dạng chuyển động** (chậm, nhanh, chậm: $s$) là ba thứ độc lập, nên đổi một thứ không làm hỏng hai thứ kia. Đó cũng là ý của công thức J / P $q_i = q_{0,i} + \Delta q_i\,s(t/T)$, chỉ khác là ở J / P đại lượng nhân với $s$ là $\Delta q_i$ chứ không phải $L$. Đây là một **lựa chọn thiết kế** của dự án (có nhiều cách khác như hình thang hay S-curve 7 đoạn, hiện được dùng cho đoạn ăn dao), không phải cách duy nhất.

**Giải thích bằng công thức toán:**

*(a) Điều kiện hai đầu.* Vì $s(0) = 0$ và $s(1) = 1$:

$$\sigma(0) = L \cdot s(0) = 0, \qquad \sigma(T) = L \cdot s(1) = L$$

Mũi dao xuất phát đúng tại $p_0$ và dừng đúng tại $p_1$.

*(b) Vận tốc, gia tốc, jerk dọc đường.* Đạo hàm hàm hợp theo $t$ (với $x = t/T$, mỗi lần đạo hàm sinh thêm một thừa số $1/T$):

$$\dot\sigma = \frac{L}{T}\,s'(x), \qquad \ddot\sigma = \frac{L}{T^2}\,s''(x), \qquad \dddot\sigma = \frac{L}{T^3}\,s'''(x)$$

trong đó

$$s'(x) = 140\,x^3(1-x)^3, \qquad s''(x) = 420\,x^2(1-x)^2(1-2x), \qquad s'''(x) = 840\,x(1-x)(1-5x+5x^2)$$

Giá trị lớn nhất (trị tuyệt đối) của $s'$, $s''$, $s'''$ là $2{,}1875$, $7{,}5132$, $52{,}5$, nên:

$$\dot\sigma_{\max} = \frac{2{,}1875\,L}{T}, \qquad \ddot\sigma_{\max} = \frac{7{,}5132\,L}{T^2}, \qquad \dddot\sigma_{\max} = \frac{52{,}5\,L}{T^3}$$

Thay số ($L = 146{,}34$ mm, $T = 12{,}805$ s): $\dot\sigma_{\max} = 25{,}0$ mm/s; $\ddot\sigma_{\max} \approx 6{,}7$ mm/s²; $\dddot\sigma_{\max} \approx 3{,}7$ mm/s³. So với trần mũi dao đã nhân override ($25$ mm/s, $25$ mm/s², $62{,}5$ mm/s³): chỉ vận tốc chạm trần, gia tốc và jerk còn dư nhiều. Đó là lý do $T$ bị vận tốc quyết định (bảng ở bước 3). Các số $6{,}7$ và $3{,}7$ tính tay từ công thức, chưa đọc từ quỹ đạo.

*(c) Vận tốc mũi dao bằng đúng $\dot\sigma$.* Đường thẳng có hướng không đổi $\hat u = (p_1 - p_0)/L$ (véc-tơ đơn vị, $\lVert\hat u\rVert = 1$). Từ $p(\sigma) = p_0 + \hat u\,\sigma$:

$$\dot p = \hat u\,\dot\sigma \quad\Longrightarrow\quad \lVert\dot p\rVert = \dot\sigma$$

Tức tốc độ mũi dao trong không gian xyz chính là $\dot\sigma$ (vì $\hat u$ có độ dài 1), nên giới hạn $\dot\sigma_{\max} \le v_{\text{tool}}$ đúng là giới hạn tốc độ mũi dao.

*(d) Vì sao 4 khớp không đồng bộ.* Góc khớp lấy từ IK ở từng mẫu, và vận tốc khớp liên hệ với vận tốc mũi dao qua ma trận Jacobi $J(q)$ của động học thuận:

$$q(t) = \text{IK}\big(p(\sigma(t))\big), \qquad \dot q = J(q)^{-1}\,\dot p = J(q)^{-1}\,\hat u\,\dot\sigma$$

$J(q)^{-1}$ **thay đổi theo tư thế**, nên $\dot q_i$ không còn tỉ lệ với một hàm $s$ chung như ở J / P (nơi $\dot q_i = \Delta q_i\,\dot s$ với $\Delta q_i$ không đổi). Đó là nguyên nhân tiến độ của 4 khớp lệch nhau (đo được tới 0,32). Lưu ý: $J^{-1}$ ở đây chỉ để giải thích; code **không** tính Jacobi mà giải IK từng mẫu rồi lấy đạo hàm số (`np.gradient`) để kiểm tra trần khớp.

**(3) Chọn $T$ theo trần mũi dao.** Công thức giống mục 6.1.5 nhưng với quãng đường $L$ (mm) và trần mũi dao (`tool_v`, `tool_a`, `tool_j` trong `config.ini [motion_limits]`, đã nhân override):

$$T = \max\!\left(\frac{2{,}1875\,L}{v_{\text{tool}}},\ \sqrt{\frac{7{,}5132\,L}{a_{\text{tool}}}},\ \sqrt[3]{\frac{52{,}5\,L}{j_{\text{tool}}}}\right)$$

Trần đã nhân override 0,25 ($v \times k$, $a \times k^2$, $j \times k^3$): $v_{\text{tool}} = 100 \times 0{,}25 = 25$ mm/s; $a_{\text{tool}} = 400 \times 0{,}0625 = 25$ mm/s²; $j_{\text{tool}} = 4000 \times 0{,}015625 = 62{,}5$ mm/s³.

| Ràng buộc | Công thức | $T$ ứng viên |
|---|---|---|
| Vận tốc mũi dao | $2{,}1875 \cdot 146{,}34 / 25$ | **12,805 s** |
| Gia tốc mũi dao | $\sqrt{7{,}5132 \cdot 146{,}34 / 25}$ | 6,632 s |
| Jerk mũi dao | $\sqrt[3]{52{,}5 \cdot 146{,}34 / 62{,}5}$ | 4,972 s |

$T = \max = 12{,}805$ s: **vận tốc mũi dao** quyết định. Kiểm lại: tốc độ mũi dao đỉnh đo được $= 24{,}99999$ mm/s, đúng bằng trần 25 mm/s.

**(4) Lấy mẫu 2 ms.** Như J / P: $n = \lceil T/0{,}002 \rceil + 1 = \lceil 6402{,}4 \rceil + 1 = 6404$ mẫu.

**(5) Giải IK ở từng mẫu.** Với mỗi mẫu, tính $p(\sigma_k)$ rồi giải IK ra 4 góc khớp. Code chọn nghiệm **trong giới hạn mềm** và **gần nghiệm của mẫu trước nhất** (và nối nhánh, không nhảy $2\pi$). Nếu một mẫu không có nghiệm hợp lệ thì dừng và báo "IK thất bại tại p = …".

**(6) Kiểm tra khớp và giãn thời gian nếu cần.** Từ $q(t)$ tính đạo hàm số (`np.gradient`), so với trần v, a, j của từng khớp. Nếu có khớp vượt thì giãn thời gian với hệ số $k$ (trần $v/k$, $a/k^2$, $j/k^3$) rồi tính lại, tối đa 4 vòng. Ở ví dụ: $k = 0{,}69 \le 1$ (so với trần khớp đã nhân override), nên **không phải giãn thêm**.

**(7) Kiểm độ thẳng.** `straight_tol_mm = 0,5`. Lưu ý: hàm kiểm trong `planner.line` đo ở các mẫu 2 ms nên gần như luôn bằng 0 (xem 8.5); phép kiểm có ý nghĩa thật là dựng lại từ xung (`qd75_verify`).

### 8.4 Số liệu đo: J và L qua cùng quy trình (đã chạy ngoại tuyến)

Cùng điểm đầu/cuối, cùng `config.ini`, override 0,25:

| | J (PTP khớp) | L (đường thẳng xyz) |
|---|---|---|
| $T$ | 5,518 s | 12,805 s |
| Số mẫu 2 ms | 2760 | 6404 |
| Số đoạn 50 ms sau gộp | 105 | **241** |
| Khớp chuẩn | J1 (Axis2) | **J3 (Axis4)** |
| $\Delta t$ đoạn nhỏ nhất / lớn nhất | 0,05 / 0,2 s | 0,05 / **0,45 s** |
| `check_segments` | rỗng (đạt) | rỗng (đạt) |
| Số word | 1680 | 3856 ($241 \times 16$) |
| Số vòng quét PLC khi chép | 3 | **5** ($50 \times 4 + 41$) |
| Xung đích khớp (J1..J4) | $(100\,000;\ -55\,556;\ 55\,556;\ 5\,556)$ | $(100\,000;\ -79\,910;\ 112\,892;\ -6\,596)$ |
| Xung cuối PLC giả so với kế hoạch | khớp | khớp |
| Thời gian PLC giả | 5,31 s | 12,11 s |

Hệ quả: với `L`, khớp đi nhiều xung nhất là **J3** (112 892 xung), nên trục chuẩn là Axis4 và `D327 = 4`; tốc độ ghi vào QD75 là tốc độ của J3. Đoạn đầu/cuối dài tới 0,45 s vì khớp chuẩn đi quá ít xung (dưới 3) nên gộp nhiều mốc. Vì có 241 đoạn nên PLC chép 5 vòng quét (50 + 50 + 50 + 50 + 41), tức tăng từ 3 vòng của ví dụ J.

Điểm đích của `L` là điểm mũi dao đích của J nhưng giải IK ra nghiệm **khác**: $q = (30°, -28{,}8°, 40{,}6°, -11{,}9°)$, giống nghiệm `P`. Đó là lý do xung đích khác với cột J.

### 8.5 "Thẳng" ở ba mức (và nội suy tuyến tính thật sự xảy ra ở đâu)

```
đường thẳng xyz (lý tưởng):
 ●·····●·····●·····●·····●·····●·····●     ● = điểm gửi xuống PLC / QD75 (mỗi ~50 ms trở lên)
                                           · = các mẫu 2 ms (≈ 26 mẫu giữa hai ●): đều nằm
                                               trên đường thẳng xyz nhưng KHÔNG được gửi, bị bỏ
giữa hai ●, QD75 đi thẳng trong không gian khớp (xung)
      → mũi dao phình nhẹ khỏi đường thẳng xyz
```

| Mức | Chuyện gì xảy ra | Độ lệch khỏi đường thẳng lý tưởng (đã đo) |
|---|---|---|
| **1. Các mẫu 2 ms trên PC** | mỗi mẫu đặt đúng trên đường thẳng xyz rồi giải IK. PC không nội suy gì **giữa** hai mẫu 2 ms | $3{,}5 \times 10^{-13}$ mm (sai số số học) |
| **2. Các điểm thật sự gửi xuống** (241 đoạn, 242 điểm kể cả điểm đầu) | mẫu 2 ms được lấy thưa (mốc 50 ms) rồi làm tròn thành **xung nguyên** | **0,0043 mm** (do làm tròn xung) |
| **3. Giữa hai điểm gửi xuống** | QD75 nội suy **tuyến tính trong không gian xung**, nên mũi dao hơi "phình" | **0,0048 mm** lớn nhất (ở đoạn 101) |

Ba con số được tính bằng cách dựng lại mũi dao từ xung rồi nội suy tuyến tính theo xung (mô hình dự án giả định QD75 làm vậy).

**Độ lệch tăng nhanh theo độ dài đoạn.** Thử giữ thưa hơn (chỉ giữ mỗi 8 điểm, đoạn dài gấp 8 lần) thì lệch tối đa **0,0875 mm**, tăng khoảng 18 lần. Vì vậy dự án giữ đoạn ngắn (50 ms) cho `L`.

**Vì sao J / P không có sai số nội suy này.** Với J / P, mọi điểm gửi xuống đã nằm trên **cùng một đường thẳng trong không gian khớp**, nên QD75 nối các điểm đó bằng đoạn thẳng khớp cũng **không làm lệch thêm gì** (chỉ có sai số làm tròn xung). Với `L`, các điểm nằm trên đường thẳng **xyz** nhưng QD75 nối bằng đoạn thẳng **khớp**, nên có sai số nhỏ giữa hai điểm.

### 8.6 Vì sao `L` chậm hơn (12,8 s so với 5,5 s)

- `L` bị giới hạn **tốc độ mũi dao** `tool_v = 100 mm/s` (còn 25 mm/s ở override 0,25); với đường dài 146 mm, $T = 2{,}1875 L / v_{\text{tool}} = 12{,}8$ s.
- PTP (J, P) bị giới hạn bởi trần **từng khớp**, và chỉ bị chặn tốc độ mũi dao ở mức `ptp_tool_v = 250 mm/s` (62,5 mm/s ở override 0,25; đỉnh thực tế của ví dụ P là 60,9 mm/s). Nên PTP nhanh hơn.
- Đây là chủ ý: khi dao đang ở gần phôi cần chạy chậm và thẳng; khi bay tự do thì ưu tiên nhanh.

### 8.7 Dùng loại nào, khi nào (chu kỳ khoan `planner.hole`)

Code chu kỳ khoan (`planner.hole`) dùng:

| Bước | Loại | Lý do |
|---|---|---|
| Đến vị trí trên lỗ | **P (PTP)** | bay tự do, mũi dao còn cách phôi `h_safe`, không cần thẳng |
| Hạ xuống tiếp cận, rút thoát phôi, rút lên mặt an toàn | **L** | mũi dao phải đi thẳng đứng vào/ra lỗ |
| Ăn dao từng nhát | **L** với `feed = True` (profile `scurve`, tốc độ ăn dao riêng) | cần đoạn tốc độ không đổi |

### 8.8 Công thức $\sigma(t) = L \cdot s(t/T)$ nghĩa là gì

Công thức nói: **tại thời điểm $t$, mũi dao đã đi được bao nhiêu mm dọc theo đường thẳng**.

| Ký hiệu | Ý nghĩa | Ví dụ |
|---|---|---|
| $L$ | tổng độ dài đường thẳng cần đi (mm) | 146,34 mm |
| $T$ | tổng thời gian chuyển động (s) | 12,805 s |
| $x = t/T$ | **tỉ lệ thời gian** đã trôi qua, từ 0 đến 1 | $t = T/2$ thì $x = 0{,}5$ |
| $s(x)$ | **tỉ lệ quãng đường** đã đi, từ 0 đến 1: $s(x) = 35x^4 - 84x^5 + 70x^6 - 20x^7$ | $s(0{,}5) = 0{,}5$ |
| $\sigma(t)$ | **quãng đường đã đi được** tính từ điểm đầu (mm) | xem bảng dưới |

Công thức chỉ là phép nhân: $\sigma = L \cdot s$, tức **quãng đường đã đi = tổng quãng đường × tỉ lệ đã đi**. Khác ở chỗ tỉ lệ $s$ không tăng đều theo thời gian mà theo đa thức bậc 7: chậm lúc đầu, nhanh ở giữa, chậm lúc cuối.

**Ví dụ số** ($L = 146{,}34$ mm, $T = 12{,}805$ s; các giá trị $s$ chạy ra từ `SepticProfile`, phép nhân tính tay):

| Thời điểm $t$ | $x = t/T$ | $s(x)$ | $\sigma = L \cdot s$ (mm) |
|---|---|---|---|
| 0 | 0 | 0 | 0 (đang ở $p_0$) |
| $T/4 = 3{,}20$ s | 0,25 | 0,0706 | 10,3 |
| $T/2 = 6{,}40$ s | 0,5 | 0,5 | 73,2 |
| $3T/4 = 9{,}60$ s | 0,75 | 0,9294 | 136,0 |
| $T = 12{,}805$ s | 1 | 1 | 146,34 (đã tới $p_1$) |

Ở $T/4$ mới đi được 7 % quãng đường (không phải 25 %) vì lúc đầu đang tăng tốc từ 0; ở $T/2$ đi được đúng một nửa.

**Từ $\sigma$ ra vị trí mũi dao.** Vị trí xyz là điểm cách $p_0$ một đoạn $\sigma$ dọc theo đường thẳng:

$$p(\sigma) = p_0 + (p_1 - p_0)\,\frac{\sigma}{L}$$

$\dfrac{p_1 - p_0}{L}$ là véc-tơ đơn vị chỉ hướng đường thẳng, nhân với $\sigma$ mm thì ra độ dịch chuyển. Ở $t = T/2$: $\sigma/L = 0{,}5$ nên mũi dao ở đúng điểm giữa của $p_0$ và $p_1$.

**Vận tốc mũi dao.** Đạo hàm theo thời gian:

$$\dot\sigma(t) = L\,\dot s(t/T), \qquad \dot\sigma_{\max} = \frac{2{,}1875\,L}{T} \quad (\text{tại } t = T/2)$$

Thay số: $\dfrac{2{,}1875 \times 146{,}34}{12{,}805} = 25{,}0$ mm/s, đúng bằng trần mũi dao $100 \times 0{,}25$ mm/s. Đó là cách ra công thức chọn $T$ ở mục 8.3: chọn $T$ sao cho vận tốc đỉnh vừa bằng trần.

**So sánh với công thức của J / P:** hai công thức cùng một ý, khác ở đại lượng được nhân với $s$.

| | Đại lượng đi theo $s$ | Công thức |
|---|---|---|
| J / P | **góc khớp** | $q_i(t) = q_{0,i} + \Delta q_i \cdot s(t/T)$ |
| L | **quãng đường mũi dao** (mm) | $\sigma(t) = 0 + L \cdot s(t/T)$ |

Với J / P, mỗi khớp được nhân $s$ với $\Delta q_i$ của riêng nó (4 khớp). Với L chỉ có **một** đại lượng ($\sigma$, đi dọc thước thẳng) nhân $s$; 4 góc khớp không tính theo công thức này mà do **IK** suy ra từ $p(\sigma)$ ở từng mẫu 2 ms.

### 8.9 "Độ mịn" của `L`: mẫu 2 ms, điểm gửi xuống, và xung

2 ms là **bước lấy mẫu thời gian** của PC. Nó quyết định các điểm trên đường dày đến đâu, nhưng **chưa phải độ mịn của những gì được gửi xuống QD75**.

**Khoảng cách giữa hai mẫu 2 ms.** $\sigma(t)$ là hàm liên tục; PC chỉ tính nó tại $t_k = k \cdot 0{,}002$ s. Khoảng cách giữa hai mẫu liên tiếp:

$$\Delta\sigma \approx \dot\sigma(t) \cdot 0{,}002\ \text{s}$$

**Không cố định** vì vận tốc mũi dao $\dot\sigma$ đổi theo thời gian:

| Lúc nào | Vận tốc mũi dao | Khoảng cách giữa 2 mẫu 2 ms |
|---|---|---|
| Đầu và cuối (gần đứng yên) | $\approx 0$ | rất nhỏ (dưới 0,0001 mm) |
| Giữa chuyển động ($t = T/2$) | 25 mm/s (đỉnh) | $25 \times 0{,}002 = \mathbf{0{,}05}$ mm (lớn nhất) |
| Trung bình cả đường | | $146{,}34 / 6403 \approx 0{,}023$ mm |

Nên 6404 mẫu **dày ở hai đầu, thưa nhất ở giữa**, và thưa nhất cũng chỉ 0,05 mm.

**Ba lớp độ mịn, mỗi lớp thô hơn lớp trước:**

| Lớp | Bước | Khoảng cách trên đường ở chỗ nhanh nhất | Ý nghĩa |
|---|---|---|---|
| **Mẫu 2 ms** (bảng trên PC) | 2 ms | $\approx 0{,}05$ mm | PC dùng để tính IK và kiểm tra giới hạn. **Không gửi xuống.** |
| **Điểm gửi xuống PLC / QD75** | $\ge$ 50 ms | $\approx 25 \times 0{,}05 = \mathbf{1{,}25}$ mm | thực sự đi vào QD75; giữa hai điểm này QD75 nội suy thẳng trong không gian khớp |
| **Xung** | 1 xung | J1: $\approx 0{,}0003°$ | QD75 và driver chỉ chia nhỏ tới mức này |

**Hệ quả.** Độ lệch khỏi đường thẳng (0,0048 mm, mục 8.5) phụ thuộc vào lớp **thứ hai** (khoảng 1,25 mm giữa các điểm gửi), không phải lớp 2 ms. Nếu giữ thưa hơn 8 lần (đoạn $\approx 10$ mm) thì lệch tăng lên 0,0875 mm. Muốn đường thẳng chính xác hơn thì giảm **độ dài đoạn gửi** (`segment_dt_s`, nay 0,05 s), không phải giảm 2 ms: giảm 2 ms chỉ làm bảng tính trên PC dày hơn, dữ liệu gửi xuống không đổi. Em chưa thử chạy với `segment_dt_s` khác; đổi giá trị này cũng làm tăng số đoạn (tối đa 590).

### 8.10 Mức tin cậy của mục này

- **Suy ra từ phép nhân, chưa đo trực tiếp:** các khoảng cách 0,05 mm (giữa hai mẫu 2 ms ở đỉnh) và 1,25 mm (giữa hai điểm gửi ở đỉnh) là vận tốc đỉnh 25 mm/s nhân với 0,002 s và 0,05 s; các giá trị $s$ trong 8.8 lấy từ kết quả đã chạy, phép nhân $L \cdot s$ tính tay. Độ lệch khỏi đường thẳng ở 8.9 (0,0048 và 0,0875 mm) **đã đo** (mục 8.5).
- **Đã đọc code:** `planner.line`, `trajectory.cartesian`, `planner.hole`, `config.ini [motion_limits]`.
- **Đã chạy ngoại tuyến (2026-11-27):** mọi số đo trong bảng 8.3, 8.4, 8.5, trên PLC giả chạy ST thật; kết quả `T`, số đoạn, trục chuẩn, độ lệch khỏi đường thẳng.
- **Giả định của mô hình dự án:** QD75 nội suy tuyến tính trong không gian xung giữa hai điểm. Cách QD75 thật làm (S-curve, chu kỳ 0,88 ms) **chưa kiểm trên thiết bị**.
- **Chưa tính:** sai số bám của servo, độ đàn hồi và khe hở hộp số; các nguồn này có thể làm lệch lớn hơn 5 µm và chưa đo.
- **Chỉ cho ví dụ này:** một đường 146 mm, override 0,25. Đường dài hơn, tư thế khác hoặc gần biên vùng làm việc có thể cho kết quả khác. `qd75_verify` kiểm độ thẳng cho từng quỹ đạo (ngưỡng ghi trong tài liệu là dưới 1 mm); em chưa chạy nó cho ví dụ này.
