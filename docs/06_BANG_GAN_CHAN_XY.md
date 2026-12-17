# 06 – Bảng gán chân X/Y (I/O)

Mục đích: một chỗ duy nhất ghi **tín hiệu nào đấu vào chân nào**, để (1) điền `IO_MAP` rồi sinh lại PLC, (2) đi dây và kiểm tra, (3) không còn phải ép `M110/M111/M116` bằng tay.

> **Trạng thái hiện tại: mục A đã biết chắc (đọc từ project và code). Mục B và C là TEMPLATE: dự án chưa có địa chỉ chân thật của module vào/ra số, và tôi không đoán địa chỉ.** Các ô `______` là chỗ bạn điền sau khi nhìn sơ đồ điện và I/O assignment trong GX Works2. Cột "đề xuất" chỉ là gợi ý thứ tự cho gọn, không phải thực tế.

Tài liệu liên quan: logic dùng các bit này ở [02_LUU_DO_PLC_ST.md](02_LUU_DO_PLC_ST.md) (P_IN, P_SAFE, P_OUT); lý do an toàn ở [../Safety.md](Safety.md); nơi khai báo: `IO_MAP` trong [../Shared/qd75_defs.py](../Shared/qd75_defs.py).

---

## A. QD75D4 (slot 7, I/O bắt đầu `0A0`, 32 điểm) – ĐÃ CHẮC

Nguồn: `Shared/qd75_defs.py` hàm `sig()` và [QD75D4_Cau_Hinh.md](../Mitsubishi_Code/QD75D4_Cau_Hinh.md) mục 1. Đây là tín hiệu **nội bộ giữa CPU và QD75 qua bus nền**, không có dây phải đấu. Thứ tự trục là **trục QD75** (không phải khớp): Axis 1 = J2, Axis 2 = J1, Axis 3 = J4, Axis 4 = J3.

### A1. Đầu vào CPU (X) từ QD75

| Tín hiệu | Axis 1 (J2) | Axis 2 (J1) | Axis 3 (J4) | Axis 4 (J3) | Dùng ở |
|---|---|---|---|---|---|
| QD75 READY | **X0A0** (chung) | | | | `P_SAFE` (điều kiện M100), `P_MANUAL` |
| Lỗi trục (error detection) | X0A8 | X0A9 | X0AA | X0AB | `P_IN` → `M217`; `P_OUT` nhả start |
| BUSY | X0AC | X0AD | X0AE | X0AF | `P_IN` → `M216`; `P_TRAJ` bắt cạnh xuống = xong |
| Start complete | X0B0 | X0B1 | X0B2 | X0B3 | `P_OUT` nhả yêu cầu start |
| Positioning complete | X0B4 | X0B5 | X0B6 | X0B7 | (chưa dùng trong ST hiện tại) |

### A2. Đầu ra CPU (Y) tới QD75

| Tín hiệu | Axis 1 (J2) | Axis 2 (J1) | Axis 3 (J4) | Axis 4 (J3) | Ghi ở |
|---|---|---|---|---|---|
| PLC READY | **Y0A0** (chung, `:= SM400`) | | | | `P_OUT` |
| Stop | Y0A4 | Y0A5 | Y0A6 | Y0A7 | `P_OUT` (`M21/41/51/61` ∨ `M107` ∨ mất M100 khi BUSY) |
| JOG chiều + | Y0A8 | Y0AA | Y0AC | Y0AE | `P_MANUAL` |
| JOG chiều − | Y0A9 | Y0AB | Y0AD | Y0AF | `P_MANUAL` |
| Start | Y0B0 | Y0B1 | Y0B2 | Y0B3 | `P_OUT` (`M26/46/56/66`) |

### A3. Tín hiệu QD75 đi qua **đầu nối ngoài** của module (không phải X/Y của PLC)

Các chân này nối dây từ QD75D4 ra driver hoặc cảm biến; bạn cần kiểm tra thực tế, tên chân tra theo manual QD75D4 (SH-080058):

| Tín hiệu | Ý nghĩa | Ghi chú |
|---|---|---|
| PULSE / SIGN (vi sai) | Xung và chiều ra driver | Dạng xung phải khớp PA13 driver (*with sign, negative logic*). Dây xoắn đôi có chống nhiễu, tách máng với dây động lực |
| DOG / near-point | Sensor home PM-L25 | Chưa dùng vì **chưa có homing OPR** |
| FLS / RLS | Công tắc hành trình cứng | **Chưa có** (Safety.md mục 7, ưu tiên 1) |
| STOP / EMG | Dừng ngoài | |
| Drive unit READY (RD) | Từ driver về QD75 | Nếu thiếu, QD75 có thể từ chối start (`driver_para_set.md` mục 5) |
| Clear (CR) | QD75 → driver xoá độ lệch | Nếu thiết kế có dùng |

Điền tình trạng thật vào cột cuối khi kiểm tra dây:

| Tín hiệu | Trục | Có đấu? | Màu dây / số | Kiểm bằng | Người / ngày |
|---|---|---|---|---|---|
| PULSE/SIGN | 1..4 | | | MR Configurator2: *Cumulative command pulses* | |
| DOG (PM-L25) | 1..4 | | | monitor đổi trạng thái khi che sensor | |
| FLS/RLS | 1..4 | | | | |
| RD (driver READY) | 1..4 | | | | |

---

## B. Đầu vào an toàn: **bắt buộc điền** để bỏ chế độ "ép tay M110/M111/M116"

Khai báo trong `Shared/qd75_defs.py`:
```python
IO_MAP = dict(estop_ok=None, door_closed=None, alarm_1=None, alarm_2=None, alarm_3=None, alarm_4=None)
```
Mỗi giá trị `None` thay bằng địa chỉ X dạng chuỗi, ví dụ `"X001"` (quy ước theo `gen_plc.py`: `M110 := X001;`). Khi **cả 6** đều có địa chỉ, `M116` tự bật (`M116 := SM400`) và máy hết cần ép tay. Sau khi điền phải chạy lại `Mitsubishi_Code/gen_plc.py` (sao lưu `st/` và `ladder/` trước) rồi `PLC_Simulation/il_test.py` (phải 29/29). Việc sửa `qd75_defs.py` / chạy generator là việc **sửa code**, hãy làm có chủ ý (xem [09_CAP_NHAT_VA_CAN_CHINH.md](09_CAP_NHAT_VA_CAN_CHINH.md)).

**Chú ý quan trọng về logic.** `M110`, `M111` là mức **1 = tốt** (E-stop OK, cửa đóng) nên nối tiếp điểm **thường đóng** (NC) để dây đứt/mất nguồn đọc thành 0 (an toàn khi hỏng). `alarm_n` là **1 = có alarm**; kiểm kiểu tiếp điểm ALM của driver (thường là thường đóng, nghĩa là 0 khi có lỗi) rồi đảo bằng phần cứng hoặc báo tôi để đổi logic generator. **Đừng giả định, đo bằng đồng hồ.**

| `IO_MAP` key | Bit PLC | Ý nghĩa | Mức an toàn | Đề xuất (X) | **X thật** | Nguồn tín hiệu (dây, nút, tiếp điểm) | Đã đo? |
|---|---|---|---|---|---|---|---|
| `estop_ok` | M110 | E-stop OK | 1 = OK | | `______` | rơ-le an toàn / tiếp điểm phụ nút E-stop | ☐ |
| `door_closed` | M111 | Cửa đóng | 1 = đóng | | `______` | công tắc cửa (chưa có rào chắn) | ☐ |
| `alarm_1` | M112 | Alarm driver Axis 1 (J2) | 1 = alarm | | `______` | ALM driver MR-JE-40A (tủ 3) | ☐ |
| `alarm_2` | M113 | Alarm driver Axis 2 (J1) | 1 = alarm | | `______` | ALM driver MR-JE-40A (tủ 4) | ☐ |
| `alarm_3` | M114 | Alarm driver Axis 3 (J4) | 1 = alarm | | `______` | ALM driver MR-J3-10A (tủ 1) | ☐ |
| `alarm_4` | M115 | Alarm driver Axis 4 (J3) | 1 = alarm | | `______` | ALM driver MR-JE-40A (tủ 2) | ☐ |

**Lưu ý hệ thống**: các tín hiệu này chỉ là lớp **phần mềm** trong PLC. E-stop thật phải là **chuỗi cứng cắt EMG/EM2 của 4 driver và nguồn spindle, độc lập với PLC** ([Safety.md](Safety.md) mục 1, 7). Chưa có nghĩa là chuỗi cứng đã có: ghi nhận ở mục D.

---

## C. Đầu vào/ra khác cần đấu (chưa có logic PLC)

Phần PLC của các tín hiệu này **chưa được viết** (servo-on **robot**, đèn tháp: "Chưa làm" trong `07_P_OUT.st`; **spindle** đã có chương trình riêng `08_P_SPINDLE.st` gồm Servo ON qua `Y021` của module `U02` / I/O 0020, chạy trên PLC giả, chưa nạp: [docs/22](22_SPINDLE_SERVO_MRJ3_QD75MH.md) mục 6.3). Điền địa chỉ trước để khi viết logic có sẵn. Module hiện có theo `PLANNING.md`: **QX42P** (vào số) và **QY82P** (ra số); địa chỉ đầu của chúng trong I/O assignment cần đọc từ GX Works2 (dự án này chỉ thấy slot 7 = QD75D4 ở `0A0` và slot 2 = QD75MH4 ở `020` – module sau này cần xoá nếu không có thật).

### C1. Ngõ vào (QX42P)

| Tín hiệu | Mục đích | Mức khi tốt | Đề xuất | **X thật** | Ghi chú |
|---|---|---|---|---|---|
| Nút Start / Stop / Reset | Vận hành tại chỗ (nếu không dùng HMI) | | | `______` | |
| Công tắc chọn Tay/Tự động | | | | `______` | |
| Spindle READY / đủ tốc | Khoá liên động ăn dao (Safety S1) | 1 = chạy | | `______` | spindle nay là MR-J3-10B qua SSCNET/QD75MH4: tín hiệu READY lấy từ X của QD75MH4 (docs/22), không cần chân riêng |
| Spindle alarm | | | | `______` | |
| Cảm biến tool (có mũi / gãy) | Check tool | | | `______` | |
| Công tắc áp khí (nếu dùng) | | | | `______` | |

### C2. Ngõ ra (QY82P)

| Tín hiệu | Mục đích | Đề xuất | **Y thật** | Ghi chú |
|---|---|---|---|---|
| Servo-ON (SON) 4 driver | Bật servo (hoặc đặt PD01 tự ON) | | `______` | chưa có logic: xem [driver_para_set.md](../Hardware/driver_para_set.md) mục 5 |
| Reset alarm driver (RES) | | | `______` | |
| Spindle RUN / dừng | Chạy / tắt spindle (QD75MH4, docs/22) | | `______` | spindle điều khiển qua QD75MH4 (JOG + định vị), không cần chân X/Y thường: xem docs/22. Chỉ cần gán chân servo-on / EMG của MR-J3-10B nếu dùng chân riêng |
| Spindle đảo chiều | Chỉ qua trình tự OFF → chờ dừng → đổi chiều | | `______` | Safety S3 |
| Đèn tháp (đỏ / vàng / xanh) | Báo trạng thái D325 | | `______` | |
| Còi | | | `______` | |
| Van khí / kẹp phôi | | | `______` | nếu có |

Gợi ý ánh xạ đèn tháp theo `D325`: 0 hoặc 9 = đỏ; 1 = vàng; 3 = xanh nhấp nháy; 4 = xanh sáng (chỉ gợi ý, chưa cài đặt).

---

## D. Chuỗi an toàn cứng (ngoài PLC) – danh sách cần xác nhận

| # | Hạng mục | Có chưa? | Ghi chú |
|---|---|---|---|
| 1 | Nút E-stop cứng cắt EMG/EM2 của **cả 4** driver | ☐ | độc lập PLC |
| 2 | E-stop cắt nguồn **spindle 48 VDC** | ☐ | spindle có nguồn riêng |
| 3 | Công tắc hành trình cứng J2/J3 nối FLS/RLS | ☐ | |
| 4 | Rào chắn + công tắc cửa | ☐ | |
| 5 | Phanh motor J2/J3 (nhãn có chữ B?) hoặc hộp số tự hãm | ☐ | nếu không, **tay rơi khi mất điện/servo off** (Safety E3) |
| 6 | Tiếp điểm ALM/RD driver đã đưa về PLC / QD75 | ☐ | |
| 7 | Sensor home PM-L25 ×4 lắp và đã kiểm | ☐ | |

---

## E. Cách làm: từ bảng này đến PLC chạy

1. Lấy sơ đồ điện, mở GX Works2 → I/O assignment, ghi địa chỉ đầu của QX42P / QY82P vào đây.
2. Điền cột "X thật" / "Y thật" ở mục B và C.
3. Đo từng tín hiệu: bật/tắt thật, xem **Device Monitor** có đúng X tương ứng đổi trạng thái không; ghi dấu ☑.
4. Chỉ khi mục B đủ 6 ô: nhờ sửa `IO_MAP`, sinh lại PLC, kiểm 29/29, nạp. Khi đó **bỏ** việc ép `M110/M111/M116` trong [07_QUY_TRINH_BAT_TAT_MAY.md](07_QUY_TRINH_BAT_TAT_MAY.md).
5. Mục C: sau khi đủ địa chỉ, viết thêm logic servo-on / đèn tháp / spindle (việc B3 trong `CAU_TRUC_CODE_PLC.md` mục 7).
