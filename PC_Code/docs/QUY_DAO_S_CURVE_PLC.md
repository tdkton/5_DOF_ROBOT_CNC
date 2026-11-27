# Quỹ đạo S-curve có giới hạn jerk: lý thuyết và các profile trong code

Tài liệu này thay profile hình thang bằng **S-curve 7 đoạn** hoặc **đa thức bậc 5 (minimum-jerk)**, và đặt giới hạn vận tốc, gia tốc, jerk riêng cho từng khớp. J4 có giới hạn chặt nhất.

Tài liệu liên quan:
- [QUY_HOACH_QUY_DAO_KY_DI_WORKSPACE.md](QUY_HOACH_QUY_DAO_KY_DI_WORKSPACE.md): workspace, điểm kỳ dị, tải spindle.
- [PLC_Device_Map.md](../plc_link/PLC_Device_Map.md): bảng thiết bị PLC.
- [QUY_HOACH_QUY_DAO_PC_PLC.md](QUY_HOACH_QUY_DAO_PC_PLC.md): chọn profile (bậc 7 là mặc định), chống rung, chu kỳ khoan.

| Thành phần | File |
|---|---|
| Bộ lập quỹ đạo (PC, Python) | [robot/trajectory.py](../robot/trajectory.py) |
| Chia đoạn, truyền xuống PLC (PC, Python) | [plc_link/qd75_trajectory.py](../plc_link/qd75_trajectory.py) |
| Chương trình PLC (ST, V2) | [Mitsubishi_Code/CAU_TRUC_CODE_PLC.md](../../Mitsubishi_Code/CAU_TRUC_CODE_PLC.md) |
| Giới hạn khớp và quy đổi xung | [config.ini](../config.ini), mục `[motion_limits]` và `[drive]` |
| Vẽ hình trong tài liệu | [tools/ve_hinh_scurve.py](../tools/ve_hinh_scurve.py) |

---

## 1. Vì sao profile hình thang gây giật

Với profile hình thang, gia tốc **nhảy bậc** từ 0 lên a_max ở 4 thời điểm: bắt đầu tăng tốc, hết tăng tốc, bắt đầu giảm tốc, dừng. Đạo hàm của gia tốc là jerk, nên tại các điểm đó jerk là **xung vô hạn**.

Robot này có phần đàn hồi: cổ tay in nhựa, khe hở của hộp số vuông góc J4, dây đai J3 và Harmonic. Mỗi bậc gia tốc giống như một cú gõ vào lò xo, làm mũi dao rung ở tần số riêng (ước lượng 5–25 Hz) và còn rung tiếp sau khi robot đã dừng.

![Hình 1](quy_dao_scurve/hinh_1_so_sanh_profile.png)

**Hình 1** so sánh ba profile cho cùng một chuyển động (J4 quay 60°) với cùng giới hạn:

| Profile | Thời gian | Gia tốc lớn nhất | Jerk |
|---|---|---|---|
| Hình thang | 2.75 s | 40 °/s² | vô hạn (4 xung) |
| Đa thức bậc 5 | 3.75 s | 24.6 °/s² | liên tục, ≤ 200 °/s³ |
| **S-curve 7 đoạn** | **2.95 s** | 40 °/s² | ≤ 200 °/s³ (hằng số từng đoạn) |

S-curve chỉ chậm hơn hình thang khoảng 7 % nhưng bỏ được hoàn toàn các cú giật.

![Hình 2](quy_dao_scurve/hinh_2_rung_du.png)

**Hình 2** mô hình hóa cổ tay như một lò xo xoắn: tần số 5 Hz, hệ số cản ζ = 0.03, cánh tay đòn 250 mm. Rung dư sau khi dừng:
- hình thang: **±0.16 mm**;
- đa thức bậc 5: ±0.01 mm;
- S-curve: gần như bằng 0.

S-curve triệt tiêu rung ở đây vì thời gian tăng gia tốc T_j = 0.2 s đúng bằng 1 chu kỳ rung của mode 5 Hz (xem mục 4.1).

---

## 2. Hai profile dùng trong code

Cả hai profile tạo một biến vô hướng s(t) chạy từ 0 đến 1, bắt đầu và kết thúc ở trạng thái đứng yên. Quỹ đạo khớp được tính bằng q(t) = q₀ + (q₁ − q₀)·s(t).

### 2.1 Đa thức bậc 5 (minimum-jerk): `QuinticProfile`

$$s(\tau)=10\tau^3-15\tau^4+6\tau^5,\qquad \tau=t/T$$

Ở hai đầu, vận tốc và gia tốc đều bằng 0. Với quãng đường h, các giá trị đỉnh là:

| Đại lượng | Giá trị đỉnh |
|---|---|
| vận tốc | 1.875·h/T |
| gia tốc | 5.774·h/T² |
| jerk | 60·h/T³ |

Thời gian ngắn nhất thỏa cả ba giới hạn:

$$T=\max\left(1.875\frac{h}{v_{max}},\ \sqrt{5.774\frac{h}{a_{max}}},\ \sqrt[3]{60\frac{h}{j_{max}}}\right)$$

- **Ưu điểm:** công thức đơn giản, quỹ đạo rất mượt, dễ viết trên bất kỳ bộ điều khiển nào.
- **Nhược điểm:** không lúc nào chạy hết v_max và a_max cùng lúc, nên chậm hơn S-curve khoảng 20–30 %.

### 2.2 S-curve 7 đoạn (double-S): `DoubleS`

Profile gồm 7 đoạn, trong mỗi đoạn jerk là hằng số:

```
jerk:   +j | 0 | −j | 0 | −j | 0 | +j
pha:    T_j  T_a−2T_j  T_j  T_v  T_j  T_a−2T_j  T_j
```

Các thời gian được tính như sau (Biagiotti & Melchiorri, *Trajectory Planning for Automatic Machines*, mục 3.4):

1. **Pha tăng tốc:**
   - Nếu v_max·j_max ≥ a_max²: T_j = a_max/j_max và T_a = T_j + v_max/a_max.
   - Ngược lại, profile không kịp đạt a_max: T_j = √(v_max/j_max) và T_a = 2T_j.
2. **Pha chạy đều:** T_v = h/v_max − T_a.
3. **Nếu T_v < 0** (quãng ngắn, không đạt v_max): đặt T_v = 0 rồi tính lại:
   - Nếu h ≥ 2a_max³/j_max²: T_j = a_max/j_max và T_a = T_j/2 + √((T_j/2)² + h/a_max).
   - Ngược lại: T_j = ∛(h/(2j_max)) và T_a = 2T_j.

**Hiện trạng:** PTP và đường thẳng mặc định dùng **bậc 7** (`kind='septic'`), xem [QUY_HOACH_QUY_DAO_PC_PLC.md](QUY_HOACH_QUY_DAO_PC_PLC.md). S-curve (`DoubleS`) dùng cho đoạn ăn dao khoan vì chạy sát cả ba giới hạn nên nhanh nhất mà vẫn có jerk hữu hạn; bậc 5 là phương án dự phòng (`kind='quintic'`).

---

## 3. Đồng bộ 4 khớp và quỹ đạo Descartes

### 3.1 Điểm–điểm (PTP): `ptp(q0, q1, lim, kind)`

Bốn khớp phải bắt đầu và dừng **cùng lúc** để robot đi theo đường thẳng trong không gian khớp, không bị "vẫy". Cách làm:
- Lập **một** profile s(t) cho cả 4 khớp, với giới hạn của s được chuẩn hóa:

$$v_s=\min_i\frac{v_{max,i}}{|\Delta q_i|},\quad a_s=\min_i\frac{a_{max,i}}{|\Delta q_i|},\quad j_s=\min_i\frac{j_{max,i}}{|\Delta q_i|}$$

- Kết quả: khớp "chậm nhất" chạm đúng giới hạn của nó, các khớp còn lại chạy nhẹ hơn.

![Hình 3](quy_dao_scurve/hinh_3_ptp_dong_bo.png)

**Hình 3** là chuyển động PTP từ (0, 0, 0, 0)° đến (60, 30, 45, −30)°, mất 1.95 s:
- J1 và J4 cùng chạm 100 % v_max (hai đường trùng nhau ở hình trên).
- **J4 quyết định gia tốc** (100 % a_max) dù chỉ quay 30°, vì J4 có giới hạn chặt nhất.

### 3.2 Đường thẳng / cung tròn của mũi dao: `cartesian(path, lim, ik)`

1. Lập S-curve trên **độ dài cung** σ(t) của đường đi, với giới hạn của mũi dao: `tool_v`, `tool_a`, `tool_j`.
2. Giải IK tại từng mẫu (2 ms) để được q(t). Hàm `ik_solver` chọn nhánh nghiệm gần nghiệm trước nhất và chỉ nhận nghiệm nằm trong giới hạn mềm.
3. Tính vận tốc, gia tốc, jerk từng khớp bằng sai phân. Nếu có khớp vượt giới hạn, **giãn thời gian** theo hệ số k:

$$k=\max_i\left(\frac{|\dot q_i|}{v_{max,i}},\ \sqrt{\frac{|\ddot q_i|}{a_{max,i}}},\ \sqrt[3]{\frac{|\dddot q_i|}{j_{max,i}}}\right)$$

   rồi lập lại profile với các giới hạn mới v/k, a/k², j/k³. Giãn thời gian k lần thì vận tốc giảm k lần, gia tốc giảm k² lần, jerk giảm k³ lần.

Gần điểm kỳ dị (q3 → 0, ρ → 0), k tăng rất lớn và robot tự đi chậm lại thay vì giật. Nếu thấy k quá lớn, nên đổi đường đi (xem tài liệu workspace).

`Limits.scaled(override)` hoạt động giống nút override tốc độ trên máy CNC. Với override 0.2, thời gian kéo dài 5 lần.

---

## 4. Giới hạn từng khớp

Giá trị khởi đầu, đặt trong `config.ini` mục `[motion_limits]`, tính theo góc thực:

| Khớp | v_max (°/s) | a_max (°/s²) | j_max (°/s³) | T_j = a/j | Lý do |
|---|---|---|---|---|---|
| J1 | 60 | 120 | 1200 | 0.10 s | Quán tính lớn khi duỗi tay (≈ 0.8 kg·m²) |
| J2 | 45 | 90 | 900 | 0.10 s | Gánh mô-men trọng lực lớn nhất (≈ 24 N·m), Harmonic đàn hồi |
| J3 | 60 | 120 | 1200 | 0.10 s | Truyền qua đai, có mode dao động riêng |
| **J4** | **30** | **40** | **200** | **0.20 s** | Chặt nhất, xem 4.2 |
| Mũi dao | 100 mm/s | 400 mm/s² | 4000 mm/s³ | 0.10 s | Áp dụng khi chạy đường Descartes |

### 4.1 Quy tắc chọn jerk: T_j ≥ 1 chu kỳ rung

Khi gia tốc tăng dần trong thời gian T_j, kích thích ở tần số f giảm theo hàm |sin(πfT_j)/(πfT_j)|. Hàm này bằng 0 khi T_j = 1/f, 2/f, …, nên với **T_j ≥ 1/f_rung** mode rung hầu như không bị kích thích (đã thấy ở Hình 2).

Từ đó:

$$j_{max}\le a_{max}\cdot f_{rung}$$

Áp dụng:
- J1–J3: f_rung ước lượng ≈ 10 Hz (Harmonic + tay nhôm), nên T_j = 0.1 s.
- J4: cổ tay nhựa + khe hở hộp số, f_rung ước lượng ≈ 5 Hz, nên T_j = 0.2 s.

**Khi đo được tần số rung thật** bằng gia tốc kế (mục 8), sửa lại theo công thức j_max = a_max·f_đo.

### 4.2 Vì sao J4 chặt nhất

1. **Đàn hồi lớn nhất:** LINK4 và giá kẹp in nhựa mềm hơn nhôm khoảng 25–30 lần, cộng thêm khe hở của hộp số vuông góc (không phải Harmonic). Kết quả là tần số rung thấp nhất trong robot.
2. **Sát giới hạn mô-men:** HF-KP13 có định mức 0.32 N·m. Mô-men trọng lực của spindle ở J4 khoảng 2.6 N·m, nên với tỉ số truyền khoảng 1:10, motor đã dùng gần 80 % định mức chỉ để giữ. Gần như không còn dư cho gia tốc.
3. **Gia tốc J4 tác động thẳng lên spindle 1.5 kg** ở đầu tay và quất mũi dao, nên rung truyền thẳng sang vết cắt.

---

---

## 5. Phía PLC / QD75 và PC

Giao thức PLC, bản đồ thiết bị, tham số QD75 và cách chạy: xem [CAU_TRUC_CODE_PLC.md](../../Mitsubishi_Code/CAU_TRUC_CODE_PLC.md) và [QD75D4_Cau_Hinh.md](../../Mitsubishi_Code/QD75D4_Cau_Hinh.md). Mục 5 đến 9 cũ (giao thức M30/M31/M32, tốc độ tổng hợp) đã chuyển vào `_trash/md_cu/`.
