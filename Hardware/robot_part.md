# Các part của robot (từ mô hình CAD trong mô phỏng)

Tài liệu chỉ rõ từng part cơ khí của robot, dùng ảnh render từ mô phỏng (CAD `CAD_Design/ROBOT_2.STEP`). Mục đích:

- thống nhất **tên gọi** giữa CAD, mô phỏng và tài liệu;
- biết part nào **quay theo khớp nào**;
- điền **vật liệu và khối lượng thật** của từng part (bảng ở mục 4). Hiện tại mô phỏng đang coi mọi part là nhôm đặc,
  nên khối lượng và mô-men trong
  [QUY_HOACH_QUY_DAO_KY_DI_WORKSPACE.md](../PC_Code/docs/QUY_HOACH_QUY_DAO_KY_DI_WORKSPACE.md) chỉ là ước lượng.

Ảnh và số liệu do [ve_hinh_part.py](../PC_Code/tools/ve_hinh_part.py) tạo ra. Robot được chụp ở tư thế
q = (25°, −20°, 40°, −20°) để các khâu tách nhau, dễ nhìn.

---

## 1. Toàn bộ robot

![Tổng thể](robot_part/hinh_1_tong_the.png)

Lắp ráp `ROBOT_2` gồm 8 part cấp 1. Trong đó LINK1 và spindle là cụm lắp ráp có chi tiết con, các part còn lại là
một khối đặc duy nhất.

| Part (tên trong CAD) | Khâu | Quay theo | Vai trò |
|---|---|---|---|
| `BASE` | 0 | cố định | Đế: khung chân + tấm đế + ổ quay J1 |
| `bottom` | 0 | cố định | Mặt bàn 800 × 600 × 30 mm (chỉ để hiển thị) |
| `LINK1` (cụm) | 1 | J1 | Cụm vai: motor + giảm tốc dẫn động **J2** |
| `LINK2` | 2 | J1, J2 | Tay trên (có motor gắn liền, xem 3.2) |
| `LINK3` | 3 | J1 … J3 | Cẳng tay |
| `LINK4` | 4 | J1 … J4 | Đĩa nối cổ tay |
| `partlink4` | 4 | J1 … J4 | Giá kẹp spindle |
| `HTNC 800W-1500W` | 4 | J1 … J4 | Spindle **trong CAD** (phi 65); spindle thật là BS52 400 W (phi 52) |

## 2. Vị trí từng part

![Từng part](robot_part/hinh_2_tung_part.png)

---

## 3. Chi tiết theo từng khâu

### 3.0. Khâu 0: đế cố định

![Khâu 0](robot_part/hinh_3_khau_0.png)

`BASE` là **một khối** trong CAD, nhưng tách theo vật thể liền thì gồm:

- 4 chân nhôm định hình 30×30×150, tấm đế nhôm 200×115×10 có 4 lỗ ô-van để bắt xuống bàn;
- **cụm ổ quay / giảm tốc J1** (Ø115 × 56, không có mã trong CAD) cùng 3 vành bích nhôm trên tấm đế;
- **servo HG-KR43 (motor J1)** treo dưới tấm đế, giữa các chân. Vật thể này có thể tích đúng bằng motor HG-KR43 ở
  cụm vai.

### 3.1. Khâu 1: cụm vai (quay theo J1)

![Khâu 1](robot_part/hinh_3_khau_1.png)

`LINK1` là một **cụm lắp ráp**, gồm các chi tiết con:

| Chi tiết con (tên trong CAD) | Nhận dạng | Kích thước bao (mm) |
|---|---|---|
| `noi_base_join1` | Tấm nối, bắt lên mặt quay của ổ J1 | 164 × 151 × 10 |
| `bat_noi_joint1_chuan` | Bát gá motor dựng đứng + 4 trụ đồng `tru_dong_m6_12` (M6 × 12) | 120 × 100 × 32 |
| `hg-kr43_ joint1` | **Servo Mitsubishi HG-KR43** (400 W), nằm ngang | 132 × 74 × 60 |
| `dau_noi_servo_20` | Khớp nối trục motor – giảm tốc. Nằm khuất trong bát gá nên không có nhãn trên ảnh | 43 × 36 × 35 |
| `shf-20-xxx-2uh` | **Bộ giảm tốc Harmonic Drive SHF-20, dạng unit 2UH**. "xxx" là chỗ ghi tỉ số truyền, CAD để trống | Ø95 × 56 |

**Nhận xét quan trọng:**

- Motor trong cụm này nằm **ngang** và nối qua khớp nối vào bộ giảm tốc, mà mặt ra của bộ giảm tốc đỡ tay trên LINK2.
  Như vậy đây là **cụm dẫn động khớp vai J2**, dù tên file là "joint1". Motor J1 nằm trong BASE.
- J2 dùng **giảm tốc sóng biến dạng (Harmonic Drive)**. Bộ này có tỉ số truyền lớn, khe hở gần bằng 0, và **cần biết
  đúng tỉ số** (mã đầy đủ ghi trên nhãn, ví dụ SHF-20-**50**-2UH) để tính mô-men và quy đổi xung.
- Theo [Hardware_Design.md](Hardware_Design.md), J1–J3 dùng driver **MR-JE-40A**. Dòng MR-JE thường đi với motor
  HG-KN / HG-SN, không phải HG-KR. Cần kiểm tra lại nhãn motor thật của J2.

### 3.2. Khâu 2: tay trên (quay theo J2)

![Khâu 2](robot_part/hinh_3_khau_2.png)

`LINK2` là **một khối đặc** trong CAD, nhưng trên ảnh thấy rõ nó gộp nhiều chi tiết:

- hai tấm tay trên dài (khoảng 380 mm), giữa có rãnh, là đường đi của **dây đai**;
- một **motor** gắn ở phần dưới, gần vai, chĩa ra một bên. Đây là motor dẫn động J3;
- **puly và moay-ơ** ở đầu trên (khuỷu), nơi nối với LINK3.

Như vậy J3 nhiều khả năng được **truyền bằng đai** từ motor gần vai lên khuỷu, phù hợp với sơ đồ
`System_Diagram/Thuan_Man_CNCRobot.png`. Đặt motor gần vai giúp giảm tải trọng lực cho J2. Cần xác nhận tỉ số puly.

### 3.3. Khâu 3: cẳng tay (quay theo J3)

![Khâu 3](robot_part/hinh_3_khau_3.png)

`LINK3` là **một khối đặc**: thân hộp dài có vát cạnh và một **mặt bích tròn lớn** (khoảng Ø134 mm) ở phía khuỷu.
Hình dạng thân giống vỏ motor hoặc hộp giảm tốc. Có thể nó chứa cơ cấu dẫn động J4 (driver MR-J3-10B, 100 W), **cần xác
nhận** trên robot thật.

### 3.4. Khâu 4: cổ tay, giá kẹp và spindle (quay theo J4)

![Khâu 4](robot_part/hinh_3_khau_4.png)

| Part | Nhận dạng | Kích thước bao (mm) |
|---|---|---|
| `LINK4` | Đĩa nối mặt ra của khớp cổ tay | 74 × 73 × 24 |
| `partlink4` | Giá kẹp spindle: khung hộp 2 tầng, mặt bích nối LINK4, và một **ống cong** từ cổ tay xuống đỉnh spindle (có thể là đường dẫn cáp) | 252 × 136 × 113 |
| `HTNC 800W-1500W` | Spindle trong CAD: HTNC 800 W – 1.5 kW, phi 65 | 255 × 110 × 72 |

> Spindle thật là **BS52 400 W – 48 VDC – 12000 rpm, phi 52** (ảnh `Device_Img/spindle BS52 400w.jpg`), nhỏ và nhẹ
> hơn part trong CAD. Giá kẹp `partlink4` trong CAD đang khớp với spindle phi 65: cần kiểm tra lại giá kẹp thật.

---

## 4. Bảng vật liệu – khối lượng (cần điền)

Cột "nếu nhôm" và "nếu thép" là thể tích CAD nhân khối lượng riêng (2.70 và 7.85 g/cm³), để đối chiếu. Hai cột cuối để
điền **số thật**: vật liệu theo bản vẽ / gia công, và khối lượng cân được.

| Part / chi tiết | Khâu | Thể tích CAD | Nếu nhôm | Nếu thép | Vật liệu thật | Khối lượng cân |
|---|---|---|---|---|---|---|
| BASE (cả cụm: chân, tấm, ổ J1, khối dưới) | 0 | 1036 cm³ | 2.80 kg | 8.14 kg | | |
| LINK1 / `noi_base_join1` | 1 | 167 cm³ | 0.45 kg | 1.31 kg | | |
| LINK1 / `bat_noi_joint1_chuan` (+ 4 trụ M6) | 1 | 80 cm³ | 0.22 kg | 0.63 kg | | |
| LINK1 / `hg-kr43_ joint1` (servo) | 1 | 326 cm³ | — | — | motor | theo catalog / cân |
| LINK1 / `dau_noi_servo_20` | 1 | 15 cm³ | 0.04 kg | 0.12 kg | | |
| LINK1 / `shf-20-xxx-2uh` (Harmonic) | 1 | 219 cm³ | — | — | giảm tốc | theo catalog |
| LINK2 (tấm tay trên + motor J3 + puly) | 2 | 844 cm³ | 2.28 kg | 6.62 kg | | |
| LINK3 | 3 | 356 cm³ | 0.96 kg | 2.80 kg | | |
| LINK4 | 4 | 59 cm³ | 0.16 kg | 0.47 kg | | |
| partlink4 (giá kẹp) | 4 | 457 cm³ | 1.23 kg | 3.59 kg | | |
| Spindle BS52 thật (thay HTNC trong CAD) | 4 | — | — | — | — | ≈ 1.5 kg (thông số nhà bán, nên cân) |

Ghi chú:

- Motor và bộ giảm tốc **không** phải khối đặc đồng chất. Hãy dùng khối lượng trong catalog (hoặc cân), đừng dùng
  thể tích × khối lượng riêng.
- LINK2 và BASE gộp nhiều vật liệu (tấm nhôm, motor, puly, ổ bi) trong một khối. Nếu được, cân riêng motor rồi cân
  phần còn lại.
- Part in 3D (PLA/PETG ≈ 1.2–1.3 g/cm³, thường in rỗng) nhẹ hơn nhôm rất nhiều: nên ghi rõ vật liệu và % điền đầy
  (infill).
- Sau khi điền bảng, mô phỏng sẽ được cập nhật khối lượng theo số thật. Mô-men trọng lực và tỉ số truyền tối thiểu trong
  tài liệu quy hoạch quỹ đạo cũng sẽ được tính lại.

---

## 5. Tạo lại ảnh

```bat
cd PC_Code
.venv\Scripts\python.exe tools\ve_hinh_part.py
```

Mất khoảng 1–2 phút. Kết quả nằm trong `Hardware/robot_part/`: các ảnh `hinh_*.png` và `parts.json` (kích thước, thể
tích, khối lượng nếu là nhôm hoặc thép của từng chi tiết). Khi sửa CAD (ví dụ thay spindle BS52), chạy lại lệnh này.
