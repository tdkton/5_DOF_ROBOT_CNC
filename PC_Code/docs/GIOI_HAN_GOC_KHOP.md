# Giới hạn góc khớp chống va chạm cơ khí – robot 4 bậc + spindle (ROBOT_2)

Tài liệu này đánh giá, dựa trên mô hình CAD trong `PC_Code`, **ở những góc khớp nào các part cơ khí của robot đâm vào nhau** (hoặc đâm vào đế, mặt bàn). Từ đó đề xuất giới hạn góc khớp cho phần mềm, công tắc hành trình và cữ chặn cơ khí.

Mọi con số đều do script [tools/joint_limits_check.py](../tools/joint_limits_check.py) tính ra. Hình và số liệu gốc nằm trong [docs/gioi_han_khop/](gioi_han_khop/), file `ket_qua.json`. Khi sửa CAD, chạy lại script để cập nhật (xem mục 9).

> **Hạn chế vươn ra sau (chống gãy cánh tay, khác với chống va chạm ở trên).** Mục `[reach_limit]` trong `config.ini` (`enabled`, `back_margin_mm`): khuỷu J3, cổ tay J4 và mũi dao không được nằm **sau trục đế J1** quá `back_margin_mm` (mặc định 30 mm, đo trong mặt phẳng cánh tay). Tương đương tay trên ngả ra sau không quá khoảng 12° (q2 ≲ +12°; q2 âm là nghiêng ra trước). Muốn tới điểm phía sau thì **xoay đế J1** (±170°), không gập cánh tay ra sau. Quy tắc nằm trong `Config.within_limits(soft=True)` nên áp dụng cho IK, kiểm tra đường đi (`check_path`) và điểm ngẫu nhiên. Điểm nằm đúng phía sau đế (cần quay J1 ≈ 180°) vượt ±170° nên không với tới. Tắt bằng `enabled = false`.
>
> **Ràng buộc góc khi sinh quỹ đạo** (`[generation_limits]`, hiện `max_deg = none, 30, 80, 80` từ 2026-11-27; trước đó `none, 0, 80, 80`): q2 ≤ 30°, q3 ≤ 80°, q4 ≤ 80°. Cùng ngày `[reach_limit] back_margin_mm` đổi 30 → 125,3 (q2 ngả sau ≤ 30°, trước đây 12,2°) và `[soft_limits] z_min_mm` đổi 0 → 50. Sửa tay trong `config.ini`, không sửa trên giao diện; GUI chỉ hiện ghi chú chỉ đọc. Tổng hợp: [docs/11_limit.md](../../docs/11_limit.md). *Câu sau tính với giới hạn CŨ (q2 ≤ 0°, z_min 0), **chưa tính lại** với giới hạn mới:* mũi dao hướng xuống ở độ cao thấp cần q4 > 80° khi điểm ở gần đế, nên khoan sâu (z ≈ 42 mm) chỉ với được từ bán kính ≈ 400 mm trở ra (mặt phẳng ngang, tính từ trục đế). Điểm vi phạm bị bỏ qua và ghi lý do.

> **Quy ước góc.** Mọi góc trong tài liệu là **góc khớp thực** (độ), giống thanh trượt FK trong mô phỏng và giống mục `[joint_limits]` của `config.ini`: $q^{\text{thực}} = 0$ tại **home**, với $q^{\text{DH}} = q^{\text{thực}} + (-90°, 90°, -90°, -90°)$ và chiều quay bằng chiều DH. Nếu sau này đổi `home_offset_deg` / `direction` thì các giới hạn ở đây phải quy đổi lại.

---

## 0. Kết luận nhanh

| Khớp | Va chạm tìm thấy (từ CAD) | **Giới hạn mềm đề xuất** | Ghi chú |
|---|---|---|---|
| J1 (đế) | Không có va chạm khi quay 360° | **−170° … +170°** | Giới hạn do cáp, không do hình học |
| J2 (vai) | LINK2 đâm LINK1 tại **−121.5°** và **+113.5°** | **−115° … +108°** | Giới hạn cứng thật sự duy nhất của một khớp đơn lẻ |
| J3 (khuỷu) | Cụm cổ tay đâm LINK2 với mọi q4 khi q3 ∈ [−117°, −63°] | **−35° … +175°** | Kèm ràng buộc liên hợp với q4 |
| J4 (cổ tay) | Spindle đâm hub khuỷu của LINK2 khi q4 ∈ [−138°, −42°] | **−35° … +175°** | Kèm ràng buộc liên hợp với q3 |
| **Liên hợp** | Spindle gập vào LINK2 khi q3 + q4 nhỏ | **q3 + q4 ≥ 0°** | Chỉ kiểm tra được bằng phần mềm; home (q3 + q4 = 0) còn lề 12.5° |
| **Mặt bàn** | Phụ thuộc q1 (robot đặt sát mép bàn) | Kiểm tra theo vùng cấm Descartes | 5.0 % số tư thế hợp lệ vẫn chạm bàn |

Các giá trị này đã được đưa vào `config.ini` thành mục riêng `[soft_limits]`, và bật/tắt được trong mô phỏng (mục 11). Mục `[joint_limits]` vẫn giữ ±180°, tương ứng chế độ "chưa giới hạn".

```ini
[soft_limits]
enabled = false
min_deg = -170, -115, -35, -35
max_deg = 170, 108, 175, 175
q34_min_deg = 0
```

Kiểm chứng trên lưới 5° của (q1, q2, q3, q4), tức 162 432 tổ hợp (q2, q3, q4) × 69 giá trị q1:
- Trong vùng đề xuất có **0 tư thế tự va chạm** giữa các khâu.
- Có **0 %** tư thế chạm đế.
- Có **5.0 %** tư thế chạm mặt bàn. Các tư thế này phải loại bằng kiểm tra vùng cấm (mục 7).

---

## 1. Dữ liệu đầu vào

### 1.1. Mô hình

- Mesh từng part lấy từ `assets/meshes/*.vtp`, do [tools/build_cad_assets.py](../tools/build_cad_assets.py) tạo từ `CAD_Design/ROBOT_2.STEP`.
- Mỗi part gắn vào hệ khâu của nó theo `assets/cad_report.json`.
- Động học dùng bảng DH trong [robot/kinematics.py](../robot/kinematics.py), với các kích thước $d_1 = 283.6$, $a_1 = 39.8$, $a_2 = 330.3$, $d_2 = -142.2$, $a_3 = 119.8$, $d_t = 250.1$ mm.

Các part được gom thành **khối cứng**, tức các part luôn chuyển động cùng nhau:

| Khối | Part | Hệ khâu | Chuyển động theo |
|---|---|---|---|
| ĐẾ | `BASE` (khung nhôm 4 chân + motor J1) | 0 | cố định |
| BÀN | `bottom` (tấm 800 × 600 × 30 mm) | 0 | cố định |
| K1 | `LINK1` (giá vai + motor J2) | 1 | q1 |
| K2 | `LINK2` (tay trên + motor J3) | 2 | q1, q2 |
| K3 | `LINK3` (cẳng tay) | 3 | q1, q2, q3 |
| K4 | `LINK4` + `partlink4` + `HTNC 800W-1500W` (cổ tay, giá kẹp, spindle) | 4 | q1 … q4 |

**Spindle** (BS52 400 W – 48 VDC, chạy riêng, không phải khớp robot) gắn cứng vào LINK4 qua giá kẹp, nên cả cụm là một khối cứng K4. Trục cắt quay bên trong thân spindle, không làm part nào đổi vị trí và **không gây va chạm**.

### 1.2. Home và ý nghĩa dấu của góc

![Home](gioi_han_khop/anh_home.png)

| Khớp | 0° (home) | Chiều dương |
|---|---|---|
| q2 | Tay trên thẳng đứng | Nghiêng tay trên về **phía trước** (phía cẳng tay chĩa ra lúc home) |
| q3 | Cẳng tay nằm ngang, vuông góc tay trên | Cẳng tay ngóc lên; +90° = duỗi thẳng theo tay trên |
| q4 | Spindle vuông góc cẳng tay (chĩa xuống lúc home) | q4 âm làm spindle quay **ngược về phía khuỷu / tay trên** |

Vì J2, J3, J4 song song, **góc q3 + q4 cho biết hướng của spindle so với tay trên**. Đây là lý do có ràng buộc liên hợp ở mục 5.

### 1.3. Phát hiện ngay từ đầu: tư thế trong file CAD đang bị xuyên part

![Tư thế CAD](gioi_han_khop/anh_tu_the_cad.png)

Tư thế lắp ráp trong `ROBOT_2.STEP` tương ứng với q ≈ (−7.7°, −152.1°, 91.9°, 74.4°, 0).
- Ở tư thế này **LINK2 ngập vào LINK1 hơn 10 mm** (2058 điểm, các điểm đỏ trên hình).
- Hub khuỷu cũng cạ vào mép tấm `bottom`.
- Nguyên nhân: q2 = −152° nằm ngoài giới hạn va chạm −121.5° tìm được ở mục 4.2.

Nghĩa là **robot thật không thể đứng ở tư thế đó**. SolidWorks chỉ ràng buộc (mate) vị trí chứ không kiểm tra va chạm. Hệ quả cho phân tích: không thể lấy tư thế CAD làm tư thế "chuẩn không va chạm", nên chọn **home** làm tư thế tham chiếu (mục 3.3).

---

## 2. Vì sao không chỉ cần một bảng min/max

Va chạm giữa hai khối phụ thuộc vào **các khớp nằm giữa chúng**:

| Cặp khối | Phụ thuộc khớp | Loại |
|---|---|---|
| ĐẾ – K1 | q1 | kề nhau |
| K1 – K2 | q2 | kề nhau |
| K2 – K3 | q3 | kề nhau |
| K3 – K4 | q4 | kề nhau |
| K1 – K3 | q2, q3 | cách 1 khâu |
| K2 – K4 | q3, q4 | cách 1 khâu |
| K1 – K4 | q2, q3, q4 | cách 2 khâu |
| ĐẾ/BÀN – K2, K3, K4 | q1, q2, (q3, q4) | với vật cố định |

- **Cặp kề nhau** chỉ phụ thuộc một khớp, nên cho ra **giới hạn min/max thật**.
- **Các cặp khác** phụ thuộc nhiều khớp cùng lúc, nên cho ra **vùng cấm trong không gian nhiều chiều**.

Một bảng min/max không mô tả được vùng cấm nhiều chiều. Hoặc phải thu hẹp quá mức (mất vùng làm việc), hoặc phải thêm ràng buộc liên hợp và kiểm tra vùng cấm. Tài liệu này làm theo cách thứ hai.

---

## 3. Phương pháp tính

### 3.1. Lấy mẫu bề mặt

- Mỗi mesh được rải điểm đều trên bề mặt, cách nhau khoảng **1.5 mm**. Tổng cộng khoảng 370 000 điểm.
- Mỗi điểm mang theo **pháp tuyến ngoài** của tam giác chứa nó.
- Mọi mesh đều có thể tích dương, tức các mặt hướng ra ngoài nhất quán, nên pháp tuyến dùng được để phân biệt trong/ngoài.

### 3.2. Đo "độ ngập" thay vì khoảng cách

Với điểm $p$ thuộc khối A và khối B, gọi $q$ là điểm gần nhất trên bề mặt B và $n_q$ là pháp tuyến ngoài tại đó:

$$
s = (p - q)\cdot n_q \qquad
\begin{cases}
s \ge 0 & p \text{ nằm ngoài B (khoảng cách } = \lVert p-q\rVert)\\
s < 0 & p \text{ nằm trong B, ngập sâu } |s|
\end{cases}
$$

Phép tính được làm theo **cả hai chiều** (điểm A trong B và điểm B trong A). Điểm gần nhất tìm bằng KD-tree.

**Tiêu chí va chạm:** có ít nhất **5 điểm ngập sâu hơn 2 mm**.

Lý do không dùng "khoảng cách < x mm": hai khâu nối nhau qua ổ bi, mặt bích, trục **luôn chạm nhau** (khoảng cách ≈ 0 ở mọi góc). Đo khoảng cách sẽ báo va chạm khắp nơi. Đo độ ngập thì mặt tiếp xúc chỉ cho $s \approx 0$, còn va chạm thật cho $s$ âm rõ rệt.

Ngưỡng 2 mm và 5 điểm được chọn từ thực nghiệm. Khi quay một khớp tự do, nhiễu lấy mẫu ở mặt tiếp xúc tạo ra tối đa khoảng 1.6 mm và dưới 10 điểm vượt 1 mm. Va chạm thật cho hàng trăm điểm ngập ≥ 2.5 mm ngay khi chớm chạm (ví dụ q2 = +114°: 78 điểm; +115°: 455 điểm).

### 3.3. Loại vùng lắp ghép của cặp kề nhau

Một số part trong CAD được vẽ **chồng lên nhau sẵn**: trục lồng trong lỗ, bulông, ổ bi vẽ đặc. Các điểm này ngập ở mọi góc và không phải va chạm.

Cách lọc:
- Quay khớp nối giữa hai khối tới **home, ±5°, ±10°**.
- Điểm nào ngập > 0.5 mm ở bất kỳ góc nào trong số đó thì bị **loại khỏi phép kiểm tra cho cặp đó**.
- Vùng lắp ghép đồng trục thì ngập như nhau ở mọi góc nên bị loại. Va chạm thật chỉ xuất hiện ở góc lớn nên không bị ảnh hưởng.

Số điểm bị loại khá nhỏ: ĐẾ–K1 khoảng 600–670 điểm (vòng bi xoay đế), các cặp khác 11–114 điểm.

Tư thế tham chiếu là **home** chứ không phải tư thế CAD, vì tư thế CAD đã xuyên part (mục 1.3). Nếu lấy nó làm chuẩn thì vùng va chạm thật cũng bị loại theo.

### 3.4. Đế và mặt bàn: vùng cấm hình hộp

Với các part cố định, mesh được chia thành **lớp cao 15 mm**, mỗi lớp lấy hộp bao (x, y):
- **Đế:** 116 × 200 mm (chân nhôm) từ z = 0 tới 165 mm; phía trên thu lại còn khoảng 116 × 116 rồi 90 × 90 mm (mặt bích, ổ xoay) tới z = 210 mm.
- **Bàn:** x ∈ [−290, 511], y ∈ [−179, 422], z ∈ [−30, 0.5] mm (toạ độ hệ CAD). **Đế đứng cách mép bàn y = −179 chỉ 179 mm**, nên cánh tay có thể vươn ra ngoài mép bàn rồi đi xuống thấp hơn mặt bàn, đúng như tư thế trong CAD.

Cách xét q1: q1 chỉ quay mọi thứ quanh trục đứng của đế, nên **độ cao z và bán kính $r=\sqrt{x^2+y^2}$ của từng điểm không đổi theo q1**.
1. Với mỗi (q2, q3, q4), tính FK một lần ở q1 = 0.
2. Lọc ra các điểm có z thấp và r đủ nhỏ để có thể chạm (thường chỉ vài chục điểm).
3. Quay các điểm đó qua toàn bộ 72 giá trị q1 cùng lúc (ma trận) để biết q1 nào bị chạm.

Điểm dùng cho bước này thưa hơn, cách nhau khoảng 6 mm.

### 3.5. Các bước quét

| Bước | Nội dung | Lưới |
|---|---|---|
| 1 | Từng cặp kề nhau, chỉ quay khớp giữa chúng (khớp khác ở home) | 0.5° trên −180° … +180° |
| 2 | Bản đồ K2–K4 theo (q3, q4) | 2.5° × 2.5° |
| 3 | Lưới (q2, q3, q4) × q1: K1–K3, K1–K4, K2–K4, đế, bàn | 5° (q2 trong vùng tự do của bước 1, q3 ∈ [−60°, 175°]) |
| 4 | Kiểm tra lại vùng đề xuất trên lưới bước 3 | — |

Toàn bộ chạy khoảng 12 phút.

---

## 4. Kết quả từng khớp

![Quét từng khớp](gioi_han_khop/hinh_1_khop_ke_nhau.png)

*Đường đỏ là độ ngập lớn nhất (chặn ở 10 mm); vùng đỏ là va chạm; vùng xanh là giới hạn đề xuất. Riêng q3 và q4 không va chạm khi quay một mình, giới hạn của chúng đến từ mục 5.*

### 4.1. J1: đế xoay

- LINK1 xoay trên ổ đỡ của đế, **không va chạm ở bất kỳ góc nào** trong 360°.
- Đế không cản cánh tay ở mọi góc q1 (mục 6, đế chạm 0 %).
- J1 **không bị giới hạn bởi hình học**. Giới hạn thực tế đến từ:
  - **cáp** motor J2–J4 và cáp spindle đi qua đế: cáp không chịu được xoắn quá 1 vòng nếu không có vòng trượt (slip ring);
  - tránh vùng **±180°** nơi góc bị "quấn" (wrap). Nếu cho phép đi quá ±180°, PLC và IK phải theo dõi số vòng.
- Đề xuất **±170°**. Như vậy tổng hành trình là 340°, và còn 10° mỗi bên cho công tắc hành trình và cữ chặn trước khi tới điểm ±180°.

### 4.2. J2: vai (khớp có giới hạn cứng thật)

- LINK2 (đầu dưới, gần trục vai) đâm vào **tấm đáy của giá vai LINK1** khi nghiêng quá xa:
  - Phía sau: va chạm từ **−122.0°** (36 điểm, ngập 2.4 mm); −121.5° vẫn tự do.
  - Phía trước: va chạm từ **+114.0°** (78 điểm, ngập 2.7 mm); +113.5° vẫn tự do.
- Khoảng tự do: **[−121.5°, +113.5°]**, tổng 235°.

| ![q2 âm](gioi_han_khop/anh_q2_am.png) | ![q2 dương](gioi_han_khop/anh_q2_duong.png) |
|---|---|

Đề xuất **−115° … +108°**, tức lề khoảng **6°** mỗi phía. Điểm va chạm cách trục J2 khoảng 80–90 mm, nên 6° tương ứng khoảng 9 mm khe hở thực. Lề này đủ chứa:
- sai số chế tạo, lắp ráp và độ võng (vài mm);
- quãng phanh khi servo dừng khẩn: ở 60°/s với gia tốc giảm 600°/s², quãng dừng là v²/2a = 3°;
- vị trí công tắc hành trình và cữ cứng nằm giữa giới hạn mềm và điểm va chạm (mục 8).

### 4.3. J3: khuỷu

- LINK3 nằm lệch trục so với LINK2, nên **LINK3 không bao giờ đâm LINK2**: quay đủ 360° vẫn tự do.
- Va chạm đến từ **cụm cổ tay (K4) đâm vào LINK2**:
  - Khi **q3 ∈ [−117°, −63°]** (cẳng tay gập ngược về sát tay trên), cụm spindle đâm LINK2 **với mọi q4**. Đây là vùng cấm tuyệt đối.
  - Khi q3 ∈ [−60°, −48°], chỉ còn một khoảng hẹp q4 không chạm.
- Phía dương, cẳng tay có thể quay qua +180° (cẳng tay chĩa ra sau) tới khoảng +243° (≡ −117°) mới chạm. Nhưng để không phải xử lý góc quấn, giới hạn được giữ trong ±180°.

Đề xuất **−35° … +175°**:
- −35° là chỗ ràng buộc liên hợp q3 + q4 ≥ 0° vẫn còn lề ≥ 6° (mục 5).
- +175° là để không chạm ngưỡng quấn ±180°.

Lưu ý: q3 = +90° (cánh tay duỗi thẳng) là **điểm kỳ dị**. Không cần cấm, nhưng quỹ đạo nên tránh đi qua sát điểm này.

### 4.4. J4: cổ tay

- Cổ tay lắp lệch sang phía bên kia của cẳng tay, nên **LINK3 không chạm cụm cổ tay** dù q4 quay 360°.
- Va chạm là giữa **spindle/giá kẹp (partlink4) và hub khuỷu của LINK2**:
  - Khi **q4 ∈ [−138°, −42°]**, spindle chĩa ngược về phía khuỷu và đâm vào hub khuỷu.
  - Hub khuỷu đồng trục J3, nên dải cấm này **gần như không đổi theo q3** (với q3 ≥ 30°).

![q4 đâm khuỷu](gioi_han_khop/anh_q4_cham_khuyu.png)

Đề xuất **−35° … +175°**:
- −35° cách mép dải cấm −42° là 7°. Với spindle dài khoảng 250 mm, 7° tương ứng khoảng 30 mm ở đầu spindle.
- +175° là để tránh góc quấn. Phía dương thực ra tự do tới khoảng +222° (≡ −138°).

### 4.5. Spindle

Spindle không phải khớp của robot (mục 1.1): nó được điều khiển theo **tốc độ** bằng nguồn/driver 48 VDC riêng, nên không có giới hạn góc. Chỉ cần đi cáp nguồn spindle (và ống khí/làm mát nếu có) đủ dài cho hành trình của J1 và J4.

---

## 5. Ràng buộc liên hợp q3–q4

![Bản đồ q3–q4](gioi_han_khop/hinh_2_q3_q4.png)

Bản đồ trên vẽ va chạm K2–K4 cho mọi cặp (q3, q4) với bước 2.5°.

| Vùng đỏ | Nguyên nhân |
|---|---|
| Dải ngang q4 ∈ [−138°, −42°] | Spindle đâm hub khuỷu (mục 4.4) |
| Dải đứng q3 ∈ [−117°, −63°] | Cẳng tay gập ngược, cụm cổ tay đâm thân LINK2 với mọi q4 (mục 4.3) |
| Đường chéo đi từ (q3 = −60°, q4 = 80°) xuống (q3 = 30°, q4 = −40°) | **Spindle gập vào thân tay trên**. Biên của nó gần như là đường $q_3 + q_4 = \text{const}$, vì q3 + q4 chính là góc của spindle so với tay trên |

Số liệu biên của đường chéo (q4 lớn nhất còn chạm, lưới 3°):

| q3 | −48 | −42 | −30 | −15 | 0 | +15 | +30 |
|---|---|---|---|---|---|---|---|
| q4 biên | +48 | +39 | +21 | +3 | −15 | −27 | −39 |
| q3 + q4 | 0 | −3 | −9 | −12 | −15 | −12 | −9 |

Tổng q3 + q4 ở biên càng âm khi q3 càng gần 0° (−15° tại q3 = 0), và tăng dần khi q3 giảm (−6° tại q3 = −35°, 0° tại q3 = −48°). Vì vậy đề xuất:

$$
\boxed{\;q_3 + q_4 \;\ge\; 0^\circ \qquad\text{và}\qquad q_3 \ge -35^\circ\;}
$$

Quy tắc này được kiểm tra lại bằng mesh với bước 0.5° dọc theo biên $q_4 = \max(-35^\circ, -q_3)$ cho q3 từ −35° tới 60°:

| q3 | −35 | −30 | −20 | −10 | 0 | +10 | +20 | +30 | +35 … +60 |
|---|---|---|---|---|---|---|---|---|---|
| q4 trên biên đề xuất | +35 | +30 | +20 | +10 | 0 | −10 | −20 | −30 | −35 |
| q4 bắt đầu va chạm | +28.5 | +22 | +9.5 | −2 | −12.5 | −22 | −30.5 | −38 | −40.5 … −41 |
| **Lề** | **6.5°** | 8° | 10.5° | 12° | **12.5°** | 12° | 10.5° | 8° | 5.5–6° |

- Lề nhỏ nhất là **5.5°**, nằm ở đoạn spindle chĩa về hub khuỷu (q4 = −35°).
- **Home** (q3 = q4 = 0, tổng = 0°) nằm đúng trên biên nhưng còn lề **12.5°** tới va chạm thật.
- Không chọn q3 thấp hơn −35°, vì dưới khoảng −48° biên tăng rất nhanh (q3 = −60° thì tổng tới +21°).
- Với q3 ≥ 35°, ràng buộc $q_4 \ge -35^\circ$ chặt hơn và tự thay thế quy tắc trên.

Vùng xanh trên hình là vùng cho phép cuối cùng: $q_4 \ge \max(-35^\circ,\; -q_3)$.

> Bản đầu của tài liệu này dùng q3 + q4 ≥ 5° và q3 ≥ −45°. Quy tắc đó loại mất chính tư thế home (tổng = 0°), nên đã được thay bằng quy tắc trên khi đưa vào mô phỏng.

![Gập q3 + q4 < 0](gioi_han_khop/anh_q3q4_gap.png)

*Ví dụ vi phạm: q3 = −30°, q4 = 20° (tổng −10°), spindle đâm vào thân tay trên (điểm đỏ).*

**Cài đặt trong phần mềm:** công tắc hành trình không làm được ràng buộc này vì nó liên quan đến hai trục. Nó phải được kiểm tra:
- trong IK và trình lập quỹ đạo: loại nghiệm hoặc điểm vi phạm trước khi gửi xuống PLC;
- trong PLC: mỗi chu kỳ, nếu (vị trí lệnh q3 + q4) < 0° thì dừng cả hai trục.

---

## 6. Va chạm với đế và mặt bàn

![Đế và bàn](gioi_han_khop/hinh_3_de_ban.png)

*Mỗi ô (q1, q2) cho biết bao nhiêu % tổ hợp (q3, q4) hợp lệ (đã thoả mục 4–5) làm robot chạm đế (trái) hoặc mặt bàn (phải).*

### 6.1. Đế

Trong vùng đề xuất, đế **gần như không bao giờ bị chạm**: tổng 0.0 %, chỉ lác đác vài tổ hợp khi q2 ≤ −110°. Nguyên nhân là mặt phẳng cánh tay lệch 142 mm sang bên so với trục đế ($d_2$), và đầu dưới LINK2 không xuống tới ngang khung đế trong khoảng q2 cho phép. Đế không đặt thêm giới hạn nào.

### 6.2. Mặt bàn: phụ thuộc q1

Mặt bàn chặn **5.0 %** số tư thế hợp lệ. Mức độ thay đổi mạnh theo hướng q1:

- **Ngả ra sau (q2 ≤ −75°):**
  - Khi q1 ∈ [−70°, −20°], gần như **không chạm**: cánh tay vươn ra **ngoài mép bàn y = −179** nên được phép đi xuống thấp hơn mặt bàn. Đây chính là vùng làm việc mà tư thế CAD hướng tới.
  - Khi q1 ∈ [+45°, +150°], tỉ lệ chạm lên tới **60–70 %**, vì dưới tay robot là mặt bàn.
- **Ngả ra trước (q2 ≥ +80°):** chạm khoảng 20–30 % khi q1 ∈ [−100°, +60°].
- **q2 ∈ [−70°, +75°]:** không bao giờ chạm bàn.

Kết luận: **không nên cấm bàn bằng giới hạn min/max**. Ví dụ, để không bao giờ chạm bàn thì phải cấm q2 < −70° ở mọi q1, và như thế mất luôn vùng làm việc ngoài mép bàn. Thay vào đó dùng **vùng cấm Descartes** (mục 7).

---

## 7. Kiểm tra vùng cấm Descartes (đề xuất cài đặt)

Mỗi tư thế q (mỗi điểm quỹ đạo, trước khi gửi xuống PLC) được kiểm tra như sau:

1. FK ra vị trí của một số **điểm kiểm tra** trên cánh tay, mỗi điểm kèm bán kính bao $r_k$. Ví dụ:
   - tâm khuỷu (r ≈ 45 mm);
   - tâm cổ tay (r ≈ 45 mm);
   - đầu spindle phía sau và giữa thân spindle (r ≈ 55 mm);
   - mũi dụng cụ (r ≈ 10 mm).
2. Với mỗi điểm $p_k$:
   - **Mặt bàn:** nếu $(x_k, y_k)$ nằm trong hình chữ nhật mặt bàn (nới thêm $r_k$) thì yêu cầu $z_k \ge z_{\text{bàn}} + r_k + 10\text{ mm}$.
   - **Đế:** nếu $z_k < 210 + r_k$ thì yêu cầu $(x_k, y_k)$ nằm ngoài hình chữ nhật đế nới thêm $r_k + 10$ mm.
3. Vi phạm thì loại tư thế (trong lập quỹ đạo), hoặc dừng (trong PLC).

Kiểm tra này nên làm ở **PC** khi lập quỹ đạo, cùng chỗ với IK và bước chia đoạn cho QD75. Hàm `zone_hits` trong script phân tích làm đúng việc này với lưới điểm dày hơn và có thể dùng lại.

Toạ độ ở đây là **hệ CAD/DH**. Giao diện mô phỏng hiển thị hệ thực với trục Y lật (`flip_y = true`), nên khi nhập kích thước bàn theo hệ thực thì phải đổi dấu y.

---

## 8. Ba lớp bảo vệ đề xuất cho robot thật

Thứ tự từ trong ra ngoài, mỗi lớp là dự phòng cho lớp trước:

```
vùng làm việc ── giới hạn mềm ── công tắc hành trình ── cữ chặn cơ khí ── VA CHẠM
                 (phần mềm/PLC)  (FLS/RLS → QD75)        (cao su/thép)
```

| Khớp | Giới hạn mềm | Công tắc hành trình (đề xuất) | Cữ chặn cứng (đề xuất) | Va chạm (CAD) |
|---|---|---|---|---|
| J1 | ±170° | ±174° | ±177° | — (cáp) |
| J2 | −115° / +108° | −118° / +111° | −120° / +112.5° | −121.5° / +113.5° |
| J3 | −35° / +175° | −45° / +178° | −55° / +182° | −60° (tuỳ q4), −63° (mọi q4) / +243° |
| J4 | −35° / +175° | −38° / +178° | −40° / +182° | −42° / +222° |

Ghi chú:
- **Giới hạn mềm** đặt ở hai nơi:
  - `config.ini [joint_limits]` cho mô phỏng và IK;
  - tham số **software stroke limit** của QD75 (Pr.12/Pr.13) cho máy thật, đơn vị xung: $\text{xung} = q^{\text{thực}}\,[°] \times \dfrac{\text{tỉ số truyền} \times \text{xung/vòng motor}}{360}$ + offset home.
- **Công tắc hành trình** nối vào FLS/RLS của QD75 hoặc LSP/LSN của driver. Phải đặt **trước cữ cứng**, và quãng phanh từ công tắc tới cữ (2–3°) phải lớn hơn quãng dừng ở tốc độ tối đa.
- **Cữ cứng** của J2 là quan trọng nhất, vì đây là va chạm thật giữa hai khâu đặt sát nhau. Lề tới điểm va chạm chỉ khoảng 1–1.5°, nên cữ nên có đệm đàn hồi.
- **Ràng buộc q3 + q4 ≥ 0° và vùng cấm bàn** chỉ thực hiện được bằng phần mềm (mục 5, 7). Công tắc không bảo vệ được hai trường hợp này.

---

## 9. Giới hạn của phân tích và việc cần kiểm tra trên máy thật

1. **CAD có thể thiếu chi tiết:** cáp, đầu nối, ống khí/làm mát, máng cáp, bulông nhô ra… Các thứ này thường làm giảm khoảng tự do. Cáp đi qua khớp J2–J4 đặc biệt cần chú ý.
2. **Độ phân giải:**
   - lưới 0.5° khi quét từng khớp;
   - 2.5° cho bản đồ q3–q4;
   - 5° cho quét nhiều khớp;
   - điểm mẫu cách 1.5 mm; ngưỡng ngập 2 mm.

   Các va chạm "sượt" dưới khoảng 2 mm có thể không bị phát hiện. Lề 5–7° ở trên được chọn lớn hơn nhiều so với sai số này.
3. **Home và chiều quay chưa được xác nhận trên máy thật** (`home_offset_deg = -90, 90, -90, -90, 0`, `direction = 1, …`). Nếu khi homing, một khớp quay ngược chiều mô phỏng, thì giới hạn min/max của khớp đó phải đổi dấu và hoán vị.
4. **Đế và bàn** được xấp xỉ bằng hộp bao theo lớp 15 mm, tức hơi bảo thủ (các khe giữa chân nhôm bị coi là đặc).
5. **Kiểm tra thực tế nên làm:** chạy từng khớp thật chậm (≤ 5°/s, giảm mô-men giới hạn) tới gần giới hạn mềm, quan sát khe hở thực, rồi mới chỉnh công tắc và cữ.

---

## 10. Chạy lại phân tích

```bat
cd PC_Code
.venv\Scripts\python.exe tools\joint_limits_check.py             :: lưới 5°, khoảng 12 phút
.venv\Scripts\python.exe tools\joint_limits_check.py --step 10   :: lưới 10°, nhanh để thử
```

- Giới hạn đề xuất và ràng buộc liên hợp được khai báo ở đầu script: `PROPOSED_MIN`, `PROPOSED_MAX`, `COUPLE_MIN`.
- Sau khi sửa CAD hoặc đổi giới hạn, chạy lại và xem dòng *"tu va cham trong vung de xuat"*. Mọi giá trị phải bằng **0**.
- Kết quả và hình được ghi đè vào `docs/gioi_han_khop/`.

| File | Nội dung |
|---|---|
| [tools/joint_limits_check.py](../tools/joint_limits_check.py) | Script phân tích va chạm và kiểm tra giới hạn |
| [gioi_han_khop/ket_qua.json](gioi_han_khop/ket_qua.json) | Số liệu: khoảng tự do từng khớp, giới hạn đề xuất, kết quả kiểm tra |
| `gioi_han_khop/hinh_*.png` | Đồ thị quét khớp, bản đồ q3–q4, bản đồ đế/bàn |
| `gioi_han_khop/anh_*.png` | Ảnh các tư thế va chạm (điểm đỏ = phần bị ngập) |
| [LY_THUYET_ROBOT_4DOF.md](LY_THUYET_ROBOT_4DOF.md) | Lý thuyết DH, FK, IK dùng trong phân tích |

---

## 11. Dùng trong mô phỏng

Khung **"Giới hạn khớp / workspace"** ở cột phải của cửa sổ mô phỏng có hai tuỳ chọn.

### 11.1. Ô "Giới hạn mềm chống va chạm"

Khi bật, mô phỏng đọc giới hạn từ `config.ini [soft_limits]`:
- Khoảng các thanh trượt FK thu về giới hạn mềm.
- Kéo một khớp làm q3 + q4 < 0° thì **q4 tự bị đẩy lên** đúng biên, để spindle không gập vào tay trên.
- **Mặt phẳng z = `z_min_mm`** (mặc định 0, tức mặt trên của bàn, chỗ chân đế đứng): **không part nào của robot** (khâu 1–4, kể cả giá kẹp và spindle) được xuống thấp hơn. Kéo thanh trượt làm robot vượt xuống thì **thanh trượt bị trả về vị trí cũ**, và thanh trạng thái báo *"Chặn: robot sẽ xuống dưới mặt phẳng z = 0 mm"*. Nếu lúc bật ô này robot đã ở dưới mặt phẳng, vẫn được kéo để đưa robot lên.
- IK chỉ nhận nghiệm nằm trong giới hạn mềm (gồm cả q3 + q4 và mặt phẳng z). Không có nghiệm hợp lệ thì điểm đích chuyển đỏ và thanh trạng thái báo *"ngoài GIỚI HẠN MỀM"*. (Nút "Demo vòng tròn" đã bị gỡ khỏi giao diện.)
- Bảng thông tin hiện:
  - giá trị q3 + q4;
  - **z thấp nhất của toàn bộ robot** ở tư thế hiện tại;
  - kiểm tra **vùng cấm đế/bàn** cho 3 điểm (tâm cổ tay, giữa thân spindle, mũi dụng cụ);
  - dấu `!` ở các nghiệm IK vượt giới hạn mềm.

Khi tắt, mô phỏng dùng `[joint_limits]` (±180°) như trước. Giá trị `enabled` trong `[soft_limits]` là trạng thái của ô này lúc khởi động.

### 11.2. Ô chọn "Workspace"

| Lựa chọn | Nội dung |
|---|---|
| Workspace: ẩn | Không vẽ |
| Workspace: chưa giới hạn | Tập điểm mũi dụng cụ tới được với `[joint_limits]` (màu xanh dương) |
| Workspace: giới hạn mềm + vùng cấm đế/bàn | Với `[soft_limits]`, q3 + q4 ≥ 0°, **toàn bộ robot ở trên mặt phẳng z = 0**, và mũi dụng cụ không nằm trong đế (màu xanh lá) |

**Cách kiểm tra mặt phẳng z nhanh** ([robot/floor.py](../robot/floor.py)):
- J1 quay quanh trục đứng nên không làm đổi z.
- J2, J3, J4 song song, nên hướng của khâu k so với phương thẳng đứng chỉ phụ thuộc tổng góc $\varphi_k$ ($t_2$; $t_2+t_3$; $t_2+t_3+t_4$). Do đó:

$$
z_{\min,k} = z(O_k) + f_k(\varphi_k), \qquad f_k(\varphi) = \min_{v}\; R_{0k}(\varphi)[2,:]\cdot v
$$

với $v$ là các đỉnh bao lồi (convex hull) của mesh khâu k. Hàm $f_k$ được lập bảng một lần (bước 0.25°, mất 0.2 s), sai số dưới 0.5 mm so với tính trực tiếp trên mesh. Sau đó mỗi tư thế chỉ còn vài phép tra bảng, nên áp được cho cả thanh trượt (mỗi lần kéo) lẫn hàng triệu tư thế khi tính workspace.

Cách tính được chọn để **nhẹ nhất có thể** ([robot/workspace.py](../robot/workspace.py)):

1. Vì J2, J3, J4 song song, mũi dụng cụ là $p = R_z(q_1)\,(\rho,\,-d_2,\,z)$, trong đó $(\rho, z)$ chỉ phụ thuộc (q2, q3, q4):
   $\rho = a_1 + a_2\cos t_2 + a_3\cos(t_2+t_3) + d_t\cos\psi$, $\;z = d_1 + a_2\sin t_2 + a_3\sin(t_2+t_3) + d_t\sin\psi$, với $\psi = t_2+t_3+t_4$.
   Quét (q2, q3, q4) bước 1° bằng numpy, rồi đánh dấu các ô 6 mm của **ảnh 2D (ρ, z)** mà mũi dụng cụ tới được.
2. Với từng voxel 10 mm của không gian 3D, suy ngược $\rho = \pm\sqrt{x^2+y^2-d_2^2}$ và q1. Voxel thuộc workspace nếu ô (ρ, z) tới được và q1 nằm trong giới hạn. Không cần quét q1 bằng vòng lặp.
3. Lấy **mặt bao** (marching cubes) rồi giảm còn khoảng 50 000 tam giác, vẽ bán trong suốt và dùng chung cho cả 4 khung nhìn.

Mỗi chế độ chỉ tính **một lần** khi chọn lần đầu (khoảng 1–3 s). Các lần sau chỉ bật/tắt hiển thị nên không làm chậm thao tác FK/IK.

Mặt phẳng z = 0 được xét cho **toàn bộ robot**, vì nó không phụ thuộc q1. Vùng cấm đế thì chỉ xét **mũi dụng cụ**.

Lưu ý: với mặt phẳng z = 0, robot **không còn với ra ngoài mép bàn để đi xuống thấp hơn mặt bàn** như phân tích ở mục 6.2. Nếu muốn cho phép lại, đặt `z_min_mm` âm (ví dụ −400) hoặc tắt giới hạn mềm.
