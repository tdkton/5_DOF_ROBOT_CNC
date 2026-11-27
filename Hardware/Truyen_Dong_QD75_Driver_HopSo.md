# Chuỗi truyền động QD75D4 → Driver MR-JE / MR-J3 → Motor → Hộp số: quy đổi xung, tốc độ và góc khớp

Tài liệu này quy đổi đầy đủ từ **giá trị lệnh trong QD75D4** ra **xung gửi tới driver**, **vòng quay motor** và
**góc khớp sau hộp số**. Từ đó tính ra tốc độ, gia tốc và giới hạn cần cài cho từng trục.

Nguồn số liệu:
- [Hardware_Design.md](Hardware_Design.md): thứ tự trục và tỉ số truyền.
- [Hardware_Configuration/](Hardware_Configuration/): ảnh chụp tham số QD75D4 (GX Works2) và driver (MR Configurator2).
- [PC_Code/config.ini](../PC_Code/config.ini), mục `[drive]` và `[motion_limits]`.

Code dùng các công thức này: [robot/drive.py](../PC_Code/robot/drive.py). Cửa sổ **"Bảng truyền động"**
trong mô phỏng hiển thị các con số này theo thời gian thực.

---

## 0. Tóm tắt các phát hiện quan trọng

| # | Phát hiện | Mức độ | Việc cần làm |
|---|---|---|---|
| 1 | **Thứ tự trục QD75 ≠ thứ tự khớp**: khớp 1 = Axis 2, khớp 2 = Axis 1, khớp 3 = Axis 4, khớp 4 = Axis 3 | **Nghiêm trọng**: code cũ ghi đích khớp 1 vào Axis 1 (là khớp 2) | ✅ Đã sửa: `config.ini` có `qd75_axis = 2, 1, 4, 3`; `qd75_trajectory.py` ghi và đọc theo đúng trục |
| 2 | **Bánh răng điện tử QD75 = 0.5 trong ảnh chụp ban đầu** (Pr.3 = 20 000). File `ThuanMan_RobotCNC.gxw` hiện đã là Pr.3 = 10 000 (gear 1), cần ghi xuống module và kiểm tra: 1 đơn vị lệnh chỉ ra 0.5 xung nếu còn 20 000 | **Nghiêm trọng**: robot chạy **một nửa góc** lệnh | Đặt **Pr.3 = 10 000** trong GX Works2, rồi sửa `qd75_al` trong `config.ini`. Code **tự chặn gửi** cho tới khi sửa |
| 3 | Thời gian tăng tốc 1 000 ms **như nhau cho 4 trục**, kiểu **hình thang** | Cao: J4 tăng tốc 360 °/s², gấp **9 lần** giới hạn 40 °/s² | Đặt riêng từng trục (mục 6), bật S-curve |
| 4 | Giới hạn hành trình mềm Pr.12/13 đang là ±2³¹ (**coi như tắt**) | Cao | Cài theo mục 7 |
| 5 | Mức báo lệch vị trí quá mức của driver = 0 (mặc định, khoảng 3 vòng motor) → J4 lệch **54°** mới báo | Cao | Đặt **theo bậc tốc độ** (0.5 vòng sẽ báo giả khi chạy nhanh), xem [Safety.md mục 8.5.2](../Safety.md) |
| 6 | JOG 20 000 pps → J4 chạy tay **36 °/s**, vượt v_max 30 °/s | Trung bình | JOG khoảng 10 °/s, mục 6.3 |
| 7 | Nội suy 4 trục dùng **tốc độ trục chuẩn** (Pr.20 = 1, bắt buộc); trục chuẩn do PC chọn mỗi chuyển động (không còn cố định Axis 1) | Trung bình | Pr.8 từng trục theo mục 8.3 Safety.md (không cần 300 000 cho Axis 1); PC kiểm Pr.8 từng trục vì trục đối tác có thể nhanh hơn tốc độ đặt |
| 8 | Bộ làm mượt lệnh vị trí của driver = 0 ms | Trung bình | Đặt khoảng 50 ms (khử bậc thang đoạn 50 ms) |

---

## 1. Cấu hình hiện tại (đọc từ ảnh chụp)

### 1.1. Ánh xạ khớp – trục – driver – hộp số

| Khớp vật lý | Trục GX Works2 | Driver | Vị trí trong tủ | Hộp số N | Motor (cần xác nhận nhãn) |
|---|---|---|---|---|---|
| **J1** (đế) | **Axis 2** | MR-JE-40A | driver 4 | **1:120** | 400 W, họ HG-K (chưa xác nhận nhãn; CAD ghi HG-KR43) |
| **J2** (vai) | **Axis 1** | MR-JE-40A | driver 3 | **1:100** | 400 W, họ HG-K (chưa xác nhận nhãn; CAD ghi HG-KR43) |
| **J3** (khuỷu) | **Axis 4** | MR-JE-40A | driver 2 | **1:100** | 400 W, họ HG-K (chưa xác nhận nhãn; CAD ghi HG-KR43) |
| **J4** (cổ tay) | **Axis 3** | MR-J3-10A | driver 1 | **1:20** | 100 W, họ HF-KP13 |

### 1.2. Tham số QD75D4 (giống nhau cả 4 trục)

| Tham số | Giá trị | Ý nghĩa |
|---|---|---|
| Pr.1 Unit setting | 3: pulse | Lệnh tính bằng xung |
| Pr.2 No. of pulses per rotation (AP) | 10 000 pulse | |
| Pr.3 Movement amount per rotation (AL) | **20 000 pulse** (ảnh ban đầu); file .gxw hiện **10 000** | ✅ nếu đã ghi xuống module |
| Pr.4 Unit magnification (AM) | ×1 | |
| Pulse output mode | PULSE/SIGN | Khớp với driver "pulse train with sign" |
| Rotation direction | Tăng giá trị khi phát xung thuận | |
| Pr.8 Speed limit | 200 000 pulse/s | |
| Acceleration / Deceleration time 0 | 1 000 ms | |
| Acceleration / deceleration process | **Hình thang** | S-curve ratio 100 % (chưa dùng) |
| Software stroke limit | ±2 147 483 647 | Coi như tắt |
| Command in-position width | 100 pulse | |
| Torque limit setting | 300 % | |
| Interpolation speed designation (Pr.20) | **Tốc độ trục chuẩn (1)** | Bắt buộc với nội suy 4 trục, nếu không lỗi 523 |
| Output logic, command pulse | Negative logic | Khớp với driver |
| JOG speed limit | 20 000 pulse/s | |

### 1.3. Tham số driver (ảnh Axis 1, MR Configurator2)

| Tham số | Giá trị |
|---|---|
| Number of command input pulses per revolution | **10 000 pulse/rev** |
| Pulse train | Pulse train with sign, negative logic |
| Pulse train filter | 1 Mpulse/s or less |
| In-position range | 100 (đơn vị xung lệnh) |
| Error excessive alarm level | 0 rev (mặc định), đơn vị 1 rev |
| Position command accel./decel. filter | Primary delay, **0 ms** |

> Mới có ảnh của **một** driver (Axis 1). Cần kiểm tra 3 driver còn lại, nhất là **MR-J3-10A** của J4, cũng đặt 10 000
> xung/vòng (tham số PA05).

---

## 2. Chuỗi quy đổi

```
 Lệnh QD75 c ─[điện tử gear QD75: AP/(AL·AM)]→ xung p ─[driver: 10 000 xung/vòng]→ motor θm ─[hộp số 1:N]→ khớp q
 (đơn vị Pr.1)                                  (PULSE/SIGN)                        (vòng)                       (độ)
                                                        └─ driver tự nhân điện tử gear nội bộ:
                                                           encoder khoảng 131 072 (HG-K, chưa xác nhận) / 262 144 (HF-KP) xung/vòng
```

Công thức theo từng khớp (dir = ±1 là chiều quay):

$$
p = c\cdot\frac{AP}{AL\cdot AM},\qquad
\theta_m\,[\text{vòng}] = \frac{p}{10\,000},\qquad
q\,[°] = \frac{360\,\theta_m}{N}
\quad\Longrightarrow\quad
\boxed{\,p = \text{dir}\cdot q\,[°]\cdot\frac{10\,000\cdot N}{360}\,}
$$

Tốc độ:

$$
f\,[\text{pps}] = |\dot q|\,[°/s]\cdot\frac{10\,000\,N}{360},\qquad
n_{motor}\,[\text{v/ph}] = \frac{f}{10\,000}\cdot 60 = \frac{|\dot q|\cdot N}{6}
$$

**Ví dụ:** J1 quay 90°. Số xung = 90 × 10 000 × 120 / 360 = **300 000 xung**, motor quay 30 vòng.
- Nếu bánh răng điện tử QD75 = 1 thì giá trị lệnh cũng là 300 000.
- Với cấu hình **cũ** (Pr.3 = 20 000, đã sửa trong file .gxw), giá trị lệnh phải là 600 000 mới quay đủ 90°. Nếu gửi 300 000 thì robot
  chỉ quay **45°**.

---

## 3. Bảng quy đổi theo khớp

Giả định bánh răng điện tử QD75 = 1 (sau khi sửa Pr.3).

| | J1 | J2 | J3 | J4 |
|---|---|---|---|---|
| Hộp số N | 120 | 100 | 100 | 20 |
| **Xung / 1° khớp** | **3 333.33** | **2 777.78** | **2 777.78** | **555.56** |
| Độ phân giải (°/xung) | 0.000300 | 0.000360 | 0.000360 | 0.001800 |
| Xung / 1 vòng khớp | 1 200 000 | 1 000 000 | 1 000 000 | 200 000 |
| Vòng motor / 1° khớp | 0.333 | 0.278 | 0.278 | 0.056 |
| Dịch chuyển ở mũi dao do 1 xung (tay đòn ~500 / 450 / 330 / 250 mm) | 0.0026 mm | 0.0028 mm | 0.0021 mm | 0.0079 mm |

Độ phân giải xung **rất dư**. Sai số vị trí thực tế sẽ do khe hở, độ đàn hồi và hiệu chuẩn quyết định, không do xung.

---

## 4. Tốc độ

### 4.1. Tại giới hạn chuyển động trong `config.ini`

| | J1 | J2 | J3 | J4 |
|---|---|---|---|---|
| v_max khớp | 60 °/s | 45 °/s | 60 °/s | 30 °/s |
| Tần số xung cần | **200 000 pps** | 125 000 pps | 166 667 pps | 16 667 pps |
| Tốc độ motor | 1 200 v/ph | 750 v/ph | 1 000 v/ph | 100 v/ph |
| % tốc độ định mức (3 000 v/ph) | 40 % | 25 % | 33 % | 3 % |

Motor còn dư nhiều tốc độ. Giới hạn v_max được đặt vì lý do **cơ khí và rung** (Harmonic, cổ tay in 3D), không phải
vì motor yếu.

### 4.2. Tốc độ khớp tối đa ở các mức giới hạn khác nhau

| Giới hạn | J1 | J2 | J3 | J4 |
|---|---|---|---|---|
| Pr.8 hiện tại 200 000 pps (motor 1 200 v/ph) | 60 °/s | 72 °/s | 72 °/s | 360 °/s |
| Motor định mức 3 000 v/ph (500 000 pps) | 150 °/s | 180 °/s | 180 °/s | 900 °/s |
| Motor tối đa 6 000 v/ph (1 000 000 pps = giới hạn bộ lọc xung) | 300 °/s | 360 °/s | 360 °/s | 1 800 °/s |

Với Pr.8 = 200 000 cho cả 4 trục, **J4 có thể chạy tới 360 °/s**, gấp 12 lần v_max. Như vậy hiện tại QD75 **không
bảo vệ được J4** về tốc độ, nên phải đặt Pr.8 riêng cho từng trục (mục 6).

### 4.3. Trục chuẩn nội suy

QD75D4 buộc dùng **tốc độ trục chuẩn (Pr.20 = 1)** khi nội suy tuyến tính 4 trục; chọn tốc độ tổng hợp sẽ báo lỗi 523 (interpolation mode error). Trục chuẩn do **PC chọn theo từng chuyển động** (khớp đi nhiều nhất), ladder start đúng trục đó. QD75 suy ra tốc độ 3 trục còn lại theo tỉ lệ quãng đường, nên trục đối tác có thể chạy nhanh hơn tốc độ đặt: `check_segments` kiểm Pr.8 **từng trục** và Pr.8 mỗi trục chỉ cần theo v_max + 5 % của chính khớp đó.

---

## 5. Gia tốc

QD75 định nghĩa thời gian tăng tốc là thời gian để đi **từ 0 tới Pr.8**:
- kiểu **hình thang**: gia tốc = Pr.8 / t;
- kiểu **S-curve 100 %**: gia tốc **đỉnh** = 2·Pr.8 / t.

**Hiện tại** (hình thang, Pr.8 = 200 000, t = 1 000 ms → 200 000 pps/s):

| | J1 | J2 | J3 | J4 |
|---|---|---|---|---|
| Gia tốc khớp thực tế | 60 °/s² | 72 °/s² | 72 °/s² | **360 °/s²** |
| a_max trong config | 120 °/s² | 90 °/s² | 120 °/s² | 40 °/s² |
| Tỉ lệ | 50 % | 80 % | 60 % | **900 %** |

J4, khớp mềm nhất (cổ tay in 3D, hộp số có khe hở), đang bị tăng tốc **gấp 9 lần** mức an toàn khi chạy lệnh một trục.

---

## 6. Tham số QD75 đề xuất (theo thứ tự **trục GX Works2**)

### 6.1. Tốc độ và tăng tốc

Pr.8 = v_max + 5 % (riêng Axis 1 theo mục 4.3). Thời gian tăng tốc cho S-curve 100 % để gia tốc đỉnh = a_max:
$t = 2\cdot\text{Pr.8} / (a_{max}\cdot\text{xung/°})$.

| Tham số | **Axis 1 (J2)** | **Axis 2 (J1)** | **Axis 3 (J4)** | **Axis 4 (J3)** |
|---|---|---|---|---|
| Pr.3 Movement amount per rotation | **10 000** | **10 000** | **10 000** | **10 000** |
| Pr.8 Speed limit (pps) | **300 000** | 210 000 | **18 000** | 175 000 |
| Pr.9 / Pr.10 Acc/Dec time 0 (ms) | 2 400 | 1 050 | 1 620 | 1 050 |
| Acc/dec process | **1: S-curve** | 1: S-curve | 1: S-curve | 1: S-curve |
| S-curve ratio | 100 % | 100 % | 100 % | 100 % |
| Pr.25 / Pr.28 Acc/Dec time 1 (nội suy theo đoạn) | **500** | – | – | – |

Pr.25 = 500 ms để bước đổi tốc lớn nhất giữa hai đoạn 50 ms chuyển xong trong một đoạn. Với 1 000 ms,
`qd75_trajectory.py` báo cần 56 ms. Sau khi cài, sửa hằng số `ACC1_MS = 500` trong `qd75_trajectory.py`.

### 6.2. Dừng và thời gian dừng nhanh
Đặt thời gian dừng nhanh (sudden stop) khoảng 200–300 ms cho cả 4 trục, đủ ngắn để dừng kịp mà không giật.

### 6.3. JOG (chạy tay)

| | Axis 1 (J2) | Axis 2 (J1) | Axis 3 (J4) | Axis 4 (J3) |
|---|---|---|---|---|
| Hiện tại 20 000 pps | 7.2 °/s | 6 °/s | **36 °/s** ⚠ | 7.2 °/s |
| Đề xuất (≈ 10 °/s khớp) | 27 000 | 33 000 | **5 500** | 27 000 |

---

## 7. Giới hạn hành trình mềm Pr.12 / Pr.13 (xung)

Lấy theo `config.ini [soft_limits]` (góc thực, đã tính cả va chạm). Giả định home = 0 xung tại góc thực 0° và
dir = +1. Nếu đổi chiều quay thì **đảo dấu và hoán đổi** hai giá trị.

| | Axis 1 (J2) | Axis 2 (J1) | Axis 3 (J4) | Axis 4 (J3) |
|---|---|---|---|---|
| Giới hạn mềm (°) | −115 … +108 | −170 … +170 | −35 … +175 | −35 … +175 |
| **Pr.13 (dưới)** | **−319 444** | **−566 667** | **−19 444** | **−97 222** |
| **Pr.12 (trên)** | **+300 000** | **+566 667** | **+97 222** | **+486 111** |

> Ràng buộc **q3 + q4 ≥ 0** (spindle không gập vào tay trên) liên quan tới 2 khớp nên QD75 **không** kiểm tra được.
> Ràng buộc này do PC kiểm tra (xem [Safety.md](../Safety.md)).

---

## 8. Tham số driver đề xuất

| Tham số | Hiện tại | Đề xuất | Lý do (quy ra khớp) |
|---|---|---|---|
| Command input pulses per rev | 10 000 | **giữ 10 000 cho cả 4 driver** (kiểm tra MR-J3-10A) | Mọi công thức ở trên dựa vào số này |
| Pulse train | with sign, negative | giữ | Khớp QD75 PULSE/SIGN, negative logic |
| Pulse filter | ≤ 1 Mpps | giữ (tần số lớn nhất cần khoảng 210 000 pps) | Có thể hạ mức nếu driver có lựa chọn thấp hơn, để chống nhiễu tốt hơn |
| In-position range | 100 xung | 20 xung | 100 xung ở J4 = 0.18° = **0.8 mm ở mũi dao**; 20 xung = 0.16 mm |
| Error excessive alarm (AL.52) | 0 = mặc định ≈ 3 vòng | **Theo bậc tốc độ**: chạy chậm 1 vòng (J1–J3) / 0.2 vòng (J4); chi tiết [Safety.md mục 8.5.2](../Safety.md) | 3 vòng motor = **J1 9°, J2/J3 10.8°, J4 54°**. 1 vòng = J1 3°, J2/J3 3.6°, J4 18°. Không đặt 0.5 vòng cố định vì độ trễ bám ở tốc độ cao là 2–3 vòng |
| Position command filter | Primary delay, 0 ms | **≈ 50 ms** | Khử bậc thang 20 Hz của đoạn 50 ms |
| Giới hạn mô-men (MR-JE: PA11/PA12) | 100–300 % mặc định | Chạy thử 30 %, sau đó theo tính toán mục 9 | Bảo vệ Harmonic và cổ tay khi va chạm |

---

## 9. Mô-men tại khớp

$$
T_{khớp} = T_{motor}\cdot N\cdot\eta
$$

η là hiệu suất hộp số: Harmonic khoảng 0.6–0.8; hộp bánh răng khoảng 0.8–0.9; tra catalog. Tham khảo catalog
Mitsubishi (cần đối chiếu với nhãn motor): HG-K 400 W (chưa xác nhận nhãn) khoảng 1.3 N·m định mức / 3.8 N·m tối đa; HF-KP13 khoảng
0.32 / 0.95 N·m.

| | J1 (N = 120) | J2 (N = 100) | J3 (N = 100) | J4 (N = 20) |
|---|---|---|---|---|
| Mô-men khớp ở định mức motor (η = 0.7) | ≈ 109 N·m | ≈ 91 N·m | ≈ 91 N·m | ≈ 4.5 N·m |
| Mô-men khớp ở tối đa motor (η = 0.7) | ≈ 319 N·m | ≈ 266 N·m | ≈ 266 N·m | ≈ 13 N·m |

- Với tỉ số 1:100, motor **dư sức vượt mô-men cho phép của Harmonic SHF-20** (tra catalog: định mức, đỉnh lặp lại,
  đỉnh tức thời). Vì vậy **giới hạn mô-men của driver** phải được đặt **dưới** mức chịu đỉnh của Harmonic:
  $T_{lim}[\%] = 100\cdot T_{harmonic,đỉnh} / (T_{motor,định\ mức}\cdot N\cdot\eta)$.
- J4 với tỉ số 1:20 (thay vì giả định 1:10 trước đây): mô-men trọng lực của spindle khoảng 2.6 N·m chỉ cần khoảng
  0.16 N·m ở motor, tức **khoảng 50 % định mức** (trước đây ước khoảng 80 %). Còn dư cho gia tốc.

---

## 10. Dữ liệu PLC theo thứ tự trục

Mọi thiết bị của QD75 và PLC đều theo **trục**, không theo khớp:

| Thiết bị | Axis 1 | Axis 2 | Axis 3 | Axis 4 |
|---|---|---|---|---|
| Khớp | J2 | J1 | J4 | J3 |
| Bảng tạm D1000 + 16k (đích) | +6/+7 | +8/+9 | +10/+11 | +12/+13 |
| Mã lỗi | D212 | D213 | D214 | D215 |
| Vị trí hiện tại | D220/221 | D222/223 | D224/225 | D226/227 |
| Buffer memory Md.20 | G800 | G900 | G1000 | G1100 |

`qd75_trajectory.py` đã đổi thứ tự tự động: `stage_words()` ghi theo trục; `read_status()` trả vị trí và mã lỗi theo
khớp. Lệnh một trục cũ (D100/D102/M20 trong `plc_comm.py`) **chỉ điều khiển Axis 1 = J2**.

---

## 11. Kiểm tra trên máy thật (bắt buộc trước khi chạy quỹ đạo)

1. Sửa Pr.3 = 10 000 cho cả 4 trục, ghi tham số xuống QD75, bật lại PLC READY (Y0).
2. Từng trục, ở tốc độ JOG thấp: lệnh **+10 000 xung**, motor phải quay **đúng 1 vòng** (đánh dấu trục motor).
   Nếu chỉ quay nửa vòng thì bánh răng điện tử vẫn chưa đúng.
3. Lệnh tương ứng **+10° khớp** (J1: 33 333; J2/J3: 27 778; J4: 5 556 xung), đo góc khớp bằng thước đo góc hoặc
   đồng hồ so. Sai số > 1 % nghĩa là tỉ số truyền sai.
4. Kiểm tra **chiều quay** từng khớp so với chiều dương trong mô phỏng. Nếu ngược, sửa `dir` trong `config.ini` hoặc
   tham số chiều quay của QD75 / driver.
5. Sau đó cập nhật `config.ini`: đổi `qd75_al = 10000, 10000, 10000, 10000`, `speed_limit_pps` theo giá trị đã cài,
   và `ACC1_MS` trong `qd75_trajectory.py`.

## 12. Đã thay đổi trong code

| File | Thay đổi |
|---|---|
| `PC_Code/config.ini [drive]` | `gear_ratio = 120, 100, 100, 20`; thêm `qd75_axis`, `cabinet`, `driver`, `motor_rated_rpm/max_rpm`, `qd75_ap/al/am`; `speed_limit_pps` theo khớp (giá trị đề xuất) |
| `PC_Code/robot/drive.py` (mới) | Mọi phép quy đổi góc ↔ lệnh ↔ xung ↔ motor; thứ tự trục; bánh răng điện tử |
| `PC_Code/plc_link/qd75_trajectory.py` | Ghi và đọc theo thứ tự trục; trục chuẩn nội suy do PC chọn mỗi chuyển động; kiểm tra tốc độ từng khớp theo v_max; **chặn gửi khi bánh răng điện tử ≠ 1** |
| `PC_Code/gui/drive_window.py` (mới) | Cửa sổ "Bảng truyền động" trong mô phỏng |

