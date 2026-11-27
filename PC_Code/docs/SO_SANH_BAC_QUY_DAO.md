# So sánh các bậc quy hoạch quỹ đạo điểm–điểm (PTP) – robot 4 DOF

Tài liệu này so sánh 5 cách lập quỹ đạo cho một chuyển động điểm–điểm, xét theo **độ giật (jerk)**, **rung dư** và
**thời gian chạy**:

| Ký hiệu | Profile | Bậc của vị trí |
|---|---|---|
| Hình thang | Vận tốc hình thang | Bậc 2, ghép 3 đoạn |
| Bậc 3 | Đa thức bậc 3 | 3 |
| Bậc 5 | Đa thức bậc 5 (minimum-jerk) | 5 |
| Bậc 7 | Đa thức bậc 7 | 7 |
| S-curve 7 đoạn | Double-S, jerk bị chặn | Bậc 3, ghép 7 đoạn |

Tài liệu liên quan:
- [QUY_HOACH_QUY_DAO_PC_PLC.md](QUY_HOACH_QUY_DAO_PC_PLC.md): cách chia đoạn và nạp xuống QD75D4, chu kỳ khoan.
- Code của các profile: [robot/trajectory.py](../robot/trajectory.py), gồm `QuinticProfile` và `DoubleS`.
- Hình và số liệu: [tools/ve_hinh_so_sanh_bac.py](../tools/ve_hinh_so_sanh_bac.py).

**Ví dụ chung cho toàn bài:** J4 quay h = 60°, với giới hạn trong `config.ini`:
v_max = 30 °/s, a_max = 40 °/s², j_max = 200 °/s³. J4 là khớp mềm nhất (cổ tay in 3D, hộp số vuông góc có khe hở),
nên chọn nó làm ví dụ.

---

## 0. Kết luận nhanh

| Profile | Thời gian | Gia tốc ở 2 đầu | Jerk | Rung dư ở mũi dao (mode 5 Hz, ζ = 0.03) | Dùng cho robot này? |
|---|---|---|---|---|---|
| Hình thang | **2.75 s** | Nhảy bậc | **∞** (4 xung) | ±0.155 mm | ❌ |
| Bậc 3 | 3.00 s | **Nhảy bậc** | **∞** (2 xung) | ±0.187 mm | ❌ |
| Bậc 5 | 3.75 s | 0 | Hữu hạn, nhảy ở 2 đầu | ±0.009 mm | ✅ An toàn khi chưa biết tần số rung |
| Bậc 7 | 4.38 s | 0 | Liên tục, bằng 0 ở 2 đầu | ±0.001 mm | ✅ Êm nhất, chậm nhất |
| **S-curve 7 đoạn** | 2.95 s | 0 | Bị chặn ≤ j_max | ±0.004 mm | ✅ **Nhanh nhất**; êm nhất khi T_j được chỉnh theo tần số rung thật |

1. **Không dùng bậc 3 và hình thang.** Gia tốc nhảy bậc nghĩa là jerk vô hạn: mỗi lần bắt đầu hoặc dừng là một cú
   "gõ" vào tay máy.
2. **S-curve 7 đoạn** (code đang dùng mặc định) nhanh nhất trong các profile có jerk hữu hạn. Nó triệt rung rất tốt
   khi **T_j = a_max/j_max bằng một số nguyên lần chu kỳ rung** của tay máy. Nếu tần số thật lệch so với giả định,
   khả năng triệt rung giảm đi (xem mục 4.3).
3. **Bậc 5 và bậc 7** chậm hơn (lần lượt +27 % và +48 %) nhưng **ít nhạy với sai lệch tần số rung**. Nên dùng khi
   chưa đo được tần số riêng của robot.
4. **Bậc của đa thức trên PC chưa phải tất cả.** QD75 chạy các đoạn 50 ms tuyến tính, nên vận tốc thực tế có dạng
   bậc thang. Cần bật **làm mượt lệnh vị trí PB03 ≈ 50 ms trên driver** (mục 5).

---

## 1. Bài toán chung

Một chuyển động PTP từ q₀ đến q₁ được viết qua một **biến vô hướng** s(τ) chạy từ 0 đến 1:

$$
q(t) = q_0 + h\,s(\tau),\qquad h = q_1 - q_0,\qquad \tau = \frac{t}{T}\in[0,1]
$$

Đạo hàm theo thời gian:

$$
\dot q = \frac{h}{T}\,s'(\tau),\qquad
\ddot q = \frac{h}{T^2}\,s''(\tau),\qquad
\dddot q = \frac{h}{T^3}\,s'''(\tau)
$$

Với **4 khớp**, cả 4 khớp dùng chung s(τ). Giới hạn của s được lấy theo khớp chặt nhất,
$v_s = \min_i v_{max,i}/|h_i|$ (tương tự cho a và j), nên 4 khớp bắt đầu và dừng cùng lúc
(xem [QUY_DAO_S_CURVE_PLC.md](QUY_DAO_S_CURVE_PLC.md), mục 3.1).

### 1.1. Bậc đa thức quyết định số điều kiện biên

Một chuyển động **đứng yên → đứng yên** cần các đạo hàm ở hai đầu bằng 0. Đa thức bậc **2n+1** có 2n+2 hệ số, vừa
đủ để đặt **n+1 điều kiện ở mỗi đầu**:

| Bậc | Điều kiện ở τ = 0 và τ = 1 | Đại lượng liên tục | Đại lượng bị nhảy bậc ở 2 đầu |
|---|---|---|---|
| 3 | s, s′ | vị trí, vận tốc | **gia tốc** → jerk = xung Dirac |
| 5 | s, s′, s″ | + gia tốc | **jerk** |
| 7 | s, s′, s″, s‴ | + jerk | snap (đạo hàm của jerk) |

Mỗi lần tăng bậc thêm 2, quỹ đạo trơn thêm một cấp đạo hàm. Cái giá phải trả là vận tốc và gia tốc phải tập trung
vào giữa hành trình, nên đỉnh của chúng cao hơn và thời gian chạy dài hơn.

### 1.2. Chọn thời gian T ngắn nhất

Với đa thức, các đại lượng đỉnh tỉ lệ với $h/T^n$:

$$
v_{peak} = k_v\frac{h}{T},\qquad a_{peak} = k_a\frac{h}{T^2},\qquad j_{peak} = k_j\frac{h}{T^3}
$$

Thời gian ngắn nhất thoả cả 3 giới hạn:

$$
\boxed{\,T = \max\!\left(k_v\frac{h}{v_{max}},\ \sqrt{k_a\frac{h}{a_{max}}},\ \sqrt[3]{k_j\frac{h}{j_{max}}}\right)\,}
$$

Các hệ số được tính bằng số trong script:

| Bậc | k_v | k_a | k_j |
|---|---|---|---|
| 3 | 1.5 | 6 | 12, **cộng thêm 2 xung vô hạn ở 2 đầu** |
| 5 | 1.875 | 10/√3 ≈ 5.774 | 60 |
| 7 | 35/16 = 2.1875 | 7.513 | 52.5 |

---

## 2. Công thức từng profile

### 2.1. Hình thang (bậc 2 ghép 3 đoạn)

Gồm 3 pha: gia tốc +a_max trong thời gian T_a, chạy đều v_max, rồi gia tốc −a_max trong thời gian T_a.

$$
T_a = \frac{v_{max}}{a_{max}},\qquad T = \frac{h}{v_{max}} + \frac{v_{max}}{a_{max}}
\quad\left(\text{khi } h \ge \tfrac{v_{max}^2}{a_{max}}\right)
$$

Nếu quãng ngắn, profile không đạt v_max và thành hình tam giác: $T_a = \sqrt{h/a_{max}}$, $T = 2T_a$.

Gia tốc **nhảy bậc 4 lần** (0 → +a → 0 → −a → 0), nên jerk là 4 xung Dirac:

$$
\dddot q(t) = a_{max}\big[\delta(t) - \delta(t-T_a) - \delta(t-T+T_a) + \delta(t-T)\big]
$$

### 2.2. Đa thức bậc 3

$$
s(\tau) = 3\tau^2 - 2\tau^3
$$

$$
s' = 6\tau(1-\tau),\qquad s'' = 6(1-2\tau),\qquad s''' = -12
$$

- s″(0) = 6 ≠ 0, nên **gia tốc nhảy từ 0 lên 6h/T² ngay tại t = 0** (trong ví dụ là 40 °/s²), và nhảy ngược về 0 tại
  t = T.
- Giữa hành trình gia tốc giảm tuyến tính, nên **không có đoạn chạy đều**.
- Bậc 3 chỉ phù hợp khi nối các điểm trung gian mà vận tốc không về 0 (spline). **Không dùng để khởi động và dừng.**

### 2.3. Đa thức bậc 5 (minimum-jerk), trong code là `QuinticProfile`

$$
s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5
$$

$$
s' = 30\tau^2(1-\tau)^2,\qquad
s'' = 60\,\tau(1-\tau)(1-2\tau),\qquad
s''' = 60\,(1 - 6\tau + 6\tau^2)
$$

- Ở 2 đầu vận tốc và gia tốc bằng 0, nhưng $s'''(0) = s'''(1) = 60$: **jerk nhảy từ 0 lên 60h/T³** lúc bắt đầu và
  lúc dừng. Bước nhảy này hữu hạn (68 °/s³ trong ví dụ), nhỏ hơn nhiều so với cú "gõ" của bậc 3.
- Đây là nghiệm của bài toán **cực tiểu $\int_0^T \dddot q^{\,2}\,dt$** (Flash & Hogan, 1985), nên là quỹ đạo có
  "tổng năng lượng jerk" nhỏ nhất.

### 2.4. Đa thức bậc 7

$$
s(\tau) = 35\tau^4 - 84\tau^5 + 70\tau^6 - 20\tau^7
$$

$$
s' = 140\,\tau^3(1-\tau)^3,\qquad
s'' = 420\,\tau^2(1-\tau)^2(1-2\tau),\qquad
s''' = 840\,\tau(1-\tau)(1 - 5\tau + 5\tau^2)
$$

- Jerk **bằng 0 ở 2 đầu và liên tục** trên toàn hành trình. Đây là quỹ đạo êm nhất trong bài.
- Đỉnh vận tốc 2.1875·h/T, cao nhất trong các profile. Với cùng v_max, bậc 7 **chậm nhất**.
- Bậc 7 là `SepticProfile` trong `trajectory.py` (`kind='septic'`), và là **mặc định** cho PTP và đường thẳng.

### 2.5. S-curve 7 đoạn (double-S), trong code là `DoubleS`

Jerk là hằng số trong từng đoạn, nên vị trí là **đa thức bậc 3 trong mỗi đoạn**:

```
jerk:   +j   |   0        |  −j  |  0  |  −j  |   0        |  +j
pha:    T_j    T_a − 2T_j    T_j    T_v   T_j    T_a − 2T_j    T_j
        └──── tăng tốc T_a ────┘  chạy đều └──── giảm tốc T_a ────┘
```

Trong pha k (bắt đầu từ trạng thái $s_k, v_k, a_k$, jerk $j_k$, thời gian tính từ đầu pha là $\theta$):

$$
\begin{aligned}
a(\theta) &= a_k + j_k\theta \\
v(\theta) &= v_k + a_k\theta + \tfrac12 j_k\theta^2 \\
s(\theta) &= s_k + v_k\theta + \tfrac12 a_k\theta^2 + \tfrac16 j_k\theta^3
\end{aligned}
$$

Thời gian các pha (Biagiotti & Melchiorri, *Trajectory Planning for Automatic Machines*, mục 3.4):

$$
\text{Nếu } v_{max} j_{max} \ge a_{max}^2:\quad T_j = \frac{a_{max}}{j_{max}},\quad T_a = T_j + \frac{v_{max}}{a_{max}};
\qquad\text{ngược lại: } T_j = \sqrt{\frac{v_{max}}{j_{max}}},\ T_a = 2T_j
$$

$$
T_v = \frac{h}{v_{max}} - T_a,\qquad T = 2T_a + T_v
$$

Nếu $T_v < 0$ (quãng ngắn, không đạt v_max), đặt $T_v = 0$ rồi tính lại:

$$
h \ge \frac{2a_{max}^3}{j_{max}^2}:\ \ T_j = \frac{a_{max}}{j_{max}},\ T_a = \frac{T_j}{2} + \sqrt{\Big(\frac{T_j}{2}\Big)^2 + \frac{h}{a_{max}}};
\qquad\text{ngược lại: } T_j = \sqrt[3]{\frac{h}{2j_{max}}},\ T_a = 2T_j
$$

Trong ví dụ: T_j = 40/200 = **0.20 s**, T_a = 0.2 + 30/40 = 0.95 s, T_v = 60/30 − 0.95 = 1.05 s, nên **T = 2.95 s**.

**Vì sao S-curve nhanh nhất?** Vì nó chạy **sát cả 3 giới hạn cùng lúc**: đạt đúng v_max, a_max và j_max. Các đa
thức thì không: trong ví dụ, đỉnh gia tốc của bậc 5 chỉ là 24.6 °/s² và của bậc 7 là 23.6 °/s², so với giới hạn 40.
Đó là thời gian bị lãng phí.

---

## 3. So sánh trên đồ thị

![Hình 1](so_sanh_bac/hinh_1_s_v_a_j.png)

**Hình 1** cho thấy cùng một chuyển động J4 quay 60° với 5 profile. Nét đứt là giới hạn.
- **Hình thang (xám) và bậc 3 (đỏ)** có gia tốc nhảy thẳng đứng, nên jerk có vạch vô hạn (▲).
- **Bậc 5 (xanh dương)** bắt đầu gia tốc từ 0 nhưng jerk nhảy lên khoảng 68 °/s³ ở 2 đầu.
- **Bậc 7 (xanh lá)** trơn hoàn toàn nhưng kết thúc muộn nhất, ở 4.38 s.
- **S-curve (vàng)** có gia tốc dạng hình thang và jerk dạng các xung chữ nhật cao ±200. Nó đạt đủ v_max và a_max nên
  xong sớm, ở 2.95 s.

![Hình 4](so_sanh_bac/hinh_4_thoi_gian.png)

**Hình 4** cho thấy thời gian chạy theo quãng đường.
- **Quãng dài (> 40°):** từ nhanh đến chậm là hình thang < S-curve < bậc 3 < bậc 5 < bậc 7. S-curve chỉ chậm hơn hình
  thang vài phần trăm; quãng càng dài, bậc 5 và bậc 7 càng chậm rõ rệt, vì chúng không có đoạn chạy đều ở v_max.
- **Quãng ngắn (< 30°):** các profile chênh nhau dưới khoảng 0.3 s, vì lúc này giới hạn jerk và gia tốc quyết định
  thời gian chứ không phải v_max. Ở quãng rất ngắn, bậc 3 còn nhanh hơn S-curve, vì bậc 3 bỏ qua giới hạn jerk.
- Với khoan lỗ, các chuyển động tiếp cận thường ngắn, nên **dùng profile êm hơn gần như không mất thời gian**.

---

## 4. Vì sao jerk gây rung: mô hình tay máy đàn hồi

### 4.1. Mô hình

Coi phần mềm nhất (cổ tay in 3D + hộp số J4) như **một lò xo xoắn**, với tần số riêng $f$ và hệ số cản $\zeta$.
Khớp quay theo lệnh $q(t)$, còn đầu spindle lệch thêm một góc đàn hồi $\theta$:

$$
\ddot\theta + 2\zeta\omega\dot\theta + \omega^2\theta = -\ddot q(t),\qquad \omega = 2\pi f
$$

Độ võng ở mũi dao: $e = L\,\theta$, với $L$ ≈ 250 mm (= d_tool).

Như vậy **nguồn kích rung là gia tốc lệnh $\ddot q(t)$**. Gia tốc thay đổi càng đột ngột (jerk càng lớn) thì càng
chứa nhiều thành phần tần số cao, và càng dễ trùng với tần số riêng của tay máy.

### 4.2. Rung dư sau khi dừng: công thức đóng

Bỏ qua cản ($\zeta \approx 0$, đúng với nhựa và nhôm, $\zeta$ ≈ 0.02–0.05). Sau khi quỹ đạo kết thúc tại T, mũi
dao dao động tự do với biên độ:

$$
\boxed{\,A(\omega) = \frac{L}{\omega}\left|\int_0^T \ddot q(t)\,e^{-i\omega t}\,dt\right| = \frac{L}{\omega}\,\big|\ddot Q(\omega)\big|\,}
$$

$\ddot Q(\omega)$ là **phổ Fourier của gia tốc lệnh**. Từ đó suy ra quy luật giảm theo tần số, phụ thuộc vào độ
trơn của profile:

| Profile | Gián đoạn đầu tiên | $\lvert\ddot Q\rvert$ giảm theo | Rung dư A giảm theo |
|---|---|---|---|
| Hình thang, bậc 3 | gia tốc nhảy bậc | $1/\omega$ | $1/\omega^2$ |
| Bậc 5, S-curve | jerk nhảy bậc | $1/\omega^2$ | $1/\omega^3$ |
| Bậc 7 | snap nhảy bậc | $1/\omega^3$ | $1/\omega^4$ |

Profile càng trơn thì rung dư càng ít ở tần số cao.

**Riêng S-curve** có thêm một tính chất đặc biệt. Gia tốc của nó là **tích chập của hai xung chữ nhật** (độ rộng
T_j và T_a − T_j), nên phổ có thừa số dạng sinc:

$$
|\ddot Q(\omega)| \propto \left|\frac{\sin(\omega T_j/2)}{\omega T_j/2}\right|\cdot\left|\frac{\sin(\omega (T_a-T_j)/2)}{\omega/2}\right|
$$

Thừa số đầu bằng 0 khi $f = k/T_j$ ($k = 1, 2, \dots$). Với T_j = 0.2 s, **rung dư triệt tiêu hoàn toàn tại 5, 10,
15, 20 Hz**. Đây là cơ sở của quy tắc trong `config.ini`: chọn **T_j = 1/f_rung**.

### 4.3. Kết quả mô phỏng

![Hình 2](so_sanh_bac/hinh_2_rung_theo_thoi_gian.png)

**Hình 2** (mode 5 Hz, ζ = 0.03, mô phỏng số):
- Hình thang và bậc 3 rung mạnh ngay từ lúc khởi động. Sau khi dừng vẫn còn rung **±0.16 đến ±0.19 mm** và cần hơn
  2 s mới tắt hẳn. Với ứng dụng khoan, nghĩa là mũi khoan **chạm phôi khi đang rung**.
- Bậc 5, bậc 7 và S-curve chỉ võng "tĩnh" theo gia tốc (đường cong chậm, không rung). Rung dư dưới 0.01 mm.

![Hình 3](so_sanh_bac/hinh_3_pho_rung_du.png)

**Hình 3** là biên độ rung dư theo tần số riêng $f$, tính bằng công thức ở mục 4.2. Đây là hình quan trọng nhất,
vì **tần số riêng thật của robot chưa được đo**.
- Các đường có "hố" sâu: đó là những tần số mà xung tăng tốc và xung giảm tốc tình cờ triệt tiêu nhau. Không nên tin
  vào các hố này, vì tần số thật chỉ cần lệch một chút là rơi ra khỏi hố.
- Vì vậy bảng dưới đây lấy **giá trị lớn nhất trong dải ±15 %** quanh mỗi tần số (rung dư không cản, mm):

| Profile | f = 5 Hz (±15 %) | f = 10 Hz (±15 %) | f = 20 Hz (±15 %) |
|---|---|---|---|
| Hình thang | 0.775 | 0.227 | 0.047 |
| Bậc 3 | 0.472 | 0.117 | 0.031 |
| Bậc 5 | 0.028 | 0.0037 | 0.0005 |
| **Bậc 7** | **0.0022** | **0.0001** | **< 0.0001** |
| S-curve (T_j = 0.2 s) | 0.095 | 0.030 | 0.0042 |
| S-curve (T_j = 0.4 s, j = 100) | 0.085 | 0.021 | 0.0015 |

**Nhận xét quan trọng:**
- Khi tần số riêng **biết chính xác** và T_j = k/f, S-curve gần như không rung, và vẫn nhanh nhất.
- Khi tần số riêng **chỉ biết gần đúng** (±15 %), S-curve kém bậc 5 khoảng 3 lần và kém bậc 7 khoảng 40 lần.
  Tăng T_j (giảm j_max) **không giúp nhiều**, vì các thành phần ở rìa phổ sinc vẫn còn.
- Hình thang và bậc 3 kém hơn bậc 5 hơn 10 lần ở mọi tần số.

---

## 5. Lưu ý thực tế: quỹ đạo trên PC chưa phải là thứ motor chạy

Theo [QUY_HOACH_QUY_DAO_PC_PLC.md](QUY_HOACH_QUY_DAO_PC_PLC.md), quỹ đạo được lấy mẫu mỗi **50 ms**. Mỗi mẫu trở thành một
đoạn nội suy tuyến tính trên QD75D4, nên **vận tốc thực tế có dạng bậc thang** (20 bậc mỗi giây). Ở mỗi chỗ đổi
bậc, gia tốc về lý thuyết là một xung, tức là jerk vô hạn trở lại, bất kể trên PC dùng profile bậc mấy.

![Hình 5](so_sanh_bac/hinh_5_doan_qd75_pb03.png)

**Hình 5** dùng S-curve J4 quay 60°, mode 10 Hz. Đường đỏ là các đoạn 50 ms chưa làm mượt: gia tốc gồm các xung,
và mũi dao rung theo nhịp 20 Hz trong lúc chạy. Kết quả số:

| Trường hợp | Võng lớn nhất khi chạy, mode 10 Hz | Rung dư, mode **20 Hz** | Võng lớn nhất khi chạy, mode **20 Hz** |
|---|---|---|---|
| S-curve lý tưởng (PC) | 0.045 mm | 0.0001 mm | 0.011 mm |
| Đoạn 50 ms trên QD75, không làm mượt | 0.072 mm | **0.110 mm** | **0.352 mm** |
| + làm mượt PB03 = 50 ms | 0.046 mm | 0.0034 mm | 0.018 mm |
| + làm mượt PB03 = 100 ms | 0.045 mm | 0.0035 mm | 0.018 mm |

- Nếu tay máy có một mode rung **gần 20 Hz = 1 / 50 ms**, các đoạn bậc thang sẽ **kích cộng hưởng**: rung dư tăng
  khoảng 1000 lần so với lý tưởng.
- **Làm mượt lệnh vị trí trên driver** (tham số **PB03** của MR-JE và MR-J3; kiểm tra kiểu lọc ở PB25 trong manual)
  với hằng số thời gian **bằng độ dài đoạn (50 ms)** sẽ biến bậc thang thành đường cong trơn. Bộ lọc trung bình trượt
  50 ms có điểm không đúng tại 20, 40, 60 Hz, tức đúng các tần số do bậc thang sinh ra. Sau khi lọc, quỹ đạo gần như
  trùng với quỹ đạo lý tưởng, chỉ trễ thêm khoảng 25 ms.
- Bật thêm tăng/giảm tốc S-curve của chính QD75 (**Pr.34 = 1**, Pr.35 = 100 %) để làm mềm chỗ chuyển giữa các đoạn.

---

## 6. Khuyến nghị cho robot này

| Bước | Việc cần làm | Lý do |
|---|---|---|
| 1 | **Bỏ hẳn hình thang và bậc 3** cho mọi chuyển động có khởi động hoặc dừng. Nếu robot đang chạy bằng lệnh 1 trục (D100/M20), đặt **Pr.34 = 1 (S-curve)** trên QD75 | Jerk vô hạn là nguyên nhân giật trực tiếp |
| 2 | Bật **PB03 ≈ 50 ms** (bằng `segment_dt_s`) trên cả 4 driver | Khử bậc thang 20 Hz của các đoạn QD75 (mục 5) |
| 3 | **Mặc định hiện tại: bậc 7** (`kind='septic'`) cho mọi PTP và đường thẳng; chỉ đoạn ăn dao dùng S-curve. Nếu cần nhanh hơn, dùng bậc 5 | Ít nhạy với sai lệch tần số (mục 4.3); xem [QUY_HOACH_QUY_DAO_PC_PLC.md](QUY_HOACH_QUY_DAO_PC_PLC.md) |
| 4 | **Đo tần số riêng thật** từng khớp: chức năng phân tích tần số của MR Configurator2, hoặc gia tốc kế gắn spindle (điện thoại + app ghi gia tốc rồi FFT) | Không có số đo thì mọi T_j chỉ là đoán |
| 5 | **Sau khi có f thật:** chuyển về **S-curve** với $j_{max} = a_{max}\cdot f$ (tức $T_j = 1/f$) cho từng khớp trong `config.ini [motion_limits]` | Nhanh nhất và triệt rung đúng tại f (mục 4.2) |
| 6 | (Tuỳ chọn) **Input shaping ZV/ZVD** tại f đo được, áp lên quỹ đạo trước khi chia đoạn | Bền với sai lệch tần số hơn S-curve, chỉ thêm khoảng ½ chu kỳ rung vào thời gian chạy |

**Đối với khoan lỗ:** độ êm lúc **dừng** quan trọng hơn thời gian chạy, vì mũi khoan phải đứng yên trước khi chạm
phôi. Mỗi lỗ chỉ có vài chuyển động PTP ngắn, nên chênh lệch 0.5–1 s giữa S-curve và bậc 5 hay bậc 7 không đáng kể so
với thời gian khoan. Vì vậy dùng **bậc 7 cho các chuyển động tiếp cận lỗ**, và chỉ dùng S-curve cho đoạn ăn dao hoặc khi đã đo được f ổn định.

---

## 7. Giới hạn của phân tích

- Mô hình rung chỉ có **một bậc tự do** (một lò xo xoắn ở cổ tay). Robot thật có nhiều mode: J2 và J3 qua Harmonic,
  dây đai J3, khung nhôm. Tần số 5, 10, 20 Hz chỉ là ước lượng.
- **Khe hở** (hộp số vuông góc J4) là phi tuyến. Không profile nào khử được: khi khớp đổi chiều gia tốc, phần khe hở
  vẫn gây va đập. Chỉ có thể giảm bằng cách tiếp cận điểm đích luôn từ cùng một phía, hoặc dùng hộp số ít khe hở hơn.
- Bỏ qua động học vòng kín của servo. Gain servo không phù hợp (quá cao gây rung, quá thấp gây vọt lố) có thể gây
  giật lớn hơn mọi hiệu ứng ở đây, nên **auto-tuning khi đã lắp tải thật** là bắt buộc.
- Mô hình PB03 trong mục 5 dùng bộ lọc **trung bình trượt** (tăng/giảm tốc tuyến tính). Nếu driver đặt lọc quán tính
  bậc 1, kết quả định tính vẫn tương tự nhưng điểm không ở 20 Hz không còn chính xác.

## 8. Chạy lại

```bat
cd PC_Code
.venv\Scripts\python.exe -X utf8 tools\ve_hinh_so_sanh_bac.py
```

Script đọc giới hạn J4 từ `config.ini`, vẽ lại 5 hình trong `docs/so_sanh_bac/` và in các bảng số ở trên.
