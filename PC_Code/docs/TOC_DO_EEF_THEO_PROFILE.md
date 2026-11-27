# Tốc độ mũi dao (end-effector) theo profile vận tốc – robot 4 DOF

Tài liệu này so sánh **tốc độ, gia tốc và jerk của mũi dao** khi robot chạy cùng một chuyển động điểm–điểm (PTP)
bằng 6 profile: hình thang, bậc 3, bậc 5, bậc 7, bậc 9 và S-curve 7 đoạn. Mũi dao được tính bằng động học thuận
(FK) thật của robot, với bảng DH đo từ CAD.

Tài liệu liên quan:
- [SO_SANH_BAC_QUY_DAO.md](SO_SANH_BAC_QUY_DAO.md): công thức các profile, jerk và rung.
- [QUY_DAO_S_CURVE_PLC.md](QUY_DAO_S_CURVE_PLC.md): cách PTP đồng bộ 4 khớp.
- Hình và số liệu: [tools/ve_hinh_toc_do_eef.py](../tools/ve_hinh_toc_do_eef.py).

**Chuyển động mẫu:** đi từ lỗ khoan A(150, 350, 80) mm đến lỗ B(−350, 100, 150) mm, dao chĩa xuống (pitch = −90°).
Giới hạn khớp lấy từ `config.ini [motion_limits]`.

| | J1 | J2 | J3 | J4 |
|---|---|---|---|---|
| q tại A (°) | 1.27 | −60.36 | −16.95 | 77.30 |
| q tại B (°) | −97.05 | −47.27 | −16.67 | 63.95 |
| Δq (°) | **−98.32** | 13.09 | 0.27 | −13.36 |
| \|Δq\| / v_max (s) | **1.64** | 0.29 | 0.01 | 0.45 |

**J1 quyết định thời gian** vì phải quay xa nhất so với giới hạn của nó. Điều này đúng với hầu hết các chuyển động
giữa hai lỗ trên bàn.

---

## 0. Kết luận nhanh

| Profile | T ngắn nhất | Tốc độ đỉnh | Tốc độ TB | Gia tốc đỉnh | Jerk đỉnh | v_đỉnh / v_TB |
|---|---|---|---|---|---|---|
| Hình thang | **2.14 s** | 397 mm/s | **299 mm/s** | 886 mm/s² | **∞** | 1.33 |
| Bậc 3 | 2.46 s | 390 | 260 | 648 | **∞** | 1.50 |
| Bậc 5 | 3.07 s | 390 | 208 | 408 | 1 307 mm/s³ | 1.88 |
| Bậc 7 | 3.58 s | 390 | 178 | 408 | 1 164 | 2.19 |
| Bậc 9 | 4.03 s | 390 | 158 | 408 | 1 202 | 2.47 |
| **S-curve 7 đoạn** | **2.24 s** | 396 | **285** | 855 | 8 566 | 1.39 |

1. **Tốc độ đỉnh của mũi dao gần như bằng nhau ở mọi profile** (khoảng 390–400 mm/s). Lý do: profile nào cũng cho J1
   chạm v_max, và tốc độ mũi dao lúc đó bằng bán kính × tốc độ góc J1. **Khác nhau nằm ở tốc độ trung bình**: profile
   càng "nhọn" thì càng ít thời gian chạy ở tốc độ đỉnh, nên tổng thời gian càng dài.
2. **S-curve gần nhanh bằng hình thang** (chậm hơn 5 %) nhưng jerk hữu hạn. Bậc 5, 7, 9 chậm hơn S-curve lần lượt
   37 %, 60 % và 80 %.
3. **Đa thức bậc cao không bao giờ chạm a_max.** Gia tốc đỉnh 408 mm/s² của bậc 5, 7, 9 gần như toàn bộ là **gia tốc
   hướng tâm** do mũi dao đi theo cung tròn, không phải do tăng tốc (mục 3.2).
4. ⚠ **Khi chạy PTP, mũi dao đạt khoảng 400 mm/s, gấp 4 lần `tool_v = 100 mm/s`.** PTP chỉ bị giới hạn theo khớp, không
   theo mũi dao. Khi ở gần phôi, đồ gá hoặc người, phải dùng override (giảm tốc độ) hoặc quỹ đạo Descartes (mục 5).

---

## 1. Từ profile khớp sang mũi dao

### 1.1. Quan hệ tổng quát

PTP đồng bộ: $q(t) = q_0 + \Delta q\,s(t)$. Mũi dao là $p(t) = \mathrm{FK}(q(t))$, nên đi theo một **đường cong cố
định** $p(s)$, không phụ thuộc vào profile. Profile chỉ quyết định **chạy trên đường đó nhanh hay chậm ở từng lúc**.

Đạo hàm theo chuỗi:

$$
\dot p = p'(s)\,\dot s,\qquad p'(s) = J(q)\,\Delta q
$$

$$
\ddot p = \underbrace{p'(s)\,\ddot s}_{\text{tiếp tuyến}} + \underbrace{p''(s)\,\dot s^2}_{\text{pháp tuyến (hướng tâm)}}
$$

$$
\dddot p = p'(s)\,\dddot s + 3\,p''(s)\,\dot s\,\ddot s + p'''(s)\,\dot s^3
$$

Trong đó $J(q)$ là Jacobian vị trí 3×4 của mũi dao, và $p', p'', p'''$ là đạo hàm của đường cong theo s.

Từ đây suy ra:
- **Tốc độ:** $|\dot p| = |p'(s)|\cdot\dot s$. Dạng tốc độ mũi dao **chính là dạng $\dot s$ của profile**, nhân với
  hệ số hình học $|p'(s)|$.
- **Gia tốc** có thêm thành phần hướng tâm $|p''|\dot s^2 = \kappa\,|\dot p|^2$, với κ là độ cong của đường đi. Thành
  phần này **có cả khi tốc độ không đổi**, và profile không triệt tiêu được nó.
- **Jerk** có thêm các thành phần $3p''\dot s\ddot s$ và $p'''\dot s^3$. Các thành phần này hữu hạn, nên **gián đoạn
  của jerk mũi dao vẫn chỉ đến từ $\dddot s$**. Profile nào có jerk khớp vô hạn (hình thang, bậc 3) thì jerk mũi dao
  cũng vô hạn.

### 1.2. Hệ số hình học trên chuyển động mẫu

![Hình 1](toc_do_eef/hinh_1_duong_di.png)

**Hình 1:**
- Nhìn từ trên, mũi dao đi theo **cung tròn quanh trục đế** (do J1 chiếm ưu thế), không đi thẳng. Quãng đường PTP là
  638 mm, so với 563 mm nếu đi thẳng (dài hơn 13 %).
- $|p'(s)|$ chỉ thay đổi từ 654 xuống 619 mm (±3 %), vì bán kính quay gần như không đổi. Do đó **tốc độ mũi dao gần như
  tỉ lệ thuận với $\dot s$**, và mọi kết luận về profile vô hướng áp dụng được trực tiếp cho mũi dao.
- Ở những chuyển động mà J2, J3 đổi nhiều (đổi tầm với, đổi độ cao), $|p'(s)|$ thay đổi mạnh hơn. Khi đó tốc độ mũi
  dao bị "méo" so với $\dot s$ và đỉnh có thể lệch khỏi giữa hành trình.

---

## 2. Mỗi profile chạy nhanh nhất có thể

![Hình 2](toc_do_eef/hinh_2_toi_thieu.png)

**Hình 2:** mỗi profile dùng T ngắn nhất mà không khớp nào vượt giới hạn v, a, j.
- **Tốc độ (trên):** hình thang và S-curve có đoạn "đỉnh bằng", chạy ở khoảng 395 mm/s trong hơn 1 s. Các đa thức chỉ
  chạm đỉnh trong chốc lát rồi giảm ngay, nên tốn thời gian hơn. Đa thức bậc càng cao thì đường tốc độ càng nhọn.
- **Gia tốc (giữa):**
  - Hình thang nhảy thẳng từ 0 lên khoảng 800 mm/s² tại t = 0.
  - Bậc 3 nhảy lên khoảng 650 mm/s² tại t = 0 và nhảy ngược tại t = T.
  - S-curve tăng dần trong 0.1 s (T_j của J1).
  - Bậc 5, 7, 9 tăng mượt từ 0.
- **Jerk (dưới):**
  - Hình thang và bậc 3 có vạch vô hạn.
  - S-curve có các xung chữ nhật khoảng 8 000 mm/s³. Mức này hữu hạn nhưng cao, vì S-curve dồn toàn bộ thay đổi gia
    tốc vào các pha T_j ngắn.
  - Bậc 5, 7, 9 có jerk khoảng 1 200 mm/s³, thấp hơn S-curve khoảng 7 lần.

Đây là đánh đổi cơ bản: **S-curve nhanh nhờ chấp nhận jerk cao, nhưng có chặn trên. Đa thức bậc cao êm nhờ jerk
thấp, đổi lại phải chạy lâu hơn.**

---

## 3. Mọi profile cùng thời gian T = 4 s

Phép so sánh này trả lời câu hỏi: **"nếu không cần nhanh, cùng một khoảng thời gian thì profile nào nhẹ nhàng hơn
với tay máy?"**

![Hình 3](toc_do_eef/hinh_3_cung_T.png)

| Profile (T = 4 s) | Tốc độ đỉnh | Gia tốc đỉnh | Jerk đỉnh |
|---|---|---|---|
| Hình thang | 212 mm/s | 253 mm/s² | ∞ |
| Bậc 3 | 240 | 245 | ∞ |
| **Bậc 5** | 300 | **241** | **593** |
| Bậc 7 | 350 | 328 | 838 |
| Bậc 9 | 394 | 415 | 1 232 |
| S-curve | 222 | 268 | 1 502 |

Tốc độ trung bình của mọi profile đều là 160 mm/s, vì cùng quãng đường và cùng thời gian.

![Hình 4](toc_do_eef/hinh_4_chuan_hoa.png)

**Hình 4** chuẩn hoá tốc độ theo tốc độ trung bình. Tỉ số **v_đỉnh / v_TB** là đặc trưng của từng profile:

$$
\frac{v_{peak}}{v_{avg}} = k_v:\quad \text{bậc 3} = 1.5,\ \ \text{bậc 5} = 1.875,\ \ \text{bậc 7} = 2.19,\ \ \text{bậc 9} = 2.46
$$

Với hình thang và S-curve, tỉ số này phụ thuộc vào giới hạn; ở đây lần lượt là 1.33 và 1.39.

### 3.1. Nhận xét

- **Cùng thời gian thì bậc càng cao, đỉnh tốc độ và gia tốc càng lớn.** Bậc 9 có tốc độ đỉnh gần gấp đôi S-curve. Đa
  thức bậc cao "trả giá" cho hai đầu êm bằng cách chạy rất nhanh ở giữa hành trình.
- **Với cùng T, bậc 5 có jerk đỉnh thấp nhất trong các profile có jerk hữu hạn** (593 mm/s³). Điều này đúng với lý
  thuyết: bậc 5 là nghiệm cực tiểu $\int \dddot{q}^{\,2}\,dt$. Bậc 7 và 9 có jerk đỉnh cao hơn, nhưng **jerk bằng 0 ở
  hai đầu**, nên ít kích rung hơn lúc bắt đầu và lúc dừng (xem SO_SANH_BAC_QUY_DAO.md, mục 4).
- **S-curve có jerk đỉnh cao nhất** khi bị kéo dài ra 4 s, vì nó vẫn dồn thay đổi gia tốc vào các pha T_j ngắn.
  Nếu không ưu tiên tốc độ, S-curve không còn lợi thế.

### 3.2. Gia tốc hướng tâm không phụ thuộc profile

Ở đoạn giữa Hình 2, mọi profile đều có gia tốc mũi dao khoảng 400 mm/s², kể cả khi tốc độ gần như không đổi. Đó là
thành phần hướng tâm:

$$
a_n = \frac{|\dot p|^2}{R} \approx \frac{(390\ \text{mm/s})^2}{380\ \text{mm}} \approx 400\ \text{mm/s}^2
$$

Thành phần này chỉ giảm được bằng cách **giảm tốc độ đỉnh**: $a_n$ tỉ lệ với $v^2$, nên giảm tốc độ một nửa thì
$a_n$ giảm 4 lần. Với spindle nặng gắn ở đầu cổ tay nhựa, lực ly tâm $m\,a_n$ tác động ngang lên cổ tay suốt chuyển
động J1.

---

## 4. Chọn profile theo mục đích

| Mục đích | Profile nên dùng | Lý do |
|---|---|---|
| Nhanh nhất, chấp nhận jerk có chặn | **S-curve** | Nhanh gần bằng hình thang, jerk hữu hạn |
| Không ưu tiên tốc độ, jerk tổng nhỏ nhất | **Bậc 5** | Jerk đỉnh thấp nhất khi cùng T, công thức đơn giản |
| Không ưu tiên tốc độ, êm nhất lúc khởi động và dừng | **Bậc 7** (hoặc **bậc 9**) | Jerk bằng 0 ở hai đầu, ít kích rung khi không biết tần số riêng |
| Tránh | Hình thang, bậc 3 | Jerk mũi dao vô hạn |

**Lưu ý khi dùng bậc 7 hoặc 9 với T dài:** tốc độ đỉnh gấp 2.2–2.5 lần tốc độ trung bình. Nếu có giới hạn tốc độ mũi
dao (ví dụ vì an toàn), phải kiểm tra theo **tốc độ đỉnh**, không theo tốc độ trung bình.

---

## 5. Giới hạn tốc độ mũi dao khi chạy PTP

PTP hiện chỉ kiểm tra giới hạn **khớp**. Trên chuyển động mẫu, mũi dao đạt khoảng **400 mm/s**, trong khi
`tool_v_mm_s = 100` chỉ được áp dụng cho quỹ đạo Descartes (`cartesian()`). Với khoan lỗ:

- **Giữa các lỗ, ở độ cao an toàn:** chạy PTP như trên là được, nếu vùng làm việc có che chắn.
- **Tiếp cận và rút dao gần phôi:** dùng **đường thẳng Descartes** (`cartesian(line_path(...))`). Khi đó tốc độ mũi dao
  bị giới hạn trực tiếp bởi `tool_v`, `tool_a`, `tool_j`, và có dạng đúng bằng profile vô hướng của đường đi.
- **Nếu muốn PTP cũng tôn trọng giới hạn mũi dao:** sau khi lập PTP, tính $|\dot p|_{max}$ bằng FK. Nếu nó vượt
  `tool_v`, giãn thời gian theo hệ số $k = |\dot p|_{max} / v_{tool}$; tương tự với gia tốc ($\sqrt{\cdot}$) và jerk
  ($\sqrt[3]{\cdot}$), giống cách `cartesian()` đang làm cho giới hạn khớp.

---

## 6. Giới hạn của phân tích

- Chỉ xét **một** chuyển động mẫu, trong đó J1 chiếm ưu thế. Với chuyển động chủ yếu dùng J2, J3 (đổi tầm với hoặc độ
  cao), $|p'(s)|$ thay đổi nhiều hơn, nên dạng tốc độ mũi dao lệch nhiều hơn so với $\dot s$. Các kết luận định tính
  vẫn giữ nguyên.
- Đây là quỹ đạo **lệnh**, không phải chuyển động thực: chưa tính độ trễ servo, các đoạn 50 ms của QD75, PB03, rung và
  khe hở.
- Jerk mũi dao được tính bằng sai phân số với bước 1 ms, nên có nhiễu nhỏ ở chỗ chuyển pha của S-curve.

## 7. Chạy lại

```bat
cd PC_Code
.venv\Scripts\python.exe -X utf8 tools\ve_hinh_toc_do_eef.py
```

Đổi điểm A, B trong `main()` (biến `p_a`, `p_b`) để thử chuyển động khác. Script in ra góc khớp, hệ số hình học và
các bảng số ở trên.
