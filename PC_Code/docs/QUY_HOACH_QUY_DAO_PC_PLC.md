# Quy hoạch quỹ đạo cho robot khoan 4 DOF: chọn profile vận tốc và luồng tính toán PC → PLC

Tài liệu gồm ba phần:

- **Phần A:** so sánh các profile vận tốc theo độ giật, rung dư, tần số rung riêng và tốc độ mũi dao.
- **Phần B:** kết luận chọn profile tối ưu cho cánh tay này.
- **Phần C:** luồng tính toán chi tiết từ PC xuống PLC trong **một chu kỳ khoan**, đi qua từng đoạn chuyển động.

Mọi số liệu đều tính bằng code thật của dự án: bảng DH đo từ CAD, giới hạn trong `config.ini`, và các hàm
`ptp()`, `cartesian()`, `segment()`, `check_segments()`.

| Nội dung | File |
|---|---|
| Profile, PTP, đường Descartes | [robot/trajectory.py](../robot/trajectory.py) |
| Chia đoạn, mã hoá, nạp xuống PLC | [plc_link/qd75_trajectory.py](../plc_link/qd75_trajectory.py) |
| Chương trình PLC (ST, V2) | [Mitsubishi_Code/CAU_TRUC_CODE_PLC.md](../../Mitsubishi_Code/CAU_TRUC_CODE_PLC.md) |
| Hình và số liệu phần A | [tools/ve_hinh_so_sanh_bac.py](../tools/ve_hinh_so_sanh_bac.py), [tools/ve_hinh_toc_do_eef.py](../tools/ve_hinh_toc_do_eef.py) |
| Ví dụ chu kỳ khoan phần C | [tools/vi_du_chu_ky_khoan.py](../tools/vi_du_chu_ky_khoan.py) |

> **Giả định quan trọng:** tần số rung riêng của tay máy **chưa đo được**. Các con số 3, 5, 10, 20 Hz trong bài là
> ước lượng, và mô hình rung chỉ có một bậc tự do. Tỉ số truyền trong `config.ini [drive]` cũng là **giá trị tạm**.

---

# PHẦN A – SO SÁNH CÁC PROFILE VẬN TỐC

## A1. Các profile và công thức

Một chuyển động điểm–điểm (PTP) từ q₀ đến q₁ được viết qua **biến tiến độ** s: 0 → 1. Cả 4 khớp dùng chung một
s(t), nên bắt đầu và dừng cùng lúc:

$$
q(t) = q_0 + \Delta q\,s(\tau),\qquad \tau = t/T,\qquad
\dot q = \frac{\Delta q}{T}s',\quad \ddot q = \frac{\Delta q}{T^2}s'',\quad \dddot q = \frac{\Delta q}{T^3}s'''
$$

| Profile | s(τ) | Liên tục đến | Jerk ở 2 đầu |
|---|---|---|---|
| Hình thang | 3 đoạn bậc 2 (gia tốc ±a, 0) | vận tốc | **∞** (gia tốc nhảy bậc 4 lần) |
| Bậc 3 | $3\tau^2 - 2\tau^3$ | vận tốc | **∞** (gia tốc nhảy từ 0 lên $6h/T^2$) |
| Bậc 5 | $10\tau^3 - 15\tau^4 + 6\tau^5$ | gia tốc | hữu hạn, nhảy bậc ($60h/T^3$) |
| **Bậc 7** | $35\tau^4 - 84\tau^5 + 70\tau^6 - 20\tau^7$ | jerk | **0** |
| Bậc 9 | $126\tau^5 - 420\tau^6 + 540\tau^7 - 315\tau^8 + 70\tau^9$ | snap | 0 |
| S-curve 7 đoạn | 7 đoạn bậc 3, jerk ∈ {+j, 0, −j} | gia tốc | hữu hạn, bị chặn ≤ j_max |

Đạo hàm của bậc 7 (đã có trong code là `SepticProfile`):

$$
s' = 140\,\tau^3(1-\tau)^3,\qquad s'' = 420\,\tau^2(1-\tau)^2(1-2\tau),\qquad s''' = 840\,\tau(1-\tau)(1-5\tau+5\tau^2)
$$

**Thời gian ngắn nhất** của một profile đa thức, khi có giới hạn v, a, j, là:

$$
T = \max\left(k_v\frac{h}{v_{max}},\ \sqrt{k_a\frac{h}{a_{max}}},\ \sqrt[3]{k_j\frac{h}{j_{max}}}\right)
$$

| | Bậc 3 | Bậc 5 | Bậc 7 | Bậc 9 |
|---|---|---|---|---|
| $k_v$ (= v_đỉnh / v_TB) | 1.5 | 1.875 | 2.1875 | 2.461 |
| $k_a$ | 6 | 5.774 | 7.513 | – |
| $k_j$ | ∞ | 60 | 52.5 | – |

**S-curve:** $T_j = a_{max}/j_{max}$, $T_a = T_j + v_{max}/a_{max}$, $T_v = h/v_{max} - T_a$, $T = 2T_a + T_v$.
Trường hợp quãng ngắn xem [SO_SANH_BAC_QUY_DAO.md](SO_SANH_BAC_QUY_DAO.md), mục 2.5.

Với PTP 4 khớp, giới hạn của s lấy theo khớp chặt nhất: $v_s = \min_i v_{max,i}/|\Delta q_i|$ (tương tự cho a, j).

### Ví dụ: J4 quay 60° (v = 30 °/s, a = 40 °/s², j = 200 °/s³)

![So sánh s, v, a, j](so_sanh_bac/hinh_1_s_v_a_j.png)

| Profile | T ngắn nhất | Gia tốc đỉnh | Jerk |
|---|---|---|---|
| Hình thang | **2.75 s** | 40 | ∞ |
| Bậc 3 | 3.00 s | 40 | ∞ |
| S-curve | **2.95 s** | 40 | ≤ 200 |
| Bậc 5 | 3.75 s | 24.6 | ≤ 68 |
| Bậc 7 | 4.38 s | 23.6 | ≤ 38 |

S-curve nhanh vì nó chạy sát **cả 3** giới hạn cùng lúc. Các đa thức không tận dụng hết a_max: đỉnh gia tốc của
chúng chỉ khoảng 60 % giới hạn.

---

## A2. Vì sao jerk gây rung: mô hình và công thức

Coi phần mềm nhất của tay máy (cổ tay in 3D, hộp số vuông góc J4, Harmonic, dây đai) như một lò xo. Gọi:
- $f$ là tần số riêng, $\omega = 2\pi f$;
- $\zeta$ là hệ số cản;
- $e$ là độ lệch đàn hồi của mũi dao;
- $a_{lệnh}(t)$ là gia tốc lệnh của mũi dao.

Phương trình dao động:

$$
\ddot e + 2\zeta\omega\dot e + \omega^2 e = -\,a_{lệnh}(t)
$$

**Rung dư sau khi dừng** (bỏ qua cản, là trường hợp xấu nhất):

$$
\boxed{\,A(\omega) = \frac{1}{\omega}\left|\int_0^T a_{lệnh}(t)\,e^{-i\omega t}\,dt\right|\,}
$$

Như vậy, rung dư tỉ lệ với **phổ Fourier của gia tốc lệnh** tại tần số riêng. Profile càng trơn thì phổ càng giảm
nhanh theo tần số:

| Profile | Gián đoạn đầu tiên | Rung dư A giảm theo |
|---|---|---|
| Hình thang, bậc 3 | gia tốc | $1/\omega^2$ |
| Bậc 5, S-curve | jerk | $1/\omega^3$ |
| Bậc 7 | snap | $1/\omega^4$ |
| Bậc 9 | đạo hàm bậc 5 | $1/\omega^5$ |

**Riêng S-curve:** gia tốc của nó là tích chập của hai xung chữ nhật, nên phổ có thừa số
$\left|\sin(\pi f T_j)/(\pi f T_j)\right|$. Thừa số này **bằng 0 khi $f = k/T_j$**. Nếu chọn $T_j = 1/f$ thì rung dư
triệt tiêu đúng tại f. Nhưng điều này **chỉ đúng khi biết chính xác f**.

---

## A3. Kết quả rung dư

![Phổ rung dư](so_sanh_bac/hinh_3_pho_rung_du.png)

**J4 quay 60°, tay đòn 250 mm, mode 5 Hz, ζ = 0.03** (mô phỏng theo thời gian):

| Hình thang | Bậc 3 | Bậc 5 | Bậc 7 | S-curve (T_j = 0.2 s = 1/5 Hz) |
|---|---|---|---|---|
| ±0.155 mm | ±0.187 mm | ±0.009 mm | **±0.001 mm** | ±0.004 mm |

Kết quả này giả định tần số riêng đúng bằng 5 Hz. Nhưng tần số thật chưa biết, nên cần xét **trường hợp xấu nhất
trong dải ±15 %** quanh tần số giả định (rung dư không cản, mm):

| Profile | 5 Hz ±15 % | 10 Hz ±15 % | 20 Hz ±15 % |
|---|---|---|---|
| Hình thang | 0.775 | 0.227 | 0.047 |
| Bậc 3 | 0.472 | 0.117 | 0.031 |
| Bậc 5 | 0.028 | 0.0037 | 0.0005 |
| **Bậc 7** | **0.0022** | **0.0001** | **< 0.0001** |
| S-curve, T_j = 0.2 s | 0.095 | 0.030 | 0.0042 |

**Nhận xét:**
- Hình thang và bậc 3 kém hơn bậc 5 hơn 10 lần ở mọi tần số. **Loại bỏ.**
- S-curve chỉ tốt khi tần số trùng khớp. Lệch 15 % thì S-curve kém bậc 5 khoảng 3 lần và kém bậc 7 khoảng 40 lần.
- **Bậc 7 bền vững nhất khi không biết tần số.**

---

## A4. Tốc độ mũi dao (end-effector)

Mũi dao $p = \mathrm{FK}(q(s))$ đi trên một đường cong cố định. Profile chỉ quyết định tốc độ đi trên đường đó:

$$
|\dot p| = |J(q)\Delta q|\cdot\dot s,\qquad
\ddot p = \underbrace{p'(s)\,\ddot s}_{\text{tiếp tuyến}} + \underbrace{p''(s)\,\dot s^2}_{\text{hướng tâm}}
$$

![Tốc độ mũi dao](toc_do_eef/hinh_2_toi_thieu.png)

Ví dụ: PTP đi từ lỗ (150, 350, 80) đến lỗ (−350, 100, 150). J1 quay 98° và quyết định thời gian.

| Profile | T ngắn nhất | Tốc độ mũi dao đỉnh | Tốc độ TB | Jerk mũi dao đỉnh |
|---|---|---|---|---|
| Hình thang | 2.14 s | 397 mm/s | 299 mm/s | ∞ |
| S-curve | 2.24 s | 396 | 285 | 8 566 mm/s³ |
| Bậc 5 | 3.07 s | 390 | 208 | 1 307 |
| **Bậc 7** | 3.58 s | 390 | 178 | 1 164 |
| Bậc 9 | 4.03 s | 390 | 158 | 1 202 |

- **Tốc độ đỉnh gần như bằng nhau ở mọi profile**, vì J1 luôn chạm v_max. Khác nhau ở tốc độ trung bình: profile bậc
  càng cao càng ít thời gian chạy ở tốc độ đỉnh.
- Mũi dao còn có **gia tốc hướng tâm** khoảng $v^2/R \approx 400$ mm/s², vì nó đi theo cung tròn quanh trục đế. Profile
  không triệt tiêu được thành phần này, chỉ có giảm tốc độ mới giảm được.
- ⚠ PTP chỉ bị giới hạn theo khớp. Mũi dao đạt khoảng 400 mm/s, **gấp 4 lần `tool_v = 100 mm/s`**. Vì vậy gần phôi phải
  dùng đường thẳng Descartes.

---

## A5. Khi không đo được tần số rung: quy tắc chọn thời gian T

Với profile đa thức, rung dư chỉ phụ thuộc vào **tích f·T** và **quãng đường D mà mũi dao đi**:

$$
A = D\cdot R(fT),\qquad R(fT) = \frac{1}{2\pi fT}\left|\int_0^1 s''(\tau)\,e^{-i2\pi fT\tau}\,d\tau\right|
$$

Lấy **đường bao trên** của R (bỏ qua các "hố" triệt tiêu ngẫu nhiên). Nếu chọn

$$
\boxed{\,T \ge \frac{N}{f_{min}}\,}
$$

thì rung dư nhỏ hơn mức cho phép A_tol với **mọi** tần số f ≥ f_min, kể cả khi không biết f chính xác.

![Đường bao N](quy_hoach_pc_plc/hinh_3_duong_bao_N.png)

**Bảng tra N cho bậc 7**, theo tỉ số A_tol / D:

| A_tol / D | 1e-3 | 3e-4 | 1e-4 | 3e-5 | 1e-5 |
|---|---|---|---|---|---|
| N = f_min·T | 5.2 | 7.2 | 10.1 | 13.2 | 18.0 |

**So sánh các profile** ở cùng mức A ≤ 0.01 mm (ví dụ D ≈ 262 mm):

| Profile | N cần | T khi f_min = 3 Hz |
|---|---|---|
| Bậc 5 | 22.6 | 7.5 s |
| Cycloid (gia tốc hình sin) | 19.6 | 6.5 s |
| **Bậc 7** | **13.0** | **4.3 s** |
| Bậc 9 | 9.5 | 3.2 s |

Với cùng độ êm, **profile bậc càng cao thì T cần càng ngắn**. Bậc 9 có lợi thêm khoảng 25 % thời gian so với bậc 7,
nhưng đổi lại tốc độ đỉnh và gia tốc đỉnh cao hơn (k_v = 2.46). **Bậc 7 là điểm cân bằng.**

---

## A6. Đoạn 50 ms trên QD75 và bộ làm mượt PB03

QD75 chạy mỗi đoạn 50 ms bằng nội suy **tuyến tính**, nên vận tốc thực tế có dạng **bậc thang 20 Hz**, dù trên PC
dùng profile nào.

![Đoạn QD75 và PB03](so_sanh_bac/hinh_5_doan_qd75_pb03.png)

| Trường hợp | Rung dư khi tay máy có mode 20 Hz | Võng lớn nhất khi chạy, mode 20 Hz |
|---|---|---|
| Quỹ đạo lý tưởng (PC) | 0.0001 mm | 0.011 mm |
| Đoạn 50 ms, không làm mượt | **0.110 mm** | **0.352 mm** |
| + PB03 = 50 ms trên driver | 0.0034 mm | 0.018 mm |

Bộ làm mượt lệnh vị trí của driver (**PB03 ≈ 50 ms**, bằng độ dài đoạn) có điểm không đúng tại 20, 40, 60 Hz, nên
khử được bậc thang. **Bắt buộc phải bật**, bất kể dùng profile nào.

---

# PHẦN B – KẾT LUẬN: PROFILE TỐI ƯU CHO CÁNH TAY NÀY

> **Đã chốt:** profile **bậc 7** (`septic`) cho mọi PTP và đường thẳng; chỉ đoạn ăn dao khoan dùng S-curve. Khai báo ở
> `config.ini [planning]` (`profile`, `feed_profile`, `f_min_hz`, `a_tol_mm`, `ptp_tool_v_mm_s`, thông số chu kỳ khoan).
> Bộ lập là [robot/planner.py](../robot/planner.py); chạy cả chu kỳ: `python -m robot.planner --holes 150,350 -200,340`
> (tái tạo đúng bảng C5, kèm QD75 giả lập kiểm tra từng chuyển động).

## B1. Đặc điểm quyết định

1. **Kết cấu mềm, có khe hở:** cổ tay và giá kẹp spindle in 3D, hộp số vuông góc J4, dây đai J3, spindle khoảng
   1.5 kg ở đầu tay. Tần số riêng thấp (ước lượng 3–10 Hz) và **chưa đo được**.
2. **Ứng dụng khoan:** mũi khoan phải **đứng yên, không rung** trước khi chạm phôi. Tốc độ di chuyển không phải ưu tiên
   hàng đầu, vì thời gian ăn dao chiếm phần lớn chu kỳ.
3. **Nền tảng thực thi:** QD75 chạy các đoạn 50 ms. Quỹ đạo được lập trước trên PC.

## B2. Lựa chọn tối ưu theo từng loại chuyển động

| Loại chuyển động | Profile | Giới hạn / thời gian | Lý do |
|---|---|---|---|
| **PTP giữa các lỗ** (ở mặt phẳng an toàn) | **Bậc 7** (`'septic'`) | $T = \max(T_{lim},\ N/f_{min})$, với f_min = 3 Hz và N tra theo A_tol/D (A_tol = 0.02 mm) | Bền vững nhất khi không biết f; jerk bằng 0 ở hai đầu |
| **Hạ xuống / rút lên / thoát phoi** (đường thẳng Descartes) | **Bậc 7** theo độ dài đường đi | `tool_v`, `tool_a`, `tool_j` | Đi thẳng, tốc độ mũi dao bị giới hạn trực tiếp, dừng êm |
| **Ăn dao (khoan)** | **S-curve** (cần đoạn tốc độ không đổi) | v = F (ví dụ 2 mm/s), **a = 5 mm/s², j = 15 mm/s³** (T_j = 0.33 s ≥ 1/f_min) | Feed phải đều. Với a, j nhỏ, rung dư ≤ 0.0065 mm (so với 0.19 mm nếu dùng giới hạn mặc định a = 400, j = 4000) |
| Về home, không cần chính xác | Bậc 7 theo T_lim | Giới hạn khớp | Đơn giản, êm |
| **Không dùng** | Hình thang, bậc 3 | – | Jerk vô hạn |

**Kèm theo bắt buộc:**
- **PB03 ≈ 50 ms** trên cả 4 driver (khử bậc thang 20 Hz).
- **Pr.34 = 1** (S-curve) và **Pr.35 = 100 %** trên QD75.
- **Chờ 0.3–0.5 s** sau khi hạ tới điểm tiếp cận, trước khi ăn dao.
- **Luôn tiếp cận lỗ theo cùng một chiều**, để khe hở J4 luôn bị đẩy về cùng một phía.

## B3. Khi đã đo được tần số riêng thật

| Trường hợp | Chuyển sang |
|---|---|
| f ổn định theo tư thế (chênh < 30 %) | **S-curve** cho PTP, với $j_{max} = a_{max}\cdot f$ ($T_j = 1/f$). Nhanh hơn bậc 7 khoảng 30–40 % mà vẫn không rung |
| f thay đổi nhiều theo tư thế | Giữ bậc 7. Cập nhật f_min thật để giảm T. Tuỳ chọn thêm input shaping ZVD |

---

# PHẦN C – LUỒNG TÍNH TOÁN QUỸ ĐẠO TỪ PC XUỐNG PLC TRONG MỘT CHU KỲ

## C1. Kiến trúc và nguyên tắc

```
 PC (Python)                                       PLC Q10UDEH                      QD75D4
 ─────────────────────────────────────────────────────────────────────────────────────────
 Job (danh sách lỗ) → kế hoạch chuyển động → [cho TỪNG chuyển động]:
   ① đích → ② IK → ③ profile q(t), mẫu 2 ms → ④ kiểm tra giới hạn / va chạm
   → ⑤ chia đoạn 50 ms, chọn trục chuẩn → ⑥ kiểm tra đoạn → ⑦ mã hoá 16 word/đoạn
   → ⑧ ghi bảng tạm D1000.., D300, D327; LOAD (D320/D321) ──► kiểm tra, chép 50 đoạn/chu kỳ ─► data No.1..N
   → ⑨ RUN ──► kiểm tra an toàn, đúng vị trí đầu ─► Cd.3 + start ─► nội suy 4 trục ABS4
   → ⑩ đọc D210..D227 mỗi 50 ms đến khi D210 = 3, so xung cuối
```

Giao thức lệnh chi tiết (mã lệnh, ack, lý do từ chối, an toàn, heartbeat): [CAU_TRUC_CODE_PLC.md](../../Mitsubishi_Code/CAU_TRUC_CODE_PLC.md) mục 3 và 4.

**Nguyên tắc:** PC **lập trước toàn bộ một chuyển động**, nạp xuống một lần, rồi QD75 tự chạy bằng phần cứng.
Ethernet có độ trễ không đều (khoảng 10–30 ms mỗi lệnh), nên **không** gửi từng điểm theo thời gian thực. Mỗi chuyển
động dừng–dừng (một PTP hoặc một đường thẳng) là **một lần nạp**, tối đa 590 đoạn.

## C2. Chuẩn bị đầu chu kỳ (một lần cho mỗi job)

| Bước | Việc | Code / thiết bị |
|---|---|---|
| P1 | Đọc cấu hình: bảng DH, home offset, giới hạn mềm, giới hạn chuyển động, quy đổi xung | `robot_config.load()`, `tj.load_limits()`, `qd.load_drive()` |
| P2 | Robot đã **homing (OPR)**: vị trí QD75 bằng 0 tương ứng với góc thực 0 | QD75 OPR + PM-L25 (chưa có trong ladder V2) |
| P3 | Đọc vị trí hiện tại 4 trục rồi đổi ra góc: $q = p_{xung} / (\text{ppr}\cdot\text{ratio}\cdot\text{dir}/2\pi)$ | `D220..D227`, `drive.to_rad()` |
| P4 | Nạp job (danh sách lỗ trong hệ phôi). Camera hoặc marker cho ma trận phôi → robot. Đổi toạ độ lỗ sang hệ robot | (giai đoạn vision) |
| P5 | Sắp thứ tự lỗ (nearest-neighbour), sinh **danh sách chuyển động** (C3) | |
| P6 | Bật spindle, chờ đủ tốc | *đề xuất:* spindle on / ready, cần bảng gán X/Y và driver BS52 (**chưa có trong ladder V2**) |

## C3. Kế hoạch chuyển động của một lỗ

Ví dụ: mặt phôi z = 50 mm, mặt an toàn cao hơn 30 mm, điểm tiếp cận cao hơn 2 mm, lỗ sâu 8 mm, khoan mổ mỗi lần
4 mm, ăn dao 2 mm/s, dao chĩa xuống (pitch = −90°).

```
   z (mm)
    80 ─ P_safe ●━━━━━━━━━━━━━━ PTP bậc 7 ━━━━━━━━━━━━━━● P_safe (lỗ kế tiếp)
                ┃ (.2) thẳng bậc 7             (.4) ┃
    52 ─ P_app  ●  ◄──(.3.1c) thoát phoi, bậc 7 ──┐ ┃
                ┃ (.3.1b) ăn dao S-curve 2 mm/s   │ ┃
    46 ─        ●──────────────────────────────────┘ ┃   (−4 mm)
                ┃ (.3.2a) về đáy −0.5 mm, bậc 7       ┃
                ┃ (.3.2b) ăn dao tới −8 mm            ┃
    42 ─        ● ──(.3.2c) rút về P_app──► (.4) rút lên P_safe
```

| Đoạn | Loại | Từ → đến | Profile |
|---|---|---|---|
| .1 | PTP | vị trí hiện tại → P_safe(lỗ i) | bậc 7, $T = \max(T_{lim}, N/f_{min})$ |
| .2 | Thẳng | P_safe → P_app | bậc 7, giới hạn tool |
| (chờ) | – | 0.3–0.5 s cho tắt rung | – |
| .3.kb | Thẳng | đáy hiện tại → đáy + peck | **S-curve**, v = F, a = 5, j = 15 |
| .3.kc | Thẳng | đáy → P_app (thoát phoi) | bậc 7 |
| .3.ka | Thẳng | P_app → đáy cũ − 0.5 mm | bậc 7 |
| .4 | Thẳng | P_app → P_safe | bậc 7 |

## C4. Pipeline cho MỖI đoạn chuyển động (10 bước)

Minh hoạ bằng đoạn đầu tiên, **L1.1: PTP từ home đến điểm trên lỗ 1** (150, 350, 80).

### ① Xác định đích
Đích của PTP là vị trí và hướng mũi dao: $(x, y, z, \text{pitch}) = (150, 350, 80, -90°)$, trong hệ toạ độ thế giới
(z = 0 ở mặt bàn).

### ② Động học nghịch (IK)
`ik_solver(cfg, robot, q_hiện_tại)`:
1. Đổi từ hệ thế giới sang hệ CAD (lật trục Y), rồi `robot.ik_all()` cho tối đa 4 nghiệm (2 nhánh vai × 2 nhánh khuỷu).
2. Đổi từng nghiệm từ góc DH sang góc thực: $q = \text{dir}\cdot(q_{DH} - q_{home})$.
3. Loại các nghiệm vượt **giới hạn mềm** và các nghiệm vi phạm ràng buộc $q_3 + q_4 \ge q_{34,min}$.
4. Chọn nghiệm **gần nghiệm hiện tại nhất**, để tránh lật nhánh.

Kết quả: $q_1 = (1.27°, -60.36°, -16.95°, 77.30°)$.

### ③ Lập profile và lấy mẫu
`tj.ptp(q0, q1, lim, 'septic', T_min=T_rob)`:
1. $\Delta q = q_1 - q_0$. Giới hạn chuẩn hoá: $v_s = \min_i v_i/|\Delta q_i|$, tương tự $a_s$, $j_s$.
2. $T_{lim} = \max(2.1875/v_s,\ \sqrt{7.513/a_s},\ \sqrt[3]{52.5/j_s}) = 5.64$ s.
3. **Chống rung:**
   - Quãng đường mũi dao $D = \sum|\Delta p|$ tính bằng FK dọc đường: D = 360 mm.
   - $A_{tol}/D = 0.02/360 = 5.6\cdot10^{-5}$, tra bảng được N ≈ 11.2.
   - $T_{rob} = 11.2 / 3 = 3.72$ s.
4. $T = \max(5.64,\ 3.72) = 5.64$ s. Ở chuyển động này, giới hạn khớp quyết định (J4 quay 77°).

   Ở **L2.1** (PTP sang lỗ 2) thì ngược lại: $T_{lim}$ = 1.93 s nhưng $T_{rob}$ = 3.72 s, nên chống rung quyết định.
   Nếu $T_{rob} > T_{lim}$, profile được giãn theo thời gian với hệ số $k = T_{rob}/T_{lim}$, tức giới hạn mới là
   $v/k,\ a/k^2,\ j/k^3$. Dạng profile giữ nguyên.
5. Lấy mẫu 2 ms: $q(t_n) = q_0 + \Delta q\,s(t_n/T)$, kèm $\dot q, \ddot q, \dddot q$.

**Với đường thẳng** (`tj.cartesian`), cách làm khác:
1. Lập profile trên **độ dài cung** σ(t) với giới hạn mũi dao.
2. Tại mỗi mẫu 2 ms: $p = p_0 + (p_1 - p_0)\,\sigma/L$, rồi IK ra q. Giữ nhánh nghiệm liên tục, không nhảy 2π.
3. Tính đạo hàm khớp bằng sai phân. Nếu có khớp vượt giới hạn thì giãn thời gian rồi lặp lại (tối đa 4 lần).

### ④ Kiểm tra trước khi nạp
| Kiểm tra | Điều kiện | Code |
|---|---|---|
| Giới hạn v, a, j từng khớp | $k = \max(\max|\dot q_i|/v_i,\ \sqrt{\max|\ddot q_i|/a_i},\ \sqrt[3]{\max|\dddot q_i|/j_i}) \le 1$ | `tj.check()` |
| Giới hạn mềm, $q_3+q_4$ | tại **mọi mẫu** trên đường đi | `Planner.check_path()` ([robot/planner.py](../robot/planner.py)): kiểm tra mọi mẫu của cả PTP và đường thẳng |
| Không xuống dưới mặt bàn hoặc phôi | $z_{\text{mọi part}} \ge z_{min}$ dọc đường | `Planner.check_path()` (mũi dao so với `z_min`; thêm `FloorCheck` để kiểm tra toàn khâu) |
| Tốc độ mũi dao (an toàn) | $|\dot p|_{max}$ ≤ `ptp_tool_v_mm_s` × override, vượt thì giãn thời gian $k$ | `Planner.ptp_q()` |

Kết quả L1.1: k = 1.00 (J4 chạm đúng giới hạn), tốc độ mũi dao đỉnh 140 mm/s.

### ⑤ Chia đoạn và đổi ra xung
`qd.segment(tr, drive)`:

1. Độ dài đoạn: $\Delta t = \max(0.05,\ T/590)$ = 50 ms, nên N ≈ T/Δt.
2. Lấy mẫu lại $q_k = q(k\,\Delta t)$ bằng nội suy tuyến tính trên quỹ đạo 2 ms.
3. Đổi ra xung tuyệt đối:
$$
p_{k,i} = \mathrm{round}\!\left(q_{k,i}\cdot\frac{\text{ppr}_i\cdot\text{ratio}_i\cdot\text{dir}_i}{2\pi}\right)
\quad\Big(\text{J1–J3: }2\,777.8\ \text{xung}/°,\ \text{J4: }277.8\ \text{xung}/°\ \text{với tỉ số tạm}\Big)
$$
4. Mẫu nào không đổi xung so với mẫu trước (thường ở đầu và cuối profile) thì **gộp vào đoạn sau**. Ví dụ: đoạn 1
   của L1.1 dài 100 ms thay vì 50 ms.
5. **Tốc độ trục chuẩn** của đoạn k (Pr.20 = 1, bắt buộc với nội suy 4 trục; trục chuẩn r = khớp đi nhiều nhất của chuyển động):
$$
V_k = \frac{|p_{k,r} - p_{k-1,r}|}{\Delta t_k}\ \ [\text{pps}]
$$

L1.1 có 110 đoạn.

### ⑥ Kiểm tra đoạn
`qd.check_segments(segs, drive, p_start)`:

| Kiểm tra | Điều kiện |
|---|---|
| Số đoạn | N ≤ 590 (No.1..590; No.600 dành cho chạy tay) |
| Tốc độ từng trục | $|\Delta p_{k,i}|/\Delta t_k \le$ Pr.8 trục i |
| Tốc độ trục chuẩn | $V_k \le$ Pr.8 của trục chuẩn r (trục đối tác kiểm riêng ở dòng trên) |
| Chuyển tốc giữa 2 đoạn kịp trong 1 đoạn | $\dfrac{\max|V_k - V_{k-1}|}{\text{Pr.8}_1}\cdot \text{ACC}_1 \le \Delta t$ (ACC₁ = Pr.25 = 1000 ms) |

Có cảnh báo nào thì **không gửi**. Chu kỳ ví dụ không có cảnh báo nào.

### ⑦ Mã hoá: 16 word cho mỗi đoạn
`qd.stage_words(segs)` → đoạn k nằm tại `D(1000 + 16k)`:

| Offset | Nội dung | Ghi chú |
|---|---|---|
| +0 | Positioning identifier | **1A53h** = Da.2 ABS4 (1Ah), giảm tốc No.1, tăng tốc No.1, **continuous path**; đoạn cuối **1A50h** = end |
| +1..+3 | 0 | M code, dwell, dự phòng |
| +4/+5 | $V_k$ (32 bit, word thấp trước) | pps |
| +6/+7 | Đích trục 1 (32 bit) | xung tuyệt đối |
| +8/+9, +10/+11, +12/+13 | Đích trục 2, 3, 4 | |
| +14/+15 | 0 | |

Ví dụ thật, 3 đoạn đầu của L1.1:

```
đoạn 1: id 1A53  V = 10 pps   đích [0, -1, 0, 0]   Δt = 100 ms
        D1000..: [6739, 0,0,0, 10,0, 0,0, -1,-1, 0,0, 0,0, 0,0]
đoạn 2: id 1A53  V = 45 pps   đích [0, -3, -1, 0]
        D1016..: [6739, 0,0,0, 45,0, 0,0, -3,-1, -1,-1, 0,0, 0,0]
đoạn 3: id 1A53  V = 123 pps  đích [0, -9, -2, 1]
...
đoạn 110: id 1A50 (end)
```

6739 = 1A53h. Cặp (−1, −1) là số 32 bit −1 viết dưới dạng 2 word có dấu.

### ⑧ Truyền xuống PLC và nạp vào QD75 (LOAD)
`plc_job.Link.load()`:
1. `batchwrite_wordunits("D1000", ...)`, mỗi lệnh MC tối đa 960 word. L1.1 có 1 760 word nên cần 2 lệnh.
2. Ghi `D300 = N`, `D327` = trục chuẩn, `D328` = thời gian chạy tối đa, `D340..D349` = vị trí đầu mong đợi và dung sai.
3. Ghi **một lệnh MC** `[D320 = 1 (LOAD), D321 = n+1]`.
4. **PLC** kiểm tra theo thứ tự ưu tiên (an toàn, lỗi chốt, heartbeat, BUSY, 1 ≤ N ≤ 590, trục chuẩn…). Từ chối thì `D323 = 9` kèm lý do `D324`, chấp nhận thì `D323 = 1`, `D322 = n+1`.
5. `P_TRAJ` chép 50 đoạn mỗi chu kỳ quét vào bộ nhớ đệm QD75. Xong: `D210 = 1`. PC đọc `D210` mỗi 50 ms, chờ tối đa vài giây. `D210 = 9` thì báo lỗi.

### ⑨ Kiểm tra vị trí đầu và chạy (RUN)
`plc_job.Link.run()`:
1. Ghi `[D320 = 2 (RUN), D321 = n+2]`.
2. **PLC** kiểm tra: an toàn phần cứng, không lỗi, có heartbeat, `D210 = 1`, đã xác nhận gốc, **vị trí hiện tại đúng vị trí đầu** (D340.. ± D348), không BUSY. Lệch thì từ chối, không chạy.
3. Chấp nhận: Cd.3 = 1 trên trục chuẩn, yêu cầu start, `D210 = 2`. **QD75** chạy liên tục data No.1 → N bằng nội suy 4 trục, đổi tốc ở chỗ nối bằng S-curve nội bộ; driver làm mượt tiếp bằng PB03.

### ⑩ Giám sát và kết thúc
1. PC đọc `D210..D227` (18 word, 1 lệnh) mỗi 50 ms: `D211` data No. đang chạy, `D212..D215` mã lỗi trục, `D220..D227` vị trí.
2. BUSY tắt và không lỗi: `D210 = 3`. PC đọc vị trí cuối, so với xung kế hoạch (lệch > 2 xung là lỗi).
3. Dừng: lệnh `STOP` (D320 = 3), PLC bật Y stop 4 trục. Có lỗi trục: `D210 = 9`, đọc `D212..D215`, sửa nguyên nhân, gửi `RESET` (D320 = 4).
4. Cập nhật vị trí hiện tại = vị trí cuối, rồi sang chuyển động kế tiếp (quay lại bước ①).

## C5. Toàn bộ một chu kỳ khoan 2 lỗ (số liệu thật)

Lỗ 1 (150, 350), lỗ 2 (−200, 340). Mặt phôi z = 50, sâu 8 mm, mổ 2 lần × 4 mm, ăn dao 2 mm/s. Bắt đầu và kết thúc ở home.

| # | Chuyển động | Profile | T (s) | k | Số đoạn | Word | v mũi dao đỉnh | Ghi chú |
|---|---|---|---|---|---|---|---|---|
| 1 | L1.1 PTP → trên lỗ 1 | PTP bậc 7 | 5.64 | 1.00 | 110 | 1 760 | 140 mm/s | T_lim = 5.64 > T_rob = 3.72 |
| 2 | L1.2 Hạ xuống tiếp cận | Thẳng bậc 7 | 1.22 | 0.98 | 24 | 384 | 50 | 28 mm |
| 3 | L1.3.1b Ăn dao tới 4 mm | Thẳng S-curve | 3.73 | 0.25 | 72 | 1 152 | 2.0 | 6 mm @ 2 mm/s |
| 4 | L1.3.1c Thoát phoi | Thẳng bậc 7 | 0.70 | 0.98 | 14 | 224 | 19 | 6 mm |
| 5 | L1.3.2a Về đáy −0.5 | Thẳng bậc 7 | 0.68 | 0.98 | 13 | 208 | 18 | 5.5 mm |
| 6 | L1.3.2b Ăn dao tới 8 mm | Thẳng S-curve | 2.98 | 0.25 | 58 | 928 | 2.0 | 4.5 mm |
| 7 | L1.3.2c Thoát phoi | Thẳng bậc 7 | 0.83 | 0.98 | 17 | 272 | 26 | 10 mm |
| 8 | L1.4 Rút lên an toàn | Thẳng bậc 7 | 1.22 | 0.98 | 24 | 384 | 50 | 28 mm |
| 9 | L2.1 PTP → trên lỗ 2 | PTP bậc 7 | 3.72 | 0.52 | 73 | 1 168 | 214 | **T_rob = 3.72 > T_lim = 1.93** |
| 10–16 | L2.2 … L2.4 | (như lỗ 1) | 11.3 | | 222 | | | |
| 17 | Về home | PTP bậc 7 | 5.18 | 1.00 | 101 | 1 616 | 225 | |
| | **Tổng** | | **37.2 s** | | | | | **17 lần nạp** |

![Chu kỳ khoan](quy_hoach_pc_plc/hinh_4_chu_ky_khoan.png)

**Nhận xét:**
- Mọi chuyển động đều **dưới 590 đoạn** và không có cảnh báo Pr.8. Chuyển động dài nhất có 110 đoạn.
- Các đoạn thẳng đều có k ≈ 0.98: hàm `cartesian()` đã giãn thời gian để không khớp nào vượt giới hạn.
- Các đoạn ăn dao có k = 0.25: khớp chỉ dùng 25 % giới hạn, vì tốc độ do feed quyết định.
- Thời gian **ăn dao** (khoảng 13.4 s) chiếm khoảng 36 % chu kỳ. PTP chiếm khoảng 14.5 s.

### Thời gian phụ cho mỗi lần nạp (ước lượng, cần đo trên máy thật)

| Việc | Thời gian |
|---|---|
| Ghi D1000.. (1–2 lệnh MC) + D300, D327, D340.. | ~20–60 ms |
| LOAD, PLC chép 50 đoạn/chu kỳ quét, chờ D210 = 1 (đọc mỗi 50 ms) | ~100–300 ms tùy số đoạn |
| RUN và chờ ack | ~50–100 ms |

**Cách giảm:** *ghi trước* bảng tạm của chuyển động k+1 khi QD75 còn đang chạy chuyển động k (PLC chỉ chép khi nhận LOAD và không BUSY); hoặc gộp các chuyển động của một lỗ vào một lần nạp (cần đồng bộ spindle và dwell trong positioning data, phức tạp hơn, chỉ làm sau khi bản cơ bản chạy ổn).

## C6. Tóm tắt dòng dữ liệu của một đoạn

```
(x,y,z,pitch) ──IK──► q [rad] ──ptp/cartesian──► q(t) mẫu 2 ms, n×4 ── check(): k ≤ 1, giới hạn mềm, z_min
   ──► segment(): Δt = 50 ms, p_k = round(q_k·ppr·ratio·dir/2π) [xung], V_k theo trục chuẩn, id 1A53h / 1A50h
   ──► check_segments(): N ≤ 590, Pr.8 từng trục, chuyển tốc
   ──► stage_words(): 16 word/đoạn → D1000 + 16k ; D300 = N ; D327 = trục chuẩn
   ──► LOAD (D320/D321) → PLC chép vào bộ nhớ đệm QD75 (data No.1..N), D210 = 1
   ──► RUN → QD75 ABS4 continuous path → xung → servo ; D210 = 2 → 3 (xong) / 9 (lỗi)
```

## C7. Tham số phần cứng phải đặt cho luồng này

| Nơi | Tham số | Giá trị | Lý do |
|---|---|---|---|
| Driver (cả 4) | **PB03** làm mượt lệnh vị trí | ≈ 50 ms | Khử bậc thang 20 Hz (A6) |
| Driver (cả 4) | Auto-tuning khi đã lắp tải thật, notch filter | theo đo | Servo không tự gây rung |
| QD75 | Pr.1 đơn vị | 3 (pulse) | Tránh QD75 tự quấn góc 0–360° |
| QD75 | **Pr.34 / Pr.35** | 1 (S-curve) / 100 % | Chỗ nối giữa các đoạn mềm hơn |
| QD75 | Pr.8 giới hạn tốc độ | theo v_max + 5 % từng khớp ([QD75D4_Cau_Hinh.md](../../Mitsubishi_Code/QD75D4_Cau_Hinh.md) mục 2) | PC kiểm từng trục; trục chuẩn do PC chọn |
| QD75 | Pr.25 / Pr.28 (Acc/Dec No.1) | 1 000 ms | Khớp với `ACC1_MS` trong code |
| QD75 | Pr.20 | **1 (tốc độ trục chuẩn)**, bắt buộc, đặt 0 báo lỗi 523 | Khớp cách tính $V_k$ |
| QD75 | Pr.12 / Pr.13 giới hạn mềm | theo `[soft_limits]` | Lớp bảo vệ thứ 2, độc lập với PC |
| `config.ini` | `segment_dt_s` | 0.05 | Bằng PB03 |
| Code | f_min, A_tol, a/j khi ăn dao | 3 Hz, 0.02 mm, 5 / 15 | Phần B. Cập nhật khi đã đo f |

---

## Việc còn thiếu để luồng này chạy trên máy thật

1. **Xác nhận tỉ số truyền và điện tử gear.** Sai tỉ số thì robot chạy sai góc. Đây là việc phải làm trước tiên.
2. Biên dịch và nạp bộ `st/` (PLC V2) trong GX Works2, rồi chạy `plc_job.py --real` với override thấp.
3. **Homing OPR**, **spindle** (bật/tắt, ready) và servo-on trong ladder: chưa có (heartbeat đã có ở D330).
4. Bổ sung **kiểm tra giới hạn mềm và z_min dọc đường PTP** (hiện chỉ kiểm tra tại đích).
5. Đo tần số riêng thật (gõ + gia tốc kế, hoặc MR Configurator2), rồi cập nhật f_min, hoặc chuyển PTP sang S-curve theo B3.
6. Đo thời gian phụ thực tế của mỗi lần nạp, rồi áp dụng "ghi trước" (C5).

## Chạy lại các số liệu

```bat
cd PC_Code
.venv\Scripts\python.exe -X utf8 tools\ve_hinh_so_sanh_bac.py     :: phần A1–A3, A6
.venv\Scripts\python.exe -X utf8 tools\ve_hinh_toc_do_eef.py      :: phần A4
.venv\Scripts\python.exe -X utf8 tools\vi_du_chu_ky_khoan.py      :: phần A5, C4, C5
```
