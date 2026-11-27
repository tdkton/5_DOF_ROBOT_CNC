# Workspace, điểm kỳ dị, quy hoạch quỹ đạo và hạn chế do sức nặng spindle

Tài liệu tiếp theo [LY_THUYET_ROBOT_4DOF.md](LY_THUYET_ROBOT_4DOF.md) (FK, IK, Jacobian). Nội dung:

1. **Workspace**: mũi dao tới được những đâu, nhất là khi dao chỉ thẳng xuống để phay.
2. **Điểm kỳ dị**: ở đâu, và vì sao robot "chạy giật" khi tới gần.
3. **Quy hoạch quỹ đạo**: cách tạo chuyển động mượt và đúng đường cắt, rồi gửi xuống PLC/QD75.
4. **Hạn chế do sức nặng đầu tool (spindle)**: mô-men trọng lực, cổ tay J4, quán tính, rung, mất điện.

Mọi số liệu và hình do [tools/phan_tich_quy_hoach.py](../tools/phan_tich_quy_hoach.py) tính từ CAD và `config.ini`.
Kết quả gốc nằm ở [quy_hoach/ket_qua.json](quy_hoach/ket_qua.json). Sửa CAD hoặc giới hạn thì chạy lại script
(khoảng 2 phút).

---

## 0. Tóm tắt

| Vấn đề | Con số chính | Hệ quả |
|---|---|---|
| Vùng phay (dao chỉ xuống, sát mặt bàn) | Vành khuyên cách trục đế **350 → 505 mm**, q1 trong ±170° | Phôi phải đặt trong vành này; vùng gần chân robot không phay được |
| Độ cao mũi dao khi dao chỉ xuống | z = 0 … 430 mm (càng cao vành càng hẹp) | Phôi cao thì vùng phay co lại |
| Kỳ dị khuỷu (tay duỗi thẳng) | Cách biên 1 mm, ở 20 mm/s: q3 cần 71 °/s | Giữ đường cắt cách biên ngoài ≥ 10–20 mm |
| Kỳ dị vai (ρ → 0) | Cách vòng r = 142 mm 1 mm: q1 cần 68 °/s | Không cho mũi dao vào gần trục đế |
| Nội suy góc khớp giữa các điểm IK | Đoạn 5 mm → sai lệch 0.08 mm; đoạn 2.5 mm → 0.02 mm | Sai lệch ∝ (độ dài đoạn)², chọn độ dài đoạn theo dung sai |
| Mô-men trọng lực lớn nhất (spindle BS52 1.5 kg) | J2 **23.7**, J3 **6.9**, J4 **2.6** N·m | Cần tỉ số truyền tối thiểu ≈ 22 / 6 / 10 chỉ để giữ tay đứng yên |
| Mỗi kg spindle thêm vào | J2 +5.4, J3 +2.1, J4 +0.95 N·m | Spindle càng nặng, càng phải dùng hộp số lớn |
| Cổ tay J4 (motor 100 W, 0.32 N·m) | Nghiêng dao 30° khỏi thẳng đứng: 1.3 N·m (≈ 4 lần mô-men định mức motor) | **Chỉ nên phay với dao gần thẳng đứng** |
| Lực cắt ngang 20 N ở mũi dao | Thêm 5 N·m tại J4 (cánh tay đòn $d_t$ = 250 mm) | Lực cắt gây tải cho J4 còn lớn hơn trọng lực |
| Quán tính quanh J1 | 0.17 (home) → 1.09 kg·m² (vươn xa) | Gấp 6 lần: phải giảm gia tốc J1 khi tay vươn xa |
| Tắt servo / mất điện | J2 chịu tới 24 N·m trọng lực | Tay rơi nếu không có phanh hoặc hộp số tự hãm |

---

## 1. Dữ liệu và giả thiết

**Khối lượng.** Khối lượng được ước lượng bằng thể tích mesh CAD nhân khối lượng riêng của nhôm (2700 kg/m³). Mesh
**chưa có** motor, đai, bulông thật nên số thực tế sẽ lớn hơn.

| Part | Gắn vào | Khối lượng ước lượng |
|---|---|---|
| LINK1 (giá vai) | khâu 1 | 2.18 kg |
| LINK2 (tay trên) | khâu 2 | 2.28 kg |
| LINK3 (cẳng tay) | khâu 3 | 0.96 kg |
| LINK4 (cổ tay) | khâu 4 | 0.16 kg |
| partlink4 (giá kẹp spindle) | khâu 4 | 1.23 kg |
| **Spindle BS52 400 W – 48 VDC – 12000 rpm** | khâu 4 | **≈ 1.5 kg** (thông số nhà bán của spindle 52 mm / 400 W / 48 V cùng loại; nên cân lại) |
| Spindle trong CAD (HTNC 65 mm, chưa thay) | khâu 4 | ≈ 4.6 kg (ước lượng ở `Matlab_Simulation`) |

Tâm khối spindle lấy theo CAD: nằm trên trục spindle, cách trục J4 khoảng **96.5 mm**. Khi có part BS52 thật trong
CAD thì chạy lại script để cập nhật.

**Động cơ.** Mô-men lấy theo catalog Mitsubishi. Model motor J4 được suy ra từ driver 100 W (MR-J3-10B trên sơ đồ hệ
thống); cần đối chiếu với nhãn motor thật.

| Khớp | Driver | Motor (giả định) | Định mức / cực đại |
|---|---|---|---|
| J1 | MR-JE-40A | HG-KR43 (có trong CAD) | 1.3 / 4.5 N·m |
| J2, J3 | MR-JE-40A | HG-KN43 | 1.3 / 3.8 N·m |
| J4 | MR-J3-10B | HF-KP13 (100 W) | 0.32 / 0.95 N·m |

**Tỉ số truyền** (đai / hộp số) từng khớp **chưa có trong tài liệu**. Vì vậy mục 5 tính ngược: tỉ số truyền tối thiểu cần
có. Hiệu suất truyền động giả định η = 0.85.

---

## 2. Workspace

### 2.1. Cách tính

Ba khớp J2, J3, J4 song song, nên chỉ cần xét **mặt cắt trong mặt phẳng tay** (toạ độ $\rho$, $z$), rồi quay mặt cắt
đó quanh trục đế bằng J1 (xem lý thuyết mục 2). Một điểm được tính là tới được khi có nghiệm IK thoả **tất cả**
các điều kiện sau:

- giới hạn mềm chống va chạm `[soft_limits]`, gồm cả ràng buộc $q_3 + q_4 \ge 0°$
  (xem [GIOI_HAN_GOC_KHOP.md](GIOI_HAN_GOC_KHOP.md));
- không part nào của robot xuống dưới mặt bàn (z ≥ 0).

### 2.2. Mặt cắt workspace

![Workspace](quy_hoach/hinh_1_workspace.png)

- **Vùng xanh nhạt**: mũi dao tới được nếu cho phép dao nghiêng tuỳ ý. Vùng này rất rộng, nhưng phần lớn chỉ tới được
  khi dao nghiêng ngang hoặc chĩa lên, không dùng để phay được.
- **Vùng xanh lá**: mũi dao tới được **khi dao chỉ thẳng xuống** (pitch = −90°), là tư thế phay chính. Vùng này nhỏ hơn
  nhiều, gồm hai dải hình lưỡi liềm:
  - **phía trước** ($\rho > 0$): dải chính để làm việc;
  - **phía sau** ($\rho < 0$): tay vươn ngược qua đầu. Dải này hẹp, và chuyển sang đó phải quay J1 gần nửa vòng và
    đổi nhánh vai. Không nên dùng cho phay.

Khoảng $\rho$ tới được khi dao chỉ xuống (phía trước), theo độ cao mũi dao:

| z mũi dao (mm) | 0–50 | 100 | 150 | 200 | 250 | 300 | 350 | 400 | 430 |
|---|---|---|---|---|---|---|---|---|---|
| $\rho$ min → max (mm) | 320 → 485 | 315 → 480 | 295 → 470 | 265 → 455 | 220 → 430 | 145 → 400 | 160 → 355 | 155 → 280 | 140 → 175 |

Khoảng cách thật từ trục đế tới mũi dao là $r = \sqrt{\rho^2 + d_2^2}$. Ví dụ $\rho$ = 320 mm tương ứng r = 350 mm.

### 2.3. Vùng phay nhìn từ trên

![Vùng phay](quy_hoach/hinh_2_vung_phay_tu_tren.png)

Với dao chỉ xuống, vùng phay là một **vành khuyên** quanh trục đế:

| Độ cao mũi dao | Bán kính trong | Bán kính ngoài | Bề rộng vành |
|---|---|---|---|
| z = 20 mm (sát mặt bàn) | 350 mm | 505 mm | 155 mm |
| z = 100 mm | 346 mm | 500 mm | 154 mm |
| z = 200 mm | 301 mm | 477 mm | 176 mm |

Vành bị hở một khoảng 20° phía sau robot, vì q1 bị giới hạn ở ±170° do cáp.

### 2.4. Vì sao vùng phay có "lỗ" lớn ở giữa

1. **Tay trên dài hơn cẳng tay nhiều** ($a_2 = 330$ mm, $a_3 = 120$ mm). Tâm cổ tay không thể vào gần vai hơn
   $a_2 - a_3 = 210$ mm. Quanh vai luôn có một vùng tròn bán kính 210 mm mà tâm cổ tay không tới được.
2. **Giới hạn khuỷu $q_3 \ge -35°$** (chống cụm cổ tay đâm vào LINK2). Muốn mũi dao vừa thấp vừa gần chân robot thì
   khuỷu phải gập sâu hơn mức này. Ví dụ ở z = 20 mm, $\rho$ = 300 mm cần $q_3 = -44.6°$, nên bị loại.
3. **Độ lệch $d_2$ = 142 mm**: mặt phẳng tay không đi qua trục đế, nên mũi dao không bao giờ vào trong vòng tròn
   bán kính 142 mm quanh trục đế.

### 2.5. Gợi ý bố trí phôi

- Đặt phôi trong **vành 360 – 480 mm tính từ trục J1**, phía trước robot. Chừa lề khoảng 10–20 mm so với biên để
  tránh kỳ dị (mục 3).
- Phôi càng cao thì vành càng co lại. Với phôi dày h, dùng hàng tương ứng với z ≈ h trong bảng ở mục 2.2.
- Phôi lớn hơn bề rộng vành khoảng 155 mm thì phải gá lại nhiều lần, hoặc quay phôi.

---

## 3. Điểm kỳ dị

### 3.1. Định nghĩa

Jacobian $J$ (4×4) liên hệ vận tốc khớp với vận tốc mũi dao và tốc độ nghiêng dao: $\dot x = J\,\dot q$. Muốn mũi dao
chạy theo vận tốc $\dot x$ cho trước thì $\dot q = J^{-1}\dot x$. Với robot này (xem lý thuyết mục 7.1):

$$
|\det J| = |\rho|\; a_2\, a_3\, |\sin q_3|
$$

Khi $\det J \to 0$ thì $J^{-1}$ "nổ": chỉ cần mũi dao chạy chậm, khớp đã phải quay rất nhanh. Đó là **điểm kỳ dị**.
Robot này có hai loại:

| Loại | Điều kiện | Ở đâu trong workspace | Khớp bị "nổ" tốc độ |
|---|---|---|---|
| **Kỳ dị khuỷu** | $\sin q_3 = 0$: tay trên và cẳng tay thẳng hàng | **Biên ngoài** của workspace (tay duỗi hết) | J2, J3, J4 |
| **Kỳ dị vai** | $\rho = 0$: mũi dao cách trục đế đúng $\lvert d_2\rvert$ = 142 mm | Mặt trụ bán kính 142 mm quanh trục đế | J1 (và J2, J4) |

Trường hợp tay gập hết ($q_3 = \pm180°$) cũng là kỳ dị khuỷu, nhưng nằm ngoài giới hạn mềm nên không gặp.

### 3.2. Bản đồ "khoảng cách tới kỳ dị"

![Kỳ dị](quy_hoach/hinh_3_ky_di.png)

Màu là $|\det J|$ đã chuẩn hoá. Vàng là xa kỳ dị: chuyển động nhẹ nhàng, tốc độ khớp nhỏ. Xanh đậm là gần kỳ dị.

- Vùng **tốt nhất** để phay: $\rho$ ≈ 380–450 mm, z thấp (khối vàng).
- **Mép ngoài** sẫm dần, vì tay gần duỗi thẳng.
- **Mép trong** ($\rho$ nhỏ) và phần cao của dải phía trước cũng sẫm, vì gần kỳ dị vai.

### 3.3. Tốc độ khớp khi chạy vào kỳ dị

Hai thí nghiệm số, mũi dao chạy đều **20 mm/s** (tốc độ phay thông thường), dao chỉ xuống:

![Tốc độ gần kỳ dị](quy_hoach/hinh_4_toc_do_gan_ky_di.png)

| Thí nghiệm | Cách điểm kỳ dị 10 mm | Cách 1 mm |
|---|---|---|
| (a) Vươn thẳng ra ngoài ở z = 180 mm (biên ngoài ρ = 465 mm) | q2 7.6, q3 26, q4 19 °/s | q2 20, **q3 71**, q4 51 °/s |
| (b) Tiến thẳng về trục đế ở z = 330 mm | **q1 20**, q2 11, q4 9.5 °/s | **q1 68**, q2 33, q4 39 °/s |

Tại đúng điểm kỳ dị thì tốc độ lý thuyết bằng vô cùng. Nếu servo không theo kịp, mũi dao lệch khỏi đường cắt, có
thể báo lỗi quá tốc hoặc quá sai lệch vị trí.

### 3.4. Cách xử lý

1. **Tránh**: giữ đường cắt cách biên ngoài ít nhất 10–20 mm, và cách trục đế xa hơn hẳn 142 mm. Vùng phay ở mục 2.5 đã
   thoả cả hai điều kiện.
2. **Kiểm tra trước khi chạy**: với mỗi điểm quỹ đạo, tính $\dot q = J^{-1}\dot x$ (hoặc sai phân góc khớp giữa các điểm
   IK). Nếu vượt giới hạn tốc độ khớp thì **giảm tốc độ cắt** ở đoạn đó.
3. **Gần kỳ dị nhưng bắt buộc phải đi qua**: dùng nghịch đảo tắt dần (DLS)
   $\dot q = J^{\mathsf T}(JJ^{\mathsf T} + \lambda^2 I)^{-1}\dot x$. Tốc độ khớp được giới hạn, đổi lại mũi dao lệch
   một chút khỏi đường cắt. Cách này không phù hợp khi phay chính xác.
4. **Không bao giờ đổi nhánh nghiệm** (vai trước ↔ vai sau, khuỷu − ↔ khuỷu +) giữa đường cắt. Muốn đổi nhánh thì
   nhấc dao lên, chạy chuyển động khớp riêng, rồi hạ dao xuống.

---

## 4. Quy hoạch quỹ đạo

### 4.1. Hai loại chuyển động

| Loại | Dùng khi | Cách tạo | Đường đi của mũi dao |
|---|---|---|---|
| **Không gian khớp** (point-to-point) | Di chuyển nhanh không cắt (kiểu G0), về home, đổi nhánh | Nội suy trực tiếp góc khớp từ $q_A$ tới $q_B$ | **Cong**, không đoán trước. Phải nhấc dao lên khỏi phôi |
| **Không gian Descartes** | Cắt (kiểu G1 đường thẳng, G2/G3 đường tròn) | Chia đường cắt thành nhiều điểm, IK từng điểm | Đúng đường cắt (sai lệch ở mục 4.4) |

### 4.2. Hồ sơ vận tốc theo thời gian

Mọi chuyển động đều cần một **hàm thời gian** $s(t)$ chạy từ 0 đến 1, để bắt đầu và kết thúc êm. Có thể áp hàm này
lên góc khớp ($q = q_A + s\,(q_B - q_A)$) hoặc lên độ dài đường cắt.

| Hồ sơ | Công thức | Ưu / nhược |
|---|---|---|
| **Hình thang** (LSPB) | tăng tốc đều $a$ → chạy đều $v$ → giảm tốc đều. Thời gian $T = L/v + v/a$ (khi $L \ge v^2/a$) | Đơn giản, QD75 có sẵn. Gia tốc nhảy bậc nên gây giật |
| **Chữ S** | Giống hình thang nhưng gia tốc tăng/giảm dần (giới hạn jerk) | Êm, ít rung. QD75 có chế độ S-curve |
| **Đa thức bậc 5** | $s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5$, $\tau = t/T$ | Vận tốc và gia tốc ở hai đầu bằng 0. Dùng trong [make_trajectory.m](../../Matlab_Simulation/make_trajectory.m). $v_{\max} = 1.875\,L/T$, $a_{\max} \approx 5.77\,L/T^2$ |

**Đồng bộ nhiều khớp** (chuyển động khớp): mỗi khớp $i$ phải quay $\Delta q_i$, với giới hạn $v_i$, $a_i$. Tính thời gian
cần thiết $T_i$ cho từng khớp, lấy $T = \max_i T_i$, rồi cho **mọi khớp dùng chung $T$**. Như vậy các khớp bắt đầu và
kết thúc cùng lúc, và đường đi gọn hơn.

> Vì sức nặng spindle (mục 5), giới hạn gia tốc của J1 nên **phụ thuộc tư thế**: khi tay vươn xa thì dùng gia tốc nhỏ hơn.

> **Đã triển khai:** đa thức bậc 7 (mặc định), bậc 5, S-curve 7 đoạn, giới hạn v/a/jerk từng khớp (J4 chặt nhất), đồng bộ 4 khớp,
> nạp xuống QD75 để chạy nội suy 4 trục. Xem [QUY_HOACH_QUY_DAO_PC_PLC.md](QUY_HOACH_QUY_DAO_PC_PLC.md) và [QUY_DAO_S_CURVE_PLC.md](QUY_DAO_S_CURVE_PLC.md).

### 4.3. Quỹ đạo cắt (Descartes)

1. Mô tả đường cắt theo độ dài $\ell$: đường thẳng $p(\ell) = p_A + \ell\, \hat u$, đường tròn $p(\ell) = c + R(\cos\ell/R, \sin\ell/R, 0)$.
2. Áp hồ sơ vận tốc (mục 4.2) lên $\ell$, với tốc độ cắt (feed) $F$ mm/s: $\ell(t) = L\,s(t)$.
3. Lấy mẫu $p(t_k)$ và pitch $(t_k)$. Giải IK từng điểm, **chọn nghiệm gần điểm trước** (cùng nhánh).
4. Kiểm tra: mọi điểm có nghiệm hợp lệ, tốc độ khớp $\Delta q / \Delta t$ không vượt giới hạn. Nếu vượt, giảm $F$ ở đoạn
   đó (mục 3.4).
5. Chuyển góc DH sang góc thực rồi sang xung encoder, sau đó gửi xuống PLC (mục 4.4).

### 4.4. Rời rạc hoá cho PLC/QD75: cần bao nhiêu điểm?

QD75 nội suy **trong không gian khớp**: giữa hai điểm, nó cho các trục chạy tuyến tính theo góc (nội suy tuyến tính
nhiều trục). Góc khớp nội suy tuyến tính **không** cho đường thẳng ở mũi dao, nên giữa hai điểm IK mũi dao bị
cong nhẹ. Đoạn càng ngắn thì sai lệch càng nhỏ.

Đo trên đường tròn R = 50 mm, tâm (180, 200, 325) mm, dao chỉ xuống:

| Số điểm / vòng | Độ dài mỗi đoạn | Sai lệch lớn nhất của mũi dao |
|---|---|---|
| 8 | 39.3 mm | 5.16 mm |
| 16 | 19.6 mm | 1.32 mm |
| 32 | 9.8 mm | 0.33 mm |
| 64 | 4.9 mm | 0.083 mm |
| 128 | 2.5 mm | 0.021 mm |
| 256 | 1.2 mm | 0.005 mm |

Sai lệch **tỉ lệ với bình phương độ dài đoạn**: đoạn ngắn đi một nửa thì sai lệch giảm còn 1/4. Với dung sai 0.05 mm,
đoạn khoảng 4 mm là đủ. Gần biên workspace hoặc gần kỳ dị, sai lệch lớn hơn nên phải chia nhỏ hơn.

> Số điểm định vị tối đa, chế độ chạy liên tục giữa các điểm (continuous path) và nội suy 4 trục cần đối chiếu với
> manual QD75. Nếu số điểm vượt bộ nhớ, PC phải gửi điểm theo từng lô qua `PC_Code/plc_link`.

### 4.5. Quy trình đề xuất

1. Kiểm tra mọi điểm của đường cắt nằm trong vùng phay (mục 2.5), có lề với biên.
2. Di chuyển không cắt: chuyển động khớp, hồ sơ chữ S, dao nhấc cao an toàn.
3. Cắt: chuyển động Descartes, đoạn ≤ 4 mm, cùng một nhánh nghiệm, kiểm tra tốc độ khớp.
4. Chạy thử trong mô phỏng (Python hoặc `Matlab_Simulation/run_simulation.m`) trước khi chạy máy thật.

---

## 5. Hạn chế do sức nặng của đầu tool (spindle)

Spindle và giá kẹp nặng khoảng 2.7 kg (1.5 + 1.23 kg) và treo ở **đầu cánh tay dài**: cách vai tới 450 mm theo
phương ngang, cách cổ tay khoảng 100 mm. Trọng lượng này tạo ra mô-men tại mọi khớp ngang, ở mọi tư thế, **kể cả khi
robot đứng yên**.

### 5.1. Mô-men trọng lực: robot phải "gồng" liên tục

Mô-men trọng lực tại khớp $k$ là $\tau_k = \partial V/\partial q_k$, với $V = \sum m_i g z_i$ là thế năng của mọi khâu.
Nói gọn: **trọng lượng × cánh tay đòn nằm ngang** tính tới trục khớp. Lớn nhất trên mọi tư thế hợp lệ:

| Khớp | Chỉ các khâu + giá kẹp | Mỗi kg spindle thêm | **Tổng, spindle BS52 1.5 kg** | Tổng, spindle CAD 4.6 kg |
|---|---|---|---|---|
| J1 | 0 (trục đứng) | 0 | **0** | 0 |
| J2 (vai) | 15.7 N·m | +5.36 N·m | **23.7 N·m** | 40.4 N·m |
| J3 (khuỷu) | 3.7 N·m | +2.12 N·m | **6.9 N·m** | 13.5 N·m |
| J4 (cổ tay) | 1.2 N·m | +0.95 N·m | **2.6 N·m** | 5.5 N·m |

![Mô-men trọng lực](quy_hoach/hinh_5_momen_trong_luc.png)

- **J2** chịu nặng nhất khi tay **vươn xa và thấp**: ρ lớn, mép ngoài của vùng phay, đúng nơi dùng nhiều nhất.
- **J3** chịu nặng khi cẳng tay nằm ngang. Phần lớn vùng phay đã ở mức 3–4 N·m.

**Tỉ số truyền tối thiểu** để motor giữ được tay bằng mô-men định mức:
$n_{\min} = \tau_{\text{trọng lực}} / (\eta\,\tau_{\text{định mức}})$, với η = 0.85.

| Khớp | Motor (định mức) | $n_{\min}$, spindle BS52 | $n_{\min}$, spindle CAD 4.6 kg |
|---|---|---|---|
| J2 | 1.3 N·m | **22** | 37 |
| J3 | 1.3 N·m | **6** | 12 |
| J4 | 0.32 N·m | **10** | 20 |

Đây mới là tỉ số để **đứng yên**. Còn phải cộng thêm mô-men tăng tốc, lực cắt (mục 5.3) và khối lượng motor, đai
(chưa có trong CAD), nên tỉ số thực tế nên **gấp 1.5–2 lần** bảng trên. Nếu tỉ số đai/hộp số hiện tại nhỏ hơn thì:

- motor chạy gần hoặc quá định mức liên tục, nóng lên, driver báo lỗi quá tải (overload);
- robot vẫn chạy được, nhưng chỉ nên **chạy chậm, gia tốc nhỏ, và tránh vươn xa**.

### 5.2. Cổ tay J4: điểm yếu nhất

J4 dùng motor nhỏ nhất (100 W, 0.32 N·m) nhưng gánh trực tiếp cả spindle lẫn giá kẹp. Mô-men trọng lực tại J4 phụ
thuộc gần như hoàn toàn vào **góc nghiêng dao**:

![Mô-men J4](quy_hoach/hinh_6_momen_J4_theo_pitch.png)

$$
\tau_4 \approx \tau_{4,\max}\,|\cos\varphi| = \tau_{4,\max}\,|\sin\theta|,\qquad \theta = \text{góc lệch của dao so với phương thẳng đứng}
$$

| Góc lệch dao khỏi thẳng đứng | 0° (dao chỉ xuống) | 30° | 60° | 90° (dao nằm ngang) |
|---|---|---|---|---|
| τ4, spindle BS52 | **≈ 0** | 1.3 N·m | 2.2 N·m | 2.6 N·m |
| τ4, spindle 4.6 kg | ≈ 0 | 2.8 N·m | 4.8 N·m | 5.5 N·m |
| So với mô-men định mức motor J4 (0.32 N·m) | — | ×4 | ×7 | ×8 |

**Hạn chế:**

- Robot **chỉ nên phay với dao gần thẳng đứng**. Khi đó trọng lượng spindle đi qua trục J4 và gần như không tạo
  mô-men.
- Góc lệch cho phép phụ thuộc tỉ số truyền J4. Nếu muốn dùng tối đa 50 % năng lực motor để chống trọng lực thì
  $\sin\theta_{\max} = 0.5\,n\,\eta\,\tau_{\text{định mức}} / \tau_{4,\max}$. Ví dụ với n = 10 và spindle BS52:
  $\sin\theta_{\max} = 0.5 \times 10 \times 0.85 \times 0.32 / 2.6 = 0.52$, tức **θ ≤ 31°**.
- Khi đổi tư thế nhanh với dao nghiêng, J4 dễ báo quá tải trước các khớp khác.

### 5.3. Lực cắt cộng thêm, qua cánh tay đòn dài của spindle

Khi phay, dao chịu lực ngang $F$. Lực này truyền về các khớp qua $\tau = J^{\mathsf T}F$. Với dao thẳng đứng, cánh tay
đòn của lực ngang tới J4 chính là $d_t$ = 250 mm:

| Lực cắt ngang $F$ | Mô-men thêm tại J4 ($F \cdot d_t$) | Tại J2, khi mũi dao ở z = 20 mm ($F \cdot (d_1 - z)$) |
|---|---|---|
| 10 N (phay nhẹ gỗ / nhựa) | 2.5 N·m | 2.6 N·m |
| 20 N | **5.0 N·m** | 5.3 N·m |
| 50 N | 12.5 N·m | 13.2 N·m |

Spindle càng dài (mũi dao càng xa trục J4) thì lực cắt càng gây tải lớn cho J4. Ở J4, lực cắt chỉ 20 N đã tạo
mô-men **gấp đôi trọng lực lớn nhất**. Vì vậy:

- chỉ phay **nhẹ** (lượng ăn dao nhỏ, dao đường kính nhỏ, vật liệu mềm);
- giữ $d_t$ ngắn nhất có thể: kẹp spindle sát cổ tay, dùng dao ngắn. Spindle BS52 ngắn hơn part CAD hiện tại, nên
  thay part và đo lại $d_t$ sẽ thấy lợi ích.

### 5.4. Quán tính lớn: phải giảm gia tốc khi vươn xa

Quán tính của toàn bộ phần quay quanh trục J1 (với spindle BS52):

| Tư thế | Quán tính quanh J1 | Mô-men để tăng tốc J1 3 rad/s² (≈ 170 °/s²) |
|---|---|---|
| Home | 0.17 kg·m² | 0.5 N·m |
| Vươn xa nhất trong vùng phay (r ≈ 505 mm) | **1.09 kg·m²** | 3.3 N·m |
| (spindle 4.6 kg, vươn xa) | 1.88 kg·m² | 5.6 N·m |

Quán tính thay đổi **gấp khoảng 6 lần** theo tư thế, và spindle nặng ở đầu tay chiếm phần lớn khi vươn xa. Hệ quả:

- Bộ điều khiển servo J1 (gain, auto-tuning) chỉnh ở tư thế gọn sẽ **vọt lố và dao động** khi tay vươn xa. Chỉnh ở tư thế
  vươn xa thì ở tư thế gọn lại phản ứng chậm. Nên chỉnh ở tư thế xấu nhất, hoặc đổi bộ gain theo tư thế.
- Giới hạn gia tốc J1 (và J2) khi tay vươn xa phải nhỏ hơn khi tay gọn (mục 4.2).
- Khi dừng gấp (nút dừng khẩn), động năng của spindle ở đầu tay làm robot trôi thêm một đoạn trước khi đứng hẳn.
  Phải tính đoạn trôi này khi đặt công tắc hành trình và cữ chặn (xem [GIOI_HAN_GOC_KHOP.md](GIOI_HAN_GOC_KHOP.md) mục 8).

### 5.5. Độ võng và rung

- **Võng tĩnh**: tải treo đầu tay làm các tấm nhôm uốn, đai bị giãn, và có khe hở trong hộp số. Mũi dao vì vậy **thấp
  hơn** vị trí FK tính được. Độ võng tăng theo trọng lượng spindle và độ vươn xa, và **thay đổi theo tư thế**, nên một
  bù trừ cố định không xử lý được. Nên đo thực nghiệm (đồng hồ so ở vài điểm trong vùng phay) rồi bù theo bảng.
- **Rung**: spindle 12000 rpm tạo kích thích ở **200 Hz** (do mất cân bằng dao/collet) và các bội số. Cánh tay dài,
  mảnh, truyền động bằng đai có tần số riêng thấp. Nếu trùng hoặc gần tần số kích thích thì bề mặt phay bị gợn sóng.
  Đổi tốc độ spindle để tránh cộng hưởng, cân bằng dao, và siết chặt giá kẹp.
- Sai số do võng và rung lớn nhất ở **mép ngoài** vùng phay, cũng là nơi mô-men trọng lực lớn nhất (mục 5.1).

### 5.6. Tắt servo, mất điện, khởi động

- Khi servo tắt (lỗi, dừng khẩn, mất điện), trọng lực vẫn tạo tới **24 N·m ở J2**, 7 N·m ở J3 và 2.6 N·m ở J4.
  **Tay sẽ rơi** và spindle có thể đâm xuống bàn hoặc phôi, trừ khi:
  - motor có **phanh** (bản có chữ B, ví dụ HG-KN43**B**, HF-KP13**B**), driver điều khiển phanh qua tín hiệu MBR; hoặc
  - hộp số **tự hãm** (trục vít bánh vít tỉ số lớn).
- Khi bật servo lần đầu, cần thứ tự an toàn: servo ON, chờ servo giữ được vị trí, rồi mới nhả phanh.
- Khi homing, J2/J3 phải đi chậm vì luôn mang tải trọng lực.

### 5.7. Tóm tắt hệ quả và đề xuất cải thiện

**Hệ quả khi vận hành:**

1. Phay với **dao gần thẳng đứng** (lệch ≤ ~30°, tuỳ tỉ số truyền J4).
2. Phay **nhẹ**: lực cắt ngang khoảng ≤ 10–20 N.
3. Đặt phôi ở vành **360–480 mm** trước robot. Mép ngoài vừa gần kỳ dị vừa chịu tải nặng nhất.
4. **Gia tốc theo tư thế**: giảm khi tay vươn xa.
5. Không tắt servo khi tay đang vươn ra, nếu motor không có phanh.

**Đề xuất cải thiện cơ khí:**

| Đề xuất | Tác dụng |
|---|---|
| Cân spindle BS52 thật, thay part trong CAD, chạy lại `main.py` và script này | Số liệu đúng; $d_t$ và tâm khối spindle đúng |
| **Lò xo / đối trọng cân bằng tại J2** | Triệt phần lớn 24 N·m trọng lực của J2, motor chỉ còn lo tăng tốc |
| Kẹp spindle sát trục J4, dùng dao ngắn | Giảm $d_t$, giảm cả mô-men trọng lực khi nghiêng lẫn mô-men do lực cắt tại J4 |
| Tăng tỉ số truyền J4 hoặc dùng motor J4 lớn hơn (200 W) | J4 hết là điểm yếu nhất |
| Đặt motor J3, J4 gần vai (truyền đai lên khuỷu/cổ tay) | Khối lượng motor không còn treo ở đầu tay |
| Dùng motor có phanh cho J2, J3 | An toàn khi mất điện |

---

## 6. Tái tạo kết quả

```bat
cd PC_Code
.venv\Scripts\python.exe tools\phan_tich_quy_hoach.py
```

Script tạo `docs/quy_hoach/hinh_1 … hinh_6.png` và `ket_qua.json`. Khối lượng spindle, motor và hiệu suất là hằng số
ở đầu script (`M_SPINDLE`, `MOTOR`, `ETA`): sửa ở đó khi có số đo thật.

**Nguồn tham khảo**

- Khối lượng spindle 400 W / 52 mm / 48 V / 12000 rpm (~1.5 kg):
  [3dprintingstore.co.za](https://3dprintingstore.co.za/products/spindle-400w-48v-12000rpm),
  [JSS Motor (Alibaba)](https://jssmotor.en.alibaba.com/product/1600550843243-800133204/400W_500W_brushless_spindle_motor_brushless_motor_air_cold_ER11_12000rpm_48V.html)
- Mô-men motor HG-KN43: [Mitsubishi HG-KN specifications](https://us.mitsubishielectric.com/fa/en/products/drive-products/ac-servos-melservo/mrje/motor/specifications/)
- Mô-men motor HF-KP (100 W: 0.32 / 0.95 N·m): [Mitsubishi selection guide](https://mx.mitsubishielectric.com/fa/es/~/media/367fcfd0af2d4f3389b2373fe1a0152b.pdf)
