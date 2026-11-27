PLC chịu trách nhiệm an toàn, homing, thực thi chuyển động đã nạp, bật/tắt spindle. PC mất kết nối thì máy phải tự dừng an toàn.
PC chịu trách nhiệm tính toán: IK, quỹ đạo, thị giác, kế hoạch khoan. Mọi quỹ đạo được mô phỏng và kiểm tra giới hạn trên PC trước khi gửi.

---

# An toàn vận hành robot khoan 4 DOF: giới hạn vị trí, tốc độ, gia tốc và các tình huống xấu

> **Lưu ý:** các số **xung** ở các mục 1–7 được tính với tỉ số truyền **tạm** (100, 100, 100, 10) nên đã **hết hiệu
> lực**. Tỉ số thật là **120, 100, 100, 20** (xem [Hardware_Design.md](Hardware/Hardware_Design.md)). **Khi cài đặt, dùng
> các bảng ở [mục 8](#8-hướng-dẫn-cài-giới-hạn-cho-giai-đoạn-chạy-thử-tỉ-số-thật-120--100--100--20)**; các số góc và
> thời gian ở mục 1–7 vẫn dùng được. Số hiệu tham số của driver và QD75 cần **đối chiếu lại với manual** trước khi cài.

## 0. Nguyên tắc chung

1. **Không tin một lớp duy nhất.** Mỗi mối nguy phải bị chặn bởi **ít nhất 2 lớp độc lập**. Nếu phần mềm PC có lỗi,
   PLC hoặc QD75 vẫn phải chặn được. Nếu PLC có lỗi, driver và phần cứng vẫn phải chặn được.
2. **Lớp ở dưới không phụ thuộc lớp ở trên.** E-stop cắt trực tiếp driver, không đi qua PLC. QD75 tự giới hạn tốc độ
   và hành trình, không phụ thuộc vào việc PC tính đúng hay sai.
3. **Mặc định là dừng.** Mất tín hiệu, mất kết nối, dữ liệu sai, trạng thái không xác định: dừng, tắt spindle, không
   tự khởi động lại.
4. **Kiểm tra cả đường đi, không chỉ điểm đầu và điểm cuối.** Một quỹ đạo có hai đầu hợp lệ vẫn có thể đi qua vùng
   va chạm, vượt giới hạn, hoặc nhảy bậc ở giữa.
5. **Chạy thử luôn bắt đầu chậm:** override 10 %, giới hạn mô-men thấp, không lắp mũi khoan, có người đứng cạnh nút
   E-stop.

## 1. Các lớp bảo vệ

```
 Lớp 5  PC (Python)      : kiểm tra quỹ đạo trước khi gửi: giới hạn, liên tục, va chạm, tốc độ theo vùng
 Lớp 4  PLC (ladder)     : kiểm tra lại bảng đoạn độc lập, máy trạng thái, khoá liên động, watchdog PC
 Lớp 3  QD75D4           : giới hạn tốc độ Pr.8, hành trình mềm Pr.12/13, tăng/giảm tốc, FLS/RLS
 Lớp 2  Driver servo     : giới hạn mô-men, báo lỗi lệch vị trí (AL.52), quá tốc, quá tải, PB03 làm mượt
 Lớp 1  Phần cứng        : E-stop cứng, công tắc hành trình, chặn cơ khí, rào chắn / cửa, phanh
```

| Lớp | Đã có | Còn thiếu |
|---|---|---|
| 5 – PC | `tj.check()` (v, a, j ≤ giới hạn); `check_segments()` (≤ 590 đoạn, Pr.8 từng trục, chuyển tốc); IK chỉ nhận nghiệm trong giới hạn mềm + `q3 + q4`; kiểm tra vị trí đầu (±50 xung) | Kiểm tra **liên tục** giữa các mẫu; kiểm tra giới hạn mềm và `z_min` **dọc đường** PTP; giới hạn **tốc độ mũi dao theo vùng**; vùng cấm động (đồ gá, giá tool); checksum |
| 4 – PLC | PLC V2: kiểm tra an toàn phần cứng, lỗi chốt, heartbeat (D330), BUSY, 1 ≤ N ≤ 590, trục chuẩn, vị trí đầu, xác nhận gốc; lệnh STOP / RESET; từ chối kèm lý do (D324) | **Kiểm tra lại từng đoạn** trước khi chép; checksum; khoá liên động spindle; giám sát sai lệch bám |
| 3 – QD75 | – (chưa cài) | Pr.8, Pr.12/13, S-curve Pr.34, FLS/RLS, thời gian dừng nhanh |
| 2 – Driver | – (chưa cài) | Giới hạn mô-men, mức báo AL.52, PB03, auto-tuning |
| 1 – Phần cứng | – | E-stop cứng, công tắc hành trình J2/J3, rào chắn, đánh giá phanh J2/J3 |

---

## 2. Bảng mối nguy và biện pháp

Ký hiệu cột "Lớp chặn": số là lớp ở mục 1.

### 2.1. Chuyển động: rời rạc, nhảy bậc, tăng tốc quá mức

| # | Tình huống xấu | Nguyên nhân | Hậu quả | Lớp chặn |
|---|---|---|---|---|
| M1 | **Hai điểm nội suy liên tiếp cách nhau quá xa** (nhảy góc) | IK **đổi nhánh** (vai trước ↔ vai sau, khuỷu ±); góc **quấn ±180°**; nội suy sai; lỗi đơn vị (độ ↔ rad) | Trong 1 đoạn 50 ms, QD75 phải chạy tốc độ rất lớn. Nó tăng tốc tối đa để đuổi theo, gây giật mạnh: có thể **gãy cổ tay in 3D**, hỏng Harmonic, văng spindle | 5: kiểm tra liên tục (3.2) · 4: PLC kiểm tra Δxung từng đoạn · 3: Pr.8 chặn tốc độ · 2: giới hạn mô-men, AL.52 |
| M2 | **Tốc độ đổi đột ngột giữa 2 đoạn** | Profile hình thang hoặc bậc 3; ghép 2 quỹ đạo không về 0 ở chỗ nối; dt đoạn không đều | Gia tốc lớn bất thường, rung cộng hưởng | 5: kiểm tra ΔV giữa 2 đoạn ≤ a_max·Δt · 3: S-curve QD75 (Pr.34) · 2: PB03 |
| M3 | **Gần điểm kỳ dị** (tay duỗi thẳng q3 ≈ 0, hoặc mũi dao gần trục J1) | Đường thẳng Descartes đi qua vùng kỳ dị | Vận tốc khớp tăng vọt dù mũi dao chạy chậm | 5: `cartesian()` tự giãn thời gian; **từ chối** nếu hệ số giãn k > 3 hoặc khoảng cách tới kỳ dị dưới ngưỡng (3.3) |
| M4 | **Tỉ số truyền / điện tử gear / chiều quay sai** | Nhập sai `config.ini`, chưa xác nhận tỉ số thật | Robot chạy **sai góc gấp nhiều lần**, va chạm ngay từ lần chạy đầu | 5: thử ở override 10 % với góc nhỏ (5°), đo lại góc thật · 3: Pr.12/13 · 1: công tắc hành trình |
| M5 | **Tràn số / sai dấu 32 bit** | Xung > ±2³¹, ghép word sai thứ tự | Đích nhảy sang giá trị vô lý | 5: kiểm tra miền giá trị trước khi mã hoá · 4: PLC so với Pr.12/13 · 3: Pr.12/13 |
| M6 | **Quỹ đạo bắt đầu từ vị trí khác vị trí thật** | Robot bị đẩy, dừng giữa chừng, lập quỹ đạo từ vị trí cũ | Đoạn đầu nhảy từ vị trí thật tới điểm đầu của quỹ đạo | 5: đã có kiểm tra ±50 xung (đề xuất siết còn ±10 xung) · 4: PLC so sánh đoạn 1 với Md.20 |
| M7 | **Dữ liệu nạp không đầy đủ / lẫn với quỹ đạo cũ** | Lỗi mạng giữa chừng; ghi D300 trước khi ghi xong bảng | QD75 chạy một phần quỹ đạo cũ | 5 + 4: **checksum + số thứ tự quỹ đạo** (3.5); PLC xoá D210 sau mỗi lần chạy |
| M8 | **Sai lệch bám lớn** (robot không theo kịp lệnh) | Kẹt cơ khí, va chạm, gain thấp, quá tải | Robot đi lệch đường đã kiểm tra, có thể đâm vào phôi hoặc đồ gá | 4/5: so sánh D220.. với quỹ đạo · 2: **AL.52** (lỗi lệch vị trí quá mức) |
| M9 | **Rung cộng hưởng** | Tần số rung riêng trùng tần số đổi đoạn 20 Hz; jerk lớn | Lỗ khoan lệch, mỏi vật liệu, nứt chi tiết in 3D | 5: profile bậc 7 / S-curve, a/j nhỏ · 2: PB03 ≈ 50 ms, notch filter |
| M10 | **Override / thay tham số trong lúc đang chạy** | Thao tác HMI khi đang chạy | Tốc độ nhảy giữa chừng | 5: chỉ cho đổi giữa hai lần chạy · 4: khoá ghi khi D210 = 2 |

### 2.2. Vị trí và va chạm

| # | Tình huống xấu | Hậu quả | Lớp chặn |
|---|---|---|---|
| P1 | **Homing sai** (cảm biến PM-L25 báo nhầm, bị bẩn, lỏng giá) | **Mọi vị trí lệch**, robot coi vùng nguy hiểm là an toàn | Homing tốc độ thấp, có thời gian tối đa; sau homing **đi tới một điểm chuẩn và kiểm tra** (chốt định vị hoặc camera); so sánh vị trí pha Z giữa các lần homing |
| P2 | Mũi dao, cổ tay hoặc spindle **đâm xuống mặt bàn hoặc phôi** | Gãy mũi, hỏng spindle, hỏng bàn | 5: `FloorCheck` (mọi part ≥ z_min) **dọc toàn đường**; chiều sâu khoan tối đa · 3: Pr.12/13 · tấm lót hy sinh |
| P3 | Robot **tự va chạm** (spindle gập vào tay trên) | Gãy giá kẹp spindle | 5: ràng buộc q3 + q4 ≥ q34_min tại **mọi mẫu** · 3: Pr.12/13 cho từng khớp |
| P4 | Va chạm **đồ gá, kẹp phôi, giá tool, khu check tool** | Gãy mũi, xê dịch phôi | 5: **vùng cấm động** (hộp bao đồ gá do camera hoặc người vận hành khai báo, cộng 20 mm dự phòng) kiểm tra cho mũi dao, spindle và cổ tay |
| P5 | Đích nằm **ngoài vùng với tới** hoặc sát biên | IK vô nghiệm; hoặc có nghiệm nhưng tay duỗi gần hết, rất mềm | 5: chỉ nhận đích trong vành **360–490 mm** (dao chĩa xuống, dải an toàn bên trong 350–505 mm) |
| P6 | **Chiều dài tool sai** (vặn ren chưa hết, nhập nhầm) | Khoan sâu hơn dự kiến, đâm xuyên phôi xuống bàn | Đo chiều dài ở khu check tool, chỉ chấp nhận trong ±1 mm so với giá trị danh định; chiều sâu tối đa = độ dày phôi + 0.3·Ø + 1 mm |
| P7 | **Toạ độ từ camera sai** (YOLO nhận nhầm, hiệu chuẩn lệch) | Khoan sai chỗ, khoan vào đồ gá | Người vận hành xác nhận trên HMI; kiểm tra dấu phải nằm trong biên dạng phôi; kiểm định hiệu chuẩn camera định kỳ bằng điểm chuẩn |

### 2.3. Điện, mạng, nguồn

| # | Tình huống xấu | Hậu quả | Biện pháp |
|---|---|---|---|
| E1 | **Mất kết nối PC** khi đang chạy | QD75 vẫn chạy hết quỹ đạo đã nạp, nhưng không còn ai giám sát | **Watchdog:** PC tăng một bộ đếm mỗi 100 ms. Nếu bộ đếm đứng yên quá 500 ms, PLC dừng các trục (giảm tốc) và tắt spindle. Không tự chạy lại |
| E2 | **PLC lỗi / STOP** | Mất điều khiển QD75 | QD75 dừng khi PLC READY (Y0) mất; driver tắt servo khi mất tín hiệu servo-on |
| E3 | **Mất điện** | J2/J3 **không phanh thì tay rơi** dưới trọng lực; spindle quay theo quán tính | Kiểm tra motor J2/J3 có phanh không. Không có thì thêm phanh, lò xo hoặc đối trọng; dùng **phanh động (dynamic brake)** của driver; sau khi có điện lại **bắt buộc homing** |
| E4 | **Driver báo lỗi** (quá tải, quá tốc, lỗi encoder) | Một trục dừng trong khi các trục khác vẫn chạy, robot đi lệch đường | Tín hiệu ALM của mọi driver đưa vào PLC: **một trục lỗi thì dừng cả 4 trục** và tắt spindle |
| E5 | **Nhiễu tín hiệu xung** (dây dài, chung máng với dây động lực) | Mất xung hoặc thêm xung, vị trí trôi dần | Dây xung vi sai xoắn đôi có chống nhiễu, đi riêng máng; định kỳ kiểm tra vị trí bằng homing hoặc điểm chuẩn |
| E6 | **Encoder tương đối mất gốc** sau khi tắt máy | Vị trí sai | Mỗi lần bật máy phải homing; PLC **khoá mọi lệnh chạy** cho tới khi homing xong |

### 2.4. Spindle và quá trình khoan

| # | Tình huống xấu | Hậu quả | Biện pháp |
|---|---|---|---|
| S1 | **Ăn dao khi spindle chưa quay hoặc quay chưa đủ tốc** | Gãy mũi ngay lập tức | Khoá liên động: lệnh ăn dao chỉ được chạy khi có **tín hiệu spindle chạy / đủ tốc**. Nếu tín hiệu này mất trong lúc khoan: dừng trục và rút dao |
| S2 | **Spindle quay khi đang thay tool hoặc đang di chuyển ngoài vùng khoan** | Văng mũi khoan, quấn dây | Spindle chỉ được ON khi robot ở vùng phôi và quỹ đạo là đoạn khoan. Riêng thay tool chỉ cho chạy chậm, đúng chiều |
| S3 | **Đảo chiều spindle khi đang quay** | Hỏng driver BLDC, **tuột mũi khoan** | Trình tự bắt buộc: OFF → chờ dừng hẳn (≥ 2 s hoặc tín hiệu tốc độ = 0) → đổi chiều → ON |
| S4 | **Mũi khoan gãy** khi đang khoan | Các lỗ sau khoan "không", hoặc mảnh gãy văng ra | Kiểm tra mũi sau mỗi N lỗ; theo dõi mô-men (dòng) J2/J3 khi ăn dao, tăng đột ngột thì dừng |
| S5 | **Kẹt mũi / phôi xoay theo** | Phôi văng, robot bị kéo lệch | Phôi phải được kẹp; nếu mô-men khớp vượt ngưỡng khi ăn dao: dừng, tắt spindle, rút ra chậm |
| S6 | **Lực khoan quá lớn** (mũi to, vật liệu cứng, feed nhanh) | Tay robot võng, lỗ lệch; quá tải Harmonic, cổ tay in 3D | Chỉ cho phép các vật liệu đã thử; bảng feed/tốc độ theo vật liệu; Ø mũi ≤ 4 mm cho v1; **giới hạn mô-men driver** |
| S7 | **Ren mũi khoan tự nới** | Mũi tụt ra trong lỗ | Chiều ren chọn để mô-men cắt siết chặt thêm; kiểm tra độ đảo sau khi lắp |

### 2.5. Con người

| # | Tình huống xấu | Biện pháp |
|---|---|---|
| H1 | Người vào vùng làm việc khi robot đang chạy | Rào chắn có **công tắc cửa**: mở cửa thì dừng. Hoặc **màn chắn sáng**. Đèn tháp báo trạng thái |
| H2 | Dạy điểm / chạy tay (jog) khi người đứng gần | **Chế độ tay:** TCP ≤ 250 mm/s (giới hạn "tốc độ giảm" theo ISO 10218-1), mặc định 50 mm/s; nút giữ-để-chạy (deadman) nếu có |
| H3 | Phoi, mảnh mũi khoan văng | Kính bảo hộ, tấm che trong suốt quanh vùng khoan |
| H4 | Khởi động lại bất ngờ sau khi reset lỗi | Reset lỗi **không** tự chạy tiếp; cần thao tác Start riêng; bắt buộc homing lại nếu đã mất servo |

---

## 3. Giới hạn số và kiểm tra cụ thể

### 3.1. Giới hạn tốc độ an toàn

**Khớp** (góc thực, từ `config.ini [motion_limits]`):

| | J1 | J2 | J3 | J4 |
|---|---|---|---|---|
| v_max (°/s) | 60 | 45 | 60 | 30 |
| a_max (°/s²) | 120 | 90 | 120 | 40 |
| j_max (°/s³) | 1 200 | 900 | 1 200 | 200 |
| Pr.8 QD75 (pps, ≈ v_max + 5 %, bậc D) | 210 000 | 131 250 | 175 000 | 18 000 |

Pr.8 mỗi trục theo v_max + 5 % của chính khớp đó (tỉ số truyền 120/100/100/20). QD75D4 nội suy 4 trục bằng tốc độ trục chuẩn (Pr.20 = 1), trục chuẩn do PC chọn mỗi chuyển động và PC kiểm Pr.8 từng trục. **Giới hạn thật phải do PC và PLC kiểm tra** (3.2, 3.4).

**Mũi dao (TCP), theo vùng.** Chạy PTP hiện tại mũi dao đạt khoảng **400 mm/s** nếu chỉ giới hạn theo khớp, nên cần
thêm giới hạn theo vùng:

| Vùng / chế độ | Giới hạn tốc độ mũi dao | Ghi chú |
|---|---|---|
| Tự động, di chuyển ở mặt phẳng an toàn, rào chắn đóng | **≤ 250 mm/s** | Gia tốc hướng tâm khi quay J1 tỉ lệ v², nên 250 mm/s giảm khoảng 2.5 lần so với 400 mm/s |
| Trong vòng 30 mm quanh phôi, đồ gá, giá tool, khu check | **≤ 50 mm/s** | Đường thẳng Descartes |
| Ăn dao khi khoan | **0.5–5 mm/s** theo vật liệu | a = 5 mm/s², j = 15 mm/s³ |
| Vặn / tháo mũi ở giá tool | **≤ 10 mm/s**, đồng bộ với tốc độ quay | Giá đỡ có lò xo dọc trục |
| Chạy tay (jog / dạy điểm) | Mặc định **50 mm/s**, tối đa **250 mm/s** | Khớp ≤ 10 °/s |
| Chạy thử lần đầu | Override **10 %** | Không lắp mũi khoan |

### 3.2. Kiểm tra liên tục quỹ đạo (chặn M1, M2)

Kiểm tra trên quỹ đạo lấy mẫu `dt = 2 ms` và trên các đoạn QD75 `Δt = 50 ms`. Hệ số dự phòng α = 1.1:

$$
\text{(liên tục)}\quad |q_{n+1,i} - q_{n,i}| \le \alpha\,v_{max,i}\,dt \qquad \forall n, i
$$

$$
\text{(bước xung mỗi đoạn)}\quad |p_{k,i} - p_{k-1,i}| \le \alpha\,v_{max,i}\,\Delta t_k\cdot\kappa_i
$$

$$
\text{(đổi tốc giữa 2 đoạn)}\quad \left|\frac{p_{k+1,i}-p_{k,i}}{\Delta t_{k+1}} - \frac{p_{k,i}-p_{k-1,i}}{\Delta t_k}\right| \le \alpha\,a_{max,i}\,\Delta t\cdot\kappa_i
$$

với $\kappa_i$ = xung/° của khớp i (với tỉ số tạm: J1–J3 là 2 777.8, J4 là 277.8).

**Giá trị với `config.ini` hiện tại** (Δt = 50 ms):

| | J1 | J2 | J3 | J4 |
|---|---|---|---|---|
| Bước tối đa mỗi đoạn (xung) | 9 167 | 6 875 | 9 167 | 458 |
| Đổi tốc tối đa giữa 2 đoạn (pps) | 18 333 | 13 750 | 18 333 | 611 |
| Bước tối đa mỗi mẫu 2 ms (°) | 0.132 | 0.099 | 0.132 | 0.066 |

Vi phạm bất kỳ điều kiện nào thì **không gửi**. Đồng thời ghi log mẫu vi phạm, vì đó thường là dấu hiệu IK đổi nhánh
hoặc quấn góc. Code hiện tại đã có `check_segments()` kiểm tra Pr.8 **từng trục** và chuyển tốc theo trục chuẩn. Cần bổ
sung các kiểm tra còn lại như trên.

### 3.3. Điểm kỳ dị và tầm với (chặn M3, P5)

- Từ chối quỹ đạo Descartes nếu `cartesian()` phải giãn thời gian với **k > 3**. Đó là dấu hiệu đang đi gần kỳ dị.
- Khoảng cách tới kỳ dị: $|\sin q_3^{DH}| \ge 0.1$ (tay không duỗi thẳng); bán kính tâm cổ tay tới trục J1 ≥ 100 mm.
- Đích khi dao chĩa xuống: bán kính 360–490 mm tính từ trục J1.

### 3.4. Kiểm tra độc lập ở PLC trước khi chép đoạn (lớp 4)

PLC **không tin dữ liệu PC gửi**. Trong `P10`, trước khi chép vào QD75, PLC duyệt N đoạn:

```
prev = Md.20 (vị trí hiện tại 4 trục)
FOR k = 1..N
    với mỗi trục i:
        Δ = |đích(k,i) − prev(i)|
        nếu Δ > BƯỚC_MAX(i)                → D210 = 9, D216 = 100 + k   (lỗi bước)
        nếu đích(k,i) ∉ [Pr.13(i), Pr.12(i)] → D210 = 9, D216 = 200 + k   (ngoài hành trình)
    nếu tốc độ(k) > V_TỔNG_MAX              → D210 = 9, D216 = 300 + k
    prev = đích(k)
NEXT
nếu tổng kiểm tra ≠ D301 hoặc số thứ tự ≠ D302 → D210 = 9, D216 = 400
```

`BƯỚC_MAX(i)` là bảng hằng số nằm trong PLC (giá trị ở 3.2), **không lấy từ PC**. Vòng 590 đoạn × 4 trục trong một
lần quét làm tăng thời gian quét; nếu quá chậm thì chia vòng kiểm tra ra nhiều lần quét.

### 3.5. Toàn vẹn dữ liệu (chặn M7)

- PC ghi thêm **D301 = tổng kiểm tra** (ví dụ tổng XOR, hoặc tổng mod 65536 của mọi word trong bảng) và **D302 = số
  thứ tự quỹ đạo**, tăng dần.
- PLC tự tính lại tổng kiểm tra, so sánh, và chỉ đặt D210 = 1 khi khớp.
- PC chỉ gửi RUN (D320 = 2) khi D210 = 1; PLC kiểm tra D210 = 1 và đúng số thứ tự lệnh D321/D322.
- Sau khi chạy xong hoặc dừng, PLC đặt D210 về 0. Bảng cũ **không bao giờ được chạy lại** nếu không nạp lại.

### 3.6. Giám sát trong lúc chạy (chặn M8, E1, E4)

| Giám sát | Ở đâu | Ngưỡng đề xuất | Hành động |
|---|---|---|---|
| Sai lệch bám (vị trí thật so với quỹ đạo tại cùng thời điểm) | PC (đọc D220.. mỗi 50 ms) | > 2° khớp, hoặc > 5 mm ở mũi dao | Gửi STOP (D320 = 3), báo lỗi |
| Lệch vị trí quá mức | Driver (**AL.52**) | Đặt mức báo khoảng 1–2 vòng motor | Driver dừng, ALM về PLC, dừng cả 4 trục |
| Watchdog PC | PLC | Bộ đếm đứng yên > 500 ms | Dừng các trục, spindle OFF |
| ALM bất kỳ driver | PLC | Có tín hiệu | Dừng cả 4 trục, spindle OFF |
| Mô-men khớp khi ăn dao | Driver → PLC (analog monitor) hoặc PC | > 150 % mức bình thường lúc ăn dao | Dừng, rút dao chậm |
| Thời gian chạy | PLC | > T_dự_kiến × 1.5 + 1 s | Dừng, báo lỗi (robot bị kẹt hoặc dữ liệu sai) |

### 3.7. Tham số phần cứng phải cài

| Thiết bị | Tham số | Giá trị đề xuất | Mục đích |
|---|---|---|---|
| QD75 | Pr.8 giới hạn tốc độ | Bảng 3.1 | Trần tốc độ do phần cứng giữ |
| QD75 | **Pr.12 / Pr.13** hành trình mềm trên / dưới | Theo `[soft_limits]`, **chặt hơn** công tắc hành trình khoảng 2° | Không đi ra ngoài vùng cho phép kể cả khi PC sai |
| QD75 | Pr.34 = 1, Pr.35 = 100 % | S-curve | Mượt chỗ nối giữa các đoạn |
| QD75 | Tín hiệu FLS / RLS | Nối công tắc hành trình J2, J3 (và J1 nếu có cáp quấn) | Dừng khi chạm biên cứng |
| QD75 | Thời gian dừng nhanh (sudden stop) | Đủ ngắn để dừng kịp, đủ dài để không giật (~0.2–0.3 s) | Dừng có kiểm soát |
| Driver | **Giới hạn mô-men thuận / nghịch** (MR-JE: PA11 / PA12) | Chạy thử 30 %; vận hành ≤ mức cần cho a_max cộng trọng lực, cộng dự phòng 30 % | Va chạm thì motor không đủ lực phá hỏng cơ khí |
| Driver | Mức báo AL.52 (lệch vị trí quá mức) | 1–2 vòng motor | Phát hiện kẹt hoặc va chạm |
| Driver | PB03 làm mượt lệnh | ≈ 50 ms | Khử bậc thang 20 Hz |
| Driver | Auto-tuning khi có tải thật; notch filter | Theo đo | Không tự rung |
| Phần cứng | E-stop | Cắt EMG cả 4 driver + nguồn spindle, **không qua PLC** | Dừng chắc chắn |
| Phần cứng | Chặn cơ khí J2, J3 | Ngoài công tắc hành trình | Lớp cuối cùng |

---

## 4. Kiểm tra trước khi gửi mỗi quỹ đạo (lớp 5)

Mọi bước phải đạt thì mới gửi. Bất kỳ bước nào không đạt: **không gửi**, ghi log, báo HMI.

| # | Kiểm tra | Áp dụng cho | Trạng thái code |
|---|---|---|---|
| C1 | IK có nghiệm, trong giới hạn mềm, q3 + q4 ≥ q34_min | Mọi mẫu | ✅ tại các mẫu của `cartesian()`; ⚠ PTP chỉ kiểm tra ở đích |
| C2 | Liên tục: không nhảy nhánh hoặc quấn góc (3.2) | Mọi mẫu 2 ms | ❌ cần thêm |
| C3 | v, a, j từng khớp ≤ giới hạn (k ≤ 1) | Toàn quỹ đạo | ✅ `tj.check()` |
| C4 | Mọi part ≥ z_min (`FloorCheck`), ngoài vùng cấm (bàn, đế, đồ gá, giá tool) | Mọi mẫu | ⚠ có `FloorCheck` trong GUI, chưa gắn vào luồng gửi |
| C5 | Tốc độ và gia tốc mũi dao ≤ giới hạn của vùng (3.1) | Mọi mẫu (dùng FK) | ❌ cần thêm |
| C6 | Không gần kỳ dị, k giãn ≤ 3 (3.3) | Đường Descartes | ⚠ có giãn thời gian, chưa có ngưỡng từ chối |
| C7 | Số đoạn ≤ 590; tốc độ từng trục ≤ Pr.8; chuyển tốc kịp trong 1 đoạn | Bảng đoạn | ✅ `check_segments()` |
| C8 | Bước xung và đổi tốc **từng trục** (3.2); đích trong Pr.12/13; không tràn 32 bit | Bảng đoạn | ❌ cần thêm |
| C9 | Điểm đầu trùng vị trí thật | Trước khi chạy | ✅ ±50 xung (đề xuất ±10) |
| C10 | Checksum + số thứ tự | Khi nạp | ❌ cần thêm (cả PLC) |
| C11 | Đoạn khoan: spindle đúng chiều, đủ tốc; chiều sâu ≤ giới hạn; chiều dài tool đã đo | Đoạn ăn dao | ❌ cần thêm |

---

## 5. Dừng máy

| Loại dừng | Khi nào | Cách dừng |
|---|---|---|
| **Dừng loại 0** (cắt nguồn ngay) | E-stop cứng | Cắt EMG driver + nguồn spindle. **Rủi ro:** J2/J3 không phanh sẽ rơi, nên phải có phanh hoặc phanh động |
| **Dừng loại 1** (giảm tốc có kiểm soát rồi cắt) | Mở cửa, ALM một trục, watchdog | QD75 giảm tốc dừng cả 4 trục, rồi tắt servo |
| **Dừng loại 2** (giảm tốc, giữ servo) | Người vận hành bấm Dừng (STOP, D320 = 3), sai lệch bám, mô-men cao | QD75 giảm tốc, servo vẫn giữ vị trí. Muốn chạy tiếp phải **lập quỹ đạo mới từ vị trí hiện tại** |

**Sau mọi lần dừng bất thường:**
1. Tắt spindle.
2. Xác định nguyên nhân trên HMI (mã lỗi D212..D216, ALM driver).
3. Nếu servo đã mất hoặc nghi lệch vị trí: **homing lại**.
4. Rút dao khỏi phôi bằng chạy tay chậm, theo trục mũi dao.
5. Chỉ chạy tiếp bằng lệnh Start mới của người vận hành.

---

## 6. Quy trình chạy thử an toàn (lần đầu và sau mỗi lần thay đổi lớn)

1. **Không lắp mũi khoan, spindle tắt**, giới hạn mô-men driver 30 %, override 10 %, có người đứng ở nút E-stop.
2. Kiểm tra E-stop, cửa, FLS/RLS từng trục: mỗi tín hiệu đều phải làm robot dừng.
3. Chạy tay từng trục ±5°: **chiều quay đúng**; đo góc thật để **kiểm tra tỉ số truyền** (sai số < 1 %).
4. Homing 10 lần: vị trí home lặp lại ≤ 1 xung pha Z.
5. Chạy thử Pr.12/13: chạy tay tới biên mềm, QD75 phải dừng.
6. Chạy quỹ đạo PTP ngắn ở override 10 % → 25 % → 50 % → 100 %, theo dõi sai lệch bám.
7. Cố ý tạo lỗi để kiểm tra lớp chặn: gửi một bảng có bước nhảy lớn (phải bị PC **và** PLC từ chối); rút cáp mạng khi
   đang chạy (watchdog phải dừng máy); ngắt servo-on một trục (cả 4 trục phải dừng).
8. Lắp mũi khoan, chạy chu trình khoan trên gỗ mềm với feed thấp nhất, rồi mới tăng dần.

Mọi lần thay đổi `config.ini [drive]`, `[motion_limits]`, `[soft_limits]`, ladder hoặc tham số driver/QD75: **làm lại
từ bước 3**.

---

## 7. Việc cần làm để đạt mức an toàn trên

| Ưu tiên | Việc | Nơi |
|---|---|---|
| 1 | E-stop cứng, công tắc hành trình J2/J3 → FLS/RLS, đánh giá phanh J2/J3 | Điện, cơ khí |
| 1 | Xác nhận tỉ số truyền, chiều quay; tính lại mọi giới hạn bằng xung | `config.ini`, đo thực tế |
| 1 | Cài Pr.8, Pr.12/13, Pr.34; giới hạn mô-men, AL.52, PB03 | GX Works2, MR Configurator2 |
| 2 | PC: thêm kiểm tra C2, C4 (dọc đường), C5, C6 (ngưỡng), C8, C10, C11 | `robot/trajectory.py`, `qd75_trajectory.py` |
| 2 | PLC: kiểm tra lại từng đoạn (3.4), checksum, khoá liên động spindle (heartbeat và dừng 4 trục khi lỗi đã có ở PLC V2) | `Mitsubishi_Code/st/` |
| 3 | Giám sát sai lệch bám và mô-men khi khoan | PC + PLC |
| 3 | Rào chắn, công tắc cửa, đèn tháp | Cơ khí, điện |

---

## 8. Hướng dẫn cài giới hạn cho giai đoạn chạy thử (tỉ số thật 120 / 100 / 100 / 20)

Mục này là **bản cài đặt cụ thể** cho lần chạy thử đầu tiên, để lỗi phần mềm, đấu nhầm chiều, hoặc sai tỉ số **không làm
gãy cơ cấu**. Ý tưởng: không cài ngay giá trị cuối cùng, mà đi qua các **bậc tốc độ** A → B → C → D. Mỗi bậc nâng
trần tốc độ, mô-men và hành trình lên một nấc, và chỉ lên bậc sau khi bậc trước chạy sạch.

Ký hiệu: **Axis n** là trục trong GX Works2; khớp tương ứng **Axis 1 = J2, Axis 2 = J1, Axis 3 = J4, Axis 4 = J3**.

### 8.0. Các phát hiện cần biết trước

| # | Phát hiện | Mức độ | Xử lý |
|---|---|---|---|
| 1 | **Pr.3 trong file GX Works2 hiện là 10 000** (đọc từ `ThuanMan_RobotCNC.gxw`, cả 4 trục: Pr.2 = 10 000, Pr.3 = 10 000, Pr.4 = 1, tức gear = 1). Các giá trị khác còn mặc định (Pr.8 = 200 000, Pr.9/10 = 1 000 ms, giới hạn mềm ±2³¹ = tắt). Mọi giá trị dưới đây giả định gear **= 1** | Cao | Ghi xuống module và kiểm tra: lệnh +10 000 xung = 1 vòng motor (8.7, bước 2). Bảng hiện trạng so với bậc A: [QD75D4_Cau_Hinh.md](Mitsubishi_Code/QD75D4_Cau_Hinh.md) mục 2 |
| 2 | **Mức báo lệch vị trí AL.52 = 0,5 vòng** (đề xuất ở các mục trước) **sẽ báo lỗi giả** khi chạy nhanh: độ trễ bám ở tốc độ tối đa là 2–3 vòng motor (8.5.2) | Cao | Dùng mức theo bậc ở 8.5.2, không đặt chặt ngay từ đầu |
| 3 | **Trục chuẩn nội suy do PC chọn** theo từng chuyển động (Pr.20 = 1): trục đối tác có thể chạy nhanh hơn tốc độ đặt, nên PC phải kiểm Pr.8 **từng trục** | Trung bình | `check_segments()` kiểm từng trục; Pr.8 mỗi trục theo v_max + 5 % (8.1) |
| 4 | **Quãng dừng nhanh ở tốc độ tối đa gần bằng lề giữa giới hạn mềm và va chạm cơ khí của J2** (lề 5.5–6.5°, quãng dừng khoảng 5.6°) | Trung bình | Bậc C, D: không chạy tốc độ cao sát giới hạn (8.4) |
| 5 | Tham số **Pr.17 (Torque limit setting value) của QD75D chưa chắc có tác dụng** với driver nhận xung (không có kênh truyền giá trị mô-men tới driver) | Trung bình | Không dựa vào; **đặt giới hạn mô-men ở driver** (8.5.1) |
| 6 | Bậc 1:100 / 1:120 cho motor mô-men lớn hơn nhiều mức chịu của hộp số Harmonic và chi tiết in 3D | Cao | Giới hạn mô-men driver theo 8.5.1 |

### 8.1. Giới hạn tốc độ xung (QD75: Pr.8)

Quy đổi (hệ số điện tử gear = 1): **xung/s = tốc độ khớp (°/s) × xung/°**, với xung/° = 3 333,3 (J1), 2 777,8 (J2, J3),
555,6 (J4). Pr.8 = tốc độ của bậc × 1,2 (dự phòng 20 %); bậc D dùng +5 % như `config.ini`.

Tốc độ khớp ở từng bậc (°/s, theo `v_max` = 60 / 45 / 60 / 30):

| Bậc | % v_max | J1 | J2 | J3 | J4 | Dùng cho |
|---|---|---|---|---|---|---|
| **A** | 10 % | 6 | 4,5 | 6 | 3 | Lần chạy đầu, kiểm tra chiều quay, tỉ số, homing |
| **B** | 25 % | 15 | 11,25 | 15 | 7,5 | Quỹ đạo ngắn, kiểm tra bám |
| **C** | 50 % | 30 | 22,5 | 30 | 15 | Chạy quỹ đạo thật không khoan |
| **D** | 100 % | 60 | 45 | 60 | 30 | Vận hành (sau khi đã thử khoan) |

**Pr.8 theo trục GX Works2** (xung/s). QD75D4 nội suy 4 trục bằng tốc độ trục chuẩn (Pr.20 = 1) và PC kiểm từng trục, nên mọi trục chỉ cần Pr.8 theo v_max của chính nó:

| Bậc | Axis 1 (J2) | Axis 2 (J1) | Axis 3 (J4) | Axis 4 (J3) |
|---|---|---|---|---|
| A | **15 000** | **24 000** | **2 000** | **20 000** |
| B | **37 500** | **60 000** | **5 000** | **50 000** |
| C | **75 000** | **120 000** | **10 000** | **100 000** |
| D | **131 250** | **210 000** | **18 000** | **175 000** |

Cập nhật `speed_limit_pps` trong [config.ini](PC_Code/config.ini) (theo **thứ tự khớp** J1, J2, J3, J4) mỗi khi
đổi bậc, để PC kiểm tra cùng một trần với QD75:

```ini
; Bậc A:                  speed_limit_pps = 24000, 15000, 20000, 2000
; Bậc B:                  speed_limit_pps = 60000, 37500, 50000, 5000
; Bậc C:                  speed_limit_pps = 120000, 75000, 100000, 10000
; Bậc D (vận hành):        speed_limit_pps = 210000, 131250, 175000, 18000
```

Ghi chú giới hạn khác của đường xung:
- Tần số lớn nhất cần dùng (210 000 xung/s) còn xa giới hạn bộ lọc xung của driver (1 Mxung/s) và khả năng phát của
  QD75D (vài Mxung/s, loại vi sai), nên **không phải nút thắt**. Trần tốc độ do Pr.8 giữ, không do đường truyền.
- Driver báo lỗi tần số xung quá cao (AL.35 trên dòng MR-J) nếu vượt giới hạn của nó. Mức này cao hơn nhiều giá trị
  ở trên, nên Pr.8 luôn chặn trước.
- Tốc độ motor tối đa 6 000 v/ph (3 000 v/ph định mức) ứng với 1 000 000 xung/s: chỉ là **trần phần cứng**, không phải
  giới hạn an toàn cho cơ cấu.

### 8.2. Thời gian tăng/giảm tốc và dừng nhanh

Giữ **nguyên thời gian tăng tốc ở mọi bậc** (mục 6.1 của [Truyen_Dong_QD75_Driver_HopSo.md](Hardware/Truyen_Dong_QD75_Driver_HopSo.md)).
Vì QD75 định nghĩa thời gian là "từ 0 tới Pr.8", Pr.8 nhỏ thì **gia tốc nhỏ theo tỉ lệ**, nên các bậc thấp tự êm hơn.

| Tham số | Axis 1 (J2) | Axis 2 (J1) | Axis 3 (J4) | Axis 4 (J3) |
|---|---|---|---|---|
| Pr.9 / Pr.10 (tăng / giảm tốc 0), ms | 2 400 | 1 050 | 1 620 | 1 050 |
| Acc/dec process | S-curve | S-curve | S-curve | S-curve |
| S-curve ratio | 100 % | 100 % | 100 % | 100 % |
| Thời gian **dừng nhanh** (rapid stop deceleration time; Pr.36, đối chiếu manual), ms | **600** | **300** | **400** | **300** |

Thời gian dừng nhanh chọn để giảm tốc khi dừng khoảng 2 lần `a_max` của khớp (đủ nhanh để dừng sớm, chưa đến mức va
đập). Quãng dừng khớp ở tốc độ bậc D: $\theta_{dừng} = v^2/(2a)$ ≈ **8,6° (J1), 5,6° (J2), 8,6° (J3), 5,6° (J4)**. Vì $a \propto$ Pr.8
nên quãng dừng tỉ lệ với tốc độ: bậc A ≈ 10 %, bậc B ≈ 25 %, bậc C ≈ 50 % các giá trị này.

### 8.3. JOG (chạy tay) – nguồn rủi ro lớn nhất khi test

JOG bỏ qua quỹ đạo đã kiểm tra, chạy tới khi nhả nút, nên **Pr.31 (JOG speed limit value) phải thấp**. Hiện tại
20 000 xung/s ứng với **J4 chạy 36 °/s** (vượt `v_max` 30 °/s) và J1 6 °/s.

| JOG speed limit (xung/s) | Axis 1 (J2) | Axis 2 (J1) | Axis 3 (J4) | Axis 4 (J3) |
|---|---|---|---|---|
| Bậc A (≈ 4,7 °/s; J4 ≈ 2,9 °/s) | **13 000** | **16 000** | **1 600** | **13 000** |
| Bậc B (≈ 10 °/s; J4 ≈ 5 °/s) | 27 000 | 33 000 | 2 800 | 27 000 |
| Bậc D (≈ 10 °/s, như mục 6.3) | 27 000 | 33 000 | 5 500 | 27 000 |

Pr.31 phải **≤ Pr.8** của cùng trục. Thời gian tăng/giảm tốc JOG (Pr.32/Pr.33) chọn bằng thời gian 0 ở 8.2.

### 8.4. Giới hạn hành trình

**Lớp 1: giới hạn mềm QD75 (Pr.12 trên / Pr.13 dưới, đơn vị xung, home = 0).** Bậc đầu chỉ cho phép ±15° quanh home:

| Bậc | Axis 1 (J2) | Axis 2 (J1) | Axis 3 (J4) | Axis 4 (J3) |
|---|---|---|---|---|
| A (±15°) | ±41 600 | ±50 000 | ±8 300 | ±41 600 |
| B (±45°) | ±125 000 | ±150 000 | ±25 000 | ±125 000 |
| C, D | theo mục 7 của [Truyen_Dong_QD75_Driver_HopSo.md](Hardware/Truyen_Dong_QD75_Driver_HopSo.md) (góc thực, đã trừ va chạm) | | | |

Giá trị ở bậc B đối xứng; nếu chiều quay thực ngược mô phỏng, **đảo dấu và hoán đổi** hai giá trị. Các giới hạn này
chỉ có nghĩa sau khi **homing xong** (home = 0); trước đó QD75 không biết robot đang ở đâu.

Cần đặt:
- Pr.14 (Software stroke limit selection): giữ "Sending current value".
- Pr.15 (Software stroke limit valid/invalid): **0: Valid**. Hiện tại giới hạn đang ±2³¹, **tức là tắt**.

**Lề an toàn:** giới hạn mềm phải **nằm trong** giới hạn cơ khí ít nhất $f \cdot \theta_{dừng} + 2°$, với $f$ là hệ số bậc
(0,1 / 0,25 / 0,5 / 1) và $\theta_{dừng}$ ở 8.2. Ở bậc D, J2 chỉ có lề 5,5–6,5° (từ mục 0 của
[GIOI_HAN_GOC_KHOP.md](PC_Code/docs/GIOI_HAN_GOC_KHOP.md)) nên **chưa đủ**. Hoặc thu giới hạn mềm J2 vào thêm
khoảng 3° (−112° … +105°), hoặc chạy chậm khi tới gần biên.

**Lớp 2: công tắc hành trình cứng FLS / RLS.** Nối vào tín hiệu giới hạn trên / dưới của QD75 cho J2, J3 (và J1 nếu
có cáp quấn). Trong GX Works2 hiện **Lower / Upper limit = 1: Positive logic**, nên:
- Kiểm tra bằng cách nhả từng công tắc và xem trạng thái đầu vào trong monitor của QD75.
- Nếu dùng tiếp điểm thường đóng (NC) mà QD75 báo lỗi giới hạn khi chưa chạm, đảo logic ở Pr.22. Nếu chưa lắp công tắc
  mà chân để hở, QD75 có thể báo sai. Trường hợp này phải nối tắt chân tới khi lắp.
- Công tắc đặt **trong** chặn cơ khí ít nhất bằng quãng dừng ở bậc đang chạy.

**Lớp 3: chặn cơ khí.** Lắp cữ chặn J2, J3 trước khi chạy bậc B trở lên. Với các cữ này, chạy tới cữ ở bậc A không làm
hỏng gì (đã giới hạn mô-men 8.5.1).

### 8.4a. Bảng tổng hợp tham số QD75 theo bậc A, B, C, D (bản hiện hành)

QD75D4 buộc **Pr.20 = 1 (tốc độ trục chuẩn)** khi nội suy tuyến tính 4 trục (tốc độ tổng hợp báo lỗi 523, theo trang mirror của manual QD75, chưa đọc PDF gốc). Trục chuẩn do PC chọn theo từng chuyển động và PC kiểm Pr.8 từng trục, nên **Axis 1 (J2) chỉ cần Pr.8 theo v_max của chính nó** (bậc D: 131 250 chứ không phải 300 000). Giá trị tính từ các mục 8.1 đến 8.4 và mục 7 của [Truyen_Dong_QD75_Driver_HopSo.md](Hardware/Truyen_Dong_QD75_Driver_HopSo.md). Chưa kiểm chứng trên máy.

Axis 1 = J2, Axis 2 = J1, Axis 3 = J4, Axis 4 = J3. Mỗi lần đổi bậc, sửa **cả hai nơi**: Pr.8 trong GX Works2 và `speed_limit_pps` trong [config.ini](PC_Code/config.ini).

| Tham số | Bậc | Axis 1 (J2) | Axis 2 (J1) | Axis 3 (J4) | Axis 4 (J3) |
|---|---|---|---|---|---|
| **Pr.8** tốc độ lớn nhất (xung/s) | A (10 %) | 15 000 | 24 000 | 2 000 | 20 000 |
| | B (25 %) | 37 500 | 60 000 | 5 000 | 50 000 |
| | C (50 %) | 75 000 | 120 000 | 10 000 | 100 000 |
| | D (100 %) | 131 250 | 210 000 | 18 000 | 175 000 |
| **JOG speed limit** (xung/s, ≤ Pr.8) | A | 13 000 | 16 000 | 1 600 | 13 000 |
| | B | 27 000 | 33 000 | 2 800 | 27 000 |
| | C (dùng giá trị bậc B, **suy luận**, cần xác nhận) | 27 000 | 33 000 | 2 800 | 27 000 |
| | D | 27 000 | 33 000 | 5 500 | 27 000 |
| **Giới hạn mềm Pr.12 / Pr.13** (xung) | A (±15°) | ±41 600 | ±50 000 | ±8 300 | ±41 600 |
| | B (±45°) | ±125 000 | ±150 000 | ±25 000 | ±125 000 |
| | C (góc thực, đã trừ va chạm) | −319 444 / +300 000 | ±566 667 | −19 444 / +97 222 | −97 222 / +486 111 |
| | D (J2 thu vào 3°: −112° … +105°) | −311 111 / +291 667 | ±566 667 | −19 444 / +97 222 | −97 222 / +486 111 |
| **Pr.25 / Pr.28** (tăng, giảm tốc No.1, ms) | A, B | 1 000 | 1 000 | 1 000 | 1 000 |
| | C, D (đề xuất) | 600 | 600 | 600 | 600 |

Giữ nguyên ở mọi bậc:

| Tham số | Axis 1 / 2 / 3 / 4 |
|---|---|
| Pr.9 / Pr.10 (tăng, giảm tốc 0), ms | 2 400 / 1 050 / 1 620 / 1 050 |
| Rapid stop deceleration time, ms | 600 / 300 / 400 / 300 |
| Pr.20 interpolation speed specification | 1 (trục chuẩn), cả 4 trục |
| S-curve ratio | 100 % |
| AP / AL / AM | 10 000 / 10 000 / 1 |

`speed_limit_pps` trong config.ini (thứ tự **khớp** J1..J4):

```ini
; Bậc A: speed_limit_pps = 24000, 15000, 20000, 2000
; Bậc B: speed_limit_pps = 60000, 37500, 50000, 5000
; Bậc C: speed_limit_pps = 120000, 75000, 100000, 10000
; Bậc D: speed_limit_pps = 210000, 131250, 175000, 18000
```

Ghi chú:
- **Pr.25 / Pr.28 và `ACC1_MS`.** Ở bậc D, quỹ đạo mẫu `qd75_verify --demo ptp --override 1.0` báo "bước đổi tốc cần 63 ms, lớn hơn một đoạn" với 1 000 ms (và 800 ms); với 600 ms thì đạt, chu kỳ khoan vẫn đạt, còn 400 ms lại lỗi hình học 1,12 mm. Hằng `ACC1_MS` trong [qd75_trajectory.py](PC_Code/plc_link/qd75_trajectory.py) phải **đặt cùng giá trị** với GX Works2 (hiện là 1 000, đúng cho bậc A, B). QD75 giả lập là mô hình gần đúng, nên xác nhận 600 ms bằng cách so Md.20 thật với giả lập.
- **Giới hạn mềm chỉ có nghĩa sau khi có gốc** (home = 0). Ở bậc A, robot chỉ với tới ±15°, nên chu kỳ khoan thật (PTP tới lỗ xa) sẽ bị giới hạn mềm cắt; muốn chạy chu kỳ khoan thì cần bậc cao hơn.
- **Bậc D, J2:** lề cơ khí 5,5–6,5° nhưng quãng dừng nhanh ở 100 % khoảng 5,6°. Phương án khác thu giới hạn thì chạy chậm khi gần biên (8.4).
- Cần đặt Pr.15 (giới hạn mềm hiệu lực) = 0 Valid, vì hiện đang ±2³¹ tức là tắt.

### 8.5. Cài đặt driver (MR Configurator2)

#### 8.5.1. Giới hạn mô-men (MR-JE và MR-J3: PA11 chiều thuận / PA12 chiều nghịch)

Giá trị này tính theo **% mô-men tối đa** của motor (không phải định mức). Mô-men tại khớp:

$$
T_{khớp} \approx T_{max,motor}\cdot \frac{\%}{100}\cdot N\cdot \eta
$$

Mô-men tối đa theo catalog (cần đối chiếu nhãn motor): HG-K 400 W **3,8 N·m**, HF-KP13 **0,95 N·m**. Hiệu suất η chưa
biết nên tính hai cận 0,7 và 0,9. Cận 0,9 là cận **nguy hiểm** (hộp số truyền được nhiều mô-men hơn).

| Khớp | N | Mô-men cần để giữ trọng lực + gia tốc (ước lượng) | Giới hạn bậc A | Mô-men khớp tại giới hạn (η = 0,7 … 0,9) |
|---|---|---|---|---|
| J1 | 120 | chỉ quán tính, nhỏ | **15 %** | 48 … 62 N·m |
| J2 | 100 | đỉnh khoảng 18 N·m (chưa tính motor) | **15 %** | 40 … 51 N·m |
| J3 | 100 | đỉnh khoảng 8 N·m (chưa tính motor) | **15 %** | 40 … 51 N·m |
| J4 | 20 | trọng lực spindle khoảng 2,6 N·m | **30 %** | 4,0 … 5,1 N·m |

Quy trình chọn và nâng giới hạn:
1. **So với catalog SHF-20** (cần biết cỡ tỉ số trên nhãn, ví dụ SHF-20-**100**-2UH): lấy mô-men đỉnh lặp lại cho phép của
   Harmonic, rồi tính $\% \le T_{cho\ phép} / (T_{max,motor}\cdot N\cdot 0{,}9) \cdot 100$. **Nếu kết quả thấp hơn bảng trên thì
   dùng kết quả của bạn.** Với J4 làm tương tự theo khả năng chịu tải của hộp số góc vuông và chi tiết in 3D.
2. Mô-men tối thiểu cần để giữ J2: 18,3 / (100 × 0,7 × 3,8) ≈ **7 %**. Giới hạn 15 % cho dư khoảng 2 lần. Nếu robot
   không giữ nổi tư thế, hoặc driver báo quá tải (AL.50 / AL.51), tăng **mỗi lần 5 %**.
3. Nâng giới hạn theo bậc: A 15 % (J4 30 %), B 20 % (J4 40 %), C 25 % (J4 50 %), D theo tính toán ở mục 9 của
   [Truyen_Dong_QD75_Driver_HopSo.md](Hardware/Truyen_Dong_QD75_Driver_HopSo.md). Không bao giờ để mặc định 100 % khi chưa so với catalog.
4. Mô-men khi va chạm sẽ không vượt giá trị này, nên đây là **lớp bảo vệ quan trọng nhất** cho Harmonic và chi tiết in 3D.

#### 8.5.2. Mức báo lệch vị trí quá mức (AL.52, "Error excessive alarm level")

Giá trị đề xuất trước đây **0,5 vòng motor sẽ báo giả**. Vòng điều khiển vị trí bám lệnh với độ trễ:

$$
e_{bám}\,[\text{vòng motor}] = \frac{n\,[\text{v/ph}]}{60}\cdot\frac{2\pi}{K_p}
$$

với $K_p$ là độ lợi vòng vị trí (mặc định khoảng 37 rad/s; **cần đọc giá trị thật ở PB08 hoặc đo**). Với $K_p$ = 37:

| Bậc | J1 (vòng / ° khớp) | J2 | J3 | J4 | Mức AL.52 nên đặt (J1 / J2 / J3 / J4), vòng |
|---|---|---|---|---|---|
| A (10 %) | 0,34 / 1,0° | 0,21 / 0,8° | 0,28 / 1,0° | 0,03 / 0,5° | **1 / 1 / 1 / 0,2** |
| B (25 %) | 0,85 / 2,5° | 0,53 / 1,9° | 0,71 / 2,5° | 0,07 / 1,3° | 2,5 / 1,5 / 2 / 0,2 |
| C (50 %) | 1,7 / 5,1° | 1,1 / 3,8° | 1,4 / 5,1° | 0,14 / 2,5° | 4,5 / 3 / 4 / 0,4 |
| D (100 %) | 3,4 / 10,2° | 2,1 / 7,6° | 2,8 / 10,2° | 0,28 / 5,1° | 9 / 5,5 / 7,5 / 0,8 |

Mức báo bằng khoảng **2,5 lần độ trễ**, với sàn 1 vòng (J1 – J3) và 0,2 vòng (J4). Muốn mức báo nhỏ ở J4 cần chọn
đơn vị 0,1 vòng ("Level unit selection") trong MR Configurator2. Quy đổi sang khớp: 1 vòng motor = 3° (J1),
3,6° (J2, J3), 18° (J4).

Lưu ý:
- **Ở bậc C, D mức báo thành giá trị lớn** (J1 9 vòng ≈ 27°), nên AL.52 **không còn phát hiện va chạm kịp**. Muốn giữ mức
  báo chặt, bật **feed-forward vị trí** (PB04) để giảm độ trễ, rồi **đo lại** độ trễ thật bằng màn hình "Droop pulses" của
  MR Configurator2, đặt mức = 2,5 × giá trị đo.
- Khi đó phải dựa thêm vào **giới hạn mô-men (8.5.1)** và giám sát bám ở PC (mục 3.6, ngưỡng 2°).
- **Việc làm đầu tiên:** ở bậc A, chạy từng trục và ghi **độ trễ lớn nhất** đo được, để thay giá trị $K_p$ giả định.

#### 8.5.3. Các tham số driver khác

| Tham số | Giá trị | Lý do |
|---|---|---|
| Command input pulses per revolution (PA05) | **10 000** cho cả 4 driver (nhớ kiểm tra MR-J3-10A) | Cơ sở của mọi tính toán. Tham số có dấu * phải **tắt rồi bật nguồn driver** mới có hiệu lực |
| Pulse train: with sign, negative logic (PA13) | giữ | Khớp QD75 (PULSE/SIGN, negative logic) |
| Rotation direction (PA14) | Theo kết quả thử chiều quay (8.7, bước 4) | Đảo chiều ở **một chỗ duy nhất**: driver, hoặc `dir` trong config.ini, không đảo cả hai |
| In-position range | 20 xung | 100 xung ở J4 = 0,18° (0,8 mm ở mũi dao) |
| Position command accel/decel time constant (PB03) | 50 ms | Khử bậc thang 20 Hz của đoạn 50 ms |
| Auto-tuning | Bật khi đã có tải thật; thử bậc A trước khi tinh chỉnh | Tránh rung |

### 8.6. Homing (về home) – dễ gây va chạm nhất lần đầu

Các giá trị dưới đây thuộc nhóm tham số OPR của QD75 (OPR speed, creep speed, OPR direction, OPR retry). **Số hiệu
Pr.43–Pr.58 cần đối chiếu với manual**:

| Tham số | Axis 1 (J2) | Axis 2 (J1) | Axis 3 (J4) | Axis 4 (J3) |
|---|---|---|---|---|
| OPR speed (xung/s), ≈ 3 °/s khớp | **8 000** | **10 000** | **1 600** | **8 000** |
| Creep speed (xung/s), ≈ 0,5 °/s khớp | **1 400** | **1 700** | **280** | **1 400** |
| Thời gian tăng / giảm tốc OPR | dùng thời gian 0 ở 8.2 | | | |
| OPR retry | **Tắt** ở lần đầu | | | |

- **Chọn chiều homing** để robot chạy **ra xa** chặn cơ khí và công tắc hành trình (hướng về cảm biến PM-L25).
- Trước khi homing lần đầu: **chạy tay (bậc A) tới sát cảm biến**, rồi kiểm tra đầu vào near-point / zero trong
  monitor có đổi trạng thái đúng khi che cảm biến.
- Chiều dài "dog" của cảm biến phải lớn hơn quãng giảm tốc từ tốc độ OPR. Với số liệu trên quãng này nhỏ hơn 1°.
- **Có một người đứng ở E-stop** khi homing. Đây là lần đầu tiên QD75 tự chạy trục mà không có quỹ đạo nào được kiểm tra.

### 8.7. Trình tự cài và thử (làm đúng thứ tự)

| Bước | Việc | Điều kiện để qua bước |
|---|---|---|
| 0 | **Chuẩn bị cơ khí:** kê / chèn đỡ cánh tay (J2, J3) để nếu servo tắt thì không rơi. Tháo mũi khoan, tắt spindle. E-stop nằm trong tầm tay | Cánh tay được đỡ; E-stop cắt được driver |
| 1 | Driver: PA05 = 10 000 cả 4 trục (tắt / bật nguồn), giới hạn mô-men bậc A (8.5.1), AL.52 bậc A (8.5.2), PB03 = 50 ms | MR Configurator2 đọc lại đúng |
| 2 | QD75: **Pr.3 = 10 000**, Pr.8 và Pr.31 bậc A, Pr.9/10 và dừng nhanh (8.2), **bật** Pr.15, Pr.12/13 bậc A. Ghi xuống, bật lại Y0 | Lệnh +10 000 xung thì motor quay **đúng 1 vòng** (J4 cũng vậy) |
| 3 | Kiểm tra E-stop, FLS/RLS, cửa: mỗi tín hiệu phải làm robot dừng | Cả bốn tín hiệu đều dừng được |
| 4 | **JOG +5°** từng trục ở bậc A, tay đặt gần E-stop. Kiểm tra **chiều quay** so với mô phỏng, **đo góc khớp thực** | Sai số góc < 1 %; chiều đúng, nếu ngược thì đảo ở **một** nơi |
| 5 | Homing từng trục (8.6), lặp **10 lần** | Vị trí home lặp lại ≤ 1 xung pha Z |
| 6 | Chạy tới biên giới hạn mềm ở bậc A | QD75 dừng đúng; không chạm chặn cơ khí |
| 7 | **Đọc độ trễ bám (Droop pulses)** ở bậc A và ghi lại, điều chỉnh $K_p$ giả định và AL.52 | Có số đo thay giá trị ước lượng |
| 8 | Chạy PTP ngắn bậc B (từng trục), rồi nội suy 4 trục (nâng Axis 1 theo 8.1). Cập nhật `speed_limit_pps` trong `config.ini` | Không có AL.52 / AL.50 / AL.51; sai lệch bám trong ngưỡng |
| 9 | Làm **thử lỗi có chủ ý**: gửi bảng có bước nhảy lớn (PC và PLC đều phải từ chối); rút cáp mạng khi chạy (watchdog); ngắt servo-on một trục | Cả 4 trục dừng đúng kịch bản |
| 10 | Lên bậc C, rồi D: nâng Pr.8, giới hạn mô-men, AL.52, giới hạn mềm theo bảng; **lặp từ bước 6** mỗi lần đổi bậc | Mỗi bậc chạy sạch trước khi lên bậc sau |

Mỗi lần đổi một trong các giá trị ở mục 8 hoặc thay motor / hộp số / tải: **quay lại bước 4**.

### 8.8. Những điều chưa chắc, cần đối chiếu manual hoặc đo

| Mục | Điều chưa chắc | Cách xác nhận |
|---|---|---|
| Số hiệu tham số QD75 (Pr.31, Pr.36, Pr.43–58) | Nhớ theo manual QD75, ảnh GX Works2 chỉ hiện tên | Đối chiếu tên tham số trong GX Works2 với manual |
| Số hiệu tham số driver (PA05, PA11/PA12, PA13, PA14, PB03, PB04, PB08) | Giữa MR-JE-A và MR-J3-A có thể khác nhau | Đối chiếu trong MR Configurator2, tìm theo tên |
| Hành vi QD75 khi JOG tới giới hạn mềm | Có dừng ngay hay giảm tốc | Thử ở bậc A, đo quãng vượt |
| Mô-men tối đa motor | Theo catalog 3,8 / 0,95 N·m, nhãn motor chưa xác nhận (HG-KN43 hay HG-KR43) | Đọc nhãn motor |
| Tỉ số Harmonic SHF-20 và mô-men cho phép | Chưa có mã đầy đủ trên nhãn | Đọc mã trên nhãn, tra catalog |
| Độ lợi vòng vị trí $K_p$ | Giả định 37 rad/s | Đọc ở driver, đo ở bậc A |
| Hiệu suất hộp số η | Giả định 0,7 … 0,9 | Tra catalog, hoặc đo dòng khi giữ tải |
| Mô-men cần giữ J2 / J3 | Ước lượng 18 / 8 N·m, chưa tính khối lượng motor | Cập nhật khi có khối lượng thật (`bang_khoi_luong.py`) |
