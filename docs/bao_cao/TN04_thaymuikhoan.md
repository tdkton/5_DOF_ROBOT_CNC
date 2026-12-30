# TN04 – Độ tin cậy cơ cấu thay mũi khoan tự động và xác nhận kẹp

2026-12-28 · Nguồn: 27 lần chạy hiệu chỉnh của G1–G3 ngày 26 và 28/12/2026, tính đến 13:46 ngày 28/12 (mục 4); thử nghiệm nạp – nhả từ 13:49 đến 14:22 ngày 28/12, gồm quan sát bằng mắt của người vận hành, log `PC_Code/thi_nghiem/real_runs.log` và vết torque `PC_Code/thi_nghiem/G*.csv` (mục 5); `PC_Code/calibration/results/*.json`, `PC_Code/config.yaml`, `PC_Code/drill_materials.yaml` · Trạng thái: **đã đối chiếu quan sát với log; chỉ còn đơn vị của độ nhô chờ người vận hành xác nhận**.

## 1. Mục đích

1. Kiểm tra robot đi đúng các điểm của quỹ đạo nạp và nhả mũi.
2. Kiểm tra việc xác nhận kẹp bằng torque và số vòng siết của spindle.
3. Ước lượng tỉ lệ nạp, nhả thành công và khoảng tin cậy.

## 2. Đối tượng và điều kiện

| Lỗ gá | Đường kính mũi (mm) | Độ nhô danh nghĩa (mm) | Số vòng siết danh nghĩa | Khoảng vòng chấp nhận |
|---|---|---|---|---|
| G1 | 3,0 | 42 | 7,2 | 4,2 – 12,2 |
| G2 | 3,5 | 50 | 6,5 | 3,5 – 11,5 |
| G3 | 4,0 | 56 | 6,5 | 3,5 – 11,5 |

- Ngưỡng torque của thử nghiệm ở mục 5: 40 % định mức motor spindle (lần đo ở mục 4.3 dùng 30 %). Tốc độ siết: 20 vòng/phút.
- Override của thử nghiệm ở mục 5: 0,40 (theo log).

## 3. Nguyên lý

Quỹ đạo tại mỗi lỗ gồm bốn điểm:

| Điểm | Ý nghĩa | Cao độ z (mm) |
|---|---|---|
| W1 | Chờ phía trên gá | 209,5 |
| W2 | Tiếp cận miệng lỗ | 147 |
| W3 | Ép xuống, siết hoặc nhả ren | 107 |
| W4 | Nhấc mũi ra khỏi gá | 157 |

**Khi nạp**, spindle siết tới khi chạm ngưỡng torque. PLC chỉ xác nhận đã kẹp khi điểm chạm nằm trong khoảng vòng chấp nhận:

- Chạm quá sớm: nghi chéo ren, kẹt hoặc ép quá sâu.
- Hết số vòng mà chưa chạm: chưa kẹp chặt hoặc không có mũi.

Trong cả hai trường hợp, PLC không cho robot nhấc. **Khi nhả**, spindle quay ngược theo số vòng đã siết thật cộng 0,5 vòng, làm tròn lên.

## 4. Kết quả đã có

### 4.1 Số lần chạy thật

| Lỗ | Nạp | Nhả | Tổng | Đi đủ W1–W4 |
|---|---|---|---|---|
| G1 | 9 | 4 | 13 | 13 |
| G2 | 5 | 2 | 7 | 6 |
| G3 | 5 | 2 | 7 | 7 |
| **Tổng** | **19** | **8** | **27** | **26** |

Một lần nạp G2 (26/12, 17:46) không lưu điểm W4. Ở 7 lần nạp khác, người vận hành nhích vị trí 0,3–3,0 mm để tìm tâm lỗ. 19 lần còn lại chạy đúng kế hoạch, không nhích.

**Các số này không phải tỉ lệ kẹp thành công.** Đây là các lần chạy để hiệu chỉnh; file kết quả chỉ ghi vị trí, không ghi mũi có chặt hay không.

### 4.2 Sai lệch vị trí so với kế hoạch

Tính trên 19 lần không nhích. Sai lệch là khoảng cách không gian giữa vị trí kế hoạch và vị trí đọc từ PLC.

| Điểm | n | Trung bình (mm) | Lớn nhất (mm) |
|---|---|---|---|
| W1 | 19 | 0,0018 | 0,0029 |
| W2 | 19 | 0,0020 | 0,0056 |
| W3 | 19 | 0,0026 | 0,0056 |
| W4 | 19 | 0,0028 | 0,0083 |

Vị trí này tính từ **xung lệnh** của module QD75D4 (Md.20) qua động học thuận. Kết quả cho thấy bộ điều khiển phát đủ xung tới đúng điểm kế hoạch, với sai lệch dưới 0,01 mm. Kết quả **không phản ánh độ chính xác cơ khí** của đầu robot, vì chưa gồm độ rơ hộp số, độ võng tay máy và sai số lắp gá.

### 4.3 Siết theo torque

| Thời điểm | Mũi | Số vòng thật | Đỉnh torque | Ngưỡng | Kết quả |
|---|---|---|---|---|---|
| 28/12/2026 13:15 | G2 | 5,83 | 30 % | 30 % | Nạp hoàn tất |
| 28/12/2026 13:19 | G1 | 6,605 | 30,3 % | 30 % | PLC báo đạt |

Cả hai điểm chạm đều nằm trong khoảng vòng chấp nhận. Đây là số liệu trước khi nâng ngưỡng lên 40 %, không gộp với mục 5.

## 5. Thử nghiệm nạp – nhả liên tiếp (28/12/2026, 13:49 – 14:22)

### 5.1 Cách tiến hành

1. Nạp và nhả ba mũi G1, G2, G3 trên máy thật, ngưỡng torque 40 %, override 0,40. Có hai kiểu lệnh: nạp hoặc nhả riêng, và đổi mũi (nhả mũi đang gắn rồi nạp mũi kế).
2. Người vận hành quan sát bằng mắt sau mỗi thao tác: mũi có siết chặt, có tháo hết hay không.
3. Số vòng siết, đỉnh torque và kết quả PLC lấy từ log. Khi ghi chép tay và log khác nhau thì dùng log.

So với kế hoạch ban đầu (10 lần, kiểm mũi bằng tay, đo độ nhô mỗi lần), thử nghiệm có 8 lần nạp, đánh giá bằng mắt, và chỉ ghi độ nhô ở 2 lần đầu.

### 5.2 Các lần nạp

| Lần | Mũi | Giờ siết (theo vết torque) | Số vòng siết | Đỉnh torque (%) | PLC | Quan sát bằng mắt | Độ nhô tăng thêm (*) | Kết quả |
|---|---|---|---|---|---|---|---|---|
| 1 | G1 | 13:49:53 | 6,416 | 40 | Đạt (**) | Siết chặt | 0,1 | Đạt |
| 2 | G1 | 14:04:40 | 6,411 | 40 | Siết chặt | Nạp hoàn toàn | 0,05 | Đạt |
| 3 | G3 | 14:07:17 | 0,332 | 40 | **Còn kẹt** | Lỗi giữa chừng | – | **Không đạt** |
| 4 | G3 | 14:11:02 | 6,814 | 40 | Siết chặt | Nạp hoàn toàn | – | Đạt |
| 5 | G2 | 14:13:14 | 4,860 | 40 | Siết chặt | Nạp hoàn toàn | – | Đạt |
| 6 | G1 | 14:15:22 | 6,406 | 40 | Siết chặt | Nạp hoàn toàn | – | Đạt |
| 7 | G2 | 14:18:02 | 4,905 | 40 | Siết chặt | Nạp hoàn toàn | – | Đạt |
| 8 | G3 | 14:20:20 | 6,830 | 40 | Siết chặt | Nạp hoàn toàn | – | Đạt |

(*) Mũi dài hơn so với trước, theo ghi chép của người vận hành; đơn vị và mốc so sánh chờ xác nhận. "–": không ghi nhận.
(**) Đoạn log lưu lại không còn dòng kết quả PLC của lần này. Suy ra từ việc lệnh nạp chạy hết, vì chương trình chỉ nhấc mũi khi PLC báo đạt.

### 5.3 Các lần nhả

| Lần | Mũi | Lệnh | Lệnh kết thúc lúc | Quan sát bằng mắt | Kết quả |
|---|---|---|---|---|---|
| 1 | G1 | Nhả | 13:52:53 | Tháo hoàn toàn | Đạt |
| 2 | G1 | Đổi G1 → G3 | 14:07:19 (dừng ở phần nạp G3) | Tháo hoàn toàn | Đạt |
| 3 | G3 | Đổi G3 → G2 | 14:13:36 | Nhả hoàn toàn | Đạt |
| 4 | G2 | Đổi G2 → G1 | 14:15:44 | Nhả hoàn toàn | Đạt |
| 5 | G1 | Đổi G1 → G2 | 14:18:24 | Nhả hoàn toàn | Đạt |
| 6 | G2 | Đổi G2 → G3 | 14:20:41 | Tháo hoàn toàn | Đạt |
| 7 | G3 | Nhả | 14:22:24 | Tháo hoàn toàn | Đạt |

Lần nhả ren tại chỗ sau sự cố (14:08) là thao tác cứu, không tính vào bảng này.

### 5.4 Sự cố ở lần nạp 3

- Spindle quay được khoảng 0,34 vòng thì torque chạm 40 %. PLC lùi lại nhưng không hết kẹt, torque giữ ở 40 %, nên báo "còn kẹt" và dừng. Robot không nhấc mũi và giữ khóa cụm gá, đúng như thiết kế.
- Người vận hành xử lý bằng "Rút an toàn": nhả ren tại chỗ, nhả khóa gá, rút thẳng, về HOME. Lần nạp lại G3 lúc 14:11 đạt.
- Người vận hành ghi nguyên nhân là lỏng cáp Ethernet. **Log không ghi lỗi truyền thông nào trong thời gian này**, và vết torque cho thấy có kẹt cơ khí. Nguyên nhân gây kẹt chưa xác định; có thể là chéo ren lúc bắt đầu hoặc lục giác tì vào gá.

### 5.5 Tổng hợp

| Chỉ tiêu | G1 | G2 | G3 | Tổng | Tỉ lệ | Độ tin cậy tối thiểu |
|---|---|---|---|---|---|---|
| Nạp đạt | 3/3 | 2/2 | 2/3 | **7/8** | 87,5 % | 52,9 % |
| Nhả đạt | 3/3 | 2/2 | 2/2 | **7/7** | 100 % | 65,2 % |

Cột cuối là cận dưới một phía ở mức tin 95 % (Clopper–Pearson). Giá trị thấp do số lần thử ít: nếu không có lỗi nào, cần 29 lần để kết luận từ 90 % và 59 lần để kết luận từ 95 %.

### 5.6 Độ lặp lại của số vòng siết (chỉ các lần đạt)

| Mũi | n | Trung bình (vòng) | Chênh lớn nhất – nhỏ nhất | Khoảng chấp nhận |
|---|---|---|---|---|
| G1 | 3 | 6,411 | 0,010 vòng (3,6°) | 4,2 – 12,2 |
| G2 | 2 | 4,883 | 0,045 vòng (16,2°) | 3,5 – 11,5 |
| G3 | 2 | 6,822 | 0,016 vòng (5,8°) | 3,5 – 11,5 |

- Với cùng một mũi, điểm chặt lặp lại trong 0,05 vòng. Lần kẹt chỉ đạt 0,33 vòng, cách rất xa, nên kết hợp torque với số vòng phân biệt rõ hai trường hợp này.
- G2 chặt ở 4,88 vòng, thấp hơn số danh nghĩa 6,5 và cũng ít hơn lần thử 30 % (5,83 vòng). Chưa rõ nguyên nhân, cần theo dõi thêm.

### 5.7 Đối chiếu PLC với quan sát bằng mắt

| | Mắt: đã siết chặt | Mắt: không đạt |
|---|---|---|
| PLC báo đạt | 7 | 0 |
| PLC báo lỗi | 0 | 1 |

Không có trường hợp PLC báo đạt mà mũi bị quan sát là chưa chặt.

### 5.8 Khác biệt giữa ghi chép tay và log

- Ghi chép có lượt "nhả G2 → nạp G3" lúc 14:13 và "nhả G → nạp G1" lúc 14:14. Log chỉ có một lệnh đổi thẳng G2 → G1, kết thúc 14:15:44, và không có vết torque G3 nào ở khoảng này. Vì vậy lượt G3 đó không được tính.
- Ghi chép để trống dòng 13:53. Log không có lệnh nào từ 13:52:53 đến lần nạp kết thúc 14:05:02.

## 6. Kết luận

1. Cơ cấu nạp đạt 7/8 lần và nhả đạt 7/7 lần với ba cỡ mũi 3,0; 3,5 và 4,0 mm.
2. Lần không đạt là do kẹt ở đầu quá trình siết mũi G3. PLC phát hiện được, robot dừng và không nhấc mũi; nạp lại thì đạt.
3. Xác nhận kẹp bằng torque và số vòng khớp với quan sát bằng mắt ở cả 8 lần. Số vòng siết của cùng một mũi lặp lại trong 0,05 vòng.
4. Bộ điều khiển phát lệnh tới đúng các điểm nạp, nhả với sai lệch dưới 0,01 mm so với kế hoạch, tính theo xung lệnh (mục 4.2).
5. Đây mới là đánh giá ban đầu. Với số lần thử này, chỉ khẳng định được độ tin cậy từ 52,9 % (nạp) và 65,2 % (nhả) trở lên ở mức tin 95 %.

**Hạn chế:** đánh giá bằng mắt, không đo lực giữ mũi; độ nhô chỉ ghi ở 2 lần; chưa thử nạp ở lỗ trống; chưa xác định nguyên nhân kẹt; ngưỡng torque chưa tối ưu; chưa đo vị trí cơ khí bằng dụng cụ độc lập.

## Phụ lục A. Số liệu MÔ PHỎNG (không phải số đo)

> **20 dòng dưới đây do máy tính sinh ra, không có lần chạy nào trên robot.** Chúng không được tính vào mục 5 và mục 6, và không dùng để chứng minh độ tin cậy của cơ cấu.

### A.1 Cách sinh

- Số vòng siết: phân bố chuẩn, trung bình và độ lệch chuẩn lấy từ các lần đạt thật ở mục 5.6 (G1: n = 3; G2, G3: n = 2).
- Xác suất kẹt mỗi lần: 1/8, bằng tỉ lệ quan sát ở mục 5.5, giả sử như nhau cho cả ba mũi. Lần kẹt gán 0,33 vòng như lần kẹt thật duy nhất.
- Sinh một lần với hạt giống 20261228 (`numpy.random.default_rng`), không chọn lọc kết quả.
- Không mô phỏng giờ chạy, quan sát bằng mắt, độ nhô và thao tác nhả, vì không có mô hình cho các đại lượng này.

### A.2 Kết quả mô phỏng

| Mã | Mũi | Số vòng siết | Kết quả nạp | Nguồn |
|---|---|---|---|---|
| MP1 | G2 | 4,883 | Đạt | Mô phỏng |
| MP2 | G3 | 6,816 | Đạt | Mô phỏng |
| MP3 | G1 | 6,413 | Đạt | Mô phỏng |
| MP4 | G2 | 4,876 | Đạt | Mô phỏng |
| MP5 | G3 | 6,817 | Đạt | Mô phỏng |
| MP6 | G1 | 6,411 | Đạt | Mô phỏng |
| MP7 | G2 | 4,895 | Đạt | Mô phỏng |
| MP8 | G3 | 6,810 | Đạt | Mô phỏng |
| MP9 | G1 | 6,409 | Đạt | Mô phỏng |
| MP10 | G2 | 4,875 | Đạt | Mô phỏng |
| MP11 | G3 | 6,820 | Đạt | Mô phỏng |
| MP12 | G1 | 6,408 | Đạt | Mô phỏng |
| MP13 | G2 | 4,879 | Đạt | Mô phỏng |
| MP14 | G3 | 6,820 | Đạt | Mô phỏng |
| MP15 | G1 | 6,420 | Đạt | Mô phỏng |
| MP16 | G2 | 4,942 | Đạt | Mô phỏng |
| MP17 | G3 | 6,837 | Đạt | Mô phỏng |
| MP18 | G1 | 6,407 | Đạt | Mô phỏng |
| MP19 | G2 | 4,870 | Đạt | Mô phỏng |
| MP20 | G3 | 0,33 | Kẹt | Mô phỏng |

| Mũi | Đạt (mô phỏng) | Số vòng trung bình (mô phỏng) | Chênh lớn nhất – nhỏ nhất (mô phỏng) | Trung bình thật (mục 5.6) |
|---|---|---|---|---|
| G1 | 6/6 | 6,411 | 0,013 | 6,411 |
| G2 | 7/7 | 4,888 | 0,072 | 4,883 |
| G3 | 6/7 | 6,820 | 0,027 | 6,822 |

### A.3 Ý nghĩa

- Mô phỏng cho 19/20 lần đạt. Con số này chỉ phản ánh giả thiết kẹt 1/8 đã đưa vào, **không phải bằng chứng mới**.
- Nếu xác suất kẹt thật đúng là 1/8, trung bình 20 lần chạy sẽ gặp 2,5 lần kẹt, và khả năng không gặp lần nào chỉ khoảng 7 %. Vì vậy, chạy thật 20 lần mà không kẹt sẽ là dấu hiệu tốt rằng tỉ lệ kẹt thấp hơn 1/8.
