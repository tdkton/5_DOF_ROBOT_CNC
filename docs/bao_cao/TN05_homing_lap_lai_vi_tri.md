# TN05 – Homing và độ lặp lại vị trí khoan của các trục servo

2026-12-28 · Nguồn: log chạy máy thật ngày 26 và 28/12/2026 (`PC_Code/thi_nghiem/real_runs.log`), vị trí đọc từ PLC (`PC_Code/calibration/results/*.json`), `PC_Code/config.ini`, `PC_Code/config.yaml` · Trạng thái: **số liệu ở mục 4 là số liệu thật, đo bằng xung lệnh; độ lặp lại cơ khí (mục 6) chưa đo**.

## 1. Mục đích

1. Kiểm tra robot có về đúng gốc (HOME) sau mỗi chu trình không.
2. Đánh giá độ lặp lại khi bốn trục servo đi nhiều lần tới cùng một điểm làm việc.
3. Đánh giá việc dừng đúng vị trí trong các lần khoan thật.

## 2. Đối tượng

| Khớp | Trục QD75D4 | Driver | Tỉ số truyền | Góc khớp mỗi xung | Dịch chuyển mũi mỗi xung (*) |
|---|---|---|---|---|---|
| J1 | Axis 2 | MR-JE-40A | 1:120 | 0,00030° | 0,0024 mm |
| J2 | Axis 1 | MR-JE-40A | 1:100 | 0,00036° | 0,0027 mm |
| J3 | Axis 4 | MR-JE-40A | 1:100 | 0,00036° | 0,0020 mm |
| J4 | Axis 3 | MR-J3-10A | 1:20 | 0,00180° | 0,0068 mm |

(*) Tính bằng động học thuận tại điểm W3 của lỗ G1 (X 447,01; Y −76,5; Z 107 mm). Driver đặt 10 000 xung cho một vòng motor.

J4 có độ phân giải thô nhất, nên ảnh hưởng nhiều nhất tới vị trí mũi trên mỗi xung.

## 3. Phương pháp

### 3.1 Cách xác lập gốc hiện tại

Máy **chưa có homing tự động (OPR)**: cảm biến DOG chưa được dùng. Gốc được xác lập như sau:

1. Người vận hành đưa bốn khớp về tư thế gốc.
2. Người vận hành xác nhận gốc trên máy tính. PLC chỉ chấp nhận khi vị trí lệnh của các trục gần 0 (dung sai 50 xung), rồi mới cho chạy quỹ đạo.
3. Kết thúc chu trình, robot chạy về gốc và chương trình so vị trí đọc từ PLC với vị trí gốc.

Sau khi cấp điện, bộ đếm vị trí bằng 0 ở **bất kỳ tư thế nào**. Vì vậy PLC không tự phát hiện được gốc sai; độ đúng của gốc phụ thuộc vào người vận hành.

### 3.2 Đại lượng đo

- Vị trí lấy từ **xung lệnh** của QD75D4 (Md.20), đổi sang tọa độ mũi bằng động học thuận.
- Sau mỗi chuyển động, chương trình so xung cuối với kế hoạch và báo lỗi nếu có trục lệch quá 2 xung.
- Chỉ xét các điểm không bị người vận hành nhích tay.

## 4. Kết quả

### 4.1 Về gốc

| Loại chu trình | Số lần về gốc | Cách kiểm | Kết quả |
|---|---|---|---|
| Hiệu chỉnh nạp, nhả mũi | 31 | Đọc vị trí ở gốc | **Lệch 0 xung ở cả 31 lần** |
| Nạp, nhả, đổi mũi | 7 | Giới hạn 2 xung | Đạt 7/7 |
| Khoan | 2 | Giới hạn 2 xung | Đạt 2/2 |
| Rút an toàn rồi về gốc | 2 | Giới hạn 2 xung | Đạt 2/2 |
| **Tổng** | **42** | | **42/42 đạt** |

Bảng chỉ gồm các chu trình chạy hết. Các lần bị dừng giữa chừng không về gốc nên không được tính.

### 4.2 Đi lặp lại tới cùng một điểm

Mỗi dòng là một điểm đích được đi tới nhiều lần. W3 là điểm ép xuống lỗ gá, W4 là điểm nhấc lên.

| Lỗ | Điểm đích X; Y (mm) | Ngày | Số lần tới W3 | Lệch lớn nhất W3 (mm) | Số lần tới W4 | Lệch lớn nhất W4 (mm) |
|---|---|---|---|---|---|---|
| G1 | 450,00; −76,5 | 26/12 | 9 | 0,0026 | 9 | 0,0009 |
| G1 | 447,01; −76,5 | 26 và 28/12 | 4 | 0,0015 | 4 | 0,0015 |
| G2 | 450,00; −26,5 | 26/12 | 3 | 0,0022 | 3 | 0,0013 |
| G2 | 447,00; −27,0 | 28/12 | 3 | 0,0035 | 3 | 0,0063 |

"Lệch" là khoảng cách không gian giữa điểm kế hoạch và điểm đọc được, chủ yếu do làm tròn về số xung nguyên. Ở ba dòng cuối, số xung đọc được **giống hệt nhau ở mọi lần** của từng điểm.

### 4.3 Khoan thật

| Thời điểm (kết thúc) | Số lỗ | Số bước | Override | Kết quả |
|---|---|---|---|---|
| 26/12/2026 19:58 | 5 | 106 | 0,35 | Chạy hết, về gốc |
| 26/12/2026 20:27 | 7 | 114 | 0,35 | Chạy hết, về gốc |

Cả 12 lỗ đều được khoan mà không có chuyển động nào bị báo lệch quá 2 xung. Nếu cả bốn trục cùng lệch 2 xung theo hướng xấu nhất, mũi lệch khoảng 0,03 mm (tính tại điểm W3 của G1). Đường kính và vị trí 12 lỗ trên phôi **chưa được đo**.

Một lần khoan khác (20:13) do người vận hành hủy ở bước đầu, khi robot còn ở gốc.

## 5. Nhận xét

1. Bộ điều khiển phát đúng số xung: về gốc lệch 0 xung ở 31 lần đọc trực tiếp, và tới các điểm lặp lại với sai lệch dưới 0,01 mm.
2. Các số này là **độ lặp lại của lệnh**, không phải của đầu mũi. Xung lệnh không cho biết độ rơ hộp số, độ võng tay máy, sai số bám của servo hay sai lệch của gốc.
3. Có dấu hiệu gián tiếp về độ lặp lại cơ khí: sau khi hiệu chỉnh, robot vào lại lỗ G1 nhiều lần trong hai ngày mà không cần nhích tay. Tuy nhiên, lỗ gá có khe hở nên không suy ra được con số mm.
4. **Lặp lại tốt không có nghĩa là đúng tuyệt đối.** So với tọa độ danh nghĩa, tâm lỗ phải bù (−2,99; 0) mm ở G1, (−3,0; −0,5) mm ở G2 và (−1,6; −0,9) mm ở G3. Phần lệch này gồm cả sai số đặt gá, sai số gốc và sai số hình học.

## 6. Phần cần đo để kết luận về cơ khí

| Phép đo | Cách làm | Kết quả |
|---|---|---|
| Lặp lại tại điểm khoan | Đồng hồ so 0,01 mm đặt ở điểm khoan; từ HOME đi tới, đọc số, về HOME; 10 lần cho mỗi phương X, Y, Z | Chưa đo |
| Lặp lại của gốc | Tắt điện, đưa về gốc, xác nhận lại, đi tới đồng hồ so; 5 lần | Chưa đo |
| Vị trí lỗ khoan | Khoan 10 lỗ, đo khoảng cách tâm lỗ bằng thước kẹp, so với bản vẽ | Chưa đo |

Độ lặp lại tính theo ISO 9283: RP = l̄ + 3·S, trong đó l̄ là khoảng cách trung bình từ các điểm đo tới tâm của chúng, S là độ lệch chuẩn của khoảng cách đó.

## 7. Kết luận

1. Robot về đúng gốc theo xung lệnh ở 42/42 chu trình chạy hết.
2. Độ lặp lại của lệnh tại các điểm làm việc tốt hơn 0,01 mm.
3. Chưa kết luận được độ lặp lại thực của mũi khoan; cần phép đo ở mục 6.
4. Gốc đang phụ thuộc vào người vận hành. Nên bổ sung homing tự động bằng cảm biến DOG để gốc giống nhau sau mỗi lần cấp điện.
