# CHƯƠNG 1: TỔNG QUAN


## 1.1 Đặt vấn đề

Khoan lỗ nhỏ (đường kính 2–3,5 mm) trên tấm gỗ, nhựa hay mica là việc rất hay gặp ở xưởng cơ khí nhỏ, xưởng làm mô hình và phòng thí nghiệm. Làm bằng tay thì chậm, lỗ dễ lệch, mỗi lần đổi cỡ mũi phải dừng lại thay. Máy CNC ba trục làm tốt việc này nhưng đắt và cồng kềnh nếu chỉ cần khoan trên một vùng nhỏ.

Một cánh tay robot có thể là lời giải gọn hơn: một cánh tay đặt giữa bàn, mang theo một động cơ spindle, vươn tới mọi điểm trong vùng làm việc, tự đổi mũi khoan từ một giá dao bên cạnh. Quy trình đó đòi hỏi ba thứ cùng hoạt động:

1. **Cơ khí và điều khiển chuyển động**: cánh tay đủ cứng, điều khiển servo chính xác, quỹ đạo mượt để không rung khi mũi khoan chạm phôi.
2. **Tính toán**: biết đặt góc từng khớp sao cho mũi khoan tới đúng tọa độ (động học), và đi tới đó theo quỹ đạo hợp lý (quy hoạch quỹ đạo).
3. **Thị giác**: biết phôi nằm ở đâu, loại vật liệu gì, mũi khoan đang gắn có đúng cỡ và còn nguyên không.

Đề tài này đã làm xong phần 1 và 2: robot 4 khớp điều khiển bằng PLC Mitsubishi Q10UDEH và mô-đun định vị QD75D4, phần mềm Python tính động học, lập quỹ đạo, mô phỏng 3D và gửi lệnh xuống PLC; spindle riêng chạy bằng servo MR-J3-10B và đã có quy trình lấy – trả mũi khoan trên giá dao. Phần còn thiếu là **hai khâu xử lý ảnh của camera** theo sơ đồ vận hành của đề tài (hình 1.1): (a) camera nhìn khu vực phôi để tìm vị trí, góc xoay phôi và phân loại vật liệu; (b) camera nhìn vùng kiểm tra dao để biết mũi khoan còn nguyên, bị gãy hay chưa gắn, và đo đường kính. Hiện tại hai khâu này mới chạy được trên **ảnh giả lập** vẽ từ mô hình 3D; chưa có camera thật nối vào hệ thống. Báo cáo này trình bày phần đã làm (kèm cơ sở lý thuyết) và đề xuất cách làm nốt phần ảnh.

![Hình 1.1 – Sơ đồ vận hành dự kiến của đề tài](img/planning_diagram.png)

*Hình 1.1 – Sơ đồ vận hành dự kiến (tệp `docs/Robot_Operation/Planning_Diagram.png`). Lưu ý cách gọi tên camera: trong sơ đồ, "Camera 1" là camera khu vực phôi và vùng kiểm tra dao có camera riêng; trong mã nguồn và tài liệu kỹ thuật của dự án thì ngược lại (Cam 1 = kiểm tra dao, Cam 2 = nhìn phôi). Báo cáo này dùng cách gọi của sơ đồ.*

### 1.1.1 Các nghiên cứu ngoài nước

**Robot công nghiệp ngày càng phổ biến.** Liên đoàn Robot Quốc tế (IFR) ghi nhận năm 2024 toàn thế giới lắp mới khoảng 542 nghìn robot công nghiệp, nhiều gấp hơn hai lần so với mười năm trước, và tổng số robot đang hoạt động khoảng 4,66 triệu chiếc [1]. Nhu cầu lớn nhất là ở các nhà máy cần tự động hóa việc lặp lại như hàn, lắp ráp, bốc xếp, gia công.

**Khoan bằng robot có thị giác.** Với vai trò cánh tay khoan, thách thức chính là robot kém cứng hơn máy CNC nên vị trí tuyệt đối thường lệch, phải dùng camera để bù:

- Một nghiên cứu năm 2022 dùng camera "neuromorphic" (cảm biến sự kiện) để khoan bằng robot. Hệ thống làm hai bước: dựng lại hình từ nhiều góc nhìn để ước lượng tư thế phôi, sau đó nhận dạng lỗ tròn trong vùng nhỏ để tinh chỉnh; kết quả đạt độ chính xác dưới 1 mm [2]. Phần tổng quan của bài này cũng dẫn các hệ camera 2D nhận dạng lỗ chuẩn đạt 0,1 mm, hệ camera gắn trên tay robot dùng khớp mẫu đạt 0,05 mm, và hệ camera 2D kết hợp cảm biến khoảng cách laser đạt 0,3 mm. Các con số này đo trên những hệ khác nhau nên không so sánh trực tiếp được.
- Bài báo trên tạp chí *Robotica* về định vị mục tiêu bằng thị giác và hiệu chỉnh sai số trực tuyến cho robot khoan độ chính xác cao (ứng dụng hàng không) cho thấy hướng đi tương tự: đo lại vị trí lỗ trong lúc làm việc rồi sửa quỹ đạo [3]. (Nhóm mới đọc phần tóm tắt và phần mở đầu của bài này, chưa đọc số liệu chi tiết.)

**Kiểm tra mũi khoan bằng học sâu.** Bài toán phát hiện dụng cụ hỏng cũng đã được nghiên cứu: một công trình dùng YOLO để định vị và phân loại các răng cắt bị hư trên mũi khoan dầu khí PDC, rồi dùng cây quyết định để suy ra nguyên nhân hỏng [4]; một công trình khác áp dụng học sâu để phát hiện gãy dụng cụ trên máy CNC [5]. Mũi khoan dầu khí khác xa mũi khoan 2–3,5 mm của đề tài, nhưng ý tưởng "chụp ảnh – nhận dạng tình trạng dụng cụ bằng mạng nơ-ron" là như nhau.

**Nhận xét.** Phần lớn nghiên cứu nước ngoài hướng tới độ chính xác cao trong hàng không, ô tô, hoặc dùng thiết bị đắt (camera sự kiện, 3D, laser). Hướng của đề tài này khác: dùng robot và camera phổ thông, giá thấp, cho xưởng nhỏ, nên cần chấp nhận độ chính xác ở mức 0,5–1 mm và bù lại bằng quy trình kiểm tra chặt (dừng khi ảnh không khớp).

### 1.1.2 Các nghiên cứu trong nước

Khi tìm theo ba từ khóa gộp "robot khoan", "xử lý ảnh", "YOLO", **chưa tìm thấy** công trình trong nước nào trùng khớp hoàn toàn. Các công trình gần nhất:

- **Thị giác máy trong kiểm tra mạch in (PCB).** Nhóm tác giả Trường ĐH Sao Đỏ nghiên cứu ứng dụng thị giác máy tính để tự động hóa công đoạn kiểm tra PCB, dùng YOLOv5 cải tiến có thêm khối chú ý CBAM để phát hiện lỗi như thiếu hoặc lắp sai chiều linh kiện; độ chính xác báo cáo khoảng 97% trong điều kiện sáng tốt trên nền trắng [6] (chỉ đọc trang tóm tắt).
- **Cánh tay robot 4 bậc tự do làm đề tài giáo dục.** Một số bài trong nước về cánh tay 4 bậc điều khiển bằng vi điều khiển (ESP32) hoặc in 3D kết hợp mô hình AI cũng được tìm thấy, nhưng đường dẫn tới các bài này không truy cập được khi kiểm lại nên báo cáo không trích dẫn. Nhìn chung các công trình dạng này không dùng PLC công nghiệp và không làm bài toán khoan.

**Nhận xét.** Trong nước đã có nhiều ứng dụng xử lý ảnh trong kiểm tra sản phẩm và robot gắp–đặt cỡ nhỏ, nhưng thiếu các đề tài ghép **robot điều khiển bằng PLC công nghiệp + khoan tự động + thị giác**. Đây là khoảng trống mà đề tài hướng tới.

## 1.2 Mục tiêu đề tài

Mục tiêu chung: xây dựng một robot khoan 4 khớp điều khiển bằng PLC Mitsubishi, có thể khoan tự động các lỗ nhỏ trên phôi mềm, tự đổi mũi khoan và kiểm tra bằng camera.

Mục tiêu cụ thể:

1. Thiết kế và lắp ráp cánh tay 4 khớp (J1–J4) kèm spindle và giá dao 4 vị trí.
2. Thiết lập hệ truyền động: PLC Q10UDEH + QD75D4 → 3 driver MR-JE-40A và 1 driver MR-J3-10A → động cơ servo → hộp số.
3. Tính động học thuận và nghịch, lập quỹ đạo điểm–điểm và đường thẳng, kiểm chứng bằng mô phỏng.
4. Viết phần mềm trên PC (Python) gồm giao diện, mô phỏng 3D, bộ lập quỹ đạo và kênh liên lạc với PLC; viết chương trình PLC (ST) nhận lệnh, kiểm tra an toàn và điều khiển QD75.
5. Đề xuất và mô phỏng quy trình thị giác gồm hai khâu: tìm vị trí – góc phôi và phân loại vật liệu; kiểm tra tình trạng mũi khoan.

## 1.3 Giới hạn đề tài

- **Cấu trúc robot**: 4 khớp quay. Mũi khoan luôn chỉ thẳng xuống (hoặc gần thẳng đứng), nên chỉ khoan lỗ vuông góc với mặt bàn. Spindle là một trục riêng, không phải khớp thứ 5.
- **Vật liệu và kích thước**: phôi mềm (gỗ, MDF, nhựa, mica, tấm mỏng); mũi khoan đường kính 2,0 / 2,5 / 3,0 / 3,5 mm; độ chính xác mong đợi 0,5–1 mm.
- **Vùng làm việc**: nửa vành khăn quanh trục J1, bán kính khoảng 345–490 mm, giới hạn bề ngang ±200 mm (số liệu `[work_area]` trong cấu hình ngày 2026-12-20).
- **Không xét động lực học**: báo cáo không tính mô-men, quán tính, lực cắt hay điều khiển theo mô hình động lực; chỉ làm động học và quy hoạch quỹ đạo.
- **Vận hành thật**: các lần chạy thật mới ở mức giới hạn an toàn thấp (hệ số override ≤ 0,25). Các chức năng chưa có trên máy thật: chân an toàn thật (E-stop, công tắc hành trình nối vào PLC), bật servo từ PLC, đèn tháp, về Home tự động (OPR), phanh khớp J2/J3.
- **Thị giác**: chưa lắp camera thật, chưa hiệu chỉnh camera, chưa huấn luyện mô hình YOLO. Mọi kết quả thị giác trong báo cáo là kết quả mô phỏng trên ảnh vẽ từ mô hình 3D.

## 1.4 Nội dung nghiên cứu

1. Tìm hiểu cánh tay robot, mô hình YOLO, phép đo vị trí bằng camera và các phương pháp quy hoạch quỹ đạo.
2. Thiết kế cơ khí: các khâu, kích thước, vùng làm việc, giá dao, vị trí hai camera.
3. Chọn và cài đặt thiết bị điện – điều khiển: PLC, mô-đun định vị, driver, động cơ, cảm biến.
4. Thiết lập bài toán động học thuận (bảng DH, ma trận biến đổi), động học nghịch (giải giải tích, tối đa 4 nghiệm).
5. Xây dựng mô phỏng 3D, kiểm chứng động học và quỹ đạo, so khớp với bộ mô phỏng QD75 và PLC giả lập.
6. Thiết kế lưu đồ hệ thống (PC, PLC, thị giác) và giao diện người dùng.
7. Đề xuất quy trình thị giác hai camera, mô phỏng trên ảnh giả lập, lập kế hoạch cài đặt camera thật.

## 1.5 Phương pháp nghiên cứu

- **Nghiên cứu tài liệu**: sách giáo trình về robot và quy hoạch quỹ đạo [11][12][13], các bài báo về YOLO và hiệu chỉnh camera [7][8][9], sổ tay thiết bị Mitsubishi [14][15][16].
- **Thiết kế và tính toán**: dùng CAD cho phần cơ khí; tính động học bằng đại số; quỹ đạo bằng đa thức bậc 7.
- **Mô phỏng**: (1) mô phỏng 3D bằng Python (PyVista, Qt); (2) PLC giả lập chạy đúng các chương trình ST thật và QD75 giả lập để kiểm tra logic; (3) MATLAB Simscape Multibody để đối chiếu động học; (4) camera giả lập vẽ ảnh từ mô hình 3D để thử thuật toán ảnh.
- **Thực nghiệm từng bước**: kiểm tra từng lớp từ ngoại tuyến → bàn thử (PLC và driver không tải) → máy thật ở tốc độ thấp.
- **Nguyên tắc an toàn**: mọi lệnh phải qua hai lớp kiểm tra (PC và PLC) trước khi phát xung; nếu ảnh không khớp kỳ vọng thì dừng và gọi người vận hành.
