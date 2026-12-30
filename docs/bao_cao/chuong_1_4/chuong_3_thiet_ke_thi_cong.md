# CHƯƠNG 3: THIẾT KẾ VÀ THI CÔNG MÔ HÌNH

## 3.1 Tổng quan hệ thống

Hệ thống chia thành bốn khối, nối với nhau như hình 3.1:

![Hình 3.1 – Sơ đồ khối hệ thống](img/hinh_khoi_he_thong.png)

*Hình 3.1 – Các khối của hệ thống. Khối thị giác vẽ màu vàng vì mới ở mức đề xuất/mô phỏng.*

**Khối thị giác (đề xuất, chưa lắp thật).** Hai camera USB: một camera nhìn xuống khu vực phôi, một camera nhìn mũi khoan tại vùng kiểm tra dao. Ảnh gửi về PC để tìm vị trí phôi, phân loại vật liệu và kiểm tra mũi khoan. Trong mô phỏng, ảnh được vẽ từ mô hình 3D.

**Khối xử lý trung tâm – PC.** Máy tính Windows chạy phần mềm Python: giao diện, mô phỏng 3D, động học, quy hoạch quỹ đạo, kiểm tra giới hạn, đổi góc thành xung, chia nhỏ thành các đoạn khoảng 50 ms và gửi xuống PLC. PC **không** phát xung và **không** đảm bảo an toàn thời gian thực; đó là việc của PLC.

**Khối điều khiển – PLC.** PLC Q10UDEH chạy 8 chương trình ST: đọc trạng thái, kiểm tra an toàn phần cứng và nhịp tim từ PC, nhận lệnh (từ chối kèm mã lý do nếu không hợp lệ), chép bảng quỹ đạo vào bộ đệm của mô-đun định vị QD75D4, bắt đầu/dừng chuyển động, chốt lỗi. Mô-đun QD75D4 nội suy 4 trục và phát xung. Một mô-đun QD75MH4 riêng, nối SSCNET, điều khiển servo spindle.

**Khối chấp hành.** Driver servo nhận xung, quay động cơ; hộp số giảm tốc truyền chuyển động tới khớp. Lưu ý đặc biệt: **thứ tự trục QD75 không trùng thứ tự khớp**:

| Khớp | Trục QD75 | Driver | Tỉ số giảm tốc |
|---|---|---|---|
| J1 (xoay đế) | Axis 2 | MR-JE-40A | 1:120 |
| J2 (vai) | Axis 1 | MR-JE-40A | 1:100 |
| J3 (khuỷu) | Axis 4 | MR-JE-40A | 1:100 |
| J4 (cổ tay) | Axis 3 | MR-J3-10A | 1:20 |

Phần mềm PC luôn tính theo thứ tự khớp và chỉ đảo sang thứ tự trục ở bước đọc/ghi PLC.

Giao tiếp PC ↔ PLC bằng giao thức MC (khung 3E, TCP) qua Ethernet, địa chỉ PLC `192.168.250.52`, cổng 5010. Chỉ **một** kết nối MC tại một thời điểm nên phần mềm theo dõi GX Works2, giao diện và chương trình chạy lệnh không được mở cùng lúc.

## 3.2 Thiết kế mô hình

### 3.2.1 Kích thước và cách chọn hệ tọa độ

Robot 4 khớp quay nối tiếp, ba trục J2–J3–J4 song song. Kích thước DH hiện dùng (đo trên mô hình CAD, ghi trong `config.ini`):

| Ký hiệu | Ý nghĩa | Giá trị (mm) |
|---|---|---|
| $d_1$ | Chiều cao từ đáy đế tới trục vai J2 | 283,66 |
| $a_1$ | Lệch hướng kính từ trục J1 tới trục J2 | 39,86 |
| $a_2$ | Từ J2 tới J3 (cánh tay trên) | 329,85 |
| $d_2$ | Lệch ngang của mặt phẳng tay so với trục J1 | −125,77 |
| $a_3$ | Từ J3 tới J4 (cẳng tay) | 119,96 |
| $d_{tool}$ | Từ J4 tới mặt kẹp ER11 (điểm EEF) | 217,27 |

Hai chú ý: (1) EEF hiện đặt ở **mặt đầu kẹp ER11**, mũi khoan thật nhô ra ngoài điểm này một đoạn **chưa đo**; trước khi khoan thật phải cộng chiều dài mũi vào $d_{tool}$. (2) Giá trị $d_2$ và $d_{tool}$ đổi ngày 2026-12-16 khi chuyển từ mô hình CAD cũ (ROBOT_3) sang mô hình đang dùng (ROBOT_2).

### 3.2.2 Các khâu

Mô hình CAD gồm các thành phần chính (tên trong tệp lắp ráp):

| Khâu | Tên trong CAD | Mô tả (theo ghi chép dự án và mô hình CAD cũ) |
|---|---|---|
| Khâu đế – J1 | BASE, bottom | Phần cố định, có vòng bi xoay; động cơ J1 treo dưới tấm đế. Chân đế bằng nhôm định hình. Bàn làm việc 800×600 mm trong CAD chỉ để hiển thị; mô phỏng dùng bàn 2000×2000 mm. |
| Khâu 1 – J2 (vai) | LINK1 | Cụm khớp vai: động cơ servo nằm ngang, khớp nối và bộ giảm tốc (Harmonic, mã chính xác chưa xác nhận). |
| Khâu 2 – J3 (khuỷu) | LINK2 | Cánh tay trên $a_2=329{,}85$ mm, có rãnh đai: động cơ J3 đặt gần vai, truyền bằng đai tới khuỷu (suy luận từ hình CAD). |
| Khâu 3 – J4 (cổ tay) | LINK3, hg-kr13_ | Cẳng tay $a_3=119{,}96$ mm; động cơ J4 gắn trên khâu này. |
| Khâu 4 – dụng cụ | LINK4, spindel, ER11 Collect | Đĩa cổ tay mang spindle và đầu kẹp ER11. J4 có bộ truyền bánh răng vuông góc; khâu 4 phần nhựa mềm nên được giới hạn tốc độ chặt nhất. |
| Giá dao | Assem_Ga_Dao_4c | 4 ổ giữ mũi khoan, mỗi ổ 45 × 53,3 × 120,5 mm, bước 50 mm theo trục Y, tâm cụm đặt ở $(450,0)$; miệng ổ cao 130 mm theo đo thực ngày 2026-12-20 (mô hình dùng 120,5 mm). |

Các hình 3.2a–3.2e dưới đây là ảnh từng khâu chụp từ **mô hình CAD thế hệ trước** (ROBOT_3, các nhãn như "hg-kr43" hay "HTNC 800W–1500W" thuộc mô hình đó); hình dáng các khâu giống mô hình đang dùng nhưng kích thước $d_2$, $d_{tool}$ đã đổi (xem 3.2.1). Phần tô màu là khâu đang nói tới, phần mờ là phần còn lại của robot.

![Hình 3.2a – Khâu đế (BASE)](img/hinh_khau_0.png)
*Hình 3.2a – Khâu đế: đế nhôm định hình mang vòng bi xoay của J1.*

![Hình 3.2b – Khâu 1](img/hinh_khau_1.png)
*Hình 3.2b – Khâu 1 (vai, J2): tấm nối với đế, bát gá động cơ, servo và bộ giảm tốc Harmonic.*

![Hình 3.2c – Khâu 2](img/hinh_khau_2.png)
*Hình 3.2c – Khâu 2 (tay trên, J3): tấm tay trên có động cơ đặt thấp, truyền lên khuỷu.*

![Hình 3.2d – Khâu 3](img/hinh_khau_3.png)
*Hình 3.2d – Khâu 3 (cẳng tay, J4).*

![Hình 3.2e – Khâu 4](img/hinh_khau_4.png)
*Hình 3.2e – Khâu 4 (cổ tay): giá kẹp spindle và spindle (mô hình CAD cũ).*


![Hình 3.2 – Robot ở vị trí Home trong giao diện mô phỏng](img/gui_mo_phong_3d_home.png)

*Hình 3.2 – Robot ở tư thế Home (mọi khớp 0°): cánh tay trên đứng thẳng, cẳng tay nằm ngang, mũi dụng cụ chỉ xuống. G1…G4 là bốn ổ của giá dao, V1…V4 là bốn đỉnh vùng khoan.*

![Hình 3.3 – Mô phỏng một chu kỳ khoan có thay mũi](img/sim3d_at_0.35.png)

*Hình 3.3 – Cảnh mô phỏng toàn quy trình (khung 35%): ở giữa là robot đang khoan lỗ đầu tiên của nhóm mũi G1; bên phải là hình giả lập của camera nhìn vùng khoan (trên) và camera nhìn giá dao (dưới). Chú ý: trong phần mềm gọi camera vùng khoan là "CAMERA 2" và camera giá dao là "CAMERA 1", ngược với sơ đồ vận hành.*

![Hình 3.4 – Robot thật và giao diện điều khiển](img/anh_may_that_gui.png)

*Hình 3.4 – Ảnh chụp robot thật cạnh màn hình giao diện điều khiển.*

### 3.2.3 Vùng làm việc

Khi mũi khoan chỉ thẳng xuống, vùng với tới (qua mọi giới hạn mềm) tính bằng chính bộ IK của dự án được vẽ ở hình 3.5. Vùng khoan thực tế là nửa vành khăn $r\in[345,490]$ mm, $y\ge200$ mm, cắt thêm $|x|\le200$ mm; vành trong bị giới hạn bởi khả năng gập khuỷu mà không để spindle chạm cánh tay trên, vành ngoài là tầm với tối đa.

![Hình 3.5 – Không gian làm việc khi mũi dao chỉ xuống](img/hinh_khong_gian_lam_viec.png)

*Hình 3.5 – Điểm tới được (xanh) trên mặt phẳng $z=100$ mm (trái) và mặt cắt đứng (phải), vẽ bằng IK + giới hạn mềm hiện hành. Đường nét đứt đỏ là biên vùng khoan 345…490 mm.*

![Hình 3.6 – Giới hạn vành ngoài](img/gioi_han_vanh_ngoai.png)

*Hình 3.6 – Mép ngoài vùng khoan (z = 130 mm): tới được $r=496$ mm khi $q_3=72^\circ$, gần như duỗi thẳng; vì vậy chọn vành ngoài 490 mm. (Hình do dự án tạo, chú thích bằng tiếng Việt không dấu.)*

![Hình 3.7 – Giới hạn vành trong](img/gioi_han_vanh_trong.png)

*Hình 3.7 – Mép trong: càng gần trục J1 thì $q_3$ càng âm, spindle ép sát cánh tay trên. Khoảng cách tối thiểu K2–K4 ≥ 20 mm cho phép tới $r=346$ mm; ở $r=330$ mm chỉ còn 14,9 mm (chặn) và $r=300$ mm là xuyên vào nhau.*

### 3.2.4 Các góc nhìn của mô hình mô phỏng

Các hình dưới đây chụp trực tiếp từ phần mềm mô phỏng 3D của đề tài (mô hình CAD đang dùng, ROBOT_2), bằng cách đặt góc nhìn như khối lập phương định hướng ở góc phải ảnh. Tất cả ở chế độ mô phỏng, không kết nối PLC. Nhãn trong khối lập phương cho biết hướng nhìn: TRƯỚC, SAU, TRÁI, PHẢI, TRÊN.

Hình 3.13 là toàn bộ hệ thống ở tư thế Home gồm cánh tay, giá dao 4 ổ (G1–G4), vùng khoan (khối xanh lá, V1–V4), cột camera nhìn vùng khoan và cột camera kiểm tra mũi khoan cùng vùng nhìn của chúng (hình chóp xanh).

![Hình 3.13 – Toàn hệ thống ở tư thế Home](img/mp_hethong_home.png)
*Hình 3.13 – Mô hình 3D toàn hệ thống (tư thế Home): a) góc nhìn từ phải; b) góc nhìn từ trái.*

![Hình 3.14 – Toàn hệ thống ở tư thế làm việc](img/mp_hethong_lamviec.png)
*Hình 3.14 – Toàn hệ thống khi robot ở tư thế làm việc $q^{real}=(30^\circ,-50^\circ,30^\circ,35^\circ)$: a) góc nhìn từ phải; b) góc nhìn từ trái.*

Hình 3.15 đến 3.17 chỉ giữ lại cánh tay (ẩn giá dao, camera, vùng khoan) để thấy rõ cấu trúc từng khâu ở tư thế Home, theo bốn hướng nhìn: trước, trên, phải và sau; hình 3.16 thêm hướng trái và ba góc phối cảnh, hình 3.17 là tư thế làm việc.

![Hình 3.15 – Cánh tay ở tư thế Home, bốn hướng nhìn](img/mp_robot_home_4.png)
*Hình 3.15 – Cánh tay ở tư thế Home: a) nhìn từ trước; b) nhìn từ trên xuống; c) nhìn từ phải; d) nhìn từ sau.*

![Hình 3.16 – Cánh tay ở tư thế Home, các góc phối cảnh](img/mp_robot_home_iso.png)
*Hình 3.16 – Cánh tay ở tư thế Home: a) nhìn từ trái; b) phối cảnh từ phải; c) phối cảnh từ trái; d) phối cảnh từ trước.*

![Hình 3.17 – Cánh tay ở tư thế làm việc](img/mp_robot_lamviec_4.png)
*Hình 3.17 – Cánh tay ở tư thế làm việc $(30^\circ,-50^\circ,30^\circ,35^\circ)$: a) nhìn từ trước; b) nhìn từ trên xuống; c) nhìn từ phải; d) nhìn từ sau.*

Hình 3.18 bật thêm hệ trục tọa độ từng khớp và các đoạn $d_1,a_1,d_2,a_2,a_3,d_{tool}$ của bảng DH (các khâu được làm mờ), dùng làm cầu nối sang chương 4.

![Hình 3.18 – Hệ trục khớp và độ dài các khâu](img/mp_khop_lamviec.png)
*Hình 3.18 – Hệ trục khớp và độ dài các khâu ở tư thế làm việc: a) phối cảnh từ phải; b) phối cảnh từ trái; c) nhìn từ phải; d) nhìn từ trước.*

Toàn bộ 42 ảnh gốc (9 hướng nhìn × 2 tư thế × 2 chế độ hiển thị, cộng ảnh hệ trục) nằm trong thư mục `img_mophong/`.

## 3.3 Lựa chọn thiết bị

Sơ đồ thiết bị của đề tài (hình 3.8). Sơ đồ này **chưa có khối động cơ spindle** (servo MR-J3-10B trên QD75MH4), bản cập nhật sẽ bổ sung sau.

![Hình 3.8 – Sơ đồ thiết bị](img/so_do_thiet_bi.png)

*Hình 3.8 – Sơ đồ thiết bị: giá PLC (nguồn Q62P, CPU, QJ71C24N, QD75D4, QX42P, QY82P), 4 driver servo và robot có cảm biến PM-L25. Nhãn "QD10UDEH" trên hình có vẻ là lỗi đánh máy của "Q10UDEH" (tên dùng trong tài liệu và chương trình); vai trò của mô-đun QJ71C24N (truyền thông nối tiếp) chưa được ghi trong dự án nên không mô tả ở đây.*

![Hình 3.9 – Tủ điện](img/anh_tu_dien.jpg)

*Hình 3.9 – Ảnh tủ điện thực tế: giá PLC, nguồn 24 V, áp-tô-mát Chint và các driver servo.*

Bảng dưới liệt kê từng thiết bị, chức năng và thiết lập **trong dự án này**. Cột "tình trạng" cho biết thông tin đã đọc từ cấu hình/ảnh hay còn chờ xác nhận.

| # | Thiết bị | Chức năng | Thiết lập / ghi chú trong dự án | Tình trạng |
|---|---|---|---|---|
| 1 | Nguồn Q62P | Cấp nguồn cho giá PLC | Thấy trên sơ đồ | Thông số chưa ghi |
| 2 | PLC Q10UDEH | Chạy 8 chương trình ST, giữ an toàn, nhận lệnh từ PC | Ethernet tích hợp: IP 192.168.250.52, cổng MC 5010 (nhập 1392 thập lục), tick "Enable online change"; thứ tự quét P_IN → P_SAFE → P_CMD → P_TRAJ → P_MANUAL → P_FAULT → P_OUT → P_SPINDL | Đã đọc từ tài liệu; chạy thật |
| 3 | QD75D4 (I/O 0A0) | Định vị 4 trục, ngõ ra xung vi sai | Đơn vị xung; tỉ số điện tử $AP/(AL\cdot AM)=1$ (Pr.2 = Pr.3 = 10000, Pr.4 = 1); phát xung kiểu xung/dấu logic âm; nội suy 4 trục theo trục chuẩn (Pr.20 = 1); thời gian tăng/giảm tốc 1000 ms; tốc độ giới hạn từng trục (bậc D) 131250 / 210000 / 18000 / 175000 xung/s cho Axis 1…4 | Đọc từ tệp .gxw và ảnh GX; hành vi bậc D trên máy **chưa kiểm chứng** |
| 4 | QD75MH4 (I/O 020) | Điều khiển servo spindle qua SSCNET | Trục 1: AP = 262144, AL = 10000, 10000 đơn vị = 1 vòng (đã đo); giới hạn tốc độ 500000 đơn vị/s (3000 vòng/phút); tăng/giảm tốc 1000 ms | Đã đo 1 vòng; các tham số còn lại đọc từ GX |
| 5 | QX42P / QY82P | Mô-đun vào / ra số | Có trên sơ đồ; **bảng địa chỉ X/Y thật chưa nhập** (`IO_MAP` rỗng) | Chưa nối chân an toàn |
| 6 | QJ71C24N | Mô-đun truyền thông nối tiếp | Xuất hiện trên sơ đồ, vai trò chưa ghi | Không xác nhận |
| 7 | Driver MR-JE-40A ×3 (J1, J2, J3) | Nhận xung, điều khiển động cơ 400 W | Số xung lệnh/vòng PA05 = 10000 (đã quyết định; đọc được ở driver J1); dạng xung "xung + dấu", logic âm; ngưỡng mô-men PA11/PA12 15% (J1) | Mới đọc đầy đủ driver J1; driver còn lại **chưa xác nhận** |
| 8 | Driver MR-J3-10A (J4) | Nhận xung, điều khiển động cơ 100 W (HF-KP13) | Chưa rõ là bản 10A (nhận xung) hay 10B (SSCNET, không nhận xung) | **Chưa xác nhận** |
| 9 | Động cơ servo HG-K (400 W) ×3 và HF-KP13 (100 W) | Dẫn động J1–J3 và J4 | Mô hình CAD ghi HG-KR; độ phân giải encoder đọc được 131072 xung/vòng trên một động cơ | HG-KR có tương thích MR-JE không: **chưa xác nhận** |
| 10 | Hộp số giảm tốc | Giảm tốc tới khớp | 1:120 (J1), 1:100 (J2, J3), 1:20 (J4); chưa đo thực tế | Giá trị thiết kế |
| 11 | Servo MR-J3-10B + động cơ spindle | Quay mũi khoan; nạp/nhả mũi bằng quay thuận/ngược | Giao tiếp SSCNET qua QD75MH4; phanh 24 V cấp thường trực; tốc độ khoan theo đường kính: Ø2,0→3000, Ø2,5→2700, Ø3,0→2400, Ø3,5→2100 vòng/phút (giá trị khởi đầu) | Đã chạy thử; bảng tốc độ chưa kiểm theo biển tên động cơ |
| 12 | Cảm biến quang PM-L25 ×4 | Phát hiện vị trí Home từng khớp | Có trên sơ đồ | **Chưa nối vào chương trình PLC** (chưa có OPR về Home tự động) |
| 13 | Áp-tô-mát Chint | Bảo vệ mạch nguồn | Thấy trong tủ điện | Thông số chưa ghi |
| 14 | Nguồn 24 VDC | Cấp nguồn điều khiển, phanh | Thấy trong tủ điện | Model chưa ghi |
| 15 | Kẹp ER11 + giá dao 4 ổ | Giữ mũi khoan, lưu trữ mũi | Lấy/trả mũi bằng vặn ren (quay thuận 5 vòng ở 20 vòng/phút để nạp, quay ngược 6 vòng để nhả) | Chạy mô phỏng; chạy thật đang hiệu chỉnh |
| 16 | Camera USB ×2 | Xem phôi, kiểm tra mũi khoan | Mô phỏng giả định loại webcam phổ thông, ảnh 1280×918, góc nhìn 60° × 45° | **Chưa mua/lắp**; thông số là giả định |
| 17 | PC Windows | Chạy phần mềm Python, GUI | Cổng Ethernet cùng dải 192.168.250.x | — |

### 3.3.1 Mô-đun định vị QD75D4 và thông số đã cài

QD75D4 nhận từ PLC bảng đoạn (đích 4 trục và tốc độ), nội suy tuyến tính rồi phát xung "xung + dấu" vi sai tới driver. Hình 3.10 là ảnh chụp cấu hình từ GX Works2 (ảnh lưu trong thư mục phần cứng, chưa ghi ngày; ảnh `qd75_pr_2026-11-30` cùng nội dung có ghi ngày 2026-11-30). Cột "Axis #n" là **trục QD75**, không phải số khớp: Axis 1 = J2, Axis 2 = J1, Axis 3 = J4, Axis 4 = J3.

![Hình 3.10 – Tham số QD75D4](img/cau_hinh_qd75d4.png)
*Hình 3.10 – Tham số cơ bản của QD75D4 (GX Works2).*

| Tham số đọc trên ảnh | Axis 1 (J2) | Axis 2 (J1) | Axis 3 (J4) | Axis 4 (J3) |
|---|---|---|---|---|
| Đơn vị / xung mỗi vòng / lượng dịch mỗi vòng / hệ số | pulse / 10000 / 10000 / ×1 | như Axis 1 | như Axis 1 | như Axis 1 |
| Kiểu xuất xung | PULSE/SIGN | như Axis 1 | như Axis 1 | như Axis 1 |
| Chiều quay (Pr.5) | 1: tăng giá trị khi xuất xung ngược | 1 | 0: xuất xung thuận | 0 |
| Giới hạn tốc độ (Pr.8), xung/s | 131250 | 210000 | 18000 | 175000 |
| Thời gian tăng / giảm tốc | 1000 ms | 1000 ms | 1000 ms | 1000 ms |
| Giới hạn hành trình mềm trên / dưới, xung | 291667 / −311111 | 566667 / −566667 | 97222 / −19444 | 486111 / −97222 |
| Bề rộng vào vị trí; giới hạn mô-men | 100 xung; 300% | như Axis 1 | như Axis 1 | như Axis 1 |
| Cách chỉ định tốc độ nội suy | 1: tốc độ trục chuẩn | như Axis 1 | như Axis 1 | như Axis 1 |

Số hiệu Pr.5 trong bảng suy từ tên mục trên ảnh; các giá trị khác đọc trực tiếp từ ảnh. Giá trị hiện hành của dự án nằm ở `Shared/qd75_defs.py`, ảnh có thể đã cũ. Giới hạn tốc độ J4 (18000 xung/s) chặt nhất vì J4 có phần nhựa mềm.

### 3.3.2 Driver MR-JE-40A (J1) và thông số đã cài

Driver chuyển xung thành vị trí động cơ. Ảnh chụp từ MR Configurator2 của driver J1 (phần mềm đặt tên cột là "Axis1" dù J1 là Axis 2 của QD75):

![Hình 3.11 – Nhóm tham số cơ bản PA](img/driver_j1_pa.png)
*Hình 3.11 – Nhóm tham số PA của driver J1.*

| Tham số | Giá trị | Ý nghĩa |
|---|---|---|
| PA01 | 1000 | Chế độ điều khiển vị trí |
| PA05 | 10000 | Số xung lệnh mỗi vòng động cơ (quyết định của dự án) |
| PA06 / PA07 | 1 / 2 | Tử/mẫu tỉ số điện tử (ảnh ghi giá trị này; tác dụng khi PA05 ≠ 0 không được kiểm trong dự án) |
| PA08 / PA09 | 2 / 9 | Chế độ chỉnh tự động, độ đáp ứng |
| PA10 | 100 | Vùng vào vị trí (xung) |
| PA11 / PA12 | 100,0% / 100,0% | Giới hạn mô-men thuận/ngược trên ảnh. Tài liệu dự án ghi 15% ở bậc an toàn A cho các khớp J1–J3: **ảnh và tài liệu không khớp**, cần đọc lại từ driver trước khi chạy thật |
| PA15 | 8192 | Số xung đầu ra encoder (xung/vòng) |

Trang gain/filter của cùng driver:

![Hình 3.12 – Nhóm tham số PB](img/driver_j1_pa2.png)
*Hình 3.12 – Nhóm tham số PB của driver J1: PB06 = 24 (tỉ số quán tính tải), PB07 = 17 (gain vòng mô hình), PB08 = 43 (gain vòng vị trí), PB09 = 560 (gain vòng tốc độ), PB10 = 29 ms.*

Các driver J2, J3, J4 chưa có ảnh chụp trong dự án.

### 3.3.3 Các thiết bị còn lại

- **Lý do chia đoạn 50 ms:** QD75D4 chỉ nội suy tuyến tính 4 trục giữa các đích trong bảng đoạn (≤ 590 đoạn), nên PC phải chia quỹ đạo thành đoạn khoảng 50 ms.
- **Driver MR-JE-40A** nhận xung và làm hai việc: biến xung thành vị trí qua "tỉ số điện tử" (ở đây 10000 xung = 1 vòng motor), và bảo vệ (quá tải, lệch vị trí lớn). Công thức chuyển góc khớp sang xung đã dùng trong phần mềm: $p = \mathrm{dir}\cdot q[^\circ]\cdot 10000\,N/360$. Ví dụ J1 quay $90^\circ$ cần $300000$ xung (30 vòng motor).
- **Spindle** là một trục riêng, quay tự do khi khoan, quay có kiểm soát số vòng khi nạp hoặc nhả mũi.

## 3.4 Các giai đoạn thi công

Bảng dựa trên lịch sử Git (tệp commit) và nhật ký trạng thái `docs/system/status_log.md`. Những mốc trước ngày 2026-11-27 (lúc khởi tạo kho mã) chỉ biết qua ghi chú, không có ngày chính xác.

| Giai đoạn | Thời điểm | Nội dung | Trạng thái |
|---|---|---|---|
| 1. Thiết kế cơ khí và chọn thiết bị | Trước 2026-11 | Thiết kế CAD (ROBOT_3), chọn PLC, QD75D4, driver, động cơ, hộp số; lắp robot và tủ điện | Xong (kích thước thật chưa đo lại toàn bộ) |
| 2. Cấu hình phần cứng điều khiển | Trước 2026-11 | Nối QD75D4 – driver, cài PA05 = 10000, tỉ số điện tử QD75 = 1, kiểm tra "10000 xung = 1 vòng motor" | Xong với driver J1; các driver khác chờ xác nhận |
| 3. Phần mềm PC và mô phỏng | 2026-11-27 trở đi | Động học, quy hoạch quỹ đạo, giao diện 3D, PLC giả lập, bộ mô phỏng QD75; chạy thật trên PLC ở bậc B (giới hạn ±44°, override ≤ 0,25; nhật ký không ghi ngày của các lần chạy thật) | Phần mềm xong; bậc B đã chạy thật |
| 4. Chương trình PLC | 2026-11 – 2026-12 | 7 chương trình ST đầu tiên (nhận lệnh, an toàn, quỹ đạo, JOG/ABS, lỗi, xuất Y); sinh mã từ `gen_plc.py` | Logic qua kiểm tra mô phỏng 29/29; GX Works2 mới biên dịch một phần |
| 5. Nâng bậc giới hạn | 2026-11-27 – 12-01 | Bậc D trong cấu hình PC; ảnh GX cho thấy QD75 đã ở bậc D; bổ sung giá dao, tab vận hành, camera kiểm tra dao trong mô phỏng | Chạy thật bậc D **chưa kiểm chứng** |
| 6. Đổi mô hình CAD | 2026-12-16 | Chuyển ROBOT_3 → ROBOT_2: $d_2$, $d_{tool}$, vùng làm việc, bố trí camera đều cập nhật | Xong (mô phỏng) |
| 7. Spindle servo và thay dao | 2026-12-17 – 12-20 | Thêm QD75MH4 + MR-J3-10B, chương trình PLC thứ 8 (P_SPINDL), đo 10000 đơn vị = 1 vòng, quy trình nạp/nhả mũi, công cụ hiệu chỉnh điểm thay dao | Có báo cáo người dùng đã khoan thật (chưa ghi nhật ký); điểm thay dao chưa canh chuẩn |
| 8. Thị giác | 2026-12-04 – nay | Camera giả lập, đo đường kính mũi, tìm phôi, kế hoạch khoan, kiểm tra va chạm; **chưa có camera thật** | Mô phỏng xong; phần thật là nội dung đề xuất |
| 9. Còn lại | — | Chân an toàn thật, bật servo từ PLC, đèn tháp, về Home tự động, phanh J2/J3, hiệu chỉnh camera, hoàn thiện khoan thật | Chưa làm |
