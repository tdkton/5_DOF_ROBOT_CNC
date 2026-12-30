# CHƯƠNG 2: CƠ SỞ LÝ THUYẾT

## 2.1 Tổng quan về cánh tay robot

### 2.1.1 Khái niệm

Cánh tay robot (robot tay máy, *manipulator*) là một chuỗi các **khâu** cứng nối với nhau bằng **khớp**. Một đầu gắn cố định xuống nền (đế), đầu kia mang dụng cụ làm việc gọi là **khâu chấp hành cuối** (*end-effector*, viết tắt EEF). Mỗi khớp có một động cơ; quay các động cơ là thay đổi hình dạng chuỗi, từ đó đưa EEF tới vị trí mong muốn [11][12].

Một vài khái niệm dùng xuyên suốt báo cáo:

| Thuật ngữ | Ý nghĩa đơn giản |
|---|---|
| Bậc tự do (DOF) | Số chuyển động độc lập của robot, với tay máy chuỗi hở thường bằng số khớp |
| Không gian khớp | Mô tả tư thế bằng các góc khớp $(q_1,\dots,q_4)$ |
| Không gian nhiệm vụ | Mô tả tư thế bằng vị trí và hướng của EEF, ví dụ $(x,y,z,\text{pitch})$ |
| Động học thuận (FK) | Biết các góc khớp → tính vị trí EEF |
| Động học nghịch (IK) | Biết vị trí EEF → tính các góc khớp |
| Vùng làm việc | Tập các điểm EEF có thể tới được |
| Điểm kỳ dị | Tư thế mà robot mất bớt khả năng chuyển động theo một hướng |

### 2.1.2 Phân loại và ứng dụng

Theo kết cấu khớp, các loại thường gặp là: tay máy **khớp quay nối tiếp** (articulated, như robot trong đề tài này), **SCARA** (hai khớp quay trục đứng và một trục tịnh tiến đứng, rất hợp lắp ráp trên mặt phẳng), **Delta** (ba nhánh song song, rất nhanh, hợp gắp đặt nhẹ) và **Descartes** (ba trục tịnh tiến như máy CNC). Tay máy khớp quay có vùng làm việc lớn so với kích thước chiếm chỗ, nhưng độ cứng vững thấp hơn máy CNC.

Ứng dụng điển hình: hàn, sơn, lắp ráp, gắp–đặt, bốc xếp, chăm sóc máy công cụ, và gia công nhẹ như khoan, phay vật liệu mềm. Số liệu IFR cho thấy lượng robot công nghiệp lắp mới và đang vận hành tăng đều trong hơn một thập kỷ qua [1].

### 2.1.3 Cấu trúc robot của đề tài

Robot gồm 4 khớp quay: J1 xoay đế quanh trục đứng, J2 (vai), J3 (khuỷu) và J4 (cổ tay) có trục song song nằm ngang. Vì ba trục J2–J3–J4 song song nên cánh tay luôn nằm trong **một mặt phẳng thẳng đứng** (gọi là "mặt phẳng tay"); J1 quay cả mặt phẳng đó quanh trục đứng. Spindle gắn cứng vào khâu 4, có động cơ riêng nên **không tính là khớp**. Với 4 khớp, robot điều khiển được 4 đại lượng của mũi khoan: $x$, $y$, $z$ và góc nghiêng của trục dụng cụ (pitch). Do mũi khoan đối xứng quanh trục, góc xoay quanh trục mũi khoan không cần điều khiển, nên 4 khớp là đủ cho bài toán khoan thẳng đứng.

## 2.2 Tổng quan về mô hình YOLO

*(Phần này chỉ giới thiệu mô hình đề xuất. Mô hình chưa được huấn luyện hay chạy trong hệ thống.)*

### 2.2.1 YOLO là gì

YOLO (*You Only Look Once*) là họ mô hình nhận dạng vật thể trong ảnh, ra đời năm 2015–2016. Ý tưởng chính: thay vì tìm vùng nghi ngờ rồi mới phân loại từng vùng như các phương pháp hai giai đoạn, YOLO coi việc phát hiện là **một bài toán hồi quy duy nhất**: chỉ một mạng nơ-ron, chạy một lần trên cả bức ảnh, trả về luôn các khung bao và xác suất lớp của mọi vật thể [7]. Nhờ vậy YOLO nhanh – bản gốc xử lý khoảng 45 ảnh/giây, bản nhỏ "Fast YOLO" tới 155 ảnh/giây theo tác giả – và ít báo nhầm nền thành vật thể, đổi lại độ khớp khung bao kém hơn một chút so với các phương pháp nặng [7].

### 2.2.2 Cấu trúc và cách hoạt động (mô tả chung)

Dù đã qua nhiều phiên bản, một mô hình YOLO hiện đại vẫn gồm ba phần:

1. **Backbone** – mạng tích chập rút đặc trưng từ ảnh ở nhiều độ phân giải.
2. **Neck** – trộn đặc trưng nhiều tầng để nhận cả vật to lẫn vật nhỏ.
3. **Head** – dự đoán ở từng ô lưới: tọa độ khung bao $(x,y,w,h)$, độ tin cậy có vật thể, xác suất từng lớp.

Sau khi mạng dự đoán, bước **NMS** (*non-maximum suppression*) bỏ các khung trùng nhau, chỉ giữ khung có điểm cao nhất. Độ trùng giữa hai khung đo bằng IoU:

$$\mathrm{IoU}(A,B)=\frac{|A\cap B|}{|A\cup B|}$$

Chất lượng mô hình thường báo bằng precision, recall và mAP (độ chính xác trung bình qua các ngưỡng IoU).

### 2.2.3 Phiên bản dự kiến dùng

Ultralytics duy trì bộ YOLO dễ dùng (huấn luyện, kiểm tra, suy luận chỉ vài dòng lệnh) với nhiều kích cỡ từ rất nhỏ ("n") đến lớn; bản phát hành YOLO11 có các biến thể phát hiện vật thể, phân loại ảnh, phân đoạn, tất cả tiền huấn luyện trên COCO (80 lớp) [8]. Do robot chỉ cần xử lý vài ảnh mỗi lần thay dao hoặc đặt phôi, tốc độ không phải vấn đề; ưu tiên là **ít ảnh huấn luyện mà vẫn nhận đúng**. Đề xuất:

| Nhiệm vụ | Loại mô hình | Lớp đầu ra dự kiến |
|---|---|---|
| Phân loại vật liệu phôi (sơ đồ vận hành: "Gỗ, Nhựa, Mica?") | YOLO phân loại ảnh (classify), cỡ nhỏ | gỗ / nhựa / mica |
| Kiểm tra mũi khoan tại vùng kiểm tra dao | YOLO phát hiện vật thể, cỡ nhỏ | còn nguyên / gãy (mẻ) / không có mũi |
| Đường kính mũi khoan | Không dùng YOLO để đo; YOLO chỉ khoanh vùng, sau đó đo độ rộng bằng xử lý ảnh cổ điển (mục 2.3) | — |

Lý do tách như vậy: mạng YOLO phát hiện tốt "có gì ở đâu" nhưng khung bao thường lệch vài pixel, không đủ để phân biệt mũi 2,0 và 2,5 mm (hai cỡ chỉ khác nhau khoảng 2–3 pixel trong thiết lập mô phỏng, xem mục 4.4). Vì vậy đề xuất kiến trúc hai tầng: YOLO tìm vùng mũi khoan, xử lý ảnh đo độ rộng.

Kế hoạch dữ liệu (ước lượng của đề tài, chưa thực hiện): chụp khoảng 300–350 ảnh mũi khoan với nhiều điều kiện sáng/nền/góc xoay, chia 70/15/15 theo **phiên chụp** (không chia ngẫu nhiên, để tránh ảnh gần giống nhau lọt vào cả tập huấn luyện lẫn kiểm tra); ban đầu thử với khoảng 100 ảnh. Cách chọn mẫu và mục tiêu nghiệm thu nằm trong tài liệu `docs/vision/vision.md`.

Với bài toán kiểm tra dụng cụ, hướng đi tương tự đã có trong các nghiên cứu khác [4][5] (mục 1.1.1).

## 2.3 Tổng quan về thuật toán xác định vị trí vật bằng camera

Mục tiêu: từ một ảnh chụp mặt bàn, tính ra tọa độ $(x,y)$ của phôi (đơn vị mm, trong hệ tọa độ robot) và góc xoay $\theta$ của phôi.

### 2.3.1 Mô hình camera lỗ kim

Camera được xem như một lỗ kim: điểm 3D có tọa độ $(X_c,Y_c,Z_c)$ trong hệ camera chiếu lên ảnh tại pixel $(u,v)$:

$$
\begin{bmatrix}u\\ v\\ 1\end{bmatrix}
=\frac{1}{Z_c}
\underbrace{\begin{bmatrix} f_x & 0 & c_x\\ 0 & f_y & c_y\\ 0&0&1\end{bmatrix}}_{K}
\begin{bmatrix}X_c\\ Y_c\\ Z_c\end{bmatrix}
\qquad(2.1)
$$

$K$ là ma trận nội của camera ($f_x,f_y$: tiêu cự tính theo pixel; $c_x,c_y$: tâm ảnh). Điểm trong hệ robot $\mathbf{p}_r$ đổi sang hệ camera bằng phép quay–tịnh tiến (tham số ngoại) $\mathbf{p}_c=R\,\mathbf{p}_r+\mathbf{t}$. Ống kính thật còn gây méo, thường mô tả bằng các hệ số $(k_1,k_2,p_1,p_2,k_3)$ [10].

### 2.3.2 Cách đổi pixel ra mm ("pixel per cm")

Cách đơn giản nhất, dùng khi camera nhìn thẳng xuống mặt phẳng phôi: mỗi pixel tương ứng một đoạn dài cố định $k$ trên mặt phẳng.

$$
k=\frac{W}{N_{px}}=\frac{2H\tan(\mathrm{FOV}_h/2)}{N_{px}}\quad[\mathrm{mm/pixel}]
\qquad(2.2)
$$

với $H$ là khoảng cách từ camera tới mặt phẳng, $\mathrm{FOV}_h$ là góc nhìn ngang, $N_{px}$ là số pixel theo chiều ngang. Đổi $k$ sang "pixel trên cm": $\kappa = 10/k$ pixel/cm. Toạ độ trên mặt phẳng, tính từ tâm ảnh:

$$
x_{cam}=(u-c_x)\,k,\qquad y_{cam}=(v-c_y)\,k
\qquad(2.3)
$$

![Hình 2.1 – Quan hệ giữa vùng nhìn thấy, số pixel và hệ số k](img/hinh_pixel_mm.png)

*Hình 2.1 – Camera nhìn thẳng xuống mặt phẳng phôi (trái) và hệ tọa độ pixel (phải).*

**Ví dụ với cấu hình mô phỏng camera khu vực phôi:** ống kính ở độ cao $635$ mm, mặt phôi ở $z=100$ mm nên $H=535$ mm; $\mathrm{FOV}_h=60^\circ$, ảnh rộng $1280$ px. Khi đó $W=2\cdot535\cdot\tan30^\circ\approx617$ mm và $k\approx 0{,}48$ mm/pixel (khớp với số liệu 0,48 mm/pixel trong cấu hình mô phỏng; thông số camera này là **giả định**, chưa đo trên camera thật). Một sai số 1 pixel khi tìm biên tương ứng khoảng $0{,}48$ mm, vì vậy cần tìm biên ở mức dưới pixel (sub-pixel) để đạt sai số cỡ 0,1–0,2 mm.

Cách này chỉ chính xác khi trục camera vuông góc mặt phẳng và ảnh đã khử méo. Nếu camera nghiêng, phải dùng phép biến đổi phẳng (homography) hoặc giải bài toán PnP: biết tọa độ thật của ít nhất 4 điểm chuẩn trên mặt phẳng (ví dụ các mã ArUco đặt tại những điểm robot đã chạm tới) thì tính được $R,\mathbf t$ và đổi pixel sang tọa độ robot một cách tổng quát [9][10].

### 2.3.3 Hiệu chỉnh camera

Hiệu chỉnh nội (tìm $K$ và hệ số méo) làm theo phương pháp Zhang: chụp một tấm bàn cờ phẳng ở nhiều tư thế (khuyến nghị 15–25 ảnh), thuật toán tìm các góc ô cờ và giải $K$ cùng các hệ số méo [9]; hàm `cv2.calibrateCamera` của OpenCV hiện thực phương pháp này [10]. Hiệu chỉnh ngoại (vị trí camera so với robot) dùng `cv2.solvePnP` từ các điểm chuẩn đã biết tọa độ [10]. Mục tiêu đề ra: sai số tái chiếu dưới 0,5 pixel, sai số vị trí phôi dưới 0,5 mm.

### 2.3.4 Từ ảnh phôi tới (x, y, θ)

Quy trình trong thuật toán mô phỏng của dự án (mã `robot/vision_work.py`), mô tả bằng lời:

1. Tách mặt trên phôi khỏi nền bằng ngưỡng sáng (hoặc ngưỡng Otsu, hoặc trừ ảnh nền).
2. Lấy các điểm biên, chiếu từng điểm theo tia nhìn xuống mặt phẳng $z=z_{top}$ để ra mm.
3. Dùng `minAreaRect` (hình chữ nhật nhỏ nhất bao quanh) lấy tâm $(x,y)$, cạnh dài/ngắn và góc $\theta$ (mod 180°).
4. Dùng một **dấu đen** in sẵn ở một góc phôi để phân biệt $0^\circ$ và $180^\circ$.
5. So sánh ảnh dự đoán và ảnh thật bằng IoU; nếu IoU < 0,90 thì coi như bị che hoặc nhận sai.
6. Kiểm tra phôi nằm trong vùng khoan; nếu phôi chạm mép ảnh thì **không kết luận** "nằm trong vùng" (an toàn).

Điểm khoan trên phôi, tính theo tọa độ phôi $(u_h,v_h)$, đổi sang tọa độ robot bằng phép quay–tịnh tiến phẳng:

$$
\begin{bmatrix}x_h\\ y_h\end{bmatrix}=
\begin{bmatrix}x_0\\ y_0\end{bmatrix}+
\begin{bmatrix}\cos\theta & -\sin\theta\\ \sin\theta & \cos\theta\end{bmatrix}
\begin{bmatrix}u_h\\ v_h\end{bmatrix}
\qquad(2.4)
$$

trong đó $(x_0,y_0)$ là tâm phôi và $\theta$ là góc xoay vừa đo được.

Đo đường kính mũi khoan (camera kiểm tra dao) theo cách cổ điển: với mỗi hàng ảnh, độ rộng mũi bằng tổng độ phủ $\sum (I-I_{nền})/(I_{sáng}-I_{nền})$ (cắt trong $[0,1]$), nên không phụ thuộc lưới pixel; sau đó đổi sang mm bằng hệ số $k$ tại khoảng cách camera–mũi đã biết và gán vào cỡ mũi gần nhất trong bộ $\{2{,}0;\,2{,}5;\,3{,}0;\,3{,}5\}$ mm. Nếu độ tin cậy dưới 0,35 thì dừng và gọi người.

## 2.4 Tổng quan về quy hoạch quỹ đạo

### 2.4.1 Khái niệm

Quy hoạch quỹ đạo là xác định robot đi từ điểm A tới điểm B **như thế nào theo thời gian**: đường đi (hình học) và quy luật chuyển động (vị trí, vận tốc, gia tốc theo $t$) sao cho không vượt giới hạn của khớp và không rung [11][12][13].

### 2.4.2 Quỹ đạo trong không gian khớp

Robot được cho các góc khớp đầu $\mathbf q_0$ và cuối $\mathbf q_1$. Mỗi khớp chạy theo cùng một hàm thời gian chuẩn hóa $s(t)\in[0,1]$:

$$
\mathbf q(t)=\mathbf q_0+(\mathbf q_1-\mathbf q_0)\,s(t)
\qquad(2.5)
$$

Cả 4 khớp **cùng bắt đầu và cùng kết thúc**; khớp có hành trình lớn nhất (hoặc yếu nhất) quyết định thời gian chung. Ưu điểm: tính đơn giản, không cần IK trong lúc chạy, không đi qua điểm kỳ dị trừ điểm đầu/cuối. Nhược điểm: mũi dao đi theo đường cong, không phải đường thẳng.

### 2.4.3 Quỹ đạo trong không gian nhiệm vụ

Đường đi được cho trực tiếp theo tọa độ mũi dao, ví dụ đường thẳng $\mathbf p(\sigma)=\mathbf p_0+(\mathbf p_1-\mathbf p_0)\,\sigma/L$ với $\sigma\in[0,L]$ là chiều dài cung. Với mỗi mẫu thời gian (2 ms trong phần mềm của đề tài), giải IK để có $\mathbf q(t)$. Ưu điểm: mũi dao đi thẳng (cần thiết khi hạ mũi khoan xuống lỗ). Nhược điểm: phải giải IK nhiều lần, có thể gặp điểm kỳ dị hoặc đổi nhánh nghiệm giữa chừng.

### 2.4.4 Các hàm thời gian (profile)

| Profile | Đặc điểm |
|---|---|
| Hình thang | Gia tốc không đổi rồi đứng yên rồi giảm tốc; đơn giản nhưng **giật** (đạo hàm của gia tốc) vô hạn tại 4 góc nên gây rung |
| Đa thức bậc 5 (quintic) | Vị trí, vận tốc, gia tốc liên tục; giật hữu hạn |
| Đa thức bậc 7 (septic) | Thêm điều kiện giật bằng 0 ở hai đầu: mượt nhất, chậm nhất |
| S-curve 7 đoạn | Giật lấy giá trị $\pm j_{max}$ hoặc 0 theo đoạn; nhanh nhưng giật không liên tục |

Đa thức bậc 5 chuẩn hóa $\tau=t/T$:

$$s(\tau)=10\tau^3-15\tau^4+6\tau^5$$

Đa thức bậc 7 (dùng trong đề tài, `profile = septic` trong cấu hình):

$$
s(\tau)=35\tau^4-84\tau^5+70\tau^6-20\tau^7
\qquad(2.6)
$$

Với quãng chuẩn hóa $h=1$ và thời gian $T$, đỉnh vận tốc của bậc 7 là $\max \dot s = 2{,}1875/T$ (tại $\tau=0{,}5$, kiểm tra trực tiếp từ $\dot s=140\tau^3-420\tau^4+420\tau^5-140\tau^6$). Các đỉnh gia tốc và giật tương ứng khoảng $7{,}51/T^2$ và $52{,}5/T^3$ (giá trị lấy từ tài liệu `docs/pc/trajectory.md`). Từ đó thời gian tối thiểu cho hành trình $h$ với giới hạn $(v_{max},a_{max},j_{max})$:

$$
T=\max\left(\frac{2{,}1875\,h}{v_{max}},\ \sqrt{\frac{7{,}513\,h}{a_{max}}},\ \sqrt[3]{\frac{52{,}5\,h}{j_{max}}}\right)
\qquad(2.7)
$$

![Hình 2.2 – So sánh các profile điểm–điểm](img/hinh_so_sanh_profile.png)

*Hình 2.2 – Vị trí, vận tốc, gia tốc, giật của 4 profile cho cùng hành trình chuẩn hóa (vẽ bằng bộ quy hoạch của dự án, giới hạn $v=1{,}2$, $a=4$, $j=40$).*

Lý do chọn bậc 7: khi mũi khoan dừng lại và hạ xuống, độ êm khi dừng quan trọng hơn việc nhanh thêm 0,5–1 giây; phần hãm giật cũng giúp tránh kích thích rung riêng của cánh tay.

### 2.4.5 Quy hoạch quỹ đạo cho mô hình này

Quỹ đạo trong đề tài đi qua 3 lớp:

1. **PTP đồng bộ (điểm–điểm trong không gian khớp)** cho các di chuyển dài: công thức (2.5) với một $s(t)$ chung. Giới hạn của $s$ chọn theo khớp chậm nhất: $s_{v}=\min_i v_i/|\Delta q_i|$, tương tự cho $a$ và $j$. Giới hạn từng khớp ở `[motion_limits]`: tốc độ lần lượt $60/45/60/30$ °/s, gia tốc $120/90/120/40$ °/s², giật $1200/900/1200/200$ °/s³ cho J1…J4 (J4 chặt nhất vì cổ tay bằng nhựa và có khe hở bánh răng).
2. **Đường thẳng trong không gian nhiệm vụ** cho đoạn hạ/rút mũi khoan: lấy mẫu $\sigma(t)$ bằng profile bậc 7, giải IK từng mẫu; nếu khớp nào vượt giới hạn thì kéo giãn thời gian theo hệ số $k=\max\!\left(\tfrac{|\dot q|}{v},\sqrt{\tfrac{|\ddot q|}{a}},\sqrt[3]{\tfrac{|\dddot q|}{j}}\right)$, rồi lặp lại tối đa 4 lần.
3. **Chu kỳ khoan một lỗ**: PTP lên điểm cách mặt phôi một độ cao an toàn → hạ gần sát → chờ tắt rung → ăn dao từng nhịp ("khoan mổ", mỗi nhịp 4 mm) với profile S-curve (cần đoạn tốc độ đều) → rút mảnh vụn → rút lên.

Chống rung khi chưa đo tần số riêng: chọn $T\ge N/f_{min}$ với $f_{min}=3$ Hz và $N$ tra theo tỉ số sai số/quãng đường (`a_tol_mm`=0,02 mm).

**Rời rạc hóa cho QD75.** Mô-đun QD75 chỉ nội suy tuyến tính theo từng đoạn, và đoạn đó là đoạn thẳng **trong không gian khớp** (xung từng trục), không phải đoạn thẳng của mũi dụng cụ. Phần mềm gộp các mẫu 2 ms thành đoạn khoảng 50 ms, tối đa 590 đoạn/lần nạp. Nếu một cung dài $R\theta$ được xấp xỉ bằng dây cung thì sai số lớn nhất của dây cung chiều dài $\ell$ trên bán kính $R$ là

$$
e\approx\frac{\ell^{2}}{8R}
\qquad(2.8)
$$

nên sai số tỉ lệ bình phương độ dài đoạn: đoạn càng ngắn càng sát cung. Công thức (2.8) chỉ mô tả dây cung hình học trong mặt phẳng. Ví dụ đường tròn $R=50$ mm: chia 8 điểm thì $\ell=2R\sin(\pi/8)\approx38{,}3$ mm và $e\approx3{,}8$ mm; chia 64 điểm thì $e\approx0{,}06$ mm. Con số 5,16 mm (8 điểm) và 0,083 mm (64 điểm) mà tài liệu `trajectory.md` của dự án nêu là sai số **nội suy tuyến tính theo khớp** rồi đưa qua động học thuận: mũi dụng cụ bị "võng" thêm vì quan hệ khớp–mũi là phi tuyến, nên lớn hơn giá trị dây cung. Ngoài ra bộ lọc lệnh vị trí của driver (đặt khoảng 50 ms) làm mượt "bậc thang" vận tốc 20 Hz do các đoạn 50 ms gây ra (số liệu thiết kế, chưa kiểm chứng trên máy).

## 2.5 Giới thiệu các phần mềm sử dụng

### 2.5.1 GX Works2

Phần mềm lập trình và cấu hình PLC dòng MELSEC-Q/L của Mitsubishi. Trong đề tài dùng để: khai báo phần cứng (CPU, QD75D4 tại địa chỉ I/O 0A0, QD75MH4 tại 020), cài tham số QD75 (đơn vị xung, giới hạn mềm, tốc độ, thời gian tăng/giảm tốc), nhập chương trình ST (8 chương trình P_IN … P_SPINDL), ghi xuống PLC, theo dõi bộ nhớ đệm của mô-đun định vị, và đặt cổng Ethernet cho giao thức MC (cổng 5010, giá trị nhập bằng hệ thập lục phân 1392) [16].

### 2.5.2 Visual Studio Code

Trình soạn thảo mã nguồn miền phí, dùng để viết và chạy toàn bộ phần mềm Python của đề tài (động học, quy hoạch quỹ đạo, giao diện, giao tiếp PLC, thuật toán ảnh) cũng như để đọc/soạn tài liệu Markdown trong thư mục `docs/`. Đây cũng là môi trường soạn bản nháp báo cáo này (công thức LaTeX xem được bằng bản xem trước Markdown).

### 2.5.3 MR Configurator2

Phần mềm của Mitsubishi để cài đặt và theo dõi servo MR-J3/MR-JE qua cổng USB: đọc và ghi tham số driver (ví dụ số xung lệnh trên một vòng quay), chạy thử JOG không qua PLC, xem số xung tích lũy, độ lệch vị trí và mã lỗi. Trong đề tài MR Configurator2 dùng để cài tham số driver, kiểm tra "10000 xung = 1 vòng motor" khi tháo motor khỏi hộp số, và đọc độ phân giải encoder.

### 2.5.4 Các phần mềm khác đã dùng trong dự án

Danh sách lấy từ tệp `PC_Code/requirements.txt`, từ cấu trúc thư mục dự án và từ nhật ký làm việc:

| Phần mềm / thư viện | Vai trò trong dự án |
|---|---|
| Python (môi trường ảo `.venv`) | Ngôn ngữ chính của phần mềm PC |
| NumPy, SciPy | Tính toán ma trận, đa thức, tích phân |
| PyVista, pyvistaqt, trimesh | Hiển thị và xử lý mô hình 3D (mesh), chụp ảnh giả lập |
| PySide6 + QtPy | Khung giao diện đồ họa (GUI) |
| cascadio | Đọc tệp STEP và chuyển thành mesh |
| Matplotlib, SymPy | Vẽ đồ thị, tính toán ký hiệu |
| OpenCV (opencv-python-headless) | Xử lý ảnh trong thuật toán thị giác giả lập |
| PyYAML | Đọc cấu hình quy trình `config.yaml` |
| pymcprotocol | Liên lạc MC protocol 3E với PLC qua Ethernet |
| MATLAB / Simscape Multibody | Đối chiếu động học bằng mô hình nhiều vật thể |
| SolidWorks (tệp SLDPRT/SLDASM, xuất STEP) | Thiết kế cơ khí: đế, các khâu, giá dao |
| draw.io | Vẽ sơ đồ thiết bị, sơ đồ vận hành |
| Git / GitHub | Quản lý phiên bản mã nguồn |
| Claude Code (trợ lý lập trình AI) | Hỗ trợ đọc mã, viết tài liệu và kiểm tra; không điều khiển máy thật |
| Ultralytics YOLO, Roboflow/Google Colab (đề xuất) | Gán nhãn và huấn luyện mô hình YOLO khi triển khai phần thị giác thật |

