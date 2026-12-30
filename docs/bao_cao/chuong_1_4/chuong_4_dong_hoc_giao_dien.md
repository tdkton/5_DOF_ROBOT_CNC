# CHƯƠNG 4: TÍNH TOÁN ĐỘNG HỌC VÀ THIẾT KẾ GIAO DIỆN NGƯỜI DÙNG

*Chương này chỉ làm động học và quy hoạch quỹ đạo; không đề cập động lực học (mô-men, quán tính, lực cắt). Các thông số hình học lấy từ tệp `PC_Code/config.ini` hiện hành (mô hình CAD ROBOT_2).*

## 4.1 Động học thuận

### 4.1.1 Hệ trục và bảng DH

Dùng quy ước Denavit–Hartenberg "classic": mỗi khâu $i$ có bốn tham số $(\theta_i, d_i, a_i, \alpha_i)$ và ma trận biến đổi từ hệ $i-1$ sang hệ $i$:

$$
{}^{i-1}\!A_i=\mathrm{Rot}_z(\theta_i)\,\mathrm{Trans}_z(d_i)\,\mathrm{Trans}_x(a_i)\,\mathrm{Rot}_x(\alpha_i)=
\begin{bmatrix}
c_{\theta} & -s_{\theta}c_{\alpha} & s_{\theta}s_{\alpha} & a\,c_{\theta}\\
s_{\theta} & c_{\theta}c_{\alpha} & -c_{\theta}s_{\alpha} & a\,s_{\theta}\\
0 & s_{\alpha} & c_{\alpha} & d\\
0&0&0&1
\end{bmatrix}
\qquad(4.1)
$$

(viết tắt $c_\theta=\cos\theta_i$, $s_\theta=\sin\theta_i$, ...). Bảng DH của robot, đọc từ mã nguồn `robot/kinematics.py`:

| Khâu $i$ | $\theta_i$ | $d_i$ (mm) | $a_i$ (mm) | $\alpha_i$ |
|---|---|---|---|---|
| 1 | $q_1$ | $d_1=283{,}66$ | $a_1=39{,}86$ | $+90^\circ$ |
| 2 | $q_2$ | $d_2=-125{,}77$ | $a_2=329{,}85$ | $0$ |
| 3 | $q_3$ | $0$ | $a_3=119{,}96$ | $0$ |
| 4 | $q_4+90^\circ$ | $0$ | $0$ | $+90^\circ$ |
| Dụng cụ | — | $d_{tool}=217{,}27$ dọc trục $z_4$ | — | — |

Trục $z_4$ trùng trục spindle, nên mũi dụng cụ cách tâm J4 một đoạn $d_{tool}$ dọc $z_4$. $q_i$ trong bảng là **góc DH**; khác góc đọc từ encoder, xem 4.1.3.

### 4.1.2 Tính các ma trận

Thay số vào (4.1):

$$
{}^{0}\!A_1=\begin{bmatrix}c_1&0&s_1&a_1c_1\\ s_1&0&-c_1&a_1s_1\\ 0&1&0&d_1\\0&0&0&1\end{bmatrix},\quad
{}^{1}\!A_2=\begin{bmatrix}c_2&-s_2&0&a_2c_2\\ s_2&c_2&0&a_2s_2\\ 0&0&1&d_2\\0&0&0&1\end{bmatrix},
$$

$$
{}^{2}\!A_3=\begin{bmatrix}c_3&-s_3&0&a_3c_3\\ s_3&c_3&0&a_3s_3\\ 0&0&1&0\\0&0&0&1\end{bmatrix},\quad
{}^{3}\!A_4=\begin{bmatrix}-s_4&0&c_4&0\\ c_4&0&s_4&0\\ 0&1&0&0\\0&0&0&1\end{bmatrix}
$$

(với $\theta_4=q_4+90^\circ$ nên $\cos\theta_4=-s_4$, $\sin\theta_4=c_4$). Nhân ba ma trận cuối ta được, với $\varphi=q_2+q_3+q_4$:

$$
{}^{1}\!A_2\,{}^{2}\!A_3\,{}^{3}\!A_4=
\begin{bmatrix}
-s_{\varphi} & 0 & c_{\varphi} & a_2c_2+a_3c_{23}\\
c_{\varphi} & 0 & s_{\varphi} & a_2s_2+a_3s_{23}\\
0 & 1 & 0 & d_2\\
0&0&0&1
\end{bmatrix}
\qquad(4.2)
$$

với $c_{23}=\cos(q_2+q_3)$, $s_{23}=\sin(q_2+q_3)$. Cột ba của (4.2) là hướng trục spindle trong hệ 1: $(\cos\varphi,\ \sin\varphi,\ 0)$. Nghĩa là $\varphi$ chính là **góc nghiêng (pitch)** của trục dụng cụ so với phương ngang; $\varphi=-90^\circ$ nghĩa là mũi chỉ thẳng xuống.

Nhân tiếp với ${}^0A_1$ và cộng phần tịnh tiến dụng cụ $d_{tool}$ dọc $z_4$, ta được **vị trí mũi dụng cụ** trong hệ CAD (hệ DH):

$$
\begin{aligned}
\rho &= a_1+a_2\cos q_2+a_3\cos(q_2+q_3)+d_{tool}\cos\varphi\\
x_{CAD}&=\rho\cos q_1+d_2\sin q_1\\
y_{CAD}&=\rho\sin q_1-d_2\cos q_1\\
z&=d_1+a_2\sin q_2+a_3\sin(q_2+q_3)+d_{tool}\sin\varphi
\end{aligned}
\qquad(4.3)
$$

và hướng trục dụng cụ $\mathbf a=(\cos q_1\cos\varphi,\ \sin q_1\cos\varphi,\ \sin\varphi)$. Ý nghĩa: $\rho$ là khoảng cách hướng kính tính trong mặt phẳng tay; $d_2$ làm mặt phẳng tay **lệch khỏi** trục J1 một đoạn 125,77 mm, nên có thêm số hạng $d_2\sin q_1$, $-d_2\cos q_1$.

### 4.1.3 Quan hệ góc thật – góc DH và hệ tọa độ thực

Có hai phép đổi cần nhớ khi so với giao diện:

1. **Góc encoder (góc thật, 0 tại Home) ↔ góc DH.**
$$
q^{DH}_i=s_i\,q^{real}_i+\delta_i,\qquad \boldsymbol\delta=(-90^\circ,\ 90^\circ,\ -90^\circ,\ -90^\circ),\ s_i=+1
\qquad(4.4)
$$
Ngược lại $q^{real}_i=s_i(q^{DH}_i-\delta_i)$ rồi đưa về $[-180^\circ,180^\circ)$. Từ (4.4), $\varphi=q^{real}_2+q^{real}_3+q^{real}_4-90^\circ$ (góc pitch bằng tổng ba góc J2–J4 trừ 90°).
2. **Trục Y.** Trục Y của mô hình CAD ngược chiều trục Y thực của bàn, nên tọa độ thật là $(x,\,y,\,z)=(x_{CAD},\,-y_{CAD},\,z)$ (cấu hình `flip_y = true`).

### 4.1.4 Ví dụ tính tay

**Ví dụ 1 – tư thế Home** ($q^{real}=(0,0,0,0)$). Từ (4.4): $q^{DH}=(-90^\circ,90^\circ,-90^\circ,-90^\circ)$, nên $q_2+q_3=0$, $\varphi=-90^\circ$:

$$\rho=39{,}86+329{,}85\cdot\cos 90^\circ+119{,}96+217{,}27\cos(-90^\circ)=159{,}82\ \text{mm}$$
$$z=283{,}66+329{,}85\sin 90^\circ+0+217{,}27\sin(-90^\circ)=396{,}24\ \text{mm}$$
$$x_{CAD}=159{,}82\cdot 0+(-125{,}77)\cdot(-1)=125{,}77,\quad y_{CAD}=159{,}82\cdot(-1)-0=-159{,}82$$

Đổi sang hệ thực: mũi dụng cụ ở $(125{,}77;\ 159{,}82;\ 396{,}24)$ mm, chỉ xuống (kết quả này trùng với hàm FK của phần mềm).

**Ví dụ 2** – $q^{real}=(30^\circ,-50^\circ,30^\circ,35^\circ)$. Góc DH: $q^{DH}=(-60^\circ,40^\circ,-60^\circ,-55^\circ)$, nên $\varphi=40-60-55=-75^\circ$.

$$\rho=39{,}86+329{,}85\cos40^\circ+119{,}96\cos(-20^\circ)+217{,}27\cos(-75^\circ)=461{,}5\ \text{mm}$$
$$z=283{,}66+329{,}85\sin40^\circ+119{,}96\sin(-20^\circ)+217{,}27\sin(-75^\circ)=244{,}79\ \text{mm}$$
$$x_{CAD}=461{,}5\cos(-60^\circ)+(-125{,}77)\sin(-60^\circ)=339{,}67,\quad y_{CAD}=461{,}5\sin(-60^\circ)+125{,}77\cos(-60^\circ)=-336{,}78$$

Tọa độ thực: $(339{,}67;\ 336{,}78;\ 244{,}79)$ mm, pitch $-75^\circ$. Phần mềm `robot/kinematics.py` cho cùng kết quả (hình 4.1 là mặt phẳng tay của tư thế này).

![Hình 4.1 – Mặt phẳng tay của tư thế ví dụ 2](img/hinh_khung_canh_tay.png)

*Hình 4.1 – Mặt phẳng tay tại $q^{real}=(0^\circ,-50^\circ,30^\circ,35^\circ)$ (cùng hình dạng trong mặt phẳng; $q_1$ chỉ xoay cả mặt phẳng). Số liệu vẽ lấy trực tiếp từ hàm FK của dự án.*

## 4.2 Động học nghịch

### 4.2.1 Bài toán

Cho vị trí mũi dụng cụ $\mathbf p=(p_x,p_y,p_z)$ và góc pitch $\varphi_d$ (với khoan thẳng đứng, $\varphi_d=-90^\circ$). Tìm $(q_1,q_2,q_3,q_4)$. Có 4 ẩn, 4 phương trình ($x,y,z,\varphi$) nên giải được bằng phương pháp giải tích. Trước hết đổi $\mathbf p$ sang hệ CAD (đảo dấu $y$).

### 4.2.2 Các bước giải

**Bước 1 – Tìm $\rho$ và $q_1$.** Từ (4.3): $\mathbf p=\rho\,\mathbf u+d_2\,\mathbf n$ với $\mathbf u=(\cos q_1,\sin q_1)$ và $\mathbf n=(\sin q_1,-\cos q_1)$ vuông góc nhau. Lấy độ dài:

$$p_x^2+p_y^2=\rho^2+d_2^2\ \Rightarrow\ \rho=\pm\sqrt{p_x^2+p_y^2-d_2^2}
\qquad(4.5)$$

Nghiệm chỉ tồn tại khi $p_x^2+p_y^2\ge d_2^2$ (mũi dụng cụ không nằm trong hình tròn bán kính $|d_2|=125{,}77$ mm quanh trục J1). Dấu $+$ ứng với cánh tay "vai trước", dấu $-$ ứng với "vai sau". Biểu diễn $\mathbf p$ trong hệ quay một góc $q_1$ là $(\rho,\,-d_2)$ nên:

$$q_1=\operatorname{atan2}(p_y,p_x)-\operatorname{atan2}(-d_2,\ \rho)
\qquad(4.6)$$

**Bước 2 – Góc dụng cụ trong mặt phẳng tay.** Nếu $\rho<0$ thì mặt phẳng tay bị "lật", nên

$$\psi=\operatorname{atan2}\!\big(\sin\varphi_d,\ \operatorname{sgn}(\rho)\cos\varphi_d\big)
\qquad(4.7)$$

($\psi=\varphi_d$ khi $\rho>0$).

**Bước 3 – Điểm cổ tay W (tâm J4).** Lùi từ mũi dụng cụ một đoạn $d_{tool}$ theo hướng $\psi$:

$$r=\rho-a_1-d_{tool}\cos\psi,\qquad h=p_z-d_1-d_{tool}\sin\psi
\qquad(4.8)$$

**Bước 4 – Giải tam giác J2–J3–W (hình 4.2).** Hai cạnh $a_2$, $a_3$ và cạnh nối $\sqrt{r^2+h^2}$. Theo định lý cosin:

$$D=\cos q_3=\frac{r^2+h^2-a_2^2-a_3^2}{2\,a_2\,a_3},\qquad q_3=\operatorname{atan2}\!\big(\pm\sqrt{1-D^2},\ D\big)
\qquad(4.9)$$

Cần $|D|\le1$; nếu không, W nằm ngoài tầm với (tầm với tối đa từ J2: $a_2+a_3=449{,}8$ mm, tối thiểu $|a_2-a_3|=209{,}9$ mm). Dấu $\mp$ ứng với hai nhánh khuỷu (khuỷu lên hay xuống).

$$q_2=\operatorname{atan2}(h,\ r)-\operatorname{atan2}\!\big(a_3\sin q_3,\ a_2+a_3\cos q_3\big)
\qquad(4.10)$$

**Bước 5 – Góc cổ tay.**

$$q_4=\psi-q_2-q_3
\qquad(4.11)$$

Cuối cùng đổi $q^{DH}$ sang góc thật bằng (4.4) và chuẩn hóa về $[-180^\circ,180^\circ)$.

![Hình 4.2 – Hình học bài toán IK](img/hinh_ik_hinh_hoc.png)

*Hình 4.2 – Tam giác J2–J3–W trong mặt phẳng tay; $r$ và $h$ là hai thành phần của đoạn J2→W.*

### 4.2.3 Nhiều nghiệm và cách chọn

Hai lựa chọn dấu ($\pm\rho$ và $\pm$ trong (4.9)) cho tối đa **4 nghiệm**. Phần mềm lọc bỏ các nghiệm: ngoài giới hạn khớp mềm, vi phạm ràng buộc $q_3+q_4\ge0$ (tránh va chạm spindle và cánh tay), làm mũi dao thấp hơn $z_{min}$ hoặc gây cánh tay vươn ra sau. Trong các nghiệm còn lại chọn nghiệm **gần tư thế hiện tại nhất** (tổng bình phương độ lệch góc nhỏ nhất) để không đổi nhánh giữa chừng quỹ đạo; muốn đổi nhánh phải nâng dao lên, chuyển khớp rồi hạ xuống.

### 4.2.4 Ví dụ tính tay

Đích: mũi khoan tới $(150;\ 350;\ 60)$ mm thực, pitch $-90^\circ$. Hệ CAD: $\mathbf p=(150,\,-350,\,60)$.

- $\rho=\sqrt{150^2+350^2-125{,}77^2}=\sqrt{129182}=359{,}42$ mm (nhánh vai trước).
- $q_1=\operatorname{atan2}(-350,150)-\operatorname{atan2}(125{,}77,\,359{,}42)=-66{,}80^\circ-19{,}28^\circ=-86{,}08^\circ$.
- $\psi=-90^\circ$; $r=359{,}42-39{,}86-0=319{,}56$; $h=60-283{,}66+217{,}27=-6{,}39$.
- $D=\dfrac{319{,}56^2+6{,}39^2-329{,}85^2-119{,}96^2}{2\cdot329{,}85\cdot119{,}96}=-0{,}2658$, nên $q_3=-105{,}41^\circ$ (khuỷu $-$).
- $q_2=\operatorname{atan2}(-6{,}39;\,319{,}56)-\operatorname{atan2}(-115{,}64;\,297{,}97)=-1{,}15^\circ+21{,}20^\circ=20{,}05^\circ$.
- $q_4=-90^\circ-20{,}05^\circ+105{,}41^\circ=-4{,}64^\circ$.

Đổi sang góc thật (cộng $-\delta$): $q^{real}\approx(3{,}91^\circ,\ -69{,}95^\circ,\ -15{,}41^\circ,\ 85{,}36^\circ)$. Phần mềm cho $(3{,}912^\circ,\,-69{,}934^\circ,\,-15{,}413^\circ,\,85{,}347^\circ)$ — khớp với tính tay trong sai số làm tròn.

Bốn nghiệm của đích này:

| Nhánh (vai, khuỷu) | $q_1$ | $q_2$ | $q_3$ | $q_4$ (độ, góc thật) | Qua giới hạn mềm? |
|---|---|---|---|---|---|
| trước, − | 3,91 | −69,93 | −15,41 | 85,35 | **Có** |
| trước, + | 3,91 | −112,36 | −164,59 | −83,06 | Không ($q_3$ ngoài giới hạn) |
| sau, − | −137,52 | 106,40 | 27,28 | −133,68 | Không |
| sau, + | −137,52 | 75,43 | 152,72 | 131,85 | Không |

Chỉ có một nghiệm dùng được; cả bốn đều cho lại đúng $(150;\,350;\,60)$ khi đưa qua FK (kiểm tra bằng chương trình).

### 4.2.5 Điểm kỳ dị

Cố định góc dụng cụ $\varphi$, Jacobian phần vị trí $(q_1,q_2,q_3)\mapsto\mathbf p$ có định thức

$$|\det J|=|\rho|\,a_2\,a_3\,|\sin q_3|
\qquad(4.12)$$

(dẫn ra từ (4.3): $\partial(\rho,z)/\partial(q_2,q_3)=a_2a_3\sin q_3$ và thành phần theo $q_1$ nhân với $\rho$). Hai loại kỳ dị: (a) $\sin q_3=0$: cánh tay duỗi thẳng hoặc gập hoàn toàn, hai nhánh khuỷu trùng nhau và để đi tiếp, tốc độ khớp tăng vọt khi mũi dao tiến gần biên tầm với; (b) $\rho=0$: mũi dao nằm trên đường tròn bán kính $|d_2|$ quanh trục J1, tốc độ $q_1$ tăng vọt. Vì vậy các đường cắt nên giữ cách biên ngoài ít nhất 10–20 mm và xa vòng tròn $|d_2|$; bộ lập quỹ đạo tự kéo giãn thời gian khi khớp sắp vượt giới hạn.

## 4.3 Xây dựng mô phỏng

Mô phỏng gồm bốn lớp, mỗi lớp kiểm một phần khác nhau:

1. **Mô phỏng 3D bằng Python (PyVista + Qt).** Mô hình lắp ráp STEP của robot được chuyển thành các mesh cho từng khâu; phần mềm đặt mesh theo các khung DH tính bằng (4.1), kéo thanh trượt $q_1\dots q_4$ để xem FK, kéo mũi dụng cụ (nhập $x,y,z$, pitch) để xem IK, hiển thị vùng làm việc, giá dao G1–G4, vùng khoan V1–V4 và hai camera. Khi đổi tệp STEP, phần mềm tự đo lại tham số DH và ghi vào `config.ini`.
2. **Bộ mô phỏng QD75 và PLC giả lập.** Lấy đúng bảng quỹ đạo sẽ gửi cho PLC, mô phỏng QD75 phát xung 1 ms một lần, rồi so xung phát ra với kế hoạch (8 phép kiểm). PLC giả lập chạy chính các tệp ST thật của đề tài để kiểm tra logic (nhận lệnh, từ chối, chốt lỗi, dừng). Điểm cần nhớ: QD75 giả lập dùng hình thang nên **hình học đáng tin, thời gian lệch vài chục phần trăm** so với QD75 thật.
3. **MATLAB Simscape Multibody.** Một mô hình nhiều vật thể dựng từ cùng thông số DH để đối chiếu động học (khâu điều khiển bằng chuyển động đặt trước, nên kết quả không phụ thuộc khối lượng). Mô hình MATLAB hiện dựng từ CAD cũ, chưa dựng lại cho ROBOT_2.
4. **Camera giả lập.** Vẽ ảnh xám từ mô hình 3D bằng camera lỗ kim (có làm mờ và thêm nhiễu), dùng để thử thuật toán ảnh trước khi có camera thật.

Các công cụ chạy bằng dòng lệnh (trong thư mục `PC_Code`): `python -m robot.planner` (lập kế hoạch một lỗ), `python -m robot.qd75_verify` (kiểm xung), `python tools/vision_selftest.py` (tự kiểm thị giác), `python tools/full_process_sim.py` (mô phỏng toàn quy trình, có `--shot` để chụp khung hình).

## 4.4 Kiểm chứng động học thuận, nghịch và quy hoạch quỹ đạo bằng mô phỏng

Tất cả kết quả dưới đây chạy ngày 2026-12-22 trên cấu hình hiện hành; là kết quả **mô phỏng**, chưa đối chiếu với robot thật.

### 4.4.1 FK → IK

Lấy ngẫu nhiên 2000 tư thế trong giới hạn mềm, tính FK để có $(\mathbf p,\varphi)$, rồi giải IK lấy 4 nghiệm, so nghiệm tốt nhất với tư thế gốc và đưa nghiệm qua FK để kiểm sai số vị trí:

| Chỉ tiêu | Kết quả |
|---|---|
| Số tư thế thử | 2000 |
| Sai số góc lớn nhất (nghiệm đúng nhánh) | $1{,}5\times10^{-13}$ rad |
| Sai số vị trí lớn nhất sau FK(IK) (mọi nghiệm) | $6{,}5\times10^{-13}$ mm |
| Tư thế Home | FK ra $(125{,}77;\ 159{,}82;\ 396{,}24)$ mm, khớp tính tay (mục 4.1.4) |

![Hình 4.3 – Kết quả kiểm chứng FK–IK và đường thẳng](img/hinh_kiem_chung_dong_hoc.png)

*Hình 4.3 – Trái: phân bố sai số FK→IK của 2000 tư thế (trục hoành là logarit cơ số 10 của sai số). Phải: độ lệch khỏi đường thẳng của đường Descartes dài 165,5 mm.*

Kết quả cho thấy công thức IK và FK **nhất quán với nhau** (sai số ở mức làm tròn số thực). Điều này chưa chứng minh công thức khớp với robot thật; chỉ cho thấy không có lỗi đại số. Đối chiếu độc lập với mô hình CAD đã làm ở các lần trước (FK khớp CAD 0,04 mm và 0,03° trên mô hình ROBOT_3; Simscape khớp công thức cỡ $10^{-12}$ mm) — đó là số liệu cũ trên hình học cũ, **chưa chạy lại** cho ROBOT_2.

### 4.4.2 Quỹ đạo khớp (PTP)

Ví dụ: chuyển từ Home tới $q^{real}=(30^\circ,-50^\circ,30^\circ,35^\circ)$ với override 0,25 (tức mọi giới hạn nhân 0,25). Quỹ đạo bậc 7 đồng bộ 4 khớp kéo dài **10,26 s**; tốc độ khớp đỉnh lần lượt $6{,}4,\ 10{,}7,\ 6{,}4,\ 7{,}5$ °/s cho J1…J4 (đều không vượt giới hạn $0{,}25\times(60,45,60,30)$ °/s; J4 có tốc độ đỉnh 7,47 °/s, sát giới hạn 7,5 °/s; thời gian chung do J4 quyết định, nhưng chương trình không in rõ giới hạn nào chặn (tốc độ, gia tốc hay giật), nên chưa khẳng định).

![Hình 4.4 – PTP đồng bộ bốn khớp](img/hinh_ptp_4khop.png)

*Hình 4.4 – Góc, vận tốc, gia tốc của 4 khớp trong một PTP: tất cả cùng bắt đầu, cùng kết thúc, và liên tục tới gia tốc.*

### 4.4.3 Kiểm xung và quỹ đạo gửi QD75

Lệnh `python -m robot.qd75_verify --demo ptp --override 0.2`: quỹ đạo PTP chuẩn của dự án, chia thành 226 đoạn và 11046 mẫu xung (1 ms):

| Phép kiểm | Kết quả |
|---|---|
| Bảng gửi QD75 giải mã lại | Đạt: 226 đoạn, đích 4 trục và tốc độ trùng khớp |
| Xung cuối so với kế hoạch | Đạt: lệch $[0,0,0,0]$ xung (xung cuối $[200000,-83333,125000,-16667]$ theo thứ tự khớp J1…J4) |
| Tốc độ xung ≤ Pr.8 từng trục | Đạt: đỉnh J1 18%, J2 12%, J3 13%, J4 17% mức giới hạn |
| Giới hạn mềm khớp | Đạt |
| Tràn số 32 bit | Đạt ($|xung|$ lớn nhất 200000) |
| Độ lệch hình học của mũi dao với đường dự kiến | Đạt: 0,04 mm (ngưỡng 1 mm) |
| Thời gian | QD75 giả lập 11,04 s so với 11,87 s theo quỹ đạo lý tưởng; lệch mũi theo thời gian lớn nhất 17,5 mm (do mô hình QD75 hình thang khác quỹ đạo lý tưởng) |
| Kết luận chung | ĐẠT |

Kiểm đường thẳng trong không gian nhiệm vụ: đường dài 165,5 mm từ $(100,350,120)$ tới $(250,420,120)$ mm, mũi chỉ xuống, override 0,5: 4374 mẫu 2 ms, thời gian 8,75 s; IK giải được mọi mẫu, độ lệch của mũi dao khỏi đường thẳng (đưa qua FK) cỡ $10^{-13}$ mm. Đây chỉ là sai số hình học của IK/FK; sai số do QD75 nội suy tuyến tính theo khớp được kiểm riêng ở bảng trên (0,04 mm, kết quả của bài PTP chứ không phải của đường thẳng này), còn sai số cơ khí (khe hở, độ cứng) nằm ngoài phạm vi mô phỏng.

Một thử nghiệm kế hoạch khoan một lỗ (`python -m robot.planner --hole 150,350 --override 0.3`) cho thấy bộ kiểm tra an toàn của bộ lập kế hoạch đánh dấu được lỗi: với mặt phôi $z_{top}=50$ mm và độ sâu 8 mm, các bước ăn dao xuống $z=42$–$46$ mm bị đánh dấu LỖI vì thấp hơn $z_{min}=50$ mm (ngưỡng đặt cho mặt kẹp ER11); bộ lập kế hoạch chỉ **đánh dấu** các bước đó; việc bỏ qua các bước vi phạm khi gửi là của `ptp_list.py` (theo mô tả đầu tệp, chưa chạy riêng). Trước khi khoan thật cần xem lại $z_{min}$ và cộng chiều dài mũi khoan vào $d_{tool}$.

### 4.4.4 Mô phỏng toàn quy trình

Lệnh `python tools/full_process_sim.py --wp 0,420,0 --held0 -1` (công việc mẫu 12 lỗ, 4 mũi khoan, phôi tại $(0,420)$ mm): chương trình lập kế hoạch nhóm lỗ theo mũi khoan (thứ tự G4 → G1 → G3 → G2), kiểm tra va chạm, rồi đưa 118 chuyển động qua PLC giả lập: **804 s** mô phỏng. Kế hoạch có 130 chuyển động; 118 chuyển động có quỹ đạo đi qua PLC giả lập, phần còn lại (suy ra: 12) là chuyển động chờ không có quỹ đạo nên lấy ranh giới của chuyển động trước; kết quả "khớp ranh giới" 130/130 nghĩa là xung cuối của mọi chuyển động trùng kế hoạch. Thứ tự gom nhóm giúp ước lượng thời gian 259 s so với 747 s nếu khoan theo thứ tự trong tệp.

Chạy tự kiểm tra thị giác giả lập (`python tools/vision_selftest.py`, toàn bộ PASS):

| Kiểm tra (ảnh giả lập sạch, đủ sáng) | Kết quả |
|---|---|
| Camera kiểm tra dao: 20 trường hợp (4 vị trí × 5 trạng thái) | 20/20 đúng; sai số đường kính trung bình +0,010 mm, độ lệch chuẩn 0,017 mm, lớn nhất 0,038 mm; 0,16 mm/pixel |
| Như trên với nhiễu nặng (σ = 6, mờ 1,2 px) | 20/20 đúng; lớn nhất 0,120 mm |
| Như trên với ảnh 640 px | 20/20 đúng; lớn nhất 0,083 mm (0,32 mm/pixel) |
| Camera phôi: 8 tư thế phôi | Tìm thấy hết; sai số vị trí trung bình 0,14 mm, lớn nhất 0,21 mm; sai số góc lớn nhất 0,03°; IoU ≈ 0,97 |
| Phôi chạm mép ảnh, bị che hoặc ngoài tầm nhìn | Không kết luận "trong vùng", gắn cờ cảnh báo, dừng quy trình |

Các con số thị giác này đo trên **ảnh vẽ**, sạch và đều sáng; ảnh camera thật sẽ kém hơn (ánh sáng, bóng, mũi khoan kim loại bóng, tự động lấy nét). Chúng chỉ chứng minh thuật toán và cách dựng pipeline chạy đúng, chưa nói gì về độ chính xác trên máy thật.

## 4.5 Lưu đồ giải thuật hệ thống

### 4.5.1 Lưu đồ tổng thể

![Hình 4.5 – Lưu đồ tổng thể](img/hinh_luu_do_tong_the.png)

*Hình 4.5 – Lưu đồ tổng thể một lần chạy khoan tự động.*

Quy trình đầy đủ (kết hợp phần đã có và phần thị giác đề xuất) theo sơ đồ vận hành ở hình 1.1:

![Hình 4.6 – Quy trình thị giác theo sơ đồ vận hành](img/hinh_quy_trinh_thi_giac.png)

*Hình 4.6 – Hai khu vực xử lý ảnh. Khối màu vàng là phần chưa triển khai trên máy thật.*

### 4.5.2 Phần PC

Giải thích luồng từ đích tới lệnh servo (hình 4.7):

1. **Nhận đích.** Đích có thể là tọa độ $(x,y,z,\text{pitch})$, góc khớp trực tiếp, hoặc danh sách lỗ khoan của công việc.
2. **IK và chọn nghiệm** theo 4.2: lọc giới hạn, chọn nhánh gần nhất.
3. **Lập quỹ đạo**: profile bậc 7, giới hạn tốc độ – gia tốc – giật từng khớp, kéo giãn thời gian để chống rung; đoạn ăn dao dùng S-curve. Lấy mẫu 2 ms.
4. **Kiểm tra từng mẫu**: giới hạn mềm, $q_3+q_4\ge0$, $z_{min}$, tầm vươn ra sau, độ lệch thẳng.
5. **Đổi sang xung** $p=\mathrm{dir}\cdot q\cdot 10000N/360$ rồi **sắp lại theo thứ tự trục QD75** (J1→Axis 2, J2→Axis 1, J3→Axis 4, J4→Axis 3).
6. **Chia đoạn** khoảng 50 ms (tối đa 590 đoạn mỗi lần nạp; mỗi đoạn trục chuẩn phải đi ít nhất 3 xung), gán tốc độ cho trục chuẩn (trục có hành trình lớn nhất).
7. **Kiểm tra trước khi gửi** (`check_segments`): tỉ số điện tử QD75 phải bằng 1, tốc độ từng trục không quá Pr.8, bước nhảy tốc độ phải khả thi trong thời gian tăng tốc cài sẵn. Có cảnh báo thì không gửi.
8. **Gửi**: ghi bảng 16 từ mỗi đoạn vào vùng D1000…, ghi tham số (số đoạn D300, trục chuẩn D327, thời gian tối đa D328), rồi ghi lệnh LOAD và số thứ tự lệnh.

![Hình 4.7 – Lưu đồ PC → PLC cho một chuyển động](img/hinh_luu_do_pc_plc.png)

*Hình 4.7 – Mười bước của một chuyển động: bốn bước đầu tính toán, bước 5–6 đổi xung và kiểm tra, bước 7–9 trao đổi với PLC, bước 10 theo dõi.*

### 4.5.3 Phần PLC

PLC quét tuần tự tám chương trình ST (hình 4.8). Một số điểm chính:

- **P_IN** chép trạng thái QD75 (vị trí hiện tại, tốc độ, cờ BUSY, lỗi) vào thanh ghi D để PC đọc.
- **P_SAFE** giữ tín hiệu an toàn phần cứng `M100` (mất là dừng ngay), theo dõi nhịp tim từ PC (nếu quá khoảng 1 s không đổi thì từ chối lệnh RUN mới nhưng **hoàn thành quỹ đạo đang chạy** để không bẻ gãy mũi khoan), và kiểm tra vị trí hiện tại so với vị trí mong đợi trước khi chạy.
- **P_CMD** nhận lệnh theo cặp (mã lệnh `D320`, số thứ tự `D321`); trả kết quả ở `D323` (1: nhận, 9: từ chối) và lý do ở `D324` (ví dụ 1: phần cứng chưa an toàn, 3: mất nhịp tim, 8: chưa nạp, 9: chưa xác nhận Home, 11: vị trí khác dự kiến). Việc ghi `D322 := D321` chỉ làm ở dòng cuối để PC chỉ thấy xác nhận khi kết quả đã sẵn sàng.
- **P_TRAJ** chép bảng quỹ đạo vào bộ đệm QD75, mỗi vòng quét tối đa 50 đoạn (tránh quá thời gian watchdog), rồi khi nhận RUN thì khởi động nội suy từ trục chuẩn; theo dõi BUSY để xác định xong (`D210 = 3`) hoặc lỗi (`D210 = 9`).
- **P_MANUAL** cho phép JOG và chạy vị trí tuyệt đối từng trục (khi không có quỹ đạo đang chạy).
- **P_FAULT** chốt các nguyên nhân lỗi (mất an toàn, lỗi trục, quá thời gian...), `RESET` chỉ xóa chốt khi nguyên nhân đã hết.
- **P_OUT** xuất các ngõ ra Y điều khiển QD75 (bắt đầu, dừng, JOG).
- **P_SPINDL** điều khiển servo spindle: chạy thuận/ngược, dừng, căn góc (ALIGN) và quay đúng số vòng (TURNS) để nạp/nhả mũi.

![Hình 4.8 – Thứ tự quét PLC và máy trạng thái chuyển động](img/hinh_plc_quet_trang_thai.png)

*Hình 4.8 – Trên: thứ tự quét 8 chương trình. Dưới: máy trạng thái `D210` của một chuyển động.*

### 4.5.4 Từ PLC xuống servo

QD75D4 nhận bảng đoạn, nội suy tuyến tính 4 trục (trục chuẩn có tốc độ, các trục khác theo tỉ lệ quãng đường) và phát xung dạng "xung + dấu" tới chân PP/NP của từng driver. Mỗi driver quy đổi xung thành góc motor theo PA05 = 10000 xung/vòng, motor quay qua hộp số 1:N tới khớp. Spindle đi một đường riêng: PLC ghi lệnh vào QD75MH4, QD75MH4 gửi lệnh qua SSCNET tới MR-J3-10B, nên không cần xung.

Trong lúc chạy PC gửi nhịp tim mỗi chu kỳ theo dõi 50 ms, đọc trạng thái, và khi PLC báo xong thì so xung cuối cùng với kế hoạch (lệch quá 2 xung là báo lỗi). Mọi lệnh bị từ chối đều trả về lý do cụ thể.

### 4.5.5 Phần thị giác (đề xuất)

Theo hình 4.6, bổ sung hai đường: *camera phôi* (tìm $(x,y,\theta)$, kiểm tra trong vùng, YOLO phân loại vật liệu, gợi ý tốc độ spindle và tốc độ ăn dao cho người vận hành xác nhận) và *camera dao* (sau mỗi lần nạp hoặc trước mỗi lần nhả, kiểm tra có mũi, đúng cỡ, còn nguyên; khác kỳ vọng thì dừng và báo HMI). Quy tắc an toàn: **ảnh không khớp kỳ vọng thì dừng, không đoán**.

## 4.6 Thiết kế giao diện người dùng

Giao diện (GUI) viết bằng Python/Qt (PySide6) kèm cửa sổ 3D PyVista. Cửa sổ chính chia hai phần: bên trái là cảnh 3D, bên phải là các tab điều khiển.

![Hình 4.9 – Giao diện chính, tab MÔ PHỎNG 3D](img/gui_mo_phong_3d_home.png)

*Hình 4.9 – Tab "MÔ PHỎNG 3D": ô FK (thanh trượt $q_1\dots q_4$), ô IK (nhập $x,y,z$, pitch, chọn nghiệm gần nhất hoặc nhánh vai/khuỷu), nút Về HOME, chọn hệ trục hiển thị, giới hạn mềm và vùng làm việc. Thanh dưới góc phải ghi "MÔ PHỎNG (không nối PLC)" khi chưa nối PLC thật.*

Các tab chính:

| Tab / cửa sổ | Chức năng |
|---|---|
| MÔ PHỎNG 3D | FK/IK, hiển thị mô hình, kiểm tra vùng làm việc, giới hạn mềm, thông tin IK |
| PLC / THỰC TẾ | Chạy chương trình qua PLC giả lập hoặc nối PLC thật, đọc vị trí, danh sách điểm, các nút điều khiển và RESET robot |
| XEM TRƯỚC | Xem trước toàn bộ quỹ đạo trước khi chạy (lệnh `--preview`) |
| VẬN HÀNH | Mô phỏng quy trình thay dao, hộp "nhận dạng ảnh", điều khiển spindle (0–3000 vòng/phút) và nhảy bước (JOG ±X ±Y ±Z từ 0,2 đến 5 cm) |
| CAMERA | Gọi các lần chụp camera giả lập, xem ảnh nhận dạng |
| Cửa sổ mô phỏng xung | Hiển thị xung 4 trục: từ bộ mô phỏng QD75, từ PLC giả lập hoặc từ PLC thật (chỉ đọc) |
| Bảng điều khiển spindle thử | Thử chạy thuận, ngược, dừng, căn góc, quay số vòng |

![Hình 4.10 – Mô phỏng toàn quy trình và bảng điều khiển](img/sim3d_at_0.7.png)

*Hình 4.10 – Cửa sổ mô phỏng toàn quy trình: bên trái cảnh 3D, bên phải hai khung hình giả lập của camera (khung trên: vùng khoan; khung dưới: giá dao), thanh dưới ghi bước đang chạy ("Khoan lỗ 3 (3, mũi G3): Ăn dao tới 4 mm").*

![Hình 4.11 – Bảng điều khiển phát lại quy trình](img/sim3d_at_0.35_panel.png)

*Hình 4.11 – Bảng điều khiển bên phải: kết quả của camera phôi (tìm được phôi tại (0,0; 420,0), θ = 0°, lệch so với thật 0,03 mm), kết quả camera dao ("đo Ø2,02 mm, KHỚP trạng thái mong đợi"), tiến độ ("Bước 43/130"), thanh phát lại và tùy chọn "tạm dừng ở mỗi lần chụp camera".*

Nguyên tắc thiết kế giao diện:

1. **Mô phỏng là mặc định.** Chế độ PLC thật phải chọn có chủ ý, và các nút chạy thật yêu cầu gõ chuỗi xác nhận (`XAC NHAN`) trước khi gửi.
2. **Xem trước trước khi chạy.** Mọi quỹ đạo được mô phỏng đầy đủ (kể cả qua PLC giả lập) trước khi gửi xuống PLC thật; lỗi ở bước xem trước thì không gửi.
3. **Báo lý do.** Khi lệnh bị chặn (vượt giới hạn mềm, $z<z_{min}$, IK không có nghiệm) giao diện hiển thị chữ đỏ và lý do cụ thể.
4. **Dừng nhanh.** Có lệnh dừng luôn được chấp nhận và nút RESET để xóa chốt lỗi khi nguyên nhân đã hết.
5. **Một kết nối PLC.** Vì PLC chỉ nhận một kết nối MC, khi chương trình chạy lệnh dùng PLC thật, giao diện nhận dữ liệu xung qua UDP từ chương trình đó thay vì tự nối.

Chưa có ảnh chụp riêng cho các tab PLC / THỰC TẾ, XEM TRƯỚC, VẬN HÀNH và CAMERA (xem danh sách tồn đọng).
