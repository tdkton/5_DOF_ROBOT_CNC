# Lý thuyết động học thuận – nghịch robot 4 bậc tự do (RRRR) + spindle

Tài liệu giải thích **từng bước** cách tính:

- **động học thuận (FK)**: biết 4 góc khớp, tìm vị trí mũi dao và góc nghiêng spindle;
- **động học nghịch (IK)**: biết vị trí mũi dao và góc nghiêng mong muốn, tìm 4 góc khớp.

Mọi công thức trong tài liệu đúng như code đang chạy:
[robot/kinematics.py](../robot/kinematics.py) (Python),
[robot_fk.m](../../Matlab_Simulation/robot_fk.m) và [robot_ik.m](../../Matlab_Simulation/robot_ik.m) (MATLAB).
Kích thước lấy từ `config.ini`, do `tools/build_cad_assets.py` đo tự động trên CAD `CAD_Design/ROBOT_2.STEP`.

> **Cách đọc.** Mục 2 trình bày ý tưởng bằng hình: đọc trước để có trực giác. Mục 4 và 5 là công thức FK, IK kèm
> giải thích vì sao. Mục 4.4 và 5.10 là ví dụ bằng số thật, có thể bấm máy tính kiểm tra lại từng dòng.
> Hình trong tài liệu được vẽ bằng `tools/ve_hinh_ly_thuyet.py` theo đúng kích thước robot.

---

## 0. Ký hiệu

| Ký hiệu | Ý nghĩa |
|---|---|
| $q_1 \dots q_4$ | Góc khớp. **Trong mục 4–5 là góc DH**; góc thực (encoder) đổi sang góc DH theo mục 3 |
| $c_1, s_1$ | $\cos q_1$, $\sin q_1$. Tương tự $c_2 = \cos q_2$, $c_{23} = \cos(q_2+q_3)$, $s_\varphi=\sin\varphi$ … |
| $p = (p_x, p_y, p_z)$ | Mũi dao (mm), hệ DH/CAD |
| $\varphi$ | Góc của trục spindle trong mặt phẳng tay, đo từ phương ngang **dọc theo cánh tay** |
| pitch | Góc nghiêng spindle so với phương ngang **hướng ra xa trục đế** (−90° = dao chỉ thẳng xuống). Đây là đầu vào của IK |
| $\rho$ | Khoảng cách ngang của mũi dao, **đo dọc theo cánh tay**, tính từ điểm F (Hình 1) |
| $\operatorname{atan2}(y, x)$ | Góc của vector $(x, y)$ trong khoảng $(-180°, 180°]$. Khác $\arctan(y/x)$ ở chỗ phân biệt được đủ 4 góc phần tư |

---

## 1. Robot gồm những gì

![Robot ở home](gioi_han_khop/anh_home.png)

Robot có **4 khớp quay, do 4 động cơ servo điều khiển** (PLC Q-UDEH + QD75D4):

| Khớp | Vị trí | Trục quay | Tác dụng | Driver |
|---|---|---|---|---|
| J1 | Bàn xoay đế | Thẳng đứng | Xoay cả cánh tay quanh trục đế | MR-JE-40A |
| J2 | Vai | Nằm ngang | Nâng / hạ tay trên | MR-JE-40A |
| J3 | Khuỷu | Nằm ngang, song song J2 | Gập cẳng tay | MR-JE-40A |
| J4 | Cổ tay | Nằm ngang, song song J2 | Nghiêng spindle | MR-J3-10A |

**Spindle BS52 400 W – 48 VDC** được kẹp cứng vào khâu 4 và **chạy riêng** bằng nguồn/driver 48 VDC. Spindle không
phải khớp của robot. Với động học, spindle chỉ là một "thanh thẳng" nối từ trục J4 tới mũi dao, dài $d_t$.

Kích thước (`config.ini` → `[hardware_configuration]`):

| Ký hiệu | Trong `config.ini` | Ý nghĩa | Giá trị |
|---|---|---|---|
| $d_1$ | `d1` | Độ cao từ đáy đế lên trục vai J2 | 283.59 mm |
| $a_1$ | `a1` | Khoảng cách ngang từ trục J1 tới trục J2, đo dọc cánh tay | 39.83 mm |
| $d_2$ | `d2` | Độ lệch của mặt phẳng cánh tay so với trục đế, đo dọc trục J2 | −142.20 mm |
| $a_2$ | `a2` | Tay trên: trục J2 → trục J3 | 330.31 mm |
| $a_3$ | `a3` | Cẳng tay: trục J3 → trục J4 | 119.79 mm |
| $d_t$ | `d_tool` | Trục J4 → mũi dao, đo dọc trục spindle | 250.10 mm |

> $d_t$ hiện được đo trên part spindle có trong CAD (HTNC 800W–1500W, phi 65), chưa phải BS52 thật. Thay part trong
> CAD rồi chạy lại `main.py` thì $d_t$ được đo lại tự động.

---

## 2. Ý tưởng chính: tách bài toán 3D thành hai bài toán 2D

**Nhận xét 1.** Ba trục J2, J3, J4 **song song** với nhau. Vì vậy tay trên, cẳng tay và spindle luôn nằm trong **một
mặt phẳng thẳng đứng**, gọi là *mặt phẳng tay*. Khi J2, J3, J4 quay, mọi thứ chỉ chuyển động bên trong mặt phẳng này.
Chỉ có J1 làm mặt phẳng tay xoay quanh trục đế.

**Nhận xét 2.** Mặt phẳng tay **không đi qua trục đế**. Nó bị dịch sang một bên một đoạn $|d_2| = 142.2$ mm, do kết
cấu LINK1 đặt tay trên lệch sang cạnh hông.

Do đó bài toán được tách thành hai phần:

| Nhìn từ trên xuống (Hình 1) | Nhìn vuông góc vào mặt phẳng tay (Hình 2) |
|---|---|
| Chỉ có **J1**. Mặt phẳng tay là một đường thẳng cách tâm O một đoạn $\lvert d_2\rvert$. $q_1$ là hướng của đường thẳng đó | Chỉ có **J2, J3, J4**. Đây là cánh tay phẳng 3 khâu: tay trên $a_2$, cẳng tay $a_3$, spindle $d_t$ |
| ![Nhìn từ trên](ly_thuyet/hinh_1_nhin_tu_tren.png) | ![Mặt phẳng tay](ly_thuyet/hinh_2_mat_phang_tay.png) |

Trong mặt phẳng tay, dùng hai toạ độ:

- $r$: khoảng cách ngang, **đo dọc theo hướng cánh tay** $x_1$, tính từ điểm F (chân đường vuông góc hạ từ trục đế
  xuống mặt phẳng tay);
- $z$: độ cao.

Mũi dao có toạ độ $(r, z) = (\rho, p_z)$ trong mặt phẳng tay. Nhìn từ trên, nó nằm trên đường thẳng mặt phẳng tay,
cách F một đoạn $\rho$.

---

## 3. Hai loại góc và hai hệ trục

### 3.1. Góc thực (encoder) và góc DH

- **Góc thực** $q^{\text{thực}}$: góc người vận hành thấy, $0$ tại **home** (vị trí các cảm biến PM-L25 xác định).
  Giao diện, PLC và giới hạn khớp đều dùng góc thực.
- **Góc DH** $q$: góc dùng trong mọi công thức của mục 4–5.

$$
q_i = s_i\, q^{\text{thực}}_i + \delta_i,\qquad
\delta = (-90°,\ 90°,\ -90°,\ -90°),\quad s_i = +1
$$

($\delta$ = `home_offset_deg`, $s$ = `direction` trong `config.ini [joint_zero]`). Chiều ngược lại:
$q^{\text{thực}}_i = s_i (q_i - \delta_i)$, rồi đưa về khoảng $[-180°, 180°)$.

Ý nghĩa của tư thế home:

| Khớp | Góc thực ở home | Góc DH ở home | Tư thế |
|---|---|---|---|
| J1 | 0° | −90° | Cánh tay hướng về phía +Y thực |
| J2 | 0° | +90° | Tay trên **dựng thẳng đứng** |
| J3 | 0° | −90° | Cẳng tay nằm ngang ($q_2 + q_3 = 0°$) |
| J4 | 0° | −90° | Spindle chỉ thẳng xuống ($\varphi = q_2+q_3+q_4 = -90°$) |

### 3.2. Hệ trục thực và hệ CAD

Công thức tính trong hệ DH, trùng với hệ CAD. Trên máy thật, **trục Y ngược chiều** (`flip_y = true`):

$$
p^{\text{thực}} = (p_x,\ -p_y,\ p_z)
$$

Vì vậy IK nhận điểm ở hệ thực thì phải lật Y trước khi tính, và FK cho kết quả thì phải lật Y trước khi hiển thị.

---

## 4. Động học thuận (FK)

**Đầu vào**: $q_1, q_2, q_3, q_4$ (góc DH). **Đầu ra**: mũi dao $p$ và hướng trục spindle (góc $\varphi$).

### 4.1. Cách hình học

Đi lần lượt từ vai ra mũi dao trong mặt phẳng tay (Hình 2). Mỗi khâu là một vector có chiều dài cố định, hướng theo
góc **tuyệt đối** của nó so với phương ngang.

**Bước 1 – Góc tuyệt đối của từng khâu.** J2, J3, J4 song song, nên góc của khâu sau bằng góc của khâu trước cộng
thêm góc khớp:

| Khâu | Góc so với phương ngang |
|---|---|
| Tay trên ($a_2$) | $q_2$ |
| Cẳng tay ($a_3$) | $q_2 + q_3$ |
| Spindle ($d_t$) | $\varphi = q_2 + q_3 + q_4$ |

**Bước 2 – Cộng các vector trong mặt phẳng tay**, bắt đầu từ trục vai J2 ở $(r, z) = (a_1, d_1)$:

$$
\begin{aligned}
\text{J3} &= \text{J2} + a_2\,(\cos q_2,\ \sin q_2)\\
\text{J4} &= \text{J3} + a_3\,(\cos(q_2+q_3),\ \sin(q_2+q_3))\\
\text{mũi dao} &= \text{J4} + d_t\,(\cos\varphi,\ \sin\varphi)
\end{aligned}
$$

Cộng hết lại:

$$
\boxed{\rho = a_1 + a_2 c_2 + a_3 c_{23} + d_t c_\varphi,\qquad p_z = d_1 + a_2 s_2 + a_3 s_{23} + d_t s_\varphi}
$$

**Bước 3 – Đưa lên 3D** (Hình 1). Gọi $u = (c_1, s_1, 0)$ là hướng cánh tay và $n = (s_1, -c_1, 0)$ là hướng trục J2.
Mặt phẳng tay đi qua điểm $F = d_2\,n$. Mũi dao nằm cách F một đoạn $\rho$ theo hướng $u$:

$$
p = d_2\,n + \rho\,u + p_z\,\hat z
\quad\Longrightarrow\quad
\boxed{p_x = \rho\,c_1 + d_2\,s_1,\qquad p_y = \rho\,s_1 - d_2\,c_1,\qquad p_z\ \text{như trên}}
$$

Nếu robot không có độ lệch ($d_2 = 0$), công thức chỉ còn $p_x = \rho\cos q_1$, $p_y = \rho\sin q_1$: toạ độ cực quen
thuộc. Số hạng $d_2$ dịch toàn bộ cánh tay sang ngang.

**Bước 4 – Hướng spindle.** Spindle nằm trong mặt phẳng tay, nghiêng góc $\varphi$:

$$
a = \cos\varphi\,u + \sin\varphi\,\hat z = (c_1 c_\varphi,\ s_1 c_\varphi,\ s_\varphi)
$$

### 4.2. Cách ma trận DH (cách code dùng)

Cách hình học rất trực quan nhưng phải tự suy luận cho từng robot. Quy ước **Denavit–Hartenberg (DH)** thì máy móc
hơn: mỗi khớp được mô tả bằng 4 số, rồi nhân các ma trận $4\times4$ là ra kết quả. Cách này dùng được cho mọi robot,
nên code và Simscape dùng nó.

**Bốn tham số DH** của khớp $i$. Mỗi khớp $i$ gắn một hệ trục $\{i\}$, với trục $z_{i-1}$ là trục quay của khớp $i$:

| Tham số | Phép biến đổi | Ý nghĩa vật lý |
|---|---|---|
| $\theta_i$ | Quay quanh $z_{i-1}$ | **Góc khớp** (biến số) |
| $d_i$ | Tịnh tiến dọc $z_{i-1}$ | Độ lệch dọc trục khớp |
| $a_i$ | Tịnh tiến dọc $x_i$ | Chiều dài khâu (khoảng cách giữa hai trục khớp) |
| $\alpha_i$ | Quay quanh $x_i$ | Góc xoắn giữa hai trục khớp liên tiếp |

$$
A_i = R_z(\theta_i)\,T_z(d_i)\,T_x(a_i)\,R_x(\alpha_i) =
\begin{bmatrix}
\cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i\\
\sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i\\
0 & \sin\alpha_i & \cos\alpha_i & d_i\\
0&0&0&1
\end{bmatrix}
$$

Ma trận có dạng $\begin{bmatrix}R & t\\ 0 & 1\end{bmatrix}$: $R$ ($3\times3$) là phép quay, $t$ là phép tịnh tiến. Ba
cột của $R$ là ba trục $x_i, y_i, z_i$ của hệ mới, viết trong hệ cũ.

**Bảng DH của robot:**

| $i$ | $\theta_i$ | $d_i$ | $a_i$ | $\alpha_i$ | Giải thích |
|---|---|---|---|---|---|
| 1 | $q_1$ | $d_1$ | $a_1$ | $+90°$ | Lên cao $d_1$, ra ngang $a_1$. Xoắn 90° để trục quay tiếp theo nằm ngang (trục vai) |
| 2 | $q_2$ | $d_2$ | $a_2$ | $0$ | Dịch ngang $d_2$ dọc trục vai, rồi đi hết tay trên $a_2$. J3 song song J2 nên không xoắn |
| 3 | $q_3$ | $0$ | $a_3$ | $0$ | Đi hết cẳng tay $a_3$. J4 song song J3 |
| 4 | $q_4 + 90°$ | $0$ | $0$ | $+90°$ | Xoay để trục $z_4$ **trùng trục spindle**. Offset +90° để góc spindle viết gọn thành $q_2+q_3+q_4$ |
| T | — | $d_t$ dọc $z_4$ | — | — | Hệ mũi dao, **cố định** với khâu 4 (không phải khớp): $T_{\text{tool}} = T_z(d_t)$ |

Thay số vào, 4 ma trận rút gọn thành:

$$
A_1=\begin{bmatrix}c_1&0&s_1&a_1c_1\\ s_1&0&-c_1&a_1s_1\\ 0&1&0&d_1\\0&0&0&1\end{bmatrix},\quad
A_2=\begin{bmatrix}c_2&-s_2&0&a_2c_2\\ s_2&c_2&0&a_2s_2\\ 0&0&1&d_2\\0&0&0&1\end{bmatrix},\quad
A_3=\begin{bmatrix}c_3&-s_3&0&a_3c_3\\ s_3&c_3&0&a_3s_3\\ 0&0&1&0\\0&0&0&1\end{bmatrix},\quad
A_4=\begin{bmatrix}-s_4&0&c_4&0\\ c_4&0&s_4&0\\ 0&1&0&0\\0&0&0&1\end{bmatrix}
$$

Nhìn vào $A_1$: cột 3 (trục $z_1$, tức trục J2) là $(s_1, -c_1, 0)$, nằm ngang. Đó chính là vector $n$ ở mục 4.1.

**Nhân lần lượt:**

$$
T_{0T} = A_1\,A_2\,A_3\,A_4\,T_z(d_t) = \begin{bmatrix} R_{04} & p\\ 0 & 1\end{bmatrix}
$$

Kết quả (rút gọn bằng sympy):

$$
R_{04} =
\begin{bmatrix}
-c_1 s_\varphi & s_1 & c_1 c_\varphi\\
-s_1 s_\varphi & -c_1 & s_1 c_\varphi\\
c_\varphi & 0 & s_\varphi
\end{bmatrix},\qquad
p = \begin{bmatrix}
c_1(a_1 + a_2c_2 + a_3c_{23} + d_tc_\varphi) + d_2 s_1\\
s_1(a_1 + a_2c_2 + a_3c_{23} + d_tc_\varphi) - d_2 c_1\\
d_1 + a_2s_2 + a_3s_{23} + d_ts_\varphi
\end{bmatrix}
$$

Đây **đúng là kết quả của cách hình học** ở mục 4.1. Biểu thức trong ngoặc chính là $\rho$, và cột 3 của $R_{04}$ là
hướng spindle $a$. Hai cách cho cùng một đáp số.

Các ma trận trung gian cũng có ý nghĩa: cột cuối của $A_1A_2$ là tâm khớp J3, cột cuối của $A_1A_2A_3$ là tâm khớp J4
(Simscape và giao diện dùng chúng để đặt từng khâu).

### 4.3. Đọc góc nghiêng (pitch) từ kết quả FK

Code không trả về $\varphi$ mà trả về **pitch**, tức góc so với phương ngang **hướng ra xa trục đế**:

$$
\text{pitch} = \operatorname{atan2}\big(a_z,\ \operatorname{sgn}(\rho)\,(a\cdot u)\big)
$$

- Khi mũi dao ở **phía trước** trục đế ($\rho > 0$): pitch $= \varphi$.
- Khi tay vươn **ra sau** trục đế ($\rho < 0$): "hướng ra ngoài" ngược với $u$, nên pitch $= 180° - \varphi$.

Như vậy dao chỉ thẳng xuống luôn là pitch $= -90°$, dù tay ở phía nào.

### 4.4. Ví dụ FK bằng số thật

Góc thực $q^{\text{thực}} = (20°, -30°, 60°, -30°)$. Cộng $\delta$ được góc DH $q = (-70°, 60°, -30°, -120°)$.

1. Góc các khâu: tay trên $60°$, cẳng tay $60 - 30 = 30°$, spindle $\varphi = 60 - 30 - 120 = -90°$ (chỉ xuống).
2. Trong mặt phẳng tay, với $c_1 = \cos(-70°) = 0.34202$, $s_1 = -0.93969$:

| Điểm | $r$ (mm) | $z$ (mm) | $(x, y, z)$ hệ DH/CAD | $(x, y, z)$ hệ thực |
|---|---|---|---|---|
| J2 | $a_1 = 39.83$ | $d_1 = 283.59$ | (147.24, 11.21, 283.59) | (147.24, −11.21, 283.59) |
| J3 | $39.83 + 330.31\cos60° = 204.99$ | $283.59 + 330.31\sin60° = 569.65$ | (203.73, −143.99, 569.65) | (203.73, 143.99, 569.65) |
| J4 | $204.99 + 119.79\cos30° = 308.73$ | $569.65 + 119.79\sin30° = 629.54$ | (239.21, −241.47, 629.54) | (239.21, 241.47, 629.54) |
| **Mũi dao** | $308.73 + 250.10\cos(-90°) = \mathbf{308.73}$ | $629.54 - 250.10 = \mathbf{379.44}$ | **(239.21, −241.47, 379.44)** | **(239.21, 241.47, 379.44)** |

3. Chuyển sang 3D, ví dụ với mũi dao:
   $p_x = 308.73 \times 0.34202 + (-142.20)(-0.93969) = 105.59 + 133.62 = 239.21$,
   $p_y = 308.73 \times (-0.93969) - (-142.20)(0.34202) = -290.11 + 48.64 = -241.47$.
4. Hướng spindle $a = (0, 0, -1)$, pitch $= -90°$.

Kiểm tra: ở home ($q^{\text{thực}} = 0$) mũi dao nằm tại (142.20, 159.62, 363.80) mm (hệ thực), đúng như giao diện
hiển thị.

---

## 5. Động học nghịch (IK)

### 5.1. Bài toán

**Đầu vào**: mũi dao $p = (p_x, p_y, p_z)$ và góc nghiêng **pitch**. **Đầu ra**: $q_1 \dots q_4$.

Robot có 4 khớp nên chỉ chọn được **4 đại lượng**: 3 toạ độ mũi dao và 1 góc nghiêng. Trục spindle luôn nằm trong
mặt phẳng tay, nên không thể cho dao nghiêng sang ngang. Với dao phay tròn xoay đặt thẳng đứng hoặc nghiêng trong
mặt phẳng tay thì như vậy là đủ. Góc xoay quanh trục dao không cần, vì spindle tự quay.

Cách giải đi ngược lại mục 4.1. Nhìn từ trên tìm $q_1$, sau đó giải cánh tay phẳng 3 khâu:

```
p, pitch ──(1)──► ρ, q1 ──(2)──► ψ ──(3)──► tâm cổ tay W ──(4)──► q3 ──(5)──► q2 ──(6)──► q4 ──(7)──► góc thực
```

Bước 0: nếu điểm được cho trong **hệ thực**, lật trục Y trước: $p_y \leftarrow -p_y$ (mục 3.2).

### 5.2. Bước 1 – Tìm $\rho$ và $q_1$ (nhìn từ trên, Hình 1)

Hình chiếu của mũi dao lên mặt bàn là $P' = (p_x, p_y)$. Theo mục 4.1, $P' = d_2\,n + \rho\,u$, với $u \perp n$
(hướng cánh tay vuông góc với trục vai). Vậy tam giác **O–F–P' vuông tại F**, có hai cạnh góc vuông $|d_2|$, $|\rho|$
và cạnh huyền $|OP'|$.

**Tìm $\rho$ (Pythagore):**

$$
p_x^2 + p_y^2 = \rho^2 + d_2^2 \quad\Longrightarrow\quad \boxed{\rho = \pm\sqrt{p_x^2 + p_y^2 - d_2^2}}
$$

- Dấu $+$: **nhánh vai trước**, mũi dao ở phía trước mặt cánh tay (thường dùng).
- Dấu $-$: **nhánh vai sau**, J1 quay thêm khoảng nửa vòng và tay vươn ngược ra sau qua đầu.
- Nếu $p_x^2 + p_y^2 < d_2^2$ thì **vô nghiệm**: mũi dao nằm trong vòng tròn bán kính $|d_2|$ quanh trục đế, mà mặt
  phẳng tay không bao giờ đi vào được vùng đó.

**Tìm $q_1$.** Trong hệ trục đã xoay theo $q_1$ (trục $u$, $n$), điểm $P'$ có toạ độ $(\rho, -d_2)$, nên nó lệch so với
hướng cánh tay một góc $\delta = \operatorname{atan2}(-d_2, \rho)$. Góc thật của $P'$ so với trục $x_0$ là
$\beta = \operatorname{atan2}(p_y, p_x)$. Do đó:

$$
\boxed{q_1 = \beta - \delta = \operatorname{atan2}(p_y,\ p_x) - \operatorname{atan2}(-d_2,\ \rho)}
$$

> Trực giác: nếu $d_2 = 0$ thì $\delta = 0$ và $q_1 = \operatorname{atan2}(p_y, p_x)$, tức cánh tay chĩa thẳng về điểm
> cần tới. Có độ lệch $d_2$ thì cánh tay phải quay "lố" thêm $\delta$ để mặt phẳng tay (bị dịch sang ngang) đi qua
> đúng điểm đó.

### 5.3. Bước 2 – Góc spindle trong mặt phẳng tay $\psi$

Pitch đo so với hướng "ra xa trục đế", còn mặt phẳng tay đo góc theo hướng $u$ (mục 4.3). Hai hướng này trùng nhau
ở nhánh trước và ngược nhau ở nhánh sau:

$$
\psi = \operatorname{atan2}\big(\sin(\text{pitch}),\ \operatorname{sgn}(\rho)\cos(\text{pitch})\big)
\qquad(\text{nhánh trước: } \psi = \text{pitch};\ \text{nhánh sau: } \psi = 180° - \text{pitch})
$$

### 5.4. Bước 3 – Lùi về tâm cổ tay W (J4)

Spindle là thanh thẳng dài $d_t$ nghiêng góc $\psi$, nên **tâm khớp J4 = mũi dao lùi lại $d_t$ dọc trục spindle**.
Toạ độ của W, tính **so với trục vai J2** (J2 ở $(a_1, d_1)$ trong mặt phẳng tay):

$$
\boxed{r_w = \rho - a_1 - d_t\cos\psi,\qquad z_w = p_z - d_1 - d_t\sin\psi}
$$

Sau bước này bài toán chỉ còn **cánh tay phẳng 2 khâu** ($a_2$, $a_3$): tìm $q_2$, $q_3$ để đầu khâu thứ hai chạm W
(Hình 3).

![IK tam giác](ly_thuyet/hinh_3_ik_tam_giac.png)

### 5.5. Bước 4 – Tìm $q_3$ (định lý cosin)

Tam giác **J2 – J3 – W** có ba cạnh $a_2$, $a_3$ và $L = \sqrt{r_w^2 + z_w^2}$. Góc trong tại J3 bằng $180° - |q_3|$,
vì $q_3$ là góc **lệch** giữa cẳng tay và phương kéo dài của tay trên. Áp dụng định lý cosin:

$$
L^2 = a_2^2 + a_3^2 - 2a_2a_3\cos(180° - q_3) = a_2^2 + a_3^2 + 2a_2a_3\cos q_3
$$

$$
\boxed{D = \cos q_3 = \frac{r_w^2 + z_w^2 - a_2^2 - a_3^2}{2\,a_2\,a_3},\qquad
q_3 = \operatorname{atan2}\big(\pm\sqrt{1 - D^2},\ D\big)}
$$

- $|D| > 1$: **ngoài tầm với**. W xa hơn $a_2 + a_3 = 450.1$ mm hoặc gần hơn $|a_2 - a_3| = 210.5$ mm so với J2.
- Dấu $\pm$ cho **hai nghiệm khuỷu** đối xứng qua đường J2–W: khuỷu − ($q_3 < 0$, `elbow = -1`) và khuỷu +
  ($q_3 > 0$, `elbow = +1`). Hình 3 vẽ cả hai, cùng chạm một mũi dao.
- Dùng $\operatorname{atan2}(\sqrt{1-D^2}, D)$ thay cho $\arccos D$, vì cách này chính xác hơn khi $D$ gần $\pm1$.

### 5.6. Bước 5 – Tìm $q_2$

Góc của tay trên = **góc của đường J2–W** trừ **góc lệch giữa tay trên và đường J2–W** (Hình 3):

- Góc của đường J2–W: $\beta' = \operatorname{atan2}(z_w,\ r_w)$.
- Góc lệch $\gamma$: nhìn W từ hệ của tay trên, W nằm ở $(a_2 + a_3\cos q_3,\ a_3\sin q_3)$, nên
  $\gamma = \operatorname{atan2}(a_3\sin q_3,\ a_2 + a_3\cos q_3)$. $\gamma$ cùng dấu với $q_3$.

$$
\boxed{q_2 = \operatorname{atan2}(z_w,\ r_w) - \operatorname{atan2}(a_3\sin q_3,\ a_2 + a_3\cos q_3)}
$$

### 5.7. Bước 6 – Tìm $q_4$

Góc spindle là tổng ba góc (mục 4.1), nên $q_4$ là phần còn thiếu:

$$
\boxed{q_4 = \psi - q_2 - q_3}
$$

### 5.8. Bước 7 – Đổi về góc thực, kiểm tra giới hạn, chọn nghiệm

1. Đổi sang góc thực: $q^{\text{thực}}_i = s_i(q_i - \delta_i)$, đưa về $[-180°, 180°)$.
2. Mỗi tổ hợp (vai trước/sau) × (khuỷu −/+) cho **tối đa 4 nghiệm**. Loại nghiệm:
   - ngoài tầm với (bước 1 hoặc 4);
   - vượt giới hạn khớp (`[joint_limits]`), hoặc khi bật giới hạn mềm: vượt `[soft_limits]`, vi phạm
     $q_3 + q_4 \ge 0°$, hoặc có part xuống dưới mặt bàn (xem [GIOI_HAN_GOC_KHOP.md](GIOI_HAN_GOC_KHOP.md)).
3. Trong các nghiệm còn lại, chọn nghiệm **gần tư thế hiện tại nhất** (tổng bình phương độ chênh góc nhỏ nhất). Khi
   chạy theo quỹ đạo, cách chọn này giữ robot ở cùng một nhánh, không bị nhảy đột ngột giữa khuỷu lên và khuỷu xuống.

### 5.9. Khi nào IK vô nghiệm

| Điều kiện | Ý nghĩa vật lý |
|---|---|
| $p_x^2 + p_y^2 < d_2^2$ | Mũi dao quá gần trục đế: mặt phẳng tay bị lệch $d_2$ nên không với vào được |
| $\lvert D\rvert > 1$ | Tâm cổ tay W quá xa (tay duỗi hết vẫn không tới) hoặc quá gần J2 |
| Mọi nghiệm đều vượt giới hạn | Về hình học tới được, nhưng phải va chạm hoặc vượt hành trình mới tới |

### 5.10. Ví dụ IK bằng số thật

**Ví dụ 1** (ngược lại với mục 4.4). Cho mũi dao (hệ thực) $(239.21,\ 241.47,\ 379.44)$ mm, pitch $= -90°$.

| Bước | Tính | Kết quả |
|---|---|---|
| 0 | Lật Y: $p = (239.21,\ -241.47,\ 379.44)$ | |
| 1 | $\rho = \sqrt{239.21^2 + 241.47^2 - 142.20^2}$ | $308.73$ mm |
| 1 | $\beta = \operatorname{atan2}(-241.47,\ 239.21)$; $\delta = \operatorname{atan2}(142.20,\ 308.73)$ | $-45.27°$; $24.73°$ |
| 1 | $q_1 = \beta - \delta$ | $-70.00°$ |
| 2 | Nhánh trước: $\psi = \text{pitch}$ | $-90°$ |
| 3 | $r_w = 308.73 - 39.83 - 250.10\cos(-90°)$; $z_w = 379.44 - 283.59 + 250.10$ | $268.90$; $345.95$ mm |
| 4 | $L = \sqrt{268.90^2 + 345.95^2}$; $D = \dfrac{438.16^2 - 330.31^2 - 119.79^2}{2 \cdot 330.31 \cdot 119.79}$ | $438.16$ mm; $0.8660$ |
| 4 | $q_3 = \operatorname{atan2}(\pm0.5,\ 0.8660)$ | $\mp30°$ |
| 5 | $\beta' = \operatorname{atan2}(345.95,\ 268.90)$; $\gamma = \operatorname{atan2}(119.79\sin q_3,\ 330.31 + 119.79\cos q_3)$ | $52.14°$; $\mp7.86°$ |
| 5 | $q_2 = \beta' - \gamma$ | $60.00°$ (khuỷu −) / $44.29°$ (khuỷu +) |
| 6 | $q_4 = -90° - q_2 - q_3$ | $-120.00°$ / $-164.29°$ |
| 7 | Góc thực $= q - \delta_{\text{home}}$ | xem bảng dưới |

| Nghiệm | Góc DH (°) | **Góc thực (°)** |
|---|---|---|
| Vai trước, khuỷu − | −70, 60, −30, −120 | **20, −30, 60, −30**: đúng tư thế ban đầu của mục 4.4 |
| Vai trước, khuỷu + | −70, 44.29, 30, −164.29 | 20, −45.71, 120, −74.29 |
| Vai sau | $\rho = -308.73$ → $L = 491.1 > a_2 + a_3$ ($D = 1.49$) | ngoài tầm với |

**Ví dụ 2: đủ 4 nghiệm.** Mũi dao (hệ thực) $(150,\ 0,\ 250)$ mm, pitch $= -90°$:

| Nghiệm | Góc thực (°) |
|---|---|
| Vai trước, khuỷu − | 18.6, 6.0, −75.2, 69.2 |
| Vai trước, khuỷu + | 18.6, −10.2, −104.8, 115.0 |
| Vai sau, khuỷu − | −18.6, 36.6, −60.5, 23.9 |
| Vai sau, khuỷu + | −18.6, 7.4, −119.5, 112.0 |

Cả 4 nghiệm đều đúng về hình học, nhưng đều có $q_3 < -35°$, tức vượt giới hạn mềm chống va chạm. Khi bật giới hạn
mềm, giao diện sẽ báo điểm này không đạt được.

### 5.11. Mã giả và chỗ tương ứng trong code

```text
ik(p, pitch, front, elbow):                         # p, pitch trong hệ DH/CAD; góc radian
    r2  = px² + py² − d2²            ; if r2 < 0: return None
    rho = ±sqrt(r2)                  (+ nếu front)
    q1  = atan2(py, px) − atan2(−d2, rho)
    psi = atan2(sin pitch, sign(rho)·cos pitch)
    rw  = rho − a1 − dt·cos psi      ;  zw = pz − d1 − dt·sin psi
    D   = (rw² + zw² − a2² − a3²) / (2·a2·a3) ; if |D| > 1: return None
    q3  = atan2(elbow·sqrt(1 − D²), D)
    q2  = atan2(zw, rw) − atan2(a3·sin q3, a2 + a3·cos q3)
    q4  = psi − q2 − q3
    return wrap([q1, q2, q3, q4])
```

| Việc | Python | MATLAB |
|---|---|---|
| Bảng DH, FK | `Robot.rows`, `Robot.frames`, `Robot.fk` trong [kinematics.py](../robot/kinematics.py) | [robot_fk.m](../../Matlab_Simulation/robot_fk.m) |
| IK 1 nhánh / 4 nhánh | `Robot.ik(p, pitch, front, elbow)`, `Robot.ik_all` | [robot_ik.m](../../Matlab_Simulation/robot_ik.m) (trả cả 4 nghiệm và nghiệm tốt nhất) |
| Góc thực ↔ DH, lật Y | `Config.joint_to_dh`, `dh_to_joint`, `to_world` trong [config.py](../robot/config.py) | có sẵn trong `robot_fk.m` / `robot_ik.m` |
| Chọn nghiệm, giới hạn | `MainWindow.solve` trong [main_window.py](../gui/main_window.py) | `robot_ik.m` (`q_prev`, `use_soft`) |

---

## 6. Lỗi hay gặp khi tự tính lại

| Lỗi | Hậu quả | Cách tránh |
|---|---|---|
| Thay góc **thực** vào công thức DH | Sai lệch đúng bằng offset home (±90°) | Luôn cộng $\delta$ trước (mục 3.1) |
| Quên lật trục Y | Mũi dao bị đối xứng qua mặt XZ | Lật Y khi vào/ra hệ thực (mục 3.2) |
| Dùng $\arctan(y/x)$ thay $\operatorname{atan2}(y,x)$ | Sai góc phần tư, lệch 180° | Luôn dùng atan2 |
| Bỏ số hạng $d_2$ | $q_1$ sai một góc $\delta$ (25° ở ví dụ mục 5.10), mũi dao lệch cỡ $\lvert d_2\rvert$ = 142 mm | Dùng $q_1 = \beta - \delta$ |
| Dùng $\arccos D$ khi $D$ hơi lớn hơn 1 do làm tròn | Lỗi NaN ở biên tầm với | Kiểm tra $\lvert D\rvert \le 1$ trước, dùng atan2 |
| Không đưa góc về $[-180°, 180°)$ | So sánh giới hạn sai, robot quay vòng xa | `wrap` sau khi đổi sang góc thực |
| Trộn độ và radian | Sai hoàn toàn | Python tính bằng radian, MATLAB bằng độ (`sind`, `atan2d`) |

---

## 7. Mở rộng

> Phân tích chi tiết bằng số về workspace, điểm kỳ dị, quy hoạch quỹ đạo và hạn chế do sức nặng spindle nằm ở
> [QUY_HOACH_QUY_DAO_KY_DI_WORKSPACE.md](QUY_HOACH_QUY_DAO_KY_DI_WORKSPACE.md).

### 7.1. Jacobian (vận tốc)

$\dot x = J(q)\,\dot q$ với $x = (p_x, p_y, p_z, \varphi)$. Đạo hàm các công thức ở mục 4.1:

$$
\frac{\partial p}{\partial q_1} = \begin{bmatrix}-\rho s_1 + d_2 c_1\\ \rho c_1 + d_2 s_1\\ 0\end{bmatrix},\qquad
\frac{\partial p}{\partial q_k} = \begin{bmatrix}\sigma_k c_1\\ \sigma_k s_1\\ \zeta_k\end{bmatrix}\ (k = 2,3,4),\qquad
\frac{\partial\varphi}{\partial q} = (0, 1, 1, 1)
$$

| $k$ | $\sigma_k = \partial\rho/\partial q_k$ | $\zeta_k = \partial p_z/\partial q_k$ |
|---|---|---|
| 2 | $-(a_2 s_2 + a_3 s_{23} + d_t s_\varphi)$ | $a_2 c_2 + a_3 c_{23} + d_t c_\varphi$ |
| 3 | $-(a_3 s_{23} + d_t s_\varphi)$ | $a_3 c_{23} + d_t c_\varphi$ |
| 4 | $-d_t s_\varphi$ | $d_t c_\varphi$ |

Định thức: $\lvert\det J\rvert = \lvert\rho\rvert\, a_2\, a_3\, \lvert\sin q_3\rvert$ (đúng cả khi $d_2 \ne 0$, đã kiểm
bằng số). Ứng dụng: IK vận tốc $\dot q = J^{-1}\dot x$, và tĩnh học $\tau = J^{\mathsf T}F$ (mô-men khớp do lực cắt).

### 7.2. Điểm kỳ dị ($\det J = 0$)

| Điều kiện | Ý nghĩa | Hậu quả |
|---|---|---|
| $\sin q_3 = 0$ | Cẳng tay thẳng hàng với tay trên (duỗi hết / gập hết) | Hai nghiệm khuỷu trùng nhau; không đi được theo hướng kính |
| $\rho = 0$ | Mũi dao nằm trên vòng tròn bán kính $\lvert d_2\rvert$ quanh trục đế | Hai nhánh vai trùng nhau; $q_1$ đổi rất nhanh |

Gần điểm kỳ dị, vận tốc khớp có thể rất lớn, nên quỹ đạo phải tránh các vùng này hoặc giảm tốc độ.

### 7.3. Không gian làm việc, quỹ đạo

- Không gian làm việc: quét $(q_2, q_3, q_4)$ để có miền $(\rho, z)$ trong mặt phẳng tay, rồi quay quanh trục đế theo
  mục 5.2. Xem [robot/workspace.py](../robot/workspace.py).
- Quỹ đạo khớp (ví dụ minh họa): đa thức bậc 5 $s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5$, nên vận tốc và gia tốc ở hai đầu bằng 0. Planner trên máy thật dùng bậc 7 (jerk cũng bằng 0 ở hai đầu), xem [QUY_HOACH_QUY_DAO_PC_PLC.md](QUY_HOACH_QUY_DAO_PC_PLC.md).
- Quỹ đạo phay (đường thẳng, đường tròn): giải IK từng điểm, chọn nghiệm gần điểm trước. Xem
  [make_trajectory.m](../../Matlab_Simulation/make_trajectory.m).

### 7.4. Động lực học (tuỳ chọn)

$M(q)\ddot q + C(q,\dot q)\dot q + g(q) = \tau$ với $M$ kích thước $4\times4$. $g_1 = 0$ vì trục J1 thẳng đứng. Khối
lượng spindle cộng vào khâu 4; mô-men cản quay của trục cắt do driver spindle chịu, không vào $\tau$. Tính số bằng
Simscape: `Matlab_Simulation/run_dynamics.m`.

---

## 8. Kiểm chứng

| Nội dung | Phương pháp | Kết quả |
|---|---|---|
| Ma trận DH ↔ công thức hình học | Nhân ký hiệu $A_1A_2A_3A_4T_z(d_t)$ bằng sympy | Trùng mục 4.1 |
| IK | 2000 tư thế ngẫu nhiên: FK → IK, so với góc ban đầu | Sai số lớn nhất ≈ 6×10⁻¹³ rad |
| FK so với CAD | FK(tư thế lắp ráp) so với mũi dao / trục spindle đo trong file STEP | Lệch 0.04 mm / 0.03° |
| Jacobian, $\det J$ | So với sai phân trung tâm | Khớp |
| Simscape Multibody | Mũi dao, trục spindle Simscape so với FK ở cùng góc khớp | ≈10⁻¹² mm, ≈10⁻⁶° |
| Ví dụ mục 4.4, 5.10 | Chạy `Robot.fk`, `Robot.ik_all`, `robot_fk.m`, `robot_ik.m` | Trùng từng số |

---

## 9. Tóm tắt công thức (góc DH, hệ DH/CAD)

**FK**

$$
\varphi = q_2 + q_3 + q_4,\qquad \rho = a_1 + a_2c_2 + a_3c_{23} + d_tc_\varphi
$$

$$
p = \big(\rho c_1 + d_2 s_1,\ \ \rho s_1 - d_2 c_1,\ \ d_1 + a_2s_2 + a_3s_{23} + d_ts_\varphi\big),\qquad
a = (c_1c_\varphi,\ s_1c_\varphi,\ s_\varphi)
$$

**IK**

$$
\rho = \pm\sqrt{p_x^2 + p_y^2 - d_2^2},\qquad q_1 = \operatorname{atan2}(p_y, p_x) - \operatorname{atan2}(-d_2, \rho),\qquad
\psi = \operatorname{atan2}(\sin\text{pitch},\ \operatorname{sgn}\rho\cos\text{pitch})
$$

$$
r_w = \rho - a_1 - d_t\cos\psi,\quad z_w = p_z - d_1 - d_t\sin\psi,\quad
\cos q_3 = \frac{r_w^2 + z_w^2 - a_2^2 - a_3^2}{2a_2a_3}
$$

$$
q_2 = \operatorname{atan2}(z_w, r_w) - \operatorname{atan2}(a_3s_3,\ a_2 + a_3c_3),\qquad q_4 = \psi - q_2 - q_3
$$

**Đổi góc**: $q^{\text{DH}} = q^{\text{thực}} + (-90°, 90°, -90°, -90°)$; **đổi hệ**: $y^{\text{thực}} = -y^{\text{DH}}$.
