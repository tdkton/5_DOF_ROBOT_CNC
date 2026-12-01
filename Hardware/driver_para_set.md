# Cài tham số driver servo (MR-JE-40A ×3, MR-J3-10A ×1)

Tài liệu này gom **toàn bộ tham số cần cài trong driver** để driver nhận xung từ QD75D4 và chạy đúng số liệu của dự án.
**Cách đặt tỉ số điện tử đã CHỐT: PA05 = 10 000** (*No. of command input pulses per revolution*) cho cả 4 driver. **PA06 / PA07 (CMX / CDV)** chỉ là phương án dự phòng, không dùng song song (xem mục 2).

Nguồn: [Truyen_Dong_QD75_Driver_HopSo.md](Truyen_Dong_QD75_Driver_HopSo.md) (quy đổi xung), [../Safety.md](../Safety.md)
mục 8.5 (giới hạn mô-men, AL.52, PB03), ảnh [Servo_Config_Driver.png](Hardware_Configuration/Servo_Config_Driver.png)
(Axis 1, MR Configurator2), [Hardware_Design.md](Hardware_Design.md).

> **Quy ước:** tên tham số trong MR Configurator2 là chắc, **số hiệu PAxx/PBxx/PCxx tôi nhớ theo manual** nên có thể lệch
> giữa MR-JE-A và MR-J3-A. Khi cài, tìm theo **tên** và đối chiếu số hiệu. Tham số có dấu `*` chỉ có hiệu lực sau khi
> **tắt rồi bật lại nguồn driver**.

---

## 1. Ánh xạ trục – khớp – driver

| Trục QD75 | Khớp | Driver | Tủ | Hộp số N | Motor (chưa xác nhận nhãn) | Encoder (xung/vòng) |
|---|---|---|---|---|---|---|
| Axis 1 | J2 (vai) | MR-JE-40A | driver 3 | 1:100 | 400 W, HG-KN43 hoặc HG-KR43 | 131 072 (17 bit) hoặc 4 194 304 (22 bit) |
| Axis 2 | J1 (đế) | MR-JE-40A | driver 4 | 1:120 | 400 W, như trên | như trên |
| Axis 3 | J4 (cổ tay) | **MR-J3-10A** | driver 1 | 1:20 | 100 W, HF-KP13 | 262 144 (18 bit) |
| Axis 4 | J3 (khuỷu) | MR-JE-40A | driver 2 | 1:100 | 400 W, như trên | như trên |

**Việc cần làm trước:** đọc nhãn motor (HG-KN43 hay HG-KR43). Dòng MR-JE thường đi với HG-KN (17 bit). HG-KR (22 bit) là motor của
MR-J4, nên nhãn "HG-KR43" trong CAD cần kiểm lại. Encoder quyết định giá trị PA06/PA07 ở mục 2.
Ngoài ra kiểm tra J4 là **MR-J3-10A** (nhận xung) chứ không phải **10B** (SSCNET, không nhận xung).

---

## 2. Tỉ số điện tử: CHỐT dùng PA05 = 10 000, PA06/PA07 là dự phòng

> **Quyết định (chốt):** đặt **PA05 = 10 000** trên cả 4 driver. Lý do:
> 1. Ảnh cấu hình thật của Axis 1 (MR-JE-40A) đã đang ở PA05 = 10 000 (`Servo_Config_Driver.png`): không phải đổi thêm gì.
> 2. Driver tự tính theo độ phân giải encoder, nên **không phải biết motor là 17 hay 22 bit** (nhãn motor vẫn chưa xác nhận: HG-KN hay HG-KR). Cách PA06/PA07 sai ngay nếu đoán nhầm encoder.
> 3. [Safety.md](../Safety.md) 8.5.3, 8.7 và [Truyen_Dong_QD75_Driver_HopSo.md](Truyen_Dong_QD75_Driver_HopSo.md) 1.3, 8 đã viết theo PA05 = 10 000; `config.ini` `pulse_per_rev = 10000` cũng khớp.
>
> **Chỉ dùng MỘT cách.** Khi PA05 ≠ 0 thì PA06/PA07 bị driver bỏ qua (MR-J3-10A), và MR-JE chọn bằng PA21 chữ số 0 (1 = dùng PA05, 0 = dùng PA06/PA07).
>
> **Trạng thái:** Axis 1 đã xác nhận bằng ảnh. **Axis 2, 3, 4 chưa có ảnh/xác nhận** (nhất là MR-J3-10A của J4): đọc lại bằng MR Configurator2 rồi ghi vào bảng ở mục 8. Dù cách nào, phép thử nghiệm thu bắt buộc là **+10 000 xung = đúng 1 vòng motor** (mục 2, cuối).
>
> **Dùng PA06/PA07 chỉ khi** PA05 không nhập được hoặc cần tỉ số lạ; khi đó đọc phần "Phương án dự phòng" bên dưới.

### Cách đặt chính: PA05 = 10 000 trong MR Configurator2

**Các bước** (hộp thoại *Electronic Gear Setting*, mở từ *Parameter Setting → Position control → Electronic Gear*):

1. Mục *Electronic gear selection*, chọn **No. of cmd. input pulses per revolution (\*FBP)**. Việc này tương ứng với PA21 chữ số 0 = 1 trên MR-JE.
2. Ô **No. of cmd. input pulses per revolution (\*FBP)** nhập **10000** (khoảng cho phép 1000 đến 1 000 000).
3. Hai ô *Electronic gear numerator/denominator* bị làm xám (hiện 1 và 2): giá trị không dùng, không ảnh hưởng.
4. Kiểm tra: ô **No. of cmd. pulses per revolution** phải hiện **10000 pulse/rev**; ô **Motor encoder resolution** cho biết encoder thật (Axis 1: **131072** = 17 bit). *Upper speed limit* 6000 r/min, *Input frequency* 1 Mpulse/s.
5. **OK**, *Write*, **tắt rồi bật nguồn driver**, *Read* lại để chắc.

| Driver | Cách đặt PA05 |
|---|---|
| **MR-JE-40A** (Axis 1, 2, 4) | Chọn *No. of cmd. input pulses per revolution* và PA05 = 10000 (PA21 chữ số 0 = 1). **Không cần** sửa PA06/PA07 |
| **MR-J3-10A** (Axis 3, J4) | PA05 = **10000**. Khi PA05 khác 0, PA06/PA07 tự bị bỏ qua |

Đọc ô *Motor encoder resolution* của từng driver: nếu không phải 131 072 (MR-JE) hoặc 262 144 (MR-J3) thì motor khác giả định ở mục 1 (không ảnh hưởng PA05 nhưng ảnh hưởng độ phân giải/AL.52).

---

### Phương án dự phòng: PA06 / PA07 (CMX / CDV)

Mục tiêu: **10 000 xung lệnh từ QD75 = 1 vòng motor**.

$$
\frac{CMX}{CDV} = \frac{\text{số xung encoder trên 1 vòng motor}}{10\,000}
$$

Rút gọn phân số bằng cách chia cho 16 (vì 10 000 = 2⁴ · 625):

| Encoder | Xung/vòng | CMX / CDV | **PA06 (CMX)** | **PA07 (CDV)** |
|---|---|---|---|---|
| 17 bit (HG-KN, MR-JE) | 131 072 | 131072 / 10000 = 8192 / 625 | **8192** | **625** |
| 18 bit (HF-KP, MR-J3) | 262 144 | 262144 / 10000 = 16384 / 625 | **16384** | **625** |
| 22 bit (HG-KR, MR-J4, chỉ nếu motor thật là loại này) | 4 194 304 | 4194304 / 10000 = 262144 / 625 | 262144 | 625 |

Các giá trị đều nằm trong giới hạn nhập (1 đến 16 777 215) và trong khoảng tỉ số cho phép của driver.

### Bảng cài theo từng trục (giả định HG-KN 17 bit cho MR-JE)

| Trục | Driver | PA06 | PA07 |
|---|---|---|---|
| Axis 1 (J2) | MR-JE-40A | 8192 | 625 |
| Axis 2 (J1) | MR-JE-40A | 8192 | 625 |
| Axis 3 (J4) | MR-J3-10A | 16384 | 625 |
| Axis 4 (J3) | MR-JE-40A | 8192 | 625 |

### (Chỉ khi dùng dự phòng) Tắt PA05 để PA06/PA07 có hiệu lực

Ảnh [Servo_Config_Driver.png](Hardware_Configuration/Servo_Config_Driver.png) cho thấy driver Axis 1 đang dùng
*"Number of command input pulses per revolution = 10000"* (PA05). Nếu chuyển sang PA06/PA07, phải tắt cách đó, nếu không PA06/PA07 bị bỏ qua:

| Driver | Việc cần làm |
|---|---|
| **MR-JE-40A** | **PA21 chữ số 0 = 0** (chọn tỉ số điện tử PA06/PA07 thay cho PA05). Trong Configurator2: nút *Electronic Gear* → chọn kiểu nhập CMX/CDV |
| **MR-J3-10A** | **PA05 = 0** (khi PA05 khác 0 thì PA06/PA07 bị bỏ qua) |

### Nếu để mặc định (không đặt gì)

Với cách PA06/PA07, mặc định PA06 = PA07 = 1 thì mỗi xung lệnh chỉ quay 1/131072 vòng (hoặc 1/262144). 10 000 xung chỉ quay khoảng 0,076 vòng
nên JOG gần như không thấy motor nhúc nhích.

### Cách xác nhận bằng thực nghiệm

1. Đặt PA05 (hoặc PA06/PA07 nếu dùng dự phòng), **tắt rồi bật nguồn driver**.
2. Lệnh **+10 000 xung** (JOG hoặc ABS) ở tốc độ thấp. Motor phải quay **đúng 1 vòng** (đánh dấu trên trục motor).
3. Nếu quay không đúng 1 vòng, tính lại: `vòng thực = 10000 × CMX / CDV / xung encoder`. Quay 1/32 hay 32 lần thì nhiều khả năng đã nhầm
   độ phân giải encoder (17 bit hay 22 bit).
4. MR Configurator2 hiển thị số xung lệnh tích lũy (*Cumulative command pulses*): +10 000 xung phải ứng với 1 vòng.

---

## 3. Dạng xung lệnh (khớp QD75)

QD75D4 đang cài **PULSE/SIGN**, **negative logic**; ảnh driver Axis 1 cũng là *Pulse train with sign, Negative logic,
filter 1 Mpulse/s or less*. Phải giữ khớp hai phía.

| Tham số | Giá trị | Ghi chú |
|---|---|---|
| **PA13** Selection of command pulse input form | **Pulse train with sign (PULSE/SIGN)**, **Negative logic**, filter **1 Mpulse/s or less** | Tham số có dấu `*`. Giá trị hex tham khảo: `0111h` (chữ số 0 = 1: có dấu; chữ số 1 = 1: negative logic; chữ số 2 = 1: 1 Mpps). **Đừng đặt positive logic**; hãy đọc lại màn hình *Input Status* trong Configurator2 để chắc |
| **PA14** Rotation direction selection | 0 hoặc 1 | Thử chiều quay (mục 6, bước 4). Chỉ đảo chiều ở **một chỗ**: PA14 của driver, hoặc `dir` trong `PC_Code/config.ini`, hoặc Rotation direction của QD75. Không đảo hai nơi |

**Đấu dây:** QD75D4 là ngõ ra vi sai (line driver). Đấu vào **PP/PG, NP/NG** của CN1, không đấu vào chân OPC (cực thu hở).

---

## 4. Tham số bảo vệ và chất lượng chuyển động

Giá trị cho **bậc A** (chạy từng trục lần đầu). Nâng dần theo bậc B, C, D theo [../Safety.md](../Safety.md) 8.5.

| Tham số | Axis 1 (J2) | Axis 2 (J1) | Axis 3 (J4) | Axis 4 (J3) | Ghi chú |
|---|---|---|---|---|---|
| **PA11** Forward rotation torque limit | 15 % | 15 % | 30 % | 15 % | Đây là lớp bảo vệ quan trọng nhất cho Harmonic SHF-20 và chi tiết in 3D. Tính theo % mô-men tối đa của motor. Nếu robot không giữ nổi tư thế hoặc báo AL.50/AL.51, tăng mỗi lần 5 % |
| **PA12** Reverse rotation torque limit | 15 % | 15 % | 30 % | 15 % | Như PA11 |
| **PC01** Error excessive alarm level (AL.52) **— chỉ đúng với MR-J3 (J4, Axis 3)**. Với **MR-JE-40A (J1, J2, J3) mức AL.52 là PC43 (ERZ)**; PC01 của MR-JE là *Accel. time const. / JOG operation accel. time const.* (ms), **đừng đặt 1** (đã đối chiếu ảnh thông số J1, 2026-11-30) | 1 vòng (J2: PC43) | 1 vòng (J1: PC43) | 0,2 vòng | 1 vòng (J3: PC43) | J4 cần đổi *Level unit selection* sang 0,1 vòng. Không đặt 0,5 vòng cố định vì độ trễ bám lúc chạy nhanh là 2 đến 3 vòng motor |
| **PA10** In-position range | 20 xung | 20 xung | 20 xung | 20 xung | Đơn vị xung lệnh (*Command input pulse unit*). 100 xung ở J4 là 0,18° ≈ 0,8 mm ở mũi dao |
| **PB03** Position command accel/decel time constant | 50 ms | 50 ms | 50 ms | 50 ms | Phương pháp *Primary delay*. Khử bậc thang 20 Hz của đoạn 50 ms |
| **PA08** Auto tuning mode | giữ mặc định | | | | Chỉ tinh chỉnh sau khi lắp tải thật và chạy bậc A |
| **PA01** Control mode | Position | Position | Position | Position | MR-JE mặc định `1000h`; MR-J3 mặc định `0000h` |

Đặt AL.52 theo độ trễ bám thật: ở bậc A hãy chạy từng trục, đọc *Droop pulses* trong Configurator2 rồi đặt mức = 2,5 × giá trị đo (theo
[../Safety.md](../Safety.md) 8.5.2).

---

## 5. Tín hiệu bắt buộc phải ON để driver chạy

Nếu motor không phản hồi dù xung đã ra, kiểm các điểm sau trước khi nghi ngờ tham số:

| Tín hiệu | Yêu cầu |
|---|---|
| **SON** (servo ON) | ON. Chương trình PLC hiện chưa điều khiển (ghi chú "Chưa làm: servo-on" trong [07_P_OUT.st](../Mitsubishi_Code/st/07_P_OUT.st)) nên có thể phải bật bằng tay hoặc đặt tự bật ở **PD01** (*Input signal automatic ON selection*) |
| **EM2 / EM1** (dừng khẩn) | Đóng (không ở trạng thái dừng khẩn) |
| **LSP / LSN** (giới hạn hành trình) | ON, hoặc cho tự bật bằng PD01. Nếu mở thì servo chỉ chạy được một chiều hoặc không chạy |
| **RD / ALM** | Nối về QD75 (READY drive unit) theo thiết kế; nếu thiếu thì QD75 có thể từ chối Start |
| **CR** (xóa độ lệch) | Từ QD75 sang driver nếu thiết kế có dùng |

---

## 6. Trình tự cài và kiểm tra

1. **Đọc nhãn motor** của từng trục, xác nhận encoder 17 hay 22 bit (mục 1). Xác nhận J4 là MR-J3-10A.
2. Mở MR Configurator2, kết nối từng driver. **Read** toàn bộ tham số hiện tại và lưu bản sao để khôi phục khi cần.
3. Cài theo từng driver:
   - **PA05 = 10000** (mục 2; MR-JE: PA21 chữ số 0 = 1). Chỉ khi dùng dự phòng mới đặt PA06/PA07 và tắt PA05.
   - PA13, PA14 (mục 3).
   - PA10, PA11, PA12, PC01, PB03 (mục 4).
4. Ghi xuống (*Write*), **tắt rồi bật nguồn driver**, rồi **Read** lại để chắc giá trị đã vào.
5. Chạy kiểm tra, **trước khi lắp hộp số**: lệnh **+10 000 xung** ở tốc độ thấp, motor phải quay **đúng 1 vòng**. Kiểm tra từng trục, kể cả J4.
6. **Kiểm tra chiều quay:** JOG nhẹ, so với chiều dương trong mô phỏng. Ngược chiều thì đảo ở một nơi (mục 3, PA14).
7. Lắp hộp số, JOG +5° từng trục, đo góc khớp thực. Sai số phải dưới 1 %. Kiểm tra bậc A theo [../Safety.md](../Safety.md) 8.7.

---

## 7. Nếu JOG vẫn chạy rất chậm hoặc chỉ nhích vài xung

| Dấu hiệu | Nguyên nhân thường gặp | Cách xử lý |
|---|---|---|
| Cumulative command pulses trong Configurator2 tăng đều nhưng motor gần như đứng | **PA05 chưa đặt 10000** (hoặc PA05 = 0 mà PA06/PA07 còn mặc định 1 / 1; MR-JE: PA21 chữ số 0 chưa đúng) | Mục 2 |
| Cumulative command pulses chỉ tăng 1 đến 2 xung rồi dừng | **Inching Movement Amount** trong màn hình Positioning Test đang khác 0 (inching thay cho JOG) | Đặt về 0 |
| Cumulative command pulses không tăng | Chương trình PLC ghi đè ngõ JOG Y0A8..Y0AF, Y0A4..Y0A7 mỗi vòng quét ([05_P_MANUAL.st](../Mitsubishi_Code/st/05_P_MANUAL.st), [07_P_OUT.st](../Mitsubishi_Code/st/07_P_OUT.st)) | Chuyển PLC sang STOP hoặc gỡ các chương trình đó khi test |
| Tốc độ JOG nhỏ hơn mong đợi | Speed limit (Pr.8) thấp hơn tốc độ JOG đặt, đặc biệt trục 3 chỉ 2 000 pulse/s ở bậc A | Đặt JOG nhỏ hơn hoặc bằng Pr.8 |

---

## 8. Chưa xác nhận

| Điều | Cách xác nhận |
|---|---|
| Nhãn motor (HG-KN43 hay HG-KR43), do đó encoder 17 hay 22 bit | Đọc nhãn motor; Configurator2 cho xem model motor đã nhận |
| J4 là MR-J3-10A hay 10B | Đọc nhãn driver |
| Số hiệu tham số (PA21, PA13, PC01, PB03...) giữa MR-JE-A và MR-J3-A | Tìm theo tên trong MR Configurator2, đối chiếu manual. **Đã thấy khác:** AL.52 là PC43 ở MR-JE, PC01 ở MR-J3 |
| Giá trị hex PA13 `0111h` cho MR-J3-A | Xem màn hình *Input Status*: phải hiện *Pulse train with sign, Negative logic, 1 Mpulse/s* |
| Ba driver còn lại ngoài Axis 1 chưa có ảnh chụp tham số | Chụp và đối chiếu từng driver sau khi cài |

**Đã thống nhất (cập nhật):** cách đặt tỉ số điện tử là **PA05 = 10 000** (mục 2). [../Safety.md](../Safety.md) mục 8.5.3, 8.7 bước 1 và
[Truyen_Dong_QD75_Driver_HopSo.md](Truyen_Dong_QD75_Driver_HopSo.md) mục 1.3, 8 vốn đã viết "PA05 = 10 000" nên **không cần sửa**.
Việc còn lại: xác nhận Axis 2, 3, 4 (đọc bằng MR Configurator2) và ghi kết quả vào bảng dưới.

| Trục | Driver | PA05 đọc được | *Motor encoder resolution* | +10 000 xung = 1 vòng? | Ngày / người xác nhận |
|---|---|---|---|---|---|
| Axis 1 (J2) | MR-JE-40A | 10 000 (theo ảnh) | 131 072 (theo ảnh) | chưa thử | |
| Axis 2 (J1) | MR-JE-40A | | | | |
| Axis 3 (J4) | MR-J3-10A | | | | |
| Axis 4 (J3) | MR-JE-40A | | | | |

### Tham số driver J1 đọc được và đã đổi khi dò tiếng kêu (2026-11-30)

Nguồn: ảnh MR Configurator2 do người dùng gửi (phần mềm ghi nhãn cột **"Axis1"** dù đó là driver J1 = QD75 Axis 2; sai lệch đánh số trong phần mềm, người dùng xác nhận). Chỉ đọc từ ảnh, chưa kiểm bằng cách khác.

| Tham số | Giá trị đọc được | Ghi chú |
|---|---|---|
| PA01 / PA05 | 1000 / 10 000 | Chế độ vị trí; 10 000 xung/vòng |
| PA08 (auto tuning) | 0001 lúc đọc; người dùng đã đổi **0002** (auto tuning mode 2) | Mode 1 tự đổi PB06..PB10 liên tục (PB08 từ 31 thành 37,0); mode 2 giữ PB06 cố định |
| PA09 (độ đáp ứng) | 16 lúc đọc; người dùng đã hạ **12 rồi 10**: tiếng kêu nhỏ đi rõ | Càng thấp, gain càng mềm, droop lớn hơn: kiểm Droop pulses khi chạy và khi dừng |
| PB06 | 7,00 lúc đọc (cũ); người dùng đã đặt **24** | 24 là ước lượng của driver lúc ở mode 1 (Monitor *Load inertia moment ratio*); ở mode 2 màn Monitor chỉ hiện số đã nhập |
| PB03 / PB04 | 0 / 0 | PB03 từng đặt 50 ms (tác dụng nhỏ) |
| PB07 / PB08 / PB09 / PB10 | 15,0 / 37,0 / 823 / 33,7 ms | Giá trị tự tính ở mode 1 lúc đọc |
| PA10 | 100 | Chỉ ảnh hưởng tín hiệu in-position, không ảnh hưởng hunting |
| PA11 / PA12 | 15,0 / 15,0 % | Đúng bảng bậc A; hạ từ 100 % làm tiếng nhỏ đi |
| PA13 | **0100** (khác `0111h` ghi ở mục 3) | Ảnh GX Works2 (2026-11-30) cho thấy QD75 **Pulse output mode = 0: PULSE/SIGN** (cả 4 trục); đoán "QD75 xuất CW/CCW" trước đó đã bỏ. Chưa đối chiếu bảng PA13 trong manual MR-JE để biết `0100` có khớp PULSE/SIGN không (docs ghi `0111h`); hai chiều JOG và 10 000 xung = 1 vòng đã đạt nên chưa đổi |
| PA14 | 0 | Đảo chiều: [../docs/direction.md](../docs/direction.md) |
| PC01 / PC02 | 0 / 0 | Là thời gian tăng / giảm tốc của JOG nội bộ (ms) |
| PC43 (AL.52) / PC73 (cảnh báo) | 0 / 0 | 0 = mức mặc định |

Quan sát: JOG nội bộ trong Configurator2 cũng kêu ở 100 r/min và êm ở 300 r/min; GX Works2 kêu ở 10 000 pps (= 60 r/min) và êm ở 50 000 pps (= 300 r/min). Hai phía cùng quy luật "chậm thì kêu" nên nguyên nhân nhiều khả năng là cơ khí ở tốc độ thấp (hộp số, mỡ, ma sát kẹt-trượt); suy luận, chưa kiểm. Quy đổi: 1 r/min = 166,7 xung/s.
