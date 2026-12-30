# 28_12 – Servo MR-J3-B không giữ parameter sau khi tắt / bật nguồn

2026-12-27, để làm ngày 28/12 · Nguồn: sổ tay MR-J3-□B SH(NA)030051-D, sổ tay QD75MH IB(NA)-0300117-B (số trang = trang file PDF, link ở cuối `siet_ren_theo_torque.md`), các file `Mitsubishi_Code/st/*.st` · Độ tin cậy: cơ chế **đã đọc trong sổ tay**; nguyên nhân: **khớp với ảnh chụp dự án GX (mục 1), chưa kiểm trên máy**; tên menu GX Works2 viết theo hiểu biết chung.

Áp dụng cho driver **spindle MR-J3-10B** (Axis 1 của QD75MH4, U02). Không áp dụng cho J4: driver MR-J3-10**A** tự lưu parameter trong driver.

## 1. Kết luận

Khả năng cao nhất: parameter được sửa bằng **MR Configurator** thay vì sửa ở **QD75MH4**. Với dòng -B, mỗi lần bật nguồn hoặc reset CPU, QD75MH4 gửi bộ parameter trong **flash ROM** của nó xuống driver (QD75MH trang 104, 354). Sổ tay MR-J3-B trang 118 ghi rõ: tắt rồi bật nguồn thì giá trị đặt bằng MR Configurator mất hiệu lực, giá trị của bộ điều khiển có hiệu lực.

Đây là hoạt động bình thường, không phải driver hỏng.

**Ca cụ thể (ảnh chụp 27/12):** PA04 đặt `0100` để hết cảnh báo E6, bật lại nguồn thì về `0000`. Trong GX Works2, `Servo_Parameter` > Axis #1 > Function selection A-1 > **Forced stop input selection** đang là `0:Valid`. Đây chính là PA04 (Pr.104, QD75MH trang 163), nên mỗi lần bật nguồn QD75MH4 lại gửi `0000` xuống. Sửa: chọn **`1:Invalid`** ở ô này rồi ghi flash theo mục 4.

**E6 nghĩa là đầu vào dừng khẩn EM1 của driver đang hở** (MR-J3-B trang 182). Đặt `1:Invalid` thì driver bỏ qua EM1: nút dừng khẩn nối vào EM1 không còn dừng được spindle. Cách an toàn hơn là đấu nút dừng khẩn thường đóng vào EM1 và giữ `0:Valid`. Nếu vẫn tắt EM1, cần có cách cắt điện spindle bằng phần cứng, không qua PLC.

## 2. Ghi lại trước khi sửa

| Cần biết | Điền vào |
|---|---|
| Parameter bị mất (số PA / PB / PC) | PA04 (Pr.104) |
| Giá trị muốn đặt | `0100` = `1:Invalid` |
| Giá trị sau khi bật lại nguồn | `0000` = `0:Valid` |
| Sửa bằng phần mềm nào | |
| Mã lỗi trên driver (AL.) | E6 |

## 3. Tìm nguyên nhân

| Dấu hiệu | Nguyên nhân | Làm |
|---|---|---|
| Sửa bằng MR Configurator, bật lại thì về số cũ | QD75MH4 ghi đè | Mục 4 |
| Sửa trong QD75MH4, vẫn mất sau khi tắt nguồn | Chỉ ghi bộ nhớ đệm, chưa ghi flash ROM | Mục 4, chú ý bước 6 |
| Số đã lưu đúng nhưng máy chưa chạy theo | Parameter cần tắt / bật nguồn mới có hiệu lực | Tắt / bật nguồn driver |
| Luôn về một số cố định dù đã ghi flash | Có chương trình ghi lại lúc khởi động | Tìm trong dự án GX. Các file ST của dự án **không** ghi vùng servo parameter |
| Driver báo **AL.37** | Số ngoài khoảng cho phép, driver lỗi, hoặc EEP-ROM bị ghi quá 100.000 lần (trang 179) | Kiểm số đặt trước, sau cùng mới thay driver |
| Mất **vị trí gốc**, không phải parameter | Pin MR-J3BAT hoặc PA03 (encoder tuyệt đối) | Việc khác, không làm theo tài liệu này |

## 4. Sửa đúng cách

**Chuẩn bị**

1. Trả mũi về gá, robot ở HOME, **đỡ tay máy**, không ai trong vùng robot. Đóng GUI và chương trình Python.
2. Mở đúng dự án .gxw đang chạy, `Save As` ra file mới. Đọc Servo Parameter hiện có của QD75MH4 và **chụp màn hình** để có số cũ.

**Đặt số mới**

3. GX Works2: QD75MH4 > Servo Parameter > **Axis 1**, sửa đúng parameter ở mục 2. Mỗi lần chỉ sửa một số.
4. Kiểm **Pr.100 Servo series** đang chọn MR-J3-B, khác 0. Bằng 0 thì module không bắt đầu giao tiếp với driver (trang 163).

**Ghi**

5. Chuyển CPU sang **STOP**. Flash ROM chỉ ghi được khi PLC READY (Y020) OFF (trang 672), mà chương trình đang giữ `Y020 := SM400`, tức luôn ON khi CPU chạy.
6. `Online > Write to PLC`, tab Intelligent Function Module, chọn QD75MH4, Servo Parameter và **Flash ROM**.
7. **Không tắt nguồn, không reset CPU khi đang ghi**: có thể mất dữ liệu trong flash (trang 358).

**Kiểm**

8. Tắt nguồn PLC và driver, chờ đèn tắt hẳn, bật lại, đưa CPU về RUN.
9. Đọc lại Servo Parameter từ QD75MH4: phải là số mới.
10. Đọc lại bằng MR Configurator (chỉ đọc): phải trùng với QD75MH4.
11. Tắt / bật nguồn thêm một lần, kiểm lại. Vẫn đúng là xong.
12. Xác nhận gốc robot lại, thử spindle **không mũi** ở tốc độ thấp trước khi chạy bình thường.

**Quay lại:** đặt lại số trong ảnh chụp ở bước 2, làm lại bước 5–11.

## 5. Tránh lặp lại

- Đặt parameter spindle ở **QD75MH4**, chỉ dùng MR Configurator để xem và đo.
- Số tìm được bằng auto tuning hay MR Configurator phải chép vào QD75MH4 rồi ghi flash. Module có thể tự cập nhật bộ nhớ đệm nhưng **không tự ghi flash** (trang 794).
- Không cho chương trình PLC ghi flash liên tục: tối đa 100.000 lần (trang 672).

## 6. Đánh giá các servo parameter khác (Axis #1)

Theo ảnh chụp dự án GX ngày 27/12 và sổ tay, chưa kiểm trên máy. **Chưa cần sửa số nào khác để siết ren bằng torque**: giới hạn torque do chương trình PLC đặt lúc siết (`U02\G1552`), không nằm trong bảng servo parameter.

| Parameter | Đang là | Đánh giá |
|---|---|---|
| Servo series (Pr.100) | `1:MR-J3-B` | Đúng |
| Forced stop input selection (PA04) | `0:Valid` | Xem mục 1 |
| Gain adjustment mode (PA08) | `1`: Auto tuning mode 1 | Giữ khi spindle chạy êm; có thể cần đổi, xem dưới |
| Auto tuning response (PA09) | 12 | Giữ. Spindle rung hoặc hú thì giảm dần (trang 124) |
| In-position range (PA10) | 100 pulse | Giữ |
| PA11, PA12 | 1000.0 % | Mục của nhà sản xuất ở dòng -B, không chỉnh |
| Rotation direction (PA14) | 0 | Giữ. Đổi là đảo chiều siết / nhả |
| Load inertia ratio (PB06) | 7.0 | Số mặc định, chưa phải số đo của máy này |
| Error excessive alarm level (PC01) | 3 vòng | Giữ. Lúc chạm chỉ giữ khoảng 0,2 s ở 20 v/ph, tức khoảng 0,07 vòng |

**Khi nào đổi PA08:** Auto tuning mode 1 có thể ước lượng sai quán tính tải khi có lực cản đột ngột (MR-J3-B trang 148, 149), giống lúc mũi chạm cuối ren hoặc ăn vào phôi. Nếu spindle rung, hú hoặc tốc độ không đều:

1. Thử giảm PA09 trước.
2. Chưa hết thì chuyển sang **Auto tuning mode 2** và đặt đúng tỉ số quán tính ở PB06. Mode 2 không tự ước lượng số này.
3. Sửa trong QD75MH4 rồi ghi flash như mục 4. Không đổi cùng lúc với PA04, để biết thay đổi nào gây ra kết quả.

## 7. Kết quả ngày 28/12

| Việc | Kết quả |
|---|---|
| Nguyên nhân tìm được | |
| Parameter đã sửa (cũ → mới) | |
| Đúng sau 2 lần tắt / bật nguồn | |
| Spindle chạy thử không mũi | |

## 8. Ba nút STOP, START, RESET qua chân DOG của QD75D4

Nguồn: sổ tay QD75P/QD75D SH(NA)-080058-V (link ở cuối mục, số trang = trang file PDF) và chương trình trong dự án. Chân và địa chỉ: **đã đọc trong sổ tay**. Cách hoạt động: **đã viết code, đạt trên PLC giả; 28/12 đã đấu 3 nút và nạp PLC thật, D380 đúng cả 3 nút (người dùng báo); chưa thử dừng / về HOME khi robot chạy**.

Dùng chân DOG vì chưa có module input phù hợp. DOG chỉ có tác dụng khi chạy lệnh tìm gốc (OPR), máy này không dùng OPR. Đây là phần của **QD75D4** (4 khớp), không phải QD75MH4 của spindle.

### 8.1 Chân đấu

Số trục khác số khớp, đấu theo **số trục**.

| Nút | Trục | Khớp | Chân DOG | Chân COM | PLC đọc | Tiếp điểm | Lúc nhả → lúc nhấn |
|---|---|---|---|---|---|---|---|
| **STOP** | Axis 1 | J2 | 1A3 | 1A6 hoặc 1A7 | `U0A\G816` bit 6 | Thường đóng (NC) | 1 → 0 |
| **START** | Axis 2 | J1 | 1B3 | 1B6 hoặc 1B7 | `U0A\G916` bit 6 | Thường mở (NO) | 0 → 1 |
| **RESET** | Axis 3 | J4 | 2A3 | 2A6 hoặc 2A7 | `U0A\G1016` bit 6 | Thường mở (NO) | 0 → 1 |
| Dự phòng | Axis 4 | J3 | 2B3 | 2B6 hoặc 2B7 | `U0A\G1116` bit 6 | | |

- Chân bắt đầu bằng **1** ở giắc **phải**, bằng **2** ở giắc **trái** (trang 83). Xem hình ở trang này trước khi hàn.
- Mạch mỗi nút: một cực nguồn 24 V DC → nút → DOG; cực còn lại → COM. COM nhận cả hai cực (trang 86). Nếu COM đã có dây thì giữ nguyên cực đang dùng.
- Mỗi đầu vào khoảng 5 mA ở 24 V (trang 80), nối nút trực tiếp được, không cần cầu đấu trung gian.
- STOP dùng NC để đứt dây hoặc mất nguồn 24 V cũng thành dừng.
- Cột cuối đúng khi `Pr.22` bit 6 = 0 (logic âm, mặc định; địa chỉ 31 / 181 / 331, trang 641). Dự án chưa ghi giá trị đang cài, cần xem trong GX Works2. Không đổi các bit khác của Pr.22.
- **Không nối nhầm sang chân 1A4 / 1B4 / 2A4 (STOP của QD75D4).** Khi QD75 tự dừng mà không báo lỗi, `P_TRAJ` có thể ghi nhận là đã chạy xong.

**Đầu vào dự phòng: chân CHG (lệnh ngoài).** Khi cần thêm nút ngoài 4 chân DOG, dùng tiếp 4 chân này:

| Trục | Khớp | Chân CHG | Chân COM | PLC đọc | `Cd.8` (phải = 0) |
|---|---|---|---|---|---|
| Axis 1 | J2 | 1A5 | 1A6 hoặc 1A7 | `U0A\G816` bit 4 | `U0A\G1505` |
| Axis 2 | J1 | 1B5 | 1B6 hoặc 1B7 | `U0A\G916` bit 4 | `U0A\G1605` |
| Axis 3 | J4 | 2A5 | 2A6 hoặc 2A7 | `U0A\G1016` bit 4 | `U0A\G1705` |
| Axis 4 | J3 | 2B5 | 2B6 hoặc 2B7 | `U0A\G1116` bit 4 | `U0A\G1805` |

- **`Cd.8` phải bằng 0** (mặc định, trang 221): module bỏ qua lệnh ngoài, PLC chỉ đọc trạng thái nút. Nếu bằng 1, nhấn nút có thể **khởi động trục, đổi tốc độ hoặc bỏ qua bước**, tùy `Pr.42`. Không thấy chương trình trong dự án ghi các ô này; vẫn cần xem giá trị thật trên máy trước khi đấu.
- Cách đấu giống DOG: 24 V DC, chung chân COM với DOG cùng trục. Mức logic theo `Pr.22` bit 4 (0 = logic âm, mặc định).
- Chân CHG nằm ngay cạnh chân STOP (1A4 / 1B4 / 2A4 / 2B4), chú ý khi hàn.
- Ưu tiên DOG cho STOP, START, RESET. CHG chỉ để mở rộng, ví dụ công tắc cửa.

### 8.2 Kiểm trước khi đấu

1. **Cảm biến gốc PM-L25:** tài liệu phần cứng ghi DOG dành cho 4 cảm biến này, nhưng không ghi đã đấu dây hay chưa. Nếu chân DOG đã có dây thì ghi lại rồi tháo ra, không đấu chung với nút.
2. **Loại giắc:** 40 chân, A6CON1 / A6CON4 (hàn) hoặc A6CON2 (bấm) (trang 97). Hai giắc này cũng mang dây xung của các trục, nên không để chạm chân bên cạnh.
3. **Tên module trên nhãn:** QD75D4 cập nhật trạng thái mỗi 56,8 ms, QD75D4**N** mỗi 0,9 ms (trang 204). Con số này chưa gồm thời gian quét PLC và thời gian giảm tốc.

### 8.3 Chức năng (đã viết code 28/12, mới chạy trên PLC giả)

| Nút | Làm gì | Điều kiện |
|---|---|---|
| **STOP** | Dừng 4 trục và spindle, **chốt lại** (M323): nhả nút vẫn không chạy tiếp, job phải dừng hẳn. Servo vẫn giữ lực, không mất xác nhận gốc | Luôn có tác dụng, PLC tự xử lý. Đứt dây cũng là STOP |
| **START** | Bật M110, M111, M116 (thay việc ép tay trong GX Works2), xóa chốt E-stop / cửa lúc bật nguồn, nhả chốt STOP. **Robot không chạy**, nhưng servo spindle sẽ bật | Vừa nhấn, STOP đã nhả ít nhất 0,5 giây, robot đứng yên. PLC tự xử lý |
| **RESET** | Giữ 2 giây: PLC xóa lỗi, sau đó GUI rút mũi thẳng lên rồi đưa robot về HOME. **Robot sẽ chuyển động** | Xem bên dưới |

- **START không đo gì cả.** Nó chỉ thay lời xác nhận "E-stop và cửa đã ổn", người bấm phải tự kiểm. Khi có tín hiệu thật thì điền `IO_MAP`, START sẽ thôi ghi các bit đó.
- **RESET, phần xóa lỗi:** PLC tự làm, không cần GUI. Bỏ qua khi STOP đang nhấn, robot / spindle đang chạy hoặc PC đang chạy job. Nguyên nhân còn thì lỗi chốt lại.
- **RESET, phần về HOME:** cần GUI mở ở tab CALIBRATION / VẬN HÀNH và nối được PLC. Ô "Nghe nút RESET" mặc định bật; robot dừng / lỗi thì GUI tự nghe. Giữ nút 2 giây = đồng ý: robot **tự rút lên rồi về HOME, không hỏi yes** (override tối đa 0,2). Từ chối khi còn lỗi, chưa xác nhận gốc (D325 khác 3), D520 = 1 hoặc mô hình báo va chạm. Nhả STOP khoảng 1 giây rồi mới giữ RESET (PLC cần STOP nhả ít nhất 0,5 giây).
- **Sau khi bật nguồn PLC:** bấm START, rồi "Xác nhận gốc" trên GUI. Chưa xác nhận gốc thì RESET không về HOME được.
- **STOP lúc spindle đang xoay / siết ren:** spindle vào trạng thái lỗi 9, cần RESET. Mũi đang trong cụm gá thì làm theo "Rút an toàn".
- **Mũi đang nằm trong lỗ khoan:** khi rút, spindle **không quay**. Mũi kẹt hoặc đã va chạm thì **không giữ RESET**, xử lý bằng tay.
- STOP không dùng M110, vì M110 làm mất xác nhận gốc và tắt servo spindle.
- Đã dùng DOG làm nút thì **không chạy OPR** nữa: module sẽ hiểu nút là cảm biến gốc.

**Nạp PLC: chỉ nạp sau khi đã đấu dây và thấy `G816` bit 6 = 1 lúc nhả nút.** Chưa đấu STOP thì PLC hiểu là đang nhấn STOP và từ chối mọi chuyển động. Nạp lại 6 chương trình trong `Mitsubishi_Code/st/`: `01_P_IN`, `02_P_SAFE`, `03_P_CMD`, `04_P_TRAJ`, `06_P_FAULT`, `08_P_SPINDLE`. Sao lưu bản cũ: `_backup/truoc_3_nut_20261228/`; giữ thêm file .gxw đang dùng.

**STOP này không thay nút dừng khẩn.** Nó phụ thuộc PLC và không cắt điện. Vẫn cần nút dừng khẩn riêng, đấu cứng vào EM1 / EM2 của cả 5 driver. Trước khi thử nút dừng khẩn phải **đỡ tay máy**, vì chưa xác nhận J2 / J3 có phanh.

### 8.4 Thứ tự thử

1. Robot ở HOME, đỡ tay máy, đóng GUI và Python. **Tắt nguồn PLC, driver và nguồn 24 V** trước khi tháo giắc.
2. Đấu riêng nút STOP vào Axis 1. Đo thông mạch: đúng chân, không chạm chân bên cạnh.
3. Bật nguồn, chưa chạy robot. GX Works2 > Buffer Memory Batch Monitor, xem `U0A\G816`: nhả nút thì bit 6 = 1, nhấn thì bit 6 = 0.
4. Rút dây nút: bit 6 phải về 0.
5. Đúng rồi thì tắt nguồn, đấu START và RESET, kiểm `G916`, `G1016` tương tự.
6. Nạp 6 chương trình ST (mục 8.3), chuyển PLC STOP → RUN. Xem `D380`: 100 = không nút nào nhấn, 101 = STOP, 102 = START, 104 = RESET.
7. Bấm START: M110, M111, M116, M100 = 1. Robot đứng yên. Xác nhận gốc trên GUI.
8. Chạy một đoạn ngắn, override thấp, bấm STOP: robot dừng, M104 vẫn = 1, nhả nút vẫn không chạy tiếp.
9. Robot ở vị trí thoáng, giữ RESET 2 giây: robot tự rút lên rồi về HOME, tay để sẵn ở nút STOP.

### 8.5 Kết quả

28/12, người dùng báo: `D380` = 100 khi không nhấn, nhấn STOP / START / RESET đều đúng.

| Việc | Kết quả |
|---|---|
| Tên module (QD75D4 hay QD75D4N) | |
| Chân DOG đã có dây PM-L25 chưa | |
| Pr.22 bit 6 của Axis 1 / 2 / 3 | |
| `G816` bit 6: nhả / nhấn / rút dây | |
| `G916` bit 6: nhả / nhấn | |
| `G1016` bit 6: nhả / nhấn | |
| Nếu dùng CHG: `Cd.8` của trục đó (phải = 0) | |

Sổ tay: https://dl.mitsubishielectric.com/dl/fa/document/manual/plc/sh080058/sh080058v.pdf
