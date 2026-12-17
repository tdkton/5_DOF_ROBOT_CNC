# 26. Kết nối và cấu hình QD75MH4 → MR-J3-10B (không dùng cổng CN3, motor có phanh)

> **Ngày:** 2026-12-17. **Nguồn:** (1) trang Notion "QD75MH4 → MR-J3B" (Docs > PLC > PLC Mitsubishi, sửa lần cuối 2026-11-20, trạng thái "Not started", chưa xác minh); (2) [docs/22](22_SPINDLE_SERVO_MRJ3_QD75MH.md); (3) lời người dùng 2026-12-17: **không đấu chân nào trên CN3** và **động cơ có phanh (thắng)**.
> **Mức tin cậy:** toàn bộ tài liệu này là **[đã đọc tài liệu] + [suy luận]**. **Chưa có gì được kiểm trên thiết bị, chưa có sổ tay MR-J3-B / QD75MH4 trong dự án.** Chỗ nào cần tra sổ tay được ghi rõ "TRA SỔ TAY". Không có số chân, số Pr, mã lỗi nào ở đây được coi là đã xác nhận (CLAUDE.md mục 3.6).
> **Phạm vi:** chỉ phần nối dây và cấu hình servo + module. Chương trình PLC `08_P_SPINDLE`, căn góc lục giác, đơn vị 10000/vòng: xem docs/22 và docs/27.

## 0. Tóm tắt

1. **Đường điều khiển duy nhất** là 1 sợi cáp quang SSCNET III: QD75MH4 `CN1` → servo `CN1A`. Lệnh vị trí/tốc độ, Servo ON, reset lỗi, phản hồi encoder, trạng thái lỗi đều đi trên sợi này. CN3 của servo **không cần** cho việc chạy motor.
2. **Bỏ CN3 làm mất 4 thứ** cần thay thế bằng cách khác: (a) ngõ vào dừng khẩn **EM1** → servo báo **AL.E6** nếu không xử lý; (b) ngõ ra **MBR** điều khiển **phanh**; (c) tín hiệu cảnh báo/lỗi **ALM** ra ngoài; (d) công tắc hành trình/DOG của servo (spindle không cần).
3. **[QUYẾT ĐỊNH 2026-12-17: KHÔNG điều khiển phanh; cấp thẳng 24 V liên tục cho cuộn phanh (phanh luôn nhả), xem mục 4.5; PLC không cần logic phanh].** *(Các câu tiếp theo của dòng này là phân tích trước khi chốt.)* **Phanh là vấn đề chính.** Theo Notion, CN3 bỏ trống chỉ được khi **motor không có phanh cần MBR**. Motor của bạn có phanh, nên phải chọn 1 trong các cách ở mục 4. Phương án khuyến nghị cho ràng buộc "không đấu CN3": **PLC điều khiển rơ-le cấp 24 V cho phanh** (phương án B), nhưng khi đó **phải viết thêm logic phanh** vào PLC, và hiện **chưa có dòng code nào về phanh** trong dự án.
4. **Không có dừng khẩn phần cứng ở servo** khi bỏ EM1. Phải có đường cắt khác (mục 3.2) trước khi quay mũi khoan thật.

## 1. Giả định và điều chưa biết

| # | Giả định / thông tin còn thiếu | Cần làm |
|---|---|---|
| 1 | 1 servo MR-J3-10B duy nhất trên bus SSCNET, là **Axis 1** của QD75MH4, **SW1 = 0** | xác nhận khớp docs/22 mục 1 (rủi ro J4 là 10A hay 10B) |
| 2 | QD75MH4 ở slot I/O **020** (`U02`), cùng khung với Q10UDEH và QD75D4 | đã có trong `.gxw` theo docs/22 |
| 3 | Motor **có phanh**; loại phanh, điện áp cuộn, dòng, có phân cực không: **chưa biết** | đọc nhãn motor / datasheet, ghi vào mục 4.2 |
| 4 | Model motor (HG-KR? HF-KP? khác?) và mã cáp encoder / cáp motor / cáp phanh: **chưa biết** | ghi vào mục 5 |
| 5 | Nguồn servo: 1 pha hay 3 pha 200–230 VAC; có điện trở xả ngoài hay không: **chưa biết** | tra sổ tay MR-J3-10B |
| 6 | Dùng hệ vị trí **tuyệt đối** (pin `MR-J3BAT` ở CN4) hay không | quyết định, xem mục 7 |
| 7 | **Đầu nối 40 chân của QD75MH4** (FLS/RLS/DOG/STOP): bỏ trống hay có đấu? Người dùng chỉ nói về CN3 | tài liệu này giả định **bỏ trống**, xem mục 8.3 |

## 2. Sơ đồ khối (chỉ những gì được nối)

```
 Q10UDEH ──bus khung── QD75MH4 (020, Axis 1)
                           │ CN1
                           │  cáp quang MR-J3BUS□M  (SSCNET III)
                           ▼ CN1A
                    MR-J3-10B  (SW1 = 0)           CN1B: đậy nắp bảo vệ (servo cuối chuỗi)
                     │  │  │  │
        L1 L2 (L3) ──┘  │  │  └── CN4: pin MR-J3BAT (chỉ khi dùng tuyệt đối)
        L11 L21 ────────┘  │
        U V W + PE ────────┼──→ motor
        CN2 ───────────────┴──→ encoder motor
        CN3  ✗  KHÔNG ĐẤU GÌ (DICOM, DOCOM, EM1, DI1..3, MBR, ALM, LA/LB/LZ, MO1/2 đều bỏ)

 Phanh motor: KHÔNG qua MBR/CN3. Cấp 24 V riêng qua rơ-le do PLC điều khiển (mục 4, phương án B).
```

## 3. Bỏ CN3: mất gì, thay bằng gì

Tên tín hiệu theo trang Notion; **số chân CN3 trong Notion mâu thuẫn nhau nên không ghi ở đây** (mục 10). Vì bạn không đấu chân nào, bạn cũng không cần số chân.

| Chức năng trên CN3 | Nếu bỏ trống thì… | Thay bằng | Mức |
|---|---|---|---|
| **DICOM / DOCOM** (24 V cho quang cách ly vào/ra) | Không cần, vì không có tín hiệu vào/ra nào dùng | không cần cấp 24 V vào CN3 | suy luận |
| **EM1** (dừng khẩn, NC) | Servo hiện **AL.E6** (Notion) và **không bật được** | Mục 3.1 | Notion, chưa kiểm |
| **MBR** (nhả phanh) | Servo **không thể tự nhả phanh** | Mục 4 | Notion + suy luận |
| **ALM** (lỗi servo ra rơ-le) | PLC **không thấy lỗi servo qua dây** | Đọc lỗi trục qua QD75MH4 (SSCNET): `08_P_SPINDLE` đã có lý do từ chối 5 "có lỗi trục spindle" (docs/22 mục 6.2) | đã đọc docs |
| **DI1 / DI2 / DI3** (FLS, RLS, DOG đi qua servo) | Không dùng | Spindle quay vô hạn, không có hành trình, không homing bằng DOG | suy luận |
| **LA/LB/LZ** (xung encoder ra), **MO1/MO2** (analog giám sát) | Không dùng | Góc đọc từ **Md.20** của QD75MH4 (docs/22 mục 5.2). **Không có xung Z** nên không căn theo vạch Z | suy luận |

### 3.1 Xử lý EM1 khi không đấu (AL.E6)

- **Tham số đúng là PA04** (`*AOP1`, "Function selection A-1"). Đã thấy trên ảnh MR Configurator người dùng chụp 2026-12-17: **dải 0000-F230**, giá trị hiện tại `0000`.
- **Notion ghi "PA04 = 1" là không hợp lệ:** PA04 là số **hex 4 chữ số**; theo dải F230 chữ số cuối chỉ nhận 0 nên `0001` nằm ngoài dải. (Ước đoán `1000h` trước đây của tôi không có căn cứ, bỏ.)
- **Giá trị cần đặt: `0100h`** (chữ số hàng trăm = 1 "Invalid, không dùng EM1"; các chữ số khác giữ 0). Nguồn: câu trả lời của một chatbot ngoài mà người dùng dán 2026-12-17, có trích sổ tay; **tôi chưa tự đối chiếu sổ tay**. Phù hợp dải F230 (hàng trăm nhận 0..2). Trước khi ghi, đối chiếu mô tả chữ số trong sổ tay MR-J3-B hoặc phần Help / chi tiết tham số của MR Configurator.
- **Có dấu `*` (`*AOP1`) nên phải tắt nguồn servo rồi bật lại** mới có hiệu lực.
- **Cách kiểm trên máy:** sau khi cấp nguồn lại, AL.E6 phải biến mất. Nếu không ghi được, xem PA19 `*BLK` (khối tham số, ảnh đang là `000B`) có đang khoá ghi PA không (**chưa kiểm**).
- Hệ quả an toàn: sau khi vô hiệu EM1, **servo không còn ngõ dừng khẩn phần cứng của riêng nó**.

### 3.2 Dừng khẩn thay thế (bắt buộc nghĩ trước khi quay mũi khoan thật)

Dự án hiện: `IO_MAP` rỗng, **chưa có chân an toàn thật** (CLAUDE.md mục 2). Các lớp có thể dùng (thứ tự từ yếu đến mạnh; **chưa lớp nào được làm**):

1. **PLC**: `M100 = 0` (mất an toàn) hoặc mất heartbeat PC → `08_P_SPINDLE` giảm tốc dừng + trạng thái 9 (docs/22 mục 6.3). Đây là **phần mềm**, không chịu được treo PLC / đứt cáp quang.
2. **Cắt nguồn mạch chính servo (L1/L2/L3) qua contactor** nối vào chuỗi dừng khẩn chung của tủ. Đây là cách thông dụng thay cho EM1, thuộc thiết kế tủ điện (suy luận; **tra sổ tay MR-J3-B phần "forced stop" và "magnetic contactor"**). Khi cắt nguồn đang quay, motor trượt tự do tới khi dừng và **phanh phải tự kẹp** (mục 4.3).
3. ~~**Nút E-stop cắt 24 V phanh** (mục 4) để phanh kẹp ngay.~~ **Không áp dụng** từ quyết định 2026-12-17 (phanh luôn nhả, không có kẹp khi E-stop; xem mục 4.5).

## 4. Phanh (thắng) motor khi không dùng CN3

### 4.1 Vấn đề

Với MR-J3-B, ngõ ra **MBR** (CN3) là ngõ **báo cho rơ-le ngoài biết lúc nào nhả/kẹp phanh**, đồng bộ với Servo ON/OFF. Notion nói rõ: CN3 chỉ được bỏ trống khi motor **không** có phanh cần MBR. Bỏ MBR thì servo **không điều khiển phanh**; phải có thứ khác làm việc đó.

Phanh servo thường là loại **kẹp khi mất điện** (nhả khi có 24 V). **Việc này phải kiểm trên nhãn / datasheet motor, chưa biết** (mục 1, dòng 3). Nếu đúng như vậy:

- Không có 24 V → phanh **kẹp** → motor không quay được dù servo-on. Nếu servo vẫn ra lệnh quay → **mài phanh, quá dòng, có thể báo lỗi**.
- Phanh nhả mà servo chưa bật → trục **không được giữ** (với spindle ngang ít nguy hiểm, nhưng vẫn nên giữ đúng thứ tự).

### 4.2 Thông tin cần điền (chưa biết)

| Thông tin | Giá trị |
|---|---|
| Model motor | *(điền)* |
| Điện áp cuộn phanh | *(điền; thường 24 VDC, tra nhãn)* |
| Dòng / công suất phanh | *(điền)* |
| Kẹp khi mất điện (spring-set)? | *(điền)* |
| Thời gian nhả / kẹp phanh (ms) | *(điền, datasheet)* |
| Cáp phanh riêng hay chung cáp motor | *(điền)* |

### 4.3 Hai phương án

**A. Đấu MBR trên CN3 (đúng hướng dẫn của Mitsubishi / Notion).** Nhưng phải đấu **DICOM, DOCOM, MBR** (Notion: nguồn 24 V cho quang cách ly + rơ-le giữa MBR và +24 V có diode dập xung). **Trái với yêu cầu "không đấu CN3" của bạn**, nên chỉ nêu ra để so sánh. Ưu điểm: servo tự tính thời gian nhả/kẹp phanh theo Servo ON/OFF (Notion nhắc tham số trễ phanh **Pr.PC02**, **TRA SỔ TAY**).

**B. PLC điều khiển phanh (khuyến nghị cho ràng buộc hiện tại).**

```
 +24 V (nguồn phanh) ── tiếp điểm rơ-le RLY_BRAKE ── cuộn phanh motor ── 0 V
                         ▲
 cuộn RLY_BRAKE ◄── 1 ngõ ra Y của PLC (chưa gán) ◄── logic PLC (bên dưới)
 diode / varistor dập xung song song cuộn phanh VÀ cuộn rơ-le
 nút E-stop / chuỗi an toàn: mắc nối tiếp để cắt cấp 24 V phanh, phanh kẹp ngay
```

Yêu cầu:
- Dùng **nguồn 24 V riêng cho phanh** hoặc đúng theo sổ tay (thường khuyến cáo không dùng chung với nguồn tín hiệu giao tiếp; **TRA SỔ TAY**).
- Rơ-le chọn đúng dòng cuộn phanh.
- **Ngõ ra Y cho rơ-le: chưa gán.** Phải chọn 1 chân Y còn trống trên module ngõ ra thật và ghi vào [docs/06](06_BANG_GAN_CHAN_XY.md). **Không được đoán địa chỉ** (CLAUDE.md mục 3.6).

**Logic PLC cần có (đề xuất, chưa viết, chưa chạy):**

| Sự kiện | Hành động phanh |
|---|---|
| Servo-on xong, QD75MH4 READY (X020 = 1), `M100 = 1`, không lỗi | đợi thời gian nhả phanh rồi mới cho phép lệnh `RUN` / `ALIGN` / `TURNS` |
| `STOP` (motor đã dừng, tốc độ 0) | đợi dừng hẳn rồi **kẹp** phanh (không kẹp khi còn quay) |
| Lỗi trục / mất an toàn / mất heartbeat | giảm tốc dừng như hiện tại, **sau đó** kẹp phanh; nếu E-stop cứng thì phanh kẹp tự nhiên do mất 24 V |
| Mất điện PLC hoặc tủ | phanh kẹp tự nhiên (nếu loại kẹp khi mất điện) |

> **Phát hiện (báo, không sửa theo CLAUDE.md mục 3.1):** `Grep` "phanh | brake | MBR" trên `Mitsubishi_Code/gen_plc.py`, `Shared/qd75_defs.py`, `PC_Code/config.yaml`, docs/22, docs/23 **không có kết quả**. `08_P_SPINDLE` **chưa có logic phanh**. Nếu chọn phương án B, cần yêu cầu sửa `gen_plc.py` / `Shared/qd75_defs.py` (sinh lại, chạy `il_test.py` / `sp_test.py`). Đến lúc đó **không** chạy servo thật có phanh.

### 4.4 Việc tạm thời nếu chưa có logic phanh (chỉ để thử không tải)

- Thử SSCNET / chiều quay với **phanh được cấp 24 V thủ công và cố định** (nhả hẳn), **không lắp mũi khoan**, tốc độ rất thấp (60 v/ph như docs/22 mục 10), tay luôn ở nút E-stop tủ.
- Không để cấp 24 V phanh khi servo-off và motor có thể bị xoay bằng tay lâu dài (tuỳ loại phanh; **chưa kiểm**).

### 4.5 QUYẾT ĐỊNH 2026-12-17: không điều khiển phanh, cấp 24 V thường trực (phanh luôn nhả)

Người dùng chốt: **không dùng chức năng phanh**, cấp thẳng 24 V liên tục vào cuộn phanh. Không chọn A (MBR / CN3) lẫn B (PLC + rơ-le).

**Hệ quả (suy luận, chưa kiểm trên motor; loại phanh và điện áp cuộn vẫn là điều cần đọc nhãn / datasheet):**

| Hạng mục | Kết quả |
|---|---|
| Logic phanh trong PLC, chân Y rơ-le phanh, rơ-le phanh | **Không cần.** `08_P_SPINDLE` giữ nguyên, không sửa `gen_plc.py` vì phanh |
| Tham số trễ phanh (PC02 theo Notion) | **Không có ý nghĩa** (chỉ dùng cho phương án A) |
| Giữ trục khi Servo OFF / mất điện / E-stop | **Không có.** Trục quay tự do rồi dừng nhờ phanh động; có thể bị xoay bằng tay hoặc lực cắt |
| Căn góc lục giác | Chỉ giữ khi **servo ON**. Servo OFF rồi ON lại: chạy `ALIGN` lại trước khi hạ vào gá; không tin góc cũ |
| Nguồn 24 V phanh | Phải **ổn định, đúng điện áp và cực** theo nhãn motor, cấp **trước hoặc cùng lúc** với servo. Mất 24 V khi đang quay → phanh kẹp bất ngờ (mài phanh, quá dòng) |
| Dập xung | Vẫn cần diode hoặc varistor song song cuộn phanh nếu theo datasheet (chưa kiểm) |

**Chỉ chấp nhận được vì** spindle quay ngang, không có tải kéo trục khi mất điện (suy luận). Nếu sau này spindle nghiêng / đứng, hoặc cần giữ góc lúc mất điện, phải xem lại và quay về A hoặc B.

**Việc phải làm khi đấu dây:** đọc nhãn motor để xác nhận có phanh, điện áp cuộn, dòng, có phân cực không; chọn nguồn đúng công suất; ghi vào bảng 4.2. **Điều kiện chạy thử:** 24 V phanh đã cấp trước khi Servo ON, cuộn không bị rút nguồn khi quay.

## 5. Dây thật sự cần nối

| Cổng | Nối gì | Ghi chú |
|---|---|---|
| QD75MH4 `CN1` → servo `CN1A` | cáp quang `MR-J3BUS□M` | **bắt buộc**. Không chạm đầu sợi; bán kính uốn ≥ 25 mm (cáp trong nhà, theo Notion); cắm đến khi click |
| servo `CN1B` | nắp bảo vệ | chỉ 1 servo, cũng là servo cuối |
| `L1 L2 (L3)` | mạch chính 200–230 VAC | Notion: 10B–70B cho phép 1 pha; **TRA SỔ TAY** xem 10B nối L1/L2 hay L1/L2/L3 và đi qua contactor (mục 3.2) |
| `L11 L21` | mạch điều khiển 1 pha 200–230 VAC | |
| `U V W` + PE | cáp motor | |
| `CN2` | cáp encoder (Notion: `MR-J3ENCBL□M-A1-L`) | mã cáp thật: **chưa biết** (mục 1, dòng 4) |
| `CN4` | pin `MR-J3BAT` | chỉ khi dùng vị trí tuyệt đối (mục 7). **CN4 không phải CN3**, không mâu thuẫn ràng buộc của bạn |
| Phanh | 24 V qua rơ-le (mục 4B) | không qua CN3 |
| **CN3** | **không đấu** | |

Điện trở xả ngoài: trang Notion không nói; **chưa có thông tin**.

## 6. Công tắc trên servo (đặt khi tắt nguồn, sau đó cấp nguồn lại)

| Công tắc | Đặt | Ý nghĩa |
|---|---|---|
| **SW1** (rotary 0..F) | **0** | Axis 1 (Notion: LED hiện `d01`). Phải khớp "Axis No." trong GX Works2 |
| **SW2-1** | **OFF** (xuống) | chạy thường. ON chỉ dùng khi test bằng MR Configurator |
| **SW2-2** | **OFF** | luôn OFF |

Có thêm servo sau này: SW1 = 1, 2, 3 … không được trùng.

## 7. Tham số servo MR-J3-10B (cần tra sổ tay: dự án chưa có số hiệu)

| Hạng mục | Giá trị / việc cần làm | Nguồn / mức |
|---|---|---|
| **Vô hiệu EM1** (vì CN3 trống) | **PA04 = `0100h`** (Notion ghi `1` là sai dải); mục 3.1 | ảnh MR Configurator (dải) + chatbot ngoài (giá trị); chưa tự đối chiếu sổ tay |
| **Vị trí tuyệt đối** | bật (cần pin ở CN4) để góc lục giác **không mất sau khi tắt điện**; nếu không, phải dạy lại góc mỗi lần bật máy (docs/22 mục 5.4). **Không có xung Z / DOG** nên không có cách "về gốc" bằng cảm biến. Tham số: **PA03 `*ABS`** "Absolute position detection system", dải 0000-0001, hiện `0000` (ảnh MR Configurator); giá trị bật có lẽ `0001`, **TRA SỔ TAY** | docs/22 + ảnh; chưa kiểm |
| Giới hạn mô-men | đặt thấp khi nạp ren (docs/22 mục 6.3) | docs/22 |
| Vị trí xong (in-position) | nhỏ hơn `align_tol_deg` | docs/22 |
| Độ cứng / auto tuning | chỉnh bằng JOG 600 → 3000 v/ph, không rung | docs/22 |
| Chiều quay | nếu ngược chiều ren: đổi bằng tham số chiều quay, **không** đổi `forward_is_positive` trong yaml. Tham số: **PA14 `*POL`** "Rotation direction selection", dải 0-1, hiện `0` (ảnh MR Configurator) | docs/22 + ảnh |
| Trễ phanh (**PC02** theo Notion) | **chỉ có ý nghĩa nếu dùng MBR (phương án A)**. Phương án B: thời gian nhả/kẹp do **PLC** đảm nhiệm | Notion, TRA SỔ TAY |

## 8. Cấu hình QD75MH4 trong GX Works2

### 8.1 Trình tự

1. Giữ QD75MH4 ở I/O **020** trong I/O assignment (docs/22 mục 2).
2. Thêm module QD75MH4 vào Intelligent Function Module; mạng **SSCNET III**; loại servo **MR-J3-B** cho **Axis 1**; Axis 2..4 để trống.
3. Đặt tham số (bảng 8.2).
4. Ghi vào PLC, **cấp nguồn lại khung PLC** để module nạp tham số.
5. Kiểm các bước mục 9.

> Phần mềm cấu hình servo qua SSCNET (đổi tham số PA/PC trên servo): tên công cụ và cách làm **chưa có trong dự án** (có thể dùng MR Configurator qua cổng USB của servo, theo Notion mục SW2-1; **chưa kiểm**).

### 8.2 Tham số QD75MH4 (lấy từ docs/22 mục 3–4; số Pr khác chưa kiểm). **Hiện trạng thật theo ảnh GX Works2 và hướng dẫn đầy đủ: [docs/27](27_CAI_THAM_SO_QD75MH4_TRUC1_SPINDLE.md)** (1 vòng = **10000** đơn vị từ 2026-12-17; **đã đo trên máy 2026-12-17: đúng 1 vòng**)

| Pr | Giá trị | Ghi chú |
|---|---|---|
| Pr.1 | 3 (pulse) | |
| Pr.2 / Pr.3 / Pr.4 | để **1 vòng spindle = 10000 đơn vị**; Pr.4 = 1 | AP = 262144 (MR Configurator2), AL = 10000 nếu truyền thẳng; xác nhận lại với motor |
| Pr.8 | ≥ 500 000 đơn vị/s | 3000 v/ph (`max_rpm`) |
| Pr.31 | ≥ 500 000 (không lớn hơn Pr.8) | JOG 3000 v/ph |
| Pr.9 / Pr.10 | 300 ms | tăng / giảm tốc |
| Pr.25 / Pr.28 | 300 ms | INC căn góc / xoay |
| Pr.12 / Pr.13 | mặc định ±2³¹ | spindle quay vô hạn |

`SP_UPR` trong `Shared/qd75_defs.py` và `config.yaml: spindle.units_per_rev` phải **trùng** Pr.2/3.

### 8.3 Tín hiệu ngoài trên đầu nối 40 chân của QD75MH4 (FLS / RLS / DOG / STOP)

Giả định mục 1 dòng 7: **để trống**. Theo Notion (cách xử lý kiểu QD75D4, **chưa kiểm cho QD75MH4**):

- Mặc định module đọc FLS/RLS là tiếp điểm NC → để trống sẽ báo lỗi **104 / 105**, không chạy.
- Cách bỏ qua: **Pr.22** (chọn logic tín hiệu vào) đặt **Positive Logic cho FLS và RLS**. **KHÔNG đặt Positive cho STOP**: tín hiệu STOP bật = yêu cầu dừng, nên Positive Logic với STOP để trống sẽ đọc thành "đang dừng" và QD75MH4 báo lỗi **106** khi start (đã gặp trên máy 2026-12-17, docs/27 mục 5.1). STOP để **Negative Logic** (mặc định). Notion ghi chung cả STOP là sai. (Notion: FLS = b1, RLS = b0, STOP = b3, DOG = b6; **TRA SỔ TAY**.)
- Giới hạn hành trình dùng **giới hạn mềm Pr.12/13** thay công tắc: với spindle quay tròn vô hạn thì để rộng như bảng 8.2.
- Mất STOP phần cứng của QD75MH4 → không có đường dừng trục thứ hai (liên quan mục 3.2).

**Homing (OPR):** không có DOG, không có xung Z → **không chạy OPR bằng DOG**. Spindle định góc bằng `hex_offset_deg` (docs/22 mục 5.3). **Chưa kiểm:** QD75MH4 có đòi OPR xong (cờ "OPR request" / "OPR complete") mới cho chạy `INC` của `ALIGN` / `TURNS` hay không. Nếu có → phải tìm phương pháp OPR không cần DOG hoặc bật tuyệt đối (**TRA SỔ TAY**). Đây là điểm dễ làm `ALIGN` bị từ chối trên máy thật mà PLC giả không phát hiện.

## 9. Trình tự kiểm sau khi nối (mỗi bước dừng nếu bất thường; khớp docs/22 mục 10)

| # | Việc | Kỳ vọng | Chỉ kiểm được trên máy |
|---|---|---|---|
| 1 | Cắt hết nguồn; đặt SW1 = 0, SW2 = OFF/OFF; nối cáp quang, CN2, U V W; **CN3 để trống**; **phanh chưa cấp 24 V** | | |
| 2 | Cấp mạch điều khiển (L11/L21) trước; đọc LED servo | có thể hiện `AL.E6` nếu EM1 chưa vô hiệu | có |
| 3 | Đặt vô hiệu EM1 theo mục 3.1 (**sau khi tra sổ tay**), cấp nguồn lại | hết E6 | có |
| 4 | Ghi tham số GX Works2, cấp nguồn lại PLC | LED servo hiện `d01` (theo Notion) và QD75MH4 READY (X020 = 1) | có |
| 5 | Quan sát I/O monitor của QD75MH4 | không còn lỗi 104/105 (nếu đã đặt Pr.22) | có |
| 6 | **24 V phanh đã cấp thường trực** (mục 4.5) → `RUN` 60 v/ph **không mũi khoan** | motor quay êm; Md.20 tăng; D507 đổi; chiều đúng chiều ren | có |
| 7 | `STOP`, rút cáp mạng PC khi quay (mất heartbeat), nhấn E-stop tủ | motor giảm tốc dừng (phanh luôn nhả, không kẹp; mục 4.5) | có |
| 8 | `ALIGN` nhiều lần, dạy `hex_offset_deg`, `TURNS 5` | docs/22 mục 10 bước 6–7; **chú ý ghi lại nếu bị từ chối do OPR** (mục 8.3) | có |

## 10. Mâu thuẫn trong trang Notion (đừng dùng số chân nào trong Notion để đấu dây)

- DICOM được ghi ở "pin 7", rồi pin 1, rồi pin 5; DOCOM ở pin 11 và pin 3; EM1/EM2 ở pin 20 và pin 42 (pin 42 thuộc cổng khác).
- LG được ghi ở pin 5 hoặc 14, trùng số với DICOM / LG ở chỗ khác.
- Bản chụp hình CN3 trong Notion là ảnh, đối chiếu từ sổ tay chứ không từ chữ.
- Địa chỉ bộ nhớ đệm `G1500…` ghi cho trục 1 là kiểu QD75D4 (dự án đã giả định giống QD75D4, docs/22 mục 2 dòng 4, **chưa kiểm**).
- Cuối trang còn một câu hỏi của AI chưa dọn.
- Vì bạn **không đấu CN3**, các mâu thuẫn số chân này **không ảnh hưởng** cách đấu của bạn.

## 11. Việc mở (người dùng / quyết định)

1. ~~Chốt phương án A hay B~~ **Đã chốt 2026-12-17: không điều khiển phanh, 24 V thường trực (mục 4.5).** Còn lại: đọc nhãn motor (có phanh? điện áp cuộn, dòng, phân cực) và chuẩn bị nguồn 24 V cho phanh.
2. Chốt **dừng khẩn thay EM1** (mục 3.2): contactor nguồn servo? (Không dùng cắt 24 V phanh: phanh luôn nhả.)
3. Tra sổ tay MR-J3-B: xác nhận PA04 = `0100h` (mô tả chữ số), PA03 cho tuyệt đối, **PA02 `**REG` "Regenerative option" (ảnh đang `0000`)** và điện trở xả, đấu L1/L2/L3 cho 10B.
4. Tra sổ tay QD75MH4: Pr.22, lỗi 104/105, yêu cầu OPR trước `INC`, bố cục X/Y và buffer memory.
5. Xác nhận **J4 là 10A hay 10B** (docs/22 mục 1).

## 12. Liên quan

[docs/22](22_SPINDLE_SERVO_MRJ3_QD75MH.md) (PLC spindle, tham số, trình tự), [docs/23](23_QUY_TRINH_THAY_KHOAN_JOG_CONFIG_YAML.md), [docs/06](06_BANG_GAN_CHAN_XY.md) (gán chân X/Y: ô trống là thật sự trống), [docs/11](11_limit.md) / [Safety.md](Safety.md) (an toàn), `Shared/qd75_defs.py` (mục SPINDLE), `Mitsubishi_Code/QD75D4_Cau_Hinh.md`. Nguồn gốc: trang Notion "QD75MH4 → MR-J3B".
