# 22. Spindle: servo MR-J3-10B (SSCNET) qua QD75MH4 – PLC, căn góc lục giác, cài đặt và chỉnh

> **Ngày:** 2026-12-17. **Nguồn:** yêu cầu của người dùng (đầu khoan đổi sang servo Mitsubishi **MR-J3-10B** nối **SSCNET** vào **QD75MH4** cùng khung với CPU Q10UDEH); code đã viết và chạy trên PLC giả.
> **Mức tin cậy từng phần** (ghi đầu mỗi mục): **[đã chạy]** = chạy trong `PLC_Simulation` (PLC + QD75MH4 *giả*); **[đã đọc code]**; **[suy luận]**; **[chưa kiểm]** = cần thử trên thiết bị. **Chưa có gì được nạp xuống PLC thật, chưa nối servo thật, chưa biên dịch bằng GX Works2.**
> Quy ước: spindle KHÔNG phải khớp robot (robot vẫn 4 bậc J1..J4, không có q5). Spindle là **một trục servo riêng** (Axis 1 của QD75MH4).

## 1. Thay đổi so với trước

| Mục | Trước | Nay |
|---|---|---|
| Động cơ đầu khoan | BS52 400 W / 48 VDC, điều khiển riêng (Arduino) | **MR-J3-10B** (servo, SSCNET) do **PLC** điều khiển |
| QD75MH4 (I/O 020, `U02`) | "Module thừa, xóa khỏi I/O assignment" | **Module thật**, giữ nguyên trong I/O assignment |
| Điều khiển spindle | "Chưa làm" | Chương trình ST **`08_P_SPINDLE`** (quay JOG, dừng, căn góc, xoay N vòng, khóa liên động cụm gá) |
| `spindle_control/` | Mã Arduino + sơ đồ (nhánh riêng) | Đã chuyển vào `un_use/spindle_control/` |

**Hệ quả cần làm lại** (chưa làm, người vận hành): đo lại đường kính / khối lượng đầu khoan mới (docs/09 mục 12, 13), `d_tool` tới mũi, tham số CAD; xem [docs/09](09_CAP_NHAT_VA_CAN_CHINH.md).

**Rủi ro mở cần đối chiếu:** tài liệu cũ ghi khớp **J4 là MR-J3-10A** (`Hardware/Truyen_Dong_QD75_Driver_HopSo.md`). Nếu thực tế có *một* MR-J3-10**B**, hãy xác nhận đây có phải chính cái đang nối vào đầu khoan hay J4 vẫn là 10A riêng. QD75D4 (xung) điều khiển servo 10A; MR-J3-**B** chỉ điều khiển qua SSCNET.

## 2. Phần cứng và GX Works2 *[suy luận + chưa kiểm]*

1. **I/O assignment:** QD75MH4 ở **020** (đã có sẵn trong `.gxw`), QD75D4 ở **0A0**. Giữ cả hai. Bỏ các bước "xóa QD75MH4" ở [CAU_TRUC_CODE_PLC.md](../Mitsubishi_Code/CAU_TRUC_CODE_PLC.md) (đã sửa).
2. **Bộ tham số của QD75MH4** (riêng, không dùng chung với QD75D4): đặt Axis 1 = spindle, Axis 2..4 để trống (không dùng).
3. **SSCNET:** cáp từ QD75MH4 tới cổng CN1A của MR-J3-10B; đặt số trục (rotary switch) trên servo khớp với "Axis No." trong cấu hình QD75MH4. Chi tiết tên/giá trị tham số phải **đối chiếu sổ tay MR-J3-B và QD75MH4** (dự án chưa có – không đoán số). **Đấu dây chi tiết khi không dùng CN3 và motor có phanh: [docs/26](26_KET_NOI_QD75MH4_MRJ3_10B_KHONG_DUNG_CN3.md).**
4. **Giả định bộ nhớ đệm / X / Y giống QD75D4** (cập nhật 2026-12-17: **Md.20 = 800 đã xác nhận** bằng Buffer Memory Batch Monitor, Module Start `20` hex, địa chỉ 800 = 5104 trùng Current feed value 5104 trong Positioning Test; 802 cùng giá trị = Machine feed value; **còn lại chưa kiểm**: 806, 1500, 1502, 1518, 2000 và các bit X / Y) (`Shared/qd75_defs.py`, mục SPINDLE): Md.20 = 800, Md.23 = 806, Cd.3 = 1500, Cd.5 = 1502, Cd.17 = 1518, dữ liệu định vị bắt đầu 2000; X/Y theo cùng độ lệch (READY +0, ERR +8, BUSY +C, ...). **Chưa kiểm với sổ tay QD75MH4**: nếu khác, sửa **một chỗ** trong `qd75_defs.py` rồi chạy lại `gen_plc.py`.

## 3. Đơn vị lệnh: 1 vòng spindle = 10000 đơn vị *[**đã đo trên máy 2026-12-17: 10000 đơn vị = đúng 1 vòng** (người dùng báo, không kèm số đo chi tiết); code đã đổi và chạy PLC giả; Pr.2 = 262144 chưa đối chiếu nhãn motor]*

> **Đổi 2026-12-17 (theo yêu cầu người dùng): 16384 → 10000.** Bản cũ dùng 16384 (lũy thừa của 2) để mọi phép "mod" là cộng / trừ trên **từ thấp** của Md.20. 10000 **không** phải lũy thừa của 2, nên PLC nay đọc **cả hai word** của Md.20 và rút gọn mod 10000 bằng phép 16 bit (`mod_upr()` trong `gen_plc.py`). Chi tiết và hạn chế khi Md.20 tràn: [docs/27](27_CAI_THAM_SO_QD75MH4_TRUC1_SPINDLE.md) mục 1A.

- `units_per_rev = 10000` (`config.yaml`) và `SP_UPR = 10000` (`Shared/qd75_defs.py`) phải trùng; `Spindle.configure()` từ chối chạy nếu lệch. Điều kiện: `SP_UPR ≤ 16383` và chia nguyên cho 360 / 180 / 90 / 45 độ.
- Đặt Pr.1 = pulse (như QD75D4), **Pr.2 = xung encoder / vòng motor** (ảnh MR Configurator2 2026-12-17: Encoder resolution = 262144, **xác nhận lại bằng nhãn / datasheet motor**), **Pr.3 = 10000**. Nếu có đai / hộp số, AP tính theo tỉ số truyền. **Đã kiểm 2026-12-17:** QD75MH4 có quy đổi theo AP / AL với đơn vị pulse; đo "+10000 đơn vị = đúng 1 vòng" cho kết quả đúng ([docs/27](27_CAI_THAM_SO_QD75MH4_TRUC1_SPINDLE.md) mục 1, 1A.2).
- **Chu kỳ căn** (`spindle.index_deg`): 360 (khuyến nghị) = 10000 đơn vị, 180 = 5000, 90 = 2500, 45 = 1250. **60° không hỗ trợ** (10000/6 không nguyên). Lục giác khớp lại mỗi 60° nhưng căn về bội số 360° luôn đúng và là yêu cầu của bạn.

## 4. Tham số đề xuất

### 4.1 Phía QD75MH4 (chỉ dùng số Pr đã có trong dự án; còn lại chưa kiểm)
| Pr | Ý nghĩa | Đề xuất khởi đầu | Căn cứ |
|---|---|---|---|
| Pr.1 | đơn vị | 3 = pulse | như QD75D4 |
| Pr.2 / Pr.3 / Pr.4 | AP / AL / hệ số | xem mục 3; Pr.4 = 1 | suy luận |
| Pr.8 | giới hạn tốc độ (đơn vị/s) | ≥ `max_rpm`: 3000 v/ph = **500 000** đơn vị/s (3000 = định mức trên nhãn HF-KP13; tốc độ tối đa catalog chưa tra) | tính: rpm·10000/60 |
| Pr.31 | giới hạn tốc độ JOG | ≥ tốc độ khoan lớn nhất: 3000 v/ph = **500 000** (không đặt lớn hơn Pr.8) | tính |
| Pr.9 / Pr.10 | thời gian tăng / giảm tốc 0 | 300 ms (`spindle.accel_ms / decel_ms`) | giả định |
| Pr.25 / Pr.28 | thời gian tăng / giảm tốc 1 (INC căn góc, xoay) | 300 ms | giả định |
| Pr.12 / Pr.13 | giới hạn hành trình mềm | để mặc định ±2³¹ (spindle quay tròn vô hạn) | suy luận |
| Pr.20 | nội suy | không dùng (1 trục) | – |

### 4.2 Phía servo MR-J3-10B *(tên tham số, chưa có số; đối chiếu sổ tay MR-J3-B)*
- **Kiểu điều khiển:** vị trí qua SSCNET (không phải xung); bật **hệ thống vị trí tuyệt đối** (pin) nếu có thể, để góc lục giác **không mất sau khi tắt điện** (mục 5.4).
- **Giới hạn mô-men** (torque limit): đặt thấp khi nạp ren (mục 6.3) để mũi không bị siết quá / hỏng ren.
- **Vị trí xong (in-position range)** nhỏ hơn dung sai căn góc (`align_tol_deg`).
- **Auto tuning / độ cứng:** đầu khoan có quán tính nhỏ; chỉnh theo hướng dẫn auto tuning của servo, kiểm bằng JOG ở 600 → 3000 v/ph không rung.
- **Chiều quay:** nếu "thuận" của QD75 ra ngược chiều ren, đổi bằng tham số chiều quay của servo / QD75MH4, **không** đổi `forward_is_positive` trong yaml.
- **Dừng khẩn / EMG:** nối đúng với mạch dừng khẩn chung; tín hiệu servo-on / EMG của MR-J3-B chưa nằm trong `IO_MAP` – gán ở [docs/06](06_BANG_GAN_CHAN_XY.md).

## 5. Căn góc lục giác *(logic [đã chạy] trên giả lập; hành vi cơ khí [chưa kiểm])*

### 5.1 Nguyên lý
Đầu kẹp có lục giác ngoài; lỗ ở gá có ổ lục giác. Lục giác chỉ chui vào ổ khi **góc spindle ≡ góc lục giác (mod chu kỳ)**. Vì lúc vào gá spindle phải ở đúng góc, và sau khi xoay **N vòng nguyên** góc không đổi, nên:

- **Trước MỖI lần vào gá** (cả nạp lẫn nhả): dừng spindle → `ALIGN` → mới hạ xuống.
- Trong gá: xoay **số vòng nguyên** (`TURNS`, 5 vòng) → vẫn đúng góc (PLC kiểm lại sau khi xoay; lệch quá `align_tol` thì báo lỗi trạng thái 9).
- `ALIGN` **chỉ quay chiều thuận** (chiều siết ren, không làm lỏng mũi): đi từ 0 đến tối đa 1 chu kỳ. Nếu đã trong dung sai thì **không quay**.

### 5.2 PLC tính góc thế nào *(đã đọc code: `st_spindle()` trong `Mitsubishi_Code/gen_plc.py`)*
```
góc  = Md.20 (cả word cao + thấp) mod 10000   (phép 16 bit: h = cao mod 10000, nhân đôi 16 lần mod 10000, + thấp mod 10000; xem `mod_upr` trong gen_plc.py)
a0   = góc mod chu_kỳ                      (vòng FOR ≤ 7 lần trừ chu_kỳ)
e    = a0 - hex_offset, đưa về [-chu_kỳ/2, chu_kỳ/2]
đã căn  ⇔  dừng ∧ |e| ≤ dung_sai ∧ servo ON ∧ ¬cần ALIGN lại (M466)          → M463
cần đi  = chu_kỳ - e  (nếu e > dung_sai)  hoặc  -e (nếu e < -dung_sai)  → INC chiều thuận
```
**Hạn chế khi Md.20 tràn 32 bit (đã đổi so với bản 16384):** 2³² mod 10000 = 7296 nên khi Md.20 tràn, góc PLC nhảy 7296 đơn vị (≈ 262,7°) so với góc thật (mốc đầu ≈ 214 748 vòng ≈ 72 phút quay liên tục một chiều ở 3000 v/ph). Đã kiểm trên PLC giả (`sp_test.py`): nếu tràn xảy ra **trong lúc `TURNS`** thì PLC phát hiện (trạng thái 9, sai số 2704 đơn vị) và không báo "đã căn"; nếu tràn xảy ra **lúc JOG** thì PLC **không phát hiện** (góc lệch âm thầm cho tới khi dạy lại / đặt lại current feed value). QD75MH4 thật có tràn tự nhiên không → **chưa kiểm**.

### 5.3 Dạy góc `hex_offset_deg` (làm 1 lần trên máy) *[chưa kiểm]*
1. Servo-on, spindle không tải. Dừng. Ghi `D507` (góc hiện tại, 0..16383).
2. JOG rất chậm (`RUN` ở 20–60 v/ph rồi `STOP`), đưa lục giác đầu kẹp **vào ổ lục giác gá** bằng tay (robot ở điểm chờ trên gá, hạ tay), ghi `D507` tại lúc khớp.
3. `hex_offset_deg = D507 · 360 / 10000` (nếu `index_deg = 360`; nếu `index_deg < 360` thì lấy mod `index_deg`). Điền vào `config.yaml`.
4. Kiểm: `ALIGN` rồi hạ chậm; lục giác phải vào mà không cần xoay.

### 5.4 Mất góc khi tắt điện
Nếu hệ vị trí **không phải tuyệt đối**, sau khi cấp điện lại Md.20 = 0 dù trục ở góc bất kỳ → `hex_offset_deg` đã dạy **không còn đúng**. Hai cách: (a) dùng hệ thống vị trí tuyệt đối (khuyến nghị); (b) dạy lại mỗi lần bật máy (mục 5.3, bước 2). Trước khi dạy lại, `RACKREQ` (D520) không nên bật.

## 6. Chương trình PLC `08_P_SPINDLE` *(đã chạy trên PLC giả; chưa biên dịch GX Works2)*

Sinh bởi `Mitsubishi_Code/gen_plc.py` (hàm `st_spindle`), chỉ có ở **bản ST** (`st/08_P_SPINDLE.st`). Thiết bị lấy từ `Shared/qd75_defs.py`.

### 6.1 Thiết bị
| Thiết bị | Ý nghĩa |
|---|---|
| D500, D501 | lệnh, số thứ tự (PC ghi **cùng một** lệnh MC), D502 ack, D503 kết quả (1 = nhận, 9 = từ chối), D504 lý do từ chối |
| D505 | trạng thái: 0 dừng, 1 JOG thuận, 2 JOG ngược, 3 đang giảm tốc / dừng, 4 đang căn / xoay N vòng, **9 lỗi (cần RESET)** |
| D506 | sai số căn (đơn vị, có dấu); D507 góc hiện tại 0..16383 |
| D510–D511 | tốc độ JOG (đơn vị/s, 32 bit); D512–D513 quãng đường `TURNS` (đơn vị, có dấu) |
| D514 / D515 / D516 | góc lục giác / chu kỳ căn (1250, 2500, 5000, 10000), D534 / D535 = biến tạm rút gọn mod 10000 / dung sai (đơn vị) |
| D518–D519 | tốc độ **định vị** (căn góc và xoay N vòng) |
| D520 | `RACKREQ`: PC ghi 1 khi robot sắp vào cụm gá |
| D523 | **Md.26** (trạng thái hoạt động trục QD75MH4) do PLC chép mỗi chu kỳ: 21 = Servo OFF, 20 = servo chưa nối / mất nguồn, 3 = JOG, 8 = định vị, 0 = chờ, -1 (65535) = lỗi |
| D521 / D522 | thời gian tối đa 1 lần căn/xoay (0,1 s; 0 = không kiểm) / bộ đếm nội bộ |
| D530–D533 | biến nội bộ |
| M450–M467 | cờ nội bộ; **M463 = đã dừng + đã căn góc + servo ON + không cần ALIGN lại (M466 = 0)** (thêm 2026-12-17); **M466 = cần ALIGN lại** (S3): bật khi servo OFF / chưa ON, tắt khi một lệnh `ALIGN` xong lúc servo ON (hoặc được chấp nhận khi đã trong dung sai); `TURNS` / JOG không tắt |
| X/Y 020…, `U02\G…` | tín hiệu / bộ nhớ đệm QD75MH4 (mục 2) |

### 6.2 Lệnh và lý do từ chối
Lệnh (D500): 1 `RUN_F` (JOG thuận), 2 `RUN_R`, 3 `STOP`, 4 `ALIGN`, 5 `TURNS`, 6 `RESET`. `STOP` luôn nhận. Lý do (D504): 1 mất an toàn M100, 2 lỗi chốt M139, 3 mất heartbeat PC, 4 QD75MH4 chưa READY, 5 lỗi trục spindle, 6 tốc độ ≤ 0, 7 đổi chiều khi chưa dừng, 8 đang giảm tốc/căn/xoay, 9 robot đang chạy quỹ đạo (D210 = 2), 10 quãng đường 0 hoặc không phải bội nguyên của một vòng, 11 đang quay (STOP trước), 12 mã lệnh lạ, 13 chu kỳ / góc lục giác không hợp lệ, 14 đang ở chế độ cụm gá (D520 = 1) mà không cho quay tự do, **15 servo chưa ON (Md.26 = 21 hoặc 20)**. Danh sách đầy đủ: `Shared/qd75_defs.py: SP_WHY`.

### 6.3 An toàn
- Mất an toàn (M100 = 0) hoặc quá thời gian (D521) hoặc lỗi trục hoặc **mất servo khi đang quay / căn** → dừng + trạng thái 9.
- **Servo ON (thêm 2026-12-17, theo sổ tay QD75MH qua NotebookLM; chưa thử trên máy):** `08_P_SPINDLE` ghi mỗi chu kỳ `U02\G1551 := 0` (**Cd.100** Axis 1: 0 = Servo ON) và `Y021 := M100 AND (NOT M139) AND X020` (**Y1 = All axis servo ON** của module ở I/O 0020). Mất an toàn / lỗi chốt / QD75MH4 mất READY → Y021 tắt → servo OFF (dừng bằng phanh động; **chưa có logic phanh motor**). Lệnh RUN / ALIGN / TURNS bị từ chối **lý do 15** khi Md.26 = 21 hoặc 20; JOG (Y028 / Y029) chỉ bật khi Md.26 không phải 21 / 20. Điều kiện phần cứng khác (EMI / Pr.82, nguồn mạch chính servo): xem sổ tay, chưa kiểm. **Khóa liên động cụm gá:** `M463` (đã căn) chỉ bằng 1 khi servo ON; vì phanh luôn nhả ([26](26_KET_NOI_QD75MH4_MRJ3_10B_KHONG_DUNG_CN3.md) mục 4.5), servo OFF = trục không được giữ nên không được cho robot hạ vào gá. **Phía PC:** `Spindle.wait_servo_on(timeout=10)` chờ Md.26 ≠ 21 / 20 trước lệnh đầu; `tool_cycle.execute` gọi trước `run` / `align` / `turns` (không gọi trước `stop`). **Cần ALIGN lại (S3, đã làm):** PLC bật `M466` mỗi khi servo OFF / chưa ON (kể cả mỗi lần cấp điện hoặc RUN PLC), vì phanh luôn nhả nên trục có thể bị xoay và chưa biết `Md.20` thật có giữ giá trị; khi `M466` = 1 thì `M463` = 0 và robot bị từ chối lý do 14 ở chế độ cụm gá, cho tới khi chạy `ALIGN` (tool_cycle luôn `ALIGN` trước khi vào gá). Quay JOG / `TURNS` không tắt `M466`. **Hệ quả:** trong quy trình thay mũi, lần đầu sau cấp điện bắt buộc có bước `ALIGN` ở vị trí chờ trên gá; test tay phải `ALIGN` trước khi bật chế độ cụm gá (D520 = 1). **Cảnh báo GUI ④ (S4):** nền cam + dòng ⚠ khi servo OFF / mất servo (Md.26 = 21 / 20) và khi `M466` = 1.
- **Mất heartbeat PC khi đang JOG → giảm tốc dừng** (PC treo thì mũi khoan không quay mãi). PC phải `beat()` đều khi khoan (`Link.wait` làm sẵn).
- **Khóa liên động với robot** (`03_P_CMD`, bản ST): khi `D520 = 1` mà spindle chưa dừng + căn góc (M463 = 0), lệnh **RUN quỹ đạo của robot bị từ chối, lý do 14** → robot không thể hạ vào gá khi lục giác lệch.
- `TURNS` / `ALIGN` bị từ chối khi robot đang chạy (D210 = 2).
- **Nạp ren siết chặt:** cuối 5 vòng mũi chạm đáy ren; servo có thể gặp mô-men tăng. Đặt giới hạn mô-men servo thấp và thời gian tối đa D521 (mục 4.2). Chưa kiểm cái gì xảy ra khi bị chặn (QD75MH4 báo lỗi gì → không đoán mã).

## 7. Phía PC

- `PC_Code/plc_link/spindle_link.py` (`Spindle`): `configure()`, `run(rpm)`, `stop()`, `align()`, `turns(n)`, `reset()`, `rack_mode(on)`, `status()`.
- Mọi số lấy từ `PC_Code/config.yaml` (docs/23); `max_rpm` được chặn ở PC.
- Dùng chung **một kết nối MC** với `plc_job.Link` (PLC chỉ cho 1 kết nối).

## 8. Tốc độ đề xuất

| Việc | Tốc độ | Ghi chú |
|---|---|---|
| Khoan | `drilling.rpm_by_diameter_mm`: Ø2,0 → 3000, Ø2,5 → 2700, Ø3,0 → 2400, Ø3,5 → 2100 v/ph (≤ `max_rpm` = 3000, sửa 2026-12-17 theo nhãn HF-KP13) | gợi ý khởi đầu, **chưa theo vật liệu thật**; mũi nhỏ quay nhanh hơn |
| Ăn dao khi khoan | `feed_per_rev_mm` = 0,03 mm/vòng → 1,5 mm/s ở 3000 v/ph, chặn ≤ `feed_max_mm_s` = 4 mm/s | tính; chỉnh theo mũi |
| Nạp / nhả mũi | `tool_change.rpm` = **60 v/ph** (5 vòng ≈ 5 s) | chậm để ren ăn êm |
| Căn góc | `spindle.align_rpm` = **20 v/ph** | chậm, ≤ 1 vòng |

Cả hai chỉnh trong `config.yaml`, không cần sửa code.

## 9. Kết quả kiểm *(2026-12-17)*

| Bộ kiểm | Lệnh | Kết quả | Phạm vi |
|---|---|---|---|
| Spindle (PLC ST + QD75MH4 giả) | `PLC_Simulation\sp_test.py` | **51/51 đạt** (kể cả Servo ON: tự ON, mất an toàn → servo OFF, WHY 15; M463 xét servo ON + M466 cần ALIGN lại; `wait_servo_on`) | quay, dừng, căn góc (6 góc dừng, 2 góc lục giác), xoay ±5 vòng, tràn 32 bit, từ chối có lý do, khóa liên động D520, mất heartbeat, sai số quá dung sai, quá thời gian, RESET |
| Robot (hồi quy) | `PLC_Simulation\il_test.py` | **29/29 đạt** (cả bản List và ST) | không hỏng gì sau khi thêm `08_P_SPINDLE` và sửa `P_CMD` |
| Quy trình nạp → khoan → thả | `PC_Code\tools\demo_tool_cycle.py` | chạy hết 42 bước, robot về home (lệch 0 xung), spindle dừng + căn góc, D520 = 0 | PLC giả |

**Chưa kiểm (cần máy thật):** cú pháp ST trên GX Works2; bố cục X/Y / bộ nhớ đệm QD75MH4; Md.20 có cập nhật khi JOG, có tràn tự nhiên; `Cd.17` có đổi tốc độ khi đang JOG; BUSY khi JOG; mã lỗi QD75MH4 / MR-J3; hành vi servo khi nạp ren đến đáy; tham số servo MR-J3-B.

## 10. Trình tự đưa vào máy (đề xuất, mỗi bước dừng nếu bất thường)

1. Sao lưu `.gxw`. Giữ QD75MH4 ở 020. Đặt tham số mục 3–4 (Pr.1..4, Pr.8, Pr.31, Pr.9/10…).
2. Chạy `python Mitsubishi_Code\gen_plc.py` (đã sao lưu `_backup\`), nạp `st/08_P_SPINDLE.st` + `st/03_P_CMD.st` mới vào GX Works2, **biên dịch**; sửa theo cảnh báo (cú pháp ST chưa kiểm).
3. Servo MR-J3-10B: dây, số trục SSCNET, **không lắp mũi khoan**. QD75MH4 báo READY (X020 = 1)?
4. Gửi `RUN` rất chậm (60 v/ph): chiều quay đúng chiều ren? Md.20 tăng? `D507` thay đổi? Nếu ngược chiều: đổi tham số chiều quay (mục 4.2).
5. Kiểm `STOP`, mất heartbeat (rút cáp mạng khi quay), E-stop.
6. `ALIGN` nhiều lần từ góc dừng khác nhau; đo bằng vạch dấu: sai số có đúng `align_tol`?
7. Dạy `hex_offset_deg` (5.3). `TURNS 5` rồi `TURNS 5` ngược: góc có về?
8. Gắn gá + đầu kẹp **không có mũi**, hạ tay, thử khớp lục giác; sau đó thử có mũi, giới hạn mô-men thấp.
9. Chỉ khi 1–8 xong mới chạy quy trình robot ([docs/23](23_QUY_TRINH_THAY_KHOAN_JOG_CONFIG_YAML.md)) ở override ≤ 0,25.
