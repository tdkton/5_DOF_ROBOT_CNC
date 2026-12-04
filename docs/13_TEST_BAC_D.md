# 13. Chuẩn bị test bậc D

Lập 2026-11-30 theo yêu cầu người vận hành. Chỉ **đọc** [11_limit.md](11_limit.md), [12_CAUTION_BAC_B_THIET_BI.md](12_CAUTION_BAC_B_THIET_BI.md), `Safety.md` mục 8.4–8.7, `Hardware/Truyen_Dong_QD75_Driver_HopSo.md`, [05_CACH_CHAY.md](05_CACH_CHAY.md), `PC_Code/config.ini`. **Chưa chạy gì trên thiết bị.** Mọi số liệu thiết bị lấy từ `Safety.md` (ghi là *chưa kiểm chứng trên máy*). Ghi chú: *(tài liệu)* = chép từ tài liệu; *(suy luận)* = tôi suy ra; *(chưa kiểm)* = chưa có bằng chứng.

"Test bậc D" có hai nghĩa, tách riêng để không lẫn:

| | Phạm vi | Trạng thái |
|---|---|---|
| **Phần A** | PC ở bậc D, kiểm bằng mô phỏng và tab XEM TRƯỚC, **không nối PLC** | Có thể làm ngay, an toàn |
| **Phần B** | **Thiết bị** (QD75, driver, cơ khí) lên bậc D, chạy robot thật, đi đủ A → B → C → D như `Safety.md` | Chưa đủ điều kiện, xem mục B1 |
| **Phần C** | **Test D trực tiếp trên máy thật, bỏ qua bậc C** (người vận hành chọn 2026-11-30), override cố định 0,25 | Danh sách chuẩn bị, xem Phần C |

## Phần A. Test bậc D ở PC (mô phỏng, không nối PLC)

Hiện `config.ini` đã ở bậc D *(tài liệu: [12](12_CAUTION_BAC_B_THIET_BI.md) mục 1)*: `[safety_tier] name = D`, `override_max = 0.25`, `[soft_limits]` `-170,-115,-35,-35` / `170,108,175,175`, `speed_limit_pps = 210000, 131250, 175000, 18000`.

**Việc cần làm:**
1. Chạy mô phỏng giả lập, **không** thêm `--real`. Ví dụ *(lệnh lấy từ [05](05_CACH_CHAY.md), chưa chạy lại)*:
   `..\.venv\Scripts\python.exe ptp_list.py --joints "60,0,0,0" --override 0.25 --preview`
2. Xem quỹ đạo ở tab XEM TRƯỚC. Ở bậc D, tab này **không** cảnh báo vượt ±45° *(đã đọc code, [12](12_CAUTION_BAC_B_THIET_BI.md) mục 2.2)*, nên phải tự đọc góc khớp lớn nhất của quỹ đạo.
3. Kiểm khe hở va chạm (mesh) ở các tư thế biên bậc D: q3, q4 gần −35° và tư thế camera (J1 114°, q4 151°). Lề nhỏ nhất đã biết: 5,5° tại q4 = −35° *(tài liệu, [11](11_limit.md) mục 2)*; chưa kiểm lại sau khi đổi `z_min_mm`, `back_margin_mm`, `[generation_limits]`.
4. Chạy `PLC_Simulation/il_test.py` và `python -m robot.qd75_verify --demo ptp --override 0.25` để xem kết quả kiểm xung ở bậc D *(chưa chạy lại ở phiên này)*.
5. Lưu ý `[generation_limits]` q4 ≤ 80°: tư thế kiểm camera (q4 ≈ 151°) chỉ được nới trong tab VẬN HÀNH, **không** áp cho `ptp_list.py`.

**Điều cần biết khi đọc kết quả A:** "đạt" ở PC **không** có nghĩa là thiết bị nhận: thiết bị được báo đã bậc D (2026-11-30) và **ảnh GX Works2 2026-11-30 ([img/qd75_pr_2026-11-30_sau_khi_sua_pr8.png](img/qd75_pr_2026-11-30_sau_khi_sua_pr8.png)) cho thấy Pr.8, Pr.12, Pr.13, Pr.15 đã bậc D** (đọc từ ảnh; chưa kiểm từ phía PC / hành vi trên máy). Các dòng "giữ nguyên Pr.8 bậc B" ở mục dưới là kế hoạch cũ, đã đổi.

## Phần B. Test bậc D trên thiết bị

### B1. Điều kiện trước khi bắt đầu (chưa đủ)

1. **Bậc C chưa chạy.** Hiện chỉ đạt bậc B override ≤ 0,25 *(CLAUDE.md mục 2)*. `Safety.md` 8.7 bước 10 yêu cầu lên **C rồi mới D**, mỗi bậc chạy sạch rồi lặp từ bước 6. Bỏ qua C là trái quy trình tài liệu.
2. **Chưa có chân an toàn thật.** `IO_MAP` rỗng, FLS / RLS chưa gán, servo-on, đèn tháp, homing OPR, phanh J2 / J3 chưa làm *(CLAUDE.md mục 2, [11](11_limit.md) mục 5)*. Homing do người xác nhận gốc.
3. **Cữ chặn cơ khí J2, J3** chưa thấy ghi là đã lắp; `Safety.md` yêu cầu lắp trước bậc B trở lên.
4. **Rủi ro mở:** J4 là MR-J3-10A hay 10B; HG-KR có hợp MR-JE không.
5. **Lề cơ khí J2 ở bậc D chỉ 5,5–6,5°**, trong khi quãng dừng nhanh ở 100 % khoảng 5,6° *(tài liệu, `Safety.md` 8.4)*, nên J2 phải thu giới hạn mềm vào thêm ~3° (−112° … +105°) **hoặc** chạy chậm khi tới gần biên.

### B2. Mâu thuẫn cần xử lý trước

| Mục | `config.ini` hiện tại | Bậc D của QD75 (`Safety.md`) | Hệ quả (suy luận) |
|---|---|---|---|
| J2 giới hạn mềm | −115° … +108° | −112° … +105° (Axis 1: −311 111 / +291 667 xung) | PC cho phép rộng hơn QD75 D 3°. QD75 sẽ chặn trước PC ở vùng biên J2 |
| `ACC1_MS` / Pr.25, Pr.28 | `ACC1_MS = 1000` trong `qd75_trajectory.py` | 600 ms (đề xuất) | Với 1 000 ms, `qd75_verify` báo "bước đổi tốc cần 63 ms, lớn hơn một đoạn" ở override 1,0 *(tài liệu)*. Ở override 0,25 chưa chạy lại. Đổi giá trị này là **sửa code**, cần bạn yêu cầu rõ |

### B3. Danh sách tham số phải đổi đồng thời (nguồn: `Safety.md` 8.4a)

Thứ tự **trục**: Axis 1 = J2, Axis 2 = J1, Axis 3 = J4, Axis 4 = J3.

| Tham số | Axis 1 (J2) | Axis 2 (J1) | Axis 3 (J4) | Axis 4 (J3) |
|---|---|---|---|---|
| Pr.8 (xung/s), bậc D | 131 250 | 210 000 | 18 000 | 175 000 |
| JOG speed limit, bậc D | 27 000 | 33 000 | 5 500 | 27 000 |
| Pr.12 / Pr.13 (xung), bậc D | −311 111 / +291 667 | ±566 667 | −19 444 / +97 222 | −97 222 / +486 111 |
| Pr.25 / Pr.28 (ms), đề xuất | 600 | 600 | 600 | 600 |

Giữ nguyên: Pr.9/10 = 2 400 / 1 050 / 1 620 / 1 050 ms; rapid stop 600 / 300 / 400 / 300 ms; Pr.20 = 1; S-curve 100 %; AP / AL / AM = 10 000 / 10 000 / 1; **Pr.15 = 0 (Valid)** (tài liệu ghi hiện ±2³¹, tức tắt: *chưa kiểm trạng thái trên PLC*).

Driver (`Safety.md` 8.5):
- **PA11 / PA12 / PC01** (giới hạn mô-men): bậc D "theo tính toán ở mục 9" của `Truyen_Dong_QD75_Driver_HopSo.md`, **chưa có giá trị chốt** trong tài liệu. Phải so với catalog SHF-20 (cần đọc mã trên nhãn). Không để mặc định 100 %.
- **AL.52** (bậc D): đề xuất 9 / 5,5 / 7,5 / 0,8 vòng (J1 / J2 / J3 / J4), tức J1 ≈ 27° khớp. Mức này **không còn phát hiện va chạm kịp**; giám sát nhờ giới hạn mô-men và độ lệch bám ở PC (ngưỡng 2°). Nên đo Droop pulses thật thay cho giả định Kp = 37.
- Số hiệu tham số giữa MR-JE-A và MR-J3-A có thể khác nhau *(tài liệu, 8.8)*, phải đối chiếu theo tên trong MR Configurator2.

Phía PC (`config.ini`): đã ở bậc D; cần khớp lại J2 theo B2 và giữ `override_max = 0.25`. Sau khi đổi thì cập nhật [11](11_limit.md), [12](12_CAUTION_BAC_B_THIET_BI.md) và mục 2 của `CLAUDE.md`.

### B4. Trình tự thử gợi ý (suy luận từ `Safety.md` 8.7, chưa kiểm trên máy)

0. **Dừng khẩn và cơ khí:** E-stop trong tầm tay, cánh tay J2 / J3 được đỡ, tháo mũi khoan, spindle tắt, có người đứng E-stop.
1. Chạy lại **bậc B sạch** (B1–B5, `ptp_list.py --real --confirm-home --override 0.25`) trước khi đổi tham số, để có điểm so sánh.
2. **Bậc C** (nếu chưa làm): nâng Pr.8, mô-men, AL.52, giới hạn mềm theo `Safety.md`; chạy lại từ bước 6 của 8.7 (tới biên giới hạn mềm, đọc Droop pulses).
3. Đổi lên **bậc D** theo B3. Ghi lại giá trị đang có trước khi đổi (để quay về).
4. Kiểm lại `ACC1_MS` khớp Pr.25 / Pr.28 và so Md.20 thật với giả lập *(tài liệu)*.
5. Chạy **từng khớp ngắn**, **override 0,25**, trong ±45° trước (vùng đã quen), rồi mở rộng dần từng khớp ra biên bậc D. J2 ở biên chỉ ở tốc độ thấp.
6. Chạy tư thế đặc biệt (kiểm camera: J1 114°, q4 151°) chỉ sau khi các khớp đó đã chạy sạch riêng từng khớp.
7. Test lỗi có chủ ý (rút cáp mạng, ngắt servo-on một trục, bảng có bước nhảy lớn) theo 8.7 bước 9, ở bậc D.

### B5. Quy tắc luôn giữ khi chạy thật

- **Override luôn 0,25**; không dùng `--allow-fast`.
- Chỉ dùng `ptp_list.py`, **luôn** có `--confirm-home`; xem trước ở tab XEM TRƯỚC. **Không dùng `plc_job.py`** (không kiểm giới hạn mềm, không áp `override_max`).
- PLC chỉ cho **1 kết nối MC**: đóng GX monitor, `plc_cli`, GUI "PLC thật" trước khi chạy.
- Chỉ có PC kiểm q3 + q4, `z_min_mm = 50`, `[reach_limit]`, `[generation_limits]`; PLC không biết các ràng buộc này.
- Nếu vượt ±45° mà QD75 chưa đổi bậc: QD75 chặn, robot dừng ở tư thế không dự kiến.

## Phần C. Test D trực tiếp trên máy thật (không qua bậc C)

Người vận hành đã chọn đi thẳng lên D (2026-11-30). **Đây là bỏ qua bước 10 của `Safety.md` 8.7** (C rồi mới D); rủi ro do bỏ bậc này là của người vận hành. Phần C chỉ liệt kê cách giảm rủi ro, **không thay** việc kiểm của bạn. Mọi mục dưới đây *chưa kiểm trên máy*.

### C1. Ý chính: ở override 0,25, "bậc D" thực chất là mở rộng tầm quay, không phải tăng tốc

*(suy luận từ [12](12_CAUTION_BAC_B_THIET_BI.md) mục 3 và `Safety.md` 8.4a, chưa kiểm trên máy)*
- Override là hệ số co quỹ đạo: tốc độ × k, gia tốc × k², jerk × k³. Với k = 0,25 và `speed_limit_pps` bậc D, tốc độ lệnh lớn nhất xấp xỉ **0,25 × bậc D** (J2: 131 250 × 0,25 ≈ 32 800 xung/s; J1: 52 500; J3: 43 750; J4: 4 500). Các số này **nhỏ hơn Pr.8 bậc B** (37 500 / 60 000 / 50 000 / 5 000 theo thứ tự trục J2 / J1 / J3 / J4), nên Pr.8 bậc B vẫn đủ ở override 0,25.
- Vì vậy có hai mức thay đổi thiết bị, **chọn một**:

| | Mức tối thiểu (khuyến nghị cho lần đầu) | Mức đầy đủ bậc D |
|---|---|---|
| Đổi trên QD75 | **Pr.12 / Pr.13** (giới hạn mềm) theo bậc D, **Pr.15 = 0 Valid** | Thêm Pr.8, JOG limit, Pr.25 / Pr.28 = 600 ms |
| Đổi trên driver | **Không đổi** (giữ mô-men và AL.52 bậc B) | Thêm PA11 / PA12 / PC01, AL.52 bậc D |
| Đổi trên PC | `[soft_limits]` J2 về −112 / +105; `ACC1_MS` giữ 1000 | `ACC1_MS` = 600 (sửa code) |
| Lý do | Tốc độ, gia tốc, mô-men giữ như đã chạy sạch ở bậc B; chỉ thêm tầm quay | Chỉ cần khi chạy override > 0,25, **không dùng** ở lần test này |

- Giữ giới hạn mô-men và AL.52 ở bậc B (chặt hơn bậc D) là **lớp bảo vệ va chạm duy nhất còn lại**, vì AL.52 bậc D (J1 ≈ 27° khớp) không còn phát hiện va chạm kịp *(tài liệu, `Safety.md` 8.5.2)*.
- Cần xác nhận trước khi tin: chạy mô phỏng PTP ở override 0,25 và kiểm số xung/s lớn nhất từng trục **≤ Pr.8 bậc B** (`qd75_verify --demo ptp --override 0.25` hiện so với `speed_limit_pps` bậc D, nên phải tự so với Pr.8 bậc B). *Chưa chạy.*
- **Mô-men bậc B chưa chắc đủ ở tư thế xa:** J2 đỉnh khoảng 18 N·m ở tư thế gần ngang, giới hạn 20 % cho 40–51 N·m *(tài liệu, 8.5.1, ước lượng)*. Nếu driver báo quá tải (AL.50 / AL.51) khi ra biên, tăng **mỗi lần 5 %**, không nhảy thẳng lên bậc D.

### C2. Chuẩn bị cơ khí (làm trước, không bỏ qua)

1. **Cữ chặn cơ khí J2, J3** lắp xong, bắt chặt, kiểm bằng tay (tắt servo, đẩy nhẹ tới cữ). Ghi vị trí cữ theo góc khớp thực.
2. **Lề tới cữ:** giới hạn mềm phải nằm trong cữ ít nhất `f × θ_dừng + 2°` *(tài liệu, 8.4)*. Với f = 0,25 và θ_dừng J2 ≈ 5,6° thì khoảng 3,4° *(suy luận)*, nhỏ hơn lề đo trên mesh 5,5–6,5°; vẫn nên dùng J2 −112° / +105° theo bảng bậc D để khớp tài liệu. **Đo lại cữ thật, không dựa vào mesh.**
3. **Cáp J1 ±170°:** kiểm cáp động cơ / encoder / spindle còn đủ độ chùng khi quay ra ±170°, không bị kéo căng, không quấn quanh trục. `Safety.md` 8.4 nói công tắc hành trình cho J1 chỉ cần khi có cáp quấn: **cần xem thực tế**.
4. **Đỡ cánh tay J2 / J3** khi thử lần đầu *(tài liệu, 8.7 bước 0)*; nếu không thể đỡ ở tư thế biên thì bắt buộc có cữ chặn đã kiểm.
5. **Vùng chạy trống:** cây camera (đế ≈ (305,4; −497,4)), gá dao, phôi, người. Khe hở robot–camera tính được 134,4 mm ở tư thế chụp *(mô hình hộp, chưa kiểm mesh)*. Dọn mọi vật trong tầm với của robot ở D.
6. **Tháo mũi khoan, tắt spindle.**

### C3. Chuẩn bị điện / an toàn

1. **E-stop** cắt được nguồn **driver** (thử bằng cách bấm khi robot đứng yên, rồi khi chạy chậm). Có **người thứ hai** đứng cạnh E-stop suốt buổi thử.
2. Kiểm tra tín hiệu dừng theo `Safety.md` 8.7 bước 3 (E-stop, FLS / RLS, cửa). Hiện `IO_MAP` rỗng, FLS / RLS **chưa gán**; không có bằng chứng PLC đang dừng theo các tín hiệu này. **Không giả định có.** Nếu chân FLS / RLS để hở và QD75 báo sai thì nối tắt tới khi lắp *(tài liệu, 8.4)*.
3. **Phanh J2 / J3 chưa xác nhận** *(CLAUDE.md mục 2)*: khi tắt servo hoặc E-stop, tay có thể rơi; chuẩn bị đỡ tay hoặc chọn tư thế dừng hợp lý.
4. **Sao lưu trước khi đổi** (để quay về bậc B): xuất / chụp toàn bộ tham số QD75 từ GX Works2; lưu tham số driver từ MR Configurator2; sao lưu `config.ini` vào `_backup\` (tên có ngày). Không ghi đè bản sao lưu cũ.

### C4. Chuẩn bị tham số (mức tối thiểu ở C1)

Thứ tự **trục**: Axis 1 = J2, Axis 2 = J1, Axis 3 = J4, Axis 4 = J3. Giá trị từ `Safety.md` 8.4a *(chưa kiểm chứng trên máy)*.

| Tham số QD75 | Axis 1 (J2) | Axis 2 (J1) | Axis 3 (J4) | Axis 4 (J3) |
|---|---|---|---|---|
| Pr.12 / Pr.13 (xung), bậc D | −311 111 / +291 667 | ±566 667 | −19 444 / +97 222 | −97 222 / +486 111 |
| Pr.15 | 0 (Valid) cả 4 trục | | | |
| ~~Giữ nguyên (bậc B)~~ **Đã đổi sang bậc D (ảnh 2026-11-30)** | Pr.8 = 131 250 | Pr.8 = 210 000 | Pr.8 = 18 000 | Pr.8 = 175 000 |

- Đổi **dấu** hoặc **hoán đổi** hai giá trị nếu chiều quay thực ngược mô phỏng (đã kiểm ở B1–B5 chưa: **chưa thấy ghi** trong tài liệu, kiểm lại bằng JOG nhỏ).
- Dịch ra góc (suy luận, theo 10 000 xung/vòng và tỉ số 120 / 100 / 100 / 20): J1 ±170°, J2 −112° … +105°, J3 −35° … +175°, J4 −35° … +175°. Đối chiếu với `config.ini [soft_limits]` bậc D: **J2 hiện −115 / +108, phải sửa về −112 / +105** (sửa `.ini`, cần bạn yêu cầu rõ).
- **Giới hạn mềm chỉ đúng khi gốc đúng.** QD75 chưa có homing OPR, gốc do người xác nhận: nếu vị trí hiện tại không phải 0 khi robot ở home thật thì mọi giới hạn bị lệch. Trước mỗi buổi: xác nhận robot ở **dấu home vật lý**, đọc Md.20 (hoặc vị trí hiện tại trong monitor) của cả 4 trục = 0.
- Pr.14 giữ "Sending current value"; Pr.20 = 1 cả 4 trục.
- Pr.15 hiện ghi ±2³¹ (tắt): **kiểm trạng thái hiện tại trên PLC** trước khi đổi.

### C5. Chuẩn bị phía PC

1. `config.ini`: `name = D`, `override_max = 0.25`, `speed_limit_pps` bậc D (đã đặt), `[soft_limits]` J2 theo C4. Không dùng `--allow-fast`.
2. **Giới hạn hiện hành của PC cắt bớt tầm D** *(đã đọc [11](11_limit.md); chưa thử từng lệnh)*: `[reach_limit] back_margin_mm = 125.3` và `[generation_limits] max_deg = none, 30, 80, 120` (q4 đổi 2026-12-01) làm q2 thực tế chỉ tới khoảng +30° (phía sau); `z_min_mm = 50`; q3 + q4 ≥ 0. Nghĩa là **J2 +105° của QD75 không với tới được từ `ptp_list.py`**, trừ khi nới các giới hạn này (không nên, chưa kiểm mô-men / cáp). Test J2 phía âm (−112°) và các khớp khác; ghi rõ vùng nào chưa test.
3. Mọi quỹ đạo phải qua: mô phỏng giả lập (không `--real`) → tab XEM TRƯỚC (đọc góc lớn nhất tay, vì bậc D không có cảnh báo ±45°) → mới `--real --confirm-home`.
4. Lệnh thật (theo [05](05_CACH_CHAY.md) C4): `ptp_list.py --joints "..." --override 0.25 --real --confirm-home`. **Không dùng `plc_job.py`.** Đóng GX monitor, `plc_cli`, GUI "PLC thật" (PLC chỉ cho 1 kết nối MC).

### C6. Trình tự test D gợi ý (từng khớp, từ gần ra xa)

*(suy luận, chưa chạy; tất cả ở override 0,25, người thứ hai ở E-stop, quan sát bằng mắt)*

| Bước | Mục tiêu | Ví dụ lệnh (độ, thứ tự J1, J2, J3, J4) | Tiêu chí qua |
|---|---|---|---|
| 0 | Lặp lại 1 bài bậc B đã đạt (ví dụ B1) sau khi đổi tham số | `--joints "20,0,0,0"` | Chạy giống trước, Md.20 khớp lệnh |
| 1 | J1 trong ±45° | `"40,0,0,0"` rồi `"-40,0,0,0"` | Không AL, vị trí lặp lại |
| 2 | J1 mở rộng từng nấc | `"70,0,0,0"`, `"100,0,0,0"`, `"130,0,0,0"`, `"160,0,0,0"` rồi phía âm | Cáp không căng; không AL.52 / AL.50 / AL.51 |
| 3 | J2 phía âm (ra trước), nấc 10–15° | `"0,-60,0,0"` … tới gần −105° | Nghe tiếng, theo dõi dòng; dừng nếu rung |
| 4 | J3, J4 dương rồi âm tới −30° | `"0,0,30,0"`, `"0,0,0,30"`, … | q3 + q4 ≥ 0; không chạm LINK2 |
| 5 | Tổ hợp tới tư thế kiểm camera (J1 114°, q4 151°) | chỉ sau khi từng khớp ở bước 1–4 sạch | Khe hở thực với cây camera; **mô phỏng báo 134,4 mm** |
| 6 | Dừng khẩn có chủ ý ở giữa hành trình | bấm E-stop khi robot đang chạy chậm | Dừng đúng, đo quãng dừng so với tính toán |

**Ghi chép mỗi bước:** lệnh, góc lệnh, vị trí QD75 đọc về (Md.20 / `D220..D227`), mã lỗi `D212..D215`, độ trễ bám (Droop pulses), dòng / nhiệt độ nếu có.

**Dừng ngay (E-stop) và không đi tiếp khi:** có tiếng lạ / rung; driver báo AL (đặc biệt AL.50, AL.51, AL.52); QD75 báo lỗi giới hạn mềm hoặc 523; vị trí đọc về lệch lệnh quá ngưỡng 2° (giám sát bám, `Safety.md` 8.5.2); cáp căng; có khe hở nhỏ hơn dự kiến. Sau mỗi lần dừng: tìm nguyên nhân, **không** tăng tốc hay override để "thử lại".

### C7. Điều chưa biết, cần xác nhận trước khi chạy

- Chiều quay và dấu Pr.12 / Pr.13 sau khi đổi: chưa có bằng chứng.
- Hành vi QD75 khi quỹ đạo vượt giới hạn mềm giữa chừng (dừng ngay hay giảm tốc): *(tài liệu 8.8: cần thử ở bậc A)*.
- Giới hạn mô-men thực tế đang đặt trên driver: **chưa có trong tài liệu**.
- Mức độ lề cơ khí thực của J2, J3 sau khi lắp cữ (tài liệu chỉ có số tính từ mesh).
- Số hiệu tham số driver J4 (MR-J3 hay MR-JE): *rủi ro mở*.

## Việc cần bạn quyết định

0. **Đã chọn (2026-11-30): test D trực tiếp trên máy thật, bỏ qua bậc C.** Còn hai việc: chọn mức tối thiểu hay mức đầy đủ ở C1, và xác nhận tư thế J2 phía dương sẽ **không** được test (do giới hạn PC).
1. Test bậc D là phần A (mô phỏng) hay phần B (thiết bị)? Nếu B, có làm bậc C trước không. *(đã trả lời ở mục 0 cho phần B; phần A vẫn nên làm trước)*
2. Có đặt J2 trong `config.ini` về −112° / +105° cho khớp QD75 bậc D không? (sửa `.ini`, cần bạn yêu cầu rõ)
3. Có đổi `ACC1_MS` thành 600 không? (sửa `.py`)
4. Giới hạn mô-men D cho từng driver: cần mã SHF-20 trên nhãn để tính.
