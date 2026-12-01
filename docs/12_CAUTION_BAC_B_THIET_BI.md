# 12. CAUTION: PC ở bậc D, THIẾT BỊ vẫn ở bậc B, override cố định 0,25

Lập 2026-11-27 theo yêu cầu người vận hành, để nhớ. Nguồn: `PC_Code/config.ini` và code đã đọc, cùng [11_limit.md](11_limit.md), `Safety.md` mục 8. **Chưa kiểm trên thiết bị.** Phần "đã đọc code" khác với "suy luận", ghi rõ từng mục.

> **Cập nhật 2026-11-30 (mới nhất):** ảnh GX Works2 QD75 người dùng gửi ([img/qd75_pr_2026-11-30_sau_khi_sua_pr8.png](img/qd75_pr_2026-11-30_sau_khi_sua_pr8.png)) cho thấy **Pr.8 = 131 250 / 210 000 / 18 000 / 175 000, soft limit trên / dưới = bậc D (J1 ±566 667), Pr.15 Valid**, tức các dòng "B (chưa đổi)" của Pr.8 và Pr.12/13 ở bảng dưới **đã lỗi thời** (đọc từ ảnh; chưa kiểm hành vi trên máy; PLC READY tắt/bật chưa chứng minh). PA11 / PA12 vẫn chưa kiểm. Trước đó: người dùng báo **thiết bị đã chuyển sang bậc D**; từ phía PC mình **chưa kiểm** qua MC (địa chỉ bộ nhớ đệm chưa có trong dự án). Các dòng "B (chưa đổi)" của bảng dưới là **trạng thái cũ**; mục 2 đến 4 vẫn là **dự phòng** nếu một tham số còn bậc B (đối chiếu trong GX Works2 theo bảng C4 của [13](13_TEST_BAC_D.md)). Driver J1 đã đổi nhiều tham số khi dò tiếng kêu (PA09, PA08, PB06...): xem mục "Tham số driver J1" trong [driver_para_set.md](../Hardware/driver_para_set.md) nếu đã cập nhật; chưa thì lấy từ ảnh thông số của người dùng.

## 1. Tình trạng hiện tại (một bảng để nhớ)

| Lớp | Bậc hiện tại | Giá trị | Ghi chú |
|---|---|---|---|
| PC: `[safety_tier]` | **D** | `name = D`, `override_max = 0.25` | Override **cố định 0,25**, không nâng lên 1,0 |
| PC: `[soft_limits]` | **D** | `-170,-115,-35,-35` / `170,108,175,175` | Dùng để mô phỏng và xem trước |
| PC: `[drive] speed_limit_pps` | **D** | `210000, 131250, 175000, 18000` (J1..J4) | PC kiểm theo số này |
| QD75 Pr.8 (tốc độ) | **B** (chưa đổi) | Axis 1..4 = 37500 / 60000 / 5000 / 50000 | Thứ tự **trục**, không phải khớp |
| QD75 Pr.12 / Pr.13 (soft limit) | **B** (chưa đổi) | ±45° | Đây là lớp duy nhất chặn ở PLC |
| Driver PA11 / PA12 / PC01 (giới hạn mô-men) | **B** (chưa đổi) | Giá trị đặt thực tế: chưa có trong tài liệu | Chạy thử 30 % theo `Safety.md` |
| Cữ chặn cơ khí J2, J3 | Không thấy ghi là đã lắp | | `Safety.md` yêu cầu lắp trước khi chạy bậc B trở lên |

## 2. CAUTION về thiết bị bậc B (khi PC đang ở bậc D)

1. **PC rộng hơn thiết bị.** PC cho phép q1 ±170°, q2 -115..108°, q3, q4 tới 175°, còn QD75 chỉ ±45° (Pr.12 / Pr.13). Quỹ đạo hợp lệ ở PC mà vượt ±45° sẽ bị QD75 chặn hoặc báo lỗi. *Suy luận từ cấu hình, chưa chạy thử.* Nếu QD75 dừng giữa chừng thì robot dừng ở tư thế không dự kiến.
2. **Tab XEM TRƯỚC không cảnh báo vượt ±45° ở bậc D.** Cảnh báo "rộng hơn ±45°" chỉ hiện khi `tier == 'B'` (`gui/preview.py`, dòng 151–153, đã đọc code). Xem trước "đạt" **không** có nghĩa là QD75 chấp nhận. Phải tự kiểm: mọi góc khớp trong quỹ đạo phải nằm trong ±45° trước khi chạy thật.
3. **Tốc độ.** PC kiểm tốc độ từng trục theo `speed_limit_pps` bậc D (lớn hơn bậc B khoảng 3,5 lần), còn Pr.8 trên QD75 vẫn là bậc B. Với override 0,25 thì tốc độ lệnh thấp hơn nhiều, nhưng PC không còn báo khi quỹ đạo vượt Pr.8 bậc B. *Suy luận; chưa kiểm hành vi QD75 khi vượt Pr.8.*
4. **Các kiểm tra chỉ có ở PC, PLC không biết:** q3 + q4, `z_min_mm = 50`, `[reach_limit]` (`back_margin_mm = 125.3`), `[generation_limits]`. PC lỗi hoặc bị bỏ qua thì không còn lớp nào chặn. Đã ghi ở [11_limit.md](11_limit.md).
5. **`plc_job.py` không kiểm giới hạn mềm và không áp `override_max`.** Chỉ `ptp_list.py` áp. Dùng `plc_job.py` thì bậc D và trần 0,25 **không** có tác dụng.
6. **Không có `--confirm-home` thì `--real` chạy ngay**, không có bước xác nhận và xem trước. Luôn dùng `--confirm-home` (và xem tab XEM TRƯỚC trước).
7. **`--allow-fast`** bỏ qua trần override. Không dùng khi chưa được phép.
8. **Lề va chạm của bậc D.** Giới hạn q3, q4 bậc D (-35) là phần đã kiểm lề trên mesh CAD (lề nhỏ nhất 5,5° tại q4 = -35, 12,5° tại home). Đây là mesh lý tưởng, chưa tính độ rơ hộp số, độ võng chi tiết in 3D, cáp, quãng dừng khẩn. Chưa kiểm bằng mesh lại sau các thay đổi `z_min_mm`, `back_margin_mm`, `[generation_limits]` ở [11_limit.md](11_limit.md).
9. **Phía sau và cao:** `back_margin_mm = 125.3` cho tay trên ngả sau tới q2 ≤ 30°, chưa kiểm mô-men, cáp, tải thật.
10. **Chưa làm (không thay đổi):** chân an toàn thật (`IO_MAP` rỗng), servo-on, đèn tháp, homing OPR (người xác nhận gốc), phanh J2 / J3. Rủi ro mở: J4 là MR-J3-10A hay 10B; HG-KR có hợp MR-JE không.

## 3. CAUTION về override hiện tại

- **Override luôn dùng 0,25.** `override_max = 0.25` (bậc B), GUI mô phỏng xung mặc định 25 %.
- Override là hệ số co quỹ đạo: tốc độ giới hạn × k, gia tốc × k², jerk × k³, thời gian chạy dài ra 1/k.
- `ptp_list.py --real --override X` dừng nếu X > 0,25 (trừ `--allow-fast`). **Dòng lệnh phải tự gõ `--override 0.25`**; mình không thấy giá trị mặc định của tham số này trong code đã đọc.
- Trần 0,25 là kiểm tra ở PC, không thay thế Pr.8 và giới hạn mô-men ở thiết bị.

## 4. Quy trình khuyến nghị (tóm tắt, chưa kiểm trên máy)

1. Mô phỏng và tab XEM TRƯỚC ở PC (bậc D).
2. **Tự kiểm tay:** mọi góc khớp trong quỹ đạo nằm trong ±45°, nếu muốn chạy thật với thiết bị bậc B.
3. `ptp_list.py --real --confirm-home --override 0.25`, quan sát, sẵn sàng dừng khẩn.
4. Muốn chạy ngoài ±45°: **phải** đổi thiết bị đồng thời (Pr.8, Pr.12, Pr.13, PA11, PA12, PC01) và lên bậc từng nấc, theo [11_limit.md](11_limit.md) mục 6. Chưa làm.

## 5. Khi đổi lại

Đổi `[safety_tier]`, `[soft_limits]`, `speed_limit_pps` thì phải đổi đồng thời các mục ở bảng mục 1 và cập nhật tài liệu này, [11_limit.md](11_limit.md), mục 2 của `CLAUDE.md`.
