# 14 – Nâng override sau khi test bậc D xong

Ngày: 2026-11-30. Chỉ là tài liệu chuẩn bị; **chưa chạy gì trên máy**, chưa sửa code / `config.ini` / ST.

Bối cảnh: test bậc D ([docs/13](13_TEST_BAC_D.md)) chạy với **override cố định 0,25**. Mục này nói cần làm gì **trước khi** nâng lên trên 0,25.

Nhãn: *[đã đọc code]* = đọc từ file; *[suy luận]* = tính / suy từ số liệu; *[chưa kiểm]* = chưa thử trên máy.

## 1. Vì sao không nâng thẳng

- Override là hệ số co thời gian: tốc độ ×k, gia tốc ×k², jerk ×k³ *[đã đọc code]*.
- **Cập nhật 2026-11-30: Pr.8 trên QD75 đã bậc D (ảnh GX Works2), nên ý "Pr.8 bậc B" dưới đây không còn là ràng buộc; Pr.8 và `speed_limit_pps` đã khớp.**
- Ở 0,25, tốc độ lệnh ≈ 0,25 × bậc D nên còn dưới Pr.8 bậc B của thiết bị *[suy luận, chưa kiểm]*. Trên 0,25 thì tốc độ lệnh có thể vượt Pr.8 hiện tại, QD75 sẽ cắt hoặc báo lỗi.
- Bậc D còn thiếu: Pr.25 / Pr.28 (gia tốc), mô-men giới hạn driver, và kiểm chứng AL.52 *[chưa kiểm]*.

## 2. Điều kiện bắt đầu (cổng vào)

Chỉ nâng khi **tất cả** đã đạt ở override 0,25:
1. Mọi khớp chạy tới sát biên bậc D, không AL driver, không lỗi QD75.
2. Đã ghi lại độ trễ bám (Droop pulses) thật của từng khớp.
3. Đã so Md.20 thật với giả lập (QD75 giả là hình thang, lệch thời gian vài chục %) *[đã đọc code]*.
4. Không có va chạm, tiếng lạ, rung ở khớp nào.

## 3. Thứ tự việc cần làm

| # | Việc | Loại | Ghi chú |
|---|---|---|---|
| 1 | **ĐÃ ĐỔI 2026-11-30 (ảnh GX Works2, chưa kiểm hành vi trên máy):** Pr.8 = 131 250 / 210 000 / 18 000 / 175 000 | Tham số QD75 (GX Works2) | Số lấy từ `Safety.md` 8.4a; thứ tự theo trục QD75 (Axis1=J2, Axis2=J1, Axis3=J4, Axis4=J3), kiểm lại khi nhập |
| 2 | Đổi **JOG limit** lên 27 000 / 33 000 / 5 500 / 27 000 | Tham số QD75 | Như trên |
| 3 | Đổi **Pr.25 / Pr.28** xuống 600 ms | Tham số QD75 | Phải khớp hằng số ở bước 4 |
| 4 | Đổi `ACC1_MS` từ 1000 sang 600 trong `plc_link/qd75_trajectory.py` | **Sửa code, chỉ khi người dùng yêu cầu rõ** | Liệt kê tài liệu ảnh hưởng trước (docs/09 mục 2) |
| 5 | Tính giới hạn mô-men **PA11 / PA12 / PC01** và ngưỡng AL.52 | Tham số driver | Cần mã hộp số SHF-20 trên nhãn; đặt bằng ≈ 2,5 × Droop đo được *[suy luận]* |
| 6 | Nâng `override_max` trong `config.ini` | **Sửa `.ini`, chỉ khi người dùng yêu cầu rõ** | Nâng từng nấc, không nhảy thẳng 1,0 |
| 7 | Mỗi nấc: lặp các bước thử từ tới biên giới hạn mềm, đo Droop | Test thật | Theo `Safety.md` 8.7 từ bước 6 |

## 4. Quãng dừng tăng theo tốc độ

Ở 100 % tốc độ, quãng dừng ước tính ≈ 8,6° (J1), 5,6° (J2), 8,6° (J3), 5,6° (J4) *[suy luận từ Safety.md, chưa đo]*. Nếu lề cơ khí J2 chỉ 5,5–6,5° thì rất sát: thu giới hạn mềm J2 vào, hoặc chạy chậm gần biên.

## 5. Nấc đề xuất *[đề xuất, người dùng quyết]*

0,25 → 0,4 → 0,6 → 0,8 → 1,0. Mỗi nấc chỉ lên khi nấc trước sạch hoàn toàn (không AL, Droop trong dự kiến, nhiệt độ motor / hộp số bình thường).

## 6. Quy tắc

- `ptp_list.py --real` dừng nếu `--override` > `override_max`, trừ khi có `--allow-fast`. **Không dùng `--allow-fast`** nếu chưa được cho phép rõ *[đã đọc code]*.
- `--override` mặc định của `ptp_list.py` là 0,3 (> 0,25): luôn truyền `--override 0.25` tường minh ở đợt test này *[đã đọc code]*.
- `plc_job.py` **không** áp `override_max` và không kiểm giới hạn mềm: không dùng để thử ở tốc độ cao.
- Luôn có `--confirm-home` khi `--real`.

## 7. Chưa biết / cần người dùng quyết

- Mã SHF-20 chính xác và mô-men cho phép (để tính PA11 / PA12 / PC01).
- Nấc override cuối cùng cần đạt (1,0 hay thấp hơn).
- Có thu giới hạn mềm J2 khi override cao hay không.
- Địa chỉ / số hiệu Pr, PA ngoài `Safety.md` và `Hardware/`: **chưa có**, không tự điền.
