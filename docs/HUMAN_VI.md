# ThuanMan RobotCNC trong 5 phút (cho chủ repo)
Cập nhật 2026-12-19. Từ nay Claude quản repo; tài liệu chi tiết viết bằng tiếng Anh cho Claude. Trang này là bản người đọc.

## Là gì
Robot 4 khớp khoan lỗ. Spindle là servo riêng (không phải khớp). PC (Python) lập quỹ đạo; PLC Mitsubishi Q10UDEH + QD75D4 phát xung cho 4 driver servo; hộp số 1:120, 100, 100, 20.

## Một chuyển động diễn ra thế nào
1. PC tính đường đi mượt (septic; S-curve khi ăn dao) cho cả 4 khớp.
2. Chia thành đoạn ~50 ms (tối đa 590) theo xung, kiểm giới hạn.
3. Ghi xuống PLC qua Ethernet (chỉ 1 kết nối).
4. PLC kiểm an toàn + lệnh, chép đoạn vào QD75, QD75 chạy 4 trục cùng lúc.
5. PC so xung cuối với kế hoạch.
Lưu ý: thứ tự khớp J1..J4 khác thứ tự trục QD75 (J2, J1, J4, J3).

## Đang có
- Ngoại tuyến: mô phỏng 3D, động học, quỹ đạo, PLC giả; PLC logic 29/29, spindle 51/51.
- Máy thật: chạy bậc B, override ≤ 0,25. Chương trình spindle đã nạp và đã khoan thật (theo bạn báo, chưa log).
- Bậc D đã đặt trong config và QD75 nhưng chưa kiểm trên máy.

## Còn thiếu
Chân an toàn thật (E-stop chưa gán), servo-on, đèn tháp, homing, phanh J2/J3, camera thật, điểm thay dao chưa căn chính xác, chiều dài mũi khoan chưa đo. Chưa rõ: J4 là driver 10A hay 10B; motor có hợp MR-JE không.

## Quy tắc an toàn luôn áp dụng
- Không chạy PLC thật nếu bạn không yêu cầu; mặc định mô phỏng.
- Không nâng bậc, không `--allow-fast`, không sửa limit khi chưa được yêu cầu.
- Không bịa mã lỗi / số Pr / địa chỉ chân; thiếu thì nói thiếu.
- Chỉ commit/push khi bạn bảo.

## Tài liệu ở đâu
`docs/INDEX.md` là bản đồ. Chính: `system/overview.md`, `system/status_log.md`, `safety/safety.md`, `ops/operations.md`. Số liệu sống: `PC_Code/config.ini`. Bản tiếng Việt gốc: file zip `ThuanMan_md_VN_2026-12-19.zip` cạnh thư mục repo.

## Việc nên làm tiếp
1. Đấu và gán chân an toàn thật. 2. Kiểm bậc D trên máy bằng JOG nhỏ, rồi ghi limit thật. 3. Ghi log kết quả spindle. 4. Đo chiều dài mũi. 5. Lắp camera thật, hiệu chuẩn, rồi khoan tự động.
