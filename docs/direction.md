# Đảo chiều quay một khớp (ví dụ J1 đi ngược)

Ghi ngày 2026-11-30. **Cập nhật cùng ngày:** người dùng đã chọn **nơi 2 (Rotation direction của QD75)** cho J1. Ảnh GX Works2 người dùng gửi cho thấy Axis #2 (= J1) = `1: Increase Present Value by Reverse Pulse Output`; Axis #1 (= J2) cũng = 1; Axis #3 (J4) và Axis #4 (J3) = 0 (đọc từ ảnh). `[joint_zero] direction` trong `config.ini` đang `1, 1, 1, 1` (đã đọc), tức không đảo ở PC. **Cần xác nhận:** PA14 của driver J1 vẫn bằng 0 (nếu đã đổi thành 1 thì J1 bị đảo hai lần). **Chưa kiểm bằng JOG ±5° so với mô phỏng.** Ảnh lưu: [img/qd75_pr_2026-11-30_sau_khi_sua_pr8.png](img/qd75_pr_2026-11-30_sau_khi_sua_pr8.png) (ảnh lần 2: Rotation direction vẫn 1 / 1 / 0 / 0 theo Axis #1..#4, không đổi so với ảnh lần 1).

Nguồn trong dự án: [driver_para_set.md](../Hardware/driver_para_set.md) (PA14, mục 3 và mục 6 bước 4), [Truyen_Dong_QD75_Driver_HopSo.md](../Hardware/Truyen_Dong_QD75_Driver_HopSo.md) (Rotation direction), [QD75D4_Cau_Hinh.md](../Mitsubishi_Code/QD75D4_Cau_Hinh.md) (dòng 30), [04_FAULT_THUONG_GAP.md](04_FAULT_THUONG_GAP.md), [09_CAP_NHAT_VA_CAN_CHINH.md](09_CAP_NHAT_VA_CAN_CHINH.md) mục 4, `Safety.md` (PA14).

## 1. Nguyên tắc

**Chỉ đảo chiều ở MỘT nơi.** Đảo hai nơi thì chúng triệt tiêu nhau và khớp lại đi ngược.

## 2. Trước khi đảo, kiểm hai điều

1. **Đúng là ngược chiều, hay nhầm trục?** Thứ tự trục khác thứ tự khớp: **Axis1 = J2, Axis2 = J1, Axis3 = J4, Axis4 = J3**. Nếu JOG "Axis 2" mà khớp quay không phải J1, đó là lỗi trục, không phải lỗi chiều. Xem `docs/10` và `qd75_axis = 2, 1, 4, 3` trong `config.ini`.
2. **Ngược so với cái gì?** Chuẩn của dự án là chiều dương trong **mô phỏng 3D** (`docs/09` mục 4: JOG ±5° rồi so với mô phỏng).

Lưu ý: ảnh MR Configurator2 ghi cột **"Axis1"** dù driver đang xem là J1 (QD75 Axis 2, driver 4). Đó là sai lệch đánh số trong phần mềm (người dùng xác nhận 2026-11-30). Kiểm đúng driver trước khi ghi tham số.

## 3. Ba nơi có thể đảo

| # | Nơi đảo | Cách | Phải làm thêm | Ghi chú |
|---|---|---|---|---|
| 1 | **PA14** trên driver | `0` → `1` (hiện đọc được `0`, ảnh thông số 2026-11-30) | Tham số có dấu `*`: **tắt/bật nguồn driver**, rồi đọc lại | Không sửa code. GX Works2, JOG, `ptp_list` đều thấy chiều mới. Chiều JOG trong Configurator2 cũng đổi theo. |
| 2 | **Rotation direction** trong tham số QD75 (trục tương ứng) | Đổi trong GX Works2 | Nạp lại tham số QD75 | Số hiệu Pr. **chưa có trong dự án**: tra theo tên. Chiều JOG của Configurator2 không đổi, nên lệch với QD75. |
| 3 | **`direction`** trong `PC_Code/config.ini` mục `[joint_zero]` | Đổi phần tử tương ứng thành `-1` | Cần được yêu cầu rõ (CLAUDE.md quy tắc 1) | `docs/04`: áp dụng cho cả mô phỏng và chuyển đổi xung. Kéo theo home offset và giới hạn mềm cần kiểm lại. |

Khuyến nghị ban đầu là **PA14**; người dùng đã chọn **nơi 2 (QD75)**. Hệ quả: JOG trong MR Configurator2 (chế độ tốc độ, không qua QD75) vẫn theo chiều cũ của driver, nên sẽ **ngược** với GX Works2 / `ptp_list` trên J1. Đó là bình thường, đừng đổi thêm nơi nào khác để "cho khớp".

## 4. Sau khi đảo (bắt buộc)

- **Giới hạn mềm và vị trí home:** Pr.12 / Pr.13 của QD75 và `[soft_limits]` không đổi theo chiều. Khớp đảo chiều sẽ chạm giới hạn ở phía ngược lại. Kiểm lại trước khi chạy `ptp_list`.
- **JOG nhẹ ±5°** rồi xem Md.20 (trong PLC) và so với mô phỏng. Chưa kiểm trên máy.
- Nếu đổi PA14 trên driver khác (J2, J3, J4), lặp lại đúng thứ tự trục ở mục 2.
- Ghi vào [driver_para_set.md](../Hardware/driver_para_set.md) giá trị PA14 đã đặt cho từng driver.

## 5. Chưa kiểm

- Hướng "đúng" của J1 khi chạy thật so với mô phỏng chưa được ghi nhận bằng phép thử có chủ đích (`GIOI_HAN_GOC_KHOP.md` dòng 373: home và chiều quay chưa xác nhận trên máy thật).
- Số hiệu Pr. của Rotation direction (ảnh chỉ ghi tên, không ghi số).
- Pulse output mode của QD75 là **0: PULSE/SIGN** (cả 4 trục, theo ảnh 2026-11-30). Ghi chú trước đó "có thể là CW/CCW" là suy đoán, **đã loại**. PA13 đang đọc được `0100` (ảnh driver), `driver_para_set.md` ghi `0111h` cho dạng xung có dấu. Hai chiều JOG và 10 000 xung = 1 vòng đã đạt nên chưa đổi; cần đối chiếu bảng PA13 trong manual MR-JE (chưa kiểm). Không đổi PA13 để sửa chiều.
- Axis #1 (J2) cũng đang ở Rotation direction = 1; chưa biết đó là giá trị cũ hay mới đổi, và J2 có đang cùng chiều mô phỏng không (người dùng chỉ báo J1 ngược).
