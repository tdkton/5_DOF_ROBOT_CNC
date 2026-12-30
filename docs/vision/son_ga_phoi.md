# Sơn lại mặt gá phôi để camera 2 nhận phôi tốt hơn

2026-12-27 · Nguồn: `PC_Code/robot/cam2/workpiece.py`, `plate.py`, `cam2_config.yaml`, `camera2.md`; trang bán hàng (link ở mục 3) · Độ tin cậy: cách code hoạt động **đã đọc code**; số tương phản **tính từ màu giả định, chưa đo ảnh thật**; cách sơn là hiểu biết chung; giá lấy từ kết quả tìm kiếm, chưa gọi cửa hàng. **Chưa mua, chưa sơn, chưa sửa code.**

## 1. Chốt

- Gá: gỗ, mặt đang sơn trắng (người dùng xác nhận), cỡ 400 × 200 mm.
- Màu: **xám đậm, mờ hoàn toàn, trung tính** (gần RAL 7043; RAL 7024 hơi ngả xanh).
- Sơn: **Samurai Y747, xám mờ nhám, 400 ml, 1 bình, không cần sơn lót** nếu lớp sơn trắng còn bám chắc.

## 2. Vì sao xám đậm

Gá trắng quá giống PVC trắng: đo thật ngày 23/12 chỉ lệch dE khoảng 7,7. Bảng dưới là số tính, dE càng lớn càng dễ phân biệt; riêng cột bóng đổ thì càng nhỏ càng tốt.

| Màu gá | Khác PVC trắng | Khác gỗ | Bóng đổ trên gá |
|---|---|---|---|
| Trắng (hiện tại) | 6 | 24 | 33 |
| **Xám đậm** | **64** | **48** | **10** |
| Xám vừa | 43 | 29 | 18 |
| Đen | 82 | 66 | 4 |
| Xanh dương | 77 | 71 | 20 |
| Xanh lá | 65 | 53 | 20 |

- **Không chọn màu xanh, đỏ:** code lấy mặt gá làm chuẩn xám trung tính để cân màu (`workpiece._gain`), gá có màu sẽ làm lệch màu PVC và gỗ. Xanh dương còn trùng dải màu kẹp tím (`purple_h` 105–140).
- **Không chọn đen:** ảnh gá quá tối, cân màu kém ổn định, dễ lộ vệt bóng và bụi khoan.
- **Không dùng sơn bóng:** đèn phản chiếu tạo đốm sáng giống phôi trắng.

## 3. Sản phẩm

| Dùng khi | Sản phẩm | Giá tham khảo 27/12 |
|---|---|---|
| **Chọn chính** | [Samurai Y747](https://ahamart.com.vn/chai-xit-son-samurai-xam-mo-nham-y747-400ml-p39099886.html) | 92.000 đ |
| Y747 quá nhạt | [ATM A220 xám đậm](https://chiaki.vn/son-phun-xit-atm-mau-xam-dam-a220) + keo phủ mờ Samurai 128A | chưa có |
| Muốn đúng mã RAL, bản mờ | Aerosolmart [RAL 7043](https://aerosolmart.com/products/ral-7043) / [RAL 7024](https://aerosolmart.com/products/ral-7024) | 145.000 / 159.500 đ, đang báo hết hàng |
| Sơn cũ bong, lộ gỗ nhiều | Thêm lót [Samurai UCH210](https://sonnamphat.com.vn/san-pham/son-xit-samurai-son-lot-mau-xam-uch210/) | 79.000 đ |

Trang bán Y747 không ghi mã RAL. Xem màu thật trước khi mua: đủ đậm, không ngả xanh, không có hạt lấp lánh.

## 4. Thử trước khi sơn

1. Xịt lên một tấm bìa, để khô, đặt lên gá. Giữ nguyên đèn, camera, phơi sáng.
2. Chụp bằng camera 2: bìa trống, PVC, gỗ, cả hai cùng lúc.
3. Dùng ảnh này đo tương phản thật và thử ngưỡng mới. Đạt rồi mới sơn gá.

## 5. Cách sơn

1. Tháo gá thì phải hiệu chuẩn lại camera sau đó. Không tháo thì che kín robot và camera.
2. Che 4 marker cố định, kẹp tím, lỗ và mặt định vị.
3. Chà nhám P400 cho lớp trắng hết bóng, không chà thủng tới gỗ. Lau bụi bằng khăn hơi ẩm, để khô.
4. Xịt thử một góc nhỏ, chờ khoảng 30 phút. Sơn trắng nhăn hoặc phồng thì dừng.
5. Xịt khoảng 3 lớp mỏng, chờ khô giữa các lớp theo nhãn bình, tới khi không còn lộ nền trắng.
6. Để khô ít nhất 24 giờ rồi mới kẹp phôi. Làm nơi thoáng, đeo khẩu trang, tránh lửa.

## 6. Sau khi sơn

**Chương trình sẽ chưa tìm được gá**, vì `plate.py` đang tìm mặt trắng.

1. Chỉnh cách tìm gá: `white_v_min` (160), `white_s_max` (75). Có thể phải sửa `plate.py`, không chỉ đổi số.
2. Chỉnh `diff_thr`: đang là 5, thấp hơn mức bóng đổ ước tính trên gá xám (10).
3. Chụp lại toàn bộ ảnh gá trống, lưu lại mẫu phôi.
4. Kiểm tra trôi camera, đo lại độ cao mặt gá.
5. Thử lại PVC, gỗ, nhiều phôi cùng lúc trước khi khoan.

Sau này sơn tróc lộ nền trắng thì camera có thể nhận nhầm: dặm lại sơn, rồi chụp lại ảnh gá trống.

## 7. Kết quả

| Việc | Kết quả |
|---|---|
| Sơn đã mua | |
| dE đo thật trên bìa: PVC / gỗ / bóng đổ | |
| Ngày sơn | |
| Ngưỡng mới (`white_v_min`, `white_s_max`, `diff_thr`) | |
