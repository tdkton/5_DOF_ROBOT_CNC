# Quy trình vận hành robot khoan – đề xuất sau khi sửa

Tài liệu này là bản sửa của sơ đồ [Planning_Diagram.png](Planning_Diagram.png).

## Sơ đồ quy trình

```
[Khởi động: an toàn → homing → kiểm tra mũi trên spindle]
        ↓
[Đặt phôi + kẹp + tấm lót]  →  [Camera 1: X,Y,θ + YOLO dấu (Ø) + YOLO vật liệu]
        ↓
<Phôi/dấu trong vùng với tới?> ─Không→ HMI: đặt lại phôi ─┐ (quay lại)
        ↓ Có
[HMI: danh sách lỗ (x,y,Ø) + vật liệu đề xuất; VH nhập chiều sâu, độ dày phôi; xác nhận] ─Sửa→ (quay lại)
        ↓
[Nhóm lỗ theo Ø, sắp thứ tự]
        ↓
╔═ VỚI MỖI NHÓM Ø ═══════════════════════════════════════════╗
║ [Spindle OFF] → [Trả mũi cũ về đúng ô (nếu có)]              ║
║ → [Lấy mũi Ø cần: hạ quay chậm, khớp lục giác, vặn thuận]    ║
║ → [Check tool: YOLO nguyên/gãy + đo Ø, chiều dài, độ đảo]     ║
║        <Đạt?> ─Không→ thử vặn lại / dùng mũi dự phòng / dừng  ║
║        ↓ Có: lưu chiều dài → bù z                             ║
║ ╔═ VỚI MỖI LỖ ════════════════════════════════════════════╗ ║
║ ║ Spindle ON (tốc độ theo vật liệu) → PTP → hạ → chờ        ║ ║
║ ║ → khoan mổ → rút → (mỗi N lỗ: check gãy mũi)              ║ ║
║ ╚═════════════════════════════════════════════════════════╝ ║
╚════════════════════════════════════════════════════════════╝
        ↓
[Spindle OFF → trả mũi về giá → thổi phoi → chụp kiểm tra (vị trí, đủ lỗ) → báo cáo]
```

Ký hiệu: `[ ]` là bước thực hiện, `< >` là điểm rẽ nhánh (điều kiện), khung `╔ ╗` là vòng lặp. VH là người vận hành.

## Những gì đã sửa so với sơ đồ cũ

| # | Sơ đồ cũ | Đề xuất sau khi sửa |
|---|---|---|
| 1 | Đường kính lấy từ nhánh vật liệu (Gỗ/Nhựa/Mica) | Đường kính lấy từ **lớp của dấu khoan (YOLO)** hoặc do **VH nhập**. Vật liệu chỉ quyết định tốc độ spindle, tốc độ ăn dao và khoảng mổ |
| 2 | Chỉ chạy cho 1 lỗ, 1 mũi khoan | Thêm **2 vòng lặp**: mỗi nhóm Ø (thay tool 1 lần), và mỗi lỗ trong nhóm |
| 3 | Nhánh "Không" bị cụt (vị trí không hợp lệ, VH không xác nhận, tool lỗi) | Mỗi nhánh có hướng xử lý: đặt lại phôi / sửa danh sách / vặn lại, dùng mũi dự phòng, hoặc dừng |
| 4 | Không có độ cao mặt phôi z | VH nhập **độ dày phôi** (hoặc đo bằng cảm biến). **Chiều dài mũi** đo ở bước check tool được dùng để bù z |
| 5 | Đổi chiều spindle bằng nút nhấn | **PLC điều khiển relay**, có khoá liên động: dừng → chờ dừng hẳn → đổi chiều → chạy |
| 6 | Không có bước khởi động | Thêm kiểm tra an toàn, **homing**, kiểm tra spindle đang có mũi hay không |
| 7 | Không kiểm tra gãy mũi khi đang khoan | Mỗi N lỗ quay về khu check tool để kiểm tra nhanh |
| 8 | Chụp kiểm tra cuối khi còn phoi | **Thổi phoi** trước khi chụp kiểm tra |

## Ghi chú cho từng khối

### Khởi động
- Kiểm tra E-stop, cửa an toàn, driver không báo lỗi.
- Homing 4 trục (QD75 OPR + cảm biến PM-L25).
- Phần mềm đọc trạng thái đã lưu: spindle đang lắp mũi nào, thuộc ô nào. Kiểm tra lại bằng camera ở khu check tool.

### Camera 1 và kiểm tra hợp lệ
- **X, Y, θ của phôi:** dùng để kiểm tra phôi nằm trong vùng với tới và để tránh đồ kẹp.
- **YOLO dấu:** tìm vùng có dấu và lớp dấu (lớp dấu quy ra Ø). Sau đó xử lý ảnh tìm **tâm dấu** chính xác (fit đường tròn, giao điểm dấu chéo).
- **YOLO vật liệu:** chỉ là đề xuất, VH xác nhận. Vật liệu không hỗ trợ (thép, inox) thì từ chối job.
- **Vùng với tới:** khi dao chĩa xuống, robot chỉ khoan được trong vành bán kính khoảng **350–505 mm** quanh trục đế. Mọi dấu phải nằm trong vành này.

### HMI xác nhận
- Hiển thị ảnh phôi, chồng lên đó các dấu đã nhận, Ø dự đoán và thứ tự khoan.
- VH nhập chiều sâu (lỗ tịt) hoặc chọn lỗ thông, nhập độ dày phôi, xác nhận vật liệu.
- Lỗ thông: chiều sâu = độ dày phôi + phần vượt của mũi (khoảng 0.3·Ø), và **bắt buộc có tấm lót**.

### Thay tool
- Spindle **tắt** khi robot di chuyển tới giá.
- **Trả mũi cũ về đúng ô của nó:** cắm vào ô, quay **ngược** để tháo ren. Cảm biến ô (hoặc camera) xác nhận mũi đã nằm lại trên giá.
- **Lấy mũi mới:** hạ xuống trong lúc spindle **quay thuận rất chậm** để khớp lục giác tự vào đúng góc, rồi vặn ren. Giá đỡ có lò xo dọc trục để hấp thụ sai lệch giữa tốc độ quay và tốc độ hạ.
- **Biết lúc vặn xong:** theo thời gian cố định, hoặc theo dòng điện spindle tăng (nếu driver có tín hiệu này).
- Lần đầu, khi spindle chưa có mũi: bỏ qua bước trả mũi cũ.

### Check tool
- **YOLO:** nguyên / gãy / mẻ / không có mũi.
- **Xử lý ảnh trên nền đèn (backlight)**, robot đứng ở một tư thế cố định:
  - đường kính: lấy bề rộng bóng **lớn nhất** khi quay spindle chậm;
  - chiều dài nhô: dùng để **bù z**;
  - độ đảo đỉnh mũi: lớn nghĩa là ren chưa chặt hoặc mũi cong.
- Không đạt → vặn lại 1 lần. Vẫn không đạt → trả mũi về, đánh dấu ô hỏng, dùng mũi dự phòng nếu có. Không có dự phòng → dừng, báo VH.

### Khoan
1. Spindle ON, chiều thuận, tốc độ theo vật liệu. Chờ đủ tốc.
2. PTP tới điểm an toàn phía trên dấu.
3. Hạ thẳng xuống điểm tiếp cận (cách mặt phôi khoảng 2 mm), **chờ 0.3–0.5 s** cho hết rung.
4. Ăn dao theo đường thẳng, khoan mổ: mỗi lần sâu một khoảng, rút lên thoát phoi, rồi khoan tiếp đến đủ chiều sâu.
5. Rút lên điểm an toàn.
6. Mỗi N lỗ: về khu check tool kiểm tra nhanh xem mũi có gãy không.

Cách lập quỹ đạo cho từng đoạn và nạp xuống PLC: xem
[QUY_HOACH_QUY_DAO_PC_PLC.md](../PC_Code/docs/QUY_HOACH_QUY_DAO_PC_PLC.md).

### Kết thúc
- Spindle OFF, trả mũi về giá.
- Thổi phoi, chụp kiểm tra: đủ số lỗ, vị trí lỗ so với dấu.
- Lưu báo cáo: danh sách lỗ, sai số, ảnh trước/sau, cảnh báo.

## Còn cần chốt
1. Đường kính lỗ lấy từ **dấu (YOLO)** hay **VH nhập**?
2. Độ cao mặt phôi: **nhập tay** hay đo bằng **cảm biến**?
3. Driver spindle BS52 có **đảo chiều** và có **tín hiệu dòng điện** không?
4. N (số lỗ giữa hai lần kiểm tra gãy mũi): chọn theo vật liệu và đường kính.
