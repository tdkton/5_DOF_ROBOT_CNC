# Chụp mẫu phôi bằng camera 2 và đánh nhãn trên Roboflow

2026-12-29 · Nguồn: code `PC_Code/GUI_camera2.py`, `robot/cam2/workpiece.py`, `tools/cam2_roboflow.py`; tài liệu Roboflow (tra web, tên nút trên trang có thể khác) · GUI đã thử bằng camera giả (ảnh mẫu thật), **chưa thử với camera thật**; chưa tải thử lên Roboflow.

Mục tiêu: YOLO phân vùng (segmentation), 2 lớp `plywood` (gỗ ép, trên GUI ghi "Ván ép") và `pvc_foam`. Hình dạng phôi không phải là lớp.
Huấn luyện và dùng model: [huan_luyen_yolo.md](huan_luyen_yolo.md).

**Chụp thử 5–10 ảnh trước:** xuất, tải lên Roboflow, thấy viền hiện đúng rồi mới chụp cả bộ.

## 1. Chuẩn bị
- Cắm camera 2 (USB). Robot ở HOME, camera và đèn như lúc làm việc.
- Tắt xem trực tiếp ở GUI chính và app Camera của Windows (một camera chỉ một chương trình mở được).
- Gom phôi: mỗi vật liệu ít nhất 5–6 miếng, **cùng các hình dạng** (chữ nhật, vuông, tam giác, chữ L, tròn, hình bất kỳ). Nếu hai loại khác hình, máy học hình thay vì vật liệu.
- Để riêng 2–3 miếng mỗi loại, chỉ dùng cho phiên 5.

## 2. Chụp bằng GUI_camera2
Nhấp đúp `PC_Code\GUI_camera2.bat`. Chương trình không nối PLC, không điều khiển robot.

1. Kiểm dòng dưới hình: chấm xanh "Camera 2" và hình đúng vùng khoan.
2. Lần đầu: để gá **trống**, bấm **Chụp ảnh nền (gá trống)** dưới đúng ánh sáng của phiên (giúp viền sát hơn).
3. Chọn **Phiên** ở góc trên phải. Khung vàng ghi mục cần đặt.
4. Đặt phôi theo mục, các miếng cách nhau **ít nhất 2 cm**, rút tay, bấm **phím cách**.
5. Xem viền đánh số, chọn vật liệu từng phôi, rồi **Enter** (viền sát) hoặc **X** (chưa sát). **Esc** = chụp lại.
6. Chương trình tự sang mục chưa chụp. Danh sách bên phải đánh ✔ mục đã xong; bấm vào mục bất kỳ để chụp mục đó.

Trong mỗi mục, tự đổi vị trí và góc so với lời dẫn nếu muốn; không cần đúng từng độ.

| Phiên | Ánh sáng | Dùng để |
|---|---|---|
| 1 | bình thường | học |
| 2 | tối hơn | học |
| 3 | sáng hơn / có nắng | học |
| 4 | đèn lệch một bên | chọn model tốt nhất (Valid) |
| 5 | ngày khác, miếng chưa từng chụp | kiểm tra thật (Test) |

Mỗi phiên 40 mục: 1 gá trống, 13 chỉ gỗ ép, 13 chỉ PVC foam, 8 cả hai loại, 4 gá có vật lạ, 1 vật liệu khác. Cả bộ 200 ảnh (số lượng là ước lượng). **Chụp phiên 1 và 4 trước (80 ảnh: 1 để học, 4 để kiểm), huấn luyện thử, rồi quyết định chụp tiếp.** (Phiên 1 và 2 đều là ảnh học, không có gì để kiểm.) Mục nào không có đồ (vd. mica) thì bấm "Bỏ qua mục này".

## 3. Lúc lưu: viền sát hay chưa sát
| Viền | Làm | Sau đó |
|---|---|---|
| **Sát** mép phôi | **Enter** | Không phải sửa |
| **Không sát** (lệch, thiếu góc, sót phôi, không thấy phôi, hai phôi dính một viền) | **X** | Chỉnh trên Roboflow |

**X áp dụng cho cả ảnh**: một phôi không sát là bấm X. Lệch khoảng 1–2 mm (góc mẻ, bavia) thì coi là sát.
Mục "thò ra ngoài mép gá": chương trình cắt viền ở mép gá, nên thường phải bấm **X** rồi vẽ đủ cả miếng trên Roboflow.

Trước khi bấm, xem thêm hai việc (ảnh "sát" sẽ không được mở lại để sửa):
1. **Tên vật liệu** từng phôi. Hiện "– chọn –" thì chọn, nếu không nút lưu bị mờ. Đoán sai thì đổi.
2. **Viền ở chỗ không phải phôi** (bóng, băng dính, marker): chọn "Không phải phôi (bỏ)".

Miếng không phải gỗ ép / PVC foam chọn "Vật liệu khác" (tính là nền). Tay che, ảnh mờ thì **Esc** và chụp lại.

![Các trường hợp nhãn đúng và sai](img/nhan_phoi_dung_sai.jpg)

Hình trên: khung xanh lá là đúng; khung đỏ là các kiểu sai (viền sai trong hình là vẽ giả để minh họa). "Khoanh nhầm vật khác" và "Sai tên vật liệu" sửa ngay trong hộp lưu; các kiểu còn lại tích ô.

**Đừng chỉ giữ ảnh đẹp.** Ảnh mà chương trình vẽ sai là ảnh có ích nhất, cứ tích ô rồi lưu.

**Lỡ lưu sai** (ví dụ quên tích ô): xóa cả hai file `.png` và `.json` cùng tên trong `PC_Code\calibration\cam2\material_samples\`, rồi chụp lại. Làm trước khi xuất.

**Lỡ lưu sai:** bấm "Xóa ảnh vừa lưu" (chỉ xóa ảnh lưu trong lần mở này). Ảnh cũ hơn: xóa cả `.png` và `.json` cùng tên trong `PC_Code\calibration\cam2\material_samples\`.

## 4. Xuất ra để tải lên Roboflow
Nhấp đúp `PC_Code\xuat_roboflow.bat`. Thư mục `PC_Code\dataset\cam2_roboflow\dot_<ngày giờ>\` tự mở. Công cụ không tự gửi gì lên mạng; lần sau chỉ xuất ảnh mới.

| Thư mục | Gồm | Tải lên vào tập | Phải sửa viền? |
|---|---|---|---|
| `da_du` | phiên 1–3, bấm Enter | Train | Không |
| `can_sua` | phiên 1–3, bấm X | Train | **Có** |
| `valid_da_du`, `valid_can_sua` | phiên 4 | Valid | chỉ `_can_sua` |
| `test_da_du`, `test_can_sua` | phiên 5 | Test | chỉ `_can_sua` |

Mỗi thư mục có ảnh `.jpg` và một `_annotations.coco.json` chứa toàn bộ viền.

## 5. Roboflow: từng bước
### 5.1 Tạo project (một lần)
1. Đăng nhập roboflow.com, **Create New Project**.
2. Project Type: **Instance Segmentation** (không phải Object Detection, chọn sai thì không có viền đa giác).
3. Chọn **Private** nếu được (theo tài liệu, project mới có thể mặc định công khai; ảnh chụp cả bàn làm việc).
4. Lớp: `plywood` và `pvc_foam`, đúng từng ký tự. Không tạo thêm "go", "foam".

### 5.2 Tải lên
1. **Upload Data**, kéo **cả một thư mục** (ảnh kèm `_annotations.coco.json`) vào.
2. Xem trước vài ảnh: phải thấy viền. **Không thấy viền thì dừng**, đừng vẽ tay; kiểm đã kéo cả file `.json`.
3. Ở bước lưu, chọn tập (split) theo bảng mục 4. Làm lần lượt từng thư mục, **không để Roboflow chia ngẫu nhiên**: ảnh cùng phiên gần giống nhau, chia lẫn thì điểm cao giả. Sau này đừng bấm "Rebalance" / chia lại tập.

**Sau mỗi lần tải lên, xử lý ảnh không có phôi.** Mỗi phiên có khoảng 6 ảnh như vậy (gá trống, vật lạ, vật liệu khác), phần lớn nằm trong `da_du`. Ảnh không có viền có thể bị Roboflow coi là "chưa đánh nhãn" và bỏ khỏi version (chưa kiểm). Mở từng ảnh đó, chắc chắn không có gỗ ép / PVC foam, rồi bấm **N**.

### 5.3 Sửa / khoanh từng phôi (nhóm `can_sua`)
Mở ảnh trong trang Annotate. Phóng to bằng con lăn chuột.

| Cần làm | Cách làm |
|---|---|
| Kéo đỉnh cho khớp mép | công cụ kéo (phím **D**), bấm vào viền rồi kéo đỉnh |
| Thêm đỉnh | bấm vào cạnh |
| Xóa đỉnh thừa | bấm vào đỉnh (giữ tối thiểu 3 đỉnh) |
| Vẽ phôi bị sót | phím **P**, bấm lần lượt các góc, bấm lại điểm đầu để đóng, chọn lớp |
| Viền tự động | phím **S** (Smart Polygon), bấm vào giữa phôi, kiểm và chỉnh lại |
| Hai phôi dính một viền | xóa viền đó, vẽ lại hai viền riêng |
| Viền ở chỗ không phải phôi | chọn viền rồi xóa |
| Ảnh không có phôi | phím **N** (Mark Null). Lệnh này xóa mọi nhãn của ảnh, chỉ dùng khi ảnh thật sự không có phôi |

**Quy tắc khoanh, giữ giống nhau cho mọi ảnh:**
- Khoanh đúng **mép ngoài mặt trên** của phôi, không lấy bóng đổ, không lấy mặt bên nhiều.
- Khoanh **cả miếng nhìn thấy**, kể cả phần thò ra ngoài gá.
- Mỗi miếng một đa giác. Cạnh thẳng chỉ cần đỉnh ở góc; cạnh cong đặt đỉnh dày hơn.
- Lỗ đã khoan không khoét ra, cứ khoanh đè lên.
- Phôi bị che một phần: chỉ khoanh phần nhìn thấy.
- Mica, nhôm, giấy, dụng cụ: **không khoanh**.

Soát lần cuối: trong Dataset, lọc lướt toàn bộ ảnh (cả ảnh `da_du`) tìm viền sai lớp (màu viền khác) hoặc sót.

### 5.4 Tạo version và tải về
1. **Versions / Generate**. Preprocessing: chỉ giữ Auto-Orient. Resize: bỏ, hoặc chọn kiểu giữ tỉ lệ (Fit), **không Stretch**.
2. Augmentation: **để trống** (làm dày dữ liệu đã nằm trong `train.py`, xem [huan_luyen_yolo.md](huan_luyen_yolo.md)).
3. **Export Dataset** › định dạng **YOLO26** (instance segmentation) › **download zip**. Để file zip trên ổ D.

Sửa trên Roboflow không cập nhật file trên máy. Nút "Kiểm độ chính xác" trong GUI vẫn dùng nhãn trên máy và bỏ qua ảnh đã đánh dấu chưa sát.

## 6. Kiểm trước khi huấn luyện
- [ ] Hai lớp có số phôi gần bằng nhau, và có cùng các hình dạng.
- [ ] Không còn ảnh `can_sua` chưa sửa.
- [ ] `prepare.py` báo "ảnh không có phôi" khoảng 6 cho mỗi phiên. Bằng 0 là các ảnh đó đã bị bỏ mất.
- [ ] Phiên 4 nằm trong Valid, phiên 5 nằm trọn trong Test.
