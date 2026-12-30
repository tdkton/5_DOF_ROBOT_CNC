# Huấn luyện và dùng YOLO26s-seg nhận diện phôi (camera 2)

2026-12-29 · Nguồn: code `PC_Code/yolo/`, `robot/cam2/yolo.py`; tài liệu Ultralytics (tra web) · Kết quả chạy thử ghi ở mục 8. **Chưa huấn luyện trên bộ ảnh thật, chưa biết độ chính xác.**

Model: `yolo26s-seg.pt` (bản small, phân vùng). Dùng bản `-seg` vì nhãn là đa giác. Máy: RTX 3050 4 GB.
Chụp ảnh và đánh nhãn: [chup_mau_phoi.md](chup_mau_phoi.md). Mọi lệnh chạy trong PowerShell tại `PC_Code`.

## 0. Các file
| File | Việc |
|---|---|
| `yolo/setup_yolo.bat` | cài môi trường train `.venv_yolo` |
| `yolo/prepare.py` | giải nén + kiểm dữ liệu Roboflow |
| `yolo/train.py` | huấn luyện |
| `yolo/evaluate.py` | đánh giá: nhầm gỗ/foam, sót, lệch viền (mm) |
| `yolo/predict.py` | thử trên ảnh hoặc camera 2 |
| `yolo/export.py` | xuất `yolo/models/phoi.onnx` cho chương trình điều khiển |
| `yolo/common.py` | đường dẫn chung |
| `robot/cam2/yolo.py` | chạy ONNX trong chương trình chính |

## 1. Cài đặt (một lần, cần mạng)
Nhấp đúp `yolo\setup_yolo.bat`. Tải khoảng 3 GB. Môi trường, cache và file tạm đều nằm trong `PC_Code` (ổ D); không đụng `.venv` của GUI. Dòng cuối phải in tên GPU; nếu in `KHONG THAY` thì cập nhật driver NVIDIA.
Python gốc đã cài sẵn vẫn nằm ở ổ C (dùng lại, không cài thêm).

## 2. Chuẩn bị dữ liệu
```powershell
.venv_yolo\Scripts\python.exe yolo\prepare.py D:\tai_ve\phoi.zip
```
Zip là file Export định dạng YOLO26 từ Roboflow. Script in số ảnh, số phôi mỗi lớp ở từng tập, và báo nhãn hỏng. Mỗi lần chạy thay toàn bộ `yolo/data/phoi/`.
- Hai lớp phải gần bằng nhau. Cảnh báo "không có tập valid / test": chuyển ảnh phiên 4 / 5 vào đúng tập trên Roboflow rồi export lại.
- Thử nhanh không qua Roboflow (chỉ ảnh đã bấm "viền sát"): `yolo\prepare.py --local`.

## 3. Huấn luyện
```powershell
.venv_yolo\Scripts\python.exe yolo\train.py
```
Lần đầu tự tải `yolo26s-seg.pt` vào `yolo/weights/` (đã học sẵn trên ảnh đời thường; ta học tiếp trên phôi). 150 epoch, dừng sớm nếu 40 epoch không tốt hơn. Tắt app nặng, cắm sạc.

| Gặp | Làm |
|---|---|
| `CUDA out of memory` (mặc định `--batch 2`) | `--batch 1`, đóng app đang dùng GPU |
| Bị ngắt giữa chừng | `--resume` |
| Train lại lần nữa | `--name lan2` |
| Viền đoán thô | thử `--imgsz 960` (rồi export cũng `--imgsz 960`) |

Kết quả: `yolo/runs/phoi/` (`results.png`, `confusion_matrix.png`), model tốt nhất chép vào `yolo/models/phoi.pt`.

## 4. Làm dày dữ liệu
**Quan trọng nhất là chụp thật đa dạng** (ánh sáng, miếng phôi, góc). Làm dày chỉ biến đổi ảnh đã có.
`train.py` tự làm dày **chỉ tập train**, mỗi epoch một khác, không tạo file mới:

| Tham số (`AUG`) | Giá trị | Ý nghĩa |
|---|---|---|
| `degrees` | 180 | xoay mọi góc |
| `fliplr`, `flipud` | 0,5 | lật ngang, dọc |
| `translate`, `scale` | 0,1 / 0,3 | dịch, phóng thu |
| `mosaic` (tắt 15 epoch cuối) | 1,0 | ghép 4 ảnh |
| `copy_paste` | 0,2 | dán thêm phôi sang ảnh khác |
| `hsv_v`, `hsv_s` | 0,3 / 0,25 | sáng tối, đậm nhạt |
| `hsv_h` | 0,005 | gần như không đổi màu |

Gỗ và foam phân biệt chủ yếu bằng màu, nên không đổi màu mạnh, không đổi sang xám.
**Chỉ làm dày ở một nơi.** Để trống Augmentation trên Roboflow. Làm ở cả hai nơi thì ảnh bị biến dạng chồng.
Không chép ảnh valid / test vào train, không tự nhân bản ảnh.

## 5. Đánh giá
```powershell
.venv_yolo\Scripts\python.exe yolo\evaluate.py
```
Chạy trên tập Test (phiên 5). Đọc theo thứ tự:
1. Bảng "thật \ đoán": số gỗ bị đoán thành foam và ngược lại. Sai ô này nghĩa là khoan sai tốc độ, lượng ăn dao.
2. Cột `SOT` và "Báo thừa".
3. Độ lệch viền (mm). Lệch hơn vài mm thì không dùng viền YOLO để kiểm mép.

Test chỉ 40 ảnh: đúng hết cũng chưa chứng minh được model không bao giờ sai.
Nếu chưa tốt: chụp thêm đúng trường hợp bị sai (đèn đó, miếng đó), gán nhãn, export, train lại. Không đưa ảnh Test vào train.

## 6. Thử trực tiếp
```powershell
.venv_yolo\Scripts\python.exe yolo\predict.py cam2
.venv_yolo\Scripts\python.exe yolo\predict.py duong_dan\anh_hoac_thu_muc
```
Đóng GUI khác đang giữ camera 2. Phím `s` lưu ảnh khó vào `yolo/runs/kho/` để tải lên Roboflow đánh nhãn thêm; `q` thoát. Kiểm chỉ số camera trước (`GUI_camera2` báo nếu nhầm camera).

## 7. Đưa vào chương trình khoan (mặc định TẮT)
Chỉ bật sau khi mục 5 và 6 đạt.
```powershell
.venv_yolo\Scripts\python.exe yolo\export.py
$env:PIP_CACHE_DIR="$PWD\yolo\cache\pip"
.venv\Scripts\python.exe -m pip install onnxruntime
.venv_yolo\Scripts\python.exe yolo\evaluate.py --model yolo\models\phoi.onnx
```
Dòng cuối chấm đúng file ONNX và bộ đọc mà chương trình khoan dùng, trên tập Test. Đạt mới làm tiếp.
Rồi thêm vào `cam2_config.yaml`, khối `workpiece:`
```yaml
  yolo_model: yolo/models/phoi.onnx
  yolo_conf: 0.5
```
Khi bật:
- **Viền và kiểm mép vẫn do cách đo cũ** (cần ảnh gá trống). YOLO chỉ quyết định **vật liệu** của từng viền (khớp chồng ≥ 50 %).
- Viền nào YOLO không xác nhận thì thành "không rõ": chế độ tự nhận diện sẽ chặn chạy thật, bạn chọn vật liệu bằng tay.
- Phôi YOLO thấy mà cách đo cũ không thấy: **không** được thêm, chỉ ghi chú.
- Không có file model hoặc thiếu onnxruntime: mọi phôi "không rõ" kèm thông báo lỗi, không tự quay về cách cũ.
- Nút "Kiểm độ chính xác" (CALIBRATION › Camera 2) khi đó chạy cả YOLO, nhưng trên mọi mẫu trong máy, **gồm cả ảnh phiên 1–3 mà model đã học**. Không dùng số đó để đánh giá YOLO hay quyết định bật; chỉ tin `evaluate.py` trên tập Test.

Tắt: xóa dòng `yolo_model`. Khởi động lại GUI sau khi đổi.
Trước lần khoan thật đầu tiên: đặt phôi thật, xem tên vật liệu trên tab Khoan đúng, chạy mô phỏng.

Giấy phép: Ultralytics là AGPL-3.0; dùng cho đồ án / nghiên cứu công khai mã thì được, thương mại đóng mã cần giấy phép riêng.

## 8. Đã kiểm
2026-12-29, trên máy này (torch 2.14.1+cu126, ultralytics 8.4.264, GPU RTX 3050), bằng **1 ảnh thật chép thành 6**, chỉ để kiểm code chạy:

| Đã chạy | Kết quả |
|---|---|
| `setup_yolo.bat` (thiếu `pyyaml`, đã thêm vào file) | torch nhận GPU |
| `prepare.py --local` và với zip tự đóng gói | chạy |
| `train.py` 2 epoch, `--batch 2` | chạy, không hết bộ nhớ (batch 4 chưa thử) |
| `evaluate.py`, `export.py`, `predict.py <ảnh>` | chạy |
| Bộ đọc `robot/cam2/yolo.py` so với ultralytics (model gốc COCO, 2 ảnh mẫu) | cùng lớp, cùng độ tin; mask trùng 95–99 % |
| Chỗ nối trong `workpiece.py` | tắt: kết quả như cũ; bật: đổi vật liệu; thiếu file: "không rõ" |

Chưa thử: zip thật từ Roboflow, `predict.py cam2`, tab Khoan khi bật YOLO, độ chính xác.
