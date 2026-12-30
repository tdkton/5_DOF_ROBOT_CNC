# Hướng dẫn chạy lệnh `calib` (nạp / nhả / test mũi khoan)
Cập nhật 2026-12-20. Đã chạy mô phỏng và preview; **chưa chạy máy thật** (ALIGN, TURNS, JOG, chiều thuận = siết ren, tier D tại G2, `chuck_len_mm = 30` đều chưa kiểm).

## 1. Mở cửa sổ lệnh
Mở PowerShell hoặc Terminal của VS Code, vào thư mục code:
```
cd D:\2_Work\1.project\02.5DOF_RobotCNC\PC_Code
```
Cú pháp chung (hai cách giống hệt nhau):
```
.\calib.bat <quy_dao> <che_do> [tùy chọn]
.\.venv\Scripts\python.exe calibration\calib.py <quy_dao> <che_do> [tùy chọn]
```
Không có `--real` thì **chỉ mô phỏng**, không nối PLC.

## 2. Hai tham số bắt buộc
**quy_dao**
| giá trị | làm gì |
|---|---|
| `nap` | chỉ nạp: ALIGN, xoay thuận số vòng của lỗ đó (G1 6,8; G2–G4 6,5) |
| `nha` | chỉ nhả: ALIGN về góc lúc nạp, xoay nghịch siết + 0,5 làm tròn lên (G1 8; G2–G4 7) |
| `nap_nha` | nạp rồi nhả, không quay thử |
| `nap_test_nha` | nạp → quay thử ở home (JOG thuận 100 rpm, 50 vòng, dừng ở góc bất kỳ) → nhả. Kiểm ALIGN lúc nhả có về đúng góc lúc nạp |
| `diem` | **chỉnh điểm**: đi tự do tới W1..W4, nhích X/Y/Z, lưu; không xoay ren. Dùng ở GUI: CALIBRATION > Chỉnh điểm W1–W4. Thêm `--mounted` nếu mũi đang gắn |

**che_do**
| giá trị | làm gì |
|---|---|
| `confirm` (mặc định) | dừng ở từng điểm W1..W4, chờ lệnh; được nhích x/y/z, đọc vị trí, lưu điểm |
| `no_confirm` | chạy liền một mạch, không dừng ở điểm, không nhích được |

Số vòng, tốc độ lấy từ `config.yaml` mục `tool_change` (`load_turns` riêng từng lỗ, `rpm`).

## 3. Tùy chọn
| tùy chọn | ý nghĩa | mặc định |
|---|---|---|
| `--slot N` | lỗ gá 1..4 | 2 (G2) |
| `--override X` | tốc độ robot (không quá `override_max` trong config.ini) | 0.25 |
| `--mouth-z MM` | độ cao miệng lỗ thật | `config.yaml` (130) |
| `--preview` | chỉ lập quỹ đạo, ghi cho tab XEM TRƯỚC của GUI rồi thoát; không nối PLC, không chạy. Bỏ cờ này là chạy bình thường | tắt |
| `--real` | nối PLC thật (192.168.250.52), robot và spindle chạy thật | mô phỏng |
| `--confirm-home` | **bắt buộc đi cùng `--real`**: bạn xác nhận robot đang ở góc home (các khớp về 0) | |
| `--yes` | bỏ câu hỏi `XAC NHAN` **một lần lúc bắt đầu** (chỉ có tác dụng với `--real`). Không liên quan việc dừng ở từng điểm | hỏi 1 lần |
| `--spin-rpm N` / `--spin-revs N` | chỉ `nap_test_nha`: tốc độ / số vòng quay thử | 100 / 50 |

### `--yes` khác `no_confirm` thế nào
| lệnh (thêm `--real --confirm-home`) | kết quả |
|---|---|
| `confirm` | hỏi `XAC NHAN` lúc đầu, dừng ở từng điểm |
| `confirm --yes` | không hỏi lúc đầu, vẫn dừng ở từng điểm |
| `no_confirm` | hỏi `XAC NHAN` lúc đầu, rồi chạy liền |
| `no_confirm --yes` | **không hỏi gì, chạy liền (tự động hoàn toàn)** |

## 4. Ví dụ
Xem trước (không nối PLC):
```
.\calib.bat nap_test_nha confirm --preview
```
Mô phỏng:
```
.\calib.bat nap confirm
.\calib.bat nap_nha no_confirm
```
**Thật**, từng đoạn có nhích (lỗ G2 đang giữ mũi cần nạp, đầu kẹp trống):
```
.\calib.bat nap confirm --real --confirm-home --override 0.35
```
**Thật**, nhả từng đoạn:
```
.\calib.bat nha confirm --real --confirm-home --override 0.35
```
**Thật**, nạp liên tục, tự động hoàn toàn:
```
.\calib.bat nap no_confirm --real --confirm-home --override 0.35 --yes
```
**Thật**, nhả liên tục, tự động hoàn toàn:
```
.\calib.bat nha no_confirm --real --confirm-home --override 0.35 --yes
```
**Thật**, nạp → test → nhả liên tục:
```
.\calib.bat nap_test_nha no_confirm --real --confirm-home --override 0.35 --yes
```
Bốn file ngắn cùng thư mục làm cùng việc (chỉ cần thêm tùy chọn): `nap_tung_doan.py`, `nha_tung_doan.py`, `nap_lien_tuc.py`, `nha_lien_tuc.py`. Ví dụ:
```
.\.venv\Scripts\python.exe calibration\nap_lien_tuc.py --real --confirm-home --override 0.35 --yes
```

## 5. Lệnh gõ khi đang chạy
Chế độ `confirm`, tại mỗi điểm (gõ rồi Enter, hoa thường đều được):
| lệnh | tác dụng |
|---|---|
| `x+2`, `y-0.5`, `z-1` | nhích theo đường thẳng, đơn vị mm, mỗi lệnh 0,2..50 mm. Tổng lệch so với điểm kế hoạch tối đa 200 mm. Gõ được nhiều lần |
| `read` | in vị trí thật của mũi dao và độ lệch so với kế hoạch |
| `TIEP TUC` hoặc `TT` | **lưu** vị trí hiện tại cho điểm này, rồi đi điểm kế (giữ X/Y vừa căn, chỉ đổi z) |
| `XUONG` | bắt buộc để vào lỗ (từ W2 xuống W3); `TT` bị từ chối ở bước này. Tại W3 không cho nhích -Z |
| `VE HOME` | lên thẳng ra khỏi gá rồi về home |

Các điểm: W1 điểm chờ (z 209,5; riêng G4 z 220 vì mũi dài) → W2 vị trí chờ (z 147, căn tâm lỗ X/Y ở đây) → W3 ép (z 107) → W4 nâng (z 157) → về home.

Giữa nạp và nhả (`nap_nha`, `nap_test_nha`) gõ `TT` để sang bước kế. Ở bước test: `TT` quay thử, `QUAY <số vòng>` đổi số vòng, `BO QUA` bỏ qua.

## 6. Thoát ngay (cả hai chế độ, kể cả khi đang chạy)
Gõ `THOAT` rồi Enter (cũng được: `EXIT`, `Q`, `STOP`, `S`, `HUY`), hoặc bấm `Esc`.
- Gửi STOP cho spindle và 4 trục, không di chuyển thêm.
- **Không** gửi RESET, **không** về home, **không** nhả khóa D520 (D520 = 1 nếu đang trong lỗ).
- Sau đó có cần RESET (`tools\plc_reset.py`) trước lần chạy kế hay không: chưa kiểm trên máy thật.
- E-stop thật vẫn là cách dừng chính.

## 7. Kết quả
- Chế độ `confirm`: mỗi bước nạp / nhả ghi `calibration\results\calib_G<k>_<load|unload>_<giờ>.json` (điểm kế hoạch, điểm đo, `hole_offset_mm` đề xuất). Script **không tự sửa `config.yaml`**: file chạy THẬT áp dụng bằng nút "Áp dụng vào config.yaml…" trong tab CALIBRATION (hỏi số cũ → mới).
- `no_confirm` với `nap_nha` / `nap_test_nha`: cuối in bảng góc spindle và `DAT` / `KHONG DAT` (ALIGN lúc nhả phải về đúng góc lúc nạp, dung sai 1°).
- Sau mỗi bước spindle script in góc `D507` (0..9999 = 1 vòng) và sai số `D506`.

## 8. Trước khi chạy THẬT
1. CPU đang RUN; `M100 = 1` (M110, M111, M116 đã ép 1 tay vì `IO_MAP` rỗng). Nếu không script báo `KHONG chay: M100 = 0`.
2. Đóng GX monitor và mọi chương trình khác đang nối PLC (PLC chỉ cho 1 kết nối MC).
3. Robot đang ở HOME. Khi nạp: đầu kẹp trống, lỗ gá giữ mũi cần nạp. Khi nhả: mũi đang gắn trên spindle, lỗ gá trống.
4. Tay đặt sẵn trên E-stop, có che chắn, không ai ở gần gá.
5. Override 0.35 nhỏ hơn `override_max` (0.45) nhưng mọi lần chạy thật trước đó đều 0.25.
