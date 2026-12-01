# Lệnh chạy thật (bậc B)

Chạy ở `PC_Code\plc_link`. Mọi lệnh `--real` đều mô phỏng trước, rồi mới gửi xuống PLC. Gõ `XAC NHAN` khi robot đang ở gốc, tay giữ E-stop.
Bậc hiện hành và override tối đa đọc từ `[safety_tier]` trong [config.ini](../config.ini) (bậc B: 0.25).

## Trái tim (z = 340 mm = 34 cm, rộng 140 mm, tâm (180, 180) mm)

```powershell
cd D:\Desktop\ThuanMan_RobotCNC\PC_Code\plc_link
..\.venv\Scripts\python.exe ptp_list.py --seq "H 180,180,140,340" --override 0.25 --real --confirm-home
```

Cú pháp `H cx,cy,rộng[,z_vẽ[,nâng]]` (mm). Mặc định z_vẽ = z hiện tại − 25, nâng = 25.

Trình tự robot đi (mô phỏng, khoảng 60 s):
1. PTP lên trên đỉnh dưới của tim ở độ cao di chuyển z = 365 mm (3,9 s)
2. Hạ thẳng xuống mặt vẽ z = 340 mm (6,1 s)
3. Cung phải: đỉnh dưới → mũi lõm trên, dừng ngắn (24,9 s)
4. Cung trái: mũi lõm → đỉnh dưới, khép kín (19,6 s)
5. Nâng thẳng lên z = 365 mm (6,1 s)
6. PTP về gốc (3,9 s)

Hình chiếm x 110–250 mm, y 117–243 mm. Góc khớp dùng nhiều nhất: J1 −9…25°, J2 −26…0°, J3 −11…30°, J4 −4…12° (giới hạn mềm bậc B ±44°). Quỹ đạo này nằm ở z = 340–365 mm nên vẫn hợp lệ với `z_min_mm = 50` mới (đã chạy giả lập 2026-11-27, đạt).
Độ cao đã dùng trước đó: z = 280 mm với tâm (100, 300) (J2 xuống −38°, tay với xa hơn); z = 338,8 mm với tâm (142, 240).

Chạy thử không nối robot (bỏ `--real --confirm-home`):

```powershell
..\.venv\Scripts\python.exe ptp_list.py --seq "H 180,180,140,340" --override 0.25
```

Xem trước quỹ đạo trong GUI (tab **XEM TRƯỚC**) rồi mới xác nhận (thêm 2026-11-27): mở `main.py` trước, rồi chạy lệnh `--real --confirm-home` ở trên. CLI ghi quỹ đạo kế hoạch và in `XEM TRUOC: id ...` **trước** câu hỏi `XAC NHAN`; GUI vẽ đường đi, cho phát / kéo xem. Đối chiếu id rồi mới gõ `XAC NHAN`. Thử không nối robot: `ptp_list.py --seq "H 180,180,140,340" --override 0.25 --preview`. Không có `--confirm-home` thì không có bước xác nhận (chạy ngay). Thời gian trong tab là của PLC giả lập (xấp xỉ). Chi tiết: [docs/05](../../docs/05_CACH_CHAY.md) mục C4.

Xem trong GUI mô phỏng (tự chạy rồi phát):

```powershell
cd D:\Desktop\ThuanMan_RobotCNC\PC_Code
.\.venv\Scripts\python.exe main.py --auto-seq "H 180,180,140,340" --ovr 25
```

## Trước khi chạy thật
- Đã đặt tham số bậc B ở QD75 (Pr.8, Pr.12/13, Pr.31, Pr.20 = 1) và driver (PA11/PA12, PC01). Xem Safety.md mục 8.
- PLC đang RUN, M110/M111/M116 ép ON, `M100 = 1`, robot ở gốc (xung 4 trục = 0).
- Đóng GX Works2 monitor và `plc_cli`: PLC chỉ cho 1 kết nối MC protocol. Muốn xem GUI chạy theo robot, bấm **Nhận từ ptp_list** trong GUI trước khi chạy.
- Vùng x 105–255 mm, y 110–250 mm, z dưới 370 mm trống, spindle tắt, mũi khoan tháo.

## Quan sát khi chạy
- Driver không báo AL.50 / AL.51 (quá tải) hoặc AL.52 (lệch vị trí).
- Hai cung êm, dừng ngắn ở hai mũi nhọn, hình khép kín; GUI khớp robot thật; xung cuối về 0.
- PLC báo lỗi trục hoặc nạp bảng (D205 ≠ 0): dừng, không chạy lại, ghi mã lỗi.

## Các lệnh bậc B đã chạy đạt (override 0.25)

| Bài | Lệnh `--joints` / `--seq` / `--random` |
|---|---|
| B1 | `--joints="20,0,0,0"`, `"0,-20,0,0"`, `"0,0,20,0"`, `"0,0,0,20"` |
| B2 | `--joints="30,-30,30,20"` |
| B3 | `--joints="40,-40,40,40"` |
| B4 | `--seq "P 142,160,364; L 202,160,364; L 202,230,364; L 142,230,364; L 142,160,364"` |
| B5 | `--seq "P 142,160,364; L 142,160,330; L 202,160,330; L 202,160,364"` |

Mỗi lệnh thêm `--override 0.25 --real --confirm-home`. B6 (điểm ngẫu nhiên, `--random 5 --seed 3` và `--random 5 --random-line --seed 3`) chưa được báo là đã chạy thật.
