# command_collection – bộ sưu tập lệnh chạy

Chạy từ thư mục `PC_Code\plc_link` (PowerShell), dùng Python của dự án: `..\.venv\Scripts\python.exe`.
Nguồn: lệnh ghi trong file xem trước lúc 2026-11-27 20:43 (đã đọc), cú pháp `H` đọc từ `ptp_list.py`, và [LENH_CHAY_THAT.md](../PC_Code/plc_link/LENH_CHAY_THAT.md). Chỉ đọc code, **chưa chạy lại** các lệnh dưới đây trong lần ghi này.

## 1. Quỹ đạo vẽ trái tim

Tham số `H cx,cy,rộng[,z]`: tâm x, y (mm), độ rộng (mm), z vẽ (mm; bỏ trống thì lấy z hiện tại trừ 25 mm). Ở lệnh dưới: tâm (180, 180), rộng 140, z vẽ 340.

### 1.1. Xem trước, giả lập (an toàn, không nối PLC)

```powershell
..\.venv\Scripts\python.exe ptp_list.py --seq "H 180,180,140,340" --override 0.25 --preview
```

Ghi quỹ đạo ra file tạm để tab XEM TRƯỚC của GUI hiển thị. Đây chính là lệnh đã sinh ra quỹ đạo đang có trong tab XEM TRƯỚC (id `204311-8a82`). Kế hoạch: tới đỉnh dưới (PTP), hạ xuống mặt vẽ, cung phải, cung trái, nâng lên, về gốc.

### 1.2. Chỉ giả lập, không `--preview`

```powershell
..\.venv\Scripts\python.exe ptp_list.py --seq "H 180,180,140,340" --override 0.25
```

### 1.3. Chạy THẬT (chưa chạy; chỉ khi đã xem trước và được phép)

```powershell
..\.venv\Scripts\python.exe ptp_list.py --seq "H 180,180,140,340" --override 0.25 --real --confirm-home
```

CAUTION: xem [12_CAUTION_BAC_B_THIET_BI.md](12_CAUTION_BAC_B_THIET_BI.md). PC đang bậc D; thiết bị được báo đã bậc D (2026-11-30) và ảnh GX Works2 cùng ngày cho thấy Pr.8 / Pr.12 / Pr.13 / Pr.15 đã bậc D (chưa kiểm hành vi trên máy). Trước khi chạy: đối chiếu QD75 trong GX Works2, xem tab XEM TRƯỚC, nếu QD75 còn ±45° thì tự kiểm góc khớp trong ±45°, luôn có `--confirm-home`, override 0,25, không dùng `--allow-fast`. Không có `--confirm-home` thì `--real` chạy ngay.

## 2. Ví dụ khác

```powershell
# PTP khớp + PTP xyz + đường thẳng (giả lập)
..\.venv\Scripts\python.exe ptp_list.py --seq "J 5,-5,5,0; P 142,160,364; L 202,160,364" --override 0.25
```

Loại lệnh trong `--seq`: `J` PTP góc khớp (độ), `P` PTP mũi dao xyz (mm), `L` đường thẳng tới xyz (mm), `H` vẽ trái tim.

## 3. Ghi chú

- Lệnh nhớ lại: **override luôn 0,25**, phải tự gõ `--override 0.25`.
- Mỗi lần chạy `ptp_list.py` (`--preview` hoặc `--real`) ghi đè file xem trước cũ.
- PLC chỉ nhận một kết nối MC: đóng GX monitor, `plc_cli`, GUI "PLC thật" trước khi `--real`.
