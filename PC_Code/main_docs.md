# main.py — vận hành GUI cùng PLC thật (nạp / nhả khoan)
Cập nhật 2026-12-20. Nguồn: đọc code `gui/pulse_sim.py`, `gui/jog_panel.py`, `gui/spindle_test_panel.py`, `plc_link/plc_job.py`, `calibration/calib.py`. **Chưa mở GUI để kiểm bằng mắt, chưa chạy máy thật.**

## 1. Mở GUI
```
cd D:\2_Work\1.project\02.5DOF_RobotCNC\PC_Code
.\.venv\Scripts\python.exe main.py
```

## 2. Điều cần biết trước
- PLC (192.168.250.52) **chỉ cho 1 kết nối MC protocol**. Các thứ sau mỗi cái tự nối PLC riêng, không được chạy cùng lúc: GUI nút **Theo dõi PLC thật**, GUI **JOG tọa độ** khi tick "Gửi xuống PLC THẬT", GUI **Test tốc độ mũi khoan** khi tick "Gửi xuống PLC THẬT", GX Works2 monitor, `plc_cli`, `ptp_list`, `calib --real`.
- GUI **chưa có nút nạp / nhả khoan thật**. Tab VẬN HÀNH chỉ mô phỏng. Nạp / nhả thật chạy bằng lệnh `calib` trong cửa sổ lệnh (xem `calibration\HUONG_DAN.md`).
- Vì vậy cách dùng GUI cùng robot thật là: **`calib` giữ kết nối PLC, GUI chỉ xem** qua cổng UDP (mục 3).

## 3. Quy trình: chạy `calib --real` và xem robot chuyển động trong GUI
1. Đóng GX Works2 monitor và mọi chương trình nối PLC khác. Trong GUI **không** bật "Theo dõi PLC thật" và **không** tick "Gửi xuống PLC THẬT" ở bất kỳ panel nào.
2. Mở GUI, vào tab **PLC / THỰC TẾ**, bấm **Nhận từ ptp_list** (nút này không nối PLC; nó mở cổng UDP 127.0.0.1:5599 và chờ). Nhãn báo "Chờ ptp_list.py --real gửi xung sang...".
3. (Tuỳ chọn) xem trước quỹ đạo: trong cửa sổ lệnh chạy
   ```
   .\calib.bat nap_test_nha confirm --preview
   ```
   rồi sang tab **XEM TRƯỚC**, kiểm id trùng với id lệnh in ra.
4. Trong cửa sổ lệnh chạy thật, ví dụ nạp từng đoạn:
   ```
   .\calib.bat nap confirm --real --confirm-home --override 0.35
   ```
   Gõ `XAC NHAN` khi được hỏi (hoặc thêm `--yes`). Khi `--real` chạy, `calib` gửi xung 4 trục sang GUI; robot trên màn hình đi theo robot thật, có vẽ vết mũi dao. Nhãn trạng thái GUI chuyển "ROBOT THẬT: nhận từ ptp_list" (nền đỏ).
5. Gõ lệnh điều khiển (`x+2`, `read`, `TT`, `XUONG`, `VE HOME`, `THOAT`) **trong cửa sổ lệnh**, không phải trong GUI.
6. Xong: tắt nút **Nhận từ ptp_list** trong GUI.

Giới hạn (đọc code): GUI chỉ nhận xung 4 trục + trạng thái. Nó **không** hiện góc spindle, ALIGN / TURNS, lệnh nhích, và nếu `calib` không gửi gói nào trong khoảng 3 giây thì GUI xử lý như mất tín hiệu (đọc code, chưa thấy thông báo chính xác).

## 4. Các panel thật của GUI (tab PLC / THỰC TẾ), dùng riêng, không cùng lúc với `calib`
| panel | làm gì | khi tick PLC THẬT |
|---|---|---|
| Theo dõi PLC thật | đọc xung Md.20 của PLC, quay mô hình; **chỉ đọc** | nối PLC, giữ 1 kết nối |
| Nhận từ ptp_list | nhận xung do `ptp_list` / `calib` chuyển tiếp qua UDP; không nối PLC | — |
| ③ JOG tọa độ + Đọc điểm | nhích ±X/Y/Z, đọc điểm; mặc định mô phỏng | mỗi bước hỏi gõ `XAC NHAN`, override bị chặn ở `[safety_tier]`, cần D325 = 3 |
| ④ Test tốc độ mũi khoan | chạy spindle theo rpm chọn, nút DỪNG, Reset lỗi, Reset robot (xóa chốt M139) | spindle quay thật |

Tab **VẬN HÀNH** nhóm "④ Vận hành – thay khoan (mô phỏng, không nối PLC)": tick "Quy trình nạp / thả theo config.yaml", bấm **Lập quỹ đạo** rồi **▶ Chạy mô phỏng** để xem nạp / nhả theo đúng số trong `config.yaml`. Tick "Hiển thị vùng làm việc khoan" để thấy gá (xám) và khối làm việc (xanh lá), đã cắt theo −200 ≤ X ≤ +200.

## 5. Trước khi chạy thật (tóm tắt)
CPU RUN, M100 = 1, robot ở HOME, đầu kẹp / lỗ gá đúng trạng thái (nạp: đầu kẹp trống + lỗ giữ mũi; nhả: mũi gắn trên spindle + lỗ trống), tay trên E-stop. Chi tiết và lệnh thoát khẩn (`THOAT` / Esc): `calibration\HUONG_DAN.md`.

## 6. Việc chưa làm
- Panel nạp / nhả khoan **ngay trong GUI** (nút Bắt đầu / Tiếp tục / Nhích / Thoát, nối PLC từ GUI): chưa viết. Cần thêm code trong `gui/` và khoá loại trừ kết nối với các panel khác.
- Bổ sung `beat()` trong `Link.load()` (heartbeat khi ghi quỹ đạo dài) nên làm trước khi chạy `no_confirm` thật.
