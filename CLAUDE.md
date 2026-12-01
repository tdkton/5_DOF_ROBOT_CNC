# CLAUDE.md – ThuanMan RobotCNC

Người dùng nói tiếng Việt; trả lời tiếng Việt, ngắn gọn, ghi rõ cái gì đã kiểm và cái gì chưa.

## 1. Hệ thống

- Robot khoan **4 bậc tự do** (J1..J4). **Spindle BS52 chạy riêng, không phải khớp, không có q5.**
- PC (Python) lập quỹ đạo, chia đoạn ~50 ms theo xung (≤ 590 đoạn) → PLC **Q10UDEH** (MC protocol `192.168.250.52:5010`, 7 chương trình ST) → **QD75D4** → 4 driver (J1–J3 MR-JE-40A; J4 MR-J3-10A) → hộp số 1:120 / 100 / 100 / 20.
- **Ánh xạ khớp ↔ trục QD75: Axis1 = J2, Axis2 = J1, Axis3 = J4, Axis4 = J3.** Mảng Python theo thứ tự khớp; chỉ khi ghi/đọc PLC mới đổi sang thứ tự trục (`drive.axis_order`).
- Chu kỳ khoan: PTP trên lỗ → hạ → ăn dao từng nhát → rút. Profile septic, S-curve cho ăn dao.
- Windows 11, PowerShell. Python: `PC_Code\.venv\Scripts\python.exe`. Git: nhánh `main`, remote `origin` = `https://github.com/tdkton/ThuanMan_RobotCNC`. Chỉ commit / push khi người dùng yêu cầu.

## 2. Trạng thái (cập nhật khi đổi)

- **Xong, chạy ngoại tuyến:** mô phỏng 3D, FK/IK, quỹ đạo, chia đoạn, PLC giả, kiểm xung. GUI có 7 bảng màu và ô "Hiển thị độ dài các khâu" (chi tiết: [docs/00](docs/00_MUC_LUC.md) mục 8).
- **PLC (7 ST):** đạt 29/29 giả lập (`PLC_Simulation/il_test.py`); biên dịch GX Works2 mới thử một phần.
- **Chạy thật:** đạt ở **bậc B, override ≤ 0,25** bằng `ptp_list.py --real --confirm-home` (B1–B5). Soft limit ±44°, QD75 ±45°.
- **PC đang ở bậc D, OVERRIDE LUÔN 0,25 (2026-11-27):** `config.ini` đặt `[safety_tier] name = D`, `override_max = 0.25`, `[soft_limits]` bậc D, `speed_limit_pps` bậc D, để kiểm bằng tab XEM TRƯỚC trước khi chạy thật. **Thiết bị đã báo chuyển sang bậc D** (người dùng 2026-11-30; **ảnh GX Works2 cùng ngày xác nhận Pr.8, Pr.12, Pr.13, Pr.15 đã bậc D**, chưa kiểm hành vi trên máy): quỹ đạo tới ±170° (J1), −112…+105° (J2), −35…+175° (J3, J4) nằm trong QD75; nếu một tham số còn bậc B (±45°) thì QD75 chặn. Cảnh báo ±45° của tab XEM TRƯỚC chỉ hiện ở bậc B. `config.ini` đọc 2026-11-30: `override_max = 0.45`; lệnh vẫn gõ `--override 0.25`. Chưa kiểm trên máy. Chi tiết: [docs/11](docs/11_limit.md); **mọi caution: [docs/12](docs/12_CAUTION_BAC_B_THIET_BI.md)**.
- **Giới hạn đã đổi 2026-11-27 (phần dưới ghi bậc B của đợt trước, soft limit nay là bậc D như dòng trên):** `[soft_limits] min_deg / max_deg` đã **trả về bậc B** (±44°) sau khi tạm đặt bậc D để khảo sát workspace. Đã đổi **vĩnh viễn**: `z_min_mm = 50` (trước 0), `back_margin_mm = 125.3` (trước 30, q2 ngả sau ≤ 30°), `[generation_limits] max_deg = none, 30, 80, 80` (trước `none, 0, 80, 80`). Tổng hợp: [docs/11](docs/11_limit.md).
- **Tab XEM TRƯỚC (GUI):** xem quỹ đạo `ptp_list.py` sắp chạy trước khi gõ XAC NHAN ở CLI (`--real --confirm-home`, hoặc `--preview` để thử giả lập). Chỉ đọc file tạm, không nối PLC; chưa thử với `--real` thật. Xem [docs/05](docs/05_CACH_CHAY.md) C4.
- **Gá dao (2026-11-29):** GUI mô phỏng vẽ cụm 4 gá (`PC_Code/robot/tool_rack.py`, mặc định tâm (450, 0)), lỗ G1..G4 tới được ở bậc D của PC nhưng cần J1 62–82°, J2 ≈ −62° (QD75 bậc B sẽ chặn; thiết bị báo đã bậc D 2026-11-30, chưa kiểm). Chưa kiểm va chạm mesh. Chi tiết: [docs/ga_dao.md](docs/ga_dao.md).
- **Tab VẬN HÀNH + camera kiểm mũi khoan (2026-11-29):** mô phỏng thay dao Gx→Gy và/hoặc kiểm camera (`gui/operate.py`, `robot/camera_check.py`). Camera (số đo thực tế người dùng cung cấp 2026-11-30): cột nhôm **20×20×676 mm**, trụ nhựa **20×20, dài 150 mm** hướng 60°, webcam Rapoo C260 **77 × 48,7 × 45 mm**; tâm camera cách trục cột **150 mm dọc trụ nhựa** + lệch ngang **35 mm**, nhô ra đầu trụ ≈ 28 mm. **Đế cột tự tính ≈ (305,4; −497,4)** để tâm camera trùng tâm ảnh B(350,−350) (trước (275,−480)). Mũi ngang tại (430,−350,450) (khảo sát 2026-11-29): **nới `[generation_limits]` (q4 ≤ 80°) chỉ trong thao tác kiểm camera** (người dùng chọn, `config.ini` không đổi); tuỳ chọn PTP / thẳng cho đoạn tới camera; QD75 bậc B sẽ chặn (J1 114°, q4 151° > ±45°); nếu thiết bị đúng bậc D thì các góc này nằm trong Pr.12/13 (J1 380 943 / 566 667 xung, J4 84 008 / +97 222 xung; tính từ bảng docs/11, chưa kiểm trên thiết bị). **Lệnh xem trước giả lập cả chuỗi thay dao + camera + về home: `PC_Code/tools/tool_camera_preview.py`** (chạy 2026-11-30 trên PLC giả: đạt, 130–136 s; **đã thêm `--real --confirm-home` (2026-11-30, theo yêu cầu; chạy thử giả lập và chốt chặn đạt, chưa chạy thật)**, `ptp_list.py` không đi tới tư thế camera vì `[generation_limits]`); xem [docs/15](docs/15_LENH_TEST_BAC_D.md) mục 6. **Khe hở robot–camera nhỏ nhất ≈ 134,4 mm** (tính lại 2026-11-30, khâu 4 – cột nhôm, tại tư thế chụp; trước đó ≈ 109 mm với hình học cũ). Khe hở tính trên mô hình hộp xấp xỉ, **chưa kiểm** mũi khoan trong mesh; khối nối và thân camera là xấp xỉ. Tab VẬN HÀNH có ô "Hiển thị kích thước camera". Chi tiết: [docs/ga_dao.md](docs/ga_dao.md) mục 6e, 6f (**chưa cập nhật số mới**), [docs/00](docs/00_MUC_LUC.md) mục 8.
- **Test bậc D (2026-11-30):** chuẩn bị ở [docs/13](docs/13_TEST_BAC_D.md) (phần A mô phỏng PC, phần B thiết bị). Chưa chạy trên máy; bậc C chưa làm; J2 `config.ini` (−115/108) rộng hơn QD75 bậc D (−112/105); `ACC1_MS` còn 1000 (đề xuất 600).
- **Ảnh GX Works2 QD75 (người dùng gửi 2026-11-30, đọc từ ảnh, chưa kiểm trên máy):** hai ảnh. Ảnh lần 1 ghi soft limit dưới Axis2 = −556 667 và Pr.8 = 37 500 / 100 000 / 5 000 / 50 000; **ảnh lần 2 (sau khi sửa): dưới Axis2 (J1) = −566 667, Pr.8 = 131 250 / 210 000 / 18 000 / 175 000 = bậc D, khớp `speed_limit_pps`**; soft limit trên = bậc D; Pr.15 Valid; Pulse output mode = 0 PULSE/SIGN (cả 4 trục); **Rotation direction Axis2 (J1) = 1** (người dùng đã đảo J1 ở QD75; Axis1 cũng = 1, Axis3/4 = 0; `[joint_zero] direction` = 1,1,1,1 nên không đảo hai nơi; PA14 J1 cần xác nhận còn 0); Accel/Decel 1000 ms. Ảnh lưu ở `docs/img/` (`qd75_pr_2026-11-30_truoc_khi_sua_pr8.png`, `qd75_pr_2026-11-30_sau_khi_sua_pr8.png`). Chưa kiểm: tham số đã nạp xuống PLC và PLC READY đã tắt / bật. Chi tiết: [docs/11](docs/11_limit.md) mục 3a, [docs/direction.md](docs/direction.md).
- **Thiết bị đã đổi sang bậc D (người dùng báo 2026-11-30; ảnh GX Works2 xác nhận Pr.8/12/13/15, chưa kiểm hành vi trên máy).** Xem trước giả lập 13 bài J1/J2/J3/J4 và vào lỗ G2 đã chạy (không bị PC chặn); **chạy thật mới thử một lần, dừng ở CONFIRM "lý do 11"** vì Md.20 còn số cũ (J1 −1196, J3 18905, J4 −4604 xung) sau calib; cấp điện lại QD75 thì Md.20 = 0 (đã đọc lại PLC, chỉ đọc). `M139 = 1` (chốt) còn sót, `ptp_list` tự RESET ở đầu. **Lệnh hủy trong CLI** (2026-11-30): sau `XAC NHAN`, gõ `STOP` + Enter hoặc `Esc` → STOP, chờ dừng hẳn, về home; chỉ thử PLC giả, không thay E-stop. Lệnh: [docs/15](docs/15_LENH_TEST_BAC_D.md) (mục 4 lỗ thay dao, mục 5 lệnh hủy); sau test D: [docs/14](docs/14_NANG_OVERRIDE_SAU_TEST_D.md).
- **Chưa làm:** chân an toàn thật (`IO_MAP` rỗng), servo-on, đèn tháp, điều khiển spindle, homing OPR (tạm: người xác nhận gốc), phanh J2/J3.
- **Chưa kiểm trên thiết bị:** mã identifier, Pr.20 = 1 / lỗi 523, địa chỉ Md.44, cú pháp ST.
- **Rủi ro mở:** J4 là 10A hay 10B; HG-KR có hợp MR-JE không.
- `planner --hole` chưa dùng được ở bậc B (IK vượt giới hạn mềm); dùng `ptp_list.py`. Chi tiết và lệnh kiểm nhanh: [docs/10](docs/10_CAM_BAY_DA_BIET.md).

Việc tiếp theo: [Task_Mustdonext.txt](Task_Mustdonext.txt), [docs/09](docs/09_CAP_NHAT_VA_CAN_CHINH.md) mục 4, 7.

## 3. QUY TẮC (bắt buộc)

1. **Không sửa hay thêm code (`.py`, `.st`, `.m`, `.ini`, `.bat`, ladder) trừ khi người dùng yêu cầu rõ.** Mặc định chỉ đọc + sửa `.md`. Thấy lỗi trong code: **báo**, đừng sửa.
2. **Không chạy `Mitsubishi_Code/gen_plc.py`** khi chưa được yêu cầu (ghi đè `st/`, `ladder/`, không có sao lưu). Nếu được yêu cầu, sao lưu vào `_backup\` trước.
3. **Không sửa tay `st/*.st`, `ladder/*`** (sinh tự động). Đổi logic PLC → sửa `gen_plc.py` / `Shared/qd75_defs.py`, sinh lại, chạy `il_test.py`.
4. **Không chạy `--real`, không ghi PLC thật**, không mở kết nối MC tới `192.168.250.52` khi chưa được yêu cầu rõ. Mọi lệnh thử mặc định là **giả lập**.
5. Không nâng bậc safety, không dùng `--allow-fast`, không đổi `[safety_tier]`, `[soft_limits]`, `speed_limit_pps` nếu không được yêu cầu.
6. **Không bịa** mã lỗi QD75, số hiệu Pr/PA/PC, địa chỉ chân X/Y, tên thiết bị. Không có trong dự án thì nói "chưa có" (`docs/06`: ô trống là thật sự trống).
7. Khi báo cáo, phân biệt: *đã chạy / đã đọc code / suy luận / chưa kiểm*.
8. Sửa số trong `config.ini` / `qd75_defs` ảnh hưởng nhiều nơi: liệt kê tài liệu bị ảnh hưởng trước ([docs/09](docs/09_CAP_NHAT_VA_CAN_CHINH.md) mục 2).
9. Tài liệu mới đặt trong `docs/`; tránh tạo file ngoài `docs/` trừ khi được yêu cầu.
10. Chú thích trong code **không dấu**; tài liệu md có dấu. **Ngoại lệ:** `PC_Code/config.ini` chú thích có dấu, UTF-8 **không BOM**, chỉ dùng `;`, kết thúc dòng LF (đã kiểm 2026-11-27; xem [docs/10](docs/10_CAM_BAY_DA_BIET.md)).

## 4. Cạm bẫy chính (còn lại xem [docs/10](docs/10_CAM_BAY_DA_BIET.md))

- **Thứ tự trục ≠ thứ tự khớp** (nguồn của hầu hết lỗi sai khớp / sai chiều).
- **PLC chỉ cho 1 kết nối MC**: GX monitor, `plc_cli`, GUI "PLC thật", `ptp_list` xung đột.
- **`plc_job.py` không kiểm giới hạn mềm và không áp `override_max`** (chỉ `ptp_list.py` áp).
- PA05 = 10 000 (đã chốt). QD75 giả là hình thang: hình học đáng tin, thời gian lệch vài chục %.
- `q34_min_deg = 0` không đủ ở bậc B; **đừng** nâng dương (mất home). Giới hạn PLC chỉ có Pr.12 / Pr.13 từng trục; q3 + q4, `z_min`, `[reach_limit]` chỉ kiểm ở PC.
- **Không có `--confirm-home` thì `--real` chạy ngay, không có bước xác nhận / xem trước.**

## 5. Đọc gì cho từng loại việc (đừng đọc cả dự án)

| Việc | Đọc |
|---|---|
| Tổng thể | [docs/01](docs/01_TONG_QUAN_HE_THONG.md) (dài ~96 KB: Grep theo tiêu đề), [docs/00](docs/00_MUC_LUC.md) |
| PLC | [docs/02](docs/02_LUU_DO_PLC_ST.md), [docs/08](docs/08_TU_DIEN_KY_HIEU.md), `Shared/qd75_defs.py`, `Mitsubishi_Code/gen_plc.py` |
| Code PC / quỹ đạo | [docs/03](docs/03_LUU_DO_PC.md), `PC_Code/robot/planner.py`, `trajectory.py`, `plc_link/qd75_trajectory.py`, `plc_job.py` |
| Lỗi khi chạy | [docs/04](docs/04_FAULT_THUONG_GAP.md), [docs/07](docs/07_QUY_TRINH_BAT_TAT_MAY.md) |
| Chạy mô phỏng / thật | [docs/05](docs/05_CACH_CHAY.md), `PC_Code/plc_link/LENH_CHAY_THAT.md`, `KET_NOI_PLC_THAT.md` (gốc dự án) |
| Phần cứng, driver, QD75 | `Hardware/driver_para_set.md`, `Hardware/Truyen_Dong_QD75_Driver_HopSo.md`, `Mitsubishi_Code/QD75D4_Cau_Hinh.md`, [docs/06](docs/06_BANG_GAN_CHAN_XY.md) |
| An toàn, bậc tốc độ, mọi giới hạn | [docs/11](docs/11_limit.md), `Safety.md` (mục 8), `config.ini [safety_tier]` |
| Toán / quỹ đạo | `PC_Code/docs/*.md` |
| Thay đổi / cân chỉnh | [docs/09](docs/09_CAP_NHAT_VA_CAN_CHINH.md) |
| Giao diện mô phỏng | [docs/00](docs/00_MUC_LUC.md) mục 8, `PC_Code/gui/themes.py`, `ik_overlay.py`, `main_window.py` |
| Simscape | `Matlab_Simulation/README.md` (chỉ động học) |

File dài (`Safety.md`, `gen_plc.py`, `config.ini`, `GIOI_HAN_GOC_KHOP.md`, `QUY_HOACH_*`, `main_window.py`): dùng Grep theo tiêu đề / từ khoá, đọc đoạn cần.
`.claude/settings.json` chặn đọc CAD / mesh / `.venv`; không cần đụng các thư mục đó.

## 6. Cách làm việc

- Nói rõ **loại việc**: "chỉ viết tài liệu", "sửa code (được phép)", "chạy giả lập", "chuẩn bị chạy thật". Mặc định: **chỉ đọc + tài liệu**.
- Khi báo sự cố, dán: `D210, D212..D215, D324, D325, M100/M103/M104/M139`, mã AL driver, lệnh đã chạy.
- Việc lớn: liệt kê tài liệu bị ảnh hưởng trước, sau khi xong cập nhật `docs/00_MUC_LUC.md` và mục 2 file này.
- Thử logic PLC mới trong `il_test.py` trước; chỉ sau đó mới nói chuyện nạp PLC thật.
- Có quyết định mới thì ghi vào tài liệu gốc **và** mục 4 file này / [docs/10](docs/10_CAM_BAY_DA_BIET.md).

## 7. Thư mục

`docs/` (00–15) · `PC_Code/` (robot, gui, plc_link, tools, docs, config.ini) · `Mitsubishi_Code/` (st/ dùng, ladder/ tham khảo, gen_plc.py) · `PLC_Simulation/` · `Shared/` · `Hardware/` · `Robot_Operation/` · `Matlab_Simulation/` · `CAD_Design/` · `_trash/` (KHÔNG dùng) · `_backup/`
