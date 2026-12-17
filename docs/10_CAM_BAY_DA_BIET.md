# 10 – Cạm bẫy đã biết và ghi chú lệnh kiểm tra nhanh

> **Cạm bẫy mới 2026-12-16 (đổi model ROBOT_2, [19_DOI_MODEL_ROBOT2.md](19_DOI_MODEL_ROBOT2.md)):** `d2` = −125,77 và `d_tool` = 217,27 (EEF = mặt đầu kẹp ER11, mũi khoan thật nhô NGOÀI EEF, chưa đo). Hệ quả: (1) độ sâu khoan và `z_min = 50` đang tính cho mặt kẹp, chạy thật phải cộng chiều dài mũi; (2) lệnh gõ toạ độ x, y, z (B4 trong `LENH_CHAY_THAT.md` / `docs/05`, ghi x = 142) tính theo `d2` cũ, phải tính lại; lệnh `--joints` không bị ảnh hưởng; (3) `collision.py` dựng mũi 35 mm từ EEF đi ngược lên, không mô phỏng mũi nhô xuống; (4) `d2`, `d_tool` đo trên CAD, chưa đối chiếu robot thật.

Tách ra từ `CLAUDE.md` (mục 5 và 6 cũ) ngày 2026-11-27 để `CLAUDE.md` gọn hơn. Nội dung giữ nguyên, **trừ hai ghi chú cập nhật cùng ngày**:
- `z_min_mm` giờ là **50** (trước là 0), `back_margin_mm` là **125,3** (trước 30), `[generation_limits] max_deg` là `none, 30, 80, 120` (q4 80 → 120 đổi 2026-12-01; q2 30 từ 0 đổi 2026-11-27), và `[soft_limits]` q3 min là −60 (đổi 2026-12-01, QD75 Pr.12 J3 còn −35 → chặn); các nhận định "lề 0" bên dưới là về giá trị cũ. Tổng hợp ở [11_limit.md](11_limit.md).
- `config.ini` thực tế dùng **LF** (đã kiểm: không có ký tự CR), không phải CRLF như bản gốc ghi; vẫn không BOM.

## A. Lệnh kiểm tra nhanh (chỉ đọc, an toàn)

```powershell
cd D:\Desktop\ThuanMan_RobotCNC\PLC_Simulation
..\PC_Code\.venv\Scripts\python.exe il_test.py                    # 29/29 phải đạt
cd ..\PC_Code
.\.venv\Scripts\python.exe -m robot.qd75_verify --demo line --override 0.1   # 8 mục kiểm xung
.\.venv\Scripts\python.exe -m robot.planner --hole 150,350 --override 0.3    # kế hoạch khoan + QD75 giả
cd plc_link
..\.venv\Scripts\python.exe ptp_list.py --seq "H 180,180,140,340" --override 0.25   # PLC GIẢ (không --real)
```
Ghi chú: `qd75_verify --demo ptp` báo LỖI giới hạn mềm vì demo đi J1 = 60° > ±44° (bậc B). Đây là demo, không phải lỗi thuật toán. Đừng dùng `plc_job.py --demo ptp --real`.
**Đã chạy (2026-11-27, với `config.ini` hiện hành và cả bản gốc, kết quả y hệt):** `qd75_verify --demo line` và `planner --hole 150,350` báo `IK that bai ... ngoai gioi han mem` vì điểm đó cần q2 ≈ −46° đến −60°, vượt giới hạn mềm ±44° của bậc B. `ptp_list.py --seq "H 180,180,140,340"` (PLC giả) thì đạt. `planner --hole` cũng thất bại ở các điểm đã thử khác (180,180; 400,0; 380,150; 350,250; 300,300; 420,−100; z_top mặc định → P_safe z = 80), chưa tìm được điểm nào chạy được dưới giới hạn mềm bậc B: coi `--hole` là chưa dùng được ở bậc B, dùng `ptp_list.py` để thử.

## B. Cạm bẫy đã biết

- **Thứ tự trục ≠ thứ tự khớp.** Hầu hết lỗi "sai khớp / sai chiều" đến từ đây.
- **PLC chỉ cho 1 kết nối MC**: GX monitor, `plc_cli`, GUI "PLC thật", `ptp_list` xung đột. GUI xem robot thật qua UDP `127.0.0.1:5599` ("Nhận từ ptp_list").
- **`plc_job.py` không kiểm giới hạn mềm khớp và không áp `override_max`** (chỉ `ptp_list.py` áp).
- **`M101` không khối nào dùng.** Bản ST **không dùng timer** (đếm xung `M219` ở D337/D338/D339); tài liệu cũ `CAU_TRUC_CODE_PLC.md` từng nhắc T10–T12 (đã sửa).
- **`tools/qd75_live_compare.py` nằm ở `_trash/`** nhưng vài tài liệu còn nhắc.
- Tỉ số điện tử driver: **PA05 = 10 000** (đã chốt); PA06/PA07 chỉ dự phòng, không dùng đồng thời.
- QD75 giả lập là hình thang, không S-curve: **hình học** đáng tin (< 1 mm), **thời gian** lệch tới vài chục %.
- Mất heartbeat khi đang chạy: PLC chạy hết quỹ đạo hiện tại rồi mới chặn RUN mới (chủ ý).
- **Màu giao diện nằm ở `gui/themes.py`**, không ở `assets/cad_report.json` (file này sinh tự động, mỗi part một màu cố định). Động cơ / hộp số **không phải part riêng** trong CAD: `split_parts()` tách theo *(tên part, số ô lưới)* (`SPLIT_RULES`, `ZONE_RULES`) → đổi STEP / sinh lại mesh thì kiểm tra lại. Lựa chọn màu lưu trong `QSettings` (khóa `theme`), ghi đè mặc định bảng 2.
- Ô "Hiển thị độ dài các khâu" **làm mờ các khâu robot** khi bật (opacity ≤ 0,3) và khôi phục khi tắt; không lưu trạng thái. Chỉ đọc `robot.frames`, không đổi kinematics.
- **Định dạng `PC_Code/config.ini` (dễ làm hỏng):** UTF-8 **không BOM** (có BOM thì dòng chú thích đầu file làm `configparser` báo `MissingSectionHeaderError`); chú thích **chỉ dùng `;`**, có khoảng trắng trước `;` nếu cùng dòng với giá trị, **không dùng dấu thăng** (`drive.py` và `trajectory.load_limits` chỉ cắt theo `;`, dấu thăng dính vào giá trị làm `float()` lỗi); dòng chú thích bắt đầu `;` ở cột 0 (dòng thụt lề không có `;` bị nối vào giá trị trên); giữ `khóa = giá trị` trên **một dòng** trong `[hardware_configuration]` và `cad_pose_deg` vì `tools/build_cad_assets.py` ghi lại bằng `write_values`. File dùng CRLF. Bản sao lưu trước khi viết lại chú thích: `_backup/config.ini.2026-11-27.bak` (giá trị đã được chứng minh giống hệt, 14 section / 67 khóa).
- **`config.ini` đã có chú thích tham số chi tiết:** `override_max` (trần override khi `--real`, chỉ `ptp_list.py` áp), `q34_min_deg`, `z_min_mm`, `back_margin_mm`, và từ điển Pr.xx (QD75) / PAxx PBxx PCxx PDxx (driver) ở cuối `[drive]`. Nhận định an toàn ghi ở đó: `z_min_mm = 0` có **lề 0** và `d_tool` chưa tính mũi khoan; `q34_min_deg = 0` **không đủ** với giới hạn mềm bậc B hiện hành: bậc B đặt min −44° cho **cả q3 và q4** (rộng hơn bậc D là −35°), nên cho phép q4 tới −44° khi q3 ≈ 42–44°, tức khoảng 2–3,5° **nằm trong** dải spindle đâm hub khuỷu (q4 ∈ [−138°, −42°], `GIOI_HAN_GOC_KHOP.md` mục 4.4), và lề ở q3 ∈ [−44°, −35°] chỉ còn ~2–6° (suy luận từ số của tài liệu, **chưa chạy lại mesh**); `q3 + q4` và `z_min` chỉ kiểm ở PC, PLC không kiểm. Chưa đổi giá trị nào (quy tắc 5 trong CLAUDE.md); hướng cân nhắc: q3, q4 min = −35° như bậc D + kiểm q3 + q4 ở PLC. **Đừng** nâng `q34_min_deg` dương (loại mất home).
- `KET_NOI_PLC_THAT.md` nằm ở `docs/` (từ 2026-12-17; trước đó ở gốc dự án; không phải `Robot_Operation/`). Mục 2 và 3 đã được đổi sang `ptp_list.py --joints ...` (trước đó khuyên `plc_job.py --demo ptp --real`, vượt giới hạn mềm bậc B; xem [docs/04](04_FAULT_THUONG_GAP.md) 6.4).
- **Spindle servo + `config.yaml` (2026-12-17, đã chạy trên PLC giả, chưa trên máy; xem [22](22_SPINDLE_SERVO_MRJ3_QD75MH.md), [23](23_QUY_TRINH_THAY_KHOAN_JOG_CONFIG_YAML.md)):**
  - QD75MH4 ở I/O `020` (`U02`) là module **thật**; đừng xóa khỏi I/O assignment như tài liệu cũ. Bộ nhớ đệm `U02\G...` và `U0A\G...` là **hai module khác nhau** (`il_sim` đã phân biệt theo unit).
  - Góc căn = Md.20 (cả 2 word) mod 10000 (đổi từ 16384 ngày 2026-12-17); `units_per_rev` ≤ 16383 và chia nguyên cho 360/180/90/45 (60° không chia nguyên). Đổi `units_per_rev` phải đổi cả `Shared/qd75_defs.py: SP_UPR`, Pr.2/Pr.3, rồi chạy lại `gen_plc.py` (PC từ chối chạy nếu yaml lệch SP_UPR). **Md.20 tràn 32 bit làm góc PLC nhảy 7296 đơn vị** (không còn vô hại như 16384): xem docs/22 mục 5.2.
  - **Trước mỗi lần vào gá phải `ALIGN`**; nếu PLC báo robot RUN bị từ chối lý do **14**: `D520 = 1` mà spindle chưa dừng + căn góc.
  - `hex_offset_deg` mất hiệu lực nếu servo không dùng vị trí tuyệt đối và vừa cấp điện lại (docs/22 mục 5.4).
  - `config.yaml` **không** chứa giới hạn an toàn và chỉ làm chậm hơn `config.ini` (trừ `allow_above_ini`). `dwell_bottom_s` chưa nối. `jog.line` chỉ nhận `true`.
  - `PC_Code/requirements.txt` có thêm `pyyaml`; máy mới phải `pip install -r` lại.
  - Mất heartbeat khi đang quay JOG → PLC dừng spindle: khi khoan PC phải `beat()` đều (`Link.wait`).
