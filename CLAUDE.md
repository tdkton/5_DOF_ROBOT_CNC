# CLAUDE.md – ThuanMan RobotCNC

Đọc file này trước. Nó cho Claude biết hệ thống là gì, đang ở đâu, nên đọc gì cho từng loại việc, và những điều **không được làm**. Người dùng nói tiếng Việt; trả lời bằng tiếng Việt, ngắn gọn, ghi rõ cái gì đã kiểm và cái gì chưa.

## 1. Hệ thống trong 10 dòng

- Robot khoan **4 bậc tự do** (J1..J4, 4 servo). **Spindle BS52 (400 W, 48 VDC) chạy riêng, không phải khớp, không có q5.**
- PC (Python) lập quỹ đạo, chia thành đoạn ~50 ms theo xung (tối đa 590 đoạn) → gửi PLC **Q10UDEH** qua MC protocol (`192.168.250.52:5010`) → PLC chạy **7 chương trình ST** → **QD75D4** (nội suy 4 trục, `Pr.20 = 1` trục chuẩn) → 4 driver (J1, J2, J3: MR-JE-40A; J4: MR-J3-10A) → hộp số 1:120 / 100 / 100 / 20.
- **Ánh xạ khớp ↔ trục QD75: Axis1 = J2, Axis2 = J1, Axis3 = J4, Axis4 = J3.** Mảng Python theo thứ tự khớp; chỉ khi ghi/đọc PLC mới đổi sang thứ tự trục (`drive.axis_order`).
- Vật liệu: chi tiết CNC bằng nhôm; LINK4, partlink4 và thân LINK3 in 3D; HG-KR43 + Harmonic SHF-20 ở J2/J3, hộp số vuông góc ở J4 (nhãn motor/tỉ số "xx" chưa xác nhận).
- Chu kỳ khoan: PTP trên lỗ → hạ → ăn dao từng nhát → rút. Profile bậc 7 (septic), S-curve cho ăn dao.
- Nền tảng: Windows 11, PowerShell. Python: `PC_Code\.venv\Scripts\python.exe`. Dự án **không phải git repo**.

## 2. Trạng thái hiện tại (cập nhật khi đổi)

| Hạng mục | Trạng thái |
|---|---|
| Mô phỏng 3D, FK/IK, quỹ đạo, chia đoạn, PLC giả, kiểm xung | Xong, chạy ngoại tuyến |
| Giao diện mô phỏng (`gui/themes.py`, `gui/ik_overlay.py`) | Có 7 bảng màu (**mặc định = bảng 2 Xanh thép**; động cơ cam, hộp số bạc) và ô tích "Hiển thị độ dài các khâu" (mặc định tắt). Đã chạy thử trên cửa sổ thật; **chưa thử kéo chuột / cửa sổ phụ**; gán nhóm động cơ / hộp số là **suy luận** từ số ô lưới mesh. Chi tiết: [docs/00](docs/00_MUC_LUC.md) mục 8 |
| Logic PLC (7 ST) | Viết xong, đạt **29/29** kiểm thử giả lập (`PLC_Simulation/il_test.py`); **biên dịch GX Works2 mới thử một phần** |
| Chạy thật | Đã chạy đạt ở **bậc B, override ≤ 0,25** bằng `ptp_list.py --real --confirm-home` (bài B1–B5: từng khớp, phối hợp, hình vuông, hạ/nâng; trái tim mới chỉ thấy ghi nhận ở mô phỏng) |
| Bậc safety hiện hành | **B** (`config.ini [safety_tier]`); soft limit ±44°, QD75 ±45° |
| Chưa làm | gán chân an toàn thật (`IO_MAP` rỗng → phải ép M110/M111/M116 khi thử bàn), servo-on, đèn tháp, **điều khiển spindle**, homing OPR (tạm: người xác nhận gốc), phanh J2/J3 chưa xác nhận |
| Chưa kiểm trên thiết bị | mã identifier (0100H, 1A53H/1A50H), Pr.20 = 1 / lỗi 523, địa chỉ Md.44, cú pháp ST (BMOV, FOR D336, Z-index) |
| Rủi ro phần cứng mở | J4 là MR-J3-10A hay 10B (10B không nhận xung); HG-KR có hợp MR-JE không; PA05 = 10000 mới xác nhận Axis 1 |

Việc cần làm tiếp: [Task_Mustdonext.txt](Task_Mustdonext.txt) (khoan, spindle, kiểm mũi/thay mũi, quy hoạch theo thứ tự lỗ, tối ưu code) và [docs/09_CAP_NHAT_VA_CAN_CHINH.md](docs/09_CAP_NHAT_VA_CAN_CHINH.md) mục 4, 7.

## 3. QUY TẮC (bắt buộc)

1. **Không sửa hay thêm code (`.py`, `.st`, `.m`, `.ini`, `.bat`, ladder) trừ khi người dùng yêu cầu rõ việc đó.** Phần lớn yêu cầu về tài liệu chỉ được đụng file `.md`. Nếu thấy lỗi trong code: **báo**, đừng sửa.
2. **Không chạy `Mitsubishi_Code/gen_plc.py`** khi chưa được yêu cầu: nó **ghi đè `st/` và `ladder/`** và không có git/sao lưu. Nếu được yêu cầu, sao lưu trước (`_backup\`).
3. **Không sửa tay `st/*.st`, `ladder/*`** (sinh tự động). Muốn đổi logic PLC → sửa `gen_plc.py` / `Shared/qd75_defs.py`, sinh lại, chạy `il_test.py`.
4. **Không chạy `--real`, không ghi PLC thật**, không tự mở kết nối MC tới `192.168.250.52` khi chưa được yêu cầu rõ. Mọi lệnh thử mặc định là **giả lập**.
5. Không nâng bậc safety, không dùng `--allow-fast`, không đổi `[safety_tier]`, `[soft_limits]`, `speed_limit_pps` nếu không được yêu cầu.
6. **Không bịa**: mã lỗi QD75, số hiệu Pr/PA/PC, địa chỉ chân X/Y, tên thiết bị. Nếu không có trong dự án thì nói "chưa có" (xem `docs/06_BANG_GAN_CHAN_XY.md` – các ô để trống là thật sự trống).
7. Phân biệt rõ khi báo cáo: *đã chạy / đã đọc code / suy luận / chưa kiểm* — người dùng làm việc với phần cứng nguy hiểm.
8. Sửa số trong `config.ini`/qd75_defs ảnh hưởng nhiều nơi: liệt kê tài liệu bị ảnh hưởng ([docs/09](docs/09_CAP_NHAT_VA_CAN_CHINH.md) mục 2).
9. Tài liệu mới đặt trong `docs/`; không để lẫn với tài liệu cũ. Tránh tạo file ngoài `docs/` trừ khi được yêu cầu.
10. Giữ chú thích trong code **không dấu** (quy ước dự án); tài liệu md có dấu. **Ngoại lệ:** `PC_Code/config.ini` có chú thích tiếng Việt **có dấu** theo yêu cầu của người dùng (xem mục 6, định dạng `config.ini`): đừng bỏ dấu, đừng lưu có BOM.

## 4. Đọc gì cho từng loại việc (đừng đọc cả dự án)

| Việc | Đọc trước | Rồi |
|---|---|---|
| Hiểu tổng thể | [docs/01](docs/01_TONG_QUAN_HE_THONG.md) | [docs/00](docs/00_MUC_LUC.md) |
| Sửa / hiểu PLC | [docs/02](docs/02_LUU_DO_PLC_ST.md), [docs/08](docs/08_TU_DIEN_KY_HIEU.md) | `Shared/qd75_defs.py`, `Mitsubishi_Code/gen_plc.py`, `CAU_TRUC_CODE_PLC.md` |
| Sửa code PC / quỹ đạo | [docs/03](docs/03_LUU_DO_PC.md) | `PC_Code/robot/planner.py`, `trajectory.py`, `plc_link/qd75_trajectory.py`, `plc_job.py` |
| Lỗi khi chạy | [docs/04](docs/04_FAULT_THUONG_GAP.md) | [docs/07](docs/07_QUY_TRINH_BAT_TAT_MAY.md) |
| Chạy mô phỏng / thật | [docs/05](docs/05_CACH_CHAY.md) | `PC_Code/plc_link/LENH_CHAY_THAT.md` |
| Phần cứng, driver, QD75 | `Hardware/driver_para_set.md`, `Hardware/Truyen_Dong_QD75_Driver_HopSo.md`, `Mitsubishi_Code/QD75D4_Cau_Hinh.md` | [docs/06](docs/06_BANG_GAN_CHAN_XY.md) |
| An toàn, bậc tốc độ | `Safety.md` (mục 8 cho giá trị cụ thể) | `config.ini [safety_tier]` |
| Toán / quỹ đạo | `PC_Code/docs/*.md` (xem mục lục) | |
| Thay đổi hệ thống / cân chỉnh | [docs/09](docs/09_CAP_NHAT_VA_CAN_CHINH.md) | |
| Mô phỏng Simscape | `Matlab_Simulation/README.md` | chỉ kiểm chứng **động học**; động lực học tách riêng `run_dynamics.m` |
| Giao diện mô phỏng (màu, độ dài khâu) | [docs/00](docs/00_MUC_LUC.md) mục 8 | `PC_Code/gui/themes.py`, `gui/ik_overlay.py`, móc nối trong `gui/main_window.py` |

Các file dài (`Safety.md` ≈ 50 KB, `gen_plc.py` ≈ 40 KB, `GIOI_HAN_GOC_KHOP.md`, `QUY_HOACH_*`): dùng Grep theo tiêu đề / từ khoá và đọc đoạn cần, không đọc toàn bộ.

## 5. Lệnh kiểm tra nhanh (chỉ đọc, an toàn)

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

## 6. Cạm bẫy đã biết (tiết kiệm thời gian)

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
- **`config.ini` đã có chú thích tham số chi tiết:** `override_max` (trần override khi `--real`, chỉ `ptp_list.py` áp), `q34_min_deg`, `z_min_mm`, `back_margin_mm`, và từ điển Pr.xx (QD75) / PAxx PBxx PCxx PDxx (driver) ở cuối `[drive]`. Nhận định an toàn ghi ở đó: `z_min_mm = 0` có **lề 0** và `d_tool` chưa tính mũi khoan; `q34_min_deg = 0` **không đủ** với giới hạn mềm bậc B hiện hành: bậc B đặt min −44° cho **cả q3 và q4** (rộng hơn bậc D là −35°), nên cho phép q4 tới −44° khi q3 ≈ 42–44°, tức khoảng 2–3,5° **nằm trong** dải spindle đâm hub khuỷu (q4 ∈ [−138°, −42°], `GIOI_HAN_GOC_KHOP.md` mục 4.4), và lề ở q3 ∈ [−44°, −35°] chỉ còn ~2–6° (suy luận từ số của tài liệu, **chưa chạy lại mesh**); `q3 + q4` và `z_min` chỉ kiểm ở PC, PLC không kiểm. Chưa đổi giá trị nào (quy tắc 5); hướng cân nhắc: q3, q4 min = −35° như bậc D + kiểm q3 + q4 ở PLC. **Đừng** nâng `q34_min_deg` dương (loại mất home).
- `KET_NOI_PLC_THAT.md` nằm ở **gốc dự án** (không phải `Robot_Operation/`). Mục 2 và 3 đã được đổi sang `ptp_list.py --joints ...` (trước đó khuyên `plc_job.py --demo ptp --real`, vượt giới hạn mềm bậc B; xem [docs/04](docs/04_FAULT_THUONG_GAP.md) 6.4).

## 7. Cách làm việc hiệu quả với Claude trên dự án này

- Nói rõ **loại việc**: "chỉ viết tài liệu", "sửa code (được phép)", "chạy giả lập", "chuẩn bị chạy thật". Mặc định là **chỉ đọc + tài liệu**.
- Cho Claude biết **bậc hiện hành** và thay đổi phần cứng mới (đã gán chân? đã homing? đã xác nhận phanh?) để cập nhật mục 2 của file này.
- Khi báo sự cố, dán: `D210, D212..D215, D324, D325, M100/M103/M104/M139`, mã AL driver, lệnh đã chạy, ảnh cửa sổ lỗi. Claude đối chiếu với [docs/04](docs/04_FAULT_THUONG_GAP.md).
- Việc lớn: nhờ Claude **liệt kê tài liệu bị ảnh hưởng** trước, rồi mới sửa; sau khi xong yêu cầu cập nhật `docs/00_MUC_LUC.md` và mục 2 file này.
- Thử logic mới trong PLC giả (`il_test.py`) **trước**; chỉ sau đó mới nói chuyện nạp PLC thật.
- Khi có quyết định mới (ví dụ chốt PA05), ghi vào tài liệu gốc **và** mục 6 của file này.

## 8. Bản đồ thư mục (rút gọn)

```
ThuanMan_RobotCNC/
  CLAUDE.md          <- file này
  README.md  Safety.md  Task_Mustdonext.txt
  docs/              <- 00 mục lục, 01..09 (tổng quan, lưu đồ PLC/PC, fault, cách chạy, I/O, bật/tắt máy, từ điển, cập nhật)
  PC_Code/           robot/ gui/ plc_link/ tools/ docs/(lý thuyết) config.ini run.bat main.py
  Mitsubishi_Code/   st/ (DÙNG) ladder/ (tham khảo) gen_plc.py  *.gxw  CAU_TRUC_CODE_PLC.md  QD75D4_Cau_Hinh.md
  PLC_Simulation/    fake_plc il_sim st_sim qd75_sim il_test
  Shared/            qd75_defs.py (nguồn duy nhất thiết bị PLC)
  Hardware/          driver, truyền động, part, sơ đồ, ảnh cấu hình
  Robot_Operation/   PLANNING.md  Quy_Trinh_De_Xuat.md
  Matlab_Simulation/ Simscape (kiểm chứng động học)
  CAD_Design/        SolidWorks + STEP (ROBOT_2.STEP dùng trong mô phỏng)
  _trash/            tài liệu/code cũ, KHÔNG dùng
```
