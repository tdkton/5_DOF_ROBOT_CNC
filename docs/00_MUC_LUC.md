# Mục lục tài liệu – ThuanMan RobotCNC

Robot khoan 4 bậc tự do: **PC (Python)** lập quỹ đạo → **PLC Q10UDEH (ST)** kiểm tra và điều phối → **QD75D4** phát xung → 4 driver servo → hộp số → khớp. Spindle BS52 chạy riêng (không phải khớp).

File này là **bản đồ** của mọi tài liệu trong dự án. Đường dẫn đều tương đối từ thư mục `docs/`.

## Bắt đầu từ đâu?

| Bạn là / muốn | Đọc theo thứ tự |
|---|---|
| Mới vào dự án, muốn hiểu cả hệ thống | [01 Tổng quan](01_TONG_QUAN_HE_THONG.md) → [02 Lưu đồ PLC](02_LUU_DO_PLC_ST.md) → [03 Lưu đồ PC](03_LUU_DO_PC.md) |
| Muốn chạy mô phỏng | [05 Cách chạy](05_CACH_CHAY.md) mục A, B |
| Chuẩn bị chạy robot thật | [Safety.md](../Safety.md) → [05 Cách chạy](05_CACH_CHAY.md) mục C → [Hardware/driver_para_set.md](../Hardware/driver_para_set.md) → [Mitsubishi_Code/CAU_TRUC_CODE_PLC.md](../Mitsubishi_Code/CAU_TRUC_CODE_PLC.md) mục 6 |
| Đang gặp lỗi | [04 Fault thường gặp](04_FAULT_THUONG_GAP.md) |
| Muốn hiểu quỹ đạo, jerk, profile | [QUY_HOACH_QUY_DAO_PC_PLC.md](../PC_Code/docs/QUY_HOACH_QUY_DAO_PC_PLC.md) → [QUY_DAO_S_CURVE_PLC.md](../PC_Code/docs/QUY_DAO_S_CURVE_PLC.md) |
| Muốn hiểu toán động học | [LY_THUYET_ROBOT_4DOF.md](../PC_Code/docs/LY_THUYET_ROBOT_4DOF.md) |
| Sửa/sinh lại chương trình PLC | [02 Lưu đồ PLC](02_LUU_DO_PLC_ST.md) → [CAU_TRUC_CODE_PLC.md](../Mitsubishi_Code/CAU_TRUC_CODE_PLC.md) mục 2a, 8 → [09 Cập nhật](09_CAP_NHAT_VA_CAN_CHINH.md) |
| Bật / tắt máy, vận hành mỗi ca | [07 Bật tắt máy](07_QUY_TRINH_BAT_TAT_MAY.md) → [05 Cách chạy](05_CACH_CHAY.md) mục C |
| Đấu dây, gán chân E-stop / cửa / alarm / spindle | [06 Bảng gán chân](06_BANG_GAN_CHAN_XY.md) → [Hardware/driver_para_set.md](../Hardware/driver_para_set.md) |
| Cài tham số driver / QD75 | [driver_para_set.md](../Hardware/driver_para_set.md) (PA05 = 10 000) → [QD75D4_Cau_Hinh.md](../Mitsubishi_Code/QD75D4_Cau_Hinh.md) → [Safety.md](../Safety.md) mục 8 |
| Đổi tham số / thăng bậc / cân chỉnh trên máy thật | [09 Cập nhật và cân chỉnh](09_CAP_NHAT_VA_CAN_CHINH.md) |
| Tra ký hiệu (D, M, X, Y, Pr, PA, Axis/J) | [08 Từ điển](08_TU_DIEN_KY_HIEU.md) |
| Đổi màu giao diện mô phỏng, bật hiển thị độ dài khâu | Mục [8](#8-mô-phỏng-khác) (bảng "Giao diện mô phỏng"), `PC_Code/gui/themes.py`, `PC_Code/gui/ik_overlay.py` |
| Mở phiên Claude Code mới và cho Claude hiểu hệ thống | [CLAUDE.md](../CLAUDE.md) (tự được nạp khi mở Claude ở thư mục dự án) |

---

## 1. Bộ tài liệu hướng dẫn này (`docs/`)

| File | Nội dung | Đọc khi |
|---|---|---|
| [00_MUC_LUC.md](00_MUC_LUC.md) | Mục lục (file này) | cần tìm tài liệu |
| [01_TONG_QUAN_HE_THONG.md](01_TONG_QUAN_HE_THONG.md) | Kiến trúc, phân công PC/PLC/QD75, ánh xạ khớp ↔ trục, luồng dữ liệu, bản đồ thiết bị, chỗ tài liệu cũ lỗi thời; **mục 6: ví dụ số thực một chuyển động PTP (xung từng đoạn, word D1000, địa chỉ QD75, tốc độ motor)** | đọc đầu tiên |
| [02_LUU_DO_PLC_ST.md](02_LUU_DO_PLC_ST.md) | Lưu đồ từng POU trong `Mitsubishi_Code/st/`, máy trạng thái D210/D325, giao thức lệnh, xử lý sự cố | đọc / sửa PLC |
| [03_LUU_DO_PC.md](03_LUU_DO_PC.md) | Module Python, planner, chia đoạn, giao thức `plc_job`, PLC giả, GUI | đọc / sửa code PC |
| [04_FAULT_THUONG_GAP.md](04_FAULT_THUONG_GAP.md) | Lỗi hay gặp khi chạy thật: triệu chứng → kiểm → fix (kết nối, từ chối lệnh, D210 = 9, driver, QD75, GX Works2) | có sự cố |
| [05_CACH_CHAY.md](05_CACH_CHAY.md) | Cách chạy mô phỏng (GUI, CLI, PLC giả, MATLAB) và chạy thật (từng bước, bậc B) | cần chạy |
| [06_BANG_GAN_CHAN_XY.md](06_BANG_GAN_CHAN_XY.md) | Bảng gán chân X/Y: QD75D4 (đã chắc) + **template điền** cho E-stop, cửa, alarm, servo-on, spindle, đèn tháp | đấu dây, điền `IO_MAP` |
| [07_QUY_TRINH_BAT_TAT_MAY.md](07_QUY_TRINH_BAT_TAT_MAY.md) | Kiểm tra trước khi cấp điện, trình tự bật, xác nhận gốc, dừng khẩn, tắt máy | mỗi ca vận hành |
| [08_TU_DIEN_KY_HIEU.md](08_TU_DIEN_KY_HIEU.md) | Từ điển: khớp/trục, Pr/Cd/Md, D/M/X/Y, tham số driver, bậc tốc độ, thuật ngữ | tra ký hiệu |
| [09_CAP_NHAT_VA_CAN_CHINH.md](09_CAP_NHAT_VA_CAN_CHINH.md) | Muốn đổi X thì sửa ở đâu; 3 cấp kiểm tra; danh sách việc đo/cân chỉnh trên máy thật; thăng bậc; mẫu sổ ghi chép; đề xuất cải tiến | sửa đổi hệ thống |
| [10_CAM_BAY_DA_BIET.md](10_CAM_BAY_DA_BIET.md) | Cạm bẫy đã biết, lệnh kiểm nhanh và kết quả đã chạy (tách từ `CLAUDE.md` 2026-11-27); định dạng `config.ini` | tránh lỗi lặp lại |
| [11_limit.md](11_limit.md) | **Tổng hợp mọi giới hạn** (PC / QD75 / driver / phần cứng) hiện hành, khoảng hở đã biết, việc phải đổi đồng thời khi đổi bậc. `[soft_limits]` hiện là bậc D ở PC (từ 2026-11-27 trả về B rồi đặt lại D); thiết bị được báo bậc D 2026-11-30; **mục 3a: ảnh GX Works2 Pr.8 / Pr.12 / Pr.13 / Pr.15 đã bậc D** (chưa kiểm hành vi trên máy); ảnh lưu ở `img/` | trước khi đổi giới hạn hoặc chạy thật |
| [direction.md](direction.md) | Đảo chiều quay một khớp (ví dụ J1 đi ngược): ba nơi đảo (PA14 / Rotation direction QD75 / `direction` trong `config.ini`), kiểm trước, kiểm sau (2026-11-30). Chưa chọn nơi đảo | khi một khớp đi sai chiều |
| [ga_dao.md](ga_dao.md) | Cụm 4 gá dao (STEP) ghép vào GUI mô phỏng, tọa độ 4 lỗ G1..G4, vùng đặt khả thi (IK), rủi ro | khi làm chu trình thay dao |
| [12_CAUTION_BAC_B_THIET_BI.md](12_CAUTION_BAC_B_THIET_BI.md) | **CAUTION:** PC đang bậc D; thiết bị đã bậc D (báo 2026-11-30, ảnh GX Works2 xác nhận Pr.8/12/13/15; chưa kiểm hành vi trên máy), nội dung bậc B giữ làm dự phòng; override cố định 0,25; mọi khoảng hở và quy trình khuyến nghị | trước khi chạy thật |
| [13_TEST_BAC_D.md](13_TEST_BAC_D.md) | Chuẩn bị test bậc D (2026-11-30): phần A kiểm ở PC / mô phỏng, phần B đưa thiết bị lên bậc D (điều kiện, mâu thuẫn J2 và `ACC1_MS`, bảng tham số QD75 / driver, trình tự thử). Chưa chạy trên máy | trước khi test bậc D |
| [14_NANG_OVERRIDE_SAU_TEST_D.md](14_NANG_OVERRIDE_SAU_TEST_D.md) | Việc cần làm trước khi nâng override trên 0,25 sau test bậc D (Pr.8 / Pr.25 / Pr.28, `ACC1_MS`, mô-men driver, nấc nâng, quãng dừng). Chưa chạy trên máy | trước khi nâng override |
| [15_LENH_TEST_BAC_D.md](15_LENH_TEST_BAC_D.md) | Bộ lệnh `ptp_list.py` test bậc D ở override 0,25 theo C6 (xem trước giả lập, rồi `--real --confirm-home`); mục 4 lệnh vào lỗ thay dao G1..G4 sau khi thiết bị lên bậc D; mục 5 **lệnh hủy trong CLI** (gõ `STOP` + Enter hoặc `Esc` sau `XAC NHAN`: dừng, chờ dừng hẳn, về home; đã thử PLC giả, chưa thử máy thật). Mục 6 **xem trước giả lập thay dao → camera → về home** (`PC_Code/tools/tool_camera_preview.py`, không có `--real`), mục 7 điều kiện trước khi chạy thật chuỗi đó. Xem trước giả lập đã chạy; chạy thật chưa | khi test bậc D |
| [../CLAUDE.md](../CLAUDE.md) | **Bản giới thiệu cho Claude Code**: hệ thống, trạng thái, quy tắc, đọc gì cho việc gì, cạm bẫy | mở phiên Claude mới |

**Mức tin cậy của bộ `docs/`** (đọc kỹ trước khi dựa vào):

| File | Mức tin cậy |
|---|---|
| 01, 02, 03 | Viết từ **đọc code** hiện tại; logic PLC đã được kiểm bằng PLC giả (`il_test.py` 29/29). Chưa biên dịch/chạy toàn bộ trên PLC thật |
| 04 Fault | Phần lớn là **dự đoán có căn cứ** từ code và tài liệu, chưa có sự cố thật nào được ghi lại. Mã identifier, lỗi 523, số hiệu PA/PC chưa kiểm trên thiết bị |
| 05 Cách chạy | Lệnh lấy từ code/hướng dẫn; chỉ `il_test.py` và `qd75_verify` đã chạy khi viết. Chạy thật: chỉ bài B1–B5 bậc B được ghi nhận là đã chạy (trong `LENH_CHAY_THAT.md`) |
| 06 Gán chân | Phần QD75D4 **chắc**; phần E-stop/cửa/alarm/spindle là **template, địa chỉ chưa điền** |
| 07 Bật tắt máy | **Đề xuất**, chưa ai chạy toàn bộ trên máy thật; phanh J2/J3 và servo-on chưa xác nhận |
| 08 Từ điển | Từ code và tài liệu; Md.44 và một số số hiệu Pr/PA ghi "chưa kiểm chứng" |
| 09 Cập nhật | Quy trình và danh sách việc; các ô trạng thái ☐ để bạn tick |
| Giao diện mô phỏng (mục 8: `themes.py`, `ik_overlay.py`) | Đã **chạy thử trên cửa sổ thật** bằng script riêng (đổi 7 bảng màu, bật/tắt lớp phủ độ dài khâu, ảnh chụp đã xem); **chưa thử kéo chuột thật** và các cửa sổ phụ. Việc gán nhóm động cơ / hộp số là **suy luận** từ kích thước và số ô lưới mesh, chưa có tài liệu xác nhận |
| CLAUDE.md | Cập nhật **mục 2 (trạng thái)** mỗi khi phần cứng/PLC thay đổi |

### Việc trong `Task_Mustdonext.txt` ↔ tài liệu

| Việc | Tài liệu / nơi liên quan | Tình trạng tài liệu |
|---|---|---|
| Các bước set up (viết đầy đủ) | [05](05_CACH_CHAY.md) mục A, C0; [06](06_BANG_GAN_CHAN_XY.md); [07](07_QUY_TRINH_BAT_TAT_MAY.md); [driver_para_set.md](../Hardware/driver_para_set.md); [CAU_TRUC_CODE_PLC.md](../Mitsubishi_Code/CAU_TRUC_CODE_PLC.md) mục 6 | Có; chờ điền bảng gán chân |
| Các bước run code | [05](05_CACH_CHAY.md) | Có |
| Fault thường gặp khi chạy real | [04](04_FAULT_THUONG_GAP.md) | Có (dự đoán, cần nhật ký sự cố nuôi thêm: [09](09_CAP_NHAT_VA_CAN_CHINH.md) mục 6.3) |
| Quy hoạch luồng dữ liệu điểm | [01](01_TONG_QUAN_HE_THONG.md) mục 3, [03](03_LUU_DO_PC.md), [QUY_HOACH_QUY_DAO_PC_PLC.md](../PC_Code/docs/QUY_HOACH_QUY_DAO_PC_PLC.md) | Có |
| Quy hoạch quỹ đạo + profile vận tốc, jerk | [PC_Code/docs/](../PC_Code/docs/) (S-curve, so sánh bậc, tốc độ mũi dao) | Có (đã làm trong code) |
| Quy hoạch rõ quy trình làm việc của robot | [Robot_Operation/Quy_Trinh_De_Xuat.md](../Robot_Operation/Quy_Trinh_De_Xuat.md), [PLANNING.md](../Robot_Operation/PLANNING.md) | Đề xuất; chưa khớp trạng thái code (xem mục "tài liệu cũ" cuối file) |
| Spindle: bật/tắt, chạy thế nào; check mũi, thay mũi; workspace cho khoan; thứ tự lỗ/đầu khoan | [06](06_BANG_GAN_CHAN_XY.md) mục C, [Safety.md](../Safety.md) 2.4, [QUY_HOACH_QUY_DAO_KY_DI_WORKSPACE.md](../PC_Code/docs/QUY_HOACH_QUY_DAO_KY_DI_WORKSPACE.md), `Quy_Trinh_De_Xuat.md` | **Chưa có tài liệu riêng**; thiết kế còn mở (driver BS52, thay tool) |
| Phôi 10 × 15 × 5 cm có vừa không; sơn vạch vùng làm việc | | **Chưa có tài liệu** (workspace: `QUY_HOACH_..._WORKSPACE.md` mục 2.5) |
| Sửa vật liệu mô phỏng, gắn động cơ cuối | [Hardware/robot_part.md](../Hardware/robot_part.md) mục 4 | Bảng khối lượng thật chưa điền |
| Tối ưu hóa code; xem lại code + safety | [09](09_CAP_NHAT_VA_CAN_CHINH.md) mục 7 | Danh sách đề xuất |

---

## 2. Gốc dự án

| File | Nội dung |
|---|---|
| [../README.md](../README.md) | Giới thiệu, bảng 4 thư mục code, lệnh chạy nhanh. Đường dẫn tới `KET_NOI_PLC_THAT.md` đã được sửa (file ở gốc dự án); có thêm dòng trỏ tới `CLAUDE.md` và mục lục này. |
| [../KET_NOI_PLC_THAT.md](../KET_NOI_PLC_THAT.md) | **Nối code PC với PLC thật**: việc phía PLC (nạp ST, Pr.20, Ethernet, đầu vào an toàn), phía PC, trình tự thử không nhảy bước, bảng điểm chưa chắc, giả lập không chứng minh gì. *Đã sửa liên kết tương đối (trước đó dùng `../` sai vị trí) và đổi lệnh mục 2, 3 từ `plc_job --demo ptp --real` sang `ptp_list.py --joints`: xem [04](04_FAULT_THUONG_GAP.md) mục 6.4* |
| [../Safety.md](../Safety.md) | **An toàn vận hành**: các lớp bảo vệ, bảng mối nguy, giới hạn tốc độ/hành trình, mục 8 = cài đặt theo bậc A/B/C/D (Pr.8, mô-men driver, AL.52, homing, trình tự thử) |
| [../Task_Mustdonext.txt](../Task_Mustdonext.txt) | Danh sách việc cần làm / đã xong (không phải md). Bảng ánh xạ việc ↔ tài liệu ở mục 1 |
| [../CLAUDE.md](../CLAUDE.md) | Giới thiệu cho Claude Code (xem mục 1) |
| `../PC_Code/config.ini`, `../PC_Code/run.bat`, `../PC_Code/requirements.txt` | Cấu hình tập trung, khởi chạy GUI, thư viện (không phải md; giải thích ở [05](05_CACH_CHAY.md) mục A). **`config.ini` có chú thích tiếng Việt có dấu, tự giải thích**: quy ước định dạng ở đầu file (UTF-8 không BOM, chỉ dùng `;`), ý nghĩa `override_max`, `q34_min_deg`, `z_min_mm`, `back_margin_mm`, bảng bậc A–D (hai thứ tự khớp / trục QD75) và từ điển tham số QD75 (Pr.xx) / driver (PAxx...) ở cuối `[drive]`. Bản gốc trước khi sửa chú thích: `../_backup/config.ini.2026-11-27.bak` |

## 3. Phần cứng – `Hardware/`

| File | Nội dung | Đọc khi |
|---|---|---|
| [../Hardware/Hardware_Design.md](../Hardware/Hardware_Design.md) | Hệ động cơ, khớp, tỉ số, driver, hệ điều khiển (ngắn) | muốn biết thiết bị |
| [../Hardware/Truyen_Dong_QD75_Driver_HopSo.md](../Hardware/Truyen_Dong_QD75_Driver_HopSo.md) | Chuỗi QD75 → driver → motor → hộp số: quy đổi xung/tốc độ/góc, tham số QD75 đề xuất, mô-men khớp | đổi xung ↔ góc, đặt Pr.xx |
| [../Hardware/driver_para_set.md](../Hardware/driver_para_set.md) | Cài tham số driver MR-JE-40A ×3, MR-J3-10A ×1 (PA05, PA11/12, AL.52 = PC43 ở MR-JE / PC01 ở MR-J3, PB03; thêm bảng tham số J1 đọc 2026-11-30), tín hiệu SON/EM/LSP, JOG chậm | cài driver, motor không chạy |
| [../Hardware/robot_part.md](../Hardware/robot_part.md) | Tên và vị trí từng part, bảng vật liệu/khối lượng cần điền | thống nhất tên part, điền khối lượng |
| `../Hardware/robot_part/khoi_luong.json`, `parts.json` | Dữ liệu part (sinh bởi `tools/bang_khoi_luong.py`, `ve_hinh_part.py`) | |
| `../Hardware/robot_part/hinh_*.png` | Ảnh render các part | |
| `../Hardware/System_Diagram/Thuan_Man_CNCRobot.drawio` (+ `.png`) | Sơ đồ hệ thống (drawio) | xem sơ đồ khối phần cứng |
| `../Hardware/Hardware_Configuration/*.png` | Ảnh chụp cấu hình QD75D4 (`Config_QD75D4*.png`) và driver (`Servo_Config_Driver.png`) | đối chiếu tham số thật |
| `../Hardware/Device_Img/*` | Ảnh thiết bị (robot, spindle BS52, cảm biến PM-L25, CB Chint C10) | |

## 4. PLC – `Mitsubishi_Code/`

| File | Nội dung | Đọc khi |
|---|---|---|
| [../Mitsubishi_Code/CAU_TRUC_CODE_PLC.md](../Mitsubishi_Code/CAU_TRUC_CODE_PLC.md) | **Tài liệu gốc của PLC V2**: kiến trúc, bản đồ thiết bị, giao thức lệnh, hướng dẫn GX Works2, danh sách việc, điều chưa chắc. *Đã cập nhật mục 2, 2a, 3, 6 cho khớp bản ST (không timer, M101 chưa dùng, bỏ `plc_job --demo --real`)*; lưu đồ chi tiết ở [02](02_LUU_DO_PLC_ST.md) | nạp PLC, tra bản đồ M/D |
| [../Mitsubishi_Code/QD75D4_Cau_Hinh.md](../Mitsubishi_Code/QD75D4_Cau_Hinh.md) | Cấu hình QD75D4, kiểm chứng identifier và xung, các bước kiểm trên thiết bị. *Nhắc `tools/qd75_live_compare.py` (đã ở `_trash/`)* | cài QD75, kiểm xung |
| `../Mitsubishi_Code/st/01..07_P_*.st` | Chương trình ST **đang dùng** (sinh tự động, đừng sửa tay) | dán vào GX Works2 |
| `../Mitsubishi_Code/ladder/01..07_P_*.txt` | Bản Instruction List (tham khảo; Structured project không dán được) | |
| `../Mitsubishi_Code/ladder/chu_thich/*.txt` | Như trên, kèm chú thích từng lệnh | đọc hiểu logic ladder |
| `../Mitsubishi_Code/gen_plc.py` | Bộ sinh ladder + ST từ `Shared/qd75_defs.py`, có lint | đổi logic/địa chỉ PLC |
| `../Mitsubishi_Code/ThuanMan_RobotCNC.gxw` | Project GX Works2 | mở trong GX Works2 |
| `../Mitsubishi_Code/Demo_Code/demo1..3.png` | Ảnh chụp demo ladder cũ | |
| `../Shared/qd75_defs.py` | **Nguồn duy nhất** bảng thiết bị D/M/X/Y, mã lệnh, mã lỗi, identifier | tra thiết bị |

## 5. PC – `PC_Code/docs/` (lý thuyết và phân tích)

| File | Nội dung | Đọc khi |
|---|---|---|
| [../PC_Code/docs/LY_THUYET_ROBOT_4DOF.md](../PC_Code/docs/LY_THUYET_ROBOT_4DOF.md) | Động học thuận/nghịch RRRR + spindle, góc thực vs góc DH, ví dụ số, lỗi hay gặp | hiểu `kinematics.py` |
| [../PC_Code/docs/GIOI_HAN_GOC_KHOP.md](../PC_Code/docs/GIOI_HAN_GOC_KHOP.md) | Giới hạn góc khớp chống va chạm cơ khí (J1..J4, ràng buộc q3–q4, đế/bàn), ba lớp bảo vệ | đặt giới hạn mềm |
| [../PC_Code/docs/QUY_HOACH_QUY_DAO_KY_DI_WORKSPACE.md](../PC_Code/docs/QUY_HOACH_QUY_DAO_KY_DI_WORKSPACE.md) | Workspace, điểm kỳ dị, quy hoạch quỹ đạo, hạn chế do sức nặng spindle | chọn vị trí phôi, lỗ khoan |
| [../PC_Code/docs/QUY_HOACH_QUY_DAO_PC_PLC.md](../PC_Code/docs/QUY_HOACH_QUY_DAO_PC_PLC.md) | So sánh profile, kết luận chọn bậc 7, **pipeline 10 bước PC → PLC cho mỗi chuyển động**, chu kỳ khoan 2 lỗ | hiểu luồng quỹ đạo |
| [../PC_Code/docs/QUY_DAO_S_CURVE_PLC.md](../PC_Code/docs/QUY_DAO_S_CURVE_PLC.md) | Lý thuyết S-curve, giới hạn jerk, chọn giới hạn từng khớp | chỉnh `[motion_limits]` |
| [../PC_Code/docs/SO_SANH_BAC_QUY_DAO.md](../PC_Code/docs/SO_SANH_BAC_QUY_DAO.md) | So sánh bậc đa thức 3/5/7 và S-curve, mô hình rung | chọn profile |
| [../PC_Code/docs/TOC_DO_EEF_THEO_PROFILE.md](../PC_Code/docs/TOC_DO_EEF_THEO_PROFILE.md) | Tốc độ mũi dao theo profile, giới hạn tốc độ PTP | đặt `ptp_tool_v_mm_s` |
| `../PC_Code/docs/*/ket_qua.json`, `*/hinh_*.png` | Số liệu và hình minh hoạ các tài liệu trên (sinh bởi `PC_Code/tools/ve_hinh_*.py`, `phan_tich_quy_hoach.py`, `joint_limits_check.py`) | tái tạo hình |

## 6. PC – giao tiếp PLC – `PC_Code/plc_link/`

| File | Nội dung | Đọc khi |
|---|---|---|
| [../PC_Code/plc_link/LENH_CHAY_THAT.md](../PC_Code/plc_link/LENH_CHAY_THAT.md) | Lệnh chạy thật đã đạt ở bậc B (B1–B5; trái tim mới ở mô phỏng), điều kiện trước/trong khi chạy | chạy robot thật |
| `../PC_Code/plc_link/preview_io.py` | (code, thêm 2026-11-27) Đọc / ghi file tạm "quỹ đạo xem trước" giữa `ptp_list.py` và tab XEM TRƯỚC của GUI. Mô tả: [05](05_CACH_CHAY.md) mục C4 | hiểu tab xem trước |
| `../PC_Code/plc_link/plc_job.py`, `ptp_list.py` | (code, sửa 2026-11-30) Thêm lệnh hủy khi chạy thật: `Cancelled`, `Link.cancel`, `Link.settle`, `Link.go_home` (plc_job); `start_cancel_watch`, nhánh `except pj.Cancelled` (ptp_list). Mô tả: [15](15_LENH_TEST_BAC_D.md) mục 5 | hiểu / sửa lệnh hủy |
| `../PC_Code/tools/tool_camera_preview.py` | (code, thêm 2026-11-30) Chuỗi thay dao → kiểm camera → về home: mặc định **giả lập**, có `--real --confirm-home` (chưa chạy thật; XEM TRƯỚC + XAC NHAN + STOP/Esc). Bỏ `[generation_limits]` chỉ ở đoạn camera, so xung với Pr.12/13 bậc D. Mô tả: [15](15_LENH_TEST_BAC_D.md) mục 6, 8 | (**LỖI THỜI + bị khoá 2026-12-01**, camera đổi, xem [ga_dao.md](ga_dao.md) 6g) xem trước chuỗi thay dao + camera |
| [../PC_Code/plc_link/PLC_Device_Map.md](../PC_Code/plc_link/PLC_Device_Map.md) | Bản đồ thiết bị rút gọn (chạy tay 4 trục, quỹ đạo) | tra D/M nhanh |
| [../PC_Code/plc_link/PLC_Python_Communication_Guide.md](../PC_Code/plc_link/PLC_Python_Communication_Guide.md) | (Tiếng Anh) Cài MC protocol: Ethernet PLC, Open Setting, IP PC, `plc_comm.py`, troubleshooting | **đầu tiên khi nối mạng** |
| [../PC_Code/plc_link/PLC_CLI_Guide.md](../PC_Code/plc_link/PLC_CLI_Guide.md) | (Tiếng Anh) `plc_cli.py`: theo dõi và lệnh `go_pos`, `reset` (đường cũ 1 trục) | theo dõi nhanh trục 1 |

## 7. Vận hành / quy trình – `Robot_Operation/`

| File | Nội dung | Đọc khi |
|---|---|---|
| [../Robot_Operation/PLANNING.md](../Robot_Operation/PLANNING.md) | Kế hoạch triển khai 8 giai đoạn, máy trạng thái PLC tối thiểu, kiểm thử, rủi ro, thay tool, việc tuần này | lập kế hoạch dự án |
| [../Robot_Operation/Quy_Trinh_De_Xuat.md](../Robot_Operation/Quy_Trinh_De_Xuat.md) | Quy trình vận hành đề xuất: khởi động, camera, HMI, thay tool, check tool, khoan, kết thúc | thiết kế quy trình làm việc |
| `../Robot_Operation/Planning_Diagram.png`, `Robot_Operation.drawio` | Sơ đồ quy trình | |

## 8. Mô phỏng khác

| File | Nội dung |
|---|---|
| [../Matlab_Simulation/README.md](../Matlab_Simulation/README.md) | Simscape Multibody: chỉ kiểm chứng động học (`run_simulation`); động lực học tách riêng `run_dynamics`; xuất lại dữ liệu bằng `export_from_python.py` |
| `../PLC_Simulation/*.py` | PLC giả (`fake_plc`, `il_sim`, `st_sim`, `qd75_sim`) và kiểm thử `il_test.py` (29 kiểm tra) – mô tả trong [03](03_LUU_DO_PC.md) mục 6 |
| `../PC_Code/legacy_matplotlib/` | Bản mô phỏng 5-DOF cũ (matplotlib, `config.ini`, `sim_pose.png`) – **không dùng nữa** |

### Giao diện mô phỏng (`PC_Code/gui/`): tùy chọn hiển thị và bảng màu

Chỉ đổi **hiển thị**; không động tới `robot/`, `config.ini`, `assets/` hay PLC. Mã chú thích không dấu (quy ước dự án), chuỗi giao diện có dấu.

| File | Nội dung |
|---|---|
| [`../PC_Code/gui/ik_overlay.py`](../PC_Code/gui/ik_overlay.py) | Lớp phủ **độ dài các khâu** (d1, a1, d2, a2, a3, d_tool), vẽ từ `robot.frames(q)` nên khớp bảng DH; d2 có mũi tên `+z1` và ghi "ngược +z1". Bật bằng ô tích **"Hiển thị độ dài các khâu"** ở nhóm "Hiển thị / thao tác". **Mặc định tắt, không lưu**; khi bật thì các khâu robot được làm mờ (opacity ≤ 0,3), tắt thì khôi phục. Mỗi lần cập nhật chỉ sửa điểm tại chỗ (cả vị trí nhãn). Mỗi độ dài một màu **không trùng** đỏ / xanh lá / xanh dương của hệ trục khớp (d1 navy, a1 magenta, d2 đen, a2 cam, a3 teal, d_tool tím), chữ nhãn cùng màu đường. Hệ trục khớp (`main_window._axes_arrows`) vẽ bằng **mũi tên mảnh** X đỏ, Y xanh lá, Z xanh dương, kèm nhãn **x / y / z** ở đầu mũi tên (di chuyển theo khung). Hai ô tích độc lập: **"Hệ trục khớp"** (đế + J1..J4, khung 0..4) và **"Hệ trục EEF (mũi dụng cụ)"** (khung 5); bỏ ô đầu để chỉ còn hệ trục EEF. Bản đầu từng có thêm phần "quy trình tính nghiệm IK", **đã gỡ theo yêu cầu** |
| [`../PC_Code/gui/themes.py`](../PC_Code/gui/themes.py) | **7 bảng màu** (0 Gốc/CAD, 1 Trắng & Cam, **2 Xanh thép = mặc định**, 3 Tối, 4 Teal, 5 Vàng–Đen, 6 Graphite & Tím) cho robot, mặt bàn, lưới, nền chuyển sắc, chữ. Chọn ở ô **"Màu:"** (nhóm "Hiển thị / thao tác"); lựa chọn được nhớ qua `QSettings` (khóa `theme`). Mỗi bảng có màu riêng cho **động cơ** và **hộp số** |
| `../PC_Code/gui/main_window.py` | Móc nối: ô tích + ô chọn màu, gọi `split_parts()` sau khi tính `FloorCheck`, gọi `apply_theme()`, và `ikviz.update()` trong `apply()`. **Bố cục mới (2026-11-27):** bảng phải chia **3 tab**: **MÔ PHỎNG 3D** (FK / IK / hiển thị / giới hạn), **PLC / THỰC TẾ** (khu ① mô phỏng PLC giả lập tách riêng khu ② kết nối PLC thật chỉ đọc; thanh trạng thái có nhãn xanh "MÔ PHỎNG" / đỏ "PLC THẬT") và **XEM TRƯỚC** (xem quỹ đạo `ptp_list.py` sắp chạy trước khi gõ XAC NHAN, xem [05](05_CACH_CHAY.md) C4). **Màu khối workspace** (ô "Giới hạn / workspace", `main_window.show_workspace`) đổi 2026-11-27 sang chàm `#6366f1` / xanh ngọc `#14b8a6` / hồng san hô `#f43f5e` (cũ: xanh dương / xanh lá / cam); chưa thấy tài liệu nào ghi màu cũ. Khung 3D mặc định nhìn từ **mặt trái** robot, chếch nhẹ; click khối lập phương cũng đưa robot về giữa khung. Chuột mặc định = xoay / zoom (khung 3D xoay quanh robot, hình chiếu dịch bằng chuột trái / giữa, tâm bị chặn trong vùng quanh robot). Mặc định chỉ hiện hệ trục EEF (ô "Hệ trục các khớp" tắt; trục x, y, z của mặt bàn luôn hiện). Hình chiếu bỏ số chia, mỗi khung chỉ 2 trục trong mặt phẳng. Đã gỡ nút "Tư thế CAD", "Demo vòng tròn" và ô chọn PLC List/ladder (`main.py` không còn `--variant`). Kéo thanh chia thu nhỏ: chữ thu nhỏ tới 70 %, nhỏ hơn nữa thì có thanh cuộn ngang. **Chưa thử kéo chuột thật** (chỉ kiểm bằng gọi hàm + ảnh chụp) |
| [`../PC_Code/gui/preview.py`](../PC_Code/gui/preview.py) | Tab **XEM TRƯỚC** (thêm 2026-11-27): poll file tạm từ `preview_io` mỗi 0,5 s, vẽ cả đường đi mũi dao bằng actor riêng (`prev_path`, `prev_start`, `prev_end`, không dùng vết `trail`), phát / kéo thanh trượt, liệt kê điểm bị bỏ qua, cảnh báo nếu bậc B mà giới hạn mềm > ±45°. Chỉ đọc, không nối PLC. `pulse_sim.py` dừng tab này khi phát / theo dõi bên tab PLC. **Chưa thử với `--real` thật** (đã thử bằng `--preview` giả lập + cửa sổ GUI thật) |
| [`../PC_Code/robot/camera_check.py`](../PC_Code/robot/camera_check.py) | **Camera kiểm mũi khoan (cập nhật 2026-11-30, số đo thực tế):** cột nhôm **20×20×676 mm**; trụ nhựa nằm ngang **20×20, dài 150 mm** tính từ mặt bên cột, hướng **60°** so với trục X; webcam Rapoo C260 **77 × 48,7 × 45 mm** (dọc trụ × ngang × cao). Tâm camera cách trục cột **150 mm dọc trụ nhựa** (`head_along = 65`) và lệch ngang **35 mm** (`head_off`, về phía +n) so với trục trụ nhựa, cao ngang tâm trụ nhựa (z = 666 mm); thân camera nhô ra khỏi đầu trụ ≈ 28 mm. **Đế cột tự tính** để tâm camera trùng tâm vùng nhìn (350, −350): đế ≈ (305,4; −497,4) (trước là (275; −480)); `config.ini [camera] foot_x_mm / foot_y_mm` nếu có thì ưu tiên. Có khối nối `cam_link` (trục trụ nhựa → tâm camera). Hàm `dim_segments()` cho các đoạn kích thước: trụ nhôm → trụ nhựa dọc thanh (150 mm), tâm camera → trụ nhựa ngang (35 mm), chiều cao cột (676 mm), tia tâm camera xuống mặt bàn (666 mm). Kích thước tiết diện và webcam do người dùng cung cấp; khối nối là mô hình hộp xấp xỉ |
| [`../PC_Code/gui/operate.py`](../PC_Code/gui/operate.py) | Tab **④ VẬN HÀNH** (mô phỏng thay dao Gx → Gy và / hoặc kiểm camera). **2026-12-01:** camera nay ở (600, 0), cột 350, nghiêng 50°, kiểm tại 4 điểm dừng, có ô "Giả lập lỗi" (xem [ga_dao.md](ga_dao.md) 6g; các mô tả "trụ tím" bên dưới là bố trí cũ). Ô tích **"Hiển thị kích thước camera (cột, tia xuống bàn, tới gá)"** nằm ở tab này (mặc định tắt): vẽ các đoạn kích thước nổi phía trên đầu tay, kèm đường gióng và chấm tròn ở hai đầu, chỉ ở khung 3D; hàm vẽ `main_window._add_camera_dims` / `set_cam_dims`. **Chưa thử mở GUI thật sau lần sửa này** (đã kiểm số bằng Python) |

**Tách động cơ / hộp số:** trong CAD, động cơ và hộp số **nằm chung mesh với khâu** (không có part riêng). `split_parts()` tách lúc nạp theo thành phần liên thông, nhận dạng bằng *(tên part, số ô lưới)* trong bảng `SPLIT_RULES` đầu `themes.py` (vỏ hộp số J1 dính tấm đế nên tách thêm theo vùng bán kính 62 mm trên mặt đế, `ZONE_RULES`). Actor mới tên `TEN#motor` / `TEN#gear`. **Nếu đổi file STEP hoặc mesh sinh lại, số ô lưới đổi → phải kiểm tra lại `SPLIT_RULES`.** Không sửa được `assets/cad_report.json` để đổi màu (mỗi part một màu cố định, file sinh tự động).

## 9. CAD – `CAD_Design/`

Các file SolidWorks (`*.SLDPRT`, `*.SLDASM`) và STEP của từng khâu; `ROBOT_3.STEP` là lắp ráp dùng trong mô phỏng từ 2026-12-01 (đặt ở `[cad_model] step_file` của `config.ini`; khác ROBOT_2 ở chỗ khâu cuối có gắn đủ động cơ `Motor_100w_separate`, gắn vào LINK3). Chỉ đổi mesh và `cad_pose_deg`; **tham số DH giữ nguyên bản cũ** (DH đo từ ROBOT_3 lệch ≤ 0,46 mm) nên FK/IK/xung PLC không đổi. Mesh trong khung khâu lệch ≤ ~0,4 mm so với bản cũ. Sao lưu bản cũ: `_backup/robot2_truoc_khi_doi_robot3_2026-12-01/` (config.ini, cad_report.json, meshes). Vùng làm việc khoan (gá hình chữ nhật 460 × 110 mm = 506 cm², cao 100 mm, y dương; chỉ để vẽ, kèm vành khuyên tầm với): [vung_lam_viec.md](vung_lam_viec.md), mục `[work_area]`; đã nới q3 min −60 và q4 max 120 (xem [11_limit.md](11_limit.md)). Tab VẬN HÀNH có ô "Hiển thị tầm nhìn camera" (mặc định tắt; chóp FOV + trục quang).

## 10. Đã loại bỏ – `_trash/` (không đọc để làm theo)

`md_cu/` (bản cũ của `CAU_TRUC_CODE_PLC`, `PLANNING`, `PLC_Device_Map`, `QD75D4_Cau_Hinh`, `QUY_DAO_S_CURVE_PLC`, `QUY_HOACH_QUY_DAO_PC_PLC`, `Safety`, `SO_SANH_BAC_QUY_DAO`, `Truyen_Dong_QD75_Driver_HopSo`), cùng `gen_ladder.py`, `PLC_Trajectory_Ladder.txt`, `QD75_4Truc_Ladder.txt` và `qd75_live_compare.py` (công cụ so sánh Md.20 với xung giả lập; vài tài liệu còn nhắc tới).

---

## Những điểm cần biết khi đọc tài liệu cũ

| Vấn đề | Hướng xử lý |
|---|---|
| (Đã sửa) `CAU_TRUC_CODE_PLC.md` từng mô tả timer T10–T12 / `DMOV` / `BMOV` | Đã cập nhật; nếu còn sót, [02](02_LUU_DO_PLC_ST.md) là chuẩn |
| (Đã sửa) `README.md` liên kết `Robot_Operation/KET_NOI_PLC_THAT.md` sai chỗ (file ở gốc) | Đã trỏ đúng; trước đây tôi ghi nhầm là file không tồn tại |
| (Đã sửa) `KET_NOI_PLC_THAT.md` mục 2, 3 từng khuyên `plc_job.py --demo ptp --real` | Demo đi J1 = 60° > ±44° của bậc B; đã đổi sang `ptp_list.py --joints` ([05](05_CACH_CHAY.md) C4) |
| Nhiều tài liệu nhắc `tools/qd75_live_compare.py` | File ở `_trash/`, chưa có công cụ thay |
| Từng có mâu thuẫn PA05 và PA06/PA07 giữa `driver_para_set.md` và `Safety.md` / `Truyen_Dong...` | **Đã chốt: PA05 = 10 000** (PA06/PA07 chỉ dự phòng), xem `driver_para_set.md` mục 2 |
| `Safety.md` mục 8.0 ghi mức AL.52 đề xuất ban đầu 0,5 vòng | Dùng giá trị theo bậc ở 8.5.2 |
| Hai file hướng dẫn `plc_link` bằng tiếng Anh nói về giao tiếp 1 trục (D100/M20) | Vẫn đúng cho kết nối mạng; chạy 4 trục dùng giao thức D320 ([03](03_LUU_DO_PC.md) mục 7) |

## Giữ mục lục này đúng

Khi thêm hoặc đổi tài liệu: (1) thêm/sửa dòng tương ứng ở mục 1–10; (2) cập nhật bảng "Mức tin cậy" và ánh xạ `Task_Mustdonext`; (3) chạy kiểm tra liên kết (không có liên kết hỏng); (4) cập nhật mục 2 của [CLAUDE.md](../CLAUDE.md) nếu trạng thái hệ thống đổi. Danh sách file `.md` hiện có trong dự án (ngoài `_trash/`): 10 file `docs/`, `README.md`, `Safety.md`, `KET_NOI_PLC_THAT.md`, `CLAUDE.md`, 4 file `Hardware/`, 2 file `Mitsubishi_Code/`, 7 file `PC_Code/docs/`, 4 file `PC_Code/plc_link/`, 2 file `Robot_Operation/`, 1 file `Matlab_Simulation/`.
