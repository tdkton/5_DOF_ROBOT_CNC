# Tổng quan đề tài (dùng để viết CV / hồ sơ)

> File này dành cho một Claude (hoặc người) ở thư mục khác cần viết CV, mô tả dự án, báo cáo về đề tài này.
> Nguồn: `CLAUDE.md` (cập nhật đến 2026-12-04). Chi tiết gốc nằm ở đường dẫn tuyệt đối ở mục 9.
> Nguyên tắc: **chỉ viết những gì ở mục 4 ghi "đã làm"**. Mục 5 là việc chưa làm / chưa kiểm, không được viết thành đã hoàn thành.

## 1. Tên đề tài

**Thiết kế, mô phỏng và điều khiển robot khoan CNC 4 bậc tự do (PC Python + PLC Mitsubishi Q10UDEH + QD75D4)**

Tình trạng do tác giả khai báo: **hoàn thành** (phạm vi chính xác xem mục 4 và 5).

## 2. Mô tả hệ thống

- Robot khoan **4 bậc tự do** (J1..J4). **Spindle BS52 chạy riêng, không phải khớp, không có q5.**
- Luồng điều khiển: PC (Python) lập quỹ đạo, chia đoạn ~50 ms theo xung (tối đa 590 đoạn) → PLC **Q10UDEH** (MC protocol, Ethernet, 7 chương trình ST) → module vị trí **QD75D4** → 4 servo driver (J1–J3: MR-JE-40A; J4: MR-J3-10A) → hộp số giảm tốc 1:120 / 100 / 100 / 20.
- Ánh xạ khớp ↔ trục QD75: Axis1 = J2, Axis2 = J1, Axis3 = J4, Axis4 = J3 (PC giữ thứ tự khớp, chỉ đổi sang thứ tự trục khi ghi/đọc PLC).
- Chu kỳ khoan: PTP trên lỗ → hạ → ăn dao từng nhát → rút. Profile septic; S-curve cho ăn dao.
- Cơ khí: chi tiết nhôm gia công CNC, thân LINK3 / LINK4 / partlink4 in 3D; J2/J3 dùng HG-KR43 + SHF-20, J4 hộp số góc vuông (theo bộ nhớ dự án; chưa đối chiếu lại với CAD).
- Môi trường: Windows 11, Python (venv), Git (repo `https://github.com/tdkton/ThuanMan_RobotCNC`).

## 3. Công nghệ

Python (mô phỏng 3D, GUI, quỹ đạo, giao tiếp MC), PLC Mitsubishi Q-series lập trình ST (GX Works2), QD75D4, servo MR-JE-40A / MR-J3-10A, MC protocol, SolidWorks (CAD, STEP), MATLAB/Simscape (kiểm động học), Git.

## 4. Những gì đã làm (được phép viết là hoàn thành)

| Hạng mục | Mức độ | Bằng chứng trong repo |
|---|---|---|
| Động học thuận/nghịch (FK/IK) 4 khớp | Chạy ngoại tuyến (mô phỏng PC) | `PC_Code/robot/` |
| Lập quỹ đạo PTP septic, S-curve ăn dao, chia đoạn theo xung | Chạy ngoại tuyến | `planner.py`, `trajectory.py`, `plc_link/qd75_trajectory.py` |
| Mô phỏng 3D + GUI (7 bảng màu, hiển thị độ dài khâu) | Chạy ngoại tuyến | `PC_Code/gui/` |
| Kiểm giới hạn: soft limit, vùng làm việc, khoảng cách mesh ≥ 20 mm, `z_min`, reach | Đã kiểm trên mô phỏng PC | `config.ini`, `docs/11_limit.md`, `docs/vung_lam_viec.md` |
| 7 chương trình PLC bằng ST (sinh tự động từ `gen_plc.py`) | **29/29 test đạt trên PLC giả lập**; biên dịch GX Works2 mới thử một phần | `Mitsubishi_Code/`, `PLC_Simulation/il_test.py` |
| Cấu hình QD75D4 + servo (Pr.8/12/13/15, hướng quay, PA05...) | Đã cấu hình; ảnh GX Works2 xác nhận tham số bậc D | `docs/img/`, `docs/11_limit.md` |
| Chạy thật trên máy | **Đạt bậc B, override ≤ 0,25** (`ptp_list.py --real --confirm-home`, bài B1–B5), soft limit ±44° | `docs/05`, `docs/12` |
| Giao tiếp PC–PLC qua MC protocol (192.168.250.52:5010) | Đã dùng khi chạy thật bậc B | `PC_Code/plc_link/` |
| Tab XEM TRƯỚC quỹ đạo trước khi xác nhận chạy thật; lệnh hủy `STOP`/`Esc` trong CLI | Chạy giả lập (hủy chỉ thử với PLC giả) | `docs/05` C4, `docs/15` |
| Tab VẬN HÀNH: mô phỏng thay dao Gx→Gy, gá dao 4 vị trí, 2 camera giả lập kiểm trạng thái, có giả lập lỗi | Chạy giả lập (camera và xử lý ảnh thật chưa có) | `gui/operate.py`, `robot/camera_check.py`, `docs/ga_dao.md` |
| Vùng khoan bán khuyên r 345…495, y ≥ 200 (1353 cm²) | Kiểm trên mô phỏng PC: 0/495 điểm lỗi | `docs/vung_lam_viec.md` |
| Thiết kế cơ khí 3D (SolidWorks, STEP) | Có file CAD | `CAD_Design/` |
| Bộ tài liệu kỹ thuật (docs 00–15, quy trình bật/tắt máy, fault thường gặp, bảng gán chân) | Có | `docs/` |

Số liệu có thể trích: 4 DOF; 7 chương trình ST; 29/29 test PLC giả lập; ≤ 590 đoạn × ~50 ms; hộp số 1:120/100/100/20; vùng khoan 1353 cm²; 13 bước thay dao G1→G3 ≈ 66 s (mô phỏng).

## 5. Chưa làm / chưa kiểm (KHÔNG viết thành đã hoàn thành)

- Chạy thật ở **bậc D** (thiết bị báo đã chuyển bậc D, ảnh GX Works2 xác nhận tham số, nhưng **chưa kiểm hành vi trên máy**; lần chạy thật bậc D dừng ở bước xác nhận). Bậc C chưa làm.
- Chân an toàn thật (`IO_MAP` rỗng), servo-on, đèn tháp, điều khiển spindle, homing OPR (tạm thời người vận hành xác nhận gốc), phanh J2/J3.
- Camera thật và xử lý ảnh: chỉ có mô phỏng. FOV camera 60°×45° là giả định.
- Biên dịch GX Works2 mới thử một phần; mã identifier, Pr.20 = 1 / lỗi 523, địa chỉ Md.44, cú pháp ST chưa kiểm trên thiết bị.
- Rủi ro mở: J4 là MR-J3-10A hay 10B; HG-KR có hợp MR-JE không.
- Tab XEM TRƯỚC chưa thử với `--real` thật; tab VẬN HÀNH chưa mở GUI thật.

## 6. Cách diễn đạt trung thực khuyên dùng

- Nên viết: "Hoàn thành thiết kế, mô phỏng và phần mềm điều khiển; kiểm chứng logic PLC bằng giả lập (29/29 test); đã chạy thử trên thiết bị thật ở chế độ tốc độ thấp (override ≤ 25%)."
- Không nên viết: "vận hành đầy đủ / nghiệm thu trên máy thật", "tích hợp camera thực", "đã có hệ thống an toàn hoàn chỉnh", "điều khiển spindle".
- Khi không chắc một con số hay tính năng, **ghi "chưa có thông tin"**, đừng suy diễn (quy tắc 6 của `CLAUDE.md`: không bịa mã lỗi, số hiệu Pr/PA/PC, địa chỉ chân).

## 7. Mẫu mô tả CV (có thể chỉnh)

**Ngắn:** Thiết kế và điều khiển robot khoan CNC 4 bậc tự do: lập quỹ đạo và mô phỏng 3D bằng Python, điều khiển 4 servo Mitsubishi qua PLC Q10UDEH + QD75D4 (MC protocol); kiểm thử logic PLC 29/29 trên giả lập và chạy thử trên máy thật ở tốc độ thấp.

**Gạch đầu dòng:**
- Xây dựng động học thuận/nghịch, lập quỹ đạo PTP (septic) và S-curve ăn dao cho chu kỳ khoan.
- Phát triển phần mềm mô phỏng 3D + GUI, kiểm giới hạn khớp, vùng làm việc, khoảng cách mesh.
- Lập trình PLC Q10UDEH (7 chương trình ST), điều khiển 4 trục qua QD75D4; kiểm thử bằng bộ giả lập PLC.
- Cấu hình QD75D4 và servo driver (giới hạn mềm, tốc độ, hướng quay, ánh xạ khớp–trục).
- Xây dựng quy trình chạy an toàn: xác nhận gốc, xem trước quỹ đạo, giới hạn override, lệnh hủy.
- Mô phỏng quy trình thay dao tự động với camera kiểm tra (giả lập).

## 8. Việc người đọc nên làm trước khi viết

1. Đọc mục 4 và 5 ở trên, đó là ranh giới giữa "đã làm" và "chưa làm".
2. Cần số liệu hoặc ngữ cảnh sâu hơn thì đọc các file ở mục 9. Tra theo tiêu đề bằng Grep (docs/01 dài ~96 KB).
3. Nếu file nguồn và file này mâu thuẫn thì **tin file nguồn** và báo lại cho tác giả.

## 9. Đường dẫn nguồn (tuyệt đối)

Gốc dự án: `d:\Desktop\ThuanMan_RobotCNC`

| Cần biết | File |
|---|---|
| Trạng thái mới nhất, quy tắc, cạm bẫy | `d:\Desktop\ThuanMan_RobotCNC\CLAUDE.md` |
| Mục lục tài liệu | `d:\Desktop\ThuanMan_RobotCNC\docs\00_MUC_LUC.md` |
| Tổng quan hệ thống | `d:\Desktop\ThuanMan_RobotCNC\docs\01_TONG_QUAN_HE_THONG.md` |
| Lưu đồ PLC (ST) | `d:\Desktop\ThuanMan_RobotCNC\docs\02_LUU_DO_PLC_ST.md` |
| Lưu đồ PC / quỹ đạo | `d:\Desktop\ThuanMan_RobotCNC\docs\03_LUU_DO_PC.md` |
| Cách chạy mô phỏng / thật | `d:\Desktop\ThuanMan_RobotCNC\docs\05_CACH_CHAY.md` |
| Mọi giới hạn và bậc an toàn | `d:\Desktop\ThuanMan_RobotCNC\docs\11_limit.md` |
| Caution thiết bị bậc B | `d:\Desktop\ThuanMan_RobotCNC\docs\12_CAUTION_BAC_B_THIET_BI.md` |
| Test bậc D | `d:\Desktop\ThuanMan_RobotCNC\docs\13_TEST_BAC_D.md` |
| Vùng làm việc | `d:\Desktop\ThuanMan_RobotCNC\docs\vung_lam_viec.md` |
| Gá dao, camera, tab VẬN HÀNH | `d:\Desktop\ThuanMan_RobotCNC\docs\ga_dao.md` |
| Việc còn lại | `d:\Desktop\ThuanMan_RobotCNC\Task_Mustdonext.txt` |
| Phần cứng, driver | `d:\Desktop\ThuanMan_RobotCNC\Hardware\` |
| Code PC | `d:\Desktop\ThuanMan_RobotCNC\PC_Code\` |
| Code PLC | `d:\Desktop\ThuanMan_RobotCNC\Mitsubishi_Code\` |
| Giả lập PLC / test | `d:\Desktop\ThuanMan_RobotCNC\PLC_Simulation\il_test.py` |
