# Robot khoan CNC 5-DOF (PC Python + PLC Mitsubishi Q10UDEH + QD75D4)

*English summary: a 5-DOF drilling robot (the 4-DOF design is the earlier version). A Python PC program plans trajectories, runs a 3D simulation and GUI, and streams pulse segments over MC protocol to a Mitsubishi Q10UDEH PLC, which drives four servos through a QD75D4 positioning module. PLC logic is verified on a software PLC simulator (29/29 tests) and the real machine was run at low speed (override ≤ 25%).*

Đồ án thiết kế, mô phỏng và điều khiển một robot khoan 5 bậc tự do (5-DOF; thiết kế 4-DOF là bản cũ). Phần điều khiển và mô phỏng trong repo hiện làm việc với 4 khớp J1..J4; mũi khoan (spindle) chạy riêng, không phải khớp.

## Hệ thống

```
PC (Python)                     PLC Q10UDEH                QD75D4              Servo + hộp số
lập quỹ đạo, chia đoạn  ──MC──▶  7 chương trình ST  ──▶  định vị 4 trục  ──▶  J1–J3: MR-JE-40A
~50 ms/đoạn, ≤ 590 đoạn         (Ethernet)                                      J4: MR-J3-10A
mô phỏng 3D + GUI                                                               giảm tốc 1:120/100/100/20
```

Chu kỳ khoan: PTP tới vị trí trên lỗ → hạ → ăn dao từng nhát → rút. Quỹ đạo PTP dùng profile bậc 7 (septic), ăn dao dùng S-curve.

## Demo

**Video chạy thử:** [Video_Demo.mp4](Video_Demo.mp4) (bấm để xem trên GitHub, khoảng 49 MB).

**Robot thật chạy song song với mô phỏng 3D trên PC:**

![Robot thật và màn hình mô phỏng](demo_img.png)

**Tủ điện** (PLC Mitsubishi, module định vị, driver servo):

![Tủ điện điều khiển](Cabinet.jpg)

## Những gì đã làm

| Hạng mục | Mức độ kiểm chứng |
|---|---|
| Động học thuận / nghịch 4 khớp | Chạy ngoại tuyến (mô phỏng PC) |
| Lập quỹ đạo PTP septic, S-curve ăn dao, chia đoạn theo xung | Chạy ngoại tuyến |
| Mô phỏng 3D + GUI (7 bảng màu, tab XEM TRƯỚC quỹ đạo, tab VẬN HÀNH) | Chạy ngoại tuyến |
| Kiểm giới hạn: soft limit, vùng làm việc, khoảng cách mesh ≥ 20 mm, độ với | Đã kiểm trên mô phỏng PC |
| 7 chương trình PLC viết bằng ST, sinh tự động từ `gen_plc.py` | **29/29 test đạt trên PLC giả lập** |
| Cấu hình QD75D4 và servo (giới hạn mềm, tốc độ, hướng quay, ánh xạ khớp–trục) | Đã cấu hình, có ảnh GX Works2 |
| Chạy thật trên máy | **Đạt ở tốc độ thấp (override ≤ 0,25), soft limit ±44°** |
| Mô phỏng thay dao tự động với 2 camera kiểm tra | Chạy giả lập |
| Thiết kế cơ khí 3D (SolidWorks, STEP) | Có file CAD |
| Bộ tài liệu kỹ thuật (quy trình bật/tắt máy, lỗi thường gặp, bảng gán chân) | Có |

## Chưa làm / chưa kiểm (nói rõ để tránh hiểu nhầm)

- Chạy thật ở bậc tốc độ cao hơn (bậc D): tham số đã đặt, **chưa kiểm hành vi trên máy**.
- Chân an toàn thật, servo-on, đèn tháp, điều khiển spindle, homing tự động, phanh J2/J3.
- Camera thật và xử lý ảnh: hiện chỉ có mô phỏng.
- Biên dịch chương trình ST trong GX Works2 mới thử một phần.

## Cấu trúc thư mục

| Thư mục | Nội dung |
|---|---|
| [PC_Code/](PC_Code/) | Mô phỏng 3D, động học, lập quỹ đạo (`robot/`, `gui/`), giao tiếp PLC (`plc_link/`), cấu hình `config.ini` |
| [Mitsubishi_Code/](Mitsubishi_Code/) | Chương trình PLC (`st/`, `ladder/`), bộ sinh `gen_plc.py` |
| [PLC_Simulation/](PLC_Simulation/) | PLC giả lập và bộ kiểm thử `il_test.py` |
| [Shared/](Shared/) | `qd75_defs.py`: bảng thiết bị, mã lệnh, mã lỗi dùng chung |
| [Hardware/](Hardware/) | Cấu hình driver, QD75D4, ảnh chụp tham số |
| [CAD_Design/](CAD_Design/) | Mô hình cơ khí SolidWorks / STEP |
| [Matlab_Simulation/](Matlab_Simulation/) | Kiểm động học bằng MATLAB / Simscape |
| [docs/](docs/00_MUC_LUC.md) | Tài liệu kỹ thuật (mục lục ở `00_MUC_LUC.md`) |

## Chạy thử (không cần phần cứng)

Cần Python 3 và các gói trong `PC_Code/requirements.txt`.

```powershell
cd PC_Code
python -m venv .venv
.venv\Scripts\pip install -r requirements.txt
run.bat                                   # mô phỏng 3D + GUI

cd plc_link
..\.venv\Scripts\python plc_job.py --demo ptp --override 0.2   # chạy thử PTP với PLC giả lập

cd ..\..\PLC_Simulation
..\PC_Code\.venv\Scripts\python il_test.py                      # kiểm thử logic PLC (29 kiểm tra)
```

Các lệnh trên chỉ chạy giả lập. Chạy máy thật cần thiết bị và quy trình an toàn riêng ([docs/05_CACH_CHAY.md](docs/05_CACH_CHAY.md), [docs/07_QUY_TRINH_BAT_TAT_MAY.md](docs/07_QUY_TRINH_BAT_TAT_MAY.md)).

## Tài liệu nên đọc trước

- Tổng quan hệ thống: [docs/01_TONG_QUAN_HE_THONG.md](docs/01_TONG_QUAN_HE_THONG.md)
- Lưu đồ PLC và PC: [docs/02](docs/02_LUU_DO_PLC_ST.md), [docs/03](docs/03_LUU_DO_PC.md)
- Giới hạn và bậc an toàn: [docs/11_limit.md](docs/11_limit.md)
- Vùng làm việc: [docs/vung_lam_viec.md](docs/vung_lam_viec.md)
- Lý thuyết động học và quỹ đạo: [PC_Code/docs/](PC_Code/docs/)

## Công nghệ

Python (NumPy, GUI 3D), PLC Mitsubishi Q-series lập trình ST (GX Works2), QD75D4, servo MR-JE-40A / MR-J3-10A, MC protocol, SolidWorks, MATLAB / Simscape, Git.
