# Hệ thống Robot 4 DOF với ứng dụng thay đầu mũi khoan để khoan lỗ tự động

## Hệ động cơ và khớp:
với 4 khớp và một đầu tool
3 khớp đầu: q1, q2, q3 được điều khiển bằng servo và driver MR-JE-40A
1 khớp cuối: q4 được điều khiển bằng servo MR-J3-10A
Đầu Tool sử dụng spindle BS52 400w 48VDC

## Servo Detail
Cụ thể thứ tự các axis (ý nói là axis trong phần mềm gx work 2)
Table:
Khớp vật lý || Tên trục Gxwork 2 || Vị trí ở E-Cabinet ||Gear Ratio
khớp 1      || axis 2            || cabinet driver 4   ||1:120
khớp 2      || axis 1            || cabinet driver 3   ||1:100
khớp 3      || axis 4            || cabinet driver 2   ||1:100
khớp 4      || axis 3            || cabinet driver 1   ||1:20

Chưa xác nhận bằng nhãn motor: J4 là MR-J3-10A hay 10B (10B dùng SSCNET, không nhận xung), và motor HG-K của J1–J3 có tương thích MR-JE-40A không (xem [robot_part.md](robot_part.md), [Robot_Operation/PLANNING.md](../Robot_Operation/PLANNING.md) mục 2).

Quy đổi xung / tốc độ / góc khớp và tham số QD75 + driver đề xuất: [Truyen_Dong_QD75_Driver_HopSo.md](Truyen_Dong_QD75_Driver_HopSo.md)

### Hệ Điều Khiển

2 Camera chỉ dùng ở 2 vùng
vùng làm việc có chứa phôi
vùng check tool

PLC Q-UDEH10CPU chạy với QD75D4 để điều khiển 4 driver
4 sensor càng cua quang học mã PM-L25 để xác định góc home
