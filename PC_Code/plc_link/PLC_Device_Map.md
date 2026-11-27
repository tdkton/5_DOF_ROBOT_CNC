# Bản đồ thiết bị PLC (Q10UDEH + QD75D4)

Nguồn duy nhất: [qd75_defs.py](../../Shared/qd75_defs.py). Bản đồ đầy đủ của PLC V2 (M, D, mã lệnh, lý do từ chối) nằm ở
[Mitsubishi_Code/CAU_TRUC_CODE_PLC.md](../../Mitsubishi_Code/CAU_TRUC_CODE_PLC.md) mục 3 và 4.

## Kết nối
CPU `192.168.250.52`, cổng `5010` (MC protocol, TCP, binary). QD75D4 ở I/O `0A0`: `X0A0..`, `Y0A0..`, bộ nhớ đệm `U0A\G..`.

## Tên trục
Axis 1 = J2, Axis 2 = J1, Axis 3 = J4, Axis 4 = J3.

## Chạy tay từng trục
Số 32 bit: word thấp ở địa chỉ nhỏ. Chạy tuyệt đối ghi positioning data **No.600** (quỹ đạo dùng No.1..590).

| | Axis 1 (J2) | Axis 2 (J1) | Axis 3 (J4) | Axis 4 (J3) |
|---|---|---|---|---|
| Đích (xung) / tốc độ (xung/s) / tốc độ JOG | D100 / D102 / D104 | D110 / D112 / D114 | D120 / D122 / D124 | D130 / D132 / D134 |
| Vị trí Md.20 / vận tốc / cảnh báo / mã lỗi | D200 / D202 / D204 / D205 | D240 / D242 / D244 / D245 | D250 / D252 / D254 / D255 | D260 / D262 / D264 / D265 |
| M: chạy ABS / dừng / reset lỗi / JOG+ / JOG− | M20 / M22 / M23 / M24 / M25 | M40 / M42 / M43 / M44 / M45 | M50 / M52 / M53 / M54 / M55 | M60 / M62 / M63 / M64 / M65 |

## Quỹ đạo 4 trục (PLC V2)
| Hướng | Thiết bị | Ý nghĩa |
|---|---|---|
| PC → PLC | D1000 + 16k | Bảng tạm đoạn k (16 word): identifier, tốc độ trục chuẩn, đích 4 trục (32 bit) |
| PC → PLC | D300, D327, D328 | Số đoạn (1..590), trục chuẩn (1..4), thời gian chạy tối đa (0,1 s) |
| PC → PLC | D320 / D321 | Mã lệnh (1 LOAD, 2 RUN, 3 STOP, 4 RESET, 5 CONFIRM) / số thứ tự, ghi cùng một lệnh MC |
| PC → PLC | D330 | Heartbeat (PC tăng) |
| PLC → PC | D322 / D323 / D324 | Ack / kết quả (1 xong, 9 từ chối) / lý do từ chối |
| PLC → PC | D210..D227 | D210 trạng thái quỹ đạo (0 trống, 1 đã nạp, 2 chạy, 3 xong, 9 lỗi), D211 data No. đang chạy, D212..215 mã lỗi trục, D220..227 vị trí 4 trục |
| PLC → PC | D325 | Trạng thái hệ thống (0 không an toàn, 1 chưa gốc, 3 sẵn sàng, 4 chạy, 9 lỗi) |
