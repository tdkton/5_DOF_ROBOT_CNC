# Nối code PC với PLC Mitsubishi thật

Mọi thứ đã chạy **trong PLC giả lập** (29/29 kiểm tra logic, PTP, đường thẳng, chu kỳ khoan). Chưa có lần nào chạy trên máy thật. File này liệt kê việc cần làm theo thứ tự, và những điểm chưa chắc. Chi tiết GX Works2: [CAU_TRUC_CODE_PLC.md](Mitsubishi_Code/CAU_TRUC_CODE_PLC.md) mục 6, 7, 9; tham số QD75: [QD75D4_Cau_Hinh.md](Mitsubishi_Code/QD75D4_Cau_Hinh.md); an toàn: [Safety.md](Safety.md).

## 1. Phía PLC (GX Works2)
1. **Nạp chương trình ST.** Xóa MAIN cũ, tạo 7 chương trình P_IN, P_SAFE, P_CMD, P_TRAJ, P_MANUAL, P_FAULT, P_OUT từ [st/](Mitsubishi_Code/st/), đặt đúng thứ tự trong Program Setting, ghi cả Parameter và Program. Bản [ladder/](Mitsubishi_Code/ladder/) chỉ để tham khảo. `Y0A0` (PLC READY) do P_OUT bật (`Y0A0 := SM400`), nên không cần giữ MAIN của demo.
2. **Tham số QD75D4:**
   - Pr.20 = 1 (nội suy theo tốc độ trục chuẩn).
   - Pr.8 từng trục theo bảng ở Safety.md (bậc D: 210 000 / 131 250 / 175 000 / 18 000 xung/s cho J1 / J2 / J3 / J4).
   - Pr.25 / Pr.28 bằng `ACC1_MS` trong [qd75_trajectory.py](PC_Code/plc_link/qd75_trajectory.py) (hiện 1 000 ms).
   - Bánh răng điện tử bằng 1; nếu khác, PC chặn gửi.
3. **Ethernet / MC protocol.** Mở cổng TCP binary 5010 trên module Ethernet hoặc cổng CPU. Code dùng IP `192.168.250.52`, port 5010 (kiểu Type3E dòng Q, [plc_comm.py](PC_Code/plc_link/plc_comm.py)). Sai thì sửa ở đó, hoặc dùng `--ip` / `--port` của `plc_cli.py`.
4. **Đầu vào an toàn thật.** Chưa gán trong code. M110 (E-stop OK), M111 (cửa đóng), M112..M115 (alarm driver) và M116 ("đã gán đủ") đang là bit thường, chỉ ép được bằng Device Test để thử. Muốn chạy thật: sửa `IO_MAP` trong [Shared/qd75_defs.py](Shared/qd75_defs.py) trỏ tới chân X thật, rồi `cd Mitsubishi_Code && python gen_plc.py`, nạp lại. Khi gán đủ 6 đầu vào, M116 tự bật.
5. **Servo ON, đèn tháp, spindle.** P_OUT ghi "chưa làm". Cần thêm điều khiển các chân này, nếu không driver không được cấp Servo ON.

## 2. Phía PC
- PC cùng dải mạng với PLC, `ping 192.168.250.52` được.
- Kiểm từng bước bằng `PC_Code\plc_link\plc_cli.py` (đọc/ghi D, M, `U0A\G...`): đọc `X0A0` (QD75 READY) phải bằng 1; D325 (trạng thái hệ thống), D330 (heartbeat), D210 (trạng thái quỹ đạo).
- Dùng Python trong `PC_Code\.venv` (cần `pymcprotocol`, có trong `requirements.txt`).
- Chạy job thật (từ `PC_Code\plc_link`):
  ```
  python ptp_list.py --joints "20,0,0,0" --override 0.1 --real --confirm-home
  ```
  Gõ `XAC NHAN` khi robot **thật sự đang ở gốc** (mọi khớp về 0). Không có `--confirm-home` thì PLC phải ở trạng thái SẴN SÀNG (D325 = 3) từ trước, nếu không job dừng.

## 3. Trình tự thử an toàn (không nhảy bước)
1. **Chưa cấp động lực.** Nạp ST, đọc D325, D330, D210 bằng `plc_cli`. Ép M110, M111, M116 bằng Device Test khi thử trên bàn, không có người hay cơ khí gần.
2. **Một trục.** Cấp động lực, chạy JOG hoặc ABS ngắn bằng M24/M25 và M20 (trục 1; trục khác xem [PLC_Device_Map.md](PC_Code/plc_link/PLC_Device_Map.md)). So Md.20 (D200 / D240 / D250 / D260) với dịch chuyển thực. M104 (đã xác nhận gốc) chỉ lên khi CONFIRM được chấp nhận hoặc ép tay, chỉ làm khi robot thật sự ở gốc.
3. **PTP ngắn, chậm:** `ptp_list.py --joints "20,0,0,0" --override 0.05` đến `0.1` (thêm `--real --confirm-home` khi chạy thật), tay luôn gần nút E-stop. Không dùng `plc_job.py --demo ptp --real`: demo đi J1 tới 60°, vượt giới hạn mềm bậc B (±44°) và `plc_job.py` không kiểm giới hạn đó.
4. **Sau đó:** đường thẳng, chu kỳ khoan, rồi tăng tốc độ.

## 4. Điểm chưa chắc, phải xác nhận trên máy
| Điểm | Vì sao chưa chắc | Cách xác nhận |
|---|---|---|
| Mã điều khiển positioning data `CTRL_ABS1 = 0100H`, `CTRL_ABS4 = 1A53H / 1A50H` | Ghép bit theo sổ tay, chưa kiểm trên QD75 thật | Đọc `U0A\G2000`, so với mong đợi (QD75D4_Cau_Hinh.md mục 6). Sai thì sửa `CTRL_ABS1` / `CTRL_ABS4` trong `qd75_defs.py`, sinh lại |
| `D211 := U0A\G835` (data No. đang chạy) | Địa chỉ ghi trong code là "chưa kiểm chứng" | Chạy một quỹ đạo, đọc D211 và `U0A\G835` |
| D204 / D205 (cảnh báo / mã lỗi) | Demo gán ngược (`G806` vào D204); code theo sổ tay: `G806` = mã lỗi, `G807` = cảnh báo | Tạo một lỗi trục có chủ đích, đọc D205 |
| Gốc (home) | Chưa có OPR; Md.20 = 0 sau khi cấp điện ở bất kỳ đâu | Người vận hành đặt robot về gốc rồi xác nhận bằng tay |
| Driver J4 | MR-J3-10A hay 10B (10B dùng SSCNET, không nhận xung) | Đọc nhãn driver |
| Motor HG-K với MR-JE-40A (J1..J3) | Chưa xác nhận tương thích | Đọc nhãn motor và driver |
| Thời gian và độ thẳng thật | QD75 giả lập là mô hình gần đúng, không có S-curve thật | So Md.20 thật với giả lập ở tốc độ thấp |

## 5. Những gì giả lập không chứng minh
- Giả lập tự bật `Y0A0` và ép ON các đầu vào an toàn, nên không phát hiện lỗi cấu hình PLC (một lỗi `Y0A0` thật đã bị bỏ sót vì vậy, đã sửa).
- 29/29 kiểm tra chỉ chứng minh logic ladder/ST đúng với mô hình giả lập, không chứng minh phần cứng, dây, driver hay cơ khí.
- Kết quả "đạt" của giả lập không thay thế việc thử từng bước ở mục 3.

## 6. Việc cần làm tiếp (đề xuất)
1. Gán `IO_MAP` đầu vào an toàn (cần bảng X/Y thật của tủ điện).
2. Thêm điều khiển Servo ON / đèn tháp / spindle trong P_OUT.
3. In checklist thử một trục để mang ra máy.
