# 07 – Quy trình bật nguồn, vận hành và tắt máy

Đây là quy trình **đề xuất dựa trên trạng thái code và phần cứng hiện tại** (bậc B, chưa có homing, chưa gán chân an toàn, chưa điều khiển spindle/servo-on từ PLC). **Chưa ai chạy toàn bộ quy trình này trên máy thật**; hãy đọc, sửa theo thực tế rồi mới coi là chuẩn. Chỗ nào ghi *(chưa xác nhận)* nghĩa là phụ thuộc phần cứng chưa kiểm.

Tài liệu liên quan: [05_CACH_CHAY.md](05_CACH_CHAY.md) (lệnh), [04_FAULT_THUONG_GAP.md](04_FAULT_THUONG_GAP.md) (khi có lỗi), [06_BANG_GAN_CHAN_XY.md](06_BANG_GAN_CHAN_XY.md) (chân I/O), [../Safety.md](Safety.md).

## 0. Nguyên tắc

1. **Luôn có một người ở sát E-stop cứng** khi robot có điện. Lệnh mềm (`Ctrl+C`, STOP) là lớp phụ.
2. **Tay robot có thể rơi khi mất servo hoặc mất điện** (J2 chịu tới ≈ 24 N·m trọng lực; J3 ≈ 7; J4 ≈ 2,6). Chưa xác nhận motor J2/J3 có phanh hay hộp số tự hãm hay không *(chưa xác nhận)*. Cho tới khi biết, **kê đỡ cánh tay** trước khi bật/tắt servo lần đầu và khi test.
3. **Tốc độ chạy theo bậc** (`[safety_tier]` trong `config.ini`): hiện **B, override ≤ 0,25**. Không tự nâng bậc.
4. **Spindle tắt, tháo mũi khoan** ở mọi bước thử. PLC hiện **không điều khiển được spindle**.
5. Không bao giờ xác nhận gốc (`XAC NHAN`) khi robot không thật sự ở gốc.
6. Chỉ **một** chương trình giữ kết nối MC với PLC tại một thời điểm.

---

## 1. Kiểm tra trước khi cấp điện (mỗi ngày / mỗi ca)

| # | Việc | Đạt? |
|---|---|---|
| 1 | Vùng chạy quanh robot trống (robot đặt giữa bàn 2 m × 2 m; vùng đã dùng x 105–255 mm, y 110–250 mm, z dưới 370 mm trống) | ☐ |
| 2 | **Robot đang ở tư thế gốc** (4 khớp ở 0; cánh tay trên thẳng đứng, cẳng tay ngang, dụng cụ chỉ xuống), mũi dao trên phôi, không chạm | ☐ |
| 3 | Mũi khoan **tháo**, spindle tắt, không có phôi ở vùng hạ dao | ☐ |
| 4 | Nút E-stop nhả, tay có thể với tới | ☐ |
| 5 | Dây xung/nguồn/encoder không bị kẹp, đứt; không có vật cản cơ khí trên cung quay | ☐ |
| 6 | Tay đỡ / kê dưới cánh tay (nếu chưa xác nhận phanh) | ☐ |
| 7 | Cáp mạng PC – PLC cắm; PC IP `192.168.250.x`; `ping 192.168.250.52` thông | ☐ |
| 8 | Đóng mọi chương trình đang giữ kết nối PLC (GX Works2 monitor, `plc_cli`) | ☐ |

---

## 2. Trình tự bật nguồn

Thứ tự đề xuất (từ an toàn đến tải):

1. **Nguồn điều khiển** (PLC Q10UDEH, QD75D4): bật, chờ CPU lên (LED RUN, không ERR).
2. **Nguồn mạch động lực / driver** (MR-JE-40A ×3, MR-J3-10A): bật. Driver hiển thị trạng thái sẵn sàng, **không có AL**. Nếu có AL, xem [04](04_FAULT_THUONG_GAP.md) mục 5 trước khi làm tiếp.
3. **Servo-ON** *(chưa có trong PLC)*: bật bằng tay hoặc driver tự ON (PD01). Chờ driver giữ vị trí rồi mới bỏ phần đỡ cánh tay *(chưa xác nhận)*.
4. **Spindle (48 VDC riêng): để TẮT.** Không cấp nguồn khi chưa thử có mũi khoan.
5. **PLC ở RUN** (công tắc RUN hoặc từ GX Works2). 7 POU `P_IN … P_OUT` đã khai báo đúng thứ tự trong Program Setting.
6. Trong GX Works2, mở **Device Monitor** và kiểm tra:
   - `X0A0` (QD75 READY) = 1; nếu = 0 xem [04](04_FAULT_THUONG_GAP.md) mục 2.3.
   - `M103` = 0 hoặc vừa 1 rồi về 0 khi PC bắt đầu gửi heartbeat.
7. **Chế độ bàn thử (chỉ khi chưa gán chân an toàn thật, tức là hiện nay):** Device Test ép `M110 = ON`, `M111 = ON`, `M116 = ON`. Điều kiện: không người, không cơ khí trên đường chạy. Khi đã gán chân thật ([06](06_BANG_GAN_CHAN_XY.md) mục B) thì **bỏ bước này**.
8. Kiểm tra: `M100 = 1`, `D325 = 1` (an toàn, chưa xác nhận gốc). `D325 = 0` thì quay lại bước 6/7 và xem [04](04_FAULT_THUONG_GAP.md) mục 2.2.
9. **Đóng Device Monitor / GX Works2 trực tuyến** nếu định chạy bằng `ptp_list` (một kết nối MC). Xem trạng thái bằng GUI "Nhận từ ptp_list" hoặc `Link.status()`.

---

## 3. Xác nhận gốc (home) – bước dễ gây tai nạn nhất

Hệ thống **chưa có homing (OPR)**: sau mỗi lần cấp điện, `Md.20 = 0` ở **bất cứ vị trí nào**. Do đó:

1. Đưa robot **bằng tay (tắt servo nếu cho phép) hoặc JOG chậm** về đúng tư thế gốc ở mục 1.2. *(Sensor PM-L25 chỉ để dùng với OPR sau này.)*
2. Dùng `ptp_list.py ... --real --confirm-home`; chương trình hỏi **robot đang ở gốc?** Chỉ gõ `XAC NHAN` khi chắc chắn.
3. PLC nhận `CONFIRM` nếu xung 4 trục khớp vị trí mong đợi (dung sai 50 xung): `M104 = 1`, `D325 = 3`.
4. `M104` **mất** khi `M100` mất (E-stop, mở cửa, alarm): sau mỗi sự cố an toàn phải xác nhận lại (và robot có thể không còn ở gốc: đưa về gốc thật trước).

Sau khi cấp điện lại, **luôn coi vị trí là chưa biết** cho tới khi xác nhận gốc đúng.

---

## 4. Chạy làm việc (tóm tắt, lệnh chi tiết ở [05](05_CACH_CHAY.md) mục C)

1. Luôn **chạy giả lập trước** cùng danh sách điểm (bỏ `--real`). `--real` cũng tự chạy thử giả lập, lỗi thì không gửi.
2. Chạy thật với `--override ≤ override_max` của bậc hiện hành, tay gần E-stop.
3. Quan sát: driver không AL.50/51/52; chuyển động êm; xung cuối đúng; `D210` đi 0 → 1 → 2 → 3.
4. Khi có lỗi: **dừng**, không chạy lại ngay, ghi `D210, D212..D215, D324, D325` và mã AL, rồi xem [04](04_FAULT_THUONG_GAP.md).
5. Giữa các lần chạy: kết thúc luôn "về gốc"; xác nhận xung cuối = 0 trước khi chạy tiếp.

---

## 5. Dừng khẩn và xử lý sau dừng bất thường

| Tình huống | Làm gì |
|---|---|
| Nguy hiểm bất kỳ | **Nhấn E-stop cứng.** Giữ nguyên, không reset vội |
| Robot đi sai / kêu / rung | `Ctrl+C` trong `ptp_list` (gửi STOP), đồng thời tay đặt trên E-stop; nếu tiếp diễn, E-stop |
| Alarm driver / lỗi QD75 | PLC tự dừng 4 trục và chốt lỗi (`D210 = 9`). Ghi mã, xử lý nguyên nhân, rồi mới RESET ([04](04_FAULT_THUONG_GAP.md) mục 4.4) |

**Sau mọi lần dừng bất thường** (rút từ Safety.md mục 5):
1. Tắt spindle (nếu đã bật).
2. Xác định nguyên nhân: mã lỗi trục `D212..D215`, ALM trên driver, `D324`.
3. Nếu nghi mất vị trí / servo đã tắt: coi robot **không còn ở gốc**, đưa về gốc thật rồi xác nhận lại.
4. Nếu mũi đang ở trong phôi: rút ra bằng chạy tay chậm theo trục dụng cụ, không bằng quỹ đạo tự động.
5. Chỉ chạy lại bằng lệnh Start mới của người vận hành; **reset lỗi không tự chạy tiếp**.

---

## 6. Trình tự tắt máy

1. Đưa robot **về gốc** (lệnh về gốc đã nằm cuối mọi `ptp_list`); xác nhận xung 4 trục = 0 (D220..D227).
2. Đảm bảo spindle tắt (nguồn 48 VDC cắt).
3. **Đỡ cánh tay** (nếu chưa xác nhận phanh) rồi **Servo-OFF** *(hiện làm bằng tay)*.
4. Đóng chương trình PC (`ptp_list`, GUI). Không để tiến trình giữ kết nối MC.
5. PLC về STOP (nếu cần), tắt nguồn **driver / động lực** trước, rồi nguồn điều khiển.
6. Ghi nhanh vào sổ vận hành: ngày, bậc, override tối đa, sự cố (nếu có) – xem [09](09_CAP_NHAT_VA_CAN_CHINH.md) mục 6.
7. Vệ sinh phoi, tháo mũi khoan nếu để lâu.

---

## 7. Danh sách "chưa có" ảnh hưởng quy trình này

| Chưa có | Hệ quả |
|---|---|
| Gán chân E-stop/cửa/alarm vào PLC | phải ép `M110/M111/M116` thủ công (mục 2.7) |
| Servo-on từ PLC | bật bằng tay hoặc PD01 |
| Homing OPR + sensor | xác nhận gốc bằng người |
| Điều khiển spindle MR-J3-10B qua QD75MH4 | Đã viết `08_P_SPINDLE` (docs/22; tự bật Servo ON, cần `M100` = 1), **chưa thử trên máy**: coi spindle là chưa điều khiển được cho đến khi làm xong [docs/28](28_KE_HOACH_TRIEN_KHAI_SPINDLE_VA_RA_SOAT_CODE_CU.md) và docs/22 mục 10. Phanh motor spindle luôn nhả ([26](26_KET_NOI_QD75MH4_MRJ3_10B_KHONG_DUNG_CN3.md) mục 4.5) nên servo OFF = trục tự do |
| Rào chắn, công tắc cửa, đèn tháp | người phải ở ngoài vùng nguy hiểm do tự giác |
| Xác nhận phanh J2/J3 | phải đỡ tay khi servo off |
