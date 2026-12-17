# 28. Kế hoạch triển khai spindle lên máy thật và rà soát code cũ (tài liệu tạm)

> **Ngày:** 2026-12-17. **Loại:** tài liệu làm việc tạm, đọc rồi làm theo từng bước; xong thì gộp kết quả vào [docs/20](20_TRANG_THAI_HE_THONG.md) và xóa hoặc chuyển vào `un_use/`.
> **Nguồn:** trạng thái dự án cuối phiên 2026-12-17 ([22](22_SPINDLE_SERVO_MRJ3_QD75MH.md), [26](26_KET_NOI_QD75MH4_MRJ3_10B_KHONG_DUNG_CN3.md), [27](27_CAI_THAM_SO_QD75MH4_TRUC1_SPINDLE.md), [Mitsubishi_Code/CAU_TRUC_CODE_PLC.md](../Mitsubishi_Code/CAU_TRUC_CODE_PLC.md) mục 6), `st/*.st` hiện có, `Grep` code PC.
> **Mức tin cậy:** phần "đã chạy" = trên PLC giả; phần "đã đọc code" = đọc / Grep / so sánh file; phần hướng dẫn GX Works2 và máy thật = **chưa kiểm**, mọi số hiệu buffer memory lấy từ sổ tay qua NotebookLM (chưa tự đối chiếu bản gốc).

---

## 1. Hiện trạng một dòng

| Phần | Trạng thái |
|---|---|
| Logic PLC spindle (quay, dừng, căn góc, xoay N vòng, **Servo ON**, khóa liên động cụm gá) | **Đã chạy trên PLC giả**: `sp_test.py` 51/51, `il_test.py` 29/29, `test_spindle_session.py` 15/15, `test_jog.py` 8/8, `demo_tool_cycle.py` hết 42 bước |
| `st/08_P_SPINDLE.st` | Đã sinh lại bằng `gen_plc.py` (có sao lưu). **Chưa biên dịch trong GX Works2, chưa nạp PLC** |
| Tham số QD75MH4 Axis 1 | Đã đặt trên máy (docs/27); JOG bằng Positioning Test **chạy được** |
| Địa chỉ Md.20 = 800 | **Đã xác nhận trên máy** |
| Y1 / Cd.100 / Md.26 / Md.108 (Servo ON) | Từ sổ tay qua NotebookLM, **chưa kiểm trên máy** |
| Phanh motor | **Đã chốt: luôn nhả, 24 V cấp thẳng liên tục** ([26](26_KET_NOI_QD75MH4_MRJ3_10B_KHONG_DUNG_CN3.md) mục 4.5). Không có logic phanh |
| 1 vòng = 10000 đơn vị | **Đã đo trên máy 2026-12-17: đúng** (người dùng báo, không kèm số đo chi tiết) |
| Lỗi module `0862` (HEX) | Chưa rõ nghĩa |

---

## 2. Việc cần làm, theo thứ tự (mỗi bước dừng nếu bất thường)

> Làm trên **bản sao** của `Mitsubishi_Code/ThuanMan_RobotCNC_2.gxw`. Mỗi bước có "kết quả mong đợi" và "ảnh cần chụp gửi lại".

### Bước 0. Chuẩn bị an toàn (trước mọi thứ)
- Chưa lắp mũi khoan; spindle không tải. Robot ở home, **không chạy robot** trong buổi thử spindle.
- **24 V phanh đã cấp thường trực** (quyết định 2026-12-17); kiểm bằng tay xoay nhẹ trục khi servo OFF: trục phải **quay được** (phanh đã nhả). Nếu trục kẹt → chưa nhả phanh, **đừng ra lệnh quay**.
- Tay luôn gần E-stop tủ. Chưa có chân an toàn thật trong PLC (`IO_MAP` rỗng); E-stop tủ phải cắt nguồn mạch chính servo (docs/26 mục 3.2) hoặc ít nhất bạn đứng cạnh nút ngắt.
- Đóng GX Works2 Positioning Test và mọi kết nối MC khác khi chạy chương trình PLC hoặc GUI "PLC thật" (PLC chỉ cho 1 kết nối MC).

### Bước 1. ✅ XONG 2026-12-17: đo "10000 đơn vị = đúng 1 vòng" → **đúng** (người dùng báo "chuẩn rồi"; bỏ qua bước này, chuyển sang Bước 2). Nội dung dưới giữ để đo lại nếu đổi motor / tham số
Lý do: toàn bộ PLC, config và quy trình căn góc đặt trên giả thuyết này.
1. Positioning Test → Axis 1 → **Inching**, lượng **10000**, tốc độ thấp. Điều kiện: JOG speed limit ≥ lượng inching (tránh lỗi 301); xem docs/27 mục 1A.2 và 5.1 (Inching, lỗi 301 / 524 / 547 đã gặp).
2. Vẽ vạch dấu trên đầu trục. Bấm 1 lần, so vạch: quay đúng 1 vòng không? Lặp 5 lần, đo sai số cộng dồn.
3. **Kết quả mong đợi:** 1 vòng sau mỗi lần; sai số cộng dồn < vài độ.
4. **Nếu không đúng 1 vòng** (ví dụ 1 / 2 vòng, hoặc 262144 xung): dừng, gửi tôi số đo. Phải sửa `units_per_rev` (config.yaml), `qd75_defs`, `gen_plc.py` và sinh lại; **đừng nạp 08 trước khi chốt**.
5. **Gửi:** ảnh cửa sổ Positioning Test (Current feed value trước / sau), ghi số vòng quan sát.

### Bước 2. Đưa chương trình vào GX Works2
Dự án Structured, dùng bộ `st/` (không dùng `ladder/`). Chi tiết tổng thể: [CAU_TRUC_CODE_PLC.md](../Mitsubishi_Code/CAU_TRUC_CODE_PLC.md) mục 6.
1. **Nếu project chưa có 7 POU robot** (`P_IN`, `P_SAFE`, `P_CMD`, `P_TRAJ`, `P_MANUAL`, `P_FAULT`, `P_OUT`): làm theo mục 6 của file đó **trước**, chưa thêm 08. Chỉ dán `P_IN` + `P_SAFE`, Rebuild All, chụp. Rồi dán tiếp.
2. **Nếu project đã có 7 POU:** thay nội dung **`P_CMD`** bằng `st/03_P_CMD.st` mới (có thêm khóa liên động lý do 14). 6 file kia **giữ nguyên** (đã so sánh: nội dung không đổi).
3. Thêm POU mới: Data Type = **Program**, Language = **ST**, tên **`P_SPINDL`**, dán nguyên `st/08_P_SPINDLE.st` (kể cả `(* ... *)`). **Tên POU trong GX Works2 tối đa 8 ký tự**: `P_SPINDLE` (9 ký tự) không đặt được (người dùng gặp 2026-12-17), phải đặt **`P_SPINDL`**; con số 8 là suy từ lỗi này (các POU khác đều ≤ 8 ký tự). File `st/08_P_SPINDLE.st` **giữ nguyên tên**, nội dung không tham chiếu tên POU nên **không sinh lại**.
4. **Program Setting:** PLC Parameter → thẻ Program → Insert **P_SPINDL** sau `P_OUT` (thứ tự đề xuất, suy luận: 08 chỉ ghi Y của `U02`, không trùng chương trình khác), Exec Type = **Scan**. **Xóa MAIN cũ** và chương trình cũ nào còn ghi `Y02x` hoặc buffer memory của `U02`.
5. Build → **Rebuild All**. **Chụp kết quả biên dịch.**
6. **Chỗ có thể báo lỗi cú pháp** (chưa kiểm GX Works2): `U02\G809`, `U02\G1551` trong biểu thức; `<>` với toán hạng `U02\G...`; `FOR` lồng `IF`; `SM400` / `SM402`; `Y021 := ... AND X020;`. Nếu lỗi: **không sửa tay `.st`** (CLAUDE.md mục 3.3); gửi nguyên văn lỗi, tôi sửa `gen_plc.py` và sinh lại (sao lưu trước).

### Bước 3. Nạp PLC và kiểm Servo ON (chỉ giám sát, chưa ra lệnh quay)
1. Write to PLC (tick **Parameter** và **Program**), chuyển **RUN**.
2. **M100 = 0 theo mặc định** vì `IO_MAP` rỗng (`M100 := M116 AND M110 AND M111`). Để thử trên bàn: **Device Test ép `M110`, `M111`, `M116` = ON**. Chỉ làm khi không có người / cơ khí trên đường chạy.
3. Device / Buffer Memory Monitor, theo dõi:

| Thiết bị | Mong đợi | Ý nghĩa |
|---|---|---|
| `Y020` | ON | PLC READY (`Y020 := SM400`) |
| `X020` | ON | QD75MH4 READY |
| `Y021` | ON | All axis servo ON |
| `U02\G1551` | 0 | Cd.100: 0 = Servo ON |
| `U02\G809` | **không phải 21 / 20** (thường 0) | Md.26; 21 = Servo OFF |
| `U02\G876` | bit 1 = 1 | Md.108: Servo ON |
| `D523` | = `U02\G809` | PLC chép sang cho PC |
| LED servo MR-J3 | sáng "0" hoặc dạng sẵn sàng | (xem sổ tay servo; chưa kiểm hiển thị) |

4. Thử âm: ép `M110` = OFF → `Y021` tắt, `G809` = 21, servo OFF, `M466` = 1. Ép lại ON → servo ON lại (nếu có lỗi chốt `M139`: gửi lệnh RESET (D500 = 6) hoặc xem [04](04_FAULT_THUONG_GAP.md)).
5. **Nếu `Y021` ON mà `G809` vẫn 21 hoặc lỗi 108 / 102:** kiểm theo sổ tay: nguồn mạch chính servo, EMI / Pr.82 (docs/27: Forced stop = `1: Invalid`), PA04 = `0100h` (docs/26), module trong I/O 0020. Lỗi module `0862` (HEX) cần Contents / Solution trong sổ tay: **gửi ảnh cửa sổ lỗi**.
6. **Gửi:** ảnh biên dịch OK, ảnh Device Monitor các địa chỉ trên (bật và tắt), ảnh Module's Detailed Information (Latest Error Code).

### Bước 4. Quay thử từ GUI (60 v/ph, không mũi, không tải)
1. Đóng GX Works2 mọi cửa sổ giữ kết nối MC tới PLC; mở GUI: tab PLC / THỰC TẾ → khung **④ TEST TỐC ĐỘ MŨI KHOAN**.
2. Tích "Gửi xuống PLC THẬT", gõ `XAC NHAN` mỗi lần chạy; tốc độ **60 v/ph**.
3. **Mong đợi:** trạng thái 1 (quay), dòng "Servo (Md.26)" cho thấy JOG (3), chiều quay thuận đúng chiều ren, `U02\G800` (Md.20) tăng, `D507` đổi. **DỪNG** → trạng thái 0 (dừng).
4. **Nếu bị từ chối** (khung báo "lý do N"): 1 mất an toàn (ép `M110/111/116`), 3 mất heartbeat, 4 QD75MH4 chưa READY, 15 servo chưa ON (quay lại Bước 3). Bảng đầy đủ: docs/22 mục 6.2.
5. Thử an toàn: (a) rút cáp mạng PC khi đang quay → PLC phải giảm tốc dừng (lý do 3); (b) ép `M110` = OFF khi đang quay → servo OFF, trục trượt rồi dừng (phanh động; **phanh motor luôn nhả nên không có kẹp**, ghi nhận thời gian dừng).
6. Tăng dần: 300 → 1000 → 2000 → 3000 v/ph, mỗi mức vài giây, nghe tiếng, theo dõi nhiệt và rung. **Tốc độ trần = 3000 v/ph** (nhãn motor; không vượt).
7. Ghi lại: thời gian tăng tốc 0 → 3000 (giả thuyết ≈ 1,0 s, chưa kiểm), chiều quay, cảnh báo servo nếu có.

> **Lưu ý S3:** lần đầu sau cấp điện / RUN PLC, `M466` = 1 (cần ALIGN), GUI ④ báo ⚠ cam. Quay JOG vẫn chạy bình thường; chỉ khóa liên động cụm gá (`M463`) cần `ALIGN` trước.

### Bước 5. Các phần còn lại sau khi quay ổn (chưa có công cụ GUI)
Khung ④ chỉ chạy tốc độ. Các việc sau cần công cụ hoặc lệnh riêng; **báo tôi** khi tới bước này (không có công cụ thật, phải được yêu cầu mới tạo):
1. `ALIGN` nhiều lần từ các góc dừng khác nhau, so với vạch dấu (docs/22 mục 10, bước 6).
2. **Dạy `hex_offset_deg`** (docs/22 mục 5.3), ghi `config.yaml`.
3. `TURNS 5` thuận rồi `TURNS 5` ngược: góc có về?
4. Gắn gá + đầu kẹp không mũi, thử khớp lục giác; sau đó có mũi + giới hạn mô-men thấp.
5. Chỉ khi xong 1–4 mới chạy quy trình robot ([23](23_QUY_TRINH_THAY_KHOAN_JOG_CONFIG_YAML.md)) ở override ≤ 0,25.

---

## 3. Rà soát code cũ: có cần sửa gì không?

Phương pháp: đọc / Grep / `cmp` file, đối chiếu với kết quả chạy giả lập. Ban đầu chỉ đề xuất; **S1, S2, S3, S4 đã được yêu cầu và sửa cùng ngày** (sao lưu `_backup/s1s2_2026-12-17/`); S3 và S4 sửa tiếp cùng ngày (sao lưu `_backup/s3s4_2026-12-17/`).

### 3.1 Không cần sửa (đã kiểm)

| Phần | Kết luận | Bằng chứng |
|---|---|---|
| `st/01_P_IN`, `02_P_SAFE`, `04_P_TRAJ`, `05_P_MANUAL`, `06_P_FAULT`, `07_P_OUT` | **Không đổi** sau lượt Servo ON | `cmp` với bản sao lưu: giống |
| Thư mục `ladder/` (bản List) | Không đổi | `diff -rq` |
| Xung đột ghi thiết bị với chương trình robot | **Không có** | Grep: ngoài 08, chỉ `03_P_CMD` đọc `D520` / `M463` và ghi `D324 := 14`; không chương trình nào ghi `Y02x` / `D5xx`; lint "mỗi thiết bị ghi từ 1 khối" của `gen_plc.py`: đạt |
| `Shared/qd75_defs.py` | Đã cập nhật: `sp_sig()` thêm `servo_on`, `sp_buf()` thêm `md26_status`, `md108_servo`, `cd100_servo_off`, `SP_D_SVST = 523`, `SP_MD26`, `SP_WHY[15]` | `il_test` 29/29 |
| `PC_Code/plc_link/spindle_link.py` | Đã thêm `servo` vào `status()` | `sp_test` 35/35 |
| `PC_Code/plc_link/spindle_session.py`, `gui/spindle_test_panel.py` | Đã thêm trạng thái servo | `test_spindle_session` 15/15 |
| `PLC_Simulation/fake_plc.py` | Đã mô phỏng Servo ON (trễ 0,1 s mặc định), lỗi 108 khi khởi động lúc servo OFF | `sp_test` |
| `robot/jog.py`, `plc_job.py`, `ptp_list.py`, `planner.py`, các file robot khác | **Không bị ảnh hưởng** (không gọi spindle / QD75MH4) | Grep |

### 3.2 NÊN SỬA (cần bạn yêu cầu mới làm)

| # | Vấn đề | Mức | Chi tiết và cách sửa đề xuất |
|---|---|---|---|
| **S1** | **Khóa liên động cụm gá `M463` không xét servo** — **ĐÃ SỬA 2026-12-17** | **Quan trọng (an toàn)** | `st/08_P_SPINDLE.st` dòng 42: `M463 := (D505 = 0) AND (NOT X02C) AND X020 AND (D515 >= 1250) AND (D506 <= D516) AND (D506 >= -D516)`. Không có điều kiện servo ON. Khi servo OFF (mất an toàn, lỗi chốt), spindle dừng nhưng `M463` vẫn có thể = 1 nếu góc đang trùng lục giác; `03_P_CMD` (lý do 14) vẫn cho robot hạ vào gá. **Vì phanh luôn nhả (quyết định hôm nay)**, trục không được giữ khi servo OFF và có thể xoay khỏi vị trí hạ. Sửa: thêm `AND SVOK` vào `M463` trong `gen_plc.py: st_spindle()`, sinh lại, thêm ca test vào `sp_test.py`. **Đã làm:** `M463` có `AND SVOK` (dòng 42 của `08_P_SPINDLE.st`), 3 ca test mới trong `sp_test.py` (servo chưa ON → `M463` = 0 dù góc đúng; ON → 1; mất an toàn → 0). |
| **S2** | **PC không chờ servo ON trước lệnh đầu** — **ĐÃ SỬA 2026-12-17** | Quan trọng cho tự động hóa | `tool_cycle.execute()` (dòng 203–211), `demo_tool_cycle.py`, `SpindleSession` gọi `sp.configure()` rồi `sp.run()` / `sp.align()` ngay. Trên máy thật, servo ON cần thời gian sau PLC RUN (tự bật sau Y021) nên lệnh đầu có thể bị **lý do 15** và `tool_cycle.execute` dừng giữa chừng (chưa kiểm cách nó xử lý ngoại lệ `SpindleRejected`). Sửa: thêm `Spindle.wait_servo_on(timeout)` dùng `status()['servo']`, gọi sau `configure()`. Không cần cho khung ④ GUI vì nó hiển thị lý do 15 cho người dùng. Trên PLC giả không lộ vì trễ chỉ 0,1 s. **Đã làm:** `Spindle.servo_on()` + `Spindle.wait_servo_on(timeout=10)` trong `spindle_link.py` (hết giờ → `SpindleError`, không gửi lệnh); `tool_cycle.execute` gọi sau `configure` cho `run` / `align` / `turns`; 5 ca test mới (servo trễ 1 s và 5 s, qua `tool_cycle.execute`). `SpindleSession` / GUI ④ **không** chờ: vẫn hiện lý do 15 cho người dùng. |
| S3 | **ĐÃ SỬA 2026-12-17** `M463` không bị xóa khi `Md.20` không còn đáng tin (servo OFF rồi ON, mất nguồn) | Trung bình | PLC tính góc từ `Md.20` mod 10000. Hệ vị trí tương đối thì sau cấp điện lại `Md.20` = 0 (docs/22 mục 5.4). Đề xuất: sau mỗi lần servo OFF → ON (hoặc nguồn bật lại), **bắt buộc `ALIGN` lại / dạy lại góc** trước khi cho vào gá; có thể thêm cờ "cần căn lại" trong PLC. **Đã làm:** cờ mới `M466` (`M_SP_NEEDAL`): bật khi servo OFF / chưa ON, tắt khi `ALIGN` xong lúc servo ON (hoặc được chấp nhận khi đã trong dung sai); `M463` thêm `AND NOT M466`; `Spindle.status()['need_align']`. 8 ca test mới. **Hệ quả khi chạy máy:** sau mỗi lần cấp điện / servo OFF → ON phải `ALIGN` một lần thì robot mới được vào gá; chưa kiểm `Md.20` thật có giữ giá trị sau mất servo. |
| S4 | **ĐÃ SỬA 2026-12-17** Nhắc rõ trong GUI khi servo OFF | Nhỏ | Khung ④: nền cam + dòng ⚠ khi Md.26 = 21 / 20 ("SERVO CHƯA ON / MẤT SERVO") và khi `need_align` ("Servo vừa OFF → ON ... Chạy ALIGN lại"). Kiểm bằng test GUI không hiển thị (14/14), chưa xem bằng mắt trên màn hình. |

### 3.3 Chưa làm / chưa có (không phải lỗi, ghi để khỏi quên)
- **Servo ON cho robot J1..J4 (QD75D4)**, đèn tháp, homing OPR, phanh J2 / J3: vẫn "chưa làm" ([CLAUDE.md](../CLAUDE.md) mục 2). Lượt này chỉ thêm Servo ON cho **spindle**.
- Công cụ chạy thật `ALIGN` / `TURNS` / dạy góc từ GUI hoặc dòng lệnh: chưa có.
- Mã identifier `Da.1..Da.4` trong `qd75_defs.identifier()`: chưa kiểm trên máy. `ALIGN` / `TURNS` dùng positioning data No.1 kiểu INC nên **chưa chạy** được tới khi kiểm (JOG thì không phụ thuộc).
- `Operation setting for incompletion of OPR = 1: Execute positioning` đã đặt (hết lỗi 547): **chưa thử lại** `ALIGN` / `TURNS` trên máy.
- Lỗi module `0862` (HEX): chưa rõ nghĩa.
- Tốc độ tối đa HF-KP13 trong catalog: chưa tra (nhớ ~4500, chưa kiểm). Đang dùng nhãn 3000 v/ph làm trần.

### 3.4 Tài liệu lỗi thời — **ĐÃ SỬA 2026-12-17** (CAU_TRUC_CODE_PLC, docs/01, 02, 04, 06, 07, 20, 22; CLAUDE.md không sửa vì không sai)

| File / dòng | Hiện ghi | Cần sửa |
|---|---|---|
| [CAU_TRUC_CODE_PLC.md](../Mitsubishi_Code/CAU_TRUC_CODE_PLC.md) mục 2, 6, 7 | 7 chương trình, Program Setting 7 | Thêm POU thứ 8 `P_SPINDL`; bảng Program Setting thêm cột 8; dòng B3 "Servo-on, đèn tháp, spindle" tách: spindle đã viết (chưa nạp) |
| [06_BANG_GAN_CHAN_XY.md](06_BANG_GAN_CHAN_XY.md) dòng 84 | "Phần PLC ... spindle: 'Chưa làm' trong `07_P_OUT.st`" | Spindle nằm ở `08_P_SPINDLE`; Servo ON dùng `Y021` của `U02` |
| [01_TONG_QUAN_HE_THONG.md](01_TONG_QUAN_HE_THONG.md) dòng 190, [02_LUU_DO_PLC_ST.md](02_LUU_DO_PLC_ST.md) dòng 238, [04_FAULT_THUONG_GAP.md](04_FAULT_THUONG_GAP.md) dòng 290, [07_QUY_TRINH_BAT_TAT_MAY.md](07_QUY_TRINH_BAT_TAT_MAY.md) dòng 110 | "servo-on chưa làm" / spindle chưa thử | Phân biệt: servo-on robot (chưa), servo-on spindle (đã viết, chạy giả lập, chưa nạp); thêm lý do từ chối 15 và `D523` vào bảng lý do / thiết bị nếu có |
| [CLAUDE.md](../CLAUDE.md) mục 2 | "chân an toàn thật, servo-on ... chưa làm" | Chỉ sửa nếu bạn muốn ghi thêm "Servo ON spindle trên PLC giả; phanh spindle luôn nhả"; hiện không sai |
| [20_TRANG_THAI_HE_THONG.md](20_TRANG_THAI_HE_THONG.md) dòng "Test tốc độ mũi khoan trong GUI" | "Docs 22 / 26 / 27 vẫn ghi 4500 / 750 000 / 666 667 (chưa sửa)" | **Đã lỗi thời** (đã sửa 22 / 26 / 27, Grep không còn); đã sửa tại chỗ cùng lượt viết file này |

---

## 4. Rủi ro cần nhớ khi chạy máy thật
1. **Phanh luôn nhả:** servo OFF = trục tự do. Không có giữ trục khi mất điện / E-stop. Chỉ chấp nhận vì spindle quay ngang (suy luận).
2. **Mất 24 V phanh khi đang quay** → phanh kẹp bất ngờ (mài phanh). Nguồn phanh phải ổn định, cấp trước servo.
3. **Servo ON thật chưa thử**: địa chỉ `Y1` / `Cd.100` / `Md.26` từ sổ tay, chưa tự đối chiếu bản gốc. Bước 3 sẽ xác nhận.
4. **PLC chỉ cho 1 kết nối MC**: GX monitor + GUI cùng lúc → xung đột.
5. **`M100`** = 0 nếu không ép bàn thử; ép `M110/111/116` chỉ khi **không** có người và cơ khí trên đường chạy.
6. **Chưa có chân an toàn thật**: spindle chạy không có dừng khẩn cứng trong PLC.
7. **Positioning Test của GX Works2** và chương trình PLC cùng điều khiển một trục: không dùng đồng thời (hành vi chưa kiểm).

## 5. Ảnh / số liệu cần gửi lại (tổng hợp)
- ~~Bước 1: số vòng quan sát khi inching 10000~~ đã xong (nếu có số đo chi tiết, gửi để ghi vào docs/20).
- Bước 2: ảnh kết quả biên dịch (và nguyên văn lỗi nếu có).
- Bước 3: ảnh Device / Buffer Memory Monitor (`Y020`, `X020`, `Y021`, `U02\G1551`, `U02\G809`, `U02\G876`, `D523`) lúc bật và lúc ép tắt; ảnh Module's Detailed Information; Contents / Solution của lỗi `0862` nếu còn.
- Bước 4: chiều quay, `D507` và `U02\G800` có đổi không, thời gian tăng tốc / dừng, lý do từ chối nếu có.

## 6. Liên quan
[22](22_SPINDLE_SERVO_MRJ3_QD75MH.md) (PLC spindle), [23](23_QUY_TRINH_THAY_KHOAN_JOG_CONFIG_YAML.md) (quy trình, `config.yaml`), [26](26_KET_NOI_QD75MH4_MRJ3_10B_KHONG_DUNG_CN3.md) (nối dây, phanh), [27](27_CAI_THAM_SO_QD75MH4_TRUC1_SPINDLE.md) (tham số QD75MH4), [20](20_TRANG_THAI_HE_THONG.md) (nhật ký).
