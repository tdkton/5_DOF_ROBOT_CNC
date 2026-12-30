# Siết ren theo torque – các bước triển khai

> **28/12/2026: đã bỏ gá G4 (mũi 6,0 mm).** Phần mềm chỉ còn G1–G3; mọi chỗ nhắc G4 bên dưới là thông tin cũ.

2026-12-27 · Nguồn: `08_P_SPINDLE.st`, `Shared/qd75_defs.py`, `spindle_link.py`, `config.yaml`, `spindle/spindle.md`; sổ tay QD75MH IB(NA)-0300117-B và MR-J3-□B SH(NA)030051-D (link ở mục 9, số trang = trang của file PDF) · Độ tin cậy: địa chỉ và bit **đã đọc trong sổ tay**; code đã viết và **chạy đạt trên PLC giả**; **đã nạp PLC và siết được trên máy thật ngày 28/12 (mục 1.1); ngưỡng 40 % chưa kiểm đủ**.

Nhãn: [st] = đọc trong sổ tay, [code] = đọc trong code / tài liệu dự án, [sl] = suy luận, [đx] = đề xuất, [đo] = phải đo trên máy.

## 1. Kết luận

**Làm được với phần cứng hiện tại, không cần mua thêm cảm biến.** Driver MR-J3-10B tự giới hạn được torque, và QD75MH4 cho PLC đọc dòng motor cùng bit "đang chạm giới hạn torque". Code PLC, PLC giả và PC đã xong (2026-12-27); còn nạp GX Works2 và đo ngưỡng.

Ba điều kiện quyết định có nên làm:

1. **Ren phải có vai chặn cứng** để torque tăng rõ khi siết hết. Nếu không có, torque tăng có thể chỉ do lục giác kẹt vào nhựa, và cách này không chữa được lỗi dính gá.
2. **Torque lúc siết hết phải tách rõ khỏi torque lúc vặn bình thường** (đo ở mục 5).
3. **Phải sửa và nạp lại PLC.** PC không thể tự làm: PC chỉ hỏi trạng thái theo chu kỳ, còn quyết định dừng phải nằm trong PLC.

Không dùng lỗi quá tải AL.50 / AL.51 làm tín hiệu dừng. Sau hai lỗi này phải để nguội ít nhất 30 phút, reset lặp lại có thể hỏng driver và motor [st].

### 1.1. Trạng thái ngày 28/12/2026

- **Đang bật:** `tighten_mode: torque`, `tighten_torque_pct: 40` (người dùng đổi từ 30 trên GUI).
- **PLC thật đã có lệnh TIGHTEN:** lần siết G1 lúc 13:19 đạt, 6,605 vòng, đỉnh 30,3 % ở ngưỡng 30 % (đọc từ `calibration/thread_angle.json` lúc đó; file tự xóa sau khi nhả, số liệu giữ ở `bao_cao/TN04_thaymuikhoan.md`).
- **Phạm vi:** Calibration, Thay khoan và Khoan đều **nạp** theo torque; **nhả** theo số vòng. Đã lập kế hoạch để kiểm: cả hai phần sau ra "siết ren tới 40 % torque".
- **Số liệu dùng chung:** cả ba đọc `config.yaml` > `tool_change`. Điểm tiếp cận, ép, nhấc của G1–G3 trùng kết quả hiệu chỉnh gần nhất. Chỉ số đã bấm Lưu / Áp dụng mới được dùng.
- **Chưa làm:** đo B và tuning theo mục 5.2, nạp / nhả 10 lần mỗi mũi, vạch bút sau khoan.

## 2. Hiện tại và rủi ro

- Siết theo số vòng cố định (`tool_change.load_turns`), 20 v/ph, giới hạn torque 300 % (`spindle.md` mục 5) [code].
- Sổ tay MR-J3 trang 197: torque trên 100 % lặp lại với tần suất cao bất thường, khi trục đứng khóa hoặc quay ≤ 30 v/ph, có thể làm hỏng driver dù chưa báo quá nhiệt [st]. Siết ở 20 v/ph nằm trong vùng tốc độ này; vài lần nạp mỗi ngày thì rủi ro thấp hơn, nhưng vẫn nên giữ ≤ 100 % [sl].
- Thời gian chịu tải khi trục đứng yên của MR-J3-10B, đọc gần đúng trên đồ thị trang 196 [st]: 300 % khoảng 1 s; 230 % khoảng 10 s; gần 100 % thì rất lâu.

### Kiểu cũ ("Đủ số vòng") siết bao nhiêu % torque?

Kiểu cũ **không đặt % torque cho việc siết**: máy quay đủ số vòng, torque chỉ bị chặn ở giới hạn chung Pr.17 = 300 %, khoảng 0,95 N·m ở motor. Số 300 % theo ghi chú dự án (cũng là mặc định của hãng), chưa đọc lại từ máy.

300 % là **mức trần**, không phải lực siết thật mỗi lần:

| Tình huống | Torque thật |
|---|---|
| Đang vặn, ren chưa hết | Thấp, chỉ đủ thắng ma sát (chưa đo) |
| Quay đủ vòng đúng lúc ren vừa chặt | Vừa phải, mỗi lần một khác |
| Ren đã chặt mà chưa đủ vòng | Motor cố quay tiếp, torque tăng dần, có thể tới 300 % |

Trường hợp cuối có thể là lý do mũi lúc dính gá, lúc không: điểm bắt ren mỗi lần lệch nhau nên có lần siết quá tay [sl]. Nó cũng có thể liên quan tới lần báo quá torque khi nạp [sl].

Ngưỡng tạm 30 % của kiểu torque thấp hơn mức trần này 10 lần, nên mũi có thể lỏng hơn những lần siết quá tay trước đây: phải tuning theo mục 5.2, không dùng luôn 30 %.

**Đo lực siết thật của kiểu cũ** (sau khi nạp PLC mới): để "Đủ số vòng", nạp một mũi và xem D547, là đỉnh torque của lần quay gần nhất, đơn vị 0,1 % (850 = 85 %). Số vòng lẻ được quay thành hai lần (vòng nguyên bằng TURNS, phần lẻ bằng ALIGN) và D547 tính lại từ đầu ở lần thứ hai, nên phải xem cả hai lần.

### Vì sao không chỉ hạ giới hạn torque

**Không được chỉ hạ giới hạn torque rồi chạy tiếp.** Góc D507, sai số D506 và bit M463 đều tính từ Md.20, là vị trí *lệnh*, không phải vị trí thật [code]. Nếu trục kẹt vì torque bị hạ:

- lệnh TURNS vẫn chạy hết, D505 về 0 và M463 vẫn ON, PLC coi như đã xong;
- robot nhấc lên khi ren chưa siết chặt hoặc chưa nhả hết;
- phần lệch còn nằm trong bộ đếm; khi hết cản, trục tự quay nốt phần đó [st, trang 587].

Vì vậy việc hạ torque phải đi cùng bước kiểm tra độ lệch; lệnh TIGHTEN làm cả hai.

## 3. Tín hiệu dùng được (QD75MH4 = U02, Axis 1)

| Tên | Địa chỉ | Ý nghĩa | Trang |
|---|---|---|---|
| Pr.17 Torque limit setting value | G26 | Trần torque chung, 1–1000 %, mặc định 300. Chỉ nhận lúc PLC READY (Y020) lên ON | 133 |
| Cd.101 Torque output setting value | G1552 | Giới hạn cho từng lần chạy, nhận lúc start / bắt đầu JOG. 0 = dùng Pr.17 | 272 |
| Cd.22 New torque value | G1525 | Đổi giới hạn khi đang chạy. Trễ tới 56,4 ms, phải giữ ≥ 100 ms | 262 |
| Md.35 Torque limit stored value | G826 | Giới hạn đang có hiệu lực | 238 |
| Md.20 Current feed value | G800–801 | Vị trí lệnh | – |
| Md.101 Real current value | G850–851 | Vị trí thật = vị trí lệnh − độ lệch | 244 |
| Md.102 Deviation counter | G852–853 | Độ lệch, đơn vị **PLS** (không phải đơn vị 10000 / vòng) | 244 |
| Md.103 Motor speed | G854–855 | 0,1 v/ph | 244 |
| Md.104 Motor current | G856 | 0,1 % | 244 |
| Md.108 Servo status | G877 | b1 Servo ON, b7 alarm, b12 in-position, **b13 torque limit** | 248 |
| Md.111 Peak torque ratio | G880 | Đỉnh torque giữ trong 15 s, % định mức | 248 |

- 100 % ứng với khoảng 0,32 N·m ở motor (HF-KP13) [sl]. `gear_ratio` = 1,0 chưa đo.
- Dùng Cd.101 cho từng lần chạy, không dùng Pr.17: Pr.17 ảnh hưởng cả khoan và JOG, mà `Y020 := SM400` luôn ON nên muốn nhận giá trị mới phải tắt / bật lại PLC READY.
- Tính vòng và góc bằng Md.101, không dùng Md.102 vì khác đơn vị.

## 4. Cách hoạt động: lệnh TIGHTEN

Mã lệnh **D500 = 7** [code]. PC đọc D559 trước khi robot di chuyển: < 2 nghĩa là PLC chưa nạp bản mới, PC từ chối chạy chế độ torque.

**PC gửi:** giới hạn torque (%), số vòng tối thiểu, số vòng tối đa, thời gian giữ, góc nới, tốc độ.
**PLC trả:** kết quả, góc thật θ, số vòng thật, đỉnh torque.

Trình tự trong PLC:

1. Kiểm điều kiện như TURNS. Ghi Cd.101 = ngưỡng, nhớ Md.101 ban đầu, chạy INC thuận tới số vòng **tối đa**.
2. Chỉ tính là chạm khi b13 giữ liên tục, nên lúc tăng tốc không bị nhầm.
3. Coi là **đã chạm** khi b13 = ON **và** tốc độ thật gần 0, liên tục 0,1–0,2 s; hoặc độ lệch ≥ 54°.
4. Bật M461 (stop, Y024), chờ BUSY tắt.
5. Chạy INC lùi một đoạn = (Md.20 − Md.101) + góc nới, để xóa độ lệch và bớt lực ép.
6. Chờ in-position (G877 b12) giữ ON, có hết giờ, **rồi mới** kiểm Md.20 − Md.101 gần 0 và b13 = OFF. BUSY tắt khi *lệnh* chạy xong, lúc đó trục thật còn trễ.
   Riêng khi bấm STOP, hết giờ hoặc mất an toàn thì không lùi: trục có thể còn ép ở mức torque đã đặt.
7. Ghi θ (Md.20 rút gọn theo 10000) và số vòng thật ra thanh ghi. Số vòng lấy **sau** khi lùi, để khớp với θ.
8. Trả Cd.101 về 0 (dùng Pr.17).

| Tình huống | Kết quả | Robot |
|---|---|---|
| Chạm trong khoảng tối thiểu – tối đa | Đạt | Được nhấc |
| Chạm **trước** số vòng tối thiểu (PC kiểm) | Lỗi: nghi chéo ren, ép quá sâu hoặc kẹt | Đứng yên, không nhấc |
| Hết số vòng tối đa mà chưa chạm | Lỗi: chưa chặt, trượt hoặc không ăn ren | Đứng yên, không nhấc |
| Hết giờ, mất an toàn, mất servo, alarm | D505 = 9 | Đứng yên, không nhấc |

PLC bật M466 ngay khi nhận lệnh, nên M463 = 0 và robot không nhấc được cho tới khi PC kiểm số vòng đạt rồi ALIGN tại chỗ. Bấm STOP hoặc mất an toàn giữa chừng: dừng hẳn, không tự lùi.

Ở 20 v/ph, độ lệch tăng khoảng 12° mỗi 100 ms sau khi trục đứng [sl]. PC01 mặc định báo AL.52 ở 3 vòng lệch, nên có khoảng 9 s trước khi báo lỗi [sl]; giá trị PC01 thật trên driver chưa rõ.

**Nhánh hoàn thành phải viết riêng.** Nhánh hiện có của ALIGN / TURNS đặt D505 = 9 khi góc lệch khỏi D514, mà TIGHTEN luôn dừng ở góc bất kỳ.

### Bàn giao góc θ (chỗ dễ sai nhất)

- D514 do PC ghi, nên PLC trả θ ở thanh ghi **mới**. PC lưu θ và số vòng thật cùng với mũi đang gắn, ghi D514 = θ với D515 = 10000, rồi đọc lại M463.
- PC phải kiểm |D506| ≤ D516 **trước khi** gửi ALIGN. ALIGN chỉ quay thuận, lệch quá dung sai một chút là siết thêm gần **một vòng**.
- **Cấm ALIGN về góc cũ sau TIGHTEN** khi mũi còn trong gá, vì lý do trên.
- **Cấm tắt / bật servo để xóa độ lệch** khi mũi còn trong gá. Việc đó bật M466, M463 mất và PLC đòi ALIGN lại.
- θ mất giá trị sau khi mất nguồn, Servo OFF hoặc alarm. Khi đó phải tháo tay hoặc căn lại theo vạch bút.

### Nhả ren

- ALIGN về θ khi mũi còn **ngoài** gá, hạ xuống, rồi TURNS ngược số vòng = làm tròn lên (vòng thật + 0,5).
- **Theo yêu cầu người dùng, nhả giữ như cũ:** đủ số vòng, giới hạn torque theo Pr.17, không kiểm độ lệch.
- Số vòng nhả lấy số lớn hơn giữa số vòng nhả theo config và (vòng siết thật + 0,5) làm tròn lên. Siết 11 vòng thì nhả 12 vòng, không nhả thiếu.

### Khi khoan

Chiều khoan trùng chiều siết, nên torque cắt có thể siết thêm và làm lệch θ. **Hiện chưa có chặn cho việc này** (khoan vẫn dùng Pr.17). Kiểm bằng vạch bút ở mục 5, bước 6.

## 5. Đưa lên máy thật

Từ 28/12 đang chạy `tighten_mode: torque` (mục 1.1). Muốn chạy như cũ thì đổi về `turns` khi spindle trống.

1. **Kiểm cơ khí (tắt servo).** Vặn tay G1–G4 vào đầu spindle: phải có điểm chặn cứng, không chặt dần đều. Đo độ rơ góc lục giác trong gá; `tighten_relax_deg` (5°) phải nhỏ hơn số đó. **Không có điểm chặn thì dừng ở đây.**
2. **Nạp PLC** theo từng bước ở mục 5.1.
3. **Chạy lại cách cũ** (`turns`): nạp / nhả một mũi, xác nhận không có gì đổi.
4. **Đo torque khi quay thường.** Trong lúc nạp kiểu cũ, xem D546 (dòng motor, 0,1 %) và D547 (đỉnh), hoặc vẽ đồ thị bằng MR Configurator qua cổng USB CN5. Chỉ xem một kết nối MC mỗi lúc. Gọi B là torque lúc vặn **trước** khi ren chạm chặn; đỉnh cả lần chạy không phải B vì gồm cả cú chạm.
5. **Chọn ngưỡng** theo mục 5.2: bắt đầu ở 1,5 × B, tối đa 100 %. Số trong config (40 %) chưa qua tuning. CALIBRATION > Thử nạp/nhả > "Cách siết": chọn "Theo torque", đặt %, Lưu.
6. **Thử theo nấc** (tay ở nút dừng khẩn, không ai trong vùng robot):
   - Nạp ở chế độ `confirm`, xem dòng "đã siết … vòng, đỉnh …%" trước khi cho nhấc.
   - Mũi lỏng, dính gá hoặc báo "chạm SỚM": chỉnh theo bảng ở mục 5.2.
   - Nạp rồi nhả 10 lần mỗi mũi. Sau đó vạch bút, khoan, xem vạch còn thẳng không rồi mới trả mũi tự động.
   - **Dừng ngay nếu** có AL.50 / 51 / 52, trục giật sau khi dừng, hoặc vạch bút lệch.

Mỗi lần siết thật ghi một file vết torque theo thời gian ở `PC_Code/logs/siet_ren/`.

| Tham số `tool_change` | Đang đặt | Ý nghĩa |
|---|---|---|
| `tighten_mode` | `torque` | `turns` đủ số vòng; `torque` tới khi chạm |
| `tighten_torque_pct` | 40 (chưa tuning) | Giới hạn torque, 1–100 % |
| `tighten_early_turns` | 3 | Chạm sớm hơn `load_turns` − 3 vòng thì lỗi |
| `tighten_over_turns` | 5 | Quay tới `load_turns` + 5 vòng mà chưa chạm thì lỗi |
| `tighten_relax_deg` | 5 | Lùi sau khi chạm |
| `load_turns` | theo lỗ | Mốc để tính khoảng trên. Ví dụ 6,5 → đạt khi chạm trong 3,5–11,5 vòng |

### 5.1. Nạp `08_P_SPINDLE.st` bằng GX Works2

Chỉ thay nội dung **một** POU là `P_SPINDL`. Bảy POU kia, tham số PLC, QD75D4 và QD75MH4 giữ nguyên. Tên menu theo GX Works2 bản tiếng Anh, viết theo hiểu biết chung, chưa đối chiếu trên máy bạn; tên có thể khác chút tùy phiên bản.

**A. Chuẩn bị máy**

1. Trả mũi về gá, đầu kẹp **trống**, robot ở HOME.
2. **Đỡ tay máy**, không ai đứng trong vùng robot. Khi CPU sang STOP, servo spindle tắt; phanh J2 / J3 chưa được xác nhận nên phải đề phòng tay máy tụt.
3. Đóng GUI và mọi chương trình Python đang nối PLC.

**B. Mở đúng dự án và giữ bản cũ**

4. Mở file .gxw **đang chạy trên máy**. Trong `Mitsubishi_Code/`, file mới nhất là `ThuanMan_RobotCNC_2_Readbyme.gxw` (19/12), kế đó là `ThuanMan_RobotCNC_2.gxw` (17/12). Chưa rõ file nào đang nằm trong PLC, nên phải làm bước 5.
5. `Online > Verify with PLC`, chọn Program (Program File) và Parameter, so dự án với PLC.
   - Khớp: đi tiếp.
   - Lệch: thử file kia. Cả hai đều lệch thì **dừng lại**, đừng ghi đè: PLC đang chạy bản chưa được lưu.
6. `Project > Save As`, đặt tên mới, ví dụ `ThuanMan_RobotCNC_3_torque.gxw`. Từ đây chỉ sửa file mới; file cũ để quay lại.

**C. Kiểm thanh ghi trống**

7. Mở Cross Reference (`View > Docking Window > Cross Reference`), tìm lần lượt `D540` đến `D559` và `M468` đến `M470`.
   - Không có chỗ nào dùng: đi tiếp.
   - Có chỗ dùng: **dừng lại**, báo số thiết bị đó để đổi trong `Shared/qd75_defs.py` rồi sinh lại. Không sửa tay file ST.

**D. Thay chương trình**

8. Mở `Mitsubishi_Code/st/08_P_SPINDLE.st` bằng Notepad, `Ctrl+A`, `Ctrl+C`. File có 368 dòng, bắt đầu bằng `(* ===== 08_P_SPINDLE` và kết thúc bằng `M462 := X02C;`.
9. Trong cây Project của GX Works2: `POU > Program > P_SPINDL > Program`, nhấp đúp để mở cửa sổ ST.
10. Bấm vào cửa sổ ST, `Ctrl+A`, `Delete`, `Ctrl+V`. Kiểm dòng đầu và dòng cuối đúng như bước 8, không còn sót đoạn cũ.
11. Tìm (`Ctrl+F`) `D559`: phải thấy dòng `D559 := 2;`.
12. `Compile > Rebuild All`. Phải **0 Error**.
    - Có lỗi: chụp màn hình phần Output gửi lại. Không sửa tay trong GX, và chưa ghi gì xuống PLC.
    - Có Warning: ghi lại nội dung, so với Warning của bản cũ; cái mới xuất hiện thì hỏi trước khi ghi.
13. Mở Program Setting, kiểm `P_SPINDL` vẫn đứng **cuối cùng**, sau `P_OUT`, kiểu Scan. Lưu (`Ctrl+S`).

**E. Ghi xuống PLC**

14. `Online > Remote Operation > STOP`, hoặc gạt công tắc CPU sang STOP. Không ghi khi CPU đang RUN (Online Program Change).
15. `Online > Write to PLC`: chọn **Program (Program File)**. Không chọn Device Memory. Không cần chọn Parameter vì không đổi tham số.
16. `Execute`, chờ báo xong. Sau đó `Online > Verify with PLC` lần nữa: phải khớp.
17. Đưa CPU về RUN. Nếu đèn RUN không sáng ổn định, hoặc PLC vẫn chạy bản cũ (D559 = 0): RESET CPU rồi RUN lại. Nếu vẫn vậy, ghi lại cả Parameter + Program rồi RESET CPU.

**F. Kiểm sau khi nạp (chưa cho robot chạy)**

18. Đèn ERR không sáng. Mở `Online > Monitor > Device/Buffer Memory Batch` và xem:

| Thiết bị | Phải thấy | Nếu khác |
|---|---|---|
| D559 | 2 | Chưa chạy bản mới: xem lại bước 13–17 |
| D505 | 0 | 9 = spindle đang lỗi, cần RESET |
| D543 | 0 | Khác 0 là đang siết: không chạy, báo lại |
| M110, M111, M116, M100 | 1 | Ép lại M110 / M111 / M116 như lúc khởi động máy hằng ngày |
| D523 | 0 | 21 = servo OFF, 20 = mất nguồn servo |
| `U02\G1552` (Cd.101) | 0 | Khác 0: không chạy, báo lại |

19. **Đóng cửa sổ monitor / GX Works2** trước khi mở GUI, vì PLC chỉ nhận một kết nối MC.
20. Mở GUI, "Reset robot" nếu có lỗi chốt, đưa robot về đúng gốc rồi **xác nhận gốc lại**. Bước xác nhận gốc cần tay máy đang thật sự ở HOME.
21. Vẫn để "Đủ số vòng", thử không mũi: quay chậm, dừng, căn góc. Đúng như trước thì mới sang bước 3 của mục 5.

**G. Quay lại chương trình cũ:** mở file .gxw cũ ở bước 4, làm lại phần A và E (kèm Rebuild All). Sau đó D559 không còn được ghi nữa và có thể **vẫn giữ số 2**: đặt tay D559 = 0 (hoặc tắt / bật nguồn PLC rồi kiểm lại), để PC không tưởng PLC còn lệnh siết torque.

### 5.2. Tuning ngưỡng torque (`tighten_torque_pct`)

Chưa có số chắc chắn vì chưa đo trên máy. Dự đoán ngưỡng nằm trong khoảng 30–60 % [sl]; PLC chặn tối đa 100 %. 30 % ứng với khoảng 0,1 N·m ở motor [sl].

Ngưỡng tốt nằm giữa hai mức:

- **Đủ cao:** hơn hẳn torque lúc vặn ren bình thường, nếu không máy dừng khi ren chưa hết.
- **Đủ thấp:** không ép lục giác chặt vào gá nhựa gây dính.

Làm sau khi đã nạp PLC mới (mục 5.1), riêng từng mũi:

1. **Chạy thử ở 30 %.** CALIBRATION > Thử nạp/nhả, "Theo torque", chế độ dừng từng điểm (`confirm`), nạp một mũi. Nếu đã báo "chạm SỚM" thì chưa đo được: nhả ren theo mục 6, tăng 5 % rồi thử lại, tới khi siết được hết ren.
2. **Đo torque vặn bình thường (B).** Mở file mới nhất trong `PC_Code/logs/siet_ren/`, cột `torque_pct`. Lấy mức cao nhất ở đoạn quay đều, **bỏ đoạn vọt lên ở cuối**. Lặp 5 lần, lấy B lớn nhất.
3. **Đặt ngưỡng = 1,5 × B** [đx]:

| B đo được | Ngưỡng bắt đầu |
|---|---|
| 15 % | 25 % |
| 20 % | 30 % |
| 30 % | 45 % |
| 40 % | 60 % |
| Trên 65 % | Dừng: ren quá nặng, vệ sinh hoặc sửa ren trước |

4. **Kiểm độ chặt, chỉnh mỗi lần 5 %:**

| Hiện tượng | Chỉnh |
|---|---|
| Báo "chạm SỚM", số vòng mỗi lần một khác | Tăng 5 % |
| Báo "chạm SỚM" luôn ở cùng một chỗ | Không tăng: kiểm chéo ren, lệch tâm |
| Mũi còn lỏng khi vặn tay | Tăng 5 % |
| Mũi dính vào gá khi nhấc | Giảm 5 % |
| Vạch bút lệch sau khi khoan | Tăng 5 %; chưa trả mũi tự động, vì góc đã lưu không còn đúng |

5. **Chốt số.** Lấy mức **thấp nhất** mà nạp / nhả 10 lần liên tiếp đều chặt, không dính, và vạch bút không lệch sau khi khoan.

Ngưỡng dùng chung cho cả 4 lỗ: chọn theo mũi khó nhất, rồi thử lại ba mũi còn lại. Nếu không có mức nào vừa chặt vừa không dính thì vấn đề ở gá nhựa (lỗ quá khít, mòn góc), chỉnh torque không giải quyết được.

| Mũi | B lớn nhất (%) | Ngưỡng thử | Kết quả 10 lần | Vạch bút sau khoan |
|---|---|---|---|---|
| G1 | | | | |
| G2 | | | | |
| G3 | | | | |
| G4 | | | | |

## 6. Khi siết báo lỗi (mũi còn trong gá)

1. Không nhấc, không ALIGN, không về home. AL.50 / 51: để nguội ít nhất 30 phút.
2. Nhìn đầu kẹp. "Rút an toàn" > **"Nhả ren tại chỗ"**: robot đứng yên, spindle quay ngược.
3. Ren đã rời hẳn: "Nhả khóa gá (D520)" > "1. Rút thẳng ra" > "2. Về HOME".
4. Servo đã OFF, có lỗi chốt hoặc không chắc: tháo mũi bằng tay.

Lần nhả tự động sau đó bị từ chối nếu lần siết gần nhất chưa xong, vì không biết góc.

## 7. Quay lại bản cũ

Làm khi **không có mũi trên spindle**.

- Nhẹ nhất: đổi "Cách siết" về "Đủ số vòng".
- Bản cũ đầy đủ: `_backup/truoc_siet_torque_20261227_du_bo/`, cùng cây thư mục với dự án, gồm `ThuanMan_RobotCNC_2.gxw` và `ThuanMan_RobotCNC_2_Readbyme.gxw`. Cách làm ghi trong `CLAUDE.md`.
- PLC cũ với PC mới vẫn chạy được: chế độ torque bị từ chối trước khi robot di chuyển, miễn là D559 = 0 (xem 5.1 phần G).

## 8. Chưa xác minh

- Ren có vai chặn cứng không, và độ rơ lục giác thật.
- Pr.17 và PC01 đang đặt thật trên máy (300 % là theo ghi chú dự án).
- Torque thật lúc vặn, lúc nhả, lúc khoan; ngưỡng cuối cùng. PLC giả dùng số giả định.
- Cú pháp ST trong GX Works2 (bộ thử chỉ kiểm logic).
- `gear_ratio` = 1,0.
- D540–D559, M468–M470 có trống trong toàn dự án GX hay không.
- Md.101 bám đúng góc thật của đầu spindle; giả định nối cứng, không trượt.
- Nguyên nhân G4 báo quá torque khi nạp. Số đo ở mục 5 sẽ giúp tìm.

## 9. Nguồn

- QD75MH Positioning Module User's Manual (Details): https://dl.mitsubishielectric.com/dl/fa/document/manual/ssc/ib0300117/ib0300117b.pdf
- MR-J3-□B Instruction Manual (bản lưu): https://archive.org/download/manualsonline-id-76c7a409-5962-44be-a79b-fad4dbd4bfef/76c7a409-5962-44be-a79b-fad4dbd4bfef.pdf
