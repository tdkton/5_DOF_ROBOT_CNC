# 15 – Lệnh test bậc D, override 0,25

Ngày: 2026-11-30. Bộ lệnh theo trình tự C6 của [docs/13](13_TEST_BAC_D.md). **Chưa chạy lần nào**; cú pháp lấy từ `ptp_list.py` (đã đọc: `--joints`, `--override`, `--preview`, `--real`, `--confirm-home`) và [command_collection.md](command_collection.md).

Chạy từ thư mục `PC_Code\plc_link` (PowerShell). Đặt biến cho gọn:

```powershell
cd D:\Desktop\ThuanMan_RobotCNC\PC_Code\plc_link
$py = "..\.venv\Scripts\python.exe"
```

Quy tắc: luôn gõ `--override 0.25` (mặc định của script là 0,3); không `--allow-fast`; không `plc_job.py`; `--real` luôn kèm `--confirm-home`. Góc theo thứ tự **J1, J2, J3, J4** (độ).

## 1. Trước khi chạy thật (bắt buộc, giả lập, không nối PLC)

Với mỗi bước, chạy `--preview` rồi mở tab XEM TRƯỚC trong GUI, đọc góc lớn nhất của từng khớp (bậc D không có cảnh báo ±45°). Chỉ sang mục 2 khi quỹ đạo hợp lệ và không vượt giới hạn PC.

```powershell
# Bước 0
& $py ptp_list.py --joints "20,0,0,0" --override 0.25 --preview
# Bước 1
& $py ptp_list.py --joints "40,0,0,0" --override 0.25 --preview
& $py ptp_list.py "--joints=-40,0,0,0" --override 0.25 --preview
# Bước 2 (J1 mở rộng)
& $py ptp_list.py --joints "70,0,0,0" --override 0.25 --preview
& $py ptp_list.py --joints "100,0,0,0" --override 0.25 --preview
& $py ptp_list.py --joints "130,0,0,0" --override 0.25 --preview
& $py ptp_list.py --joints "160,0,0,0" --override 0.25 --preview
# Bước 3 (J2 âm)
& $py ptp_list.py --joints "0,-30,0,0" --override 0.25 --preview
& $py ptp_list.py --joints "0,-60,0,0" --override 0.25 --preview
& $py ptp_list.py --joints "0,-90,0,0" --override 0.25 --preview
& $py ptp_list.py --joints "0,-105,0,0" --override 0.25 --preview
# Bước 4 (J3, J4)
& $py ptp_list.py --joints "0,0,30,0" --override 0.25 --preview
& $py ptp_list.py --joints "0,0,0,30" --override 0.25 --preview
```

Lưu ý khi xem trước *(đã đọc [docs/13](13_TEST_BAC_D.md) C5; chưa thử từng lệnh)*:
- Giới hạn PC hiện hành (`z_min`, `[reach_limit]`, q3 + q4 ≥ 0) có thể từ chối một số tư thế; nếu `ptp_list.py` báo lỗi thì **ghi lại, đừng nới giới hạn**.
- J2 dương (+105° của QD75) không với tới từ `ptp_list.py` (q2 ngả sau ≤ 30°), nên không có lệnh cho nó.
- Các giá trị ở bước 2–4 là gợi ý theo C6, bạn có thể đổi nấc.

## 2. Chạy thật (chỉ khi mục 1 đạt và đủ điều kiện C2/C3/C4 ở docs/13)

Điều kiện: đóng GX monitor, `plc_cli`, GUI "PLC thật" (PLC chỉ một kết nối MC); người thứ hai ở E-stop; tham số QD75 / driver đã đổi theo C4.

```powershell
# Bước 0: lặp lại bài bậc B đã đạt
& $py ptp_list.py --joints "20,0,0,0" --override 0.25 --real --confirm-home
# Bước 1
& $py ptp_list.py --joints "40,0,0,0" --override 0.25 --real --confirm-home
& $py ptp_list.py "--joints=-40,0,0,0" --override 0.25 --real --confirm-home
# Bước 2: từng nấc, dừng nếu cáp căng / AL.50 / AL.51 / AL.52
& $py ptp_list.py --joints "70,0,0,0" --override 0.25 --real --confirm-home
& $py ptp_list.py --joints "100,0,0,0" --override 0.25 --real --confirm-home
& $py ptp_list.py --joints "130,0,0,0" --override 0.25 --real --confirm-home
& $py ptp_list.py --joints "160,0,0,0" --override 0.25 --real --confirm-home
# Bước 3: J2 âm
& $py ptp_list.py --joints "0,-30,0,0" --override 0.25 --real --confirm-home
& $py ptp_list.py --joints "0,-60,0,0" --override 0.25 --real --confirm-home
& $py ptp_list.py --joints "0,-90,0,0" --override 0.25 --real --confirm-home
& $py ptp_list.py --joints "0,-105,0,0" --override 0.25 --real --confirm-home
# Bước 4
& $py ptp_list.py --joints "0,0,30,0" --override 0.25 --real --confirm-home
& $py ptp_list.py --joints "0,0,0,30" --override 0.25 --real --confirm-home
```

- **Bước 5 (tổ hợp tới tư thế kiểm camera):** chưa viết lệnh; chỉ làm sau khi bước 1–4 sạch, và bậc D thiết bị phải cho phép J1 114°, q4 151°. Lệnh sẽ lấy từ tab VẬN HÀNH / `ptp_list.py --seq` sau khi bạn quyết.
- **Bước 6 (E-stop có chủ ý):** thao tác tay trên nút E-stop khi robot đang chạy chậm, không có lệnh PC.
- Mỗi lần chạy `ptp_list.py` ghi đè file xem trước cũ.
- Không biết chắc một lần chạy có tự về gốc cuối quỹ đạo không *[chưa kiểm]*: xem tab XEM TRƯỚC (có đoạn về gốc hay không) trước khi chạy lệnh kế tiếp.

## 3. Ghi chép mỗi bước

Lệnh, góc lệnh, vị trí QD75 đọc về (Md.20 / `D220..D227`), `D212..D215`, độ trễ bám (Droop pulses), dòng / nhiệt độ nếu có.

**Dừng và không đi tiếp** khi: tiếng lạ / rung; driver báo AL (đặc biệt 50, 51, 52); QD75 lỗi giới hạn mềm hoặc 523; vị trí đọc về lệch lệnh hơn 2°; cáp căng; khe hở nhỏ hơn dự kiến. Không tăng override để thử lại.

## 4. Lệnh sau khi thiết bị đã đổi sang bậc D (người dùng báo 2026-11-30)

*Mình chưa kiểm được Pr.12 / Pr.13 / Pr.15 trên QD75 đã đổi đúng chưa (địa chỉ bộ nhớ đệm chưa có trong dự án). Bạn tự đối chiếu trong GX Works2 với bảng C4 của [docs/13](13_TEST_BAC_D.md) trước khi chạy.*

### 4.1 Kiểm trước khi chạy (đóng GX monitor, chỉ một kết nối MC)

Cấp điện lại QD75 xong thì Md.20 = 0 ở vị trí hiện tại, nên **phải đưa robot về home thật trước**, rồi mới CONFIRM. `M110 / M111 / M116` có thể đã mất sau khi tắt điện: ép lại (docs/07 bước 7), người đứng sát E-stop.

### 4.2 Bài từng khớp đã có ở mục 2 (làm trước, theo thứ tự)

Chạy lại các lệnh mục 2 từ bước 0. Chỉ sang bài sau khi bài trước sạch. Mỗi lần chạy xong robot về gốc, Md.20 về ≈ 0.

### 4.3 Vào lỗ thay dao (chỉ sau khi J1 đạt 70° và J2 đạt −60° ở mục 2)

Tọa độ (mm): chờ z = 160,5; cắm z = 140,5 (*chiều cao cắm là giả định, chưa đo*). Lỗ: G1 y = −76,6; G2 y = −26,6; G3 y = 23,3; G4 y = 73,3; x = 450.

```powershell
# G2: xem trước giả lập (đã chạy: J1 tới 75, J2 tới -59,5, J3 33,1, J4 30,4)
& $py ptp_list.py --seq "P 450,-26.6,160.5; L 450,-26.6,140.5; L 450,-26.6,160.5" --override 0.25 --preview
# G2: chạy thật
& $py ptp_list.py --seq "P 450,-26.6,160.5; L 450,-26.6,140.5; L 450,-26.6,160.5" --override 0.25 --real --confirm-home

# G1 / G3 / G4: đổi y theo bảng trên, luôn --preview trước
& $py ptp_list.py --seq "P 450,-76.6,160.5; L 450,-76.6,140.5; L 450,-76.6,160.5" --override 0.25 --preview
& $py ptp_list.py --seq "P 450,23.3,160.5; L 450,23.3,140.5; L 450,23.3,160.5" --override 0.25 --preview
& $py ptp_list.py --seq "P 450,73.3,160.5; L 450,73.3,140.5; L 450,73.3,160.5" --override 0.25 --preview
```

Lưu ý: chưa kiểm va chạm mesh robot – gá dao (docs/ga_dao.md); chạy lần đầu **không lắp mũi khoan**, người đứng sát E-stop; đoạn PTP tới điểm chờ khoảng 17 s, nhìn theo cả đường đi, không chỉ điểm cuối.

## 5. Lệnh hủy trong CLI (thêm 2026-11-30)

Khi `ptp_list.py --real` đã qua bước XAC NHAN và đang chạy, CLI in dòng `>>> DANG CHAY THAT ...`. Lúc đó:

- Gõ **`STOP`** (hoặc `S`, `HUY`) rồi **Enter**, hoặc bấm **`Esc`** (không cần Enter): hủy ngay.
- PC gửi STOP cho PLC, chờ 4 trục dừng hẳn (xung không đổi 0,6 s), đọc Md.20, lập PTP từ vị trí đó về 0 (cùng override) rồi chạy về home.
- Gõ STOP / Esc **lần nữa trong lúc đang về home**: dừng hẳn, không về nữa; robot nằm giữa đường, phải đưa về gốc tay rồi CONFIRM lại.
- Nếu không về home được (đường về vi phạm giới hạn, lỗi PLC...), CLI báo và dừng; kiểm Md.20 trước khi làm gì tiếp.
- `Ctrl+C` vẫn chỉ gửi STOP, **không** tự về home.

Giới hạn *(đã đọc code, chưa thử trên máy thật)*:
- Chỉ là phím mềm trong CLI, **không thay E-stop vật lý**. Chỉ hoạt động trong cửa sổ PowerShell đang chạy `ptp_list` (Windows).
- Quãng dừng sau STOP phụ thuộc Pr.8 / giảm tốc của QD75, có thể vài độ (docs/14 mục 4); quỹ đạo về home bắt đầu từ chỗ robot dừng thật.
- Tư thế dừng giữa đường có thể đi về home theo đường PTP khác đường đã đi: chưa kiểm va chạm với gá dao / cây camera trên đường về.
- Đã thử trong PLC giả lập (dừng tức thì, không có giảm tốc thật): hủy lúc J1 ≈ 7°, về home xong, `D325 = 3`; hủy lần 2 lúc đang về thì dừng không về nữa.

Code: `plc_job.py` (`Cancelled`, `Link.cancel`, `Link.settle`, `Link.go_home`) và `ptp_list.py` (`start_cancel_watch`, nhánh `except pj.Cancelled`).

## 6. Xem trước giả lập: thay dao → kiểm camera → về home (thêm 2026-11-30) – **LỖI THỜI từ 2026-12-01, script đã bị khoá**

> 2026-12-01 camera đổi (cột (600, 0), nghiêng 50°, kiểm tại điểm chờ trên lỗ, mũi thẳng đứng, xem [ga_dao.md](ga_dao.md) 6g). `tool_camera_preview.py` thuộc camera cũ (mũi nằm ngang, bỏ `[generation_limits]`) và **`sys.exit` ngay khi chạy**, kể cả `--real`. Mục 6–8 dưới đây (lệnh, số 134 mm, chạy thật) chỉ còn là lịch sử, **đừng dùng**. Chưa có lệnh xem trước / chạy thật mới; mô phỏng dùng tab VẬN HÀNH.

Script: `PC_Code/tools/tool_camera_preview.py`. **Mặc định chỉ giả lập** (PLC giả `FakeLink`, không nối `192.168.250.52`). Từ 2026-11-30 (theo yêu cầu) có thêm **`--real --confirm-home`** (mục 8); chưa chạy thật lần nào. `ptp_list.py` không đi tới tư thế camera vì `[generation_limits]` (q4 ≤ 80°) chặn: q4 camera = 151,2°. Script bỏ ràng buộc này **chỉ ở các đoạn camera** (người dùng chọn 2026-11-29, giống tab VẬN HÀNH; `config.ini` không đổi). Giới hạn mềm, q3 + q4, vươn ra sau, `z_min` vẫn được kiểm.

```powershell
cd D:\Desktop\ThuanMan_RobotCNC\PC_Code
$py = ".\.venv\Scripts\python.exe"
& $py tools\tool_camera_preview.py                          # nạp G2, camera (PTP), về home
& $py tools\tool_camera_preview.py --old 2 --new 3          # nhả G2, nạp G3, rồi camera
& $py tools\tool_camera_preview.py --camera-mode line       # tới điểm trước camera, rồi tịnh tiến vào
& $py tools\tool_camera_preview.py --camera-mode line --clearance --publish   # đo khe hở + ghi file cho tab XEM TRƯỚC
```

Kết quả đã chạy (2026-11-30, override 0,25, PLC giả):

| Chế độ | Số bước | Kế hoạch | PLC giả | Khe hở robot–camera nhỏ nhất |
|---|---|---|---|---|
| camera PTP | 8 | 135,9 s | 124,5 s | (chưa đo) |
| camera line | 10 | 142,8 s | 130,3 s | ≈ 134,4 mm (mô hình hộp) |

Xung lớn nhất theo khớp (J1..J4) trong chuỗi, so với Pr.12/13 **bậc D** (bảng [docs/11](11_limit.md) mục 3, *chưa kiểm trên thiết bị*): J1 380 943 / ±566 667; J2 −165 291 / −311 111…+291 667; J3 −91 850 / −97 222…+486 111; J4 +84 008 / −19 444…+97 222. Tốc độ xung lớn nhất: J1 31 000, J2 19 900, J3 11 400, J4 4 200 pps, **thấp hơn cả Pr.8 bậc B** (60 000 / 37 500 / 50 000 / 5 000 theo J1, J2, J3, J4) và thấp hơn Pr.8 **bậc D** đọc từ ảnh GX Works2 sau khi sửa 2026-11-30 (210 000 / 131 250 / 175 000 / 18 000 theo J1, J2, J3, J4; [docs/11](11_limit.md) mục 3a). Các số này là kết quả PLC giả (hình thang), không phải đo trên máy.

**Chưa chạy được thật** (lý do ở mục 7 dưới). Điều chưa kiểm: va chạm mesh robot với gá dao và cây camera (chỉ có mô hình hộp), chiều cao cắm 20 mm (giả định), Pr.12/13/15/Pr.8 đã đổi bậc D chưa, chiều quay J1.

## 7. Điều kiện trước khi chạy thật chuỗi này

1. **Chiều quay J1** phải khớp mô phỏng. Người dùng đã đảo ở QD75 (Rotation direction Axis #2 = 1, ảnh 2026-11-30); **chưa kiểm bằng JOG ±5°**, và cần xác nhận PA14 J1 còn 0 (xem [direction.md](direction.md)). Tư thế camera và gá dao ở J1 +62…+114°: nếu J1 ngược thì robot quay về phía đối diện, không phải phía gá / cột camera.
2. **Home thật + Md.20 = 0** tại home, CONFIRM mới qua; PLC không báo lỗi (lần đọc gần nhất D325 = 9, nguyên nhân chưa rõ); `M110 / M111 / M116` ép lại nếu mất sau khi tắt điện (docs/07 bước 7).
3. **QD75 bậc D:** ảnh GX Works2 sau khi sửa (2026-11-30, [img/qd75_pr_2026-11-30_sau_khi_sua_pr8.png](img/qd75_pr_2026-11-30_sau_khi_sua_pr8.png)) cho thấy Pr.8 = 131 250 / 210 000 / 18 000 / 175 000, Pr.12 / Pr.13 bậc D (Axis #2 dưới = −566 667, đã sửa), Pr.15 Valid. **Đạt theo ảnh; chưa kiểm** rằng tham số đã nạp xuống PLC và PLC READY đã tắt / bật (ảnh là cửa sổ cấu hình trong GX Works2). Accel/Decel vẫn 1000 ms.
4. **Đường chạy thật đã có** (mục 8): `--real --confirm-home` trong `tool_camera_preview.py`. Không dùng `plc_job.py` (không kiểm giới hạn). Chưa chạy thật lần nào.
5. Lần đầu **không lắp mũi khoan**, người đứng sát E-stop (chân an toàn thật chưa có), nhìn theo đường PTP dài (≈ 44 s mỗi đoạn tới / về camera), không chỉ điểm cuối.

## 8. Chạy thật chuỗi thay dao + camera (thêm 2026-11-30, **chưa chạy lần nào**)

`tool_camera_preview.py` có thêm `--real` và `--confirm-home` (theo yêu cầu người dùng). Đã thử (PLC giả / chốt chặn, không nối PLC): chạy giả lập cả chuỗi đạt (124,5 s, ghi được XEM TRƯỚC); `--real` thiếu `--confirm-home` thì dừng; `--real --confirm-home --override 0.9` dừng vì > `override_max`. **Phần nối PLC thật chưa chạy.**

Hành vi khi `--real`:
1. Bắt buộc `--confirm-home`; `--override` ≤ `override_max` (script không có `--allow-fast`); dừng nếu xung vượt Pr.12/13 bậc D theo bảng docs/11.
2. Chạy thử toàn bộ qua PLC giả, **ghi XEM TRƯỚC** (kiểm id trong tab XEM TRƯỚC của GUI), rồi hỏi `XAC NHAN` (robot đang ở gốc).
3. Nối PLC thật, chạy `run_moves`. Trong lúc chạy: `STOP` + Enter hoặc `Esc` → STOP, chờ dừng hẳn, về home bằng đường PTP bỏ `[generation_limits]` (hàm riêng trong script, vì `plc_job.go_home` sẽ từ chối tư thế camera q4 > 80°). Hủy lần hai thì dừng, không về home nữa. Chỉ là phần mềm, không thay E-stop.

```powershell
cd D:\Desktop\ThuanMan_RobotCNC\PC_Code
$py = ".\.venv\Scripts\python.exe"
& $py tools\tool_camera_preview.py --publish                      # 1. giả lập + XEM TRƯỚC, kiểm trước
& $py tools\tool_camera_preview.py --no-camera --real --confirm-home --override 0.25   # 2. chỉ thay dao (nạp G2)
& $py tools\tool_camera_preview.py --no-change --real --confirm-home --override 0.25   # 3. chỉ camera (không thay dao)
& $py tools\tool_camera_preview.py --real --confirm-home --override 0.25               # 4. cả chuỗi
```

Trình tự khuyến nghị: (a) xong mục 7 (đặc biệt JOG ±5° J1, Md.20 = 0, D325 ≠ 9); (b) `ptp_list.py` J1 20° → 70° → 100° → 130° (mục 3) để biết bậc D thật; (c) lệnh 3 trước (chỉ camera, không mũi khoan) rồi mới lệnh 2 và 4. Chưa kiểm: va chạm mesh, khe hở camera 134 mm (mô hình hộp), nhánh STOP trên PLC thật.

**Tháo G1, lắp G4, kiểm camera, về home** (không cần script mới, dùng `--old` / `--new`). Giả lập 2026-11-30 (override 0,25, đã chạy): 12 bước, kế hoạch 152,2 s, PLC giả 139,2 s; xung min/max J1..J4 = 0/380 943, −168 243/0, −73 510/103 381, 0/84 008 (trong Pr.12/13 bậc D theo docs/11); khe hở robot–camera ≈ 134,4 mm; XEM TRƯỚC id 203804-0185. **Chưa chạy thật.**

```powershell
& $py tools\tool_camera_preview.py --old 1 --new 4 --override 0.25 --publish              # giả lập + XEM TRƯỚC
& $py tools\tool_camera_preview.py --old 1 --new 4 --real --confirm-home --override 0.25  # PLC THẬT
```

