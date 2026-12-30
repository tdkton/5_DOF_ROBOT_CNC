# Camera 2 – hướng dẫn hiệu chuẩn và khoan (cho người vận hành)

> **28/12/2026: đã bỏ gá G4 (mũi 6,0 mm).** Phần mềm chỉ còn G1–G3; mọi chỗ nhắc G4 bên dưới là thông tin cũ.

2026-12-22 · Nguồn: code `PC_Code/robot/cam2/`, `gui/drill_panel.py`, `tools/drill_run.py`, `tools/cam2_tool.py` + số liệu người dùng gửi 2026-12-22 · Độ tin cậy: đã chạy trên mô phỏng / ảnh tổng hợp, **CHƯA chạy với camera thật và PLC thật**. Bản cho Claude: `vision/camera2.md`.

---

## 0. Tóm tắt
- Camera 2 nhìn thẳng xuống vùng khoan. Trên ảnh camera 2, bạn **kéo thả icon mũi** vào chỗ cần khoan, chọn **độ sâu**, chọn **vật liệu**. Chương trình đổi pixel → tọa độ robot (X, Y), tự nạp / trả mũi theo thứ tự rồi khoan.
- Trước khi khoan thật phải **hiệu chuẩn camera 2** (mục 3). Khi chưa hiệu chuẩn, GUI hiện dòng đỏ "CHƯA HIỆU CHUẨN" và **không cho chạy thật**.
- Nếu sau hiệu chuẩn lỗ vẫn lệch đều, dùng **chỉnh tay**: dịch X, Y và xoay quanh trục z (mục 4).

## 1. Bộ mũi, vật liệu, độ sâu

| Gá | Icon | Ø mũi | Nhô ra (từ mặt đai ốc ER11-A) |
|---|---|---|---|
| G1 | ● tròn | 3,0 mm | 42 mm |
| G2 | ■ vuông | 3,5 mm | 50 mm |
| G3 | ▲ tam giác | 4,0 mm | 56 mm |
| G4 | ★ sao | 6,0 mm | 75 mm |

Bộ mũi đổi ngày 2026-12-26 (trước đó 3,0 / 3,5 / 5,0 / 6,0, nhô 43 / 50 / 65 / 72). Chiều dài tổng: 61 / 69 / 75 / 94 mm. Cột n Ø6,0 là số suy luận (n × Ø không đổi), chưa thử cắt.

| Vật liệu | F (mm/phút) | n Ø3,0 | n Ø3,5 | n Ø4,0 | n Ø6,0 (v/ph) |
|---|---|---|---|---|---|
| Ván ép | 70 | 935 | 800 | 700 | 467 |
| Bakelite | 32 | 855 | 730 | 640 | 425 |
| POM | 80 | 1065 | 915 | 800 | 533 |
| PVC foam | 140 | 1240 | 1065 | 930 | 621 |

- **Tốc độ khoan tối đa: 1400 v/ph.** Chương trình tự chặn ở mức này.
- **Độ dày phôi:** ván ép và PVC foam 20 mm, Bakelite và POM 15 mm. Sửa ở `drill_materials.yaml` (`thickness_mm`).
- **Độ sâu:** chọn từ 5 đến 12 mm, tính từ lúc đầu mũi chạm mặt phôi. Ở độ sâu 12, đáy lỗ còn cách mặt gá 3 mm.
- **Cao độ:**
  - mặt gá z = 103 mm (CAD), nên mặt phôi z = 123 mm (ván ép, PVC foam) hoặc 118 mm (loại dày 15 mm);
  - robot điều khiển **mặt kẹp**; đầu mũi nằm thấp hơn mặt kẹp đúng bằng độ nhô.
- **Khe kẹp:** khi khoan hết độ sâu, mặt kẹp còn cách mặt phôi (độ nhô − độ sâu) mm. Chương trình đòi khe này ≥ 10 mm.
- **Muốn đổi số liệu:** sửa duy nhất file `PC_Code/drill_materials.yaml`.
- **Lưu ý:** tốc độ ăn dao thực tế = F × override. Ví dụ override 0,4 với ván ép cho 70 × 0,4 = 28 mm/phút. Hãy cho Claude biết có muốn tốc độ ăn dao không bị override làm chậm hay không.

## 2. Chuẩn bị
1. **Chốt nhọn:** một thanh thép đầu nhọn, kẹp vào ER11 thay cho mũi khoan, chỉ dùng khi hiệu chuẩn.
   - Robot chạm đầu chốt vào tâm marker để biết "pixel này = điểm robot này".
   - Đo **độ nhô của chốt** ra khỏi mặt kẹp (mm). Kẹp thẳng, không đảo.
2. **In marker** (xem mục 2.1): bấm "Tạo tờ in marker" ở GUI (bước 0), hoặc chạy `.venv\Scripts\python.exe tools\cam2_tool.py sheet`. File nằm trong `PC_Code\calibration\cam2\print\`.
3. **Chọn chỉ số camera** (xem mục 2.2).
4. **Ánh sáng:** giữ ánh sáng như lúc làm việc thật. Khóa nét + phơi sáng bằng nút **Khóa nét + sáng** ở bước 0 (mục 2.3).
5. **Giữ tiêu cự cố định** (xem mục 2.3).

### 2.1 Tờ in marker
- **Marker** là ô vuông đen trắng kiểu mã QR nhỏ (ArUco, bộ `DICT_4X4_50`). Mỗi ô mang một **số id**. Chương trình nhìn ảnh là biết marker nào ở pixel nào (chính xác ~0,5 px), không phải bấm tay trên ảnh.
- **Nguyên lý:** camera thấy tâm marker id 3 ở pixel (u, v); robot chạm đầu chốt vào tâm marker id 3 cho ra (X, Y, Z). Khoảng 12 cặp như vậy đủ để tính phép đổi pixel → robot.
- **3 file, sinh cố định:** tạo lại bao nhiêu lần cũng ra y hệt (chúng lấy từ bộ mã, id, cỡ trong `cam2_config.yaml`). **Chỉ cần in 1 lần.** In lại khi giấy rách / bẩn / nhăn / bị khoan vào, hoặc khi có ai sửa id / bộ mã trong config.

| File | Nội dung | Cỡ thiết kế (300 dpi) | Dùng | Sau khi dùng |
|---|---|---|---|---|
| `markers_cham.png` | 12 marker id 0–11, cạnh 30 mm, dấu **+** xám ở tâm, chữ "id N" bên dưới | ~245 × 214 mm | dán trên **mặt gá phôi**, robot chạm tâm từng cái (bước 3) | bóc ra để đặt phôi, **cất** cho lần hiệu chuẩn sau |
| `markers_co_dinh.png` | 4 marker id 40–43 | ~245 × 88 mm | dán **vĩnh viễn** trên khung gá, chỗ robot và phôi không che; kiểm tra camera xê dịch (bước 5) | **không bóc**. Lỡ bóc / dán lại thì phải lưu lại mốc trôi |
| `charuco.png` | bàn cờ 9 × 6 ô (ô 25 mm) có marker nhỏ id 0–26 trong ô trắng | ~225 × 150 mm (có viền trắng) | dán lên **tấm phẳng cứng**, cầm nghiêng dưới camera (bước 1) | cất; dùng lại khi đổi camera / tiêu cự |

- **Tỉ lệ in không quan trọng.** Chương trình chỉ dùng **tâm** marker, tọa độ thật do robot chạm cho biết. Bàn cờ co đều cũng không làm sai phép đo ống kính. Máy in thu nhỏ cho vừa trang vẫn dùng được. **Không cần sửa `marker_mm`**: sửa rồi tạo lại tờ in sẽ ra tờ khác tờ đã in. (Dòng hướng dẫn trong GUI bước 0 còn ghi "đo lại cạnh, sửa marker_mm": bỏ qua dòng đó.)
- **Điều thật sự quan trọng:** giấy **phẳng**, không nhăn, không bóng (giấy mờ, đừng ép plastic bóng); bàn cờ dán trên tấm cứng phẳng tuyệt đối; marker đủ to để camera đọc được.
- 12 marker chạm có thể dán nguyên tờ, hoặc cắt rời rải khắp vùng khoan: rải rộng thì chính xác hơn ở mép vùng.
- Dấu **+** ở tâm là chỗ đầu chốt phải chạm.

### 2.1a Lưu ý khi in: khổ giấy, chế độ in, giấy
**Cách dễ nhất: in file PDF `PC_Code\calibration\cam2\print\cam2_markers_A4_doc.pdf`** (tạo 2026-12-22). File có 4 trang **A4 dọc**, nội dung đã xoay sẵn, kích thước thật 300 dpi:
- trang 1: marker chạm id 0–5;
- trang 2: marker chạm id 6–11;
- trang 3: marker cố định 40–43;
- trang 4: bàn cờ.

In PDF thì chọn **100 % / Actual size**, khổ A4, hướng **Dọc (Portrait)** mặc định. Mỗi trang có thước 100 mm: đo lại ra 100 mm là đúng cỡ (in nhỏ hơn vẫn dùng được). Các lưu ý về chế độ "Vừa trang" dưới đây chỉ áp dụng khi in thẳng file **PNG**.
Kích thước ảnh: `markers_cham` 2891 × 2524 px, `markers_co_dinh` 2891 × 1038 px, `charuco` 2657 × 1771 px (vẽ ở 300 dpi).

**Chế độ in: chọn "Vừa trang" (Fit), KHÔNG chọn "100 %".**
- File PNG **không ghi DPI** (đã kiểm). Chọn 100 % / Actual size thì Windows coi là 96 dpi: ảnh in ra to gấp ~3 lần và bị cắt mất marker.
- Vì tỉ lệ in không ảnh hưởng phép tính (mục 2.1), cứ để **vừa trang, giữ tỉ lệ**.
- Windows: mở PNG bằng **Photos** → Print → khổ **A4**, hướng **Ngang (Landscape)**, Fit = **"Shrink to fit / Vừa trang"**. Hoặc dùng **Paint** → File → Page setup → Scaling: **Fit to 1 by 1 page**, Landscape.
- **Không** chọn "Fill / Lấp đầy" (cắt mép, mất marker), "Poster / chia nhiều trang", hay kéo giãn khác tỉ lệ ngang–dọc.

**Khổ giấy:** **A4 ngang cho cả 3 tờ.** Vừa trang thì tờ 12 marker co còn ~93 % (marker ~28 mm, vẫn tốt); hai tờ kia gần đúng cỡ. Muốn đúng 30 mm thì dùng A3, nhưng không cần thiết.

**Chất lượng in:**
- Chế độ **đen trắng / grayscale**, chất lượng **Cao / Best**. **Tắt** "tiết kiệm mực / toner save / draft": marker phải **đen đặc**, không xám nhạt, không sọc.
- Máy **laser** là tốt nhất. In phun cũng được, nhưng phải để khô hẳn, không quệt nhoè.
- In xong kiểm tra: ô đen đặc, mép sắc, ô trắng không lấm mực, nhìn rõ dấu + xám nhỏ ở tâm.

**Giấy:**
- Giấy **mờ (matte)**, 80–120 g/m², hoặc bìa mờ. **Không** dùng giấy ảnh bóng, **không** ép plastic bóng: đèn chiếu vào bị loá, mất marker.
- Muốn chống bẩn / dầu cho marker cố định: dùng băng keo trong loại **mờ**, hoặc ép plastic **mờ**.
- Giấy dày hơn 0,1 mm (bìa ~0,2–0,3 mm): báo Claude chỉnh `paper_mm` trong `cam2_config.yaml`. Con số này chỉ dùng để ước lượng cao độ mặt gá; tọa độ chạm vẫn đúng.

**Cắt và dán:**
- Mỗi marker phải giữ **viền trắng** quanh ô đen, rộng ít nhất ~5 mm. Khi cắt rời đừng cắt sát mép đen: thiếu viền trắng thì camera không nhận ra.
- Dán **kín cả mặt** (keo xịt hoặc keo dán giấy), không chỉ dán 4 góc. Không phồng, không nhăn, không bong mép.
- **Bàn cờ ChArUco**: dán lên tấm **cứng, phẳng tuyệt đối** (mica, kính, MDF), keo xịt đều, không bọt khí. Tấm cong hoặc vênh làm sai phép đo ống kính.
- Không viết hay vẽ đè lên ô đen trắng. Ghi chú, nếu cần, viết ra ngoài viền trắng.

### 2.1b Chỗ dán 4 marker cố định (id 40–43)
**Tốt nhất:** 4 góc của **mặt gá phôi**, nằm **ngoài chỗ đặt phôi** nhưng **trong khung hình camera**, càng xa nhau càng tốt.

```
 ┌──────────── khung hình camera 2 ────────────┐
 │  ▣40                                   ▣41  │   ▣ = marker cố định
 │     ┌──────────────────────────────┐        │
 │     │                              │        │
 │     │    vùng đặt phôi / khoan     │        │
 │     │                              │        │
 │     └──────────────────────────────┘        │
 │  ▣43                                   ▣42  │
 └─────────────────────────────────────────────┘
```

**Tiêu chí, xếp theo mức quan trọng:**

| # | Tiêu chí | Vì sao |
|---|---|---|
| 1 | **Dán lên chính tấm gá phôi**, hoặc phần khung bắt bulông cứng với nó. **Không** dán lên kẹp, cữ chặn, tấm lót tháo rời được. | Kiểm tra trôi đo vị trí camera so với các marker này. Dán trên gá thì bắt được cả 2 trường hợp: camera bị đụng, hoặc gá bị xê dịch. |
| 2 | **Không bao giờ bị che** lúc robot ở HOME, **kể cả khi phôi đang nằm trên gá**. | Kiểm tra trôi đầu ca chụp lúc đã có phôi. Chỗ đặt phôi phải chừa 4 góc ra. |
| 3 | **Rải ra 4 góc**, càng xa nhau càng tốt. Không dồn vào một chỗ, không xếp thẳng hàng. | Marker xa nhau thì phát hiện tốt khi camera xoay nhẹ hoặc ảnh phóng to/thu nhỏ do tiêu cự đổi (mục 2.3). |
| 4 | **Cách mép ảnh ≥ 1 chiều rộng marker** (~3 cm). | Sát mép ảnh thì méo lớn; camera lệch nhẹ là marker bị cắt khỏi khung hình. |
| 5 | **Cùng độ cao với mặt gá**, hoặc gần như vậy. | Chương trình đổi pixel → mm theo độ cao mặt gá. Dán trên bậc cao/thấp hơn vài cm thì số mm báo ra hơi sai (suy luận: vài %), nhưng vẫn phát hiện được trôi. |
| 6 | **Xa chỗ phoi bắn và dầu**; tránh chỗ tay hay đặt dụng cụ, phôi. | Bẩn hoặc trầy thì không nhận ra marker. Muốn bảo vệ: băng keo trong loại **mờ** (không dùng loại bóng, vì loá). |
| 7 | **Không nằm trên đường robot đi xuống**, không gần giá thay mũi (Ga_dao). | Tránh đầu kẹp / mũi khoan quẹt vào. |

**Cách dán:** cắt mỗi marker kèm viền trắng ≥ 5 mm, dán **kín cả mặt** (keo xịt / keo giấy), phẳng, không bong mép. Không dán băng keo đè lên ô đen.

**Kiểm tra sau khi dán** (GUI bước 0 "Thử chụp", hoặc bước 2):
1. Robot ở **HOME**, đặt thử **một tấm phôi** lên gá đúng chỗ thường đặt, rồi chụp.
2. Phải thấy đủ **4 vòng xanh dương** (id 40–43), mỗi cái gần một góc ảnh.
3. Thiếu marker nào, hoặc marker gần chạm mép ảnh: dời vào trong rồi chụp lại.
4. Xong: **dán vĩnh viễn**. Lỡ bóc / dán lại thì chỉ cần **Lưu mốc trôi** lại (bước 5), ngay sau một lần hiệu chuẩn đạt.

**Chưa kiểm:** chưa có kích thước thật của gá Ga_phoi1, vị trí robot lúc HOME, và khung hình của camera thật. Phần trên là nguyên tắc chung, không phải tọa độ cụ thể. Có ảnh camera thật thì gửi Claude để chọn chỗ dán cụ thể.

### 2.2 Chọn chỉ số camera
- Windows đánh số camera đang cắm **0, 1, 2…**. Chương trình mở camera theo số này, không theo tên.
- Laptop có webcam: webcam thường là **0**, camera USB trên cột thường là **1**. Máy bàn không webcam: camera 2 thường là **0**.
- Số **có thể đổi** khi cắm sang cổng USB khác hoặc cắm thêm camera. Khi đó chọn lại.
- **Nhanh nhất (2026-12-23):** đặt tờ marker chạm lên mặt gá → bước 0 bấm **Tự tìm camera**: chương trình mở lần lượt 0–5, chọn camera thấy marker, tự lưu. Dòng lệnh: `tools\cam2_tool.py find --save`. Máy hiện tại: camera 2 = **số 0** (1920x1080); số 2 là camera khác.
- **Xem trực tiếp:** nút **▶ Xem trực tiếp** dưới khung ảnh (mọi bước): camera chạy liên tục ~30 hình/giây (MJPG), vòng xanh lá = marker chạm, xanh dương = marker cố định, xám = id khác (vd. bàn cờ); dòng dưới ảnh ghi số marker và độ nét. Dùng để căn khung, chỉnh đèn, đặt bàn cờ. Đang xem mà bấm **Chụp**: lấy trung bình 5 khung từ luồng này (0,3 s); bước 1 vẫn xem tiếp, bước khác thì dừng xem để giữ ảnh vừa chụp cho việc tìm marker / bấm chọn. Rời tab Camera 2 → tự tắt (nhả camera cho tab khoan).
- **Cách tìm tay trong GUI (CALIBRATION › ④ Camera 2, bước 0):** đặt số 1 → **Lưu** → **Thử chụp** (chương trình hỏi xác nhận trước khi mở camera). Thấy vùng khoan nhìn từ trên xuống là đúng. Thấy mặt bạn hoặc báo "không mở được camera" thì thử 0, rồi 2. Giá trị "chưa chọn" (−1) = chưa chọn camera nào.
- **Cách khác:** `.venv\Scripts\python.exe tools\cam2_tool.py list` mở lần lượt số 0–5, in ra số nào có camera và độ phân giải.
- Lúc chụp phải tắt phần mềm khác đang dùng camera đó (Zoom, app Camera của Windows), nếu không sẽ không mở được.

### 2.3 Giữ tiêu cự cố định
Phép đo ống kính (bước 1) chỉ đúng khi ảnh được tạo ra giống hệt lúc hiệu chuẩn.

**Khi nào bị đổi:**

| Nguyên nhân | Mức hay gặp |
|---|---|
| **Tự lấy nét (autofocus)**: webcam USB tự chỉnh nét liên tục, mỗi lần đổi nét ảnh phóng to/thu nhỏ một chút ("focus breathing") | **hay gặp nhất**, xảy ra mà không biết |
| **Vặn ống kính**: ống kính vặn tay (zoom / vòng nét) bị đụng tay hoặc rung làm xoay | camera công nghiệp, ống kính M12/CS |
| **Đổi độ phân giải** (1920x1080 → 1280x720…): ảnh có thể bị cắt khác | khi sửa `width/height` hoặc driver tự hạ |
| **Zoom số / chống rung / chỉnh méo** trong phần mềm camera | một số webcam bật sẵn |

Ước lượng (suy luận, chưa đo): camera cách mặt gá ~0,5 m, ảnh phóng 0,5–1 % làm mép vùng khoan (cách tâm ~150 mm) lệch **0,7–1,5 mm**, chiếm phần lớn ngưỡng 1,5 mm.

**Cách giữ nguyên:**
1. Tốt nhất dùng camera **nét cố định** (fixed focus), hoặc camera cho tắt autofocus.
2. **Tắt autofocus, khoá nét + phơi sáng (đã có, 2026-12-23).** Bước 0 bấm **Khóa nét + sáng** (khoảng 1 phút, giữ yên khung hình, tờ marker nằm trên mặt gá):
   - đo độ sáng lúc camera tự chỉnh, rồi chọn mức phơi sáng tay cho ảnh sáng bằng thế (không lấy số camera báo khi đang tự động: máy này báo −4 nhưng ảnh thật bằng mức −6);
   - tắt autofocus, quét nét 0..250, lấy giá trị nét nhất trên vùng marker;
   - ghi `camera.focus` / `camera.exposure` vào `cam2_config.yaml`; mỗi lần mở camera chương trình đặt lại 2 giá trị này.
   - Dòng lệnh: `tools\cam2_tool.py lock --save`; về tự động: nút **Về tự động** hoặc `cam2_tool.py unlock`.
   - Đã đo (camera cao ~65 cm): **focus 16, exposure −6**, nét bằng autofocus (774 / 780). Nét tốt trong khoảng focus 10–25.
   - **Dời camera / đổi độ cao / đổi đèn → khóa lại, rồi làm lại từ bước 1** (đổi nét = đổi ống kính).
3. **Ống kính vặn tay:** chỉnh nét xong siết vít khoá. Không có vít thì dán băng keo / nhỏ keo khoá ren.
4. **Giữ độ phân giải** 1920x1080 như config, không sửa nữa. Lệch kích thước ảnh với lúc đo ống kính thì bước 4 báo "CẢNH BÁO: ảnh … khác ống kính …".
5. **Tắt zoom số, chống rung, HDR, face tracking** trong phần mềm camera.
6. **Gắn camera chắc chắn** trên cột, không để dây kéo lệch. Đây là vị trí, không phải tiêu cự, nhưng cũng làm hỏng hiệu chuẩn.

**Làm sao biết bị đổi:** **Kiểm tra trôi** mỗi đầu ca (bước 5). Ảnh phóng to/thu nhỏ làm 4 marker cố định ở rìa gá dịch ra / vào tâm, nên lệch > 1,5 mm sẽ báo đỏ. Đây là suy luận, chưa thử với camera thật. Khi báo đỏ:
- chỉ camera bị xê dịch: làm lại bước 2–5;
- nghi tiêu cự đổi (vừa vặn ống kính, đổi độ phân giải, đổi camera): làm lại **cả bước 1**.

### 2.4 Danh sách kiểm tra buổi thử camera thật đầu tiên
- [ ] Ghi lại **tên / model camera**, có autofocus không, ống kính vặn được không.
- [ ] Tắt autofocus / zoom số / chống rung bằng phần mềm của hãng (nếu có). Không có cách tắt: ghi lại để Claude thêm vào code.
- [ ] Tìm chỉ số camera (mục 2.2), **Lưu**, **Thử chụp**. Ghi lại độ phân giải ảnh thực tế (dòng dưới ảnh). Khác 1920x1080 thì báo Claude.
- [ ] Nhìn ảnh: vùng khoan nằm trọn trong khung không? Marker (dán thử 1 tờ) có sắc nét không? Có bị loá đèn không?
- [ ] Bước 2 "Chụp + tìm marker": tìm đủ 16 marker chưa? Thiếu id nào?
- [ ] Chụp 2 lần cách nhau vài phút, không đụng gì, rồi **Kiểm tra trôi** giữa 2 ảnh (sau khi có hiệu chuẩn): nếu lệch tự nhiên > 0,2 mm là dấu hiệu autofocus đang chạy.
- [ ] Bước 1 (ChArUco) đạt rms < 0,5 px chưa?
- [ ] Bước 3–4 với robot thật: kiểm tra max bao nhiêu mm? Gửi kết quả (dòng ĐẠT / KHÔNG ĐẠT) cho Claude.
- [ ] Lỗi gì xảy ra: chụp màn hình + dòng log dưới cùng của tab.

## 2.5 Thông số camera 2 thật đã đo (2026-12-23)
Chương trình đọc từ `PC_Code/cam2_config.yaml` (mục `camera:`) và `PC_Code/calibration/cam2/cam2_intrinsics.json`. Dời camera / đổi độ cao / khóa lại nét → đo lại từ bước 1.

| Mục | Giá trị |
|---|---|
| Chỉ số camera | 0 (DirectShow), 1920×1080 |
| Độ cao tâm camera | ~650 mm so với mặt bàn, nhìn thẳng xuống |
| Nét / phơi sáng / cân bằng trắng | khóa focus 16, exposure −6, wb_temp 5100 K (đổi wb_temp → chụp lại ảnh gá trống) |
| Xem trực tiếp | MJPG 30 hình/giây |
| Bàn cờ (đo thật) | 9×6 ô, ô 21,7 mm, marker 15,62 mm (in thu ~86,8 %) |
| Ống kính | 24/24 ảnh, **rms 0,186 px** (đạt < 0,5) |
| Tiêu cự fx, fy | 1146,9 / 1149,3 px |
| Tâm ảnh cx, cy | 1009,1 / 569,5 px |
| Méo k1, k2, p1, p2, k3 | 0,0059 / −0,1119 / 0,0039 / 0,0018 / 0,2736 |
| Độ phân giải trên mặt gá | ~0,48 mm/pixel |

Lưu ý: góc ô cờ chỉ phủ phần giữa ảnh (x ~640–1600 px); 4 góc ảnh là ngoại suy. Gá phôi nằm trong vùng đã phủ.

### 2.6 Vẽ vùng làm việc lên gá trắng (để dán marker chạm)
- GUI: CALIBRATION › ④ Camera 2, tích **"Vẽ vùng làm việc lên gá trắng"** (dùng được cả khi xem trực tiếp, cập nhật ~2 lần/giây, lẫn ảnh tĩnh). Dòng lệnh: `cam2_tool.py plate --grab --out anh.png`.
- Chương trình tìm mặt trắng hình chữ nhật có 4 kẹp tím ở góc, rồi vẽ: viền gá (tím hồng), vùng robot với tới (xanh lá), lề an toàn 15 mm (nét đứt cam), 12 ô gợi ý dán marker chạm (xanh dương, số 0–11).
- Đây là **ước lượng**: giả định gá đặt đúng vị trí CAD (tâm X 0, Y 390; cạnh gần cách trục J1 290 mm). Nên đo lại khoảng cách này. Sau khi hiệu chuẩn bước 4 đạt, lớp vẽ tự chuyển sang dùng hiệu chuẩn thật.
- Không vẽ được khi: kẹp tím bị che (< 2 góc), mép gá bị giấy / vật đè lên, đổi gá khác kích thước. Kích thước, vị trí và ngưỡng màu chỉnh trong `cam2_config.yaml` mục `plate:`.

## 3. Hiệu chuẩn camera 2 – quy trình đầy đủ

Hiệu chuẩn = dạy chương trình đổi **pixel trên ảnh camera 2 → tọa độ robot X, Y (mm)**. Gồm 3 phần:

| Phần | Làm gì | Khi nào làm |
|---|---|---|
| **A. Ống kính** | đo méo ống kính bằng bàn cờ | 1 lần; làm lại khi đổi camera / độ phân giải / tiêu cự (mục 2.3) |
| **B. Vị trí camera ↔ robot** | robot chạm 12 marker, chương trình tính vị trí camera | lần đầu, và mỗi khi camera / cột / gá bị xê dịch |
| **C. Mỗi đầu ca** | kiểm tra trôi bằng 4 marker cố định | mỗi ca, trước khi khoan |

Tất cả làm ở GUI **CALIBRATION › ④ Camera 2**:
- bên trái là ảnh camera;
- bên phải là danh sách 6 bước (0–5); mỗi bước có khung vàng hướng dẫn, các nút và dòng kết quả;
- dòng trên cùng có dấu ✔ cho các phần đã xong;
- ô log ở dưới cùng ghi mọi thao tác.

Chương trình **không tự di chuyển robot**: mọi chuyển động là do bạn JOG tay ở VẬN HÀNH › ② JOG.

### 3.1 Cần chuẩn bị
- Bản in `cam2_markers_A4_doc.pdf`, in 100 % (mục 2.1a), 4 trang.
- Tấm cứng phẳng (mica / kính / MDF) khoảng A4, keo xịt hoặc keo giấy để dán bàn cờ (trang 4).
- Kéo, băng keo giấy, bút, giấy ghi chép.
- **Chốt nhọn**: thanh thép đầu nhọn kẹp vào ER11 thay mũi khoan. Ví dụ: một mũi khoan cũ mài nhọn, hoặc chốt định tâm.
- Thước kẹp (có đuôi đo sâu) hoặc bộ lá căn (feeler).
- Đèn bật như lúc làm việc thật. Camera đã gắn chắc, đã tắt autofocus nếu được (mục 2.3).

### 3.2 An toàn khi JOG robot thật
- **Spindle KHÔNG chạy** suốt quá trình hiệu chuẩn: kẹp chốt chứ không phải mũi khoan, và không bấm chạy spindle.
- PLC chỉ cho **1 kết nối MC**: tắt GX Works monitor, bỏ tích "Nghe nút RESET" ở đầu tab, không chạy lệnh CLI nào khác trong lúc JOG.
- Ở tab JOG phải bật ô **"Gửi xuống PLC THẬT"**. Mỗi bước JOG sẽ hỏi gõ **yes**. Robot phải ở trạng thái đã xác nhận gốc (D325 = 3), nếu không JOG bị chặn.
- **Bước JOG:** 0,2 / 0,5 / 1 / 2 / 5 / 10 / 20 / 50 mm (từ 2026-12-22; trước đó nhỏ nhất 2 mm). Đi xa dùng 10–50 mm, gần đích hạ dần 2 → 1 → 0,2 mm, mắt nhìn khe hở giữa đầu chốt và giấy. Mỗi bước vẫn phải gõ yes, nên bước 0,2 mm chỉ dùng cho vài bước cuối.
- Bước nhỏ chỉ chính xác nếu **luôn tiến về đích từ cùng một phía** (vd. luôn đi −Z khi hạ, luôn đi +X khi chỉnh X). Đổi chiều liên tục thì độ rơ hộp số có thể nuốt mất bước 0,2 mm. Độ rơ thật chưa đo [chưa kiểm chứng]. Robot thật chưa chạy bước 0,2 mm lần nào [chưa kiểm chứng].
- JOG giới hạn **200 mm tổng dịch** tính từ gốc jog. Bị chặn vì lý do này thì bấm **"Đặt gốc jog = vị trí này"** rồi đi tiếp.
- Luôn **nhấc chốt lên vài cm** trước khi JOG ngang sang chỗ khác.
- Tay luôn gần **nút dừng khẩn của tủ điện**. Chương trình chưa nối chân an toàn thật (IO_MAP trống).

### 3.3 Marker nào được có trong ảnh nào
⚠ Bàn cờ (trang 4) tự chứa marker **id 0–26**, **trùng** với marker chạm id 0–11 (trang 1–2). **Không bao giờ để bàn cờ và marker chạm cùng trong khung hình.** Marker cố định 40–43 (trang 3) không trùng gì, để nguyên lúc nào cũng được.

| Bước GUI | Ảnh | Phải có trong ảnh | **Không được** có |
|---|---|---|---|
| 0 Chuẩn bị | ảnh thử, không lưu | vùng khoan | – |
| 1 Ống kính | 15–25 ảnh mới | **chỉ bàn cờ** | marker chạm |
| 2 Tìm marker | 1 ảnh mới, robot ở HOME | 12 marker chạm + 4 marker cố định | bàn cờ, robot, tay, phôi, dụng cụ |
| 3 Chạm, 4 Tính | **dùng lại ảnh bước 2** | – | – |
| 5 Mốc trôi | ảnh bước 2 hoặc ảnh mới, robot ở HOME | 4 marker cố định | bàn cờ |

---

### 3.4 Phần A – Chuẩn bị và ống kính (bước 0, 1)

**A1. Dán marker cố định (trang 3).** Cắt 4 marker id 40–43, giữ viền trắng ≥ 5 mm. Dán **vĩnh viễn** ở 4 góc mặt gá phôi, ngoài chỗ đặt phôi, trong khung hình camera. Chi tiết chọn chỗ và cách kiểm tra: **mục 2.1b**.

**A2. Dán bàn cờ (trang 4)** lên tấm cứng phẳng, keo đều, không bọt, không cong.

**A3. Chọn camera (bước 0).**
1. Mở CALIBRATION › ④ Camera 2, chọn **0 · Chuẩn bị**.
2. Ô "Chỉ số camera 2": đặt **1** (laptop có webcam) hoặc **0** (máy bàn không webcam) → **Lưu** → **Thử chụp** → **Yes**.
3. Ảnh phải là **vùng khoan nhìn từ trên xuống**, và vùng khoan nằm trọn khung hình. Sai camera thì đổi số, Lưu, Thử chụp lại (mục 2.2).
4. Ghi lại độ phân giải hiện ở dòng dưới ảnh. Nên là 1920x1080.

**A4. Chụp bàn cờ (bước 1).** Chỉ làm lần đầu, hoặc khi đổi camera / tiêu cự.
1. Chọn **1 · Ống kính (ChArUco)**. Cất hoặc úp kín các tờ marker chạm (nếu đã dán thì phủ giấy lên).
2. Cầm tấm bàn cờ dưới camera, ở khoảng cao của mặt gá. **Giữ yên**, rồi bấm **Chụp ảnh bàn cờ**.
3. Trên ảnh hiện các dấu **+ xanh lá** nhỏ ở các góc ô cờ tìm được. Log ghi "Ảnh bàn cờ N: … góc → lưu". Nếu ghi "Ảnh bị bỏ" (dưới 8 góc) thì chụp lại: bàn cờ bị khuất, loá hoặc nhoè.
4. Lặp lại tới **15–25 ảnh đạt**, mỗi ảnh một tư thế khác nhau (kế hoạch 20 ảnh và nguyên lý: **mục 3.4a**):
   - đặt bàn cờ ở **giữa ảnh** và ở **4 góc ảnh**, kể cả sát mép;
   - **nghiêng** khoảng 20–30° theo các hướng (trái, phải, trước, sau);
   - vài ảnh hơi gần hơn, vài ảnh hơi xa hơn (vẫn phải nét).
5. Bấm **Tính ống kính**. **ĐẠT khi rms < 0,5 px.** Không đạt thì xem bảng xử lý ở mục 3.7, bấm **Xóa ảnh đã chụp** rồi chụp lại.
6. Xong thì **cất bàn cờ** ra khỏi vùng camera.

### 3.4a Bàn cờ: nguyên lý khử méo, cách xoay / nghiêng / đặt

**Nguyên lý (phương pháp Zhang, OpenCV `calibrateCamera`):**
- Chương trình coi camera là một "lỗ kim" có 4 thông số ống kính:
  - tiêu cự theo 2 chiều **fx, fy** (pixel);
  - **tâm quang cx, cy** (điểm trục ống kính cắt ảnh, thường gần giữa ảnh nhưng không đúng giữa).
- Cộng thêm 5 hệ số méo:
  - **méo xuyên tâm k1, k2, k3**: đường thẳng bị cong như thùng phuy hoặc gối, méo tăng nhanh ra **mép ảnh**;
  - **méo tiếp tuyến p1, p2**: thấu kính đặt hơi nghiêng so với cảm biến.
- Bàn cờ có hình học **biết trước**: ô 25 mm, góc ô nằm đúng trên lưới phẳng. Marker nhỏ trong ô trắng giúp biết góc nào là góc nào, kể cả khi chỉ thấy một phần bàn cờ.
- Mỗi ảnh cho một tập "điểm biết trước trên bàn cờ ↔ pixel đo được". Chương trình tìm bộ thông số ống kính (và tư thế bàn cờ trong từng ảnh) sao cho **chiếu lưới lý tưởng lên ảnh khớp nhất với góc đo được**. Sai số còn lại chính là **rms (px)**.
- Ống kính tốt rồi thì bước "pixel → tia sáng" ở phần B mới đúng, nhất là ở **mép vùng khoan**, nơi méo lớn nhất.

**Vì sao phải nghiêng và phủ góc ảnh:**

| Thiếu cái gì | Hậu quả | Cách tránh |
|---|---|---|
| Chỉ chụp **thẳng mặt** (bàn cờ song song cảm biến) | Không tách được "tiêu cự lớn + ở xa" với "tiêu cự nhỏ + ở gần": hai trường hợp cho ảnh gần như nhau. fx, fy sai, kéo theo cả cx, cy. | Có nhiều ảnh **nghiêng 20–35°**, theo **nhiều hướng khác nhau** |
| Chỉ nghiêng **một hướng** | cx hoặc cy bị lệch về một phía | nghiêng cả trái, phải, trước, sau, và chéo |
| Bàn cờ chỉ ở **giữa ảnh** | Méo ở mép không có dữ liệu, k1, k2, k3 đoán bừa. Giữa ảnh tốt nhưng mép sai vài mm. | Đặt bàn cờ ở **4 góc ảnh và sát 4 mép**. ChArUco cho phép bàn cờ **lòi một phần ra ngoài khung hình**: tận dụng để đưa góc ô cờ ra sát mép ảnh |
| Ảnh nhoè, bàn cờ cong | Góc đo sai, rms lớn, kết quả lệch | giữ yên khi chụp, tấm cứng phẳng, đèn đủ sáng |

**Cách đặt bàn cờ:**
- **Độ cao:** quanh **mặt gá phôi** (cao hơn mặt gá 0–10 cm), là vùng camera phải nét khi làm việc. Không đưa sát camera.
- **Cỡ trong ảnh:** bàn cờ chiếm khoảng **1/4–1/2 chiều rộng ảnh**. Nhỏ quá thì ít điểm, khó thấy méo; to quá thì không đưa được ra từng góc.
- **Nét:** phải nét (giữ nguyên nét như lúc làm việc, mục 2.3). Không chỉnh lấy nét trong lúc chụp.
- **Đèn:** khi nghiêng, bàn cờ dễ loá. Đổi góc nghiêng một chút, hoặc che bớt đèn, nếu thấy vùng trắng bị loá.
- **Camera đứng yên**: chỉ di chuyển bàn cờ.
- **Không nghiêng quá ~45°**: các ô bị ép dẹt, chương trình không tìm ra góc.

**Kế hoạch chụp mẫu, khoảng 20 ảnh** (mỗi dòng 1 ảnh, bấm "Chụp ảnh bàn cờ" sau mỗi lần đặt và giữ yên):

| # | Vị trí trong ảnh | Tư thế |
|---|---|---|
| 1 | giữa | phẳng (song song mặt gá) |
| 2 | giữa | nghiêng ~30°, mép trái nâng lên |
| 3 | giữa | nghiêng ~30°, mép phải nâng lên |
| 4 | giữa | nghiêng ~30°, mép trước nâng lên |
| 5 | giữa | nghiêng ~30°, mép sau nâng lên |
| 6 | giữa | xoay trong mặt phẳng ~45° (như hình thoi), phẳng |
| 7 | góc trên-trái | phẳng, đẩy sát / hơi lòi ra góc ảnh |
| 8 | góc trên-phải | phẳng, sát góc |
| 9 | góc dưới-trái | phẳng, sát góc |
| 10 | góc dưới-phải | phẳng, sát góc |
| 11 | góc trên-trái | nghiêng ~25°, hướng về giữa ảnh |
| 12 | góc trên-phải | nghiêng ~25°, hướng về giữa ảnh |
| 13 | góc dưới-trái | nghiêng ~25°, hướng về giữa ảnh |
| 14 | góc dưới-phải | nghiêng ~25°, hướng về giữa ảnh |
| 15 | sát mép trái (giữa chiều cao) | phẳng |
| 16 | sát mép phải | phẳng |
| 17 | sát mép trên | phẳng |
| 18 | sát mép dưới | phẳng |
| 19 | giữa | nghiêng chéo ~30° (góc trái-trước nâng lên) |
| 20 | giữa | cao hơn mặt gá ~8–10 cm, phẳng (vẫn nét) |

Thêm vài ảnh bất kỳ (xoay 90°, nghiêng chéo khác) cũng tốt. Tổng **15–25 ảnh đạt** là đủ.

**Đọc kết quả:**
- **rms < 0,5 px: ĐẠT.** Thường đạt 0,2–0,4 px với bàn cờ phẳng và ảnh nét. Mô phỏng cho 0,17 px.
- rms ≥ 0,5 px: xem bảng ở mục 3.7. Hay gặp nhất là ảnh nhoè, bàn cờ cong, autofocus đổi nét giữa các ảnh.
- **rms thấp chưa chắc đã đúng:** nếu toàn chụp ở giữa ảnh, rms vẫn thấp nhưng méo ở mép sai. Vì vậy **phải có các ảnh 7–18** (góc, mép).
- Kết quả thật sự của ống kính lộ ra ở **phần B**: sai số "kiểm tra" ở các điểm **mép vùng khoan**. Nếu điểm mép lệch nhiều hơn hẳn điểm giữa, quay lại chụp thêm ảnh bàn cờ ở góc / mép rồi tính lại.
- Chương trình hiện dùng đủ 5 hệ số méo (k1, k2, p1, p2, k3) [đọc code]. Thiếu ảnh ở góc thì k3 dễ "khớp quá đà", làm mép ảnh sai: thêm lý do để phủ góc.

### 3.5 Phần B – Vị trí camera ↔ robot (bước 2, 3, 4)

**Ý tưởng:** có 12 cặp "điểm robot (X, Y, Z) ↔ tâm marker trên ảnh (u, v)". Đưa chốt trúng tâm một marker đã dán sẵn bằng JOG thì phải bấm nhiều bước 0,2 mm, mỗi bước gõ yes, rất chậm. Nên ta làm ngược lại: **robot đứng yên, bạn trượt marker cho dấu + nằm đúng dưới đầu chốt**, rồi dán chặt. Sau đó mới chụp ảnh tìm marker.

**B1. Chuẩn bị marker chạm.** Cắt rời 12 marker id 0–11 (trang 1–2), mỗi cái giữ viền trắng ≥ 5 mm.

**B2. Kẹp chốt và đo độ nhô.**
1. Kẹp chốt nhọn vào ER11, thẳng, không đảo (quay tay xem đầu nhọn có vẽ vòng không).
2. Dùng thước kẹp đo **độ nhô** = khoảng cách từ **mặt kẹp** tới **đầu nhọn** (mm). Ghi lại, ví dụ 50,0 mm.
3. Trên GUI bước 3, nhập số này vào ô **Độ nhô chốt**.

**B3. Chọn 12 vị trí** rải đều **khắp vùng khoan**, ví dụ lưới 4 cột × 3 hàng. Có cả điểm sát mép vùng, vì điểm ở mép quyết định độ chính xác ở mép. Vùng khoan là vùng đường viền ở tab VẬN HÀNH › ⑤ Khoan. Các điểm cách nhau ≥ 40 mm, để marker không chồng lên nhau.

**B4. Với từng marker id 0 → 11** (ghi chép ra giấy theo mẫu ở cuối mục):
1. JOG (bước lớn) chốt tới trên vị trí đã chọn, cao hơn mặt gá vài cm. Nhanh hơn: ở bước 3 của wizard, khung **Đưa robot tới trên vùng làm việc**: nhập X, Y rồi bấm **Đưa robot tới**: đầu chốt lên cách mặt gá 100 mm (nâng thẳng nếu đang thấp, rồi PTP). Chạy thật chỉ khi ô "Gửi xuống PLC THẬT" ở tab JOG đang bật, hỏi yes, cần D325 = 3. Không kiểm va chạm cột camera: bấm thử ở mô phỏng trước.
2. Hạ Z bằng bước nhỏ dần (10 → 2 → **cuối cùng 0,2 mm**, luôn đi −Z), tới khi đầu chốt **cách mặt gá khoảng 0,2–1 mm và chưa chạm**. Không để chốt đè xuống gá.
3. Bấm **Đọc điểm** ở tab JOG. Ghi lại **X, Y, Z** (mặt kẹp) hiện ở ô bên dưới.
4. Luồn marker id tương ứng vào dưới đầu chốt. Trượt cho **dấu + xám ở tâm nằm đúng dưới đầu nhọn**. Nhìn từ **2 phía vuông góc** (trước và bên), lệch dưới ~0,3 mm.
5. Dán chặt marker bằng băng keo ở **viền trắng ngoài cùng**, không dán lên ô đen. Kiểm tra lại dấu + vẫn đúng dưới đầu chốt.
6. Đo **khe hở** giữa đầu chốt và mặt giấy bằng lá căn hoặc đuôi đo sâu của thước kẹp. Ghi lại, ví dụ 1,2 mm.
7. Tính **Z nhập = Z đọc − khe**. Đây là Z mặt kẹp nếu đầu chốt chạm đúng mặt giấy.
8. **Nhấc chốt lên vài cm** rồi sang vị trí kế tiếp.

**B4b. Cách khác: giữ nguyên tờ A4, không cắt marker.** Dùng được, nhưng phải đo độ lệch.
- *Vì sao khác B4:* tờ dán cố định thì không trượt từng marker xuống dưới chốt được. Robot phải **đi tới** tâm từng marker. Với bước 0,2 mm, đầu chốt có thể tới cách tâm ≤ 0,1 mm mỗi trục, nhưng mỗi marker tốn nhiều bước yes.
- *Hai cách:* (a) JOG bước 0,2 mm cho đầu chốt trúng dấu + (nhìn 2 phía), khi đó dX = dY = 0; hoặc (b) dừng ở bước 1–2 mm gần tâm rồi **đo độ lệch đầu chốt so với dấu + và bù vào X, Y** (nhanh hơn). Lệch ~1 mm mà không bù thì sai số kiểm tra cộng dồn với sai số khác có thể vượt ngưỡng 1,5 mm, ra KHÔNG ĐẠT (suy luận).
- *Trang in:* 2 tờ (trang 1: id 0–5, trang 2: id 6–11). Mỗi tờ có 6 marker, lưới 3 × 2, tâm cách nhau ~55 mm theo chiều ngang và ~63 mm theo chiều dọc (in 100 %). Mỗi tờ chỉ phủ khoảng 110 × 63 mm, nên **đặt 2 tờ xa nhau** để phủ vùng khoan: cạnh nhau hoặc trên–dưới, có điểm gần mép vùng.

Làm như sau:
1. **Dán tờ thẳng theo trục robot.** Đặt mép tờ song song với trục X của robot. Kiểm tra: hạ chốt sát giấy, JOG +X vài bước, đầu chốt phải chạy dọc theo hàng marker. Dán **kín 4 mép** tờ cho phẳng, không phồng giữa tờ.
2. Với từng marker: JOG chốt tới gần (hoặc trúng, nếu dùng bước 0,2 mm) tâm dấu +. Hạ Z tới khi đầu chốt cách giấy 0,2–1 mm, chưa chạm. Bấm **Đọc điểm**, ghi **X, Y, Z**.
3. **Đo độ lệch** từ đầu chốt tới tâm dấu + theo 2 hướng robot. Dùng thước kẹp (mỏ nhọn) hoặc kính lúp có vạch:
   - **dX** = tâm + nằm về phía **+X** của đầu chốt bao nhiêu mm. Nằm về phía −X thì ghi số âm.
   - **dY** = tương tự theo +Y.
4. **Đo khe** Z như B4.6.
5. **Nhập:** X = X đọc + dX, Y = Y đọc + dY, Z (mặt kẹp) = Z đọc − khe.
6. Nhấc chốt lên rồi sang marker kế tiếp.

- *Mẹo cho dễ đo:* JOG sao cho đầu chốt nằm **đúng trên một vạch** của dấu + (ví dụ vạch ngang). Khi đó chỉ còn phải đo một chiều.
- *Độ chính xác:* phụ thuộc vào việc đo dX, dY (đo được ±0,2–0,3 mm thì tốt). Cách B4 (trượt marker) vẫn chính xác và nhanh hơn, vì không phải đo lệch.
- *Mẫu ghi chép (mục 3.10):* thêm 2 cột dX, dY.
- *Lưu ý:* tờ to dễ phồng ở giữa; cả tờ phải nằm phẳng sát mặt gá. Dán tờ **sau** khi xong phần A (bàn cờ), vì marker chạm trùng id với bàn cờ.

**B5. Chụp và tìm marker (bước 2).**
1. Đưa robot về **HOME**, ra khỏi vùng nhìn. Không để tay, dụng cụ hay bàn cờ trong khung hình.
2. Chọn **2 · Tìm marker** → **Chụp + tìm marker**.
3. Marker chạm hiện **vòng xanh lá** + id, marker cố định hiện **vòng xanh dương** + id. Dòng kết quả phải ghi "Marker chạm thiếu: không".
4. Thiếu marker nào: chỉnh đèn chống loá, dán phẳng lại, rồi chụp lại.
5. Ảnh lưu `markers_anh.png`. **Từ đây tới hết bước 5 không chạm vào camera, cột, gá, marker.**

**B6. Nhập cặp (bước 3).**
1. Chọn **3 · Chạm marker**. Bảng liệt kê các id tìm thấy. Marker đang chọn có **vòng vàng to** trên ảnh.
2. Kiểm tra ô **Độ nhô chốt** đúng số đã đo ở B2.
3. Với từng id: bấm dòng id đó trong bảng, nhập **X**, **Y** và **Z (mặt kẹp) = Z nhập** đã tính ở B4.7, rồi bấm **Ghi cặp ✓**.
   - Nếu vừa đọc điểm ở JOG cho đúng marker đó và khe = 0, có thể bấm **Lấy điểm vừa đọc ở JOG** thay cho gõ tay. Nút này chỉ lấy **điểm đọc gần nhất**.
4. Marker đã ghi có dấu ✓. Nhập sai thì bấm dòng đó, sửa, rồi Ghi lại (cặp cũ bị thay), hoặc bấm **Xóa cặp**.
5. Cần **≥ 6 cặp**. Nên đủ **12**: từ 9 cặp trở lên chương trình mới giữ lại 3 cặp để kiểm tra.

**B7. Tính và kiểm tra (bước 4).**
1. Chọn **4 · Tính & kiểm tra** → **Tính hiệu chuẩn**.
2. Đọc dòng kết quả:
   - **ĐẠT / KHÔNG ĐẠT**;
   - "giữ kiểm tra id […]": 3 cặp **không dùng khi tính**, dùng để chấm điểm;
   - **Kiểm tra: max … mm**. **ĐẠT khi ≤ 1,5 mm (cam2_config.yaml max_error_mm, nới từ 1 mm ngày 2026-12-22).**
3. Trên ảnh, mỗi cặp có một **dấu + đỏ**, là vị trí robot chiếu ngược lên ảnh. Dấu này phải **trùng tâm vòng xanh**.
4. Ở bảng bước 3, cột **Lệch (mm)** cho sai số từng cặp: xanh là tốt, đỏ là > 1,5 mm.
5. ĐẠT: kết quả được cài vào `cam2_calib.json`, tab Khoan dùng ngay (dòng xanh "ĐÃ HIỆU CHUẨN"). Bản cũ được giữ, có nút **Khôi phục bản trước**.
6. KHÔNG ĐẠT: kết quả chỉ lưu `cam2_calib_khongdat.json` để xem, bản đang dùng giữ nguyên. Xem mục 3.7, sửa cặp sai, rồi Tính lại.

### 3.5a Nguyên lý quy đổi pixel → tọa độ robot (có công thức)

Nguồn: `robot/cam2/model.py`, `robot/cam2/calibrate.py` [đọc code]. Số liệu mô phỏng ghi rõ; với camera thật chưa đo.

**1. Ba hệ tọa độ**

| Hệ | Gốc | Trục | Đơn vị |
|---|---|---|---|
| Robot $\{R\}$ | tâm chân đế robot (theo động học thuận) | $z$ hướng lên | mm |
| Camera $\{C\}$ | tâm quang của ống kính | $z_c$ theo trục quang, hướng ra phía trước; $x_c$ sang phải ảnh; $y_c$ xuống dưới ảnh | mm |
| Ảnh | góc trên-trái ảnh | $u$ sang phải, $v$ xuống dưới; tâm pixel là số nguyên (quy ước OpenCV) | pixel |

Hệ camera **không cần đặt bằng tay**: nó gắn sẵn với ống kính. Hiệu chuẩn chỉ đi tìm phép biến đổi giữa $\{C\}$ và $\{R\}$ (mục 9).

**2. Mô hình chiếu thuận: điểm robot → pixel**

Điểm $P=(X,Y,Z)$ trong hệ robot được chuyển sang hệ camera bằng phép quay $R$ (ma trận 3×3) và phép tịnh tiến $t$:

$$P_c = R\,P + t = (X_c, Y_c, Z_c)$$

Chiếu lên mặt phẳng ảnh chuẩn hoá (cách tâm quang 1 đơn vị):

$$x' = X_c/Z_c,\qquad y' = Y_c/Z_c,\qquad r^2 = x'^2 + y'^2$$

Méo ống kính: 3 hệ số méo xuyên tâm $k_1,k_2,k_3$ và 2 hệ số méo tiếp tuyến $p_1,p_2$:

$$x'' = x'(1+k_1r^2+k_2r^4+k_3r^6) + 2p_1x'y' + p_2(r^2+2x'^2)$$
$$y'' = y'(1+k_1r^2+k_2r^4+k_3r^6) + p_1(r^2+2y'^2) + 2p_2x'y'$$

Đổi ra pixel bằng ma trận nội tham $K$ (tiêu cự $f_x,f_y$ và tâm quang $c_x,c_y$, đơn vị pixel):

$$u = f_x\,x'' + c_x,\qquad v = f_y\,y'' + c_y,\qquad K=\begin{bmatrix}f_x&0&c_x\\0&f_y&c_y\\0&0&1\end{bmatrix}$$

- **Phần A** (bàn cờ, mục 3.4a) tìm $K$ và $(k_1,k_2,p_1,p_2,k_3)$. Các số này thuộc về ống kính, không phụ thuộc camera đặt ở đâu.
- **Phần B** (chạm marker) tìm $R, t$: camera đặt ở đâu, nhìn hướng nào so với robot. Đổi chỗ camera thì chỉ làm lại phần B.

**3. Phần B tìm $R, t$ như thế nào (bài toán PnP)**

- Mỗi marker chạm cho một cặp: $P_i$ = điểm đầu chốt (mm, hệ robot) ↔ $(u_i,v_i)$ = tâm marker trên ảnh (pixel).
  - $P_i$ lấy từ robot: X, Y, Z mặt kẹp đọc ở JOG (động học thuận tính từ xung Md.20), trừ độ nhô chốt theo trục Z, trừ khe đo được.
  - $(u_i,v_i)$ lấy từ bước 2 (OpenCV tìm 4 góc marker ArUco chính xác dưới pixel; tâm = giao 2 đường chéo, vẫn đúng khi camera nhìn xiên).
- Ẩn số: 6 số (3 góc quay của $R$, 3 thành phần của $t$). Mỗi cặp cho 2 phương trình ($u$ và $v$). Về lý thuyết 3 cặp là đủ; chương trình đòi **≥ 6** để tính, và giữ riêng 3 cặp để kiểm tra (nên đủ 12).
- Chương trình tìm $R,t$ sao cho tổng bình phương sai số chiếu lại là nhỏ nhất:

$$\min_{R,t}\ \sum_i \big\|\,\pi(R\,P_i+t) - (u_i,v_i)\,\big\|^2$$

  với $\pi(\cdot)$ là toàn bộ mục 2 (chia $Z_c$, méo, nhân $K$). Các bước trong code:
  1. **SQPnP** (`cv2.SOLVEPNP_SQPNP`) cho nghiệm ban đầu tốt nhất toàn cục.
  2. **RANSAC**: cặp nào chiếu lại lệch hơn `ransac_px` = 3 px bị loại, coi như chạm nhầm.
  3. **Levenberg–Marquardt** (`solvePnPRefineLM`) tinh chỉnh trên các cặp tốt.
- Kết quả phụ: **sai số chiếu lại (px)** trên các cặp dùng để tính.

**4. Chiều ngược: pixel → điểm robot (dùng khi bấm chọn điểm khoan)**

Một camera không biết độ sâu: mỗi pixel ứng với **một tia sáng**, không phải một điểm. Muốn ra điểm, phải biết điểm nằm trên **mặt phẳng nào** ($z = z_0$).

1. **Khử méo:** $(u,v) \to (x',y')$, tức giải ngược mục 2 bằng lặp (`cv2.undistortPoints`).
2. **Tia trong hệ camera:** $d_c = (x', y', 1)$. Đổi sang hệ robot: $d = R^{\mathsf T} d_c$.
3. **Tâm camera trong hệ robot:** $C = -R^{\mathsf T} t$.
4. **Cắt tia với mặt $z=z_0$:**

$$s = \frac{z_0 - C_z}{d_z},\qquad (x, y) = (C_x, C_y) + s\,(d_x, d_y)$$

Chọn $z_0$:
- **Mặt gá** `plate_z` = trung vị z đầu chốt của các cặp chạm − độ dày giấy (0,1 mm), hoặc `plate_z_mm` nếu đặt trong `cam2_config.yaml`. Theo CAD, mặt gá = 103 mm.
- **Mặt phôi** khi khoan = mặt gá + độ dày phôi (ván ép, PVC foam 123 mm, loại 15 mm: 118 mm). Chương trình luôn cắt tia với **đúng mặt phôi**. Nếu dùng nhầm mặt gá cho điểm trên mặt phôi, điểm xa tâm ảnh lệch tới 6,5 mm (mô phỏng). Vì vậy không dùng một phép biến đổi phẳng (homography) cố định cho mọi độ cao.

Độ phân giải trên mặt $z$: $\ \text{mm/px} \approx |C_z - z|/f_x$ (GUI in ra sau khi tính).

**5. Bù affine dư $A$ (tự động, khi có ≥ 8 cặp tốt)**

Sau mục 4 còn sai số nhỏ có hệ thống (thước robot, méo còn sót). Chương trình tìm ma trận $A$ (2×3) bằng bình phương tối thiểu:

$$\begin{bmatrix}x\\y\end{bmatrix}_{\text{đúng}} \approx A\begin{bmatrix}x_{\text{tia}}\\y_{\text{tia}}\\1\end{bmatrix}$$

$A$ **chỉ được giữ nếu** sai số trên 3 cặp kiểm tra nhỏ hơn so với khi không dùng $A$. Báo cáo ghi "bù affine có / không".

**6. Chỉnh tay (trim), làm sau cùng, trong hệ robot**

$$p' = R_z(\theta)\,(p - p_{\text{pivot}}) + p_{\text{pivot}} + (\Delta x, \Delta y)$$

$\theta$ = `rot_z_deg`, $(\Delta x,\Delta y)$ = `offset_x_mm`, `offset_y_mm`, pivot mặc định (0, 390). Các số nằm trong `cam2_config.yaml` mục `trim`, cách chỉnh ở mục 4.

**Tóm tắt chuỗi quy đổi:**

$$(u,v)\ \xrightarrow{\text{khử méo}}\ (x',y')\ \xrightarrow{R^{\mathsf T}}\ \text{tia}\ \xrightarrow{\cap\, z=z_0}\ (x,y)_{\text{tia}}\ \xrightarrow{A}\ (x,y)\ \xrightarrow{\text{trim}}\ (x,y)_{\text{robot}}$$

**7. Kiểm tra: sai số tính thế nào**

- 3 cặp kiểm tra được chọn rải từ gần tâm ra xa, nhưng **không** lấy 4 điểm ngoài cùng (giữ chúng để tính, vì điểm biên quyết định độ chính xác ở mép).
- Sai số mỗi cặp = khoảng cách trên mặt phẳng giữa điểm quy đổi từ pixel và điểm robot đã chạm:

$$e_i = \big\|\,\text{to\_robot}(u_i,v_i,z_i) - (x_i,y_i)\,\big\|$$

- **ĐẠT** khi $\max e_i \le$ `max_error_mm` = 1,5 mm. Có dưới 9 cặp thì không còn cặp kiểm tra; khi đó chương trình xét trên chính các cặp đã dùng để tính (kém tin cậy hơn).
- Mô phỏng (ảnh tổng hợp, nhiễu chạm 0,15 mm): kiểm tra lớn nhất 0,42–0,45 mm, chiếu lại 0,32–0,36 px.

**8. Kiểm tra trôi**

- Lúc vừa hiệu chuẩn: lưu pixel tâm 4 marker cố định $(u_k,v_k)^{\text{gốc}}$.
- Mỗi ca: tìm lại $(u_k,v_k)^{\text{nay}}$, quy đổi cả hai về mặt gá theo mục 4–5 (không trim), lấy khoảng cách mm. Lớn nhất > `drift_max_mm` = 1,5 mm nghĩa là camera hoặc gá đã xê dịch so với lúc hiệu chuẩn.

**9. Vì sao không phải "đặt hệ tọa độ cho camera" bằng tay**

- Ảnh webcam chỉ là lưới pixel. Hệ $\{C\}$ được định nghĩa sẵn bởi ống kính, không có gì để đặt.
- Mối liên hệ $\{C\}\leftrightarrow\{R\}$ ($R, t$, cùng $K$, méo, $A$) do phần A + B **tự tính từ dữ liệu** và lưu trong `calibration/cam2/cam2_calib.json`. Camera lắp nghiêng, xoay hay lệch tâm thế nào cũng được, chỉ cần nhìn thấy vùng khoan.
- Chương trình dùng file này mỗi khi cần quy đổi: bấm điểm trên ảnh ra X, Y (tab Khoan, bước 5), vẽ đường viền vùng khoan lên ảnh (chiều ngược: robot → pixel), kiểm tra trôi.
- Hệ robot là hệ của chính robot (động học thuận, `config.ini`). Vì $P_i$ đọc từ robot, sai số của robot ở vùng khoan (độ rơ, sai lệch chiều dài khâu, gốc) **một phần được hấp thụ** vào $R,t$ và $A$ (suy luận). Đổi gốc robot hoặc thông số động học thì phải làm lại phần B.

### 3.6 Mốc trôi và đối chiếu (bước 5)
1. Ngay sau khi ĐẠT: chọn **5 · Mốc trôi & đối chiếu** → **Lưu mốc trôi (ảnh hiện tại)**. Dùng ảnh bước 2, nếu không ai đụng camera; không thì chụp lại với robot ở HOME. Phải thấy đủ **4/4** marker cố định.
2. **Đối chiếu bằng mắt:**
   1. Ô "Đối chiếu trên mặt z" để bằng mặt gá (tự điền sau bước 4).
   2. Bấm 1 điểm bất kỳ trên mặt gá trong ảnh, ví dụ góc một marker: hiện **dấu + tím** và **X, Y**.
   3. JOG chốt tới X, Y đó, hạ gần mặt gá, xem đầu chốt có trúng chỗ đã bấm không. Thử 2–3 điểm, trong đó có điểm ở mép vùng.
3. Bóc **12 marker chạm** ra (cất lại cho lần sau) để đặt phôi. **Giữ nguyên 4 marker cố định.**
4. Tháo chốt, lắp lại mũi khoan / cho robot về chế độ thay mũi như bình thường.

### 3.7 Xử lý khi không đạt

| Hiện tượng | Nguyên nhân hay gặp | Cách xử lý |
|---|---|---|
| Thiếu marker khi tìm | đèn loá, giấy nhăn / bóng, bị che, ảnh mờ, marker quá nhỏ trong ảnh | chỉnh đèn, dán phẳng, giấy mờ, lấy nét / khoá nét |
| Thấy marker lạ, id lẫn lộn | bàn cờ nằm trong ảnh | cất bàn cờ, chụp lại |
| Ống kính rms ≥ 0,5 px | ảnh nhoè do rung tay, bàn cờ cong, ít ảnh nghiêng / ít ảnh ở góc, autofocus đổi nét | giữ yên khi chụp, tấm cứng hơn, thêm ảnh ở góc và nghiêng, tắt autofocus |
| "solvePnP không hội tụ" hoặc mọi cặp lệch lớn | gõ nhầm id (2 cặp đổi chỗ), sai X/Y, sai độ nhô chốt, chưa làm phần A (đang dùng ống kính giả lập), độ phân giải khác lúc đo ống kính | kiểm tra bảng bước 3 so với giấy ghi; làm phần A; xem log có "CẢNH BÁO: ảnh … khác ống kính" không |
| 1–2 cặp lệch đỏ, còn lại xanh | marker bị xê dịch khi dán, đo khe sai, gõ nhầm số | sửa hoặc xóa cặp đó (vẫn còn ≥ 9 cặp), Tính lại |
| Các cặp đều lệch 0,5–1,5 mm | đo khe Z thiếu chính xác, autofocus, giấy phồng | đo lại khe, khoá nét, dán lại phẳng |
| Kiểm tra trôi > 1,5 mm | camera / cột / gá bị đụng, hoặc tiêu cự đổi | làm lại phần B (và phần A nếu tiêu cự đổi) |

### 3.8 Phần C – Mỗi đầu ca
1. Robot ở HOME. Phôi có thể đang nằm trên gá, chỉ cần **4 marker cố định không bị che**.
2. CALIBRATION › ④ Camera 2 → **5 · Mốc trôi & đối chiếu** → **Kiểm tra trôi (chụp mới)**.
3. **"OK – camera không xê dịch"** (≤ 0,5 mm): khoan bình thường.
4. **"CAMERA BỊ XÊ DỊCH"**: làm lại phần B (B1–B7) và Lưu mốc trôi. Nếu nghi tiêu cự đổi thì làm cả phần A.
5. Khoan thử thấy lỗ **lệch đều** một chiều dù trôi OK: dùng chỉnh tay (mục 4).

### 3.9 Khi nào làm lại phần nào

| Chuyện xảy ra | Làm lại |
|---|---|
| Đụng camera, cột, gá; tháo lắp camera | B + Lưu mốc trôi |
| Bóc / dán lại marker cố định | Lưu mốc trôi (ngay sau một lần B đạt) |
| Đổi camera, đổi độ phân giải, vặn ống kính / đổi nét | A + B + Lưu mốc trôi |
| Kiểm tra trôi báo đỏ | B (+ A nếu nghi tiêu cự) |
| Lỗ lệch đều nhỏ, trôi OK | chỉnh tay (mục 4), không cần hiệu chuẩn lại |

### 3.10 Mẫu ghi chép (phần B)
Độ nhô chốt: ______ mm.

| id | X đọc | Y đọc | Z đọc (mặt kẹp) | Khe (mm) | dX | dY | **X nhập = X đọc + dX** | **Y nhập = Y đọc + dY** | **Z nhập = Z đọc − khe** |
|---|---|---|---|---|---|---|---|---|---|
| 0 | | | | | | | | | |
| 1 | | | | | | | | | |
| … | | | | | | | | | |
| 11 | | | | | | | | | |

dX, dY chỉ dùng cho cách giữ nguyên tờ (B4b). Với cách B4 (trượt marker) thì để dX = dY = 0.

### 3.11 Chế độ tập
Nút **Ảnh tập (giả lập)** và **Điền tọa độ đúng** đã bỏ khỏi GUI ngày 2026-12-28.

### 3.12 Dùng dòng lệnh thay GUI
Lệnh `.venv\Scripts\python.exe tools\cam2_tool.py …` cho ra cùng các file trong `calibration\cam2\`:
- `sheet`: tạo tờ in;
- `list`: liệt kê camera;
- `grab --out calibration\cam2\charuco\01.png`: chụp 1 ảnh bàn cờ;
- `intrinsics --images "calibration\cam2\charuco\*.png"`: tính ống kính;
- `detect --grab`: tìm marker;
- `touch --id 3 --x 12.3 --y 401.2 --z 151.4 --pin 50`: ghi cặp. `--z` là Z nhập (mặt kẹp, đã trừ khe), `--pin` là độ nhô chốt;
- `pairs` / `pairs --drop 3`: xem / xóa cặp;
- `extrinsics`: tính vị trí camera;
- `drift-ref --grab`: lưu mốc trôi;
- `drift --grab`: kiểm tra trôi;
- `px2robot`: đổi pixel → X, Y.

Lưu ý: khác với GUI, lệnh `extrinsics` luôn ghi `cam2_calib.json` kể cả khi KHÔNG ĐẠT. Xem kỹ dòng kết quả.

## 4. Chỉnh tay: dịch X, Y và xoay z
Dùng khi đã hiệu chuẩn nhưng khoan thử thấy lỗ **lệch đều**. Khung chỉnh trên GUI đã bỏ (28/12); chỉ còn sửa trong `cam2_config.yaml` mục `trim:` (đang để 0), tên khóa ghi trong ngoặc.

| Hiện tượng (đo trên phôi nháp) | Chỉnh |
|---|---|
| Mọi lỗ lệch cùng một lượng, ví dụ +0,4 mm theo X | `dX = −0,4` (`offset_x_mm`, ngược dấu với độ lệch) |
| Lệch theo Y | `dY` (`offset_y_mm`) tương tự |
| Lệch tăng dần khi càng xa tâm, theo kiểu quay | `Xoay z` (`rot_z_deg`, độ) = độ lệch vuông góc (mm) ÷ khoảng cách tới tâm xoay (mm) × 57,3, ngược dấu. Dương = ngược chiều kim đồng hồ khi nhìn từ trên |

- **Công thức:** X,Y mới = xoay (X,Y − tâm) + tâm + (dX, dY).
- **Tâm xoay mặc định:** (0, 390), là giữa vùng khoan.
- Sửa xong thì mở lại GUI để áp dụng. Giá trị khác 0 vẫn được cộng vào tọa độ khoan dù GUI không hiện.
- **Quy trình:** khoan thử 3 lỗ xa nhau trên phôi nháp → đo lệch → chỉnh → khoan lại. Nếu cần chỉnh quá 2 mm hoặc quá 1°, nên hiệu chuẩn lại thay vì chỉnh tay.

## 5. Khoan bằng GUI (thật: VẬN HÀNH › Khoan; tập: MÔ PHỎNG › Khoan tự động)
1. **Lấy ảnh:** đặt và kẹp phôi, robot ở HOME. Khi đã hiệu chuẩn, vào tab là camera thật tự bật (**▶ Xem trực tiếp**; rời tab thì tự tắt). Bấm **📷 Chụp camera 2** để giữ ảnh, rồi mới kéo thả điểm. **Ảnh giả lập** / **Mở ảnh…** chỉ có ở MÔ PHỎNG › Khoan tự động; tab thật chỉ nhận ảnh camera thật vừa chụp và job đã lập bằng camera đã hiệu chuẩn. Nếu tab Camera 2 đang xem trực tiếp thì camera bận: tắt bên đó trước.
2. **Đặt điểm:** kéo icon (● G1, ■ G2, ▲ G3, ★ G4) thả lên ảnh.
   - Hộp **Độ sâu** bật ra, cho thấy **độ nhô của mũi khỏi kẹp**, hình mặt cắt, đáy lỗ z, khe kẹp, n và F.
   - Chọn độ sâu 5–12 mm, OK.
   - Kéo điểm để chỉnh vị trí. Chuột phải để đổi mũi / sửa độ sâu / xóa. Cuộn chuột để phóng to.
   - Dòng dưới ảnh hiện u, v → X, Y khi rê chuột. Đường xanh đứt là biên vùng khoan.
3. **Xem bảng:** mỗi điểm có u, v (pixel), X, Y (mm robot), độ sâu, độ nhô, đáy z, n, F, trạng thái. Bấm đúp một dòng để sửa độ sâu; có thể áp dụng cho cả nhóm cùng mũi hoặc cho tất cả.
4. **Nhập thông số:** Vật liệu, Mặt gá z (mặc định theo hiệu chuẩn), Dày phôi 15, **Mũi đang gắn** trên spindle (tab thật: lấy từ ô dùng chung trên đầu VẬN HÀNH, "không rõ" thì không cho chạy), có giữ mũi sau khi khoan không.
5. **Giả lập → XEM TRƯỚC** (ở MÔ PHỎNG › Khoan tự động; mở job tương ứng ở đó): chương trình lập kế hoạch, chạy thử trên PLC giả rồi mở tab XEM TRƯỚC. Thứ tự: mũi đang gắn trước, sau đó G1 → G4, mỗi mũi khoan hết các lỗ của nó; cuối cùng trả mũi về gá và về HOME.
   - Sau mỗi lần nạp, robot **nâng thẳng rút mũi ra khỏi lỗ gá** rồi mới đi ngang. Spindle chỉ quay khi robot đã tới trên lỗ khoan đầu tiên.
   - Chương trình tự kiểm: trên mọi đoạn PTP khi đang gắn mũi, đầu mũi phải cao hơn miệng gá / mặt phôi ít nhất 5 mm; sai là không cho chạy.
6. **CHẠY THẬT:** chương trình mở XEM TRƯỚC; xem ít nhất 5 s, tick đủ ô rồi bấm nút **yes** (tắt "Xem trước khi chạy thật" thì chỉ hiện hộp hỏi yes).
   - "Từng bước" mặc định **tắt**: robot chạy liền tới hết. Lần khoan đầu nên bật (GUI hỏi xác nhận), rồi bấm **Bước tiếp** cho từng bước.
   - **STOP** hoặc Esc: dừng spindle và robot, **không tự về HOME**.
   - E-stop thật vẫn là cách dừng chính.
7. **Lưu job / Mở job:** file JSON để dùng lại.

## 6. Trước lần khoan thật đầu tiên
- [ ] Đã hiệu chuẩn phần A + B (mục 3.4–3.5), đã Lưu mốc trôi. Điểm kiểm tra ≤ 1,5 mm, đối chiếu bằng chốt OK.
- [ ] Đã kiểm `d_tool` + độ nhô: với mỗi mũi, JOG đầu mũi chạm mặt phôi rồi đọc Z mặt kẹp. Giá trị phải ≈ mặt phôi + độ nhô (ván ép, PVC foam 123: G1 165, G2 173, G3 179, G4 198 mm; phôi dày 15 mm: 160, 168, 174, 193).
- [ ] Các lỗ gá chứa đúng mũi G1..G4. "Mũi đang gắn" trên GUI đúng với thực tế.
- [ ] Phôi kẹp chặt, không xê dịch sau khi chụp.
- [ ] Không còn chương trình nào khác giữ kết nối PLC (GX Works2 monitor, plc_cli…).
- [ ] Override ≤ 0,45 (mặc định 0,4; nâng từng nấc 0,05). Lần đầu khoan trên phôi nháp, 1 lỗ.

## 7. Chưa kiểm / còn mở
- Camera thật, độ phân giải, phơi sáng; nhận dạng marker dưới đèn xưởng.
- **2026-12-23: có nhận diện 2 loại (ván ép / PVC foam)** ở tab Khoan. Gá trống: chụp ở **CALIBRATION › Camera 2, bước 6**. Tab Khoan có 2 chế độ (2026-12-28): **Tự nhận diện vật liệu** (mặc định; chạy khi xem trực tiếp / sau khi chụp; chưa nhận ra thì không cho chạy) và **Chọn vật liệu** (chọn tay; không kiểm điểm nằm ngoài / sát mép phôi). Kết quả tự nhận diện vẫn phải nhìn lại. Ngưỡng ở `cam2_config.yaml` mục `workpiece:`; **chưa chỉnh bằng phôi thật**.
- Ghi chú cũ: **Nhận diện vật liệu: chưa dùng được** (kiểm 2026-12-22). Hiện người vận hành **chọn vật liệu bằng tay** ở tab Khoan; từ đó tra ra n, F.
  - Đã có: thuật toán `robot/cam2/material.py` (màu L\*a\*b\* sau cân bằng trắng, vân LBP, độ có hướng của vân gỗ, độ nhiễu; phân loại 4 lớp, quá xa mọi lớp thì "không rõ"). Chạy đúng 100/100 trên **ảnh vân tổng hợp** trong `cam2_selftest` [đã chạy].
  - Chưa có: ảnh mẫu thật; mô hình đã huấn luyện (`calibration/cam2/material_model.json` không tồn tại); công cụ chụp mẫu + huấn luyện (GUI và dòng lệnh); nút nhận diện trong tab Khoan.
  - Việc cần làm: (1) chụp 10–20 ảnh mỗi vật liệu bằng camera 2, nhiều lúc trong ngày; (2) thêm công cụ khoanh vùng phôi, gán nhãn, huấn luyện, lưu mô hình; (3) thêm nút "Nhận diện" ở tab Khoan, chỉ **gợi ý** vật liệu + độ tin cậy, người vận hành vẫn xác nhận (chọn sai vật liệu là sai n, F). Bước 2–3 là sửa code, chỉ làm khi được yêu cầu.
- `config.ini [drill_set]` đã đổi theo drill_materials.yaml (2026-12-24). `config.yaml drilling` (rpm/feed) đã đổi theo hàng Bakelite (2026-12-24), `[workpiece] thickness 50`, `fixture_height_mm 100` vẫn là số cũ. Tab Khoan không dùng chúng, nhưng camera 1 và các lệnh khoan cũ thì có (lệnh khoan cũ nay đã cộng `protrusion_mm` theo gá).
- Màn hình hiệu chuẩn CALIBRATION > ④ Camera 2 mới chỉ chạy thử trên ảnh tập; chưa chạy với camera thật và JOG thật.
- Với mũi dài (G4 nhô 75 mm), khi nạp / trả mũi robot ép mặt kẹp xuống z = 107, nên đầu mũi xuống sâu khoảng 98 mm dưới miệng lỗ gá. Cần xác nhận lỗ gá đủ sâu trước khi thay mũi thật.
- Mũi dài làm giảm tầm với: bán kính tối đa khoan được G1 492,1 / G2 490,1 / G3 488,5 / G4 483,0 mm (vùng khoan tới 490). Lỗ xa hơn thì planner bỏ qua, không chạy.
