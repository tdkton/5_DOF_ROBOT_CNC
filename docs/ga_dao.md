# Giá dao (4 gá) – ghép vào mô phỏng GUI và vị trí các lỗ

Ngày: 2026-11-29. Loại việc: sửa code (được yêu cầu) + chạy giả lập. **Không nối PLC, không chạy `--real`.**
Nguồn: `CAD_Design/Assem_Ga_Dao_4c.STEP` (SolidWorks 2022, AP214).

Ký hiệu độ tin cậy: **[đo]** = đo trên mesh STEP bằng script; **[chạy]** = đã chạy IK / GUI giả lập; **[suy luận]**; **[chưa kiểm]**.

## 1. Tóm tắt

- **[đo]** Cụm gồm 4 gá **giống hệt nhau**, mỗi gá 45 (X) × 53,3 (Y) × 120,5 (Z) mm, ghép sát nhau theo Y, bước **50 mm**. Cả cụm 45 × 203,3 × 120,5 mm (khớp số "20 × 5 × 12 cm" của bạn; 45 mm ≈ 5 cm).
- **[đo]** Mỗi gá có **1 lỗ dao ở mặt trên** (hướng +Z, đặt dao từ trên xuống): miệng loe Ø≈28, cổ hẹp Ø≈20 → tổng **4 lỗ**.
- **[chạy]** Đặt cụm tâm (X, Y) = (450, 0), dài theo Y: cả 4 lỗ **tới được ở bậc D của PC** (IK, dao thẳng đứng chỉ xuống, qua giới hạn mềm + `[generation_limits]` + `z_min`).
- **[chạy] CẢNH BÁO:** góc J1 cần **62,6° → 81,5°** và J2 ≈ **−62°**. Ở **bậc B (QD75 ±45°)** QD75 sẽ chặn. **Cập nhật 2026-11-30:** thiết bị được báo đã chuyển bậc D (Pr.12/13 J1 ±566 667 xung ≈ ±170°, J2 −311 111…+291 667 xung); nếu đúng thì các góc này nằm trong giới hạn QD75, và ảnh GX Works2 2026-11-30 cho thấy Pr.8 / Pr.12 / Pr.13 / Pr.15 đã bậc D; **chưa kiểm** hành vi trên máy (xem [11_limit.md](11_limit.md), [12](12_CAUTION_BAC_B_THIET_BI.md), [13](13_TEST_BAC_D.md)).

## 2. Hình học đo từ STEP [đo]

STEP có 4 lần dùng (`NAUO1..4`) của một part `gá dao`, mỗi lần 21 483 tam giác.

| Số | Giá trị |
|---|---|
| Kích thước 1 gá | 45,0 × 53,3 × 120,5 mm |
| Bước giữa các gá (theo Y) | 50,0 mm (chồng nhau 3,3 mm ở tai ghép) |
| Cả cụm | 45,0 × 203,3 × 120,5 mm |
| Tâm lỗ theo X | giữa gá (22,5 mm từ mép X) |
| Tâm lỗ theo Y | **25,0 mm** từ mép Y nhỏ của từng gá (không ở giữa gá 53,3) |
| Mặt trên gá (miệng lỗ) | cao 120,5 so với mặt đáy |
| Cổ lỗ | Ø 19,96 mm, dày ≈ 1,5 mm (cao độ 117,5–119,0 so với đáy) |
| Miệng loe | bán kính ≈ 14,1 mm → Ø ≈ 28 (đọc từ mặt phẳng quanh miệng, **gần đúng**) |
| Dưới cổ lỗ | có khoang rỗng nhiều tầng (chưa phân tích chi tiết) |

Gá có dạng hộp trên (cao ≈ 57 mm) đặt trên 4 chân/khung rỗng; mặt dưới trong STEP ở Z = 37,74 nên khi đặt lên bàn phải trừ đi số này (code đã làm).

**Chưa biết (cần bạn xác nhận):** đường kính chuôi dao / mũi khoan định để trong gá, độ sâu cắm, kiểu giữ dao (kẹp, nam châm, ...). Từ STEP chỉ đo được hình học, không suy được cơ cấu giữ.

## 3. Cách ghép vào GUI (đã làm)

- **Mới:** [PC_Code/robot/tool_rack.py](../PC_Code/robot/tool_rack.py) – nạp STEP (cascadio → GLB lưu cache ở `PC_Code/assets/cache/Assem_Ga_Dao_4c.glb`, trimesh), đặt cụm trên bàn, tính tọa độ miệng lỗ. Mặc định: tâm cụm (450, 0), không quay, dài theo Y.
- **Sửa:** [PC_Code/gui/main_window.py](../PC_Code/gui/main_window.py) – thêm `_add_tool_rack()`, gọi trong `_build_scene`: vẽ 4 gá (màu cam), 4 quả cầu đỏ tại miệng lỗ, nhãn **G1..G4** (chỉ khung 3D); gá + cầu cũng hiện ở 3 hình chiếu XY / XZ / YZ. Nếu nạp lỗi (thiếu STEP / cascadio) chỉ in `[tool_rack] bo qua` và GUI vẫn chạy.
- Lật trục Y (`flip_y = true`) đã xử lý: vị trí tính theo tọa độ **thực**, vẽ ở hệ CAD.
- Tùy chọn (chưa ghi vào `config.ini`; thiếu thì dùng mặc định): section `[tool_rack]` với `enabled`, `center_x_mm`, `center_y_mm`, `rotate_deg`. **Mình chưa sửa `config.ini`**; xem mục 6.
- **[chạy]** `python main.py --screenshot ...` (mô phỏng, không nối PLC) mở được, gá và nhãn hiện đúng trên bàn, không báo lỗi. Chưa thử bật các ô hình chiếu XY/XZ/YZ bằng mắt.

## 4. Vị trí 4 lỗ (tọa độ THỰC, mm) [đo + chạy]

Đặt tâm cụm (450, 0): cụm chiếm X 427,5–472,5, Y −101,6…+101,7 → **nằm trọn trong vùng chữ nhật** (400..500 × −200..200).

| Lỗ | X | Y | Z miệng | J1 | J2 | J3 | J4 (độ, dao chỉ xuống, miệng lỗ) |
|---|---|---|---|---|---|---|---|
| **G1** | 450,00 | **−76,65** | 120,5 | 81,5 | −62,6 | 29,8 | 32,8 |
| **G2** | 450,00 | **−26,65** | 120,5 | 75,0 | −61,6 | 25,9 | 35,7 |
| **G3** | 450,00 | **+23,35** | 120,5 | 68,6 | −61,6 | 25,8 | 35,8 |
| **G4** | 450,00 | **+73,35** | 120,5 | 62,6 | −62,5 | 29,4 | 33,1 |

Hai hàng đầu (tọa độ lỗ) **đo trên mesh**; các cột góc là **nghiệm IK của dự án** (`tj.ik_solver`, nhánh duy nhất qua được giới hạn mềm: front, elbow −1). Cùng 4 lỗ ở cao +60 mm (đường tiếp cận) cũng có nghiệm. Tính tổng quát cho tâm cụm bất kỳ: lỗ k ở `Y = cy + {−76,65; −26,65; +23,35; +73,35}`, `X = cx` (quay 0°); công thức trong `tool_rack.hole_mouths()`.

Lưu ý: **Y của lỗ không đối xứng quanh tâm cụm** (lệch −3,65 mm) vì lỗ cách mép Y nhỏ 25 mm của mỗi gá.

## 5. Vùng đặt khả thi (IK) [chạy]

Quét tâm cụm cx ∈ [422,5; 477,5], cy ∈ [−98; 98] (cụm không ra khỏi vùng 400..500 × ±200), kiểm cả 4 lỗ ở z = 120,5 và 180,5:

- **cx ≤ 452:** cả 4 lỗ tới được ở mọi cy.
- **cx 458–468:** mất 1 lỗ ở các biên |cy| lớn (khoảng > 50–90 tùy cx).
- **cx ≥ 472:** mất 1–2 lỗ ở |cy| lớn; còn đủ 4 lỗ ở cy ≈ −28…+35 (cx 472) và chỉ cy ≈ −7…+7 (cx 478).
- **Khuyến nghị: tâm (450, 0)** – giữa vùng, đủ 4 lỗ, nằm xa biên.

Đây là kiểm theo **giới hạn bậc D của PC** (`[soft_limits]`, `[generation_limits]` q2 ≤ 30°, `[reach_limit]`, `z_min = 50`). **Không** kiểm các tham số thực trên thiết bị (mục 1; thiết bị báo đã bậc D 2026-11-30, chưa kiểm).

## 6. Rủi ro và việc chưa kiểm

1. **Giới hạn thiết bị (quan trọng nhất):** J1 62–82° > QD75 ±45° (bậc B), J2 ≈ −62° > −45°. Chỉ đi được khi thiết bị ở bậc D (Pr.8, Pr.12/Pr.13, PA11/PA12 – [11_limit.md](11_limit.md); lưu ý: với MR-JE-40A mức AL.52 là **PC43**, không phải PC01). Người dùng báo thiết bị đã bậc D (2026-11-30); ảnh GX Works2 cùng ngày cho thấy Pr.8 / Pr.12 / Pr.13 / Pr.15 đã bậc D (PA11 / PA12 chưa kiểm, hành vi trên máy chưa kiểm). Mình không đổi gì ở thiết bị / `[safety_tier]`.
2. **Điểm mũi trong mô hình** = đầu part spindle HTNC (`d_tool` = 250,1 mm), **chưa phải đầu mũi khoan / collet / BS52**. Khi gắn dao thật, điểm thấp nhất thấp hơn phần nhô ra; cần đo lại `d_tool` trước khi tính độ sâu cắm vào lỗ dao.
3. **Va chạm spindle – gá:** spindle Ø65 > bước gá 50 mm, nên khi đưa dao vào 1 lỗ, **đầu spindle phải còn cao hơn mặt trên gá (z = 120,5) cộng lề**, nếu không sẽ chạm gá bên cạnh. **[chưa kiểm]** va chạm mesh robot – gá; chỉ kiểm IK + giới hạn mềm.
4. **Cơ cấu thay dao** (kẹp, đóng/mở, tín hiệu spindle) chưa có trong dự án (xem CLAUDE.md "Chưa làm"); chưa có chu trình thay dao.
5. **Độ chính xác vị trí đặt gá** trên bàn thật: tâm lỗ được tính theo mô hình lý tưởng; ngoài đời sai số đặt gá cộng vào. Nên đo gá thật bằng chạm đầu dò / điểm đo trong GUI rồi hiệu chỉnh `[tool_rack] center_*`.
6. **Gá STEP là mô hình hình học** (cổ lỗ Ø≈20, miệng loe Ø≈28); chuôi dao thật phải khớp, chưa kiểm.
7. **Định dạng `config.ini`:** file đang kết thúc dòng **CRLF**, trái ghi chú "LF" ở CLAUDE.md mục 3.10. Vì vậy mình **không** chèn section `[tool_rack]` bằng công cụ sửa file; nếu muốn đổi vị trí gá, thêm tay:

```ini
[tool_rack]
enabled = true
center_x_mm = 450
center_y_mm = 0
rotate_deg = 0
```

## 6b. Quỹ đạo tới các lỗ thay dao (2026-11-29)

Loại việc: sửa code (được yêu cầu) + chạy giả lập. Override 0,25. **Không nối PLC.**

**Thiết kế (gọn, ghép nối tiếp được):** mỗi lỗ có hai điểm trên cùng một đường thẳng đứng:
- **Chờ** (`z = 120,5 + 40 = 160,5`): điểm nối chung cho mọi chuyển động ra / vào gá. Chuyển động tiếp theo (sang lỗ khác, về home, khoan...) luôn xuất phát từ một tư thế đã biết ở điểm chờ.
- **Cắm** (`z = 120,5 + 20 = 140,5`): chỗ mũi (đầu spindle trong mô hình) dừng khi lắp / tháo dao.

Mỗi lần vào lỗ = PTP tới điểm chờ → đường thẳng xuống → (dừng, mặc định 0 s) → đường thẳng lên điểm chờ. Dao luôn chỉ xuống. Giữa các lỗ chỉ dùng PTP giữa các điểm chờ (cùng độ cao, nên nhanh và không rơi xuống thấp hơn).

**Thứ tự (đã chọn bằng cách thử cả 24 hoán vị theo thời gian PTP):** **G4 → G3 → G2 → G1** (lần lượt dọc gá, không nhảy cóc). Hoán vị tốt nhất về thời gian là hòa với thứ tự này (25,73 s PTP, tính từ home, không tính về home); chọn thứ tự liền kề cho gọn. Thứ tự tệ nhất chậm hơn ~4,8 s.

| Chuyển động (từ home, override 0,25) | Thời gian kế hoạch |
|---|---|
| Home → chờ G4 (PTP) | 15,83 s (đoạn dài nhất, J1 quay tới 62,6°) |
| Mỗi lần cắm (xuống + lên) | 2 × 4,7 s |
| PTP G4→G3 / G3→G2 / G2→G1 | 3,60 / 2,61 / 3,69 s |
| **Tổng 4 lỗ, không về home** | **≈ 63,5 s** (kế hoạch); PLC giả lập chạy ≈ 56,5 s (QD75 giả là hình thang, lệch thời gian vài chục %, xem CLAUDE.md mục 4) |

Số liệu giữa các điểm chờ (s): G1↔G2 3,7; G2↔G3 2,6; G3↔G4 3,6; G1↔G3 3,7; G1↔G4 5,3; G2↔G4 3,6; home ↔ chờ G1..G4: 19,0 / 17,6 / 16,6 / 15,8.

**Vì sao `h_cho = 40` mm:** các đoạn thẳng đứng chiếm phần lớn thời gian (khoảng 4,7 s cho 20 mm ở override 0,25), nên ngắn bớt sẽ nhanh hơn. Đã thử `h_cho` 30 / 40 / 50 / 60: tổng 4 lỗ (có về home) 74,8 / 82,5 (gap 20) / 88,0 / 93,7 s; PTP giữa điểm chờ không bị võng xuống ở cả bốn mức (khoảng hẹp spindle – gá đúng bằng độ cao điểm chờ). Chọn 40 mm làm mặc định: điểm chờ cao hơn mặt gá 40 mm, hơn độ cao cắm 20 mm. Nếu gap thật lớn hơn, tăng `--h-cho` tương ứng.

**Kết quả kiểm [chạy, PC + PLC giả lập]:**
- 12 chuyển động, không chuyển động nào bị cờ lỗi (giới hạn mềm bậc D, `[generation_limits]`, `z_min`, đường thẳng lệch 0,000 mm).
- Góc khớp cực trị khi chạy: J1 0…81,5°, J2 −60,6…0°, J3 0…37,2°, J4 0…30,5°.
- Chia đoạn: PTP 301 đoạn lớn nhất (≤ 590); lệch xung cuối 0 ở mọi chuyển động.
- Khoảng hẹp nhỏ nhất giữa đáy spindle (hình trụ bán kính 32,5) và khối gá: 20 mm (= độ cao cắm).

**Chưa kiểm / giả định cần bạn xác nhận:**
1. **`gap = 20` mm là GIẢ ĐỊNH** (khoảng từ đầu spindle trong mô hình tới mặt gá khi dao ở trong lỗ). Phải đo theo chiều dài dao thật; sửa `--gap` / `tool_change.ChangeCfg`.
2. Mô hình bao spindle là hình trụ thẳng đứng; **không kiểm va chạm mesh toàn robot với gá** (cẳng tay, cổ tay).
3. Thời gian dừng khi lắp dao (`dwell`) mặc định 0; chưa có cơ cấu kẹp / tín hiệu trong dự án.
4. **Thiết bị bậc B không chạy được** (J1 62,6–81,5°, J2 đến −60,6° ngoài QD75 ±45°). Chỉ đạt trên PC / PLC giả lập. Thiết bị được báo đã bậc D (2026-11-30): nếu đúng thì các góc này nằm trong QD75; **chưa chạy thật**.
5. `ptp_list.py` luôn xuất phát từ home và tự thêm PTP về gốc (19 s) ở cuối; khi nối với chuyển động khác, dùng `tool_change.enter_hole(planner, q_hiện_tại, k)` (kết thúc ở điểm chờ, không về home) thay vì `--seq`.

**Chạy lại** (trong `PC_Code`, giả lập):

```powershell
.\.venv\Scripts\python.exe tools\gadao_traj.py                      # chọn thứ tự, in bảng + chuỗi --seq
.\.venv\Scripts\python.exe tools\gadao_traj.py --h-cho 30 --gap 15 --return-home
cd plc_link; ..\.venv\Scripts\python.exe ptp_list.py --override 0.25 --preview --seq "<chuỗi in ra>"
```

Chuỗi `--seq` mặc định (đã chạy qua PLC giả lập):

```
P 450.00,73.35,160.50; L 450.00,73.35,140.50; L 450.00,73.35,160.50;
P 450.00,23.35,160.50; L 450.00,23.35,140.50; L 450.00,23.35,160.50;
P 450.00,-26.65,160.50; L 450.00,-26.65,140.50; L 450.00,-26.65,160.50;
P 450.00,-76.65,160.50; L 450.00,-76.65,140.50; L 450.00,-76.65,160.50
```

File mới: `PC_Code/robot/tool_change.py` (thư viện `enter_hole`, `path_clearance`), `PC_Code/tools/gadao_traj.py`.

### 6c. Phương án đường thẳng tới điểm chờ (`--line`, 2026-11-29)

Theo yêu cầu: mọi đoạn tới điểm chờ (từ home và giữa các lỗ) dùng **nội suy đường thẳng Descartes** thay vì PTP. Đoạn xuống / lên lỗ vẫn là đường thẳng như cũ. Mặc định của `gadao_traj.py` và `enter_hole` vẫn là PTP; bật bằng `--line` / `line=True`.

| Đoạn (override 0,25) | PTP | Đường thẳng |
|---|---|---|
| Home → chờ G4 | 15,8 s | 33,2 s |
| Home → chờ G1 / G2 / G3 | 19,0 / 17,6 / 16,6 s | 38,3 / 36,2 / 34,4 s |
| Giữa 2 lỗ kề nhau | 2,6–3,7 s | 4,4 s |
| G4 → G1 trực tiếp | 5,3 s | 13,1 s |
| **Tổng 4 lỗ, không về home** | **≈ 63,5 s** | **≈ 84,0 s** (PLC giả lập ≈ 74 s) |

- Thứ tự tối ưu vẫn là **G4 → G3 → G2 → G1** (46,3 s phần tới điểm chờ; thứ tự kế tiếp 50,7 s).
- **[chạy]** 12 chuyển động không cờ lỗi; lệch đường thẳng 0,000 mm; lệch xung cuối 0. Góc khớp cực trị: J1 0…81,5°, J2 −60,6…0°, J3 −11…37,2°, J4 0…36,3° (J3 xuống −11°, vẫn trong giới hạn mềm −35°).
- **Lưu ý:** đoạn home → G4 chia **551 đoạn**, sát giới hạn 590 đoạn của PLC. Đừng giảm override hoặc kéo dài đoạn này mà không kiểm lại số đoạn.
- Chuỗi `--seq` (tất cả `L`): `L 450.00,73.35,160.50; L 450.00,73.35,140.50; L 450.00,73.35,160.50; L 450.00,23.35,160.50; ...` (sinh bằng `gadao_traj.py --line`).

### 6d. Kiểm va chạm mesh toàn robot với gá (2026-11-29)

Script `PC_Code/tools/gadao_collision.py` (giả lập, không nối PLC): lấy mẫu bề mặt mesh từng part robot (LINK1..LINK4, partlink4, spindle HTNC; bỏ phần đế khâu 0) đặt theo FK tại từng mẫu quỹ đạo (cứ 40 ms), so với 240 000 điểm bề mặt 4 gá bằng KD-tree.

| Phương án | Khe hở nhỏ nhất | Ở đâu | Cờ |
|---|---|---|---|
| PTP tới điểm chờ (G4→G3→G2→G1) | **20,1 mm** | đoạn "xuống cắm", spindle HTNC | không |
| `--line --return-home` | **20,1 mm** | như trên | không |

- **[chạy]** Mọi đoạn tới điểm chờ: khe hở ≥ 40,0 mm (chính là độ cao chờ; không part nào, kể cả LINK2/LINK3, lại gần gá hơn đầu spindle). Khe hở 20,1 mm ≈ `gap` = 20 mm: gần nhất luôn là mặt đáy spindle ở độ cao cắm, không phải va chạm cánh tay.
- **Hạn chế:** khe hở xấp xỉ theo lấy mẫu bề mặt (sai số vài mm); mô hình không có dao, collet, dây cáp; spindle CAD là HTNC Ø65 (BS52 thật nhỏ hơn); chưa tính độ võng / độ rơ. `gap` 20 mm vẫn là giả định: dao thật dài hơn mặt đáy spindle nên phải đo lại trên máy.
- **Kết luận bậc B (cũ):** QD75 ±45° thì quỹ đạo tới gá (J1 tới 81,5°, J2 tới −60,6°) bị chặn. Từ 2026-11-30 thiết bị được báo đã bậc D; chưa kiểm.
- Chạy ≈ 1,5 phút mỗi lần: `.\.venv\Scripts\python.exe -I tools\gadao_collision.py [--line] [--gap 15] [--h-cho 50] [--return-home]`.

### 6e. Tab VẬN HÀNH – mô phỏng thay khoan (2026-11-29)

Tab thứ 4 của GUI (`PC_Code/gui/operate.py`, gắn trong `main_window.py`). Chỉ mô phỏng, không nối PLC, override cố định 0,25.

- Chọn: **PTP** (home→chờ, chờ→chờ, về home là PTP; xuống/lên lỗ luôn thẳng đứng) hoặc **đường thẳng toàn bộ**; dao đang gắn (Trống / G1..G4); dao cần nạp (G1..G4, khác dao cũ); độ cao chờ, gap, thời gian quay; có/không về home.
- Chu trình: home → chờ Gx → xuống Gx (nhả dao) → lên → chờ Gy → xuống Gy (nạp dao) → lên → home. Vùng "Thay Khoan Sim" hiện lỗ nào còn dao (xi lanh màu trong 3D và dòng ●/○), dao đang trên spindle, bước hiện tại, thanh trượt và nút chạy.
- **Spindle quay thuận / ngược chưa triển khai**: chỉ có một dòng trạng thái "Spindle: dừng / quay NGƯỢC / quay THUẬN" ngay trong vùng "Thay Khoan Sim" (nhãn màu, dưới dòng "Dao trên spindle"), đổi theo bước mô phỏng; không điều khiển gì.
- **[chạy]** PTP G1→G3: 9 bước ≈ 62,2 s; thẳng toàn bộ ≈ 104,4 s; Trống→G4 chạy được. Cảnh báo đỏ khi góc khớp > ±45° (như mục 6b). Chưa thử bằng tay trên GUI thật (chỉ chạy kịch bản tự động và chụp ảnh); thời gian quay nhả/nạp 2 s là giả định hiển thị. Không kiểm va chạm trong tab (xem 6d).

### 6f. Camera kiểm tra mũi khoan (2026-11-29) – **BỐ TRÍ CŨ, ĐÃ THAY bằng 6g (2026-12-01)**

> Mục này mô tả cây chữ L, mũi nằm ngang tại (430, −350, 450), khe hở 134 mm: **không còn khớp code** (`camera_check.py` đã viết lại). Giữ làm lịch sử khảo sát.

Mô hình 3D + quỹ đạo kiểm tra mũi khoan bằng camera, ghép vào tab VẬN HÀNH. Chỉ mô phỏng, không nối PLC. Vùng xanh lá (giả định là vùng làm việc) chưa xét.

**Bố trí (toạ độ THỰC, mm; số liệu người dùng cho, phần [giả định] là mình chọn):**
- Vùng nhìn camera: chữ nhật (300,−200), (500,−400), (400,−500), (200,−300), tâm ảnh = chấm đen B(350,−350) [2026-11-29 sửa: x dương, trước đó nhầm dấu x]. Hình chữ nhật dài theo hướng xuyên tâm: bán kính 360 → 640 mm tính từ trục J1.
- Cây chữ L: chân (275,−480) [phương án z = 450 người dùng chọn 2026-11-29 sau khảo sát; trước đó A(450,−450)], cột 40×40 thẳng lên **676 mm** [trước đó 500 mm], tay từ chân tới B(350,−350), đoạn tím 30×30 ngang tới trên chấm đen, đầu camera 60×60×40 treo dưới đầu đoạn tím [kích thước là giả định, phải đo lại].
- Vẽ trong GUI: cột, đoạn tím, đầu camera, ống kính, khung vùng nhìn (xanh nước), chấm đen (`robot/camera_check.py`, `_add_camera` trong `main_window.py`). Muốn đổi vị trí: thêm mục tuỳ chọn `[camera]` (`foot_x_mm`, `foot_y_mm`, `height_mm`, `tip_r_mm`, `tip_x_mm` + `tip_y_mm`, `tip_z_mm`) vào `config.ini`; mình chưa thêm.

**Mũi khoan nằm ngang KHÔNG làm được với giới hạn hiện tại [chạy]:**
- Mũi nằm ngang (pitch 0, song song mặt bàn) đòi q4 ≈ 140–175° trong khi `[generation_limits] max_deg` q4 = 80°. Quét IK: với giới hạn đang đặt, mũi chỉ nghiêng được tối đa ≈ −20° ở z ≥ 350 mm.
- Ngay cả khi bỏ riêng ràng buộc q4 ≤ 80° (vẫn giữ giới hạn mềm, q3+q4, vươn ra sau, z_min), chỉ tới được mép xa của vùng nhìn: bán kính ≥ 608 mm tại z ≥ 325 mm, ≥ 592 mm tại z ≥ 350 mm, ≥ 568 mm tại z ≥ 400 mm (z 75–275 mm không tới; tâm chấm đen, bán kính 495, không tới).
- Người dùng chọn (2026-11-29, lần 2): **cột camera 500 mm, nới `[generation_limits]` (q4) trong giai đoạn kiểm mũi khoan** (`check_solutions(..., relax_gen=True)` mặc định, `config.ini` không đổi), cảnh báo đỏ giữ nguyên. Máy thật bậc B bị QD75 ±45° chặn (J1 tới +127°, q4 tới 172°); thiết bị được báo bậc D từ 2026-11-30 (chưa kiểm). Phương án thay thế đã tính: giữ q4 ≤ 80° cần z mũi ≈ 555–700 mm (tâm B: 630–690 mm) và cột camera ≈ 800 mm.

**Tư thế kiểm (mặc định) [chạy], cập nhật 2026-11-29:** mũi tại (430, −350, 450), q = (114,3; −34,8; −26,5; 151,2)° (phương án z = 450 của khảo sát; cột 676 mm, chân (275,−480)); khe hở đo trong tab 109–110 mm, chỉ kiểm 89,2 s (PTP) / 96,1 s (thẳng), thay + kiểm 151,4 s / 200,5 s. [Đoạn bên dưới mô tả bố trí cũ (375, −465, 350).] Chân cây A(450,−450) nằm sát tia xuyên tâm tại r = 610 (cách điểm (431,−431) chỉ 28 mm) nên điểm chụp chọn bằng quét lưới trong vùng nhìn (khe hở tĩnh 43 mm, lớn nhất tìm được). Độ cao chụp chỉnh 325–450 mm trong tab; `[camera] tip_x_mm/tip_y_mm/tip_z_mm/height_mm` đổi được (chưa thêm vào `config.ini`).

**Quỹ đạo (tab VẬN HÀNH):** hai ô chọn độc lập "Thay khoan" và "Kiểm tra mũi khoan bằng camera", cộng ô "Kiểu đi tới camera" (2026-11-29):
- **PTP:** PTP khớp tới tư thế chụp, chụp, PTP về home.
- **Đường thẳng:** quy hoạch thẳng Descartes tới **điểm trước camera** (lệch 20 mm ngang vuông góc trục dao so với điểm chụp, pitch xoay dần về 0 theo s²), rồi **tịnh tiến thẳng 20 mm** vào điểm chụp, chụp, thẳng ra điểm trước, PTP về home (`camera_check.relaxed_line`, `stage_point`; IK bỏ `[generation_limits]`).
- **Lộ trình từ lỗ vừa thay (2026-11-29, theo yêu cầu):** đi từ **điểm chờ của lỗ vừa nạp dao** tới camera, không về home. Kết quả đã chạy: (1) đường thẳng từ điểm chờ tới điểm trước camera có nghiệm IK nhưng **quét vào cột / đầu camera (khe hở 0–5 mm)** với mọi điểm trước đã quét (18 ứng viên), nên tab tự chuyển đoạn này sang PTP và hiện cảnh báo; (2) PTP trực tiếp chạm cột (0,0 mm); (3) đã dùng PTP 2 đoạn: **đổi khớp 2–4 sang tư thế chụp tại chỗ, rồi quay J1** (`_ptp_cam`): khe hở 9,0–9,5 mm (PTP) / 13,4 mm (điểm trước, kiểu thẳng); (4) qua home cho 11,2 mm (không dùng). Từ home (kiểm không thay) vẫn PTP trực tiếp 10,9 mm; đi thẳng từ home không được vì q3 + q4 ≥ 0 chặn ngay sau khi rời home.
- Chưa kiểm va chạm của khâu xoay J1 với gá dao khi J1 quay ở tư thế đã duỗi (chỉ có kiểm thô trong text tab).
- Chỉ kiểm: home → camera → chụp → home. Chỉ thay: như 6e. Không chọn gì: báo lỗi.
- Thời gian [chạy, override 0,25, thời gian của planner]: chỉ kiểm PTP 101,3 s, chỉ kiểm thẳng 109,2 s; thay G1→G3 + kiểm PTP 163,5 s, thay + kiểm với "đường thẳng toàn bộ" + camera thẳng 195,7 s; chỉ thay 62,2 s. Chậm vì J1 phải quét ≈ 127° ở 15°/s.

**Khe hở robot – camera [chạy, xấp xỉ lấy mẫu bề mặt]:** nhỏ nhất ≈ **9,0–10,9 mm** (kiểu PTP) / **13,4–14,4 mm** (kiểu thẳng), luôn là HTNC 800W-1500W với cột camera ở đoạn tới camera — SÁT; spindle – gá dao ≥ 32 mm (thô, theo hộp gá). Cảnh báo hiện nếu < 50 mm (`CLEAR_WARN` trong `operate.py`, người dùng đặt 2026-11-29; trước đó 10 mm); bố trí hiện tại 109–110 mm nên không cảnh báo. Giữ các hạn chế như 6d: không có dao, collet, dây cáp; kích thước camera là giả định.

**Khảo sát tối ưu thông số camera (2026-11-29, [chạy], chưa áp vào mặc định):** quét 55 tư thế chụp (lưới 5×5 trong vùng nhìn × z 350/450/550/650), với mỗi tư thế đo đám điểm bề mặt robot dọc PTP home → tư thế (override 1,0), rồi tính khe hở tới 5940 cấu hình camera (khoảng cách ống kính – mũi 100/150/200 mm, tay 150/250/350 mm, 12 hướng chân cột). Đầu camera 60×60×40, cột 40, đoạn tím 30 là giả định. Kết luận: khe hở gần như chỉ phụ thuộc **khoảng cách thẳng đứng ống kính – mũi (gap)**; chiều dài tay và hướng chân cột gần như không ảnh hưởng nếu chân cột nằm phía xa robot (hướng −y hoặc xuyên tâm ra ngoài). Chiều cao cột H = z mũi + gap + 76 mm.

| z mũi | tư thế chụp tốt nhất | q4 / J1 | gap 100 / 150 / 200 mm → khe hở (H) |
|---|---|---|---|
| 350 | (390, −470) | 166° / 127° | 59 / 86 / 102 mm (526 / 576 / 626) |
| 450 | (430, −350) | 151° / 114° | 68 / 118 / 166 mm (626 / 676 / 726) |
| 550 | (270, −350) | 122° / 124° | 94 / 138 / 184 mm (726 / 776 / 826) |
| 650 | (230, −310) | **71° / 122°** | 133 / 169 / 208 mm (826 / 876 / 926) |

Đề xuất: z mũi 650, gap 150, H ≈ 876 mm, tay 150 mm, chân cột (350, −500), mũi tại (230, −310, 650), q = (121,8; 7,7; 11,3; 71,0)°. Đã chạy qua tab (monkeypatch, không sửa file): khe hở 168 mm, không cảnh báo, q4 71° ≤ 80° nên không cần nới `[generation_limits]`, chỉ kiểm 55,9 s (so với 101,3 s phương án hiện tại).

**Chưa kiểm:** thao tác tay trên GUI (chỉ chạy kịch bản tự động và chụp ảnh); tầm nhìn / tiêu cự thật của camera (tâm ảnh = chấm đen, nhưng mũi dao cách tâm ảnh ≈ 118 mm, cao 350 mm); độ cao 500 mm của camera so với mặt bàn.

## 7. Tài liệu / file bị ảnh hưởng

- Mới (6f): `PC_Code/robot/camera_check.py`; sửa `PC_Code/gui/operate.py`, `PC_Code/gui/main_window.py` (`_add_camera`).
- Mới: `PC_Code/gui/operate.py`, `PC_Code/robot/tool_rack.py`, `PC_Code/tools/gadao_collision.py`, `docs/ga_dao.md`; sinh ra: `PC_Code/assets/cache/Assem_Ga_Dao_4c.glb`.
- Sửa: `PC_Code/gui/main_window.py` (`_add_tool_rack`, một dòng trong `_build_scene`).
- Không đổi: `config.ini`, `[soft_limits]`, `[safety_tier]`, PLC, `gen_plc.py`, `qd75_defs`.

## 8. Cách chạy lại

```powershell
cd PC_Code
.\.venv\Scripts\python.exe main.py          # GUI mô phỏng, thấy gá dao và G1..G4
```

Script đo nằm trong `PC_Code/tools/` (chạy trong `PC_Code`, dùng `.venv`; chú thích code không dấu). Chỉ `gadao_reach.py` đã chạy lại sau khi chuyển vào đây.

| Script | Việc | Dùng |
|---|---|---|
| `gadao_inspect.py` | STEP → GLB, in kích thước từng gá | `gadao_inspect.py <step> <glb>` |
| `gadao_holes.py` | tìm mặt trụ (lỗ, vấu) trên mesh | `gadao_holes.py <glb>` |
| `gadao_profile.py` | mặt cắt bán kính quanh miệng lỗ | `gadao_profile.py <glb>` |
| `gadao_render.py` | chụp PNG các hình chiếu một gá | `gadao_render.py <glb> <thư_mục_ra>` |
| `gadao_reach.py` | IK 4 lỗ + quét vùng đặt gá | không tham số |
| `gadao_traj.py` | chọn thứ tự lỗ, in chuỗi `--seq` | `gadao_traj.py [--line]` |
| `gadao_collision.py` | khe hở mesh toàn robot – gá dọc quỹ đạo (6d) | `gadao_collision.py [--line]` |

Lưu ý: `gadao_reach.py` đánh số lỗ ngược G1..G4 (lỗ 1 = G4, lỗ 4 = G1). `gadao_holes.py`, `gadao_profile.py`, `gadao_render.py` ghi cứng tâm gá trong hệ STEP, chỉ đúng với `Assem_Ga_Dao_4c.STEP` hiện tại.

### 6g. Camera mới: cột thấp cạnh gá, nghiêng 50°, kiểm tại 4 điểm dừng (2026-12-01)

Theo yêu cầu người dùng 2026-12-01. Sửa `PC_Code/robot/camera_check.py` (viết lại), `PC_Code/gui/operate.py` (tab VẬN HÀNH), khoá `PC_Code/tools/tool_camera_preview.py`. `config.ini` **không đổi** (mặc định nằm trong `CamCfg`; `[camera]` tuỳ chọn có `cam_x_mm`, `cam_y_mm`, `cam_z_mm`, `pitch_deg`, `fov_h_deg`, `fov_v_deg` nhưng chưa thêm vào `config.ini`).

**Bố trí (toạ độ THỰC, mm):** tâm camera **(600, 0), cao 350**, nghiêng **50° xuống** so với phương ngang (người dùng đặt 30°, rồi đổi 50° cùng ngày vì 30° không thấy mũi), hướng về tâm gá (450, 0) tức hướng −x. Cột nhôm 20×20 cao ≈ 325 (đỉnh cột thấp hơn tâm camera 25 mm, giả định), thân camera 77 × 48,7 × 45 nằm trên đỉnh cột, **không còn trụ nhựa 150 mm**. Người dùng chọn 3 điều này khi được hỏi: tâm camera tại (600,0); camera gắn thẳng trên đỉnh cột; dừng ngay tại điểm chờ trên lỗ; sai thì dừng, báo, đề xuất.

**Quy trình (mũi khoan luôn thẳng đứng, không còn tư thế nằm ngang):** home → chờ Gx → **[camera: trước khi nhả]** → xuống, nhả → lên → **[camera: sau khi nhả]** → chờ Gy → **[camera: trước khi nạp]** → xuống, nạp → lên → **[camera: sau khi nạp]** → home. Robot dừng yên `Thời gian camera chụp` (mặc định 1 s) tại mỗi điểm. Nếu dao đang gắn = Trống thì chỉ còn hai điểm của Gy. Chỉ kiểm không thay: dừng một điểm tại chờ trên lỗ của dao đang gắn.
Hệ quả: **không còn bỏ `[generation_limits]`** (tư thế q4 = 151° bỏ đi), quỹ đạo theo giới hạn bình thường của PC. Các ô cũ "Kiểu đi tới camera" và "Độ cao mũi khi chụp" bị bỏ.

**"Kiểm tra" là mô phỏng, không phải thị giác máy:** camera thật chưa nối, chưa có xử lý ảnh. Code so sánh trạng thái **mong đợi** (theo khai báo dao) với trạng thái **quan sát** (trạng thái thật của mô phỏng, có thể chèn lỗ giả). Ô "Giả lập lỗi": không nhả được / không nạp được / lỗ cần nạp trống / nạp nhầm dao. Sai → mô phỏng **dừng tại điểm đó**, hiện mong đợi so với quan sát và danh sách **đề xuất đổi quy trình** (bảng cố định `camera_check.propose`: nhả / nạp lại với thời gian quay gấp đôi, hạ sâu hơn, đổi sang lỗ khác, bỏ bước hạ vào lỗ trống, về home gọi người). Lỗi chỉ có tác dụng khi bật camera và thay khoan.

**Số đã chạy 2026-12-01 (kịch bản tự động, không mở GUI thật):** G1→G3 PTP 13 bước ≈ 66,2 s, thẳng toàn bộ ≈ 108,4 s; Trống→G3 7 bước ≈ 46,6 s; chỉ kiểm G2 3 bước ≈ 36,3 s. Cả 4 lỗi giả đều dừng đúng điểm (sau nhả / sau nạp / trước nạp / sau nạp). **Khe hở robot–camera nhỏ nhất ≈ 70,6–74,3 mm** (khâu `partlink4` – thân camera, mô hình hộp xấp xỉ, đo trên cả chu trình), trên ngưỡng cảnh báo 50 mm. Planner / `ptp_list.py` **không biết cột camera ở (600, 0)** (chỉ tab VẬN HÀNH báo khe hở).

**Tầm nhìn [chạy, nghiêng 50°]:** cả 4 điểm chờ (z = 160,5) **nằm trong tầm nhìn** FOV giả định 60° × 45°: lệch trục đứng ≈ 3,6°, lệch ngang 7° (G2, G3) / 21° (G1, G4). Với 30° trước đó, mũi lệch ≈ 24° đứng nên nằm ngoài. **FOV C260 vẫn chưa có trong dự án (60° × 45° là giả định)** và thứ tự ba cạnh thân camera cũng là giả định, nên kết luận "thấy mũi" chỉ đúng với giả định này; cần đo / tra FOV thật. Khe hở robot–camera nhỏ nhất sau khi đổi 50°: ≈ 68,3 mm (PTP), 69,5 mm (thẳng). Số 66,2 s / 70,6 mm ở trên là của bản 30°.

**Chưa làm / chưa kiểm:** nhận dạng ảnh thật, vẽ GUI chưa nhìn bằng mắt (hình thân camera nghiêng, hình tháp tầm nhìn, ô giả lập lỗi), va chạm mesh dao – camera, `tool_camera_preview.py` (thuộc camera cũ, đã khoá bằng `sys.exit`, chưa có lệnh xem trước mới cho `--real`).

