# Vùng làm việc khoan (cập nhật 2026-12-01, bản 5)

Mục `[work_area]` trong `PC_Code/config.ini` **chỉ để vẽ**; `planner`, `ptp_list`, PLC không đọc.

## 1. Yêu cầu và xung đột
Gá cao 10 cm, phía y dương, z ≥ 10 cm; ban đầu yêu cầu ≥ 500 cm², sau đó thêm ràng buộc khoảng cách mesh giữa các khâu không kề nhau (30 mm, rồi đổi **20 mm**). Hai yêu cầu mâu thuẫn: 500 cm² cần q3 tới −58°, còn khoảng cách mesh giảm nhanh khi q3 âm.

## 2. Khoảng cách K2–K4 (spindle với LINK2), đã chạy trên mô phỏng PC
Chỉ phụ thuộc q3, q4. Khoảng cách tốt nhất đạt được (chọn q4 tối ưu):

| q3 | −60° | −45° | −40° | −37° | −36° | −31° | −27° | ≥ −21° |
|---|---|---|---|---|---|---|---|---|
| mm | 3,3 | 10,6 | 17,1 | 20,9 | 22,1 | 27,7 | 31,3 | 34,6 |

Home: 32,6 mm. Cặp kề nhau luôn chạm ở khớp: không áp ngưỡng, giữ quy tắc không xuyên.

## 3. Ràng buộc đang áp (`[soft_limits]`, ngưỡng 20 mm = đo ≥ 21 mm)
- q3 min **−36°**. Bảng `q4_floor_q3_deg / q4_floor_deg` (q3 −36…12°, bước 1°): q4 ≥ 43° (q3 = −36), 33° (−30), 20° (−21), 0° (0), −10° (10), −16° (q3 ≥ 12). Giữa hai mốc lấy giá trị lớn hơn.
- Áp ở `Config.within_limits` (IK, planner, ptp_list), thanh trượt GUI, workspace. PLC / QD75 không biết bảng này. QD75 Pr.12 J3 còn −35° nên chặn q3 từ −36 đến −35°.

## 4. Vùng khoan
Vành tới được (z_top 100, kiểm ở z 130, 100, 90): **r = 345…495 mm**. Hình chữ nhật lớn nhất (lề 10 mm; xoay hình không tăng thêm): **394 × 88 mm = 347 cm²**, tâm (0, 399). Kiểm lưới 9 × 7 phồng 10 mm, 3 độ cao: **0 / 189 lỗi**, K2–K4 nhỏ nhất 23,5 mm, các cặp không kề khác ≥ 60 mm (ngưỡng đo). Khớp dùng: q1 −52…10°, q2 −76…−50°, q3 −35…78°, q4 −3…92°.

## 5. Cách tăng diện tích (đã đo bằng IK với ràng buộc hiện hành, hình chữ nhật trục thẳng, lề 10 mm)
| Cách | Vành r (mm) | Diện tích | Ghi chú |
|---|---|---|---|
| Hiện hành | 345…495 | 347 cm² | |
| Hạ cao an toàn 30 → 20 mm (hoặc chỉ kiểm tại mặt phôi) | 345…500 | **369 cm²** | giới hạn ngoài nằm ở z = z_top + 30 |
| Lề 10 → 5 mm | 345…495 | 390 cm² (413 với dòng trên) | giảm dự trữ, cần dung sai thật |
| Nghiêng dao −70° (mũi không còn thẳng đứng) | 425…580 | 400 cm² | trái quy ước mũi thẳng đứng |
| Mặt phôi z_top 60 | 350…505 | 371 cm² | trái yêu cầu gá 10 cm |
| Nới q2 / q4 gen max, bỏ `[reach_limit]` | không đổi | 347 cm² | không phải chỗ chặn |
| Hạ ngưỡng mesh (10 mm: q3 −45°) | rộng hơn | chưa tính lại | khoảng cách chỉ ~10 mm |

Vành chỉ rộng 150 mm: trong bị chặn bởi q3 min (mesh), ngoài bị chặn bởi tầm với ở z_top + 30. Không cách nào qua 500 cm² mà không bỏ ngưỡng mesh hoặc đổi cơ khí.

## 6. Chưa kiểm
Trên máy; va chạm với gá / phôi; mũi khoan và collet (mô hình dừng ở đầu spindle); `ptp_list` với vùng này; K1–K4 / đế theo toàn dải q1, q2 (chỉ kiểm tại điểm của vùng).

## 7. Vì sao vành chỉ rộng 150 mm (ảnh từ mô phỏng GUI, 2026-12-01)
**Mép trong (r ≈ 345):** [gioi_han_vanh_trong.png](img/gioi_han_vanh_trong.png). Chấm đỏ / cam = hai điểm gần nhất giữa spindle (K4) và LINK2 (K2). Vào gần trục J1 thì q3 phải âm hơn, spindle ép sát LINK2: r 346 → 25,3 mm (đạt), r 330 → 14,9 mm (< 20, chặn), r 300 → −4,2 mm (xuyên). q3 min −36° là chỗ khoảng cách còn ≥ 20 mm.

**Mép ngoài (r ≈ 495):** [gioi_han_vanh_ngoai.png](img/gioi_han_vanh_ngoai.png). Tại z = 130 (mặt phôi + 30) tay duỗi gần hết: r 496 tới được; bỏ hết giới hạn khớp vẫn chỉ tới r ≈ 500 (z = 100: 505). Đây là chiều dài khâu (a2 = 330,3; a3 = 119,8; dụng cụ 250,1), không phải giới hạn cài đặt. Hình chạy trên mô phỏng PC, chưa kiểm trên máy; ảnh phải bị cắt mép phần mũi khoan.

## 8. Workspace mũi thẳng đứng trong GUI (thêm 2026-12-01)
Ô "Giới hạn / workspace" có thêm hai chế độ vẽ mặt bao các điểm mũi tới được **với pitch = −90°** (q4 = −q2 − q3):
- **Mũi thẳng đứng, giới hạn mềm + vùng cấm** (màu cam): q3 ≥ −36°, bảng q4_floor, z ≥ z_min, vùng cấm đế / bàn.
- **Mũi thẳng đứng, chưa giới hạn ([joint_limits])** (màu tím): gồm cả nhánh q3 rất âm (khuỷu lật), chưa lọc va chạm mesh.
Cài ở `PC_Code/robot/workspace.py` (tham số `pitch`) và `gui/main_window.py` (`show_workspace`). Chạy thử trên mô phỏng PC: ở z = 100, giới hạn mềm cho ρ ≈ 304…484 mm (ρ là bán kính trong mặt phẳng tay, không gồm d2); chưa giới hạn cho ρ ≈ 238…484 mm. Chưa lọc theo khoảng cách mesh ≥ 20 mm (mặt bao chỉ dùng q3 min và bảng q4_floor).

## 9. Vùng khoan chuyển thành bán khuyên và camera đối diện (2026-12-01, theo yêu cầu)
**Vùng khoan:** `[work_area] shape = annulus`: bán khuyên quanh trục J1, **r 345…495 mm, y ≥ 200 mm**, gá cao 100 mm, khối làm việc cao 30 mm (hình chữ nhật 394 × 88 cũ vẫn còn trong ini, `shape = rect`).
- **Diện tích 1353 cm²** (tính số: tích phân vành 345…495 với y ≥ 200; nửa vành đầy đủ y ≥ 0 là 1979 cm²).
- Đã kiểm trên mô phỏng PC: lưới cực 11 (r) × 15 (góc) × 3 độ cao (z = 130, 100, 90) = 495 điểm: **0 lỗi** (IK trong giới hạn mềm; K2–K4 nhỏ nhất 23,5 mm ≥ 20; K1–K3, K1–K4, đế–K2…K4 ≥ 60 mm theo ngưỡng đo; các cặp kề không xuyên). q1 dùng −83…49°. Điểm cách biên 10 mm ra ngoài (r 335 và 505) thì lỗi, đúng như vành 345…495 đã định. **Chưa kiểm** va chạm với gá / phôi, chưa kiểm trên máy; lưới thưa (bước ~15 mm theo r, ~8° theo góc) nên không thay cho kiểm chi tiết.
- Bốn đỉnh V1…V4: V1 (281, 200), V2 (453, 200), V3 (−453, 200), V4 (−281, 200) (V1, V4 là đầu vành trong; V2, V3 là đầu vành ngoài).

**Hai camera cùng lúc (sửa lại theo yêu cầu cùng ngày):**
- Camera 1 (giá dao): **giữ nguyên** bố trí cũ (cột (600, 0), cao 350, nghiêng 50°, nhìn về giá dao), dùng mặc định trong `camera_check.py`, tab VẬN HÀNH vẫn dùng camera này.
- Camera 2 (vùng khoan), mục `[camera_work]` trong `config.ini`: tâm **(−600, 0)** (nằm trên đường y = 0 của bàn, phía x âm, đối diện giá dao), cao **350 mm**, nghiêng xuống **30°**, yaw **35°** (nhìn chéo vào bán khuyên), tầm nhìn **giả định 60° × 45°** (chưa có thông số C260). Phủ **100%** lưới điểm mặt phôi (z = 100) và mặt trên khối làm việc (z = 130) của bán khuyên (1370 điểm × 2 mặt); với FOV giả định nhỏ hơn 45° × 34° còn 97% (z = 100) và 87% (z = 130). Chưa tính che khuất bởi robot, chưa kiểm trên máy.
- Quét dọc đường y = 0 với x từ −900 đến −500 (và 800…1000), cao 350 / 450 / 550, nghiêng 10…80°, yaw cả vòng: nhiều vị trí đạt 100% với FOV giả định; chọn x = −600 vì cùng cột / cùng độ cao với camera 1 và ngoài tầm với của tay (505 mm).
- Bố trí camera (300, 700) thử trước đó (phủ 93%) đã bỏ.
