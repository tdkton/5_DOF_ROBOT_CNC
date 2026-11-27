# Kế hoạch triển khai – Robot 4 DOF khoan lỗ tự động (ThuanMan RobotCNC)

> Ngày lập: 2026-11-22. Tài liệu sống: cập nhật trạng thái `[ ]` / `[x]` khi làm.
> Phần cứng: [Hardware/Hardware_Design.md](../Hardware/Hardware_Design.md) · Sơ đồ: [Hardware/System_Diagram](../Hardware/System_Diagram/Thuan_Man_CNCRobot.png)

---

## 0. Bài toán và phạm vi

**Nhiệm vụ của robot:** nhận danh sách lỗ cần khoan (toạ độ, đường kính, chiều sâu) → camera xác định vị trí phôi và
loại mũi khoan → robot lấy/kiểm tra mũi khoan → khoan lần lượt từng lỗ → báo kết quả.

### 0.1. Robot này khoan được gì (giới hạn cần chấp nhận ngay từ đầu)

| Đặc điểm | Hệ quả cho việc khoan |
|---|---|
| 4 DOF: chỉ điều khiển được (x, y, z, pitch). Trục dao luôn nằm trong mặt phẳng tay đòn (quay theo q1) | **Khoan lỗ thẳng đứng (pitch = −90°) trên mặt phẳng nằm ngang** là trường hợp chuẩn, đặt được ở mọi điểm trong workspace. Lỗ nghiêng chỉ làm được khi hướng lỗ trùng hướng tay đòn tại điểm đó → để giai đoạn sau |
| Tay máy nối tiếp, cổ tay + giá kẹp spindle in 3D, J3 qua dây đai, J4 qua hộp số vuông góc có khe hở | Độ cứng thấp. Lực dọc trục khi khoan đẩy mũi dao lệch → **mũi khoan nhỏ (≤ 3–4 mm), vật liệu mềm** (gỗ, MDF, nhựa, mica, PCB, nhôm tấm mỏng), **ăn dao chậm + khoan mổ (peck)** |
| Mô-men J2 ước lượng ~18 N·m chỉ do trọng lực + quán tính (chưa tính motor) | Lực đẩy khoan ở tầm với 400–500 mm cộng thêm hàng chục N·m → phải **đo thực tế** trước khi chốt vật liệu/đường kính |
| Spindle BS52 400 W kẹp ER11 | Mũi khoan tối đa ~7 mm; tốc độ 3 000–12 000 v/ph |
| Độ chính xác điển hình của tay máy loại này sau hiệu chuẩn: ~±0.5–1 mm | Phù hợp khoan theo bản vẽ thông thường, **không** phù hợp lỗ lắp ghép chính xác |

**Phạm vi phiên bản 1 (đề xuất):** khoan lỗ thẳng đứng, Ø1–4 mm, trên phôi phẳng đặt trên bàn 800×600, vật liệu
gỗ/nhựa/PCB/nhôm ≤ 3 mm, sai số vị trí lỗ mục tiêu ≤ 1 mm.

### 0.2. Phương án nâng cấp đáng cân nhắc: trục ăn dao riêng
Thay vì dùng cả 4 khớp nội suy để đẩy mũi khoan theo đường thẳng (sai số tích luỹ của 4 khớp + độ đàn hồi),
gắn spindle lên **một bàn trượt ăn dao ngắn (30–50 mm)**: robot chỉ định vị rồi **đứng yên (servo lock)**, bàn trượt
làm nhiệm vụ khoan.
- Rẻ nhất: **xi-lanh khí nén + giảm chấn dầu** (điều khiển bằng 1–2 ngõ ra QY82P, cảm biến hành trình về QX42P).
- Hoặc vít me + step/servo nhỏ (cần thêm bộ phát xung, vì QD75D4 đã dùng hết 4 trục).

Lợi ích: lỗ thẳng hơn, ăn dao đều, robot không chịu tải động khi khoan. **Khuyến nghị làm v1 bằng nội suy 4 khớp
(phần mềm đã gần có sẵn), đo kết quả, rồi quyết định có thêm trục ăn dao hay không.**

---

## 1. Hiện trạng dự án (đã có)

| Hạng mục | Vị trí | Trạng thái |
|---|---|---|
| CAD robot, spindle, tool nam châm | [CAD_Design/](../CAD_Design/) | Có; spindle trong CAD là HTNC Ø65, chưa phải BS52 Ø52 |
| FK / IK 4 DOF, bảng DH đo từ CAD | [PC_Code/robot/kinematics.py](../PC_Code/robot/kinematics.py) | Xong, đã kiểm chứng chéo bằng Simscape |
| Giới hạn khớp chống va chạm | [PC_Code/docs/GIOI_HAN_GOC_KHOP.md](../PC_Code/docs/GIOI_HAN_GOC_KHOP.md) | Xong (mô phỏng), cần kiểm tra trên máy thật |
| Quỹ đạo S-curve, đường thẳng / cung tròn Descartes | [PC_Code/robot/trajectory.py](../PC_Code/robot/trajectory.py) | Xong |
| GUI mô phỏng 3D | [PC_Code/gui/main_window.py](../PC_Code/gui/main_window.py) | Xong |
| Mô phỏng Simscape (kiểm chứng động học) | [Matlab_Simulation/](../Matlab_Simulation/) | Xong |
| Giao tiếp PC ↔ PLC (MC protocol, TCP 5010), PLC giả lập, chu kỳ khoan | [plc_comm.py](../PC_Code/plc_link/plc_comm.py), [plc_job.py](../PC_Code/plc_link/plc_job.py) | Xong ngoại tuyến (giả lập); chưa chạy máy thật |
| Chia đoạn 4 trục (≤ 590 đoạn, trục chuẩn Pr.20 = 1) và PLC V2 (7 chương trình ST, giao thức LOAD/RUN/STOP) | [qd75_trajectory.py](../PC_Code/plc_link/qd75_trajectory.py), [Mitsubishi_Code/](../Mitsubishi_Code/CAU_TRUC_CODE_PLC.md) | Viết xong, kiểm chứng trong giả lập; **chưa biên dịch / chạy trên máy thật** |
| Homing, spindle, an toàn, camera, chu trình khoan, thay tool, HMI vận hành | — | **Chưa có** |

---

## 2. Việc phải chốt NGAY (chặn các bước sau)

- [ ] **Driver J4 là MR-J3-10A hay MR-J3-10B?** `Hardware_Design.md` ghi **10A**, sơ đồ hệ thống ghi **10B**.
      QD75D4 phát **xung**; MR-J3-**B** dùng SSCNET III, **không nhận xung** → nếu đúng là 10B thì phải đổi sang 10A
      (hoặc đổi module định vị sang QD75MH/QD77MS – không đáng). Đây là rủi ro lớn nhất về phần cứng.
- [ ] **Motor thật từng khớp và có tương thích driver không.** CAD ghi HG-KR43 cho J1–J3; MR-JE-40A đi với dòng
      **HG-KN43 / HG-SN** (HG-KR là dòng của MR-J4). Đọc nhãn motor và tra bảng tương thích trong manual MR-JE.
      Motor J4 chưa có trong CAD (giả định HF-KP13).
- [ ] **Tỉ số truyền thật:** bộ giảm tốc J1 (Ø115), SHF-20-**xx** ở J2/J3 (50/80/100/120/160), tỉ số dây đai J3,
      hộp số vuông góc J4. `config.ini [drive] gear_ratio` hiện là **giá trị tạm** – sai tỉ số = robot chạy sai góc.
- [ ] **Cài điện tử gear driver** (MR-JE: PA05 / PA06 / PA07; MR-J3: PA05 / PA06 / PA07) và chốt `pulse_per_rev`.
- [ ] **Driver spindle BS52:** cách bật/tắt (enable, chiều quay) và cách đặt tốc độ (biến trở / 0–10 V / PWM).
      PLC hiện chỉ có QX42P (vào) + QY82P (ra số) → hoặc tốc độ cố định bằng biến trở, hoặc thêm module analog
      (ví dụ Q62DAN) để đặt tốc độ từ PLC.
- [ ] **"Thay đầu tool" cụ thể là gì** (xem mục 9): đổi mũi khoan khác đường kính? đổi cả cụm tool bằng nam châm
      (`CAD_Design/tool_namcham`)? Quyết định này ảnh hưởng cơ khí giá kẹp và chương trình.
- [ ] **Vị trí camera:** cố định trên cao (khuyến nghị) hay gắn trên tay (eye-in-hand).
- [ ] Thay part spindle trong CAD bằng BS52 → chạy lại `main.py` để đo lại `d_tool` (hiện 250.10 mm).

---

## 3. Kiến trúc hệ thống

```
┌──────────────────────────── PC (Python) ─────────────────────────────┐
│  HMI vận hành (PyQt)                                                  │
│    │                                                                  │
│  Job manager ── đọc danh sách lỗ (CSV / DXF / G-code G81/G83)         │
│    │                                                                  │
│  Vision ── camera → vị trí phôi (marker ArUco) + loại mũi khoan (YOLO)│
│    │                                                                  │
│  Planner ── biến đổi toạ độ phôi→robot, sắp thứ tự lỗ, chu trình khoan│
│    │        IK + S-curve (robot/kinematics.py, robot/trajectory.py)   │
│    │        kiểm tra giới hạn mềm / va chạm trước khi gửi             │
│  PLC link ── MC protocol: nạp đoạn quỹ đạo, lệnh, đọc trạng thái,     │
│              heartbeat                                                │
└───────────────────────────────┬──────────────────────────────────────┘
                                │ Ethernet (MC protocol, 192.168.250.52:5010)
┌───────────────────────────────▼──────────────────────────────────────┐
│ PLC Q10UDEH (chủ về AN TOÀN – không phụ thuộc PC)                     │
│  • Máy trạng thái: OFF → SERVO_ON → HOMING → READY → RUN → FAULT       │
│  • QD75D4: OPR (homing) với PM-L25, JOG, nội suy 4 trục 590 đoạn       │
│  • QY82P: servo-on, reset alarm, spindle run, đèn tháp, (van khí)      │
│  • QX42P: E-stop, alarm driver, spindle ready, cửa an toàn, nút bấm    │
│  • Interlock: spindle chỉ chạy khi READY/RUN; mất heartbeat PC → dừng   │
└──────┬──────────┬───────────┬───────────┬───────────────┬────────────┘
   xung vi sai (PP/NP) + DOG(PM-L25) + ZERO (pha Z)        │ relay/SSR
  MR-JE-40A   MR-JE-40A   MR-JE-40A   MR-J3-10A          Driver spindle BS52
     J1          J2          J3          J4                 48 VDC
```

**Nguyên tắc chia việc:**
- **PLC** chịu trách nhiệm an toàn, homing, thực thi chuyển động đã nạp, bật/tắt spindle. PC mất kết nối thì máy
  phải tự dừng an toàn.
- **PC** chịu trách nhiệm tính toán: IK, quỹ đạo, thị giác, kế hoạch khoan. Mọi quỹ đạo được **mô phỏng và kiểm tra
  giới hạn trên PC trước** khi gửi.

---

## 4. Cấu trúc code đề xuất

Tách lõi tính toán đang nằm trong `PC_Code/robot/` thành một gói dùng chung, để mô phỏng và máy thật
dùng **cùng một** FK/IK/quỹ đạo:

```
ThuanMan_RobotCNC/
├── robot_core/            # (chuyển từ PC_Code/robot) kinematics, trajectory, config, workspace, collision
├── plc/                   # (từ PC_Code/plc_link) plc_comm, qd75_trajectory, device_map.py, fake_plc.py
├── vision/                # camera.py, calib_intrinsic.py, calib_handeye.py, aruco_pose.py, tool_detect.py (YOLO)
├── drilling/              # job.py (đọc CSV/DXF/G-code), planner.py (chu trình khoan), sequencing.py (thứ tự lỗ)
├── app/                   # HMI vận hành: main.py, màn hình Job / Jog / Calib / Log
├── PC_Code/      # GUI mô phỏng – import robot_core
├── Matlab_Simulation/     # giữ nguyên (kiểm chứng động học)
├── PLC_Program/           # project GX Works2 + bản export ladder dạng text để quản lý phiên bản
├── tests/                 # pytest: FK/IK round-trip, chia đoạn QD75, planner, fake PLC
└── PLANNING.md
```

- [ ] `git init` + commit trạng thái hiện tại trước khi tái cấu trúc (dự án chưa có git).
- [ ] `fake_plc.py`: giả lập các thanh ghi D/M + QD75 (vị trí chạy theo đoạn đã nạp) → phát triển và test toàn bộ
      phần mềm PC **không cần máy thật**.

---

## 5. Lộ trình theo giai đoạn

Mỗi giai đoạn có **tiêu chí hoàn thành** – chưa đạt thì không sang giai đoạn sau.

### Giai đoạn 1 – Điện, đấu nối, an toàn (tuần 1–2)
- [ ] Bảng I/O đầy đủ (QX42P / QY82P / chân QD75D4) → bổ sung vào `PLC_Device_Map.md`.
- [ ] Đấu QD75D4 → driver: xung vi sai PP/NP (driver đặt PA13 nhận "xung + hướng", logic đúng), servo-on, reset,
      ALM, INP; mỗi trục: DOG ← PM-L25, ZERO ← pha Z (OP) của encoder.
- [ ] Kiểm tra PM-L25 là NPN hay PNP so với kiểu common chân DOG của QD75D4.
- [ ] **Chuỗi E-stop cứng** (không qua PLC): cắt EMG của 4 driver + cắt nguồn spindle. Thêm công tắc hành trình cứng
      ở J2/J3 (2 khớp có va chạm cơ khí thật theo `GIOI_HAN_GOC_KHOP.md`).
- [ ] Spindle: relay/SSR từ QY82P, tín hiệu báo lỗi/ready về QX42P nếu driver có.
- [ ] Phanh: kiểm tra motor J2/J3 có phanh không. Nếu không, tay sẽ rơi khi tắt servo → cần chống đỡ khi tắt nguồn.

**Hoàn thành khi:** nhấn E-stop ở bất kỳ trạng thái nào → 4 servo + spindle dừng; mọi I/O kiểm tra đúng trên GX Works2.

### Giai đoạn 2 – Đưa từng trục vào hoạt động (tuần 2–3)
- [ ] Cài driver: chế độ vị trí, điện tử gear, giới hạn mô-men ban đầu thấp (30–50 %).
- [ ] JOG từng trục từ PLC/HMI, tốc độ thấp; xác nhận **chiều quay** → sửa `config.ini [drive] dir` / `[joint_zero] direction`.
- [ ] **Kiểm tra tỉ số truyền**: lệnh quay 90° → đo bằng thước đo góc / đồng hồ so → sửa `gear_ratio`.
- [ ] **Homing (OPR)** bằng QD75: kiểu "near-point dog" dùng PM-L25 + pha Z; sau OPR viết vị trí home khớp với
      `home_offset_deg`. Thứ tự homing an toàn: J4 → J3 → J2 → J1 (thu dao về trước).
- [ ] Giới hạn mềm trên QD75 (Pr.12/Pr.13) theo `[soft_limits]` → lớp bảo vệ thứ 2 sau phần mềm PC.
- [ ] Auto-tuning driver từng trục (với tải thật), ghi lại thông số.

**Hoàn thành khi:** homing lặp 10 lần, sai lệch vị trí home ≤ 1 xung pha Z; mỗi trục chạy đủ dải mềm không va chạm.

### Giai đoạn 3 – Chuyển động phối hợp 4 trục (tuần 3–4)
- [ ] Nạp PLC V2 (`Mitsubishi_Code/st/`) và chạy thử `plc_job.py --real` trên máy thật: PTP S-curve, rồi đường thẳng, rồi cung tròn.
- [ ] So sánh vị trí đọc về (D220..D227) với quỹ đạo lệnh; log ra file.
- [ ] **Quỹ đạo dài hơn 590 đoạn**: nạp kép (double-buffer) hoặc chia job thành nhiều lô – với khoan, mỗi lỗ chỉ
      cần vài chục đoạn nên thường **nạp theo từng lỗ** là đủ.
- [ ] Đo rung thực tế ở mũi dao (camera tốc độ cao / gia tốc kế điện thoại gắn spindle) → chỉnh `[motion_limits]`.
- [ ] Heartbeat PC → PLC (ví dụ PC tăng D-counter mỗi 100 ms; PLC dừng nếu 500 ms không đổi).

**Hoàn thành khi:** mũi dao vẽ được đường thẳng 200 mm và vòng tròn R50 bằng bút trên giấy, sai lệch ≤ 1 mm.

### Giai đoạn 4 – Hiệu chuẩn độ chính xác (tuần 4–5)
- [ ] **Hiệu chuẩn TCP** (d_tool + lệch tâm mũi): xoay quanh 1 điểm mũi nhọn cố định ở nhiều tư thế, giải bình phương tối thiểu.
- [ ] **Hiệu chuẩn hệ toạ độ bàn**: chạm mũi nhọn vào 3–4 điểm chuẩn trên bàn → ma trận bàn→robot.
- [ ] (Nâng cao) Hiệu chuẩn DH: đo ~30 tư thế bằng điểm chuẩn, tối ưu offset góc và độ dài khâu.
- [ ] Đo độ lặp lại (ISO 9283 rút gọn: 5 điểm × 30 lần) và độ chính xác tuyệt đối → ghi vào tài liệu.

**Hoàn thành khi:** có số đo độ lặp lại và độ chính xác thật → quyết định dung sai lỗ có thể cam kết.

### Giai đoạn 5 – Chu trình khoan (tuần 5–7) – **trọng tâm ứng dụng**
- [ ] **Định dạng job**: CSV `x, y, d, depth, material` trong hệ toạ độ phôi; sau đó thêm đọc DXF (tâm các CIRCLE) và
      G-code G81/G83.
- [ ] **Chu trình 1 lỗ** (giống G83 – khoan mổ):
  1. PTP S-curve (không gian khớp) tới điểm an toàn phía trên lỗ: `P_safe = P_lỗ + n · h_an_toàn` (h ≈ 10–20 mm).
  2. Đợi spindle đủ tốc (lần đầu) – kiểm tra tín hiệu spindle ready.
  3. Đi thẳng Descartes xuống `P_lỗ + n · 1 mm` với tốc độ tiếp cận.
  4. Ăn dao theo đường thẳng dọc trục spindle với **feed F (mm/s)**, mỗi lần sâu `q_peck`, rút lên `r` để thoát phoi,
     lặp tới đủ chiều sâu (+ phần vượt mũi khoan 118° nếu khoan thủng: `0.3·d`).
  5. Rút thẳng lên `P_safe`, chuyển sang lỗ tiếp theo.
- [ ] **Bảng thông số cắt** theo vật liệu & đường kính (tốc độ spindle, F, q_peck) – bắt đầu bảo thủ, chỉnh theo thử nghiệm.
- [ ] **Thứ tự lỗ**: nearest-neighbour + 2-opt (giảm quãng đường), nhóm theo đường kính mũi khoan (giảm số lần thay tool).
- [ ] **Kiểm tra trước khi chạy** (trên PC, mô phỏng toàn job trong GUI): mọi lỗ có IK, trong giới hạn mềm, không va chạm,
      không gần điểm kỳ dị; ước lượng thời gian job.
- [ ] Thử nghiệm: khoan lưới 5×5 lỗ trên gỗ/mica → đo vị trí lỗ (máy scan / thước kẹp / ảnh) → bảng sai số.
- [ ] **Đo độ võng do lực khoan**: đồng hồ so chạm spindle khi khoan; nếu lỗ bị lệch/xiên nhiều → xem lại mục 0.2 (trục ăn dao).
- [ ] (Tuỳ chọn) Giám sát tải: đọc mô-men từ driver (analog monitor MO1/MO2 → module analog) để phát hiện gãy mũi / kẹt.

**Hoàn thành khi:** khoan đúng 1 job thật (≥ 20 lỗ) từ file CSV, sai số vị trí lỗ đạt mục tiêu ở mục 0.1.

### Giai đoạn 6 – Thị giác máy (song song từ tuần 4, ghép ở tuần 7–8)
- [ ] Chọn camera (USB3 / GigE công nghiệp, ≥ 5 MP nếu nhìn cả bàn 800×600 → ~0.2–0.3 mm/pixel), đèn chiếu cố định.
- [ ] Hiệu chuẩn nội (bàn cờ, OpenCV) + bỏ méo ảnh.
- [ ] **Hiệu chuẩn camera → robot**: camera cố định → đặt marker, robot chạm mũi nhọn vào marker để lấy cặp điểm
      → ma trận đồng nhất (hoặc homography cho mặt bàn phẳng – đơn giản và đủ dùng).
- [ ] **Định vị phôi**: dán 3–4 marker ArUco lên phôi/đồ gá → pose phôi → biến đổi toạ độ lỗ từ hệ phôi sang hệ robot.
      Ổn định và chính xác hơn YOLO cho bài toán này.
- [ ] **Nhận diện loại tool**: YOLO (YOLOv8n/v11n) cho loại mũi/đầu tool trên giá; dữ liệu ~200–500 ảnh/loại tự chụp.
      Có thể bổ sung đo đường kính mũi bằng xử lý ảnh (đếm pixel dưới đèn nền) để kiểm tra chéo.
- [ ] (Tuỳ chọn) Chụp kiểm tra sau khoan: phát hiện lỗ (Hough circle) → so với bản vẽ → báo cáo sai số tự động.

**Hoàn thành khi:** đặt phôi lệch ngẫu nhiên trên bàn, hệ thống vẫn khoan đúng vị trí trong dung sai.

### Giai đoạn 7 – Thay tool (tuần 8–10)
Xem lựa chọn ở mục 9. Các bước chung:
- [ ] Thiết kế giá tool cố định trên bàn, vị trí từng ô được dạy (teach) và kiểm tra lại bằng camera.
- [ ] Chu trình nhả tool / lấy tool (chuyển động thẳng đứng chậm, cảm biến xác nhận có tool).
- [ ] Bảng tool: id, loại, đường kính, chiều dài nhô (bù TCP theo chiều dài từng tool), số lỗ đã khoan (tuổi thọ).
- [ ] Đo chiều dài tool sau khi thay (chạm cảm biến tool-setter cố định) → bù z.

### Giai đoạn 8 – HMI vận hành & hoàn thiện (tuần 10–12)
- [ ] Màn hình: Kết nối/Trạng thái, JOG & Homing, Hiệu chuẩn, Job (nạp file, xem trước 3D, chạy/tạm dừng/dừng), Tool, Log/Alarm.
- [ ] Tạm dừng / tiếp tục job giữa chừng (lưu chỉ số lỗ), khôi phục sau lỗi.
- [ ] Nhật ký: mỗi job lưu thời gian, lỗ, alarm, ảnh trước/sau.
- [ ] Tài liệu vận hành + bảo trì; video demo.

---

## 6. Máy trạng thái PLC (tối thiểu)

| Trạng thái | Vào khi | Cho phép | Ra khi |
|---|---|---|---|
| OFF | Mới bật nguồn / E-stop | Reset lỗi | Nhấn Servo ON, không alarm |
| SERVO_ON | Servo bật | JOG chậm, Homing | Homing xong → HOMED |
| READY | Đã homing | JOG, nạp quỹ đạo, bật spindle | RUN (D320 = 2) → RUN |
| RUN | Đang chạy quỹ đạo | Dừng (STOP, D320 = 3), giảm tốc override | Xong → READY; lỗi → FAULT |
| FAULT | Alarm driver, lỗi QD75, mất heartbeat, cửa mở, spindle lỗi | Chỉ Reset | Reset + hết nguyên nhân → SERVO_ON |

Quy tắc: spindle **tắt** ở mọi trạng thái trừ READY/RUN; vào FAULT → dừng trục (giảm tốc nhanh) + tắt spindle.
Mất điện/khởi động lại → bắt buộc homing lại (encoder tương đối) trừ khi motor có encoder tuyệt đối + pin.

---

## 7. Kiểm thử

| Mức | Nội dung | Công cụ |
|---|---|---|
| Đơn vị | FK/IK round-trip, chia đoạn QD75, quy đổi xung, đọc job, planner | pytest |
| Mô phỏng | Toàn job chạy với `fake_plc` + GUI 3D, kiểm tra va chạm | PC_Code, Simscape |
| PLC offline | Ladder với GX Simulator2 | GX Works2 |
| Máy thật – không dao | Chạy job với bút / mũi nhọn, tốc độ 25 % → 100 % | — |
| Máy thật – có khoan | Vật liệu mềm trước, mũi nhỏ trước | đồng hồ so, thước kẹp |

---

## 8. Rủi ro chính

| Rủi ro | Mức | Giảm thiểu |
|---|---|---|
| Driver J4 loại B không nhận xung | Cao | Xác nhận ngay (mục 2) |
| Motor không tương thích driver MR-JE | Cao | Tra manual trước khi đấu |
| Tỉ số truyền sai → sai góc | Cao | Đo thực tế ở giai đoạn 2 |
| Độ cứng thấp → lỗ lệch/xiên, gãy mũi | Cao | Mũi nhỏ, feed thấp, peck; cân nhắc trục ăn dao (0.2) |
| Cổ tay in 3D nứt/biến dạng do rung spindle | Trung bình | Infill cao/PETG-CF, hoặc gia công nhôm partlink4 |
| Khe hở hộp số J4 → lệch hướng dao | Trung bình | Luôn tiếp cận lỗ từ cùng một phía; đo backlash |
| J2/J3 không phanh → rơi tay khi mất điện | Trung bình | Kiểm tra, thêm phanh hoặc đối trọng/lò xo |
| Phoi/bụi bám camera, cảm biến | Thấp | Hút bụi tại mũi khoan, che chắn camera |

---

## 9. Về chức năng "thay đầu tool"

Spindle BS52 dùng collet ER11 → thay mũi tự động **trực tiếp trên collet** cần cờ-lê, gần như không làm được.
Ba hướng khả thi, theo độ khó tăng dần:

1. **Thay tay có hỗ trợ (khuyến nghị cho v1):** phần mềm dừng, đưa spindle về vị trí thay, báo mũi cần lắp; camera
   chụp mũi vừa lắp để **xác nhận đúng loại/đường kính**; đo chiều dài bằng tool-setter. Vẫn đúng tinh thần
   "camera nhận diện loại tool".
2. **Đầu thay nhanh chuôi lục giác 1/4"** (loại bấm-nhả bằng ống trượt) lắp vào collet: mỗi mũi khoan gắn sẵn chuôi
   lục giác; giá tool có cơ cấu đẩy ống trượt (cam cố định hoặc xi-lanh khí nhỏ). Đổi được mũi tự động, chi phí thấp,
   nhưng độ đảo tâm kém hơn collet.
3. **Đổi cả cụm tool bằng khớp nối nam châm** (`tool_namcham` trong CAD): nam châm chỉ giữ dọc trục, **không truyền
   được mô-men cắt** → cần thêm chốt định vị / khớp chìa. Phù hợp nếu "tool" là các đầu không quay (bút vạch dấu,
   đầu hút, đầu dò), không phù hợp làm khớp truyền động cho mũi khoan.

Gợi ý: v1 làm hướng 1, thiết kế giá tool để sau nâng lên hướng 2.

---

## 10. Việc nên làm trong tuần này

1. Xác nhận driver J4 (10A/10B), mã motor, tỉ số truyền, driver spindle (mục 2).
2. `git init`, commit hiện trạng; tách `robot_core/` và viết `fake_plc.py`.
3. Lập bảng I/O và bản vẽ đấu dây; đấu chuỗi E-stop.
4. Viết phần PLC: máy trạng thái + JOG + homing cho 1 trục, rồi nhân lên 4 trục.
5. Viết `drilling/job.py` + `drilling/planner.py` (chu trình 1 lỗ) và chạy thử toàn job trong GUI mô phỏng.
