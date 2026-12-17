# 24. Báo cáo đợt 2026-12-17: `config.yaml`, spindle servo, nạp / nhả mũi, jog

> **Ngày:** 2026-12-17. **Nguồn:** yêu cầu 4 phần của người dùng; mọi con số "đạt" dưới đây là kết quả chạy lại trong phiên này (PLC giả, robot giả, GUI chạy không hiển thị).
> **Chưa chạy gì trên PLC / robot / servo thật. Không mở kết nối MC tới 192.168.250.52. Chưa commit.**

## 1. Tóm tắt

| Phần | Làm gì | Trạng thái |
|---|---|---|
| I | `PC_Code/config.yaml` + `robot/yaml_cfg.py` (kiểm tra chặt) + nối vào planner / giới hạn / cụm gá | **đã chạy** (nạp + 8/8 jog, `planner.load_plan` / `trajectory.load_limits` không đổi khi khóa = null) |
| II | Spindle = MR-J3-10B qua QD75MH4: chương trình PLC `08_P_SPINDLE`, QD75MH4 giả, `spindle_link.py`, tài liệu | **đã chạy trên PLC giả**; chưa biên dịch GX Works2, chưa nối servo |
| III | Nạp / nhả mũi 5 bước, căn góc lục giác, khóa liên động, mô phỏng đầy đủ nạp → khoan → thả | **đã chạy trên PLC giả + GUI giả** |
| IV | Jog ±X ±Y ±Z (bước 0,2–5 cm, đường thẳng, chặn + báo đỏ), nút "Đọc điểm" | **đã chạy** logic + GUI giả; nhánh PLC thật **viết nhưng chưa thử** |

## 2. Phương pháp đã chọn và lý do

- **Đơn vị 16384 / vòng, góc = từ thấp Md.20 mod 16384** *(bản đầu ngày; **đã đổi sang 10000 cùng ngày**, xem docs/22 mục 3 và docs/27 mục 1A)*. ST của dự án không có `/`, `MOD`, AND theo bit; bản 16384 chọn lũy thừa của 2 để mọi phép "mod" thành cộng / trừ. Bản 10000 rút gọn mod 10000 bằng phép 16 bit trên cả hai word.
- **Căn góc chỉ chiều thuận, tối đa 1 chu kỳ; xoay N vòng nguyên giữ nguyên góc; kiểm góc lại sau mỗi lần xoay.** Một cơ chế duy nhất bảo đảm yêu cầu "kết thúc ở bội số 360°". Căn **trước mỗi lần vào gá** (nạp lẫn nhả) vì sau khoan spindle dừng ở góc bất kỳ.
- **Khóa liên động ở PLC** (`D520`, lý do 14 trong `03_P_CMD`): robot không thể RUN hạ vào gá khi lục giác chưa căn, kể cả PC lỗi.
- **Spindle trong chương trình riêng `08_P_SPINDLE`** (chỉ bản ST), thiết bị D500–D533 / M450–M465 là khoảng trống đã kiểm trong `qd75_defs.py`; không đụng 01..07 ngoài một dòng `RUN` ở `03_P_CMD`.
- **yaml chỉ làm chậm hơn ini** và không chứa giới hạn an toàn: tránh một file dễ sửa làm vượt bậc an toàn.
- **Quy trình nạp lập bằng `planner.line` / `ptp`**: dùng chính IK, giới hạn mềm, z_min của dự án. `tool_cycle` giữ độ cao chờ chung 79,5 mm (như `ChangeCfg.h_cho`). Ở tab VẬN HÀNH, khi bật quy trình yaml, điểm chờ / điểm dừng camera được **nâng lên ≥ `lift_mm` trên mặt gá** (và cộng `hole_offset_mm`) để robot không bị hạ xuống lại sau khi nâng; vì vậy điểm camera cao hơn ô "Độ cao chờ" (mặc định 40 mm → 50 mm). Tắt ô quy trình yaml thì về đúng kiểu cũ.
- **Jog = một `planner.line` kiểm cả đường**, từ chối ⇒ không có `Move` ⇒ không thể nạp xuống PLC (an toàn bằng cấu trúc, không chỉ bằng nút xám).

## 3. Kết quả kiểm (lệnh đã chạy lại)

| Việc | Kết quả |
|---|---|
| `gen_plc.py` (sinh lại, có sao lưu trước ở `_backup\truoc_spindle_servo_2026-12-17\`) | 8 file ST + 7 file List, **LINT đạt** (mỗi thiết bị ghi từ một khối) |
| `PLC_Simulation\il_test.py` | **29/29** bản List, **29/29** bản ST |
| `PLC_Simulation\sp_test.py` (mới) | **23/23** |
| `PC_Code\tools\test_jog.py` (mới) | **8/8** |
| `PC_Code\tools\demo_tool_cycle.py` (nạp G1 → khoan 2 lỗ → thả G1 → home) | 42 bước, không có vấn đề IK / giới hạn / z_min / khe hở; PLC giả chạy hết: robot về home lệch 0 xung, `D520 = 0`, spindle dừng + căn góc, sai số 0 đơn vị |
| GUI (không hiển thị): tab VẬN HÀNH, 4 tổ hợp: Trống→G1 và G1→G3 (mặc định GUI), mỗi cái có / không camera + nhận dạng ảnh | cả 4 lập được (35–46 bước, 256–279 s), `problems = []`, camera không báo sai, **không có bước hạ xuống sau khi nâng**; khu ③: jog xuống dưới `z_min` và ra ngoài tầm với bị **chặn + báo đỏ** |
| Link tài liệu | 616 liên kết, còn **2 lỗi cũ** (`Hardware/driver_para_set.md` → `Servo_Config_Driver.png`) |

## 4. File đổi

**Mới:** `PC_Code/config.yaml`, `robot/{yaml_cfg,tool_cycle,jog}.py`, `plc_link/spindle_link.py`, `gui/jog_panel.py`, `tools/{demo_tool_cycle,test_jog}.py`, `PLC_Simulation/sp_test.py`, `Mitsubishi_Code/st/08_P_SPINDLE.st` (sinh), `docs/22`, `23`, `24`.
**Sửa code:** `Shared/qd75_defs.py` (khối SPINDLE), `Mitsubishi_Code/gen_plc.py` (`st_spindle`, lý do 14), `st/03_P_CMD.st` (sinh), `PLC_Simulation/{fake_plc,il_sim}.py` (QD75MH4 giả, bộ nhớ đệm theo unit), `robot/{planner,trajectory,tool_rack}.py` (nạp yaml), `gui/{operate,pulse_sim}.py`, `requirements.txt` (`pyyaml`).
**Sửa tài liệu (kể cả bổ sung sau: `docs/25` mới + `docs/00, 02, 03, 05, 20`):** `CLAUDE.md`, `README.md`, `docs/00, 01, 02, 04, 05, 06, 07, 08, 09, 10, 20`, `Hardware/Hardware_Design.md`, `Mitsubishi_Code/{CAU_TRUC_CODE_PLC,QD75D4_Cau_Hinh}.md`, chú thích `[spindle]` trong `config.ini`.
**Di chuyển:** `spindle_control/` → `un_use/spindle_control/` (ghi trong `un_use/README.md`).

Nội dung `docs/11`, `Safety.md`, `[safety_tier]`, `[soft_limits]`, `speed_limit_pps` **không đổi**.

## 5. Phải làm trên máy thật (không làm được ở đây)

1. Biên dịch `st/08_P_SPINDLE.st` + `st/03_P_CMD.st` trong GX Works2 (cú pháp ST chưa kiểm).
2. Đối chiếu sổ tay QD75MH4 / MR-J3-B: bố cục X/Y, bộ nhớ đệm, tham số, mã lỗi (docs/22 mục 2, 4, 9). Mọi chỗ chưa có số ghi rõ "đối chiếu", không bịa.
3. Dạy `hex_offset_deg`, đo `chuck_len_mm`, độ cao gá, `hole_offset_mm` (dùng nút **Đọc điểm**).
4. Quyết định hệ vị trí tuyệt đối (pin) cho servo spindle; giới hạn mô-men khi nạp ren.
5. Cho biết **tham số bạn muốn chỉnh** vào `config.yaml` (đã sắp theo nhóm: quỹ đạo / khoan / spindle / nạp-nhả / jog).

## 6. Câu hỏi mở / rủi ro

- **J4 là MR-J3-10A hay MR-J3-10B?** Tài liệu cũ ghi 10A. Nếu thực tế chỉ có một MR-J3-10B, cần làm rõ nó thuộc J4 hay đầu khoan (docs/22 mục 1).
- **Góc khớp tới ~84° (G1)** khi tới gá và ≈ 79° khi khoan 2 lỗ mặc định: vượt ±45° của bậc B; chỉ chạy thật khi QD75 bậc D đã kiểm (docs/23 mục 5). Thông báo này đã có sẵn từ trước, nay thấy rõ hơn.
- `planner.load_plan` / `trajectory.load_limits` nay **đọc `config.yaml`**, nên `ptp_list.py --real` và GUI cũng đọc. Yaml chỉ làm chậm hơn; nhưng yaml hỏng hoặc máy khác thiếu PyYAML sẽ làm **dừng cả GUI lẫn ptp_list** (có báo khóa nào sai).
- Nhánh **jog PLC thật** đã viết, **chưa thử trên máy** (đi qua `run_moves`, gửi RESET mỗi bước, cần D325 = 3).
- Bảng rpm 2800–4000 v/ph **không dựa trên mô hình động cơ**: đối chiếu nameplate motor nối MR-J3-10B trước khi dùng.
- **Chưa commit** gì.
- **Nhả mũi** (xoay ngược N vòng) là suy luận đối xứng, **chưa kiểm**.
- Tốc độ khoan 2800–4000 v/ph và ăn dao 0,03 mm/vòng là **gợi ý khởi đầu**, chưa theo vật liệu.
- `dwell_bottom_s` (`config.yaml`) chưa nối vào `planner.hole`; `jog.line = false` bị từ chối.
- `config.ini [safety_tier] override_max = 0,45` vs CLAUDE.md "luôn 0,25": không đổi, lệnh thật vẫn phải gõ `--override 0.25`.

## 7. Cách xem lại

```powershell
PC_Code\.venv\Scripts\python.exe PC_Code\main.py          # tab VẬN HÀNH (nạp -> khoan -> thả), tab PLC / THỰC TẾ khu ③ (jog)
PC_Code\.venv\Scripts\python.exe PC_Code\tools\demo_tool_cycle.py
```
Xem [docs/23](23_QUY_TRINH_THAY_KHOAN_JOG_CONFIG_YAML.md) mục 3–4 cho từng nút.
