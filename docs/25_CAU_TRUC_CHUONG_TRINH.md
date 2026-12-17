# 25. Cấu trúc chương trình (program structure): thư mục nào chứa gì, module nào gọi module nào

> **Ngày:** 2026-12-17. **Nguồn:** liệt kê thư mục thật (đã chạy `ls`) + dòng đầu docstring của từng file `.py` (đã đọc bằng chương trình). Mô tả file không có docstring (`tools/gadao_*`) **suy từ tên, chưa đọc**.
> Mục lục theo *tài liệu* nằm ở [00_MUC_LUC.md](00_MUC_LUC.md); file này theo *chương trình*. Khi thêm / đổi module: sửa tại đây và dòng tương ứng ở docs/00.

## 1. Sơ đồ tổng

```
                config.ini (an toàn, hình học, truyền động)      config.yaml (quy trình, khoan, spindle, jog)
                          │ robot/config.py                        │ robot/yaml_cfg.py (kiểm chặt; chỉ làm chậm hơn ini)
                          ▼                                        ▼
  PC_Code ── robot/ (động học, quỹ đạo, planner, nạp/nhả, jog, thị giác, va chạm) ──┐
     │            ▲                                                                │ Move (quỹ đạo khớp)
     │       gui/ (cửa sổ PySide6 + PyVista: mô phỏng, VẬN HÀNH, PLC/THỰC TẾ, CAMERA)│
     │                                                                              ▼
     └──── plc_link/ (chia đoạn QD75, giao thức lệnh D320, spindle D500, MC protocol) ──MC──▶ PLC Q10UDEH
                                                                                         │ 8 chương trình ST (Mitsubishi_Code/st)
  Shared/qd75_defs.py  ◀── nguồn thiết bị DUY NHẤT: gen_plc.py, PC, PLC_Simulation cùng đọc ──┤
                                                                                         ▼
  PLC_Simulation/ (PLC giả + QD75D4 giả + QD75MH4 giả, chạy chính file .st/.txt)   QD75D4 → 4 driver → khớp J1..J4
                                                                                   QD75MH4 → MR-J3-10B → spindle
```

## 2. Gốc dự án

| Thư mục / file | Chứa gì | Ghi chú |
|---|---|---|
| `CLAUDE.md`, `README.md` | quy tắc làm việc / giới thiệu | gốc chỉ giữ 2 file |
| `docs/` | tài liệu hướng dẫn `00`–`25`, `Safety.md`, `KET_NOI_PLC_THAT.md`, chuyên đề (`ga_dao`, `vung_lam_viec`, `direction`, `caution`, `command_collection`), `bao_cao/`, `img/` | mục lục: docs/00 |
| `PC_Code/` | toàn bộ phần mềm PC (mục 3) | |
| `Mitsubishi_Code/` | sinh và chứa chương trình PLC (mục 4) | |
| `PLC_Simulation/` | PLC giả để kiểm logic (mục 5) | |
| `Shared/` | `qd75_defs.py`: bảng thiết bị D / M / X / Y / bộ nhớ đệm, mã lệnh, lý do từ chối, khối SPINDLE | **không di chuyển** (đưa vào `sys.path` bằng đường dẫn tương đối) |
| `Hardware/` | thiết kế phần cứng, tham số driver, hộp số, ảnh thiết bị, sơ đồ | `Hardware_Design.md`, `driver_para_set.md`, `Truyen_Dong_QD75_Driver_HopSo.md`, `robot_part*` |
| `Robot_Operation/` | kế hoạch vận hành, quy trình đề xuất | `PLANNING.md`, `Quy_Trinh_De_Xuat.md` |
| `Matlab_Simulation/` | mô hình Simscape + động học MATLAB (chỉ động học) | `README.md` |
| `media/` | ảnh, video cho README | |
| `man (1)/` | **CAD đang dùng** (`ROBOT_2.STEP`), chưa vào git | không đọc, không di chuyển |
| `CAD_Design/` | CAD đời trước + gá dao (`tool_rack.py` đọc) | không di chuyển |
| `un_use/`, `_backup/`, `_trash/` | đã loại / sao lưu | bị chặn đọc; `un_use/README.md` ghi lý do. Từ 2026-12-17 có `un_use/spindle_control/` |

## 3. `PC_Code/`

| Phần | Chứa gì |
|---|---|
| `main.py`, `run.bat` | khởi động giao diện (tự dựng lại mesh nếu STEP đổi) |
| `config.ini` | an toàn (`[safety_tier]`, `[soft_limits]`…), hình học DH, truyền động, gá dao, vùng làm việc, camera |
| `config.yaml` | tham số **quy trình** chỉnh hàng ngày: quỹ đạo (ghi đè tùy chọn), khoan, spindle, nạp/nhả, jog ([docs/23](23_QUY_TRINH_THAY_KHOAN_JOG_CONFIG_YAML.md)) |
| `requirements.txt` | thư viện (có `pyyaml`) |
| `assets/` | mesh / cache CAD sinh tự động, `cad_report.json` |
| `jobs/` | `sample_plate.json` (mẫu kế hoạch khoan) |
| `logs/` | **code ghi vào** (ảnh + nhật ký camera); đừng di chuyển |
| `docs/` | lý thuyết, quy hoạch quỹ đạo, giới hạn khớp (+ thư mục ảnh con) |

### 3.1 `robot/` – lõi tính toán (không phụ thuộc giao diện)
| Module | Việc |
|---|---|
| `config.py`, `yaml_cfg.py` | đọc `config.ini` / `config.yaml` (yaml kiểm chặt, báo khóa sai) |
| `kinematics.py`, `drive.py`, `cad_model.py`, `floor.py`, `workspace.py` | động học, chuỗi truyền động khớp ↔ xung, mesh CAD, sàn `z_min`, vùng với tới |
| `trajectory.py`, `planner.py` | profile bậc 7, giới hạn từng khớp, `Move`, đường thẳng / PTP, chu kỳ khoan (đều nạp yaml qua `overlay_*`) |
| `tool_rack.py`, `tool_change.py` | cụm 4 gá (mesh, tọa độ miệng lỗ), đường tới từng lỗ (kiểu cũ) |
| **`tool_cycle.py`** | quy trình **nạp / nhả** theo yaml: chờ → căn góc → ép → xoay N vòng → nâng; `build_drill`; `execute()` chạy qua `Link` + `Spindle` |
| **`jog.py`** | jog ±XYZ theo đường thẳng + đọc điểm; từ chối điểm ngoài vùng |
| `work_area.py`, `drill_plan.py`, `auto_job.py`, `collision.py` | vùng khoan bán khuyên, kế hoạch khoan, quy trình tự động, va chạm mesh |
| `camera_check.py`, `sim_camera.py`, `vision_tool.py`, `vision_work.py`, `vision_log.py` | camera giả + nhận dạng mũi khoan / phôi + nhật ký |
| `qd75_verify.py` | kiểm xung QD75 phát ra so với quỹ đạo |

### 3.2 `gui/` – giao diện PySide6 + PyVista
`main_window.py` (cửa sổ, các tab, thanh trượt FK) · `pulse_sim.py` (tab PLC / THỰC TẾ: ① giả lập, ② theo dõi PLC thật chỉ đọc, **③ jog + Đọc điểm**) · **`jog_panel.py`** (khu ③) · `operate.py` (tab VẬN HÀNH: nạp → khoan → thả mô phỏng, camera) · `preview.py` (tab XEM TRƯỚC) · `camera_console.py` (tab CAMERA) · `drive_window.py` · `ik_overlay.py`, `view_cube.py`, `themes.py`, `widgets.py` (tiện ích).

### 3.3 `plc_link/` – nối PLC
| File | Việc |
|---|---|
| `qd75_trajectory.py` | chia quỹ đạo thành đoạn QD75, kiểm xung trước khi gửi |
| `plc_comm.py`, `plc_cli.py` | MC protocol, CLI giám sát |
| `plc_job.py` | `Link` (đọc / ghi D, heartbeat, lệnh LOAD/RUN/STOP…), `run_moves` |
| **`spindle_link.py`** | `Spindle`: RUN / STOP / ALIGN / TURNS / RESET / `rack_mode` (D500…) dùng chung kết nối của `Link` |
| `ptp_list.py` | chạy danh sách PTP qua PLC giả hoặc `--real`; `preview_io.py` trao đổi với tab XEM TRƯỚC |
| `drill_job.py` | quy trình khoan tự động trên mô phỏng |
| `*.md` | `LENH_CHAY_THAT`, `PLC_CLI_Guide`, `PLC_Device_Map`, `PLC_Python_Communication_Guide` |

### 3.4 `tools/` – công cụ dòng lệnh (không nằm trong đường chạy chính)
Kiểm / chạy thử: **`demo_tool_cycle.py`** (nạp → khoan → thả trên PLC giả), **`test_jog.py`**, `full_process_sim.py`, `collision_selftest.py`, `vision_selftest.py`, `gadao_traj.py`, `gadao_collision.py`, `joint_limits_check.py`. Camera: `camera_shot.py`, `real_tool_detect.py`. CAD / tài liệu: `build_cad_assets.py`, `bang_khoi_luong.py`, `ve_hinh_*.py`, `phan_tich_quy_hoach.py`, `vi_du_chu_ky_khoan.py`. `gadao_holes/inspect/profile/reach/render.py`: công cụ gá dao (*chưa đọc, suy từ tên*).

## 4. `Mitsubishi_Code/`
| Phần | Chứa gì |
|---|---|
| `gen_plc.py` | **bộ sinh** chương trình PLC từ `Shared/qd75_defs.py`: `st_*()` (ST) và `p_*()` (List), kiểm LINT "mỗi thiết bị ghi từ một khối". Đừng sửa tay file sinh ra |
| `st/` (**dùng**) | `01_P_IN` `02_P_SAFE` `03_P_CMD` `04_P_TRAJ` `05_P_MANUAL` `06_P_FAULT` `07_P_OUT` + **`08_P_SPINDLE`** (spindle QD75MH4) |
| `ladder/` (tham khảo) | bản List của 01–07 (không có spindle) + `chu_thich/` |
| `*.gxw` | project GX Works2 (nguồn I/O assignment: QD75D4 ở `0A0`, QD75MH4 ở `020`) |
| `QD75D4_Cau_Hinh.md`, `CAU_TRUC_CODE_PLC.md` | cấu hình QD75, cấu trúc chương trình |
| `Demo_Code/` | mã mẫu |

Thứ tự quét: IN → SAFE → CMD → TRAJ → MANUAL → FAULT → OUT → SPINDLE.

## 5. `PLC_Simulation/`
`il_sim.py` (chạy List, nay **bộ nhớ đệm tách theo module** U0A / U02) · `st_sim.py` (chạy tập con ST) · `qd75_sim.py` (xung QD75D4) · `fake_plc.py` (PLC + `FakeQD75` 4 trục + **`FakeQD75MH`** spindle + giao diện MC giả `FakeLink`) · `il_test.py` (29 phép kiểm robot) · **`sp_test.py`** (23 phép kiểm spindle).

## 6. Muốn đổi X thì sửa ở đâu

| Việc | Sửa | Rồi |
|---|---|---|
| Số vòng nạp, độ cao chờ / ép / nâng, tốc độ khoan, bước jog | `PC_Code/config.yaml` | chạy `tools\demo_tool_cycle.py --plan-only` |
| Giới hạn an toàn, bậc tốc độ | `config.ini` (**chỉ khi được yêu cầu**) | docs/11, Safety.md |
| Logic PLC (kể cả spindle) | `Shared/qd75_defs.py` / `gen_plc.py` | sao lưu `_backup\`, chạy `gen_plc.py`, `il_test.py`, `sp_test.py` |
| Địa chỉ D / M / X / Y, mã lỗi | `Shared/qd75_defs.py` (một nơi) | sinh lại PLC |
| Quy trình nạp / nhả | `robot/tool_cycle.py` (hình học), `gui/operate.py` (mô phỏng) | `test` ở mục trên |
| Jog | `robot/jog.py`, `gui/jog_panel.py` | `tools\test_jog.py` |
| Mô hình CAD | docs/19 | không di chuyển `man (1)/` |
