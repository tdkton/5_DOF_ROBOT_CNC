# ThuanMan_RobotCNC

Robot khoan 4 bậc tự do: PC (Python) lập quỹ đạo, PLC Q10UDEH + QD75D4 chạy. Bốn thư mục code tách riêng:

| Thư mục | Nội dung | Phụ thuộc |
|---|---|---|
| [PC_Code/](PC_Code/) | Mô phỏng 3D, động học, lập quỹ đạo (`robot/`, `gui/`, `tools/`, `docs/`) và giao tiếp PLC (`plc_link/`: `plc_job.py`, `qd75_trajectory.py`, `plc_comm.py`, `plc_cli.py`) | `Shared/`; `PLC_Simulation/` chỉ khi chạy thử không có PLC |
| [Mitsubishi_Code/](Mitsubishi_Code/) | Chương trình PLC V2: `st/` (dùng trong GX Works2), `ladder/` (tham khảo), `gen_plc.py` (bộ sinh), project `.gxw`, tài liệu PLC | `Shared/`; `PLC_Simulation/` (lint) |
| [PLC_Simulation/](PLC_Simulation/) | PLC giả lập: `fake_plc.py`, `il_sim.py`, `st_sim.py`, `qd75_sim.py`, kiểm thử `il_test.py` | `Shared/`; đọc `Mitsubishi_Code/` và `PC_Code/` để kiểm thử tích hợp |
| [Shared/](Shared/) | `qd75_defs.py`: bảng thiết bị D / M / X / Y, mã lệnh, mã lỗi (nguồn duy nhất) | không |

Chạy nhanh (dùng `PC_Code/.venv`):
- Mô phỏng robot: `PC_Code/run.bat`
- Chạy thử PTP bằng PLC giả lập: `cd PC_Code/plc_link && python plc_job.py --demo ptp --override 0.2`
- Sinh lại chương trình PLC: `cd Mitsubishi_Code && python gen_plc.py`
- Kiểm thử logic PLC (29 kiểm tra): `cd PLC_Simulation && python il_test.py`

Nối PLC thật: [KET_NOI_PLC_THAT.md](KET_NOI_PLC_THAT.md) (danh sách việc và điểm chưa chắc), [docs/05_CACH_CHAY.md](docs/05_CACH_CHAY.md) mục C (từng bước), [PC_Code/plc_link/LENH_CHAY_THAT.md](PC_Code/plc_link/LENH_CHAY_THAT.md) (lệnh đã chạy đạt), [PC_Code/plc_link/PLC_Python_Communication_Guide.md](PC_Code/plc_link/PLC_Python_Communication_Guide.md) (cài mạng MC protocol). Lỗi hay gặp: [docs/04_FAULT_THUONG_GAP.md](docs/04_FAULT_THUONG_GAP.md).

Dành cho Claude Code: đọc [CLAUDE.md](CLAUDE.md) trước.

**Mục lục toàn bộ tài liệu, lưu đồ hệ thống, fault thường gặp, cách chạy: [docs/00_MUC_LUC.md](docs/00_MUC_LUC.md).**

Tài liệu: [Safety.md](Safety.md), [Hardware/](Hardware/), [Robot_Operation/](Robot_Operation/), [Mitsubishi_Code/CAU_TRUC_CODE_PLC.md](Mitsubishi_Code/CAU_TRUC_CODE_PLC.md).
