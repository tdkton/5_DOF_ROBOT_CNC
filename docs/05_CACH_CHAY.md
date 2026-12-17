# 05 – Cách chạy code: mô phỏng và chạy thật

> **Lưu ý 2026-12-16:** lệnh dùng toạ độ x, y, z (ví dụ B4 hình vuông, x = 142) viết theo `d2` = −141,89, `d_tool` = 250,10 của model cũ. Nay `d2` = −125,77, `d_tool` = 217,27 ([19_DOI_MODEL_ROBOT2.md](19_DOI_MODEL_ROBOT2.md)); tính lại toạ độ, chạy `--preview` trước. Lệnh `--joints` không bị ảnh hưởng.

Mọi lệnh viết cho **PowerShell trên Windows**, gốc dự án `D:\Desktop\ThuanMan_RobotCNC`. Dùng Python của `PC_Code\.venv`.

**Trạng thái kiểm chứng khi viết tài liệu này** (để biết lệnh nào đã thử):

| Lệnh | Kết quả |
|---|---|
| `python il_test.py` (PLC_Simulation) | **Đã chạy: 29/29 đạt** |
| `python -m robot.qd75_verify --demo ptp --override 0.2` | **Đã chạy**: các mục xung đạt, riêng mục giới hạn mềm khớp báo LỖI (demo J1 = 60° > ±44° của bậc B), kết luận "CÓ LỖI" – xem [04_FAULT_THUONG_GAP.md](04_FAULT_THUONG_GAP.md) mục 6.4 |
| `ptp_list.py` / `plc_job.py` ở chế độ giả lập, GUI `run.bat`, MATLAB | **Chưa chạy lại trong phiên viết tài liệu** (cú pháp lấy từ code và các hướng dẫn có sẵn). `gen_plc.py` cũng **không** được chạy (nó ghi đè `st/` và `ladder/`; thư mục này không có git) |
| Chạy thật với PLC / robot | **Không thể kiểm trong phiên này.** Các lệnh bậc B của [LENH_CHAY_THAT.md](../PC_Code/plc_link/LENH_CHAY_THAT.md) được ghi nhận là đã chạy đạt trước đó |

---

## A. Chuẩn bị chung (một lần)

```powershell
cd D:\Desktop\ThuanMan_RobotCNC\PC_Code
python -m venv .venv                                   # nếu chưa có .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```
`requirements.txt`: numpy, scipy, pyvista, pyvistaqt, PySide6, QtPy, trimesh, cascadio, matplotlib, sympy, **pymcprotocol** (MC protocol). `run.bat` tự tạo `.venv` và cài nếu chưa có.

Cấu hình tập trung ở [PC_Code/config.ini](../PC_Code/config.ini) (tham số robot, giới hạn, bậc safety, truyền động). **Sửa số ở đó, không sửa code.** Các mục quan trọng khi chạy thật: `[safety_tier]`, `[soft_limits]`, `[drive]` (`speed_limit_pps`, `qd75_al`, `qd75_axis`), `[motion_limits]`.

---

## B. MÔ PHỎNG (không cần PLC, không cần robot)

Có bốn tầng, từ nhẹ tới đầy đủ. Mọi tầng dùng cùng code tính toán với chạy thật.

### B1. Giao diện 3D (PyVista + Qt)

```powershell
cd D:\Desktop\ThuanMan_RobotCNC\PC_Code
.\run.bat                                   # hoặc nhấp đúp run.bat
.\.venv\Scripts\python.exe main.py          # tương đương
.\.venv\Scripts\python.exe main.py --screenshot anh.png   # chụp cửa sổ rồi thoát
```
- Lần đầu sau khi đổi file STEP, chương trình tự chuyển CAD khoảng 1 phút.
- Mở hai cửa sổ: mô phỏng 3D và **bảng truyền động** (xung, tần số, % Pr.8).
- Chức năng chính: FK/IK, kéo chuột để di chuyển đầu tool và các góc khớp, hiển thị vị trí/đơn vị, workspace, giới hạn khớp, demo vòng tròn, "Về HOME", "Xếp 2 cửa sổ".
- Khung **Mô phỏng theo xung QD75**: chọn nguồn (giả lập QD75 / PLC giả + danh sách điểm), bấm *Tính và kiểm chứng* rồi *Phát xung* (tốc độ phát 0,5× .. 10×).

Tự chạy sẵn rồi phát (qua PLC **giả**):
```powershell
.\.venv\Scripts\python.exe main.py --auto-random 6 --seed 1 --ovr 40          # 6 điểm PTP ngẫu nhiên
.\.venv\Scripts\python.exe main.py --auto-seq "H 180,180,140,340" --ovr 25    # vẽ trái tim
# thêm --line: các điểm nối bằng đường thẳng (GUI chỉ chạy bản ST; bản List/ladder chỉ còn để tham khảo, không chọn trên GUI)
```

### B2. Danh sách điểm qua PLC giả (dòng lệnh)

Chạy **chính 7 file ST** trên PLC giả (`FakeLink`), cùng giao thức D320 như thật.

```powershell
cd D:\Desktop\ThuanMan_RobotCNC\PC_Code\plc_link
..\.venv\Scripts\python.exe ptp_list.py --variant st --random 6 --seed 1 --override 0.3
..\.venv\Scripts\python.exe ptp_list.py --joints "30,20,-40,10; -20,40,-30,0"      # độ
..\.venv\Scripts\python.exe ptp_list.py --xyz "150,350,120; -200,340,100"           # mm, hệ thế giới
..\.venv\Scripts\python.exe ptp_list.py --seq "J 5,-5,5,0; P 142,160,364; L 202,160,364" --override 0.25
..\.venv\Scripts\python.exe ptp_list.py --seq "H 180,180,140,340" --override 0.25   # trái tim
```
Cú pháp `--seq`: các mục cách nhau bởi `;`, loại ở đầu:
- `J j1,j2,j3,j4` – PTP theo góc khớp (độ)
- `P x,y,z` – PTP tới mũi dao (mm)
- `L x,y,z` – đường thẳng tới (mm)
- `H cx,cy,rộng[,z_vẽ[,nâng]]` – trái tim (mm); mặc định z_vẽ = z hiện tại − 25, nâng = 25

Điểm không đi được bị **bỏ qua** và in `BO QUA tên: lý do`. Luôn kết thúc bằng "về gốc".

### B3. Chu kỳ khoan và demo qua PLC giả

```powershell
cd D:\Desktop\ThuanMan_RobotCNC\PC_Code\plc_link
..\.venv\Scripts\python.exe plc_job.py --hole 150,350 --hole=-200,340 --override 0.2   # khoan 2 lỗ (mặc định giả lập)
..\.venv\Scripts\python.exe plc_job.py --demo line --override 0.2
..\.venv\Scripts\python.exe qd75_trajectory.py --demo ptp           # chỉ chia đoạn + in cảnh báo
```
Tham số khoan: `--ztop` (mặt trên phôi, mm, mặc định 50), `--depth` (mặc định 8). Không có `--real` thì **luôn là PLC giả** (an toàn).

Lưu ý: `--demo ptp` đi tới J1 = 60° (vượt giới hạn mềm bậc B ±44°); với PLC giả vẫn chạy, nhưng đừng bê nguyên sang `--real` (xem [04_FAULT_THUONG_GAP.md](04_FAULT_THUONG_GAP.md) mục 6.4).

### B3b. Nạp / nhả mũi, spindle, jog (2026-12-17; chỉ PLC giả)

```powershell
cd D:\Desktop\ThuanMan_RobotCNC\PC_Code
.\.venv\Scripts\python.exe tools\demo_tool_cycle.py --plan-only              # chỉ lập + kiểm chu kỳ nạp -> khoan -> nhả
.\.venv\Scripts\python.exe tools\demo_tool_cycle.py --slot 1 --dia 2.5 --override 0.25   # chạy cả chu kỳ trên PLC giả (~1 phút)
.\.venv\Scripts\python.exe tools\test_jog.py                                    # 8 kiểm tra jog
cd ..\PLC_Simulation
..\PC_Code\.venv\Scripts\python.exe sp_test.py                                  # 23 kiểm tra PLC spindle
```
Thông số chỉnh trong `PC_Code\config.yaml` ([23](23_QUY_TRINH_THAY_KHOAN_JOG_CONFIG_YAML.md)). Không có `--real`: **luôn là PLC giả**.

### B4. Kiểm chứng offline (không GUI)

```powershell
cd D:\Desktop\ThuanMan_RobotCNC\PC_Code
.\.venv\Scripts\python.exe -m robot.planner --hole 150,350 --hole=-200,340 --override 0.3   # kế hoạch khoan + QD75 giả
.\.venv\Scripts\python.exe -m robot.qd75_verify --demo ptp --override 0.2                 # 8 mục kiểm tra xung
.\.venv\Scripts\python.exe -m robot.qd75_verify --demo line --override 0.1 --csv ra.csv   # xuất t, xung, góc khớp
cd ..\PLC_Simulation
..\PC_Code\.venv\Scripts\python.exe il_test.py                                            # 29 kiểm tra logic PLC
```
`planner` chấp nhận `--hole X,Y` (lặp được), `--ztop`, `--depth`, `--override`, `--no-verify`. `qd75_verify` thoát mã ≠ 0 khi có mục LỖI.

### B5. Simulink / Simscape (MATLAB) – chỉ kiểm chứng động học

Yêu cầu MATLAB + Simulink + Simscape Multibody (đã thử R2025a).
```matlab
cd D:\Desktop\ThuanMan_RobotCNC\Matlab_Simulation
run_simulation     % dựng Robot4DOF.slx nếu chưa có, mô phỏng, Mechanics Explorer 3D, đồ thị
run_dynamics       % (tuỳ chọn, tách riêng) mô-men khớp - động lực học
```
Khi đổi CAD hoặc `config.ini`, xuất lại dữ liệu từ Python rồi chạy lại:
```powershell
cd D:\Desktop\ThuanMan_RobotCNC\Matlab_Simulation
..\PC_Code\.venv\Scripts\python.exe export_from_python.py     # sinh meshes/*.stl và robot_data.m
```
Chi tiết: [Matlab_Simulation/README.md](../Matlab_Simulation/README.md).

### B6. Sinh lại chương trình PLC (chỉ khi sửa generator/định nghĩa)

```powershell
cd D:\Desktop\ThuanMan_RobotCNC\Mitsubishi_Code
..\PC_Code\.venv\Scripts\python.exe gen_plc.py        # GHI ĐÈ st/ và ladder/ rồi lint "mỗi Y/M/D một nơi ghi"
cd ..\PLC_Simulation; ..\PC_Code\.venv\Scripts\python.exe il_test.py     # bắt buộc 29/29 trước khi nạp
```
**Sao lưu `st/` và `ladder/` trước** (không có git). Đừng sửa tay file `.st`.

---

## C. CHẠY THẬT (PLC Q10UDEH + QD75D4 + robot)

> **Rủi ro cao.** Một người đứng cạnh **E-stop cứng**. Chuỗi E-stop cắt EMG của 4 driver phải hoạt động độc lập với PLC. Chưa gán chân an toàn vào PLC nên mọi tín hiệu an toàn trong PLC hiện là **giả (ép tay)**. Lên bậc tốc độ A → B → C → D theo [Safety.md](Safety.md) mục 8, **mỗi bậc chạy sạch mới lên bậc sau**. Bậc hiện hành: **B** (override tối đa 0,25), nằm ở `[safety_tier]` trong `config.ini`.

Tài liệu bổ trợ cho mục C: [KET_NOI_PLC_THAT.md](KET_NOI_PLC_THAT.md) (gốc dự án) – danh sách việc phía PLC/PC, trình tự thử, điểm chưa chắc. Mục 2 và 3 của nó dùng `ptp_list.py` như mục C4 bên dưới (lý do: [04](04_FAULT_THUONG_GAP.md) 6.4).

### C0. Điều kiện cần (một lần, đã/ chưa làm — kiểm lại)

Xem trạng thái trong [CAU_TRUC_CODE_PLC.md](../Mitsubishi_Code/CAU_TRUC_CODE_PLC.md) mục 7 (bảng "Việc cần làm"). Tóm tắt:

| # | Việc | Nơi làm | Tài liệu |
|---|---|---|---|
| 1 | Driver: PA05 = 10 000 (xung/vòng), PA13/PA14, PA11/PA12 (giới hạn mô-men), AL.52 (PC43 cho MR-JE-40A, PC01 cho MR-J3), PB03; tắt/bật nguồn rồi đọc lại | MR Configurator2 | [driver_para_set.md](../Hardware/driver_para_set.md), [Safety.md](Safety.md) 8.5 |
| 2 | QD75: **Pr.20 = 1**, **Pr.3 = Pr.2 = 10000**, Pr.8 / Pr.12-13 / Pr.31 / Pr.25-28 / Pr.34 theo bậc; ghi xuống module | GX Works2 | [QD75D4_Cau_Hinh.md](../Mitsubishi_Code/QD75D4_Cau_Hinh.md), [Truyen_Dong_QD75_Driver_HopSo.md](../Hardware/Truyen_Dong_QD75_Driver_HopSo.md) |
| 3 | **Giữ** QD75MH4 ở `020` (spindle, docs/22); QD75D4 ở `0A0` | GX Works2 | |
| 4 | Ethernet PLC: IP `192.168.250.52`, TCP, MC protocol, port hex `1392`, **Binary**, bật *Enable online change* | GX Works2 | [PLC_Python_Communication_Guide.md](../PC_Code/plc_link/PLC_Python_Communication_Guide.md) |
| 5 | PC: IP `192.168.250.x`, `ping 192.168.250.52` thông | Windows | |
| 6 | Tạo 7 POU ST (Program), dán 7 file `Mitsubishi_Code/st/*.st`, khai báo Program Setting đúng thứ tự, **gỡ MAIN cũ**, Rebuild All, Write Parameter + Program, RUN | GX Works2 | [CAU_TRUC_CODE_PLC.md](../Mitsubishi_Code/CAU_TRUC_CODE_PLC.md) mục 6 |
| 7 | Kiểm identifier: Buffer Memory Monitor `U0A\G2000` = `0100H` (ABS 1 trục), `1A53H` / `1A50H` (ABS4 giữa/cuối) | GX Works2 | QD75D4_Cau_Hinh.md mục 5 |
| 8 | Kiểm chiều/đếm xung: +10 000 xung = 1 vòng motor (motor tháo khỏi hộp số), so Md.20 ↔ driver | MR Configurator2 | QD75D4_Cau_Hinh.md mục 7 |
| 9 | Bậc A: chạy tay (JOG) từng trục, kiểm chiều, hành trình, công tắc | | Safety.md 8.7 |

### C1. Mở "chế độ bàn thử" của PLC

Chưa gán đầu vào an toàn thật, nên trong GX Works2 **Device Test** ép **`M110 = ON`** (E-stop OK), **`M111 = ON`** (cửa đóng), **`M116 = ON`** (đã gán đủ). Chỉ làm khi **không có người / cơ khí trên đường chạy**. Kiểm `M100 = 1`, `D325 = 1`.

Muốn gán thật: điền `IO_MAP` trong `Shared/qd75_defs.py` (ví dụ `estop_ok="X001"`), chạy `gen_plc.py`, nạp lại.

### C2. Đóng mọi chương trình giữ kết nối MC

PLC chỉ cho **một** kết nối: đóng GX Works2 monitor, `plc_cli`, GUI "PLC thật". Muốn xem GUI chạy theo robot: bấm **Nhận từ ptp_list** trong GUI **trước** khi chạy.

### C3. Đưa robot về gốc và xác nhận

Robot ở **gốc** (4 khớp = 0 theo cấu hình, mũi dao ở trên phôi, vùng chạy trống, spindle tắt, tháo mũi khoan khi thử). Chưa có homing nên **chỉ người vận hành xác nhận** bằng `--confirm-home` và gõ `XAC NHAN`.

### C4. Chạy (lệnh đã chạy đạt ở bậc B)

```powershell
cd D:\Desktop\ThuanMan_RobotCNC\PC_Code\plc_link
# 1) luôn thử giả lập trước (bỏ --real --confirm-home):
..\.venv\Scripts\python.exe ptp_list.py --joints "20,0,0,0" --override 0.25
# 2) chạy thật:
..\.venv\Scripts\python.exe ptp_list.py --joints "20,0,0,0" --override 0.25 --real --confirm-home
```
`--real` tự: chạy thử toàn bộ qua PLC giả trước (lỗi → **không gửi**), hỏi `XAC NHAN`, nối PLC thật, LOAD → RUN → so xung cuối cho từng chuyển động, `Ctrl+C`/lỗi → gửi STOP.

**Xem trước quỹ đạo trước khi gõ XAC NHAN (thêm 2026-11-27, tab "XEM TRƯỚC" trong GUI).** Mở GUI (`main.py`) trước, rồi chạy lệnh `--real --confirm-home` như trên. Ngay sau bước chạy thử giả lập và **trước** câu hỏi `XAC NHAN`, `ptp_list.py` ghi quỹ đạo kế hoạch ra file tạm (`%TEMP%\thuanman_robotcnc_preview.npz`) và in dòng `XEM TRUOC: id ...`. GUI tự chuyển sang tab **XEM TRƯỚC**, vẽ cả đường đi của mũi dao trong 3D, cho phát hoặc kéo thanh trượt xem robot đi. Đối chiếu **id** trong GUI với id in ở CLI, rồi mới gõ `XAC NHAN`.
- Thử không nối PLC: thêm `--preview` (chạy giả lập, ghi file xem trước, không `--real`).
- Tab chỉ **đọc** file: không kết nối PLC, không điều khiển được robot; việc chạy hay không vẫn do người gõ ở CLI.
- Thời gian trong tab là của **PLC giả lập** (hình học đáng tin < 1 mm, thời gian có thể lệch vài chục %).
- Tab hiện giới hạn mềm PC đã dùng, danh sách chuyển động, các điểm bị bỏ qua (cũng không chạy thật) và khung đỏ cảnh báo nếu bậc B mà giới hạn mềm rộng hơn ±45°.
- **Không có `--confirm-home` thì không có bước xác nhận**: `--real` nối PLC và chạy ngay, không kịp xem; CLI in cảnh báo này.
- Tab chưa thử với `--real` thật; đã thử bằng `--preview` (giả lập) và cửa sổ GUI thật.

Chuỗi bài đã chạy đạt ở bậc B (override 0,25, mỗi lệnh thêm `--real --confirm-home`):

| Bài | Tham số |
|---|---|
| B1 – từng khớp | `--joints "20,0,0,0"`, `"0,-20,0,0"`, `"0,0,20,0"`, `"0,0,0,20"` |
| B2 | `--joints "30,-30,30,20"` |
| B3 | `--joints "40,-40,40,40"` |
| B4 – hình vuông | `--seq "P 142,160,364; L 202,160,364; L 202,230,364; L 142,230,364; L 142,160,364"` |
| B5 – hạ/nâng | `--seq "P 142,160,364; L 142,160,330; L 202,160,330; L 202,160,364"` |

Trái tim (`--seq "H 180,180,140,340"`, khoảng 60 s, hình x 110–250, y 117–243 mm) trong `LENH_CHAY_THAT.md` mới được ghi nhận ở **mô phỏng**, chưa thấy ghi là đã chạy thật. B6 (điểm ngẫu nhiên `--random 5 --seed 3`) chưa được ghi nhận đã chạy thật. Chi tiết: [LENH_CHAY_THAT.md](../PC_Code/plc_link/LENH_CHAY_THAT.md).

### C5. Quan sát khi chạy

- Driver **không** báo AL.50 / AL.51 / AL.52.
- Chuyển động êm, dừng đúng chỗ, xung cuối về đúng kế hoạch (lệch ≤ 2 xung); `D210` đi 0 → 1 → 2 → 3.
- `D212..D215` (mã lỗi 4 trục) ≠ 0 hoặc lỗi nạp bảng: **dừng, không chạy lại**, ghi mã lỗi rồi xem [04_FAULT_THUONG_GAP.md](04_FAULT_THUONG_GAP.md).
- Muốn dừng khẩn: **E-stop cứng**; lệnh mềm là `Ctrl+C` (gửi STOP).

### C6. Không dùng cho chạy thật

- `plc_job.py --demo ptp --real`: demo vượt giới hạn mềm bậc B và `plc_job.py` không áp `override_max` (xem fault 6.4). Dùng `ptp_list.py`.
- `plc_job.py --hole ... --real`: chu kỳ khoan dùng được về logic, nhưng **spindle chưa điều khiển được từ PLC** và `plc_job.py` không giới hạn override theo bậc; chỉ chạy khi spindle tắt, không khoan phôi, và tự đặt `--override ≤ override_max`.
- `plc_comm.py`/`plc_cli.py` (đường cũ 1 trục D100/M20): chỉ để theo dõi/thử nối mạng. Lệnh `plc_cli.py` hợp lệ: `go_pos <pos> <vel>`, `reset`, `help`, `quit`.
- `tools/qd75_live_compare.py` được nhắc trong vài tài liệu nhưng file nằm ở `_trash/`; chưa có công cụ thay thế trong `PC_Code/tools/`.

### C7. Chạy tay từng trục từ PLC (thử/kiểm tra)

Dùng Device Test hoặc `plc_cli.py` (trục 1). Ví dụ trục 1 (J2): ghi `D100` (đích, 32 bit), `D102` (tốc độ, 32 bit, > 0), bật xung `M20` (đòi `M102` cho phép tay, `M104` đã xác nhận gốc, không BUSY, `D210 ≠ 2`); `M22` dừng; `M23` reset lỗi; `M24/M25` JOG ±, tốc độ ghi vào `D104` (phải ≤ Pr.31). Bảng bit và vùng D cho 4 trục: [02_LUU_DO_PLC_ST.md](02_LUU_DO_PLC_ST.md) mục 5.

---

## D. Bảng chọn nhanh: tôi muốn ...

| Mục tiêu | Chạy |
|---|---|
| Xem robot 3D và thử FK/IK | `PC_Code\run.bat` |
| Xem một chuỗi điểm chạy "như thật" (xung, PLC ST) mà không có PLC | `main.py --auto-seq "..."` hoặc `ptp_list.py` (không `--real`) |
| Kiểm một quỹ đạo có hợp lệ với QD75 | `python -m robot.qd75_verify ...` |
| Kiểm logic PLC sau khi sửa generator | `PLC_Simulation\il_test.py` (29/29) |
| Chạy trên robot thật | mục C, bằng `ptp_list.py --real --confirm-home` ở bậc đã chốt |
| Kiểm động học bằng Simulink | `run_simulation` trong `Matlab_Simulation` |

Gặp lỗi: [04_FAULT_THUONG_GAP.md](04_FAULT_THUONG_GAP.md). Hiểu code: [01](01_TONG_QUAN_HE_THONG.md), [02](02_LUU_DO_PLC_ST.md), [03](03_LUU_DO_PC.md).
