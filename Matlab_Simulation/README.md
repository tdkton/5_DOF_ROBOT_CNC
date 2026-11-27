# Mô phỏng Simscape Multibody – Robot 4 bậc tự do + spindle

Robot có **4 khớp, điều khiển bằng 4 động cơ servo**: J1 đế, J2 vai, J3 khuỷu, J4 cổ tay. **Spindle BS52 400 W – 48 VDC**
gắn cứng vào khâu 4 và chạy riêng, không phải khớp của robot. Mô hình dựng từ CAD thật `CAD_Design/ROBOT_2.STEP` và
dùng chung bảng DH, quy ước góc với `PC_Code/` (Python). Lý thuyết xem
[LY_THUYET_ROBOT_4DOF.md](../PC_Code/docs/LY_THUYET_ROBOT_4DOF.md).

Yêu cầu: MATLAB + Simulink + Simscape + Simscape Multibody (đã thử trên R2025a).

## Chạy nhanh

Trong MATLAB, `cd` vào thư mục này rồi:

```matlab
run_simulation        % KIỂM CHỨNG ĐỘNG HỌC: dựng Robot4DOF.slx (nếu chưa có), mô phỏng, Mechanics Explorer 3D, đồ thị
run_dynamics          % (tuỳ chọn, phần riêng) mô-men khớp cần thiết – động lực học
```

Hoặc mở `Robot4DOF.slx` và bấm **Run**. `InitFcn` tự gọi `robot_setup.m` nếu chưa có `q_ref`.

## Các file

| File | Vai trò |
|---|---|
| `export_from_python.py` | Xuất `meshes/*.stl` (mesh từng part, **đã đổi sang hệ DH của khâu**) và `robot_data.m` từ `PC_Code/config.ini` + `assets/cad_report.json`; tính khối lượng / tâm khối / quán tính từ mesh |
| `robot_data.m` | *Sinh tự động*: bảng DH 4 hàng, `d_tool`, home offset, giới hạn khớp, khối lượng các part |
| `build_robot_model.m` | Dựng `Robot4DOF.slx` bằng script: World → J1 → DH1 → … → J4 → DH4 → Tool (Tz `d_tool`) = mũi dao |
| `robot_fk.m`, `robot_ik.m` | Động học thuận / nghịch (giống `robot/kinematics.py`). Đầu vào là góc khớp **thực** (độ), toạ độ thế giới **thực** (mm) và `pitch` |
| `make_trajectory.m` | Quỹ đạo mẫu: home → điểm đầu → phay đường tròn (dao chỉ xuống) → về home |
| `robot_setup.m` | Nạp `R`, `q_ref`, `t_stop` vào base workspace |
| `run_simulation.m` | **Kiểm chứng động học**: vị trí + hướng mũi dao Simscape so với FK giải tích, IK round-trip, bám quỹ đạo |
| `run_dynamics.m` | *(Tuỳ chọn, tách riêng)* mô-men khớp cần thiết trên quỹ đạo mẫu |
| `ts_matrix.m` | Tiện ích đổi timeseries thành ma trận |

## Mô hình

- **Đầu vào**: `q_ref` (timeseries 4 kênh, góc khớp thực, độ). Trong mô hình: `q_DH = direction .* q + home_offset`
  → Simulink-PS (lọc bậc 2, τ = 5 ms để có vận tốc / gia tốc) → khớp quay ở chế độ *InputMotion*.
- **Mũi dao**: hệ cố định với khâu 4, cách trục J4 một đoạn `d_tool` dọc trục spindle. Spindle là part CAD gắn vào
  khâu 4. Mô hình không mô phỏng chuyển động quay của trục cắt, vì nó chạy riêng và không ảnh hưởng động học.
- **Đầu ra** (`out` của `sim`):
  - `q_dh_meas`: góc DH đo được (độ);
  - `tip_xyz`: mũi dao (mm, hệ CAD);
  - `tool_R`: ma trận quay của hệ mũi dao, cột 3 là trục spindle;
  - `tau`: mô-men khớp (N·m), chỉ dùng trong `run_dynamics.m`.
- Khớp chạy theo góc đặt (*InputMotion*) nên kết quả động học **không phụ thuộc** khối lượng hay trọng lực.
- **Khối lượng** (chỉ cho phần động lực học tuỳ chọn): tính từ thể tích mesh × khối lượng riêng (nhôm 2700 kg/m³,
  spindle 7000 kg/m³). Sửa `DENSITY` trong `export_from_python.py` nếu biết khối lượng thật, ví dụ spindle BS52.
  Động cơ servo không có trong CAD nên chưa được tính.
- **Hệ toạ độ**: Simscape dùng hệ CAD. `config.ini` có `flip_y = true` nên trục Y thực ngược Y của CAD.
  `robot_fk`, `robot_ik` và `run_simulation` đã tự lật (`R.y_sign`).
- Part spindle trong CAD hiện là HTNC 800W–1500W (phi 65), không phải BS52 (phi 52). Khi thay part trong CAD, chạy lại
  các bước ở mục dưới để đo lại `d_tool`.

## Khi đổi CAD hoặc `config.ini`

```bat
cd PC_Code
.venv\Scripts\python.exe main.py                 :: (hoặc tools\build_cad_assets.py) – đo lại CAD nếu đổi file STEP
cd ..\Matlab_Simulation
..\PC_Code\.venv\Scripts\python.exe export_from_python.py
```

Sau đó trong MATLAB chạy `build_robot_model` (ghi đè `Robot4DOF.slx`). Model chứa đường dẫn tuyệt đối tới
`meshes/*.stl`, nên nếu chuyển thư mục cũng phải chạy lại `build_robot_model`.

## Kết quả kiểm chứng (quỹ đạo mẫu, tâm [180 200 325] mm, R = 50 mm)

- FK/IK MATLAB trùng bản Python. Ví dụ q = (20, −30, 60, −30)° cho mũi dao (239.21, 241.47, 379.44) mm, pitch −90°.
- Simscape so với FK giải tích ở cùng góc khớp: vị trí lệch ~1e-12 mm, hướng trục spindle lệch ~1e-6°. Mô hình đúng
  hình học DH.
- IK → FK trên đường phay: lệch ~3e-13 mm; góc nghiêng dao giữ đúng −90°.
- Bám quỹ đạo: góc khớp lệch ≤ 0.31°, mũi dao lệch ≤ 1 mm. Sai lệch này chỉ do độ trễ của bộ lọc đầu vào (τ = 5 ms),
  không phải sai số mô hình.
- *(run_dynamics)* mô-men đỉnh J2 ≈ 18.3 N·m, J3 ≈ 8.0 N·m. Đây là ước lượng, chưa có khối lượng động cơ.
