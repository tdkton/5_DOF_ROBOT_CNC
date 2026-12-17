# 03 – Lưu đồ và cách đọc code PC (Python)

Bản đồ thư mục đầy đủ: [25](25_CAU_TRUC_CHUONG_TRINH.md). Phạm vi: [PC_Code/](../PC_Code/) (`robot/`, `gui/`, `plc_link/`, `tools/`) cùng [PLC_Simulation/](../PLC_Simulation/) (PLC giả dùng khi chạy thử). Phía PLC xem [02_LUU_DO_PLC_ST.md](02_LUU_DO_PLC_ST.md).

## 1. Bản đồ module (đọc từ dưới lên trên là đúng thứ tự phụ thuộc)

```
           config.ini (an toàn, hình học)   +   config.yaml (quy trình; robot/yaml_cfg.py, chỉ làm chậm hơn ini)
                              │
        ┌─────────────────────┼───────────────────────────────┐
        ▼                     ▼                               ▼
 robot/config.py       robot/drive.py                  robot/trajectory.py
 (tham số DH, giới     (góc↔xung, trục QD75,           (profile bậc 5/7/S-curve,
  hạn mềm, bàn, z_min)  Pr.8, gear)                      ptp(), cartesian(), check())
        │                     │                               │
        ▼                     │                               │
 robot/kinematics.py          │                               │
 (FK, IK, ik_all)             │                               │
        └──────────┬──────────┴───────────────┬───────────────┘
                   ▼                          ▼
          robot/planner.py            plc_link/qd75_trajectory.py
          (Planner: ptp, ptp_q,       (segment → check_segments → stage_words,
           line, hole + chống rung)    read_status, demo_trajectory)
                   │                          │
                   └───────────┬──────────────┘
                               ▼
                    plc_link/plc_job.py  (class Link: giao thức D320, run_move, run_moves)
                               ▼
        ┌──────────────────────┴───────────────────────┐
        ▼                                              ▼
 plc_link/ptp_list.py  (CLI: danh sách điểm J/P/L/H)   gui/pulse_sim.py + main.py (giao diện 3D)
        ▼
 plc_link/plc_comm.py  (QPlc: MC protocol 3E bằng pymcprotocol)  ──► PLC THẬT
 hoặc PLC_Simulation/fake_plc.py (FakeLink)                        ──► PLC GIẢ (mặc định)
```

| File | Vai trò một câu | Đọc khi nào |
|---|---|---|
| `robot/config.py` | Đọc `config.ini`, quy đổi góc thực ↔ góc DH, kiểm giới hạn mềm, `reach_back`, `z_min` | cần biết một tham số lấy từ đâu |
| `robot/kinematics.py` | `Robot.fk`, `Robot.ik(p, pitch)`: giải tích, 2 nghiệm khuỷu | hiểu IK (lý thuyết: [LY_THUYET_ROBOT_4DOF.md](../PC_Code/docs/LY_THUYET_ROBOT_4DOF.md)) |
| `robot/trajectory.py` | `ptp(q0,q1,lim)` (cả 4 khớp cùng s(t)), `cartesian(path,lim,ik)` (đường thẳng/cung), `check()` (hệ số giãn thời gian k) | hiểu profile, jerk |
| `robot/planner.py` | `Planner.ptp/ptp_q/line/hole`, chống rung `T ≥ N/f_min`, giới hạn tốc độ mũi dao, kiểm tra đường | hiểu "vì sao chuyển động này mất bấy nhiêu giây / bị từ chối" |
| `robot/drive.py` | `Drive.to_pulse`, `axis_order`, `vlim_pps`, `gear_ok` | mọi chuyện liên quan xung, thứ tự trục |
| `robot/yaml_cfg.py` | Đọc + kiểm chặt `config.yaml`; `overlay_plan` / `overlay_limits` (planner, trajectory tự nạp); sai khóa thì dừng, báo tên khóa | đổi tham số quy trình ([23](23_QUY_TRINH_THAY_KHOAN_JOG_CONFIG_YAML.md)) |
| `robot/tool_cycle.py` | Dựng chu kỳ **nạp / nhả mũi** (`build_tool_cycle`) và khoan (`build_drill`) thành danh sách bước; `execute()` chạy qua `Link` + `Spindle` | hiểu nạp / nhả, căn góc lục giác |
| `robot/jog.py` | `plan_jog` (đường thẳng, kiểm giới hạn mềm / q3+q4 / reach / z_min), `read_point` | jog, Đọc điểm |
| `plc_link/spindle_link.py` | `Spindle`: RUN / STOP / ALIGN / TURNS / RESET / `rack_mode` qua D500.. (cùng kết nối MC của `Link`) | điều khiển spindle từ PC |
| `gui/jog_panel.py` | Khu ③ "JOG TỌA ĐỘ + ĐỌC ĐIỂM" trong `pulse_sim` | jog bằng nút |
| `robot/qd75_verify.py` | Giả lập QD75 từ chính bảng tạm gửi PLC, 8 mục kiểm tra xung, mã thoát ≠ 0 nếu lỗi | kiểm một quỹ đạo trước khi chạy thật |
| `robot/workspace.py`, `floor.py` | Không gian làm việc, kiểm tra các khâu không chạm sàn | vẽ workspace, kiểm va chạm |
| `plc_link/qd75_trajectory.py` | Chia quỹ đạo thành đoạn, chọn trục chuẩn, kiểm Pr.8, mã hoá 16 word | hiểu dữ liệu đưa xuống PLC |
| `plc_link/plc_job.py` | `Link`: LOAD/RUN/STOP/RESET/CONFIRM, heartbeat, so xung cuối | hiểu giao thức |
| `plc_link/ptp_list.py` | Dòng lệnh: chuỗi `J/P/L/H`, ngẫu nhiên, `--real`; các hàm `simulate`, `build_moves` GUI cũng dùng | chạy thật hoặc thử |
| `plc_link/plc_comm.py`, `plc_cli.py` | **Đường cũ**: điều khiển 1 trục bằng D100/D102, M20, M23, đọc D200/D202 | chỉ để thử nối mạng / theo dõi |
| `gui/main_window.py` | Cửa sổ 3D (PyVista+Qt): FK/IK, kéo chuột, workspace, giới hạn | dùng mô phỏng |
| `gui/pulse_sim.py` | Khung "Mô phỏng theo xung QD75" (3 nguồn xung, mục 4) | dùng mô phỏng theo xung |
| `gui/drive_window.py` | Bảng truyền động: xung, tần số, % Pr.8 theo thời gian | kiểm tốc độ |
| `main.py` | Điểm vào GUI; tự chuyển đổi lại CAD khi đổi file STEP | |
| `tools/` | Sinh hình, bảng khối lượng, phân tích giới hạn khớp (`joint_limits_check.py`), dựng mesh (`build_cad_assets.py`) | tái tạo hình/số liệu trong docs |

## 2. Lưu đồ: từ một điểm đích đến khi PLC chạy xong

```
 ┌─ ptp_list.py main ──────────────────────────────────────────────────────────┐
 │ parse --seq/--joints/--xyz/--random                                         │
 │ --real ∧ override > [safety_tier] override_max → DỪNG (trừ --allow-fast)    │
 └──────────────┬──────────────────────────────────────────────────────────────┘
                ▼
 build_moves(planner, targets)            mỗi điểm → Move hoặc bị BỎ QUA kèm lý do
   J: ptp_q (khớp)   P: ptp (IK → PTP)   L: line (đường thẳng)   H: heart_moves (trái tim)
   m.problems ≠ ∅ (ngoài giới hạn mềm, z < z_min, IK thất bại, lệch thẳng > 0,5 mm)
        → điểm đó bị bỏ qua; chuyển động cuối luôn là "về gốc"
                ▼
 --real: trước hết chạy thử toàn bộ qua PLC GIẢ; lỗi → không gửi
                ▼
 plc_job.run_moves(link, moves, ...)
   link.start()  (heartbeat) → link.reset()
   CONFIRM gốc (--confirm-home, người vận hành gõ XAC NHAN)  HOẶC  D325 phải = 3 sẵn
   với mỗi Move:
      chờ (m.wait)  →  link.wait(s) giữ heartbeat
      chuyển động   →  link.run_move(tr)
                ▼
 Link.run_move(tr):
   segs = qt.segment(tr, drive)            chia đoạn + chọn trục chuẩn
   check_segments(...)  có cảnh báo → JobError "Khong gui vi: ..."
   load(): ghi bảng tạm, D300, D327, D328 (=1,3×T+3 s), D340..D349, lệnh LOAD, chờ D210 = 1
   RUN → vòng chờ: beat(); status(); D210 = 3 xong; D210 ∈ {0, 9} → JobError
         quá hạn → STOP + TimeoutError
   so xung cuối: lệch > 2 xung → JobError
```

### Chống treo / quá hạn (Link)
- `command()`: ghi `[D320, D321]`, chờ `D322 == D321` tối đa 2 s; không ack → `TimeoutError("PLC khong ack lenh ...")`; ack kèm `D323 ≠ 1` → `Rejected(lệnh, lý do)`.
- `load()`: chờ `D210 = 1` tối đa `5 s + 0,02 s × số đoạn`.
- `run_move()`: chờ tối đa `1,3 × T_kế_hoạch + 5 s`, quá thì gửi STOP.

## 3. Quy hoạch: Planner làm gì với một điểm

```
 Planner.ptp(q0, p):    IK(p, pitch = −90°, dao chỉ xuống) → q1 → ptp_q
 Planner.ptp_q(q0, q1):
    1. q1 quay theo hướng ngắn nhất (nếu ra ngoài giới hạn mềm thì quay hướng còn lại)
    2. tr0 = ptp(q0, q1, lim)           thời gian giới hạn bởi v/a/j khớp "chậm nhất"
    3. chống rung: D = chiều dài đường mũi dao, N = n_robust(a_tol/D), T_rob = N / f_min
         nếu T_rob > T → giãn profile (v/k, a/k², j/k³) tới T_rob
    4. tốc độ mũi dao > ptp_tool_v × override → giãn thêm
    5. kiểm: sync_error (4 khớp cùng tỉ lệ), check_path (giới hạn mềm, q3+q4, z_min)
 Planner.line(q0, p1, feed):
    cartesian(line_path, lim, ik)   S-curve trên đường Descartes, IK mỗi mẫu 2 ms
    feed=True: dùng profile ăn dao (feed_mm_s, feed_a, feed_j)
    kiểm: lệch đường thẳng lý tưởng ≤ straight_tol_mm (0,5), check_path
 Planner.hole(q0, x, y, z_top, depth):
    L.1  PTP tới trên lỗ (z_top + h_safe)
    L.2  hạ xuống tiếp cận (z_top + h_app)  ─ chờ settle_s (tắt rung)
    L.3  lặp mỗi peck_mm: [về lại đáy lỗ −0,5] → ăn dao tới độ sâu mới → rút thoát phôi
    L.4  rút lên mặt an toàn
```

Đơn vị: góc khớp thực trong mô phỏng/`Planner` là **rad** (người dùng nhập độ, được đổi); toạ độ mũi dao **mm, hệ thế giới** (z = 0 mặt bàn, robot ở tâm bàn 2 m × 2 m).

### Profile
`[planning] profile = septic` (bậc 7) cho mọi PTP và đường thẳng; `feed_profile = scurve` cho đoạn ăn dao. Giới hạn từng khớp ở `[motion_limits]` (J4 chặt nhất: 30 °/s, 40 °/s², 200 °/s³). Lý thuyết: [QUY_DAO_S_CURVE_PLC.md](../PC_Code/docs/QUY_DAO_S_CURVE_PLC.md), [SO_SANH_BAC_QUY_DAO.md](../PC_Code/docs/SO_SANH_BAC_QUY_DAO.md), [QUY_HOACH_QUY_DAO_PC_PLC.md](../PC_Code/docs/QUY_HOACH_QUY_DAO_PC_PLC.md).

## 4. Chia đoạn (`qd75_trajectory.segment`) – điều cần hiểu

```
 dt0 = max(segment_dt_s = 0,05 ; T / 590)
 thử dt = dt0 × {1, 1.5, 2, 3, 5}:
    lấy mẫu tr.q tại các t_k → xung tuyệt đối p_k (4 khớp)
    ứng viên trục chuẩn = khớp có tổng quãng đường xung lớn nhất trước
    _segments(): gộp các mẫu liên tiếp cho tới khi trục chuẩn dịch ≥ 3 xung
                 (tránh chia 0 và làm tròn tốc độ)
    đoạn cuối quá ngắn → kéo dài đoạn trước tới điểm cuối
 nếu không chọn được trục chuẩn nào → ValueError
 identifier: ABS 4 trục tuyến tính (0x1A), continuous-path cho mọi đoạn, đoạn cuối "kết thúc"
 tốc độ đoạn = |Δxung trục chuẩn| / Δt
```

`check_segments` (chặn trước khi gửi):
1. điện tử gear QD75 = 1 (`qd75_ap = qd75_al × qd75_am`);
2. ≤ 590 đoạn;
3. tốc độ mọi trục ≤ Pr.8 (`speed_limit_pps`) và ≤ 1,1 × v_max khớp (phát hiện nhảy IK / quấn góc);
4. tốc độ trục chuẩn ≤ Pr.8 của chính nó;
5. bước đổi tốc giữa hai đoạn kịp trong một đoạn với `ACC1_MS = 1000` ms (Pr.25/28).

## 5. Mô phỏng PC: ba nguồn xung (`gui/pulse_sim.py`)

Khung **Mô phỏng theo xung QD75** trong GUI chạy robot 3D theo **chuỗi xung**, cùng đường: xung → góc khớp → mô hình 3D.

| Nguồn | Chạy gì | Cần PLC? |
|---|---|---|
| Giả lập QD75 | quỹ đạo → đoạn → bảng tạm → `qd75_sim` → báo cáo kiểm chứng (`qd75_verify`) | không |
| PLC giả + danh sách điểm | chạy **chính file ST** qua `fake_plc` bằng `ptp_list.simulate`, ghi xung 4 trục theo thời gian rồi phát lại | không |
| PLC thật (chỉ đọc) / "Nhận từ ptp_list" | đọc Md.20 4 trục (D220..D227) qua MC protocol, **không ghi gì xuống PLC**; hoặc nhận xung từ `ptp_list` qua UDP `127.0.0.1:5599` | có |

Vì PLC chỉ cho **một** kết nối MC protocol, khi `ptp_list --real` đang chạy thì GUI không tự đọc PLC được: `ptp_list` đọc và chuyển tiếp xung qua UDP (`plc_job.udp_feed`); trong GUI bấm **Nhận từ ptp_list** *trước khi* chạy.

## 6. PLC giả (`PLC_Simulation/`)

```
 FakeLink (fake_plc.py)
   ├─ il_sim.PLC          bộ nhớ D/M/X/Y/G, quét chương trình
   ├─ st_sim              thông dịch tập con ST → chạy CHÍNH 7 file .st (variant 'st') hoặc ladder .txt ('il')
   ├─ qd75_sim            QD75 giả: giải mã bảng tạm → xung tích luỹ (bước 1 ms, hình thang, không S-curve)
   └─ mc                  giao diện giống pymcprotocol (batchread/batchwrite_wordunits/bitunits)
   fl.sleep(s)            tiến đồng hồ mô phỏng s giây (quét PLC + QD75), thay time.sleep
   Đầu vào an toàn ép ON (chế độ bàn thử)
```

`plc_job.Link(fl.mc, drive, sleep=fl.sleep, now=lambda: fl.t)` dùng nguyên giao thức như PLC thật; nhờ vậy cùng một code PC chạy được cả hai.

## 7. Đường cũ 1 trục (`plc_comm.py`, `plc_cli.py`)

- `QPlc`: kết nối `192.168.250.52:5010`, Type3E, **binary**; đọc D200/D202 (vị trí, vận tốc), ghi D100/D102 (đích, tốc độ) và xung `M20` (ABS), `M23` (reset lỗi).
- `plc_cli.py`: màn hình theo dõi trực tiếp + lệnh `go_pos <pos> <vel>`, `reset`, `quit` (Windows, dùng `msvcrt`).
- Hai file này tương ứng khối `P_MANUAL` (chạy tay trục 1). **Không dùng cho quỹ đạo 4 trục.**
- `VALUE_TYPE = "dint"` phải khớp kiểu số 32 bit của PLC.

## 8. Công cụ kiểm chứng ngoại tuyến

| Lệnh (trong `PC_Code`) | Kiểm gì |
|---|---|
| `python -m robot.planner --hole 150,350 --override 0.3` | kế hoạch khoan, đồng bộ PTP, độ thẳng, QD75 giả |
| `python -m robot.qd75_verify --demo ptp --override 0.2` | 8 mục kiểm xung (mã thoát ≠ 0 nếu lỗi) |
| `python plc_link/qd75_trajectory.py --demo line` | chỉ chia đoạn và in cảnh báo |
| `python ../PLC_Simulation/il_test.py` | 29 kiểm tra logic PLC |
| `python tools/joint_limits_check.py` | phân tích giới hạn góc khớp (sinh số liệu cho `GIOI_HAN_GOC_KHOP.md`) |

> Lưu ý khi viết tài liệu này: `qd75_verify --demo ptp --override 0.2` cho kết luận **CÓ LỖI** ở mục "Trong giới hạn mềm khớp": demo đi J1 tới 60° nhưng bậc B chỉ cho ±44°. Các mục xung còn lại đều đạt. Đây là demo vượt cấu hình hiện hành, không phải lỗi thuật toán; xem [04_FAULT_THUONG_GAP.md](04_FAULT_THUONG_GAP.md) mục 6.
