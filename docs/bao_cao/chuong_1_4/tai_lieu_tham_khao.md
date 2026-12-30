# TÀI LIỆU THAM KHẢO

*Các nguồn [1]–[16] được tìm bằng công cụ tìm kiếm web và kiểm tra lại tên bài, tác giả, năm ngày 2026-12-22 qua trang gốc khi đọc được. Mục ghi "chỉ đọc trang tóm tắt" nghĩa là toàn văn chưa được đọc. Năm nguồn tìm thấy lúc đầu nhưng không mở được hoặc không đọc được khi kiểm lại (hai bài trên tạp chí ĐH SPKT TP.HCM và ĐH Công nghiệp Hà Nội về kiểm tra PCB; bài về robot 4 bậc dùng ESP32; bài ECIT 2021 về robot in 3D; bài trên Tạp chí KH&CN – ĐH Đà Nẵng) đã được loại khỏi danh sách.*

## Thực trạng robot và nghiên cứu liên quan

[1] International Federation of Robotics (IFR), "World Robotics 2025 – Industrial Robots" (thông cáo báo chí 25/09/2025: *Global Robot Demand in Factories Doubles over 10 Years*): khoảng 542.000 robot công nghiệp lắp mới năm 2024 và 4.664.000 robot đang hoạt động. https://ifr.org/ifr-press-releases/news/global-robot-demand-in-factories-doubles-over-10-years

[2] A. Ayyad, M. Halwani, D. Swart, R. Muthusamy, F. Almaskari, Y. Zweiri, "Neuromorphic Vision Based Control for the Precise Positioning of Robotic Drilling Systems", arXiv:2201.01626, 2022 (bản thảo, ghi là đã gửi tới tạp chí *Robotics and Computer-Integrated Manufacturing*). https://arxiv.org/abs/2201.01626

[3] A. Maghami, M. Khoshdarregi, "Vision-based target localization and online error correction for high-precision robotic drilling", *Robotica*, vol. 42, no. 9, pp. 3019–3043, 2024, DOI 10.1017/S0263574724001255. https://www.cambridge.org/core/journals/robotica/article/visionbased-target-localization-and-online-error-correction-for-highprecision-robotic-drilling/C2FBCC9AE3F30251C2743BBBB1DD5FA3

[4] A. Yamani, N. Al-Otaiby, H. Al-Shemmeri, I. Boudellioua, "You Only Look Twice! for Failure Causes Identification of Drill Bits", arXiv:2410.14282, 2024. https://arxiv.org/abs/2410.14282

[5] G. Li, X. Yang, D. Chen, A. Song, Y. Fang, J. Zhou, "Tool Breakage Detection using Deep Learning", arXiv:1808.05347, 2018 (ghi chú trên arXiv: 6 trang, BCD2018). https://arxiv.org/abs/1808.05347

[6] Nguyễn Ngọc Đức, Hà Nhật Tiến Dương, Đoàn Văn Khánh, Phạm Thành Đạt, Vũ Trường Hải, "Nghiên cứu ứng dụng thị giác máy tính để tự động hóa công đoạn kiểm tra mạch PCB", *Tạp chí Nghiên cứu khoa học, Đại học Sao Đỏ*, tập 4, số 91, 2025. https://vjol.info.vn/saodo/article/view/121398 (chỉ đọc trang tóm tắt)

## Xử lý ảnh, YOLO, hiệu chỉnh camera

[7] J. Redmon, S. Divvala, R. Girshick, A. Farhadi, "You Only Look Once: Unified, Real-Time Object Detection", *CVPR 2016*, pp. 779–788. https://openaccess.thecvf.com/content_cvpr_2016/html/Redmon_You_Only_Look_CVPR_2016_paper.html ; arXiv:1506.02640.

[8] Ultralytics, "YOLO11" (tài liệu mô hình). https://docs.ultralytics.com/models/yolo11/

[9] Z. Zhang, "A flexible new technique for camera calibration", *IEEE Transactions on Pattern Analysis and Machine Intelligence*, vol. 22, no. 11, pp. 1330–1334, 2000. https://www.microsoft.com/en-us/research/project/a-flexible-new-technique-for-camera-calibration-2

[10] OpenCV, "Camera Calibration and 3D Reconstruction" (`calibrateCamera`, `solvePnP`). https://docs.opencv.org/modules/calib3d/doc/calib3d.html

## Robot học và quy hoạch quỹ đạo

[11] J. J. Craig, *Introduction to Robotics: Mechanics and Control*, 4th ed., Pearson. https://www.pearson.com/en-us/subject-catalog/p/introduction-to-robotics-mechanics-and-control/P200000003304/9780133489798

[12] B. Siciliano, L. Sciavicco, L. Villani, G. Oriolo, *Robotics: Modelling, Planning and Control*, Springer, 2009. https://link.springer.com/book/9781846286414

[13] L. Biagiotti, C. Melchiorri, *Trajectory Planning for Automatic Machines and Robots*, Springer, 2008. https://link.springer.com/10.1007/978-3-540-85629-0

## Thiết bị Mitsubishi

[14] Mitsubishi Electric, *MELSEC-Q QD75P/QD75D Positioning Module User's Manual* (mã QD75-U-S-E). Bản sao: https://www.manualsdir.com/manuals/118065/mitsubishi-electric-mitsubishi-programmable-logic-controller-qd75d.html (bản sao không chính thức, cần đối chiếu với tài liệu chính hãng)

[15] Mitsubishi Electric, *MR-JE-_B Servo Amplifier Instruction Manual* (SH-030152). https://dl.mitsubishielectric.com/dl/fa/document/manual/servo/sh030152/sh030152g.pdf — chỉ là tài liệu cùng họ servo; driver của đề tài là MR-JE-**A** (ngõ xung), chưa tìm thấy bản hướng dẫn MR-JE-A.

[16] Mitsubishi Electric, *Q Corresponding MELSEC Communication Protocol Reference Manual* (SH-080008) — mô tả giao thức MC. Chưa tải bản chính hãng; cần tìm theo mã tài liệu trên trang tải về của Mitsubishi Electric.

## Tài liệu nội bộ của dự án (kho mã)

- `docs/system/overview.md`, `docs/system/status_log.md` — kiến trúc, nhật ký trạng thái.
- `docs/hardware/hardware.md` — thiết bị, tham số QD75 và driver.
- `docs/plc/plc_program.md` — chương trình PLC.
- `docs/pc/pc_software.md`, `docs/pc/trajectory.md`, `docs/pc/limits_workspace.md` — phần mềm PC, quỹ đạo, giới hạn, vùng làm việc.
- `docs/spindle/spindle.md`, `docs/vision/vision.md` — spindle, camera.
- `PC_Code/config.ini`, `PC_Code/config.yaml`, `Shared/qd75_defs.py` — nguồn số liệu hiện hành.
