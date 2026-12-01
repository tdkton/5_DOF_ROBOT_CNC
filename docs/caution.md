# caution – những điều phải nhớ trước khi chạy thật

Nguồn: `PC_Code/plc_link/ptp_list.py` (dòng 293–308, đã đọc code, chưa chạy lại). Các caution về bậc B của thiết bị và override: xem [12_CAUTION_BAC_B_THIET_BI.md](12_CAUTION_BAC_B_THIET_BI.md). Lệnh mẫu: [command_collection.md](command_collection.md).

## 1. `--real` mà KHÔNG có `--confirm-home` thì CHẠY NGAY

- Lệnh giả lập trước, ghi file xem trước, rồi in: "LUU Y: khong co --confirm-home nen KHONG co buoc XAC NHAN: se noi PLC va chay ngay (khong kip xem truoc)".
- Sau đó nối PLC thật và chạy luôn. **Không có bước nào để dừng lại.** Tab XEM TRƯỚC có hiện cũng không kịp xem.
- Trong code, `ok = a.confirm_home` là `False`, nên câu hỏi XAC NHAN bị bỏ qua. `run_moves(..., confirm_home=False)` chỉ đòi PLC đã SẴN SÀNG (D325 = 3) từ trước.

## 2. Luôn gõ cả hai: `--real --confirm-home`

```powershell
..\.venv\Scripts\python.exe ptp_list.py --seq "..." --override 0.25 --real --confirm-home
```

- Có `--confirm-home`: lệnh hỏi "Robot DANG O GOC (cac khop ve vi tri 0)?". Phải gõ đúng `XAC NHAN`, nếu không thì dừng ("Khong xac nhan - dung").
- Xem tab XEM TRƯỚC **trước khi** gõ XAC NHAN.
- "XAC NHAN" còn là xác nhận **robot đang ở gốc (xung = 0)**, không chỉ là đã xem quỹ đạo. Gõ khi robot chưa ở gốc thì mọi vị trí tính từ xung 0 bị lệch.

## 3. Không có `--real` thì chỉ giả lập

Mặc định chỉ chạy PLC giả, không nối PLC thật. Thêm `--preview` để ghi quỹ đạo cho tab XEM TRƯỚC.

## 4. Nhắc nhanh

- Override luôn 0,25, tự gõ `--override 0.25`. Không dùng `--allow-fast`.
- PC bậc D; thiết bị được báo đã bậc D (2026-11-30) và ảnh GX Works2 2026-11-30 cho thấy Pr.8, Pr.12, Pr.13, Pr.15 đã bậc D (chưa kiểm hành vi trên máy; ảnh: docs/img/); nếu còn bậc B (QD75 ±45°) thì tự kiểm góc khớp trong ±45° (chi tiết ở docs/12).
- `plc_job.py` không kiểm giới hạn mềm và không áp `override_max`.
- PLC chỉ nhận một kết nối MC: đóng GX monitor, `plc_cli`, GUI "PLC thật" trước khi `--real`.
- Lỗi giữa chừng hoặc Ctrl+C: code gửi STOP, nhưng chưa kiểm trên máy thật.
