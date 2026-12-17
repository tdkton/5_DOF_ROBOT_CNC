# 02 – Lưu đồ và cách đọc code PLC (Structured Text)

Phạm vi: 8 file trong [Mitsubishi_Code/st/](../Mitsubishi_Code/st/) (7 chương trình robot + `08_P_SPINDLE` cho spindle servo, xem [22](22_SPINDLE_SERVO_MRJ3_QD75MH.md)). Mỗi file là một POU kiểu **Program**, chạy theo thứ tự cố định mỗi chu kỳ quét:

```
 P_IN ─► P_SAFE ─► P_CMD ─► P_TRAJ ─► P_MANUAL ─► P_FAULT ─► P_OUT ─► P_SPINDL
 (đọc)   (an toàn)  (lệnh)   (quỹ đạo)  (chạy tay)  (chốt lỗi)  (ra Y)   (servo spindle,
                                                                       QD75MH4 U02)
```

Thứ tự này quan trọng: khối sau dùng kết quả khối trước **trong cùng chu kỳ** (ví dụ `P_CMD` dùng `M100` do `P_SAFE` vừa tính; `P_OUT` đọc `M26` do `P_TRAJ` vừa đặt).
(POU của spindle tên **`P_SPINDL`** trong GX Works2 vì tên POU tối đa 8 ký tự; file vẫn là `08_P_SPINDLE.st`.) Muốn chạy bình thường, 8 POU phải có (bản List chỉ có 7, không có spindle) trong **Program Setting** đúng thứ tự trên với Exec Type = Scan, và chương trình `MAIN` cũ phải bị gỡ (nó ghi chung Y start/stop và M20..).

## Quy ước đọc code (đọc trước, đỡ bối rối)

1. **Địa chỉ trực tiếp, không nhãn.** `D320`, `M100`, `U0A\G1500` (bộ nhớ đệm QD75 module 0A0).
2. **Bit "cuộn" gán không điều kiện**: `M201 := M200 AND (D320 = 1);` giống cuộn OUT, tự tắt khi điều kiện mất. **Gán trong `IF` không có `ELSE` thì giữ giá trị** (giống `SET`). Tác giả cố ý dùng hai kiểu này để thay `OUT` / `SET`/`RST`.
3. **Thứ tự `ELSIF` = thứ tự ưu tiên** của lý do từ chối (`P_CMD`).
4. **Không timer.** `M219` = 1 đúng một chu kỳ quét mỗi 0,1 s (tạo từ `SM410`), các bộ đếm D337/D338/D339 đếm xung này. Sai số tối đa 0,1 s.
5. **Cạnh lên** dùng bit nhớ chu kỳ trước (`M218`, `M220`, `M300..M311`), không dùng `LDP`/`F_TRIG`.
6. **Số 32 bit** chép bằng hai phép gán (word thấp rồi cao). Không `DMOV`.
7. **Mỗi Y chỉ được ghi ở một nơi** (`P_OUT`, trừ JOG ghi ở `P_MANUAL`). `gen_plc.py` có lint kiểm điều này.
8. File `.st` **sinh tự động**; sửa tay sẽ mất khi sinh lại.

---

## Toàn cảnh: vòng đời một lần chạy

```
        ┌──────────────┐   LOAD ok    ┌───────────┐  RUN ok   ┌─────────────┐
 reset ►│ D210 = 0     ├─────────────►│ D210 = 1  ├──────────►│ D210 = 2    │
 STOP ◄─┤ (rỗng)       │ (chép xong)  │ (đã nạp)  │           │ (đang chạy) │
        └──────▲───────┘              └───────────┘           └──┬───────┬──┘
               │ RESET / STOP                                    │       │
               │                         BUSY tắt, không lỗi     │       │ mất an toàn /
        ┌──────┴───────┐  ◄──────────────────────────────────────┘       │ lỗi trục / hết giờ
        │ D210 = 3     │                                                  ▼
        │ (xong)       │                                           ┌─────────────┐
        └──────────────┘                                           │ D210 = 9    │
                                                                   │ (LỖI)       │
                                                                   └─────────────┘
```

`D210` chỉ do `P_TRAJ` ghi. `D325` (trạng thái cho vận hành) chỉ do `P_FAULT` ghi: 9 lỗi chốt › 4 đang chạy › 3 an toàn + đã xác nhận gốc › 1 an toàn chưa gốc › 0 không an toàn.

---

## 1. P_IN – đọc trạng thái (file `01_P_IN.st`)

Việc: chép dữ liệu QD75 ra D để PC đọc, tạo cờ tổng hợp và xung 0,1 s.

```
 SM410 (xung 50ms bật/50ms tắt)
     │
     ├─► M219 := SM410 AND NOT M220     (cạnh lên: 1 chu kỳ quét mỗi 0,1 s)
     └─► M220 := SM410                  (nhớ chu kỳ trước)

 Mỗi trục (Axis 1..4):
   Md.20 vị trí  (G800.. +100·i, 2 word)  ─► D200/D240/D250/D260 (+0,+1)
   Md.22 vận tốc (G804..)                 ─► +2,+3
   Md.24 cảnh báo (G807) / Md.23 mã lỗi (G806) ─► +4,+5

 Mirror cho PC (đọc 1 lệnh D210..D227):
   D211 ← G835 (Md.44, CHƯA kiểm chứng)
   D212..D215 ← Md.23 của 4 trục
   D220..D227 ← Md.20 của 4 trục (thấp, cao)

 M216 := X0AC OR X0AD OR X0AE OR X0AF        có trục BUSY
 M217 := X0A8 OR X0A9 OR X0AA OR X0AB        có trục lỗi
```

Đầu vào an toàn thật (`M110..M115`) **chưa gán chân**. Khi chưa gán, chúng chỉ là bit thường: bạn phải ép bằng Device Test để chạy thử bàn (xem [05_CACH_CHAY.md](05_CACH_CHAY.md)). `M116` ("đã gán đủ") cũng phải ép tay; nếu không, `M100` không bao giờ lên (an toàn mặc định).

## 2. P_SAFE – an toàn phần cứng (file `02_P_SAFE.st`)

```
 D330 (heartbeat PC) <> D331 ?
   có  ─► D331 := D330, D337 := 0        (PC còn sống)
   không ─► mỗi xung M219: D337 += 1      (đếm tới 100)
 M103 := D337 >= 10                       (≈1 s không đổi → mất heartbeat)

 M100 := M116 ∧ M110 ∧ M111 ∧ ¬M112 ∧ ¬M113 ∧ ¬M114 ∧ ¬M115 ∧ X0A0
         (đã gán đủ, E-stop OK, cửa đóng, không alarm 4 driver, QD75 READY)
 M102 := M100 ∧ ¬M139                     cho phép chạy tay
 M101 := M102 ∧ ¬M103                     cho phép chạy tự động (cần heartbeat)

 So vị trí hiện tại (D220..) với vị trí mong đợi (D340..) ± D348:
   M241..M244 (từng trục) ─► M230 = cả 4 đúng vị trí
```

**M100 gán không điều kiện nên mất điều kiện nào là mất ngay.** `M101` hiện chưa được các khối khác dùng (RUN chỉ kiểm `M100`, `M139`, `M103`...).

### Mẹo so sánh vị trí 32 bit chỉ bằng phép 16 bit

Mỗi số 32 bit = (word cao `H`, word thấp `L`). Hiệu `cur − exp`:
```
 dl := L_cur − L_exp                                  (tràn quanh 65536)
 b  := (L_cur < L_exp theo so sánh KHÔNG dấu)          → M221  ("mượn")
 dh := H_cur − H_exp − b
 trong dung sai khi (dh = 0 ∧ 0 ≤ dl ≤ tol)  hoặc  (dh = −1 ∧ −tol ≤ dl < 0)
```
`tol` (D348) chỉ dùng word thấp nên ≤ 32767 xung. Đã kiểm 6000 cặp ngẫu nhiên trong giả lập.

## 3. P_CMD – giao thức lệnh (file `03_P_CMD.st`)

```
 SM402 (chu kỳ quét đầu sau RUN): D322 := D321      ← bỏ qua lệnh cũ còn trong D321
 M200 := (D321 <> D322)                             ← có lệnh mới
 M200 ⇒ D324 := 0
 M201..M205 := M200 ∧ (D320 = 1..5)                 LOAD/RUN/STOP/RESET/CONFIRM
 mã lạ (D320 < 1 hoặc > 5)  ⇒  D324 := 13

 ┌─ LOAD ───────────────────────────  ┌─ RUN ────────────────────────────────
 │ ¬M100            → 1               │ ¬M100            → 1
 │ M139 (lỗi chốt)  → 2               │ M139             → 2
 │ D210 = 2         → 4               │ M103 (mất HB)    → 3
 │ M210 (đang nạp)  → 12              │ M210             → 12
 │ M216 (BUSY)      → 5               │ D210 ≠ 1 (chưa nạp) → 8
 │ D300 ngoài 1..590→ 6               │ ¬M104 (chưa gốc) → 9
 │ D327 ngoài 1..4  → 7               │ ¬M230 (lệch vị trí) → 11
 └────────────────────────────────    │ M216             → 5
 ┌─ CONFIRM ─────────────────────      │ M217 (lỗi trục)  → 10
 │ ¬M100 → 1 ; D210 = 2 → 4 ;          └────────────────────────────────────
 │ ¬M230 → 11                          RESET: D210 = 2 → 4.   STOP: luôn chấp nhận.
 └──────────────────────────────

 M209 := M200 ∧ (D324 = 0)                (chấp nhận)
 chấp nhận → D323 := 1 ;  từ chối → D323 := 9 (lý do ở D324)
 ¬M100 → M104 := FALSE                    (mất an toàn là mất xác nhận gốc)
 CONFIRM được chấp nhận → M104 := TRUE
 CUỐI CÙNG: D322 := D321                  (ack) — PC thấy ack thì D323/D324 đã đúng
```

Chi tiết quan trọng:
- Ack là **dòng cuối cùng**. PC chờ `D322 == seq` rồi mới đọc `D323/D324`, nên không bao giờ đọc nửa chừng.
- Số thứ tự: PC tăng `D321` mỗi lệnh, PLC chỉ xử lý khi `D321 ≠ D322`. Nhờ `SM402`, một lệnh cũ còn nằm trong D321 lúc PLC chuyển RUN **không tự chạy lại**.
- Lý do từ chối theo thứ tự ưu tiên; xem bảng đầy đủ ở [04_FAULT_THUONG_GAP.md](04_FAULT_THUONG_GAP.md) mục 3.

## 4. P_TRAJ – nạp, chạy, dừng quỹ đạo (file `04_P_TRAJ.st`)

```
 LOAD chấp nhận (M201∧M209):  D210:=0, D332:=0 (đã chép), M210:=TRUE

 Khi M210 (đang nạp), MỖI chu kỳ quét:
   D333 := min(D300 − D332, 50)                 số đoạn chép chu kỳ này
   Z0 := 16·D332 (bảng tạm)   Z1 := 10·D332 (No.)   Z2 := Z1 + 6000·(trục chuẩn−1)
   FOR D336 := 1 TO D333:
       G2000+Z2 .. G2005+Z2 := D1000+Z0 .. D1005+Z0     6 word (ident, tốc độ) → CHỈ trục chuẩn
       G2006/2007 + Z1       := D1006/1007 + Z0           đích Axis 1 \
       G8006/8007 + Z1       := D1008/1009 + Z0           đích Axis 2  | cả 4 trục nhận đích
       G14006/14007 + Z1     := D1010/1011 + Z0           đích Axis 3  |
       G20006/20007 + Z1     := D1012/1013 + Z0           đích Axis 4 /
       Z0 += 16 ; Z1 += 10 ; Z2 += 10
   D332 += D333
   D332 ≥ D300 → D210 := 1 (đã nạp), M210 := FALSE

 RUN chấp nhận (M202∧M209):
   theo D327 = k:  Cd.3 (G1500/1600/1700/1800) := 1 ; M26/M46/M56/M66 := TRUE ; D210 := 2

 Xong:  ¬M216 ∧ M218 (BUSY vừa tắt) ∧ D210=2 ∧ ¬M217  → D210 := 3
 Lỗi:   M217 → D210 := 9

 Dừng:  M108 := M203 ∨ ((¬M100 ∨ M139) ∧ D210 = 2)       (không điều kiện)
        M108 → M107 := TRUE (chốt dừng, P_OUT đưa ra Y stop cả 4 trục)
        M107 nhả khi ¬M108 ∧ ¬M216 (hết BUSY)
        STOP chấp nhận → D210 := 0 (phải nạp lại)
        dừng do mất an toàn/lỗi (không phải STOP) → D210 := 9

 RESET chấp nhận: D210 := 0, M210 := FALSE
 M118 (đang chờ reset, đặt ở P_FAULT): ghi Cd.5 (G1502/1602/1702/1802) := 1 MỖI chu kỳ
   M118 ∧ ¬M217 → D210 := 0
 M218 := M216   (nhớ BUSY để bắt cạnh xuống chu kỳ sau — cuối khối)
```

Vì sao chỉ **trục chuẩn** nhận identifier + tốc độ? QD75D4 bắt buộc Pr.20 = 1 (tốc độ trục chuẩn) khi nội suy 4 trục; 3 trục còn lại chỉ nhận địa chỉ đích và đi theo tỉ lệ quãng đường. Trục chuẩn do PC chọn (khớp đi nhiều xung nhất) và ghi vào `D327`.

Vì sao chép 50 đoạn/chu kỳ? Tránh **watchdog timer** (WDT) khi chép tới 590 đoạn × 14 word trong một chu kỳ quét.

## 5. P_MANUAL – chạy tay từng trục (file `05_P_MANUAL.st`)

Mỗi trục có khối giống nhau (khác địa chỉ). Với Axis 1 (J2):

```
 Chạy ABS 1 trục  (cạnh lên của M20):
   điều kiện: M20 ∧ ¬M300 ∧ M102 ∧ M104 ∧ X0A0 ∧ ¬BUSY ∧ ¬lỗi ∧ D210≠2 ∧ ¬M210 ∧ D102>0
   ghi positioning data No.600:  G7990 := 16#0100 (identifier ABS 1 trục)
                                 G7994/5 := tốc độ (D102/103)   G7996/7 := đích (D100/101)
   Cd.3 (G1500) := 600 ; M26 := TRUE (yêu cầu start)
 Dừng:   M22 ∧ ¬M301 → M21 := TRUE (chốt) ; nhả khi ¬BUSY ∧ ¬M22     (P_OUT đưa ra Y stop)
 Reset:  M23 ∧ ¬M302 → Cd.5 (G1502) := 1
 JOG:    M24 hoặc M25 → ghi tốc độ JOG (G1518/1519 := D104/105; phải ≤ Pr.31)
         Y0A8 := M24 ∧ ¬M25 ∧ M102 ∧ X0A0 ∧ ¬lỗi ∧ ¬M26 ∧ D210≠2   (JOG +)
         Y0A9 := M25 ∧ ¬M24 ∧ ...                                    (JOG −)
 M300..M302 := M20, M22, M23   (nhớ nút chu kỳ trước để bắt cạnh)
```

Bảng trục ↔ bit:

| Trục | Khớp | Dịch D | Tốc độ D | Nút M (chạy/dừng/reset/JOG+/JOG−) | JOG Y |
|---|---|---|---|---|---|
| 1 | J2 | D100 | D102 | M20 / M22 / M23 / M24 / M25 | Y0A8/A9 |
| 2 | J1 | D110 | D112 | M40 / M42 / M43 / M44 / M45 | Y0AA/AB |
| 3 | J4 | D120 | D122 | M50 / M52 / M53 / M54 / M55 | Y0AC/AD |
| 4 | J3 | D130 | D132 | M60 / M62 / M63 / M64 / M65 | Y0AE/AF |

Chạy tay **bị chặn** khi quỹ đạo đang chạy (`D210 = 2`) hoặc đang nạp, và cần `M104` (đã xác nhận gốc) cho ABS.

## 6. P_FAULT – chốt lỗi và trạng thái hệ thống (file `06_P_FAULT.st`)

```
 Quá thời gian chạy:  D210 = 2 ∧ D328 > 0 → mỗi xung M219: D338 += 1, ngược lại D338 := 0
                      M109 := (D210 = 2) ∧ (D328 > 0) ∧ (D338 ≥ D328)

 RESET chấp nhận → M118 := TRUE (đang chờ)
 Khi M118: xoá chốt nào có nguyên nhân đã hết:
     M110=1→M120:=0  M111=1→M121:=0  ¬M112..M115→M122..M125:=0  ¬M217→M126:=0  ¬M109→M128:=0
 SAU ĐÓ đặt chốt (nguyên nhân còn thì chốt vẫn ON):
     ¬M110→M120  ¬M111→M121  M112..M115→M122..M125  M217→M126  M109→M128
 M139 := M120 ∨ ... ∨ M128               có lỗi chốt
 Hết chờ: ¬M217, hoặc 5 xung (~0,5 s) → M118 := FALSE

 D325: M139→9 ; D210=2→4 ; M100∧M104→3 ; M100→1 ; ngược lại 0
```

Nghĩa là: **RESET không xoá được lỗi nếu nguyên nhân còn** (E-stop chưa nhả, cửa còn mở, alarm driver còn, hoặc QD75 còn báo lỗi trục). Phải tháo nguyên nhân trước, rồi mới RESET.

## 7. P_OUT – mọi lệnh start/stop ra QD75 (file `07_P_OUT.st`)

```
 Y0A0 := SM400                               PLC READY luôn bật (thiếu thì QD75 không lên READY X0A0)
 Với mỗi trục (Axis 1: Y0B0 start / Y0A4 stop):
   IF X0B0 (start complete) OR X0A8 (lỗi) THEN M26 := FALSE      nhả yêu cầu start
   Y0B0 := M26
   Y0A4 := M21 (dừng tay) OR M107 (dừng quỹ đạo) OR (¬M100 ∧ X0AC BUSY)   mất an toàn khi đang chạy
 (Axis 2: Y0B1/Y0A5, M46/M41/X0B1/X0A9/X0AD; Axis 3: Y0B2/Y0A6; Axis 4: Y0B3/Y0A7)
```

Chưa làm (cần bảng gán chân thật, xem [06_BANG_GAN_CHAN_XY.md](06_BANG_GAN_CHAN_XY.md)): servo-on **robot J1..J4**, đèn tháp. (Spindle: chương trình 08_P_SPINDLE gồm Servo ON spindle, xem [docs/22](22_SPINDLE_SERVO_MRJ3_QD75MH.md); chạy PLC giả, chưa nạp máy thật.)

---

## 8. Sơ đồ tuần tự: một chuyển động hoàn chỉnh (PC ↔ PLC)

```
 PC                                          PLC (mỗi hàng ≈ 1 chu kỳ quét)
 ─────────────────────────────────────────────────────────────────────────────
 ghi D1000.., D300, D327, D328, D340..D349
 ghi [D320=1, D321=n+1]  ───────────────►    P_CMD: M200 ← D321≠D322; kiểm tra LOAD
                                              chấp nhận: D323=1 ; D322:=D321 (ack)
 đọc ack, D323 = 1  ◄──────────────────       P_TRAJ: M210=1, chép 50 đoạn/chu kỳ ...
                                              (nhiều chu kỳ) → D210 = 1
 đọc D210 = 1  ◄───────────────────────
 ghi [D320=2, D321=n+2]  ───────────────►    P_CMD: kiểm tra RUN (M100, M139, M103, D210=1, M104, M230, ¬BUSY, ¬lỗi)
                                              chấp nhận → P_TRAJ: Cd.3:=1, M26:=1, D210:=2
                                              P_OUT: Y start (Y0B0..) → QD75 BUSY → phát xung
 vòng: beat() + đọc D210..D227  ◄──────       Md.20 tăng dần → D220..D227
                                              BUSY tắt, ¬lỗi → D210 := 3
 đọc D210 = 3, so xung cuối ◄───────────
```

Lệnh bị từ chối: `D323 = 9`, `D324 = lý do`, `D322 = D321` → PC ném `Rejected(lệnh, lý do)` (`plc_job.py`).

## 9. Xử lý khi sự cố giữa chừng (tóm tắt)

| Tình huống | Điều gì xảy ra |
|---|---|
| E-stop / mở cửa / alarm driver khi đang chạy | `M100 = 0` → `M108` → chốt `M107` → Y stop 4 trục; `D210 = 9`; chốt lỗi (M120..) |
| QD75 báo lỗi trục (`M217`) | `D210 = 9`, chốt `M126` |
| Quá thời gian (`D328`) | `M109` → chốt `M128` → dừng |
| Mất heartbeat khi đang chạy | **Chạy hết quỹ đạo hiện tại** rồi mới không nhận RUN mới (chủ ý: dừng giữa lỗ khoan dễ gãy mũi) |
| Lệnh STOP | luôn chấp nhận; dừng 4 trục; `D210 = 0` (nạp lại) |

## 10. Kiểm thử logic PLC không cần PLC thật

`PLC_Simulation/il_test.py` chạy **chính các file ST** qua `st_sim.py` (thông dịch tập con ST) + `qd75_sim.py` (QD75 giả). 29 kiểm tra (nạp đúng bộ nhớ đệm, từ chối có lý do, E-stop giữa chừng, lỗi trục + RESET, STOP, quá thời gian, heartbeat, lệnh cũ, chạy tay/JOG). Lần chạy gần nhất khi viết tài liệu này: **29/29 đạt**.
Giới hạn: giả lập chỉ kiểm **logic**, không kiểm cú pháp GX Works2 và không có S-curve/chu kỳ 0,88 ms của QD75 thật.
