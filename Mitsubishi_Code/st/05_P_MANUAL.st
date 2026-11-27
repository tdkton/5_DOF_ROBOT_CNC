(* ===== 05_P_MANUAL: chay tay 1 truc: ABS (positioning data No.600), dung, reset loi, JOG =====
   SINH TU DONG boi gen_plc.py - dung sua tay. ===== *)

(* ---- TRUC 1 (J2): dich D100(32b) toc do D102(32b) JOG D104 | M: M20 chay | M22 dung | M23 reset | M24 JOG+ | M25 JOG- ---- *)
(* ABS 1 truc: ghi data No.600 (khong de len quy dao), yeu cau start. Canh len cua M20 = M20 va khong M300 *)
IF M20 AND (NOT M300) AND M102 AND M104 AND X0A0 AND (NOT X0AC) AND (NOT X0A8)
    AND (D210 <> 2) AND (NOT M210) AND (D102 > 0) THEN
    U0A\G7990 := 16#0100;
    U0A\G7994 := D102;
    U0A\G7995 := D103;
    U0A\G7996 := D100;
    U0A\G7997 := D101;
    U0A\G1500 := 600;
    M26 := TRUE;
END_IF;
(* dung: chot (P_OUT dua ra Y stop), nha khi het BUSY va nut nha *)
IF M22 AND (NOT M301) THEN M21 := TRUE; END_IF;
IF M21 AND (NOT X0AC) AND (NOT M22) THEN M21 := FALSE; END_IF;
IF M23 AND (NOT M302) THEN U0A\G1502 := 1; END_IF;
IF M24 OR M25 THEN    (* toc do JOG (phai <= Pr.31) *)
    U0A\G1518 := D104;
    U0A\G1519 := D105;
END_IF;
Y0A8 := M24 AND (NOT M25) AND M102 AND X0A0 AND (NOT X0A8) AND (NOT M26) AND (D210 <> 2);    (* JOG f *)
Y0A9 := M25 AND (NOT M24) AND M102 AND X0A0 AND (NOT X0A8) AND (NOT M26) AND (D210 <> 2);    (* JOG r *)
M300 := M20;
M301 := M22;
M302 := M23;    (* nho nut chu ky nay de bat canh len chu ky sau *)
(* ---- TRUC 2 (J1): dich D110(32b) toc do D112(32b) JOG D114 | M: M40 chay | M42 dung | M43 reset | M44 JOG+ | M45 JOG- ---- *)
(* ABS 1 truc: ghi data No.600 (khong de len quy dao), yeu cau start. Canh len cua M40 = M40 va khong M303 *)
IF M40 AND (NOT M303) AND M102 AND M104 AND X0A0 AND (NOT X0AD) AND (NOT X0A9)
    AND (D210 <> 2) AND (NOT M210) AND (D112 > 0) THEN
    U0A\G13990 := 16#0100;
    U0A\G13994 := D112;
    U0A\G13995 := D113;
    U0A\G13996 := D110;
    U0A\G13997 := D111;
    U0A\G1600 := 600;
    M46 := TRUE;
END_IF;
(* dung: chot (P_OUT dua ra Y stop), nha khi het BUSY va nut nha *)
IF M42 AND (NOT M304) THEN M41 := TRUE; END_IF;
IF M41 AND (NOT X0AD) AND (NOT M42) THEN M41 := FALSE; END_IF;
IF M43 AND (NOT M305) THEN U0A\G1602 := 1; END_IF;
IF M44 OR M45 THEN    (* toc do JOG (phai <= Pr.31) *)
    U0A\G1618 := D114;
    U0A\G1619 := D115;
END_IF;
Y0AA := M44 AND (NOT M45) AND M102 AND X0A0 AND (NOT X0A9) AND (NOT M46) AND (D210 <> 2);    (* JOG f *)
Y0AB := M45 AND (NOT M44) AND M102 AND X0A0 AND (NOT X0A9) AND (NOT M46) AND (D210 <> 2);    (* JOG r *)
M303 := M40;
M304 := M42;
M305 := M43;    (* nho nut chu ky nay de bat canh len chu ky sau *)
(* ---- TRUC 3 (J4): dich D120(32b) toc do D122(32b) JOG D124 | M: M50 chay | M52 dung | M53 reset | M54 JOG+ | M55 JOG- ---- *)
(* ABS 1 truc: ghi data No.600 (khong de len quy dao), yeu cau start. Canh len cua M50 = M50 va khong M306 *)
IF M50 AND (NOT M306) AND M102 AND M104 AND X0A0 AND (NOT X0AE) AND (NOT X0AA)
    AND (D210 <> 2) AND (NOT M210) AND (D122 > 0) THEN
    U0A\G19990 := 16#0100;
    U0A\G19994 := D122;
    U0A\G19995 := D123;
    U0A\G19996 := D120;
    U0A\G19997 := D121;
    U0A\G1700 := 600;
    M56 := TRUE;
END_IF;
(* dung: chot (P_OUT dua ra Y stop), nha khi het BUSY va nut nha *)
IF M52 AND (NOT M307) THEN M51 := TRUE; END_IF;
IF M51 AND (NOT X0AE) AND (NOT M52) THEN M51 := FALSE; END_IF;
IF M53 AND (NOT M308) THEN U0A\G1702 := 1; END_IF;
IF M54 OR M55 THEN    (* toc do JOG (phai <= Pr.31) *)
    U0A\G1718 := D124;
    U0A\G1719 := D125;
END_IF;
Y0AC := M54 AND (NOT M55) AND M102 AND X0A0 AND (NOT X0AA) AND (NOT M56) AND (D210 <> 2);    (* JOG f *)
Y0AD := M55 AND (NOT M54) AND M102 AND X0A0 AND (NOT X0AA) AND (NOT M56) AND (D210 <> 2);    (* JOG r *)
M306 := M50;
M307 := M52;
M308 := M53;    (* nho nut chu ky nay de bat canh len chu ky sau *)
(* ---- TRUC 4 (J3): dich D130(32b) toc do D132(32b) JOG D134 | M: M60 chay | M62 dung | M63 reset | M64 JOG+ | M65 JOG- ---- *)
(* ABS 1 truc: ghi data No.600 (khong de len quy dao), yeu cau start. Canh len cua M60 = M60 va khong M309 *)
IF M60 AND (NOT M309) AND M102 AND M104 AND X0A0 AND (NOT X0AF) AND (NOT X0AB)
    AND (D210 <> 2) AND (NOT M210) AND (D132 > 0) THEN
    U0A\G25990 := 16#0100;
    U0A\G25994 := D132;
    U0A\G25995 := D133;
    U0A\G25996 := D130;
    U0A\G25997 := D131;
    U0A\G1800 := 600;
    M66 := TRUE;
END_IF;
(* dung: chot (P_OUT dua ra Y stop), nha khi het BUSY va nut nha *)
IF M62 AND (NOT M310) THEN M61 := TRUE; END_IF;
IF M61 AND (NOT X0AF) AND (NOT M62) THEN M61 := FALSE; END_IF;
IF M63 AND (NOT M311) THEN U0A\G1802 := 1; END_IF;
IF M64 OR M65 THEN    (* toc do JOG (phai <= Pr.31) *)
    U0A\G1818 := D134;
    U0A\G1819 := D135;
END_IF;
Y0AE := M64 AND (NOT M65) AND M102 AND X0A0 AND (NOT X0AB) AND (NOT M66) AND (D210 <> 2);    (* JOG f *)
Y0AF := M65 AND (NOT M64) AND M102 AND X0A0 AND (NOT X0AB) AND (NOT M66) AND (D210 <> 2);    (* JOG r *)
M309 := M60;
M310 := M62;
M311 := M63;    (* nho nut chu ky nay de bat canh len chu ky sau *)
