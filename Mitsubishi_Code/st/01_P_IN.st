(* ===== 01_P_IN: chep trang thai QD75 sang D, co tong hop, xung 0,1 s, doi dau vao that -> bit alias =====
   SINH TU DONG boi gen_plc.py - dung sua tay. ===== *)

(* Xung 0,1 s: M219 = 1 trong dung 1 chu ky quet moi 0,1 s (SM410 = xung 50 ms bat / 50 ms tat). Cac bo dem thoi gian dung M219, khong dung timer *)
M219 := SM410 AND (NOT M220);
M220 := SM410;
(* Trang thai tung truc (PC/HMI doc D, khong doc truc tiep bo nho dem). So 32 bit chep bang 2 phep gan: word thap roi word cao *)
(* truc 1 (J2): Md.20 vi tri, Md.22 van toc, Md.24 canh bao, Md.23 ma loi *)
D200 := U0A\G800;
D201 := U0A\G801;
D202 := U0A\G804;
D203 := U0A\G805;
D204 := U0A\G807;
D205 := U0A\G806;
(* truc 2 (J1): Md.20 vi tri, Md.22 van toc, Md.24 canh bao, Md.23 ma loi *)
D240 := U0A\G900;
D241 := U0A\G901;
D242 := U0A\G904;
D243 := U0A\G905;
D244 := U0A\G907;
D245 := U0A\G906;
(* truc 3 (J4): Md.20 vi tri, Md.22 van toc, Md.24 canh bao, Md.23 ma loi *)
D250 := U0A\G1000;
D251 := U0A\G1001;
D252 := U0A\G1004;
D253 := U0A\G1005;
D254 := U0A\G1007;
D255 := U0A\G1006;
(* truc 4 (J3): Md.20 vi tri, Md.22 van toc, Md.24 canh bao, Md.23 ma loi *)
D260 := U0A\G1100;
D261 := U0A\G1101;
D262 := U0A\G1104;
D263 := U0A\G1105;
D264 := U0A\G1107;
D265 := U0A\G1106;
(* Quy dao: PC doc D210..D227 trong 1 lenh. D211 = Md.44 (CHUA KIEM CHUNG dia chi), D212..215 ma loi truc 1..4, D220.. vi tri *)
D211 := U0A\G835;
D212 := U0A\G806;
D213 := U0A\G906;
D214 := U0A\G1006;
D215 := U0A\G1106;
D220 := U0A\G800;
D221 := U0A\G801;
D222 := U0A\G900;
D223 := U0A\G901;
D224 := U0A\G1000;
D225 := U0A\G1001;
D226 := U0A\G1100;
D227 := U0A\G1101;
(* Tong hop (gan KHONG dieu kien) *)
M216 := X0AC OR X0AD OR X0AE OR X0AF;    (* co truc nao BUSY *)
M217 := X0A8 OR X0A9 OR X0AA OR X0AB;    (* co truc nao loi *)
(* Dau vao an toan that -> bit alias. CHUA GAN: dien IO_MAP trong qd75_defs.py roi sinh lai; khi chua gan thi M110..M115 *)
(* la bit thuong, ban tu ep ON/OFF bang Device Test de chay thu (CHI luc thu tren ban, khong co nguoi / co khi) *)
(* M110: E-stop OK = 1  <- CHUA GAN dau vao (estop_ok) *)
(* M111: cua dong = 1  <- CHUA GAN dau vao (door_closed) *)
(* M112: alarm driver truc 1 = 1  <- CHUA GAN dau vao (alarm_1) *)
(* M113: alarm driver truc 2 = 1  <- CHUA GAN dau vao (alarm_2) *)
(* M114: alarm driver truc 3 = 1  <- CHUA GAN dau vao (alarm_3) *)
(* M115: alarm driver truc 4 = 1  <- CHUA GAN dau vao (alarm_4) *)
(* M116 (da gan du dau vao) KHONG duoc chuong trinh tu bat: nut START bat (hoac ep ON bang Device Test) *)

(* 3 NUT CUNG o chan DOG cua QD75D4 (Md.30 bit 6). Tach bit bang phep tru 16 bit: bo b15 .. b7 roi so >= 64 *)
D382 := U0A\G816;
IF D382 < 0 THEN D382 := D382 + 32767; D382 := D382 + 1; END_IF;
IF D382 >= 16384 THEN D382 := D382 - 16384; END_IF;
IF D382 >= 8192 THEN D382 := D382 - 8192; END_IF;
IF D382 >= 4096 THEN D382 := D382 - 4096; END_IF;
IF D382 >= 2048 THEN D382 := D382 - 2048; END_IF;
IF D382 >= 1024 THEN D382 := D382 - 1024; END_IF;
IF D382 >= 512 THEN D382 := D382 - 512; END_IF;
IF D382 >= 256 THEN D382 := D382 - 256; END_IF;
IF D382 >= 128 THEN D382 := D382 - 128; END_IF;
M320 := D382 < 64;    (* STOP (Axis 1) dang nhan: thuong dong, dut day = nhan *)
D382 := U0A\G916;
IF D382 < 0 THEN D382 := D382 + 32767; D382 := D382 + 1; END_IF;
IF D382 >= 16384 THEN D382 := D382 - 16384; END_IF;
IF D382 >= 8192 THEN D382 := D382 - 8192; END_IF;
IF D382 >= 4096 THEN D382 := D382 - 4096; END_IF;
IF D382 >= 2048 THEN D382 := D382 - 2048; END_IF;
IF D382 >= 1024 THEN D382 := D382 - 1024; END_IF;
IF D382 >= 512 THEN D382 := D382 - 512; END_IF;
IF D382 >= 256 THEN D382 := D382 - 256; END_IF;
IF D382 >= 128 THEN D382 := D382 - 128; END_IF;
M321 := D382 >= 64;    (* START (Axis 2) dang nhan *)
D382 := U0A\G1016;
IF D382 < 0 THEN D382 := D382 + 32767; D382 := D382 + 1; END_IF;
IF D382 >= 16384 THEN D382 := D382 - 16384; END_IF;
IF D382 >= 8192 THEN D382 := D382 - 8192; END_IF;
IF D382 >= 4096 THEN D382 := D382 - 4096; END_IF;
IF D382 >= 2048 THEN D382 := D382 - 2048; END_IF;
IF D382 >= 1024 THEN D382 := D382 - 1024; END_IF;
IF D382 >= 512 THEN D382 := D382 - 512; END_IF;
IF D382 >= 256 THEN D382 := D382 - 256; END_IF;
IF D382 >= 128 THEN D382 := D382 - 128; END_IF;
M322 := D382 >= 64;    (* RESET (Axis 3) dang nhan *)
(* START / RESET chi nhan khi QD75 READY va STOP nha lien tuc 0,5 s; nut ket san luc bat nguon khong tu kich *)
IF (NOT X0A0) OR M320 THEN D383 := 0;
ELSIF M219 AND (D383 < 5) THEN D383 := D383 + 1;
END_IF;
(* START: canh len, robot dung. Thay viec ep tay M110 / M111 / M116. Nut nay KHONG do E-stop / cua: nguoi bam phai tu kiem *)
M324 := M321 AND (NOT M326) AND (D383 >= 5) AND (D210 <> 2) AND (NOT M216) AND (NOT M210);
M326 := M321 OR (D383 < 5);
IF M324 THEN
    M110 := TRUE;
    M111 := TRUE;
    M116 := TRUE;
END_IF;
(* RESET: giu 2 s, moi lan nhan 1 lan. Bo qua (khong xep hang) khi robot / spindle dang chay hoac PC dang giu heartbeat (M103 = 0: con job) *)
M325 := FALSE;
IF D383 < 5 THEN M327 := FALSE;
ELSIF NOT M322 THEN M327 := TRUE;
END_IF;
IF M322 AND M327 THEN
    IF M219 THEN D384 := D384 + 1; END_IF;
ELSE
    D384 := 0;
END_IF;
IF D384 >= 20 THEN
    D384 := 0;
    M327 := FALSE;
    IF (D210 <> 2) AND (NOT M216) AND (NOT M210) AND M103 AND ((D505 = 0) OR (D505 = 9)) THEN M325 := TRUE; M328 := TRUE; END_IF;
END_IF;
(* Yeu cau ve HOME: tang bo dem sau khi xoa loi xong (M118 tat). PLC KHONG tu chay ve goc: GUI doc bo dem, kiem tra, hoi yes *)
IF M328 AND (NOT M325) AND (NOT M118) THEN
    M328 := FALSE;
    D381 := D381 + 1;
    IF D381 > 30000 THEN D381 := 1; END_IF;
END_IF;
(* Chot STOP: nhan nhanh giua 2 chuyen dong cung phai dung ca job. Xoa khi nut da nha va: START (PC khong con job), RESET cung, hoac lenh RESET cua PC (M204, M209 = chu ky truoc) *)
IF M320 THEN M323 := TRUE;
ELSIF (M324 AND M103) OR M325 OR (M204 AND M209) THEN M323 := FALSE;
END_IF;
D380 := 100;
IF M320 THEN D380 := D380 + 1; END_IF;
IF M321 THEN D380 := D380 + 2; END_IF;
IF M322 THEN D380 := D380 + 4; END_IF;
