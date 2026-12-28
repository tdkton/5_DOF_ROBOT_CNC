(* ===== 02_P_SAFE: an toan phan cung (M100), heartbeat PC, cho phep tay / tu dong, kiem tra vi tri =====
   SINH TU DONG boi gen_plc.py - dung sua tay. ===== *)

(* Heartbeat: D330 do PC tang; 10 xung 0,1 s (~1 s) khong doi -> M103 (mat heartbeat) *)
M106 := D330 <> D331;
IF M106 THEN D331 := D330; D337 := 0;
ELSIF M219 AND (D337 < 100) THEN D337 := D337 + 1;
END_IF;
M103 := D337 >= 10;
(* M100 an toan phan cung: gan KHONG dieu kien nen mat dieu kien la mat ngay *)
M100 := M116 AND M110 AND M111
    AND (NOT M112) AND (NOT M113) AND (NOT M114) AND (NOT M115)
    AND X0A0;    (* gan du dau vao + E-stop OK + cua dong + khong alarm + QD75 READY *)
M102 := M100 AND (NOT M139) AND (NOT M323);    (* cho phep chay tay; nut STOP chan ca JOG / ABS *)
M101 := M102 AND (NOT M103);    (* cho phep chay tu dong (can heartbeat) *)
(* Vi tri hien tai (D220..) so voi vi tri mong doi (D340..) +- dung sai (D348, chi dung word thap, <= 32767 xung). *)
(* Moi so 32 bit = (word cao, word thap khong dau). Chi dung phep 16 bit: *)
(*   dl = lo_hien_tai - lo_mong_doi (tran so quanh 65536); b = 1 neu lo_hien_tai < lo_mong_doi (so sanh khong dau); dh = hi_hien_tai - hi_mong_doi - b *)
(*   hieu 32 bit = dh * 65536 + (dl khong dau): trong dung sai khi (dh = 0 va 0 <= dl <= tol) hoac (dh = -1 va -tol <= dl < 0) *)
D370 := D220 - D340;
M221 := (((D220 >= 0) = (D340 >= 0)) AND (D220 < D340)) OR ((D220 >= 0) AND (D340 < 0));
IF M221 THEN D371 := D221 - D341 - 1; ELSE D371 := D221 - D341; END_IF;
M241 := ((D371 = 0) AND (D370 >= 0) AND (D370 <= D348)) OR ((D371 = -1) AND (D370 < 0) AND (D370 >= -D348));    (* truc 1 dung vi tri *)
D370 := D222 - D342;
M221 := (((D222 >= 0) = (D342 >= 0)) AND (D222 < D342)) OR ((D222 >= 0) AND (D342 < 0));
IF M221 THEN D371 := D223 - D343 - 1; ELSE D371 := D223 - D343; END_IF;
M242 := ((D371 = 0) AND (D370 >= 0) AND (D370 <= D348)) OR ((D371 = -1) AND (D370 < 0) AND (D370 >= -D348));    (* truc 2 dung vi tri *)
D370 := D224 - D344;
M221 := (((D224 >= 0) = (D344 >= 0)) AND (D224 < D344)) OR ((D224 >= 0) AND (D344 < 0));
IF M221 THEN D371 := D225 - D345 - 1; ELSE D371 := D225 - D345; END_IF;
M243 := ((D371 = 0) AND (D370 >= 0) AND (D370 <= D348)) OR ((D371 = -1) AND (D370 < 0) AND (D370 >= -D348));    (* truc 3 dung vi tri *)
D370 := D226 - D346;
M221 := (((D226 >= 0) = (D346 >= 0)) AND (D226 < D346)) OR ((D226 >= 0) AND (D346 < 0));
IF M221 THEN D371 := D227 - D347 - 1; ELSE D371 := D227 - D347; END_IF;
M244 := ((D371 = 0) AND (D370 >= 0) AND (D370 <= D348)) OR ((D371 = -1) AND (D370 < 0) AND (D370 >= -D348));    (* truc 4 dung vi tri *)
M230 := M241 AND M242 AND M243 AND M244;    (* ca 4 truc dung vi tri *)
