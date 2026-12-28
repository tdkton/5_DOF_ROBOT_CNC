(* ===== 06_P_FAULT: chot loi, reset bang lenh RESET, qua thoi gian chay, trang thai he thong D325 =====
   SINH TU DONG boi gen_plc.py - dung sua tay. ===== *)

(* Qua thoi gian chay: D328 (don vi 0,1 s) > 0, D210 = 2 lien tuc qua D328 xung 0,1 s -> M109 (chot lai o duoi, dung truc) *)
IF (D210 = 2) AND (D328 > 0) THEN
    IF M219 AND (D338 < 32000) THEN D338 := D338 + 1; END_IF;
ELSE
    D338 := 0;
END_IF;
M109 := (D210 = 2) AND (D328 > 0) AND (D338 >= D328);
(* RESET duoc chap nhan -> M118 (dang cho). Moi chu ky dang cho: chot nao co nguyen nhan da het thi xoa *)
IF (M204 AND M209) OR M325 THEN M118 := TRUE; END_IF;    (* lenh PC hoac nut RESET *)
(* Nut START chi xoa chot E-stop / cua (chot luc bat nguon); KHONG dung M118 (M118 xoa D210 va ca cac loi khac) *)
IF M324 THEN
    IF M110 THEN M120 := FALSE; END_IF;
    IF M111 THEN M121 := FALSE; END_IF;
END_IF;
(* Xoa chot truoc, dat chot SAU de nguyen nhan con thi chot van ON *)
IF M118 THEN
    IF M110 THEN M120 := FALSE; END_IF;    (* E-stop *)
    IF M111 THEN M121 := FALSE; END_IF;    (* cua mo *)
    IF NOT M112 THEN M122 := FALSE; END_IF;    (* alarm driver truc 1 *)
    IF NOT M113 THEN M123 := FALSE; END_IF;    (* alarm driver truc 2 *)
    IF NOT M114 THEN M124 := FALSE; END_IF;    (* alarm driver truc 3 *)
    IF NOT M115 THEN M125 := FALSE; END_IF;    (* alarm driver truc 4 *)
    IF NOT M217 THEN M126 := FALSE; END_IF;    (* loi truc QD75 *)
    IF NOT M109 THEN M128 := FALSE; END_IF;    (* qua thoi gian chay *)
END_IF;
IF NOT M110 THEN M120 := TRUE; END_IF;    (* chot E-stop *)
IF NOT M111 THEN M121 := TRUE; END_IF;    (* chot cua mo *)
IF M112 THEN M122 := TRUE; END_IF;    (* chot alarm driver truc 1 *)
IF M113 THEN M123 := TRUE; END_IF;    (* chot alarm driver truc 2 *)
IF M114 THEN M124 := TRUE; END_IF;    (* chot alarm driver truc 3 *)
IF M115 THEN M125 := TRUE; END_IF;    (* chot alarm driver truc 4 *)
IF M217 THEN M126 := TRUE; END_IF;    (* chot loi truc QD75 *)
IF M109 THEN M128 := TRUE; END_IF;    (* chot qua thoi gian chay *)
M139 := M120 OR M121 OR M122 OR M123 OR M124 OR M125 OR M126 OR M128;    (* co loi chot *)
(* Het cho: loi truc da het, hoac 5 xung 0,1 s (~0,5 s); nguyen nhan con thi chot da dat lai o tren *)
IF M118 THEN
    IF M219 AND (D339 < 100) THEN D339 := D339 + 1; END_IF;
ELSE
    D339 := 0;
END_IF;
IF M118 AND ((NOT M217) OR (D339 >= 5)) THEN M118 := FALSE; END_IF;
(* Trang thai he thong D325: 9 loi, 4 dang chay, 3 san sang (an toan + da xac nhan goc), 1 an toan chua goc, 0 khong an toan *)
IF M139 THEN D325 := 9;
ELSIF D210 = 2 THEN D325 := 4;
ELSIF M100 AND M104 THEN D325 := 3;
ELSIF M100 THEN D325 := 1;
ELSE D325 := 0;
END_IF;
