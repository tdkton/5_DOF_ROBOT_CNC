(* ===== 04_P_TRAJ: quy dao 4 truc: nap tung mieng (FOR), chay, dung, xong, loi (D210 = trang thai) =====
   SINH TU DONG boi gen_plc.py - dung sua tay. ===== *)

(* D210: 0 rong, 1 da nap, 2 dang chay, 3 xong, 9 loi. Chi khoi nay ghi D210. *)
IF M201 AND M209 THEN    (* LOAD chap nhan: bat dau chep tung mieng *)
    D210 := 0;
    D332 := 0;
    M210 := TRUE;
END_IF;
(* Chep toi da 50 doan / chu ky quet tu D1000+16k vao positioning data No.k+1 *)
(* Z0 = 16 * doan da chep (bang tam), Z1 = 10 * doan da chep (No.), Z2 = Z1 + 6000 * (truc chuan - 1) *)
(* Truc chuan nhan identifier + toc do (6 word); ca 4 truc nhan dia chi dich (2 word, thap roi cao). Chi dung phep gan, khong goi BMOV/DMOV (GX Works2 bao BMOV khong hop le trong ST) *)
IF M210 THEN
    D333 := D300 - D332;
    IF D333 > 50 THEN D333 := 50; END_IF;
    Z0 := D332 * 16;
    Z1 := D332 * 10;
    Z2 := Z1;
    IF D327 = 2 THEN Z2 := Z1 + 6000; END_IF;
    IF D327 = 3 THEN Z2 := Z1 + 12000; END_IF;
    IF D327 = 4 THEN Z2 := Z1 + 18000; END_IF;
    FOR D336 := 1 TO D333 DO
        U0A\G2000Z2 := D1000Z0;
        U0A\G2001Z2 := D1001Z0;
        U0A\G2002Z2 := D1002Z0;
        U0A\G2003Z2 := D1003Z0;
        U0A\G2004Z2 := D1004Z0;
        U0A\G2005Z2 := D1005Z0;
        U0A\G2006Z1 := D1006Z0;
        U0A\G2007Z1 := D1007Z0;
        U0A\G8006Z1 := D1008Z0;
        U0A\G8007Z1 := D1009Z0;
        U0A\G14006Z1 := D1010Z0;
        U0A\G14007Z1 := D1011Z0;
        U0A\G20006Z1 := D1012Z0;
        U0A\G20007Z1 := D1013Z0;
        Z0 := Z0 + 16;
        Z1 := Z1 + 10;
        Z2 := Z2 + 10;
    END_FOR;
    D332 := D332 + D333;
    IF D332 >= D300 THEN D210 := 1; M210 := FALSE; END_IF;    (* het: D210 = 1 *)
END_IF;
(* RUN chap nhan: start truc chuan (Cd.3 = 1) + yeu cau start (P_OUT dua ra Y va nha) *)
IF M202 AND M209 THEN
    IF D327 = 1 THEN
        U0A\G1500 := 1;
        M26 := TRUE;
        D210 := 2;
    ELSIF D327 = 2 THEN
        U0A\G1600 := 1;
        M46 := TRUE;
        D210 := 2;
    ELSIF D327 = 3 THEN
        U0A\G1700 := 1;
        M56 := TRUE;
        D210 := 2;
    ELSIF D327 = 4 THEN
        U0A\G1800 := 1;
        M66 := TRUE;
        D210 := 2;
    END_IF;
END_IF;
(* Xong: BUSY (bat ky truc) tat luc dang chay, khong loi -> 3. Loi bat ky truc -> 9 *)
IF (NOT M216) AND M218 AND (D210 = 2) AND (NOT M217) THEN D210 := 3; END_IF;
IF M217 THEN D210 := 9; END_IF;
(* Dung: lenh STOP, hoac mat an toan / co loi chot khi dang chay. M108 gan KHONG dieu kien (nhu cuon OUT) *)
M108 := M203 OR M323 OR (((NOT M100) OR M139) AND (D210 = 2));
(* Chot dung 4 truc (P_OUT dua ra Y stop); nha khi het BUSY *)
IF M108 THEN M107 := TRUE; END_IF;
IF M107 AND (NOT M108) AND (NOT M216) THEN M107 := FALSE; END_IF;
IF M203 AND M209 THEN D210 := 0; M210 := FALSE; END_IF;    (* STOP: can nap lai *)
IF M108 AND (NOT M203) AND (NOT M323) THEN D210 := 9; END_IF;    (* dung do mat an toan / loi -> 9 *)
(* Nut STOP (M323): bo quy dao da nap / dang nap / dang chay -> 9 de PC bao loi ngay; nha yeu cau start *)
IF M323 THEN
    IF (D210 = 1) OR (D210 = 2) OR M210 THEN D210 := 9; END_IF;
    M210 := FALSE;
    M26 := FALSE;
    M46 := FALSE;
    M56 := FALSE;
    M66 := FALSE;
END_IF;
(* Reset loi: Cd.5 = 1 cho ca 4 truc. M118 (dang cho) ghi LAI moi chu ky den khi X loi truc tat *)
IF (M204 AND M209) OR M325 THEN D210 := 0; M210 := FALSE; END_IF;
IF M118 THEN
    U0A\G1502 := 1;
    U0A\G1602 := 1;
    U0A\G1702 := 1;
    U0A\G1802 := 1;
END_IF;
IF M118 AND (NOT M217) THEN D210 := 0; END_IF;    (* loi truc da het -> trang thai rong *)
(* Nho BUSY cua chu ky nay de bat canh xuong o chu ky sau (cuoi khoi) *)
M218 := M216;
