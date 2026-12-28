(* ===== 03_P_CMD: giao thuc lenh PC -> PLC (D320..D324): giai ma, kiem tra, tu choi co ly do, ack =====
   SINH TU DONG boi gen_plc.py - dung sua tay. ===== *)

(* Lan quet dau sau RUN: bo qua lenh cu con trong D321 (khong tu chay lai) *)
IF SM402 THEN D322 := D321; END_IF;
(* Co lenh moi = so thu tu khac ack. Cac bit M20x gan KHONG dieu kien (nhu cuon OUT), khong dat trong IF *)
M200 := D321 <> D322;
IF M200 THEN D324 := 0; END_IF;
M201 := M200 AND (D320 = 1);    (* LOAD = 1 *)
M202 := M200 AND (D320 = 2);    (* RUN = 2 *)
M203 := M200 AND (D320 = 3);    (* STOP = 3 *)
M204 := M200 AND (D320 = 4);    (* RESET = 4 *)
M205 := M200 AND (D320 = 5);    (* CONFIRM = 5 *)
IF M200 AND ((D320 > 5) OR (D320 < 1)) THEN D324 := 13; END_IF;    (* ma lenh la *)
(* Moi lenh: ly do dau tien dung thi ghi, cac ly do sau bi bo qua (ELSIF) - THU TU = UU TIEN *)
IF M201 THEN
    IF NOT M100 THEN D324 := 1;    (* mat an toan phan cung *)
    ELSIF M139 THEN D324 := 2;    (* dang co loi chot *)
    ELSIF M323 THEN D324 := 15;    (* nut STOP / con chot STOP *)
    ELSIF D210 = 2 THEN D324 := 4;    (* quy dao dang chay *)
    ELSIF M210 THEN D324 := 12;    (* dang nap quy dao *)
    ELSIF M216 THEN D324 := 5;    (* QD75 dang BUSY *)
    ELSIF (D300 <= 0) OR (D300 > 590) THEN D324 := 6;    (* so doan D300 ngoai 1..590 *)
    ELSIF (D327 < 1) OR (D327 > 4) THEN D324 := 7;    (* truc chuan D327 ngoai 1..4 *)
    END_IF;
END_IF;
IF M202 THEN
    IF NOT M100 THEN D324 := 1;    (* mat an toan phan cung *)
    ELSIF M139 THEN D324 := 2;    (* dang co loi chot *)
    ELSIF M323 THEN D324 := 15;    (* nut STOP / con chot STOP *)
    ELSIF M103 THEN D324 := 3;    (* mat heartbeat PC *)
    ELSIF M210 THEN D324 := 12;    (* dang nap quy dao *)
    ELSIF D210 <> 1 THEN D324 := 8;    (* chua nap quy dao *)
    ELSIF NOT M104 THEN D324 := 9;    (* chua xac nhan goc *)
    ELSIF NOT M230 THEN D324 := 11;    (* vi tri hien tai lech vi tri mong doi *)
    ELSIF M216 THEN D324 := 5;    (* QD75 dang BUSY *)
    ELSIF M217 THEN D324 := 10;    (* co loi truc QD75 *)
    ELSIF (D520 = 1) AND (NOT M463) THEN D324 := 14;    (* che do cum ga: spindle chua dung / chua can goc *)
    END_IF;
END_IF;
IF M205 THEN
    IF NOT M100 THEN D324 := 1;    (* mat an toan phan cung *)
    ELSIF M323 THEN D324 := 15;    (* nut STOP / con chot STOP *)
    ELSIF D210 = 2 THEN D324 := 4;    (* quy dao dang chay *)
    ELSIF NOT M230 THEN D324 := 11;    (* vi tri hien tai lech vi tri mong doi *)
    END_IF;
END_IF;
IF M204 THEN
    IF D210 = 2 THEN D324 := 4;    (* khong RESET khi dang chay (STOP truoc) *)
    END_IF;
END_IF;
(* STOP luon duoc chap nhan. Chap nhan = khong co ly do tu choi *)
M209 := M200 AND (D324 = 0);
IF M209 THEN D323 := 1;
ELSIF M200 THEN D323 := 9;    (* tu choi, ly do o D324 *)
END_IF;
(* Mat an toan -> mat xac nhan goc; CONFIRM duoc chap nhan -> da xac nhan goc *)
IF NOT M100 THEN M104 := FALSE; END_IF;
IF M205 AND M209 THEN M104 := TRUE; END_IF;
(* Ack CUOI CUNG: PC thay ack thi D323/D324 da dung *)
IF M200 THEN D322 := D321; END_IF;
