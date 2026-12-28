(* ===== 08_P_SPINDLE: spindle: servo MR-J3-10B qua QD75MH4 (U02): quay JOG, dung, CAN GOC (INC chi chieu thuan), xoay N vong, siet ren theo torque, khoa lien dong cum ga =====
   SINH TU DONG boi gen_plc.py - dung sua tay. ===== *)

(* Truc spindle = Axis 1 cua QD75MH4 (U02). KHONG phai khop robot. Don vi lenh: 1 vong = 10000 don vi (Pr.2/Pr.3 phai dat de dung nhu vay) *)
(* D500 lenh, D501 so thu tu (PC ghi CUNG MOT lenh MC), D502 ack, D503 ket qua, D504 ly do tu choi, D505 trang thai, D506 sai so can, D507 goc *)
(* Lenh: 1 RUN_F (JOG thuan) 2 RUN_R (JOG nguoc) 3 STOP 4 ALIGN (ve goc luc giac, chi chieu thuan) 5 TURNS (xoay D512 don vi, boi nguyen cua 1 vong) 6 RESET 7 TIGHTEN (siet ren thuan toi khi cham gioi han torque D540 %, toi da D512 don vi) *)
D559 := 2;    (* phien ban chuong trinh: PC kiem truoc khi dung lenh 7 *)
(* Goc = Md.20 (32 bit = word cao, word thap) rut gon mod 10000 bang phep 16 bit tu CA HAI word (D534, D535 la bien tam). 10000 khong phai luy thua 2: 2^32 mod 10000 = 7296 nen khi Md.20 TRAN 32 bit goc nhay 7296 don vi (phat hien duoc sau TURNS: trang thai 9; khi JOG thi KHONG phat hien - xem docs/27 muc 1A.4) *)
IF SM402 THEN D502 := D501; END_IF;
(* Chep Md.26 (trang thai hoat dong truc: 21 = Servo OFF) sang D523 cho PC doc *)
D523 := U02\G809;
(* --- Goc hien tai D507 (0..9999), sai so co dau D506 = (goc mod chu ky) - goc luc giac, trong [-chu ky/2, chu ky/2] --- *)
D534 := U02\G801;
FOR D530 := 1 TO 4 DO
    IF D534 < 0 THEN D534 := D534 + 10000; END_IF;
END_FOR;
FOR D530 := 1 TO 4 DO
    IF D534 >= 10000 THEN D534 := D534 - 10000; END_IF;
END_FOR;
FOR D530 := 1 TO 16 DO
    D534 := D534 * 2;
    IF D534 >= 10000 THEN D534 := D534 - 10000; END_IF;
END_FOR;
D535 := U02\G800;
IF D535 < 0 THEN D535 := D535 + 5536; END_IF;
FOR D530 := 1 TO 4 DO
    IF D535 < 0 THEN D535 := D535 + 10000; END_IF;
END_FOR;
FOR D530 := 1 TO 4 DO
    IF D535 >= 10000 THEN D535 := D535 - 10000; END_IF;
END_FOR;
D531 := D534 + D535;
IF D531 >= 10000 THEN D531 := D531 - 10000; END_IF;
D507 := D531;
D532 := D531;
FOR D530 := 1 TO 7 DO
    IF (D532 >= D515) AND (D515 > 0) THEN D532 := D532 - D515; END_IF;
END_FOR;
D506 := D532 - D514;
IF D506 * 2 > D515 THEN D506 := D506 - D515; END_IF;
IF D506 * 2 < -D515 THEN D506 := D506 + D515; END_IF;
(* M463 = dang dung + can goc trong dung sai + servo ON (Md.26 khac 21 / 20; phanh luon nha nen servo OFF = truc khong duoc giu) + KHONG can ALIGN lai (M466 = 0): nhieu khoi khac (P_CMD) dung de khoa lien dong khi vao cum ga (D520 = 1) *)
M463 := (D505 = 0) AND (NOT X02C) AND X020 AND (D515 >= 1250) AND (D506 <= D516) AND (D506 >= -D516) AND ((U02\G809 <> 21) AND (U02\G809 <> 20)) AND (NOT M466);
(* Lenh moi = so thu tu khac ack *)
M450 := D501 <> D502;
IF M450 THEN D504 := 0; END_IF;
M452 := M450 AND (D500 = 1);    (* RUN_F = 1 *)
M453 := M450 AND (D500 = 2);    (* RUN_R = 2 *)
M454 := M450 AND (D500 = 3);    (* STOP = 3 *)
M455 := M450 AND (D500 = 4);    (* ALIGN = 4 *)
M456 := M450 AND (D500 = 5);    (* TURNS = 5 *)
M457 := M450 AND (D500 = 6);    (* RESET = 6 *)
M468 := M450 AND (D500 = 7);    (* TIGHTEN = 7 *)
IF M450 AND ((D500 > 7) OR (D500 < 1)) THEN D504 := 12; END_IF;    (* ma lenh la *)
(* Tu choi co ly do (thu tu = uu tien). STOP luon chap nhan *)
IF M452 THEN
    IF NOT M100 THEN D504 := 1;    (* mat an toan *)
    ELSIF M139 THEN D504 := 2;    (* co loi chot *)
    ELSIF M103 THEN D504 := 3;    (* mat heartbeat PC *)
    ELSIF NOT X020 THEN D504 := 4;    (* QD75MH4 chua READY *)
    ELSIF X028 OR (D505 = 9) THEN D504 := 5;    (* loi truc spindle *)
    ELSIF NOT ((U02\G809 <> 21) AND (U02\G809 <> 20)) THEN D504 := 15;    (* servo chua ON *)
    ELSIF M323 THEN D504 := 17;    (* nut STOP / con chot STOP *)
    ELSIF (D511 < 0) OR ((D511 = 0) AND (D510 = 0)) THEN D504 := 6;    (* toc do quay <= 0 *)
    ELSIF D520 = 1 THEN D504 := 14;    (* che do cum ga: khong quay tu do *)
    ELSIF ((D505 = 3) OR (D505 = 4)) THEN D504 := 8;    (* dang giam toc / can goc / xoay *)
    ELSIF D505 = 2 THEN D504 := 7;    (* doi chieu khi chua dung *)
    END_IF;
END_IF;
IF M453 THEN
    IF NOT M100 THEN D504 := 1;    (* mat an toan *)
    ELSIF M139 THEN D504 := 2;    (* co loi chot *)
    ELSIF M103 THEN D504 := 3;    (* mat heartbeat PC *)
    ELSIF NOT X020 THEN D504 := 4;    (* QD75MH4 chua READY *)
    ELSIF X028 OR (D505 = 9) THEN D504 := 5;    (* loi truc spindle *)
    ELSIF NOT ((U02\G809 <> 21) AND (U02\G809 <> 20)) THEN D504 := 15;    (* servo chua ON *)
    ELSIF M323 THEN D504 := 17;    (* nut STOP / con chot STOP *)
    ELSIF (D511 < 0) OR ((D511 = 0) AND (D510 = 0)) THEN D504 := 6;    (* toc do quay <= 0 *)
    ELSIF D520 = 1 THEN D504 := 14;    (* che do cum ga: khong quay tu do *)
    ELSIF ((D505 = 3) OR (D505 = 4)) THEN D504 := 8;    (* dang giam toc / can goc / xoay *)
    ELSIF D505 = 1 THEN D504 := 7;    (* doi chieu khi chua dung *)
    END_IF;
END_IF;
IF M455 THEN
    IF NOT M100 THEN D504 := 1;    (* mat an toan *)
    ELSIF M139 THEN D504 := 2;    (* co loi chot *)
    ELSIF M103 THEN D504 := 3;    (* mat heartbeat PC *)
    ELSIF NOT X020 THEN D504 := 4;    (* QD75MH4 chua READY *)
    ELSIF X028 OR (D505 = 9) THEN D504 := 5;    (* loi truc spindle *)
    ELSIF NOT ((U02\G809 <> 21) AND (U02\G809 <> 20)) THEN D504 := 15;    (* servo chua ON *)
    ELSIF M323 THEN D504 := 17;    (* nut STOP / con chot STOP *)
    ELSIF (D519 < 0) OR ((D519 = 0) AND (D518 = 0)) THEN D504 := 6;    (* toc do dinh vi <= 0 *)
    ELSIF ((D515 <> 10000) AND (D515 <> 5000) AND (D515 <> 2500) AND (D515 <> 1250)) OR (D514 < 0) OR (D514 >= D515) THEN D504 := 13;    (* chu ky / goc luc giac khong hop le *)
    ELSIF D210 = 2 THEN D504 := 9;    (* robot dang chay *)
    ELSIF (D505 = 1) OR (D505 = 2) THEN D504 := 11;    (* dang quay: STOP truoc *)
    ELSIF ((D505 = 3) OR (D505 = 4)) THEN D504 := 8;    (* dang xoay / can *)
    END_IF;
END_IF;
(* TURNS: quang duong (D512..D513, 32 bit) phai la BOI NGUYEN cua 1 vong => rut gon mod 10000 (ca hai word) phai bang 0 (nhu vay goc luc giac khong doi) *)
IF M456 THEN
    D534 := D513;
    FOR D530 := 1 TO 4 DO
        IF D534 < 0 THEN D534 := D534 + 10000; END_IF;
    END_FOR;
    FOR D530 := 1 TO 4 DO
        IF D534 >= 10000 THEN D534 := D534 - 10000; END_IF;
    END_FOR;
    FOR D530 := 1 TO 16 DO
        D534 := D534 * 2;
        IF D534 >= 10000 THEN D534 := D534 - 10000; END_IF;
    END_FOR;
    D535 := D512;
    IF D535 < 0 THEN D535 := D535 + 5536; END_IF;
    FOR D530 := 1 TO 4 DO
        IF D535 < 0 THEN D535 := D535 + 10000; END_IF;
    END_FOR;
    FOR D530 := 1 TO 4 DO
        IF D535 >= 10000 THEN D535 := D535 - 10000; END_IF;
    END_FOR;
    D531 := D534 + D535;
    IF D531 >= 10000 THEN D531 := D531 - 10000; END_IF;
END_IF;
IF M456 THEN
    IF NOT M100 THEN D504 := 1;    (* mat an toan *)
    ELSIF M139 THEN D504 := 2;    (* co loi chot *)
    ELSIF M103 THEN D504 := 3;    (* mat heartbeat PC *)
    ELSIF NOT X020 THEN D504 := 4;    (* QD75MH4 chua READY *)
    ELSIF X028 OR (D505 = 9) THEN D504 := 5;    (* loi truc spindle *)
    ELSIF NOT ((U02\G809 <> 21) AND (U02\G809 <> 20)) THEN D504 := 15;    (* servo chua ON *)
    ELSIF M323 THEN D504 := 17;    (* nut STOP / con chot STOP *)
    ELSIF (D519 < 0) OR ((D519 = 0) AND (D518 = 0)) THEN D504 := 6;    (* toc do dinh vi <= 0 *)
    ELSIF ((D512 = 0) AND (D513 = 0)) OR (D531 <> 0) THEN D504 := 10;    (* quang duong 0 hoac khong phai boi nguyen vong *)
    ELSIF D210 = 2 THEN D504 := 9;    (* robot dang chay *)
    ELSIF (D505 = 1) OR (D505 = 2) THEN D504 := 11;    (* dang quay: STOP truoc *)
    ELSIF ((D505 = 3) OR (D505 = 4)) THEN D504 := 8;    (* dang xoay / can *)
    END_IF;
END_IF;
IF M468 THEN
    IF NOT M100 THEN D504 := 1;    (* mat an toan *)
    ELSIF M139 THEN D504 := 2;    (* co loi chot *)
    ELSIF M103 THEN D504 := 3;    (* mat heartbeat PC *)
    ELSIF NOT X020 THEN D504 := 4;    (* QD75MH4 chua READY *)
    ELSIF X028 OR (D505 = 9) THEN D504 := 5;    (* loi truc spindle *)
    ELSIF NOT ((U02\G809 <> 21) AND (U02\G809 <> 20)) THEN D504 := 15;    (* servo chua ON *)
    ELSIF M323 THEN D504 := 17;    (* nut STOP / con chot STOP *)
    ELSIF (D519 < 0) OR ((D519 = 0) AND (D518 = 0)) THEN D504 := 6;    (* toc do dinh vi <= 0 *)
    ELSIF (D513 < 0) OR ((D512 = 0) AND (D513 = 0)) THEN D504 := 10;    (* quang duong toi da phai > 0 (chi siet chieu thuan) *)
    ELSIF (D540 < 1) OR (D540 > 100) OR (D541 < 1) OR (D541 > 5) OR (D542 < 0) OR (D542 > 833) THEN D504 := 16;    (* gioi han torque / thoi gian giu / goc noi khong hop le *)
    ELSIF D210 = 2 THEN D504 := 9;    (* robot dang chay *)
    ELSIF (D505 = 1) OR (D505 = 2) THEN D504 := 11;    (* dang quay: STOP truoc *)
    ELSIF ((D505 = 3) OR (D505 = 4)) THEN D504 := 8;    (* dang xoay / can *)
    END_IF;
END_IF;
M451 := M450 AND (D504 = 0);
IF M451 THEN D503 := 1;
ELSIF M450 THEN D503 := 9;    (* tu choi, ly do o D504 *)
END_IF;
(* RUN: JOG thuan (Y jog_f) / nguoc (Y jog_r), toc do Cd.17 = D510 (phai <= Pr.31). Doi toc do: STOP roi RUN lai (CHUA kiem Cd.17 co doi khi dang JOG) *)
IF M452 AND M451 THEN D505 := 1; END_IF;
IF M453 AND M451 THEN D505 := 2; END_IF;
IF (D505 = 1) OR (D505 = 2) THEN
    U02\G1518 := D510;
    U02\G1519 := D511;
END_IF;
(* Mat heartbeat PC (M103) khi dang quay JOG -> giam toc dung (PC treo thi mui khoan khong quay mai) *)
IF M103 AND ((D505 = 1) OR (D505 = 2)) THEN D505 := 3; END_IF;
(* Cd.101 = 0 (dung Pr.17) cho moi lan chay thuong; chi TIGHTEN dat gioi han rieng. Dinh torque D547 tinh lai tu moi lan chay *)
IF M451 AND (M452 OR M453 OR M455 OR M456) THEN U02\G1552 := 0; END_IF;
IF M451 AND (M452 OR M453 OR M455 OR M456 OR M468) THEN D547 := 0; END_IF;
D546 := U02\G856;
D549 := D546;
IF D549 < 0 THEN D549 := 0 - D549; END_IF;
IF X02C AND (D549 > D547) THEN D547 := D549; END_IF;
(* Ghi positioning data No.1 (INC 1 truc, ket thuc) roi yeu cau start. Moi lan can goc / xoay deu qua day *)
(* ALIGN: chi di CHIEU THUAN. e = sai so co dau: |e| <= dung sai thi coi nhu da can (khong di chuyen); e > dung sai: di (chu ky - e); e < -dung sai: di -e *)
IF M455 AND M451 AND ((D506 > D516) OR (D506 < -D516)) THEN
    IF D506 > D516 THEN D533 := D515 - D506; ELSE D533 := 0 - D506; END_IF;
    U02\G2000 := 16#0200;
    U02\G2004 := D518;
    U02\G2005 := D519;
    U02\G2006 := D533;
    U02\G2007 := 0;
    U02\G1500 := 1;
    M460 := TRUE;
    M458 := TRUE;
    D505 := 4;
    D522 := 0;
END_IF;
IF M456 AND M451 THEN
    U02\G2000 := 16#0200;
    U02\G2004 := D518;
    U02\G2005 := D519;
    U02\G2006 := D512;
    U02\G2007 := D513;
    U02\G1500 := 1;
    M460 := TRUE;
    M459 := TRUE;
    D505 := 4;
    D522 := 0;
END_IF;
(* TIGHTEN: INC thuan toi da D512..D513 voi torque gioi han D540 %. M466 := 1 ngay khi nhan: goc cuoi la bat ky nen M463 phai = 0 cho toi khi PC kiem so vong, ghi D514 = goc moi roi ALIGN *)
IF M468 AND M451 THEN
    U02\G2000 := 16#0200;
    U02\G2004 := D518;
    U02\G2005 := D519;
    U02\G2006 := D512;
    U02\G2007 := D513;
    U02\G1552 := D540;
    U02\G1500 := 1;
    M460 := TRUE;
    M466 := TRUE;
    D550 := U02\G850;
    D551 := U02\G851;
    D552 := U02\G850;
    D553 := U02\G851;
    D545 := 0;
    D544 := 0;
    D543 := 1;
    D505 := 4;
    D522 := 0;
END_IF;
(* STOP: JOG tat (giam toc theo Pr), dang INC thi chot Y stop. Xong khi BUSY tat -> trang thai 0 *)
IF M454 AND M451 THEN
    IF D505 = 4 THEN M461 := TRUE; END_IF;
    IF (D505 = 1) OR (D505 = 2) OR (D505 = 4) THEN D505 := 3; END_IF;
    M458 := FALSE;
    M459 := FALSE;
    M460 := FALSE;
END_IF;
IF (D505 = 3) AND (NOT X02C) AND (NOT M460) THEN D505 := 0; END_IF;
IF M461 AND (NOT X02C) AND (NOT M454) THEN M461 := FALSE; END_IF;
(* M466 = can ALIGN lai: bat khi servo OFF / chua ON (goc Md.20 co the khong con dang tin: truc khong duoc giu, phanh luon nha); chi tat khi mot lenh ALIGN da xong co servo ON (dang trong dung sai thi tat ngay luc chap nhan lenh) *)
IF M455 AND M451 AND ((U02\G809 <> 21) AND (U02\G809 <> 20)) AND (D506 <= D516) AND (D506 >= -D516) THEN M466 := FALSE; END_IF;
IF (D505 = 4) AND M462 AND (NOT X02C) AND (NOT M460) AND M458 AND ((U02\G809 <> 21) AND (U02\G809 <> 20)) AND (D506 <= D516) AND (D506 >= -D516) THEN M466 := FALSE; END_IF;
IF NOT ((U02\G809 <> 21) AND (U02\G809 <> 20)) THEN M466 := TRUE; END_IF;
(* Hoan thanh can goc / xoay: BUSY roi xuong. Kiem lai goc: ngoai dung sai -> trang thai 9 (mat dong bo / truot). Khong ap dung khi dang TIGHTEN (pha D543 khac 0) *)
IF (D505 = 4) AND (D543 = 0) AND M462 AND (NOT X02C) AND (NOT M460) THEN
    M458 := FALSE;
    M459 := FALSE;
    IF (D506 > D516) OR (D506 < -D516) THEN D505 := 9; ELSE D505 := 0; END_IF;
END_IF;
(* TIGHTEN, moi lan quet chi doi 1 pha. Do lech = goc lenh D507 - goc that (Md.101), rut gon trong nua vong (dung ngay khi >= 1500 don vi nen khong bao gio qua nua vong) *)
IF (D505 = 4) AND (D543 > 0) THEN
    D534 := U02\G851;
    FOR D530 := 1 TO 4 DO
        IF D534 < 0 THEN D534 := D534 + 10000; END_IF;
    END_FOR;
    FOR D530 := 1 TO 4 DO
        IF D534 >= 10000 THEN D534 := D534 - 10000; END_IF;
    END_FOR;
    FOR D530 := 1 TO 16 DO
        D534 := D534 * 2;
        IF D534 >= 10000 THEN D534 := D534 - 10000; END_IF;
    END_FOR;
    D535 := U02\G850;
    IF D535 < 0 THEN D535 := D535 + 5536; END_IF;
    FOR D530 := 1 TO 4 DO
        IF D535 < 0 THEN D535 := D535 + 10000; END_IF;
    END_FOR;
    FOR D530 := 1 TO 4 DO
        IF D535 >= 10000 THEN D535 := D535 - 10000; END_IF;
    END_FOR;
    D555 := D534 + D535;
    IF D555 >= 10000 THEN D555 := D555 - 10000; END_IF;
    D548 := D507 - D555;
    IF D548 > 5000 THEN D548 := D548 - 10000; END_IF;
    IF D548 < -5000 THEN D548 := D548 + 10000; END_IF;
    (* Md.108 word 2 (G877): b13 = torque limit, b12 = in-position; tach bit bang phep tru 16 bit, bo b15 / b14 truoc *)
    D549 := U02\G877;
    IF D549 < 0 THEN D549 := D549 + 32767; D549 := D549 + 1; END_IF;
    IF D549 >= 16384 THEN D549 := D549 - 16384; END_IF;
    M469 := D549 >= 8192;
    IF D549 >= 8192 THEN D549 := D549 - 8192; END_IF;
    M470 := D549 >= 4096;
    IF D543 = 1 THEN    (* dang siet: cham = bit torque limit + truc dung, giu D541 x 0,1 s; hoac lech qua lon *)
        IF M469 AND (U02\G854 < 50) AND (U02\G854 > -50) THEN
            IF M219 THEN D544 := D544 + 1; END_IF;
        ELSE
            D544 := 0;
        END_IF;
        IF X02C AND (NOT M460) AND ((D544 >= D541) OR (D548 >= 1500)) THEN
            M461 := TRUE;
            D545 := 1;
            D543 := 2;
        ELSIF M462 AND (NOT X02C) AND (NOT M460) THEN
            D545 := 2;
            D544 := 0;
            D543 := 4;
        END_IF;
    ELSIF D543 = 2 THEN    (* da dung: lui lenh = do lech + goc noi (het luc ep, khong lam long ren neu goc noi < do ro luc giac) *)
        IF (NOT X02C) AND (NOT M461) AND (NOT X030) THEN
            D533 := 0 - D548 - D542;
            D544 := 0;
            IF D533 < 0 THEN
            U02\G2000 := 16#0200;
            U02\G2004 := D518;
            U02\G2005 := D519;
            U02\G2006 := D533;
            U02\G2007 := -1;
                U02\G1500 := 1;
                M460 := TRUE;
                D543 := 3;
            ELSE
                D543 := 4;
            END_IF;
        END_IF;
    ELSIF D543 = 3 THEN
        IF M462 AND (NOT X02C) AND (NOT M460) THEN D543 := 4; END_IF;
    ELSIF D543 = 4 THEN    (* cho truc that bam kip (in-position, het lech, het cham torque) roi moi bao xong *)
        IF M470 AND (NOT M469) AND (D548 <= D516) AND (D548 >= -D516) THEN
            D554 := D507;
            U02\G1552 := 0;
            D543 := 0;
            D505 := 0;
        ELSE
            IF M219 THEN D544 := D544 + 1; END_IF;
            IF D544 >= 20 THEN
                IF D545 = 2 THEN
                    D545 := 1;    (* cham dung luc het quang duong *)
                    D543 := 2;
                ELSE
                    D545 := 3;
                    D543 := 0;
                    D505 := 9;
                END_IF;
            END_IF;
        END_IF;
    END_IF;
    D552 := U02\G850;
    D553 := U02\G851;
END_IF;
(* Qua thoi gian (D521 x 0,1 s), mat an toan, mat servo khi dang quay / can: dung ngay + trang thai 9 (can RESET) *)
IF (D505 = 4) AND (D521 > 0) THEN
    IF M219 AND (D522 < 32000) THEN D522 := D522 + 1; END_IF;
ELSE
    D522 := 0;
END_IF;
M465 := (D505 = 4) AND (D521 > 0) AND (D522 >= D521);
IF (M465 OR (NOT M100) OR ((NOT ((U02\G809 <> 21) AND (U02\G809 <> 20))) AND ((D505 = 1) OR (D505 = 2) OR (D505 = 4)))) AND (D505 <> 0) AND (D505 <> 9) THEN
    D505 := 9;
    M461 := TRUE;
    M458 := FALSE;
    M459 := FALSE;
    M460 := FALSE;
END_IF;
(* Nut STOP: dang JOG -> giam toc dung; dang can goc / xoay / siet -> 9 (KHONG ve 0: PC hieu 0 la da xoay xong) *)
IF M323 THEN
    IF (D505 = 1) OR (D505 = 2) THEN D505 := 3; END_IF;
    IF D505 = 4 THEN D505 := 9; END_IF;
    M458 := FALSE;
    M459 := FALSE;
    M460 := FALSE;
END_IF;
IF X028 AND (D505 <> 9) THEN D505 := 9; M458 := FALSE; M459 := FALSE; END_IF;
IF M461 AND (NOT X02C) AND (NOT M454) THEN M461 := FALSE; END_IF;
(* STOP / loi / mat an toan / qua thoi gian khi dang TIGHTEN: bo pha, KHONG tu lui *)
IF D505 <> 4 THEN D543 := 0; END_IF;
(* RESET (lenh PC, hoac nut RESET khi dang loi): Cd.5 = 1 den khi X loi tat, roi trang thai 0 *)
IF (M457 AND M451) OR (M325 AND (D505 = 9)) THEN M464 := TRUE; END_IF;
IF M464 THEN
    IF X028 THEN
        U02\G1502 := 1;
    ELSE
        U02\G1502 := 0;
        D505 := 0;
        M464 := FALSE;
    END_IF;
END_IF;
(* Ack CUOI CUNG: PC thay ack thi D503 / D504 da dung *)
IF M450 THEN D502 := D501; END_IF;
(* Dau ra QD75MH4 (khoi nay so huu moi Y cua U02): PLC READY, Servo ON, start, stop, JOG *)
Y020 := SM400;
(* Servo ON (so tay QD75MH: Y1 = All axis servo ON; Cd.100 = 0 la Servo ON, 1 la Servo OFF, chi co hieu luc khi Y1 ON). Bat khi an toan + khong loi chot + QD75MH4 READY. Mat an toan / loi chot -> Y1 tat -> servo OFF (dung bang phanh dong). Servo ON chua thu tren may *)
U02\G1551 := 0;
Y021 := M100 AND (NOT M139) AND X020;
IF X030 OR X028 THEN M460 := FALSE; END_IF;
Y030 := M460;
Y024 := M461 OR M323 OR ((NOT M100) AND X02C);
Y028 := (D505 = 1) AND M100 AND X020 AND (NOT X028) AND ((U02\G809 <> 21) AND (U02\G809 <> 20));    (* JOG thuan *)
Y029 := (D505 = 2) AND M100 AND X020 AND (NOT X028) AND ((U02\G809 <> 21) AND (U02\G809 <> 20));    (* JOG nguoc *)
M462 := X02C;
