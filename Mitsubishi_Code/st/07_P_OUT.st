(* ===== 07_P_OUT: dau ra QD75: start va stop cua tung truc (moi Y chi mot noi ghi) =====
   SINH TU DONG boi gen_plc.py - dung sua tay. ===== *)

(* PLC READY (Y0A0) luon bat; thieu thi QD75 khong len READY (X0A0) va moi lenh deu bi chan *)
Y0A0 := SM400;
(* truc 1: start xong hoac loi -> nha yeu cau; Y start = yeu cau; Y stop = chot tay / chot quy dao / mat an toan khi dang BUSY *)
IF X0B0 OR X0A8 THEN M26 := FALSE; END_IF;
Y0B0 := M26;
Y0A4 := M21 OR M107 OR ((NOT M100) AND X0AC);
(* truc 2: start xong hoac loi -> nha yeu cau; Y start = yeu cau; Y stop = chot tay / chot quy dao / mat an toan khi dang BUSY *)
IF X0B1 OR X0A9 THEN M46 := FALSE; END_IF;
Y0B1 := M46;
Y0A5 := M41 OR M107 OR ((NOT M100) AND X0AD);
(* truc 3: start xong hoac loi -> nha yeu cau; Y start = yeu cau; Y stop = chot tay / chot quy dao / mat an toan khi dang BUSY *)
IF X0B2 OR X0AA THEN M56 := FALSE; END_IF;
Y0B2 := M56;
Y0A6 := M51 OR M107 OR ((NOT M100) AND X0AE);
(* truc 4: start xong hoac loi -> nha yeu cau; Y start = yeu cau; Y stop = chot tay / chot quy dao / mat an toan khi dang BUSY *)
IF X0B3 OR X0AB THEN M66 := FALSE; END_IF;
Y0B3 := M66;
Y0A7 := M61 OR M107 OR ((NOT M100) AND X0AF);
(* Chua lam (can bang gan chan X/Y that): servo-on, den thap, spindle BS52 *)
