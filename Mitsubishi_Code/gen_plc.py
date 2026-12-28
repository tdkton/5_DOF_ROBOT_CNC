"""Sinh chuong trinh PLC V2 (dang List / mnemonic cho GX Works2) -> Mitsubishi_Code/ladder/.

    python gen_plc.py              # sinh 7 file chuong trinh + ban chu thich, chay lint
    python il_test.py              # kiem chung logic bang bo gia lap List (khong can PLC)

Moi KHOI la mot chuong trinh (program file) rieng, thu tu quet co dinh:
    01_P_IN -> 02_P_SAFE -> 03_P_CMD -> 04_P_TRAJ -> 05_P_MANUAL -> 06_P_FAULT -> 07_P_OUT
Thiet bi lay het tu Shared/qd75_defs.py (mot nguon duy nhat). KHONG ghi vao .gxw.

ladder/*.txt          : file DAN VAO GX Works2 (khong co chu thich, chi lenh)
ladder/chu_thich/*.txt: cung noi dung, co chu thich de DOC
"""
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "Shared"))             # qd75_defs.py
sys.path.insert(0, str(HERE.parent / "PLC_Simulation"))      # il_sim / st_sim (lint)
import qd75_defs as d                                    # noqa: E402

OUT = HERE / "ladder"
AX = (1, 2, 3, 4)
KHOP = {1: "J2", 2: "J1", 3: "J4", 4: "J3"}
S = {n: d.sig(n) for n in AX}
B = {n: d.buf(n) for n in AX}
V = {n: d.dev(n) for n in AX}
G = d.G


def ins(op, *a):
    return (f"{op:<8}" + "  ".join(str(x) for x in a)).rstrip()


class Blk:
    def __init__(self, name, title):
        self.name, self.title, self.lines = name, title, []

    def c(self, text=""):                     # dong chu thich rieng
        self.lines.append(("c", text, ""))

    def i(self, text, note=""):
        self.lines.append(("i", text, note))

    def r(self, *instr, note=""):             # mot ruc (rung): nhieu lenh, ghi chu o lenh dau
        for k, t in enumerate(instr):
            self.i(t, note if k == 0 else "")
        self.lines.append(("c", "", ""))

    def paste(self):
        return "\n".join(t for k, t, _ in self.lines if k == "i") + "\n"

    def doc(self):
        w = max([len(t) for k, t, _ in self.lines if k == "i"] + [30]) + 2
        o = [f";===== {self.name}: {self.title} =====", ";  SINH TU DONG boi gen_plc.py - dung sua tay."]
        for k, t, n in self.lines:
            o.append(f"; {t}" if k == "c" and t else "" if k == "c" else (f"{t:<{w}}; {n}" if n else t))
        return "\n".join(o) + "\n"


def any_of(op_first, op_next, devs):
    return [ins(op_first, devs[0])] + [ins(op_next, x) for x in devs[1:]]


# ============================================================ 01 P_IN ====
def p_in():
    b = Blk("01_P_IN", "chep trang thai QD75 sang D, co tong hop, doi dau vao that -> bit alias")
    b.c("Trang thai tung truc (PC/HMI doc D, khong doc truc tiep bo nho dem)")
    for n in AX:
        v, bb = V[n], B[n]
        b.r(ins("LD", "SM400"),
            ins("DMOV", G(bb["md20_pos"]), v["d_pos"]), ins("DMOV", G(bb["md22_vel"]), v["d_vel"]),
            ins("MOV", G(bb["md24_warn"]), v["d_warn"]), ins("MOV", G(bb["md23_err"]), v["d_err"]),
            note=f"truc {n} ({KHOP[n]}): Md.20 vi tri, Md.22 van toc, Md.24 canh bao, Md.23 ma loi")
    b.c("Quy dao: PC doc D210..D227 trong 1 lenh. D211 = Md.44 (CHUA KIEM CHUNG dia chi), D212..215 ma loi truc 1..4, D220.. vi tri")
    b.r(ins("LD", "SM400"), ins("MOV", G(835), "D211"),
        *[ins("MOV", G(B[n]["md23_err"]), f"D{211 + n}") for n in AX],
        *[ins("DMOV", G(B[n]["md20_pos"]), f"D{218 + 2 * n}") for n in AX], note="mirror cho PC")
    b.c("Tong hop")
    b.r(*any_of("LD", "OR", [S[n]["busy"] for n in AX]), ins("OUT", f"M{d.M_ANYBUSY}"), note="co truc nao BUSY")
    b.r(*any_of("LD", "OR", [S[n]["err"] for n in AX]), ins("OUT", f"M{d.M_ANYERR}"), note="co truc nao loi")
    b.c("Dau vao an toan that -> bit alias. CHUA GAN: dien IO_MAP trong qd75_defs.py roi sinh lai; khi chua gan thi M110..M115")
    b.c("la bit thuong, ban tu ep ON/OFF bang Device Test de chay thu (CHI luc thu tren ban, khong co nguoi / co khi).")
    tbl = [("estop_ok", f"M{d.M_IN_ESTOP}", "E-stop OK = 1"), ("door_closed", f"M{d.M_IN_DOOR}", "cua dong = 1")]
    tbl += [(f"alarm_{n}", f"M{d.M_IN_ALARM[n]}", f"alarm driver truc {n} = 1") for n in AX]
    for key, m, note in tbl:
        x = d.IO_MAP[key]
        if x:
            b.r(ins("LD", x), ins("OUT", m), note=note)
        else:
            b.c(f"{m}: {note}  <- CHUA GAN dau vao ({key})")
    if all(d.IO_MAP.values()):
        b.r(ins("LD", "SM400"), ins("OUT", f"M{d.M_IO_OK}"), note="da gan du dau vao an toan")
    else:
        b.c(f"M{d.M_IO_OK} (da gan du dau vao) KHONG duoc ladder bat: khi thu tren ban, ep ON bang Device Test")
    return b


# =========================================================== 02 P_SAFE ====
def p_safe():
    b = Blk("02_P_SAFE", "an toan phan cung (M100), heartbeat PC, cho phep tay / tu dong, kiem tra vi tri")
    b.c("Heartbeat: D330 do PC tang; 1 s khong doi -> M103 (mat heartbeat)")
    b.r(ins("LD<>", f"D{d.D_HB}", f"D{d.D_HBCOPY}"), ins("OUT", f"M{d.M_HBCHG}"), note="D330 vua doi")
    b.r(ins("LD", f"M{d.M_HBCHG}"), ins("MOV", f"D{d.D_HB}", f"D{d.D_HBCOPY}"))
    b.r(ins("LDI", f"M{d.M_HBCHG}"), ins("OUT", f"T{d.T_HB}", "K10"), note="dem 1 s khong doi")
    b.r(ins("LD", f"T{d.T_HB}"), ins("OUT", f"M{d.M_HBLOST}"))
    b.c("M100 an toan phan cung. OUT (khong SET): mat dieu kien la mat ngay")
    b.r(ins("LD", f"M{d.M_IO_OK}"), ins("AND", f"M{d.M_IN_ESTOP}"), ins("AND", f"M{d.M_IN_DOOR}"),
        *[ins("ANI", f"M{d.M_IN_ALARM[n]}") for n in AX], ins("AND", S[1]["ready"]), ins("OUT", f"M{d.M_SAFE}"),
        note="gan du dau vao + E-stop OK + cua dong + khong alarm + QD75 READY")
    b.r(ins("LD", f"M{d.M_SAFE}"), ins("ANI", f"M{d.M_F_ANY}"), ins("OUT", f"M{d.M_MANUAL}"), note="cho phep chay tay")
    b.r(ins("LD", f"M{d.M_MANUAL}"), ins("ANI", f"M{d.M_HBLOST}"), ins("OUT", f"M{d.M_AUTO}"), note="cho phep chay tu dong (can heartbeat)")
    b.c("Vi tri hien tai (D220..) so voi vi tri mong doi D340.. +- dung sai D348 (32 bit, theo truc QD75)")
    for n in AX:
        e, hi, lo = d.D_POSEXP + 2 * (n - 1), d.D_LIM + 4 * (n - 1), d.D_LIM + 4 * (n - 1) + 2
        p = 218 + 2 * n
        b.r(ins("LD", "SM400"), ins("D+", f"D{e}", f"D{d.D_POSTOL}", f"D{hi}"), ins("D-", f"D{e}", f"D{d.D_POSTOL}", f"D{lo}"))
        b.r(ins("LDD<=", f"D{p}", f"D{hi}"), ins("ANDD>=", f"D{p}", f"D{lo}"), ins("OUT", f"M{d.M_POSAX[n]}"),
            note=f"truc {n} dung vi tri")
    b.r(*any_of("LD", "AND", [f"M{d.M_POSAX[n]}" for n in AX]), ins("OUT", f"M{d.M_POSOK}"), note="ca 4 truc dung vi tri")
    return b


# ============================================================ 03 P_CMD ====
def p_cmd():
    b = Blk("03_P_CMD", "giao thuc lenh PC -> PLC (D320..D324): giai ma, kiem tra, tu choi co ly do, ack")
    C, W, A = d.M_C, d.D_WHY, f"M{d.M_ACC}"
    b.c("Lan quet dau sau RUN: bo qua lenh cu con trong D321 (khong tu chay lai)")
    b.r(ins("LD", "SM402"), ins("MOV", f"D{d.D_SEQ}", f"D{d.D_ACK}"))
    b.r(ins("LD<>", f"D{d.D_SEQ}", f"D{d.D_ACK}"), ins("OUT", f"M{d.M_PEND}"), note="co lenh moi (so thu tu khac ack)")
    b.r(ins("LD", f"M{d.M_PEND}"), ins("MOV", "K0", f"D{d.D_WHY}"), note="xoa ly do")
    for k, code in d.CMD.items():
        b.r(ins("LD", f"M{d.M_PEND}"), ins("AND=", f"D{d.D_CMD}", f"K{code}"), ins("OUT", f"M{C[k]}"), note=f"lenh {k} = {code}")
    b.r(ins("LD", f"M{d.M_PEND}"), ins("AND>", f"D{d.D_CMD}", "K5"), ins("MOV", "K13", f"D{W}"), note="ma lenh la")
    b.r(ins("LD", f"M{d.M_PEND}"), ins("AND<", f"D{d.D_CMD}", "K1"), ins("MOV", "K13", f"D{W}"))

    def chk(cmd, why, *cond):
        b.r(ins("LD", f"M{C[cmd]}"), ins("AND=", f"D{W}", "K0"), *cond, ins("MOV", f"K{why}", f"D{W}"),
            note=f"{cmd}: ly do {why} - {d.WHY[why].split('(')[0].strip()}")

    b.c("--- LOAD: nap quy dao (chi doi bo nho dem, khong chuyen dong) ---")
    chk("LOAD", 1, ins("ANI", f"M{d.M_SAFE}"))
    chk("LOAD", 2, ins("AND", f"M{d.M_F_ANY}"))
    chk("LOAD", 4, ins("AND=", f"D{d.D_STATUS[1:]}", "K2"))
    chk("LOAD", 12, ins("AND", f"M{d.M_LOADING}"))
    chk("LOAD", 5, ins("AND", f"M{d.M_ANYBUSY}"))
    chk("LOAD", 6, ins("AND<=", d.D_COUNT, "K0"))
    chk("LOAD", 6, ins("AND>", d.D_COUNT, f"K{d.MAX_SEG}"))
    chk("LOAD", 7, ins("AND<", f"D{d.D_REFAX}", "K1"))
    chk("LOAD", 7, ins("AND>", f"D{d.D_REFAX}", "K4"))
    b.c("--- RUN: chay quy dao da nap (can an toan + heartbeat + da xac nhan goc + dung vi tri dau) ---")
    chk("RUN", 1, ins("ANI", f"M{d.M_SAFE}"))
    chk("RUN", 2, ins("AND", f"M{d.M_F_ANY}"))
    chk("RUN", 3, ins("AND", f"M{d.M_HBLOST}"))
    chk("RUN", 12, ins("AND", f"M{d.M_LOADING}"))
    chk("RUN", 8, ins("AND<>", f"D{d.D_STATUS[1:]}", "K1"))
    chk("RUN", 9, ins("ANI", f"M{d.M_HOMED}"))
    chk("RUN", 11, ins("ANI", f"M{d.M_POSOK}"))
    chk("RUN", 5, ins("AND", f"M{d.M_ANYBUSY}"))
    chk("RUN", 10, ins("AND", f"M{d.M_ANYERR}"))
    b.c("--- CONFIRM: xac nhan goc (robot dang o vi tri D340..D347 +- D348) ---")
    chk("CONFIRM", 1, ins("ANI", f"M{d.M_SAFE}"))
    chk("CONFIRM", 4, ins("AND=", f"D{d.D_STATUS[1:]}", "K2"))
    chk("CONFIRM", 11, ins("ANI", f"M{d.M_POSOK}"))
    b.c("--- RESET: khong khi dang chay (dung STOP truoc); STOP: luon duoc chap nhan ---")
    chk("RESET", 4, ins("AND=", f"D{d.D_STATUS[1:]}", "K2"))
    b.r(ins("LD", f"M{d.M_PEND}"), ins("AND=", f"D{W}", "K0"), ins("OUT", A), note="chap nhan")
    b.r(ins("LD", A), ins("MOV", f"K{d.RES_OK}", f"D{d.D_RES}"))
    b.r(ins("LD", f"M{d.M_PEND}"), ins("ANI", A), ins("MOV", f"K{d.RES_REJECT}", f"D{d.D_RES}"), note="tu choi, ly do o D324")
    b.r(ins("LDI", f"M{d.M_SAFE}"), ins("RST", f"M{d.M_HOMED}"), note="mat an toan -> mat xac nhan goc")
    b.r(ins("LD", f"M{C['CONFIRM']}"), ins("AND", A), ins("SET", f"M{d.M_HOMED}"), note="xac nhan goc")
    b.r(ins("LD", f"M{d.M_PEND}"), ins("MOV", f"D{d.D_SEQ}", f"D{d.D_ACK}"), note="ack CUOI CUNG (PC thay ack la D323/D324 da dung)")
    return b


# =========================================================== 04 P_TRAJ ====
def p_traj():
    b = Blk("04_P_TRAJ", "quy dao 4 truc: nap tung mieng, chay, dung, xong, loi, qua thoi gian (D210 = trang thai)")
    D210 = d.D_STATUS
    C, A = d.M_C, f"M{d.M_ACC}"
    b.c("D210: 0 rong, 1 da nap, 2 dang chay, 3 xong, 9 loi. Chi khoi nay ghi D210.")
    b.r(ins("LD", f"M{C['LOAD']}"), ins("AND", A), ins("MOV", "K0", D210), ins("MOV", "K0", f"D{d.D_LOADED}"),
        ins("SET", f"M{d.M_LOADING}"), note="LOAD chap nhan: bat dau chep tung mieng")
    b.r(ins("LD", f"M{d.M_LOADING}"), ins("CALL", "P10"), note="chep toi da %d doan / chu ky quet" % d.CHUNK)
    for n in AX:
        b.r(ins("LD", f"M{C['RUN']}"), ins("AND", A), ins("AND=", f"D{d.D_REFAX}", f"K{n}"),
            ins("MOV", "K1", G(B[n]["cd3_start_no"])), ins("SET", d.m_req(n)), ins("MOV", "K2", D210),
            note=f"RUN: start truc chuan = truc {n} (Cd.3 = 1)")
    b.c("Xong: BUSY (bat ky truc) tat luc dang chay, khong loi -> 3. Loi bat ky truc -> 9")
    b.r(ins("LDF", f"M{d.M_ANYBUSY}"), ins("AND=", D210, "K2"), ins("ANI", f"M{d.M_ANYERR}"), ins("MOV", "K3", D210))
    b.r(ins("LD", f"M{d.M_ANYERR}"), ins("MOV", "K9", D210))
    b.c("Dung: lenh STOP, hoac mat an toan / co loi chot khi dang chay")
    b.r(ins("LD", f"M{C['STOP']}"), ins("LDI", f"M{d.M_SAFE}"), ins("OR", f"M{d.M_F_ANY}"), ins("AND=", D210, "K2"),
        ins("ORB"), ins("OUT", f"M{d.M_STOPREQ}"), note="yeu cau dung (1 chu ky)")
    b.r(ins("LD", f"M{d.M_STOPREQ}"), ins("SET", f"M{d.M_STOPL}"), note="chot dung 4 truc (P_OUT dua ra Y stop)")
    b.r(ins("LD", f"M{d.M_STOPL}"), ins("ANI", f"M{d.M_STOPREQ}"), ins("ANI", f"M{d.M_ANYBUSY}"), ins("RST", f"M{d.M_STOPL}"),
        note="nha khi het BUSY")
    b.r(ins("LD", f"M{C['STOP']}"), ins("AND", A), ins("MOV", "K0", D210), ins("RST", f"M{d.M_LOADING}"), note="STOP: can nap lai")
    b.r(ins("LD", f"M{d.M_STOPREQ}"), ins("ANI", f"M{C['STOP']}"), ins("MOV", "K9", D210), note="dung do mat an toan / loi -> 9")
    b.c("Reset loi: Cd.5 = 1 cho ca 4 truc, xoa trang thai")
    b.r(ins("LD", f"M{C['RESET']}"), ins("AND", A), ins("MOV", "K0", D210), ins("RST", f"M{d.M_LOADING}"))
    b.r(ins("LD", f"M{d.M_RSTPEND}"), *[ins("MOV", "K1", G(B[n]["cd5_err_reset"])) for n in AX],
        note="RESET dang cho: ghi Cd.5 = 1 LAI moi chu ky den khi X loi truc tat (X loi doc o dau chu ky nen 1 xung la khong du)")
    b.r(ins("LD", f"M{d.M_RSTPEND}"), ins("ANI", f"M{d.M_ANYERR}"), ins("MOV", "K0", D210), note="loi truc da het -> trang thai rong")
    b.c("Qua thoi gian: D328 (0.1 s) > 0, dang chay qua thoi gian nay -> T11 (P_FAULT chot loi, dung truc)")
    b.r(ins("LD=", D210, "K2"), ins("AND>", f"D{d.D_TMO}", "K0"), ins("OUT", f"T{d.T_RUN}", f"D{d.D_TMO}"))
    b.r(ins("LD", f"T{d.T_RUN}"), ins("AND=", D210, "K2"), ins("OUT", f"M{d.M_STOPREQ + 1}"), note="M109 = qua thoi gian dang chay")
    b.r(ins("FEND"))
    b.c(f"P10: chep toi da {d.CHUNK} doan tu D{d.D_STAGE}+16k vao positioning data No.k+1; goi lai moi chu ky den het N")
    b.c("Z0 = 16 * doan da chep (bang tam), Z1 = 10 * doan da chep (No.), Z2 = Z1 + 6000 * (truc chuan - 1)")
    b.c("Truc chuan nhan identifier + toc do (BMOV 6 word); ca 4 truc nhan dia chi dich")
    b.i("P10")
    b.r(ins("LD", "SM400"), ins("-", d.D_COUNT, f"D{d.D_LOADED}", f"D{d.D_NCH}"), note="con lai")
    b.r(ins("LD>", f"D{d.D_NCH}", f"K{d.CHUNK}"), ins("MOV", f"K{d.CHUNK}", f"D{d.D_NCH}"))
    b.r(ins("LD", "SM400"), ins("*", f"D{d.D_LOADED}", "K16", f"D{d.D_TMP}"), ins("MOV", f"D{d.D_TMP}", "Z0"))
    b.r(ins("LD", "SM400"), ins("*", f"D{d.D_LOADED}", "K10", f"D{d.D_TMP}"), ins("MOV", f"D{d.D_TMP}", "Z1"), ins("MOV", "Z1", "Z2"))
    for n in AX:
        b.r(ins("LD=", f"D{d.D_REFAX}", f"K{n}"), ins("+", f"K{6000 * (n - 1)}", "Z2"))
    base = d.data_addr(1, 1)
    b.r(ins("LD", "SM400"), ins("FOR", f"D{d.D_NCH}"))
    b.r(ins("LD", "SM400"), ins("BMOV", f"D{d.D_STAGE}Z0", f"{G(base)}Z2", "K6"),
        *[ins("DMOV", f"D{d.D_STAGE + 6 + 2 * (n - 1)}Z0", f"{G(d.data_addr(n, 1) + d.OFF_ADDR)}Z1") for n in AX],
        ins("+", "K16", "Z0"), ins("+", "K10", "Z1"), ins("+", "K10", "Z2"))
    b.r(ins("NEXT"))
    b.r(ins("LD", "SM400"), ins("+", f"D{d.D_LOADED}", f"D{d.D_NCH}", f"D{d.D_LOADED}"))
    b.r(ins("LD>=", f"D{d.D_LOADED}", d.D_COUNT), ins("MOV", "K1", D210), ins("RST", f"M{d.M_LOADING}"), note="het: D210 = 1")
    b.r(ins("RET"))
    return b


# ========================================================= 05 P_MANUAL ====
def p_manual(axes=AX):
    b = Blk("05_P_MANUAL", "chay tay 1 truc: ABS (positioning data No.600), dung, reset loi, JOG")
    no = d.D_SINGLE_DATA_NO
    for n in axes:
        s, v, bb = S[n], V[n], B[n]
        a0 = d.data_addr(n, no)
        ident = d.identifier(d.CTRL_ABS1, d.PAT_END, acc=0, dec=0)
        b.c(f"---- TRUC {n} ({KHOP[n]}): dich {v['d_target']}(32b) toc do {v['d_speed']}(32b) JOG {v['d_jog']} | "
            f"M: {v['m_move']} chay | {v['m_stop']} dung | {v['m_reset']} reset | {v['m_jogf']} JOG+ | {v['m_jogr']} JOG- ----")
        b.r(ins("LDP", v["m_move"]), ins("AND", f"M{d.M_MANUAL}"), ins("AND", f"M{d.M_HOMED}"), ins("AND", s["ready"]),
            ins("ANI", s["busy"]), ins("ANI", s["err"]), ins("AND<>", d.D_STATUS, "K2"), ins("ANI", f"M{d.M_LOADING}"),
            ins("AND>", v["d_speed"], "K0"),
            ins("MOV", f"H{ident:04X}", G(a0 + d.OFF_IDENT)), ins("DMOV", v["d_speed"], G(a0 + d.OFF_SPEED)),
            ins("DMOV", v["d_target"], G(a0 + d.OFF_ADDR)), ins("MOV", f"K{no}", G(bb["cd3_start_no"])),
            ins("SET", d.m_req(n)), note=f"ABS 1 truc: ghi data No.{no} (khong de len quy dao), yeu cau start")
        b.r(ins("LDP", v["m_stop"]), ins("SET", d.m_slatch(n)), note="dung: chot, P_OUT dua ra Y stop")
        b.r(ins("LD", d.m_slatch(n)), ins("ANI", s["busy"]), ins("ANI", v["m_stop"]), ins("RST", d.m_slatch(n)))
        b.r(ins("LDP", v["m_reset"]), ins("MOV", "K1", G(bb["cd5_err_reset"])))
        b.r(ins("LD", v["m_jogf"]), ins("OR", v["m_jogr"]), ins("DMOV", v["d_jog"], G(bb["cd17_jog_speed"])),
            note="toc do JOG (phai <= Pr.31)")
        for sig_, me, other in (("jog_f", v["m_jogf"], v["m_jogr"]), ("jog_r", v["m_jogr"], v["m_jogf"])):
            b.r(ins("LD", me), ins("ANI", other), ins("AND", f"M{d.M_MANUAL}"), ins("AND", s["ready"]), ins("ANI", s["err"]),
                ins("ANI", d.m_req(n)), ins("AND<>", d.D_STATUS, "K2"), ins("OUT", s[sig_]), note=f"JOG {sig_[-1]}")
    return b


# ========================================================== 06 P_FAULT ====
def p_fault():
    b = Blk("06_P_FAULT", "chot loi, reset bang lenh RESET, trang thai he thong D325")
    R = f"M{d.M_C['RESET']}"
    A = f"M{d.M_ACC}"
    causes = [(d.M_F_ESTOP, f"M{d.M_IN_ESTOP}", True, "E-stop"), (d.M_F_DOOR, f"M{d.M_IN_DOOR}", True, "cua mo")]
    causes += [(d.M_F_ALARM + n - 1, f"M{d.M_IN_ALARM[n]}", False, f"alarm driver truc {n}") for n in AX]
    causes += [(d.M_F_AXERR, f"M{d.M_ANYERR}", False, "loi truc QD75"), (d.M_F_TMO, f"M{d.M_STOPREQ + 1}", False, "qua thoi gian chay")]
    P = f"M{d.M_RSTPEND}"
    b.c("RESET duoc chap nhan -> M118 (dang cho). Moi chu ky dang cho: chot nao co nguyen nhan da het thi xoa")
    b.r(ins("LD", R), ins("AND", A), ins("SET", P))
    b.c("Xoa chot truoc, dat chot SAU de nguyen nhan con thi chot van ON")
    for m, cause, ok_high, note in causes:
        b.r(ins("LD", P), ins("AND" if ok_high else "ANI", cause), ins("RST", f"M{m}"))
    for m, cause, ok_high, note in causes:
        b.r(ins("LDI" if ok_high else "LD", cause), ins("SET", f"M{m}"), note=f"chot {note}")
    b.r(*any_of("LD", "OR", [f"M{m}" for m, *_ in causes]), ins("OUT", f"M{d.M_F_ANY}"), note="co loi chot")
    b.r(ins("LD", P), ins("OUT", f"T{d.T_RST}", "K5"), note="toi da 0,5 s cho loi truc het")
    b.r(ins("LD", P), ins("ANI", f"M{d.M_ANYERR}"), ins("RST", P), note="loi truc het -> het dang cho (sau khi da xoa chot o tren)")
    b.r(ins("LD", f"T{d.T_RST}"), ins("RST", P), note="het 0,5 s -> thoi (nguyen nhan con thi chot dat lai)")
    b.c("Trang thai he thong D325: 0 khong an toan, 1 an toan chua goc, 3 san sang, 4 dang chay, 9 loi (dong sau thang dong truoc)")
    b.r(ins("LD", "SM400"), ins("MOV", "K0", f"D{d.D_SYS}"))
    b.r(ins("LD", f"M{d.M_SAFE}"), ins("MOV", "K1", f"D{d.D_SYS}"))
    b.r(ins("LD", f"M{d.M_SAFE}"), ins("AND", f"M{d.M_HOMED}"), ins("MOV", "K3", f"D{d.D_SYS}"))
    b.r(ins("LD=", d.D_STATUS, "K2"), ins("MOV", "K4", f"D{d.D_SYS}"))
    b.r(ins("LD", f"M{d.M_F_ANY}"), ins("MOV", "K9", f"D{d.D_SYS}"))
    return b


# ============================================================ 07 P_OUT ====
def p_out():
    b = Blk("07_P_OUT", "dau ra QD75: start va stop cua tung truc (moi Y chi mot noi ghi)")
    b.r(ins("LD", "SM400"), ins("OUT", S[1]["plc_ready"]), note="PLC READY (Y0A0) luon bat; thieu thi QD75 khong len READY (X0A0)")
    for n in AX:
        s = S[n]
        b.r(ins("LD", s["start_done"]), ins("OR", s["err"]), ins("RST", d.m_req(n)), note=f"truc {n}: start xong hoac loi -> nha yeu cau")
        b.r(ins("LD", d.m_req(n)), ins("OUT", s["start"]), note=f"Y start truc {n}")
        b.r(ins("LD", d.m_slatch(n)), ins("OR", f"M{d.M_STOPL}"), ins("LDI", f"M{d.M_SAFE}"), ins("AND", s["busy"]), ins("ORB"),
            ins("OUT", s["stop"]), note=f"Y stop truc {n}: chot tay / chot quy dao / mat an toan khi dang BUSY")
    b.c("Chua lam (can bang gan chan X/Y that): servo-on, den thap, spindle BS52")
    return b


# ====================================================== BAN ST (hybrid) ====
class StBlk:
    """Khoi viet bang ST (Structured Text). Dung thiet bi truc tiep (D, M, U0A\\G...), nen dan vao POU ST cua du an Structured."""
    is_st = True

    def __init__(self, name, title):
        self.name, self.title, self.lines = name, title, []

    def c(self, text=""):
        self.lines.append(("c", f"(* {text} *)" if text else ""))

    def s(self, text):
        self.lines.append(("i", text.strip("\n")))

    def paste(self):
        head = [f"(* ===== {self.name}: {self.title} =====", "   SINH TU DONG boi gen_plc.py - dung sua tay. ===== *)", ""]
        return "\n".join(head + [t for _, t in self.lines]) + "\n"

    doc = paste

    def written(self):
        import st_sim
        return st_sim.writes(st_sim.parse("\n".join(t for k, t in self.lines if k == "i")))


def chain(cmd, cases):
    """IF c1 THEN D324 := w1; ELSIF c2 ... END_IF - thu tu = thu tu uu tien ly do tu choi"""
    out = [f"IF M{d.M_C[cmd]} THEN"]
    for k, (why, cond, note) in enumerate(cases):
        out.append(f"    {'IF' if k == 0 else 'ELSIF'} {cond} THEN D{d.D_WHY} := {why};    (* {note} *)")
    out += ["    END_IF;", "END_IF;", ""]
    return "\n".join(out)


def st_cmd():
    b = StBlk("03_P_CMD", "giao thuc lenh PC -> PLC (D320..D324): giai ma, kiem tra, tu choi co ly do, ack")
    W, A, P = d.D_WHY, f"M{d.M_ACC}", f"M{d.M_PEND}"
    St, SF, SAFE, HOMED = d.D_STATUS, f"M{d.M_F_ANY}", f"M{d.M_SAFE}", f"M{d.M_HOMED}"
    b.c("Lan quet dau sau RUN: bo qua lenh cu con trong D321 (khong tu chay lai)")
    b.s(f"IF SM402 THEN D{d.D_ACK} := D{d.D_SEQ}; END_IF;\n")
    b.c("Co lenh moi = so thu tu khac ack. Cac bit M20x gan KHONG dieu kien (nhu cuon OUT), khong dat trong IF")
    b.s(f"{P} := D{d.D_SEQ} <> D{d.D_ACK};")
    b.s(f"IF {P} THEN D{W} := 0; END_IF;")
    for k, code in d.CMD.items():
        b.s(f"M{d.M_C[k]} := {P} AND (D{d.D_CMD} = {code});    (* {k} = {code} *)")
    b.s(f"IF {P} AND ((D{d.D_CMD} > {max(d.CMD.values())}) OR (D{d.D_CMD} < 1)) THEN D{W} := 13; END_IF;    (* ma lenh la *)\n")
    b.c("Moi lenh: ly do dau tien dung thi ghi, cac ly do sau bi bo qua (ELSIF) - THU TU = UU TIEN")
    LT = (15, f"M{d.M_STOPLATCH}", "nut STOP / con chot STOP")
    b.s(chain("LOAD", [(1, f"NOT {SAFE}", "mat an toan phan cung"), (2, SF, "dang co loi chot"), LT,
                       (4, f"{St} = 2", "quy dao dang chay"), (12, f"M{d.M_LOADING}", "dang nap quy dao"),
                       (5, f"M{d.M_ANYBUSY}", "QD75 dang BUSY"),
                       (6, f"({d.D_COUNT} <= 0) OR ({d.D_COUNT} > {d.MAX_SEG})", f"so doan {d.D_COUNT} ngoai 1..{d.MAX_SEG}"),
                       (7, f"(D{d.D_REFAX} < 1) OR (D{d.D_REFAX} > 4)", f"truc chuan D{d.D_REFAX} ngoai 1..4")]))
    b.s(chain("RUN", [(1, f"NOT {SAFE}", "mat an toan phan cung"), (2, SF, "dang co loi chot"), LT,
                      (3, f"M{d.M_HBLOST}", "mat heartbeat PC"), (12, f"M{d.M_LOADING}", "dang nap quy dao"),
                      (8, f"{St} <> 1", "chua nap quy dao"), (9, f"NOT {HOMED}", "chua xac nhan goc"),
                      (11, f"NOT M{d.M_POSOK}", "vi tri hien tai lech vi tri mong doi"),
                      (5, f"M{d.M_ANYBUSY}", "QD75 dang BUSY"), (10, f"M{d.M_ANYERR}", "co loi truc QD75"),
                      (14, f"(D{d.SP_D_RACKREQ} = 1) AND (NOT M{d.M_SP_ALIGNED})", "che do cum ga: spindle chua dung / chua can goc")]))
    b.s(chain("CONFIRM", [(1, f"NOT {SAFE}", "mat an toan phan cung"), LT, (4, f"{St} = 2", "quy dao dang chay"),
                          (11, f"NOT M{d.M_POSOK}", "vi tri hien tai lech vi tri mong doi")]))
    b.s(chain("RESET", [(4, f"{St} = 2", "khong RESET khi dang chay (STOP truoc)")]))
    b.c("STOP luon duoc chap nhan. Chap nhan = khong co ly do tu choi")
    b.s(f"{A} := {P} AND (D{W} = 0);")
    b.s(f"IF {A} THEN D{d.D_RES} := {d.RES_OK};\nELSIF {P} THEN D{d.D_RES} := {d.RES_REJECT};    (* tu choi, ly do o D{W} *)\nEND_IF;\n")
    b.c("Mat an toan -> mat xac nhan goc; CONFIRM duoc chap nhan -> da xac nhan goc")
    b.s(f"IF NOT {SAFE} THEN {HOMED} := FALSE; END_IF;")
    b.s(f"IF M{d.M_C['CONFIRM']} AND {A} THEN {HOMED} := TRUE; END_IF;\n")
    b.c("Ack CUOI CUNG: PC thay ack thi D323/D324 da dung")
    b.s(f"IF {P} THEN D{d.D_ACK} := D{d.D_SEQ}; END_IF;")
    return b


def st_traj():
    b = StBlk("04_P_TRAJ", "quy dao 4 truc: nap tung mieng (FOR), chay, dung, xong, loi (D210 = trang thai)")
    S, A, C = d.D_STATUS, f"M{d.M_ACC}", d.M_C
    LD, NCH, LP = f"D{d.D_LOADED}", f"D{d.D_NCH}", f"D{d.D_LOOP}"
    b.c("D210: 0 rong, 1 da nap, 2 dang chay, 3 xong, 9 loi. Chi khoi nay ghi D210.")
    b.s(f"IF M{C['LOAD']} AND {A} THEN    (* LOAD chap nhan: bat dau chep tung mieng *)\n    {S} := 0;\n    {LD} := 0;\n    M{d.M_LOADING} := TRUE;\nEND_IF;\n")
    b.c(f"Chep toi da {d.CHUNK} doan / chu ky quet tu D{d.D_STAGE}+16k vao positioning data No.k+1")
    b.c("Z0 = 16 * doan da chep (bang tam), Z1 = 10 * doan da chep (No.), Z2 = Z1 + 6000 * (truc chuan - 1)")
    b.c("Truc chuan nhan identifier + toc do (6 word); ca 4 truc nhan dia chi dich (2 word, thap roi cao). Chi dung phep gan, khong goi BMOV/DMOV (GX Works2 bao BMOV khong hop le trong ST)")
    body = [f"IF M{d.M_LOADING} THEN",
            f"    {NCH} := {d.D_COUNT} - {LD};",
            f"    IF {NCH} > {d.CHUNK} THEN {NCH} := {d.CHUNK}; END_IF;",
            f"    Z0 := {LD} * 16;", f"    Z1 := {LD} * 10;", "    Z2 := Z1;"]
    for n in (2, 3, 4):
        body.append(f"    IF D{d.D_REFAX} = {n} THEN Z2 := Z1 + {6000 * (n - 1)}; END_IF;")
    body.append(f"    FOR {LP} := 1 TO {NCH} DO")
    base = d.data_addr(1, 1)
    for k in range(6):                                      # truc chuan: identifier + toc do (6 word) = BMOV, viet bang gan tung word
        body.append(f"        {G(base + k)}Z2 := D{d.D_STAGE + k}Z0;")
    for n in AX:                                            # dia chi dich 32 bit = 2 word (thap, cao), nhu DMOV
        a = d.data_addr(n, 1) + d.OFF_ADDR
        for w in (0, 1):
            body.append(f"        {G(a + w)}Z1 := D{d.D_STAGE + 6 + 2 * (n - 1) + w}Z0;")
    body += ["        Z0 := Z0 + 16;", "        Z1 := Z1 + 10;", "        Z2 := Z2 + 10;", "    END_FOR;",
             f"    {LD} := {LD} + {NCH};",
             f"    IF {LD} >= {d.D_COUNT} THEN {S} := 1; M{d.M_LOADING} := FALSE; END_IF;    (* het: D210 = 1 *)",
             "END_IF;\n"]
    b.s("\n".join(body))
    b.c("RUN chap nhan: start truc chuan (Cd.3 = 1) + yeu cau start (P_OUT dua ra Y va nha)")
    arms = []
    for k, n in enumerate(AX):
        arms.append(f"    {'IF' if k == 0 else 'ELSIF'} D{d.D_REFAX} = {n} THEN\n"
                    f"        {G(B[n]['cd3_start_no'])} := 1;\n        {d.m_req(n)} := TRUE;\n        {S} := 2;")
    b.s(f"IF M{C['RUN']} AND {A} THEN\n" + "\n".join(arms) + "\n    END_IF;\nEND_IF;\n")
    b.c("Xong: BUSY (bat ky truc) tat luc dang chay, khong loi -> 3. Loi bat ky truc -> 9")
    b.s(f"IF (NOT M{d.M_ANYBUSY}) AND M{d.M_BUSYPREV} AND ({S} = 2) AND (NOT M{d.M_ANYERR}) THEN {S} := 3; END_IF;")
    b.s(f"IF M{d.M_ANYERR} THEN {S} := 9; END_IF;\n")
    b.c("Dung: lenh STOP, hoac mat an toan / co loi chot khi dang chay. M108 gan KHONG dieu kien (nhu cuon OUT)")
    b.s(f"M{d.M_STOPREQ} := M{C['STOP']} OR M{d.M_STOPLATCH} OR (((NOT M{d.M_SAFE}) OR M{d.M_F_ANY}) AND ({S} = 2));")
    b.c("Chot dung 4 truc (P_OUT dua ra Y stop); nha khi het BUSY")
    b.s(f"IF M{d.M_STOPREQ} THEN M{d.M_STOPL} := TRUE; END_IF;")
    b.s(f"IF M{d.M_STOPL} AND (NOT M{d.M_STOPREQ}) AND (NOT M{d.M_ANYBUSY}) THEN M{d.M_STOPL} := FALSE; END_IF;")
    b.s(f"IF M{C['STOP']} AND {A} THEN {S} := 0; M{d.M_LOADING} := FALSE; END_IF;    (* STOP: can nap lai *)")
    b.s(f"IF M{d.M_STOPREQ} AND (NOT M{C['STOP']}) AND (NOT M{d.M_STOPLATCH}) THEN {S} := 9; END_IF;    (* dung do mat an toan / loi -> 9 *)")
    b.c("Nut STOP (M323): bo quy dao da nap / dang nap / dang chay -> 9 de PC bao loi ngay; nha yeu cau start")
    b.s(f"IF M{d.M_STOPLATCH} THEN\n    IF ({S} = 1) OR ({S} = 2) OR M{d.M_LOADING} THEN {S} := 9; END_IF;\n    M{d.M_LOADING} := FALSE;\n"
        + "\n".join(f"    {d.m_req(n)} := FALSE;" for n in AX) + "\nEND_IF;\n")
    b.c("Reset loi: Cd.5 = 1 cho ca 4 truc. M118 (dang cho) ghi LAI moi chu ky den khi X loi truc tat")
    b.s(f"IF (M{C['RESET']} AND {A}) OR M{d.M_RESETP} THEN {S} := 0; M{d.M_LOADING} := FALSE; END_IF;")
    b.s(f"IF M{d.M_RSTPEND} THEN\n" + "\n".join(f"    {G(B[n]['cd5_err_reset'])} := 1;" for n in AX) + "\nEND_IF;")
    b.s(f"IF M{d.M_RSTPEND} AND (NOT M{d.M_ANYERR}) THEN {S} := 0; END_IF;    (* loi truc da het -> trang thai rong *)\n")
    b.c("Nho BUSY cua chu ky nay de bat canh xuong o chu ky sau (cuoi khoi)")
    b.s(f"M{d.M_BUSYPREV} := M{d.M_ANYBUSY};")
    return b


def nx(dev):
    """thiet bi ke tiep (word cao cua cap 32 bit): D200 -> D201"""
    return f"D{int(dev[1:]) + 1}"


def st_in():
    b = StBlk("01_P_IN", "chep trang thai QD75 sang D, co tong hop, xung 0,1 s, doi dau vao that -> bit alias")
    b.c("Xung 0,1 s: M219 = 1 trong dung 1 chu ky quet moi 0,1 s (SM410 = xung 50 ms bat / 50 ms tat). Cac bo dem thoi gian dung M219, khong dung timer")
    b.s(f"M{d.M_TICK} := SM410 AND (NOT M{d.M_TICKPREV});")
    b.s(f"M{d.M_TICKPREV} := SM410;\n")
    b.c("Trang thai tung truc (PC/HMI doc D, khong doc truc tiep bo nho dem). So 32 bit chep bang 2 phep gan: word thap roi word cao")
    for n in AX:
        v, bb = V[n], B[n]
        b.c(f"truc {n} ({KHOP[n]}): Md.20 vi tri, Md.22 van toc, Md.24 canh bao, Md.23 ma loi")
        b.s(f"{v['d_pos']} := {G(bb['md20_pos'])};\n{nx(v['d_pos'])} := {G(bb['md20_pos'] + 1)};\n"
            f"{v['d_vel']} := {G(bb['md22_vel'])};\n{nx(v['d_vel'])} := {G(bb['md22_vel'] + 1)};\n"
            f"{v['d_warn']} := {G(bb['md24_warn'])};\n{v['d_err']} := {G(bb['md23_err'])};")
    b.c("Quy dao: PC doc D210..D227 trong 1 lenh. D211 = Md.44 (CHUA KIEM CHUNG dia chi), D212..215 ma loi truc 1..4, D220.. vi tri")
    b.s(f"D211 := {G(835)};")
    for n in AX:
        b.s(f"D{211 + n} := {G(B[n]['md23_err'])};")
    for n in AX:
        p = 218 + 2 * n
        b.s(f"D{p} := {G(B[n]['md20_pos'])};\nD{p + 1} := {G(B[n]['md20_pos'] + 1)};")
    b.c("Tong hop (gan KHONG dieu kien)")
    b.s(f"M{d.M_ANYBUSY} := " + " OR ".join(S[n]["busy"] for n in AX) + ";    (* co truc nao BUSY *)")
    b.s(f"M{d.M_ANYERR} := " + " OR ".join(S[n]["err"] for n in AX) + ";    (* co truc nao loi *)")
    b.c("Dau vao an toan that -> bit alias. CHUA GAN: dien IO_MAP trong qd75_defs.py roi sinh lai; khi chua gan thi M110..M115")
    b.c("la bit thuong, ban tu ep ON/OFF bang Device Test de chay thu (CHI luc thu tren ban, khong co nguoi / co khi)")
    tbl = [("estop_ok", f"M{d.M_IN_ESTOP}", "E-stop OK = 1"), ("door_closed", f"M{d.M_IN_DOOR}", "cua dong = 1")]
    tbl += [(f"alarm_{n}", f"M{d.M_IN_ALARM[n]}", f"alarm driver truc {n} = 1") for n in AX]
    for key, m, note in tbl:
        x = d.IO_MAP[key]
        if x:
            b.s(f"{m} := {x};    (* {note} *)")
        else:
            b.c(f"{m}: {note}  <- CHUA GAN dau vao ({key})")
    if all(d.IO_MAP.values()):
        b.s(f"M{d.M_IO_OK} := TRUE;    (* da gan du dau vao an toan *)")
    else:
        b.c(f"M{d.M_IO_OK} (da gan du dau vao) KHONG duoc chuong trinh tu bat: nut START bat (hoac ep ON bang Device Test)")
    st_buttons(b)
    return b


def st_buttons(b):
    """3 nut cung o chan DOG (Md.30 bit 6): STOP (NC) chot M323, START bat M110 / M111 / M116, RESET giu 2 s = xoa loi + dem yeu cau ve HOME."""
    T, SET, HOLD, HOME = f"D{d.D_BTNTMP}", f"D{d.D_BTNSET}", f"D{d.D_BTNHOLD}", f"D{d.D_BTNHOME}"
    BS, BA, BR, LT = (f"M{m}" for m in (d.M_BSTOP, d.M_BSTART, d.M_BRESET, d.M_STOPLATCH))
    SP, RP, PV, ARM, RQ = (f"M{m}" for m in (d.M_STARTP, d.M_RESETP, d.M_STARTPREV, d.M_RSTARM, d.M_HOMEREQ))
    TK, READY = f"M{d.M_TICK}", S[1]["ready"]
    b.c("")
    b.c("3 NUT CUNG o chan DOG cua QD75D4 (Md.30 bit 6). Tach bit bang phep tru 16 bit: bo b15 .. b7 roi so >= 64")
    for key, m, pressed in (("STOP", BS, "< 64"), ("START", BA, ">= 64"), ("RESET", BR, ">= 64")):
        n = d.BTN_AXIS[key]
        b.s(f"{T} := {G(B[n]['md30_ext'])};\nIF {T} < 0 THEN {T} := {T} + 32767; {T} := {T} + 1; END_IF;")
        b.s("\n".join(f"IF {T} >= {v} THEN {T} := {T} - {v}; END_IF;" for v in (16384, 8192, 4096, 2048, 1024, 512, 256, 128)))
        b.s(f"{m} := {T} {pressed};    (* {key} (Axis {n}) dang nhan{': thuong dong, dut day = nhan' if key == 'STOP' else ''} *)")
    b.c("START / RESET chi nhan khi QD75 READY va STOP nha lien tuc 0,5 s; nut ket san luc bat nguon khong tu kich")
    b.s(f"IF (NOT {READY}) OR {BS} THEN {SET} := 0;\nELSIF {TK} AND ({SET} < {d.BTN_SETTLE}) THEN {SET} := {SET} + 1;\nEND_IF;")
    idle = f"({d.D_STATUS} <> 2) AND (NOT M{d.M_ANYBUSY}) AND (NOT M{d.M_LOADING})"
    b.c("START: canh len, robot dung. Thay viec ep tay M110 / M111 / M116. Nut nay KHONG do E-stop / cua: nguoi bam phai tu kiem")
    b.s(f"{SP} := {BA} AND (NOT {PV}) AND ({SET} >= {d.BTN_SETTLE}) AND {idle};\n{PV} := {BA} OR ({SET} < {d.BTN_SETTLE});")
    on = [m for key, m in (("estop_ok", d.M_IN_ESTOP), ("door_closed", d.M_IN_DOOR)) if not d.IO_MAP[key]]
    on += [] if all(d.IO_MAP.values()) else [d.M_IO_OK]
    if on:
        b.s(f"IF {SP} THEN\n" + "\n".join(f"    M{m} := TRUE;" for m in on) + "\nEND_IF;")
    b.c("RESET: giu 2 s, moi lan nhan 1 lan. Bo qua (khong xep hang) khi robot / spindle dang chay hoac PC dang giu heartbeat (M103 = 0: con job)")
    b.s(f"{RP} := FALSE;\nIF {SET} < {d.BTN_SETTLE} THEN {ARM} := FALSE;\nELSIF NOT {BR} THEN {ARM} := TRUE;\nEND_IF;")
    b.s(f"IF {BR} AND {ARM} THEN\n    IF {TK} THEN {HOLD} := {HOLD} + 1; END_IF;\nELSE\n    {HOLD} := 0;\nEND_IF;")
    b.s(f"IF {HOLD} >= {d.BTN_HOLD} THEN\n    {HOLD} := 0;\n    {ARM} := FALSE;\n"
        f"    IF {idle} AND M{d.M_HBLOST} AND ((D{d.SP_D_STATE} = 0) OR (D{d.SP_D_STATE} = 9)) THEN {RP} := TRUE; {RQ} := TRUE; END_IF;\nEND_IF;")
    b.c("Yeu cau ve HOME: tang bo dem sau khi xoa loi xong (M118 tat). PLC KHONG tu chay ve goc: GUI doc bo dem, kiem tra, hoi yes")
    b.s(f"IF {RQ} AND (NOT {RP}) AND (NOT M{d.M_RSTPEND}) THEN\n    {RQ} := FALSE;\n    {HOME} := {HOME} + 1;\n    IF {HOME} > 30000 THEN {HOME} := 1; END_IF;\nEND_IF;")
    b.c("Chot STOP: nhan nhanh giua 2 chuyen dong cung phai dung ca job. Xoa khi nut da nha va: START (PC khong con job), RESET cung, hoac lenh RESET cua PC (M204, M209 = chu ky truoc)")
    b.s(f"IF {BS} THEN {LT} := TRUE;\nELSIF ({SP} AND M{d.M_HBLOST}) OR {RP} OR (M{d.M_C['RESET']} AND M{d.M_ACC}) THEN {LT} := FALSE;\nEND_IF;")
    b.s(f"D{d.D_BTNST} := 100;\nIF {BS} THEN D{d.D_BTNST} := D{d.D_BTNST} + 1; END_IF;\nIF {BA} THEN D{d.D_BTNST} := D{d.D_BTNST} + 2; END_IF;\n"
        f"IF {BR} THEN D{d.D_BTNST} := D{d.D_BTNST} + 4; END_IF;")


def st_safe():
    b = StBlk("02_P_SAFE", "an toan phan cung (M100), heartbeat PC, cho phep tay / tu dong, kiem tra vi tri")
    HB, HC, K, TK = f"D{d.D_HB}", f"D{d.D_HBCOPY}", f"D{d.D_HBTICK}", f"M{d.M_TICK}"
    b.c("Heartbeat: D330 do PC tang; 10 xung 0,1 s (~1 s) khong doi -> M103 (mat heartbeat)")
    b.s(f"M{d.M_HBCHG} := {HB} <> {HC};")
    b.s(f"IF M{d.M_HBCHG} THEN {HC} := {HB}; {K} := 0;\nELSIF {TK} AND ({K} < 100) THEN {K} := {K} + 1;\nEND_IF;")
    b.s(f"M{d.M_HBLOST} := {K} >= 10;\n")
    b.c("M100 an toan phan cung: gan KHONG dieu kien nen mat dieu kien la mat ngay")
    b.s(f"M{d.M_SAFE} := M{d.M_IO_OK} AND M{d.M_IN_ESTOP} AND M{d.M_IN_DOOR}\n    AND " + " AND ".join(f"(NOT M{d.M_IN_ALARM[n]})" for n in AX)
        + f"\n    AND {S[1]['ready']};    (* gan du dau vao + E-stop OK + cua dong + khong alarm + QD75 READY *)")
    b.s(f"M{d.M_MANUAL} := M{d.M_SAFE} AND (NOT M{d.M_F_ANY}) AND (NOT M{d.M_STOPLATCH});    (* cho phep chay tay; nut STOP chan ca JOG / ABS *)")
    b.s(f"M{d.M_AUTO} := M{d.M_MANUAL} AND (NOT M{d.M_HBLOST});    (* cho phep chay tu dong (can heartbeat) *)\n")
    b.c("Vi tri hien tai (D220..) so voi vi tri mong doi (D340..) +- dung sai (D348, chi dung word thap, <= 32767 xung).")
    b.c("Moi so 32 bit = (word cao, word thap khong dau). Chi dung phep 16 bit:")
    b.c("  dl = lo_hien_tai - lo_mong_doi (tran so quanh 65536); b = 1 neu lo_hien_tai < lo_mong_doi (so sanh khong dau); dh = hi_hien_tai - hi_mong_doi - b")
    b.c("  hieu 32 bit = dh * 65536 + (dl khong dau): trong dung sai khi (dh = 0 va 0 <= dl <= tol) hoac (dh = -1 va -tol <= dl < 0)")
    TOL, T1, T2, BR = f"D{d.D_POSTOL}", f"D{d.D_T1}", f"D{d.D_T2}", f"M{d.M_BORROW}"
    for n in AX:
        e, p = d.D_POSEXP + 2 * (n - 1), 218 + 2 * n
        b.s(f"{T1} := D{p} - D{e};\n"
            f"{BR} := (((D{p} >= 0) = (D{e} >= 0)) AND (D{p} < D{e})) OR ((D{p} >= 0) AND (D{e} < 0));\n"
            f"IF {BR} THEN {T2} := D{p + 1} - D{e + 1} - 1; ELSE {T2} := D{p + 1} - D{e + 1}; END_IF;\n"
            f"M{d.M_POSAX[n]} := (({T2} = 0) AND ({T1} >= 0) AND ({T1} <= {TOL})) OR (({T2} = -1) AND ({T1} < 0) AND ({T1} >= -{TOL}));"
            f"    (* truc {n} dung vi tri *)")
    b.s(f"M{d.M_POSOK} := " + " AND ".join(f"M{d.M_POSAX[n]}" for n in AX) + ";    (* ca 4 truc dung vi tri *)")
    return b


def st_manual():
    b = StBlk("05_P_MANUAL", "chay tay 1 truc: ABS (positioning data No.600), dung, reset loi, JOG")
    no = d.D_SINGLE_DATA_NO
    for n in AX:
        s, v, bb = S[n], V[n], B[n]
        a0 = d.data_addr(n, no)
        ident = d.identifier(d.CTRL_ABS1, d.PAT_END, acc=0, dec=0)
        pm, ps, pr = (f"M{d.M_MPREV + 3 * (n - 1) + k}" for k in range(3))
        sp, tg = v["d_speed"], v["d_target"]
        b.c(f"---- TRUC {n} ({KHOP[n]}): dich {tg}(32b) toc do {sp}(32b) JOG {v['d_jog']} | "
            f"M: {v['m_move']} chay | {v['m_stop']} dung | {v['m_reset']} reset | {v['m_jogf']} JOG+ | {v['m_jogr']} JOG- ----")
        b.c(f"ABS 1 truc: ghi data No.{no} (khong de len quy dao), yeu cau start. Canh len cua {v['m_move']} = {v['m_move']} va khong {pm}")
        b.s(f"IF {v['m_move']} AND (NOT {pm}) AND M{d.M_MANUAL} AND M{d.M_HOMED} AND {s['ready']} AND (NOT {s['busy']}) AND (NOT {s['err']})\n"
            f"    AND ({d.D_STATUS} <> 2) AND (NOT M{d.M_LOADING}) AND ({sp} > 0) THEN\n"
            f"    {G(a0 + d.OFF_IDENT)} := 16#{ident:04X};\n"
            f"    {G(a0 + d.OFF_SPEED)} := {sp};\n    {G(a0 + d.OFF_SPEED + 1)} := {nx(sp)};\n"
            f"    {G(a0 + d.OFF_ADDR)} := {tg};\n    {G(a0 + d.OFF_ADDR + 1)} := {nx(tg)};\n"
            f"    {G(bb['cd3_start_no'])} := {no};\n    {d.m_req(n)} := TRUE;\nEND_IF;")
        b.c("dung: chot (P_OUT dua ra Y stop), nha khi het BUSY va nut nha")
        b.s(f"IF {v['m_stop']} AND (NOT {ps}) THEN {d.m_slatch(n)} := TRUE; END_IF;")
        b.s(f"IF {d.m_slatch(n)} AND (NOT {s['busy']}) AND (NOT {v['m_stop']}) THEN {d.m_slatch(n)} := FALSE; END_IF;")
        b.s(f"IF {v['m_reset']} AND (NOT {pr}) THEN {G(bb['cd5_err_reset'])} := 1; END_IF;")
        b.s(f"IF {v['m_jogf']} OR {v['m_jogr']} THEN    (* toc do JOG (phai <= Pr.31) *)\n"
            f"    {G(bb['cd17_jog_speed'])} := {v['d_jog']};\n    {G(bb['cd17_jog_speed'] + 1)} := {nx(v['d_jog'])};\nEND_IF;")
        for sig_, me, other in (("jog_f", v["m_jogf"], v["m_jogr"]), ("jog_r", v["m_jogr"], v["m_jogf"])):
            b.s(f"{s[sig_]} := {me} AND (NOT {other}) AND M{d.M_MANUAL} AND {s['ready']} AND (NOT {s['err']}) AND (NOT {d.m_req(n)})"
                f" AND ({d.D_STATUS} <> 2);    (* JOG {sig_[-1]} *)")
        b.s(f"{pm} := {v['m_move']};\n{ps} := {v['m_stop']};\n{pr} := {v['m_reset']};    (* nho nut chu ky nay de bat canh len chu ky sau *)\n")
    return b


def st_fault():
    b = StBlk("06_P_FAULT", "chot loi, reset bang lenh RESET, qua thoi gian chay, trang thai he thong D325")
    P, TK = f"M{d.M_RSTPEND}", f"M{d.M_TICK}"
    RT, RS = f"D{d.D_RUNTICK}", f"D{d.D_RSTTICK}"
    causes = [(d.M_F_ESTOP, f"M{d.M_IN_ESTOP}", True, "E-stop"), (d.M_F_DOOR, f"M{d.M_IN_DOOR}", True, "cua mo")]
    causes += [(d.M_F_ALARM + n - 1, f"M{d.M_IN_ALARM[n]}", False, f"alarm driver truc {n}") for n in AX]
    causes += [(d.M_F_AXERR, f"M{d.M_ANYERR}", False, "loi truc QD75"), (d.M_F_TMO, f"M{d.M_STOPREQ + 1}", False, "qua thoi gian chay")]
    b.c("Qua thoi gian chay: D328 (don vi 0,1 s) > 0, D210 = 2 lien tuc qua D328 xung 0,1 s -> M109 (chot lai o duoi, dung truc)")
    b.s(f"IF ({d.D_STATUS} = 2) AND (D{d.D_TMO} > 0) THEN\n    IF {TK} AND ({RT} < 32000) THEN {RT} := {RT} + 1; END_IF;\nELSE\n    {RT} := 0;\nEND_IF;")
    b.s(f"M{d.M_STOPREQ + 1} := ({d.D_STATUS} = 2) AND (D{d.D_TMO} > 0) AND ({RT} >= D{d.D_TMO});\n")
    b.c("RESET duoc chap nhan -> M118 (dang cho). Moi chu ky dang cho: chot nao co nguyen nhan da het thi xoa")
    b.s(f"IF (M{d.M_C['RESET']} AND M{d.M_ACC}) OR M{d.M_RESETP} THEN {P} := TRUE; END_IF;    (* lenh PC hoac nut RESET *)\n")
    b.c("Nut START chi xoa chot E-stop / cua (chot luc bat nguon); KHONG dung M118 (M118 xoa D210 va ca cac loi khac)")
    b.s(f"IF M{d.M_STARTP} THEN\n    IF M{d.M_IN_ESTOP} THEN M{d.M_F_ESTOP} := FALSE; END_IF;\n    IF M{d.M_IN_DOOR} THEN M{d.M_F_DOOR} := FALSE; END_IF;\nEND_IF;\n")
    b.c("Xoa chot truoc, dat chot SAU de nguyen nhan con thi chot van ON")
    b.s(f"IF {P} THEN\n" + "\n".join(
        f"    IF {'' if ok_high else 'NOT '}{cause} THEN M{m} := FALSE; END_IF;    (* {note} *)" for m, cause, ok_high, note in causes) + "\nEND_IF;")
    for m, cause, ok_high, note in causes:
        b.s(f"IF {'NOT ' if ok_high else ''}{cause} THEN M{m} := TRUE; END_IF;    (* chot {note} *)")
    b.s("\nM%d := %s;    (* co loi chot *)\n" % (d.M_F_ANY, " OR ".join(f"M{m}" for m, *_ in causes)))
    b.c("Het cho: loi truc da het, hoac 5 xung 0,1 s (~0,5 s); nguyen nhan con thi chot da dat lai o tren")
    b.s(f"IF {P} THEN\n    IF {TK} AND ({RS} < 100) THEN {RS} := {RS} + 1; END_IF;\nELSE\n    {RS} := 0;\nEND_IF;")
    b.s(f"IF {P} AND ((NOT M{d.M_ANYERR}) OR ({RS} >= 5)) THEN {P} := FALSE; END_IF;\n")
    b.c("Trang thai he thong D325: 9 loi, 4 dang chay, 3 san sang (an toan + da xac nhan goc), 1 an toan chua goc, 0 khong an toan")
    b.s(f"IF M{d.M_F_ANY} THEN D{d.D_SYS} := 9;\nELSIF {d.D_STATUS} = 2 THEN D{d.D_SYS} := 4;\n"
        f"ELSIF M{d.M_SAFE} AND M{d.M_HOMED} THEN D{d.D_SYS} := 3;\nELSIF M{d.M_SAFE} THEN D{d.D_SYS} := 1;\nELSE D{d.D_SYS} := 0;\nEND_IF;")
    return b


def st_out():
    b = StBlk("07_P_OUT", "dau ra QD75: start va stop cua tung truc (moi Y chi mot noi ghi)")
    b.c("PLC READY (Y0A0) luon bat; thieu thi QD75 khong len READY (X0A0) va moi lenh deu bi chan")
    b.s(f"{S[1]['plc_ready']} := SM400;")
    for n in AX:
        s = S[n]
        b.c(f"truc {n}: start xong hoac loi -> nha yeu cau; Y start = yeu cau; Y stop = chot tay / chot quy dao / mat an toan khi dang BUSY")
        b.s(f"IF {s['start_done']} OR {s['err']} THEN {d.m_req(n)} := FALSE; END_IF;\n"
            f"{s['start']} := {d.m_req(n)};\n"
            f"{s['stop']} := {d.m_slatch(n)} OR M{d.M_STOPL} OR ((NOT M{d.M_SAFE}) AND {s['busy']});")
    b.c("Chua lam (can bang gan chan X/Y that): servo-on, den thap, spindle BS52")
    return b


def st_spindle():
    b = StBlk("08_P_SPINDLE", "spindle: servo MR-J3-10B qua QD75MH4 (U02): quay JOG, dung, CAN GOC (INC chi chieu thuan), xoay N vong, siet ren theo torque, khoa lien dong cum ga")
    SP, BF = d.sp_sig(), d.sp_buf()
    G2 = d.spG
    UPR = d.SP_UPR
    A, P = f"M{d.M_SP_ACC}", f"M{d.M_SP_PEND}"
    W, ST, ER, AN = f"D{d.SP_D_WHY}", f"D{d.SP_D_STATE}", f"D{d.SP_D_ERRU}", f"D{d.SP_D_ANGLE}"
    OFF, PER, TOL, RK = f"D{d.SP_D_OFFSET}", f"D{d.SP_D_PERIOD}", f"D{d.SP_D_TOL}", f"D{d.SP_D_RACKREQ}"
    SPD, DST, PSP = f"D{d.SP_D_SPEED}", f"D{d.SP_D_DIST}", f"D{d.SP_D_POSSPD}"
    LP, TMP, A0, REM = (f"D{x}" for x in (d.SP_D_LOOP, d.SP_D_TMP, d.SP_D_ANG0, d.SP_D_REM))
    HM, LM = f"D{d.SP_D_HM}", f"D{d.SP_D_LM}"
    n_loop, r65536 = 32768 // UPR + 1, 65536 % UPR

    def mod_upr(hi, lo, out):
        """out := (hi * 65536 + lo khong dau) mod UPR; hi / lo = word cao / thap CO DAU cua mot so 32 bit. Chi dung phep 16 bit:
        h = hi mod UPR (cong / tru UPR), nhan doi 16 lan mod UPR (= h * 65536 mod UPR), l = lo khong dau mod UPR (lo am: lo + 65536 = lo + %d mod UPR),
        out = (h + l) mod UPR. Moi gia tri trung gian < 2 * UPR <= 32767 nen khong tran 16 bit tren Q CPU that.""" % r65536
        return (f"{HM} := {hi};\n"
                f"FOR {LP} := 1 TO {n_loop} DO\n    IF {HM} < 0 THEN {HM} := {HM} + {UPR}; END_IF;\nEND_FOR;\n"
                f"FOR {LP} := 1 TO {n_loop} DO\n    IF {HM} >= {UPR} THEN {HM} := {HM} - {UPR}; END_IF;\nEND_FOR;\n"
                f"FOR {LP} := 1 TO 16 DO\n    {HM} := {HM} * 2;\n    IF {HM} >= {UPR} THEN {HM} := {HM} - {UPR}; END_IF;\nEND_FOR;\n"
                f"{LM} := {lo};\nIF {LM} < 0 THEN {LM} := {LM} + {r65536}; END_IF;\n"
                f"FOR {LP} := 1 TO {n_loop} DO\n    IF {LM} < 0 THEN {LM} := {LM} + {UPR}; END_IF;\nEND_FOR;\n"
                f"FOR {LP} := 1 TO {n_loop} DO\n    IF {LM} >= {UPR} THEN {LM} := {LM} - {UPR}; END_IF;\nEND_FOR;\n"
                f"{out} := {HM} + {LM};\nIF {out} >= {UPR} THEN {out} := {out} - {UPR}; END_IF;")
    BUSY, ERR, RDY = SP["busy"], SP["err"], SP["ready"]
    MD26 = G2(BF['md26_status'])
    SVOK = f"(({MD26} <> 21) AND ({MD26} <> 20))"     # servo da ON (Md.26: 21 = Servo OFF, 20 = servo chua noi / mat nguon)
    M = lambda k: f"M{k}"
    ALIGNING, TURNING, REQ, STOPL = M(d.M_SP_ALIGNING), M(d.M_SP_TURNING), M(d.M_SP_REQ), M(d.M_SP_STOPL)
    ALIGNED, RSTP, TMO, BPREV = M(d.M_SP_ALIGNED), M(d.M_SP_RSTPEND), M(d.M_SP_TMO), M(d.M_SP_BUSYPREV)
    NEEDAL = M(d.M_SP_NEEDAL)
    C = {k: M(m) for k, m in zip(("RUN_F", "RUN_R", "STOP", "ALIGN", "TURNS", "RESET"), range(d.M_SP_CRF, d.M_SP_CRS + 1))}
    C["TIGHTEN"] = M(d.M_SP_CTI)
    TLIMB, INPOS = M(d.M_SP_TLIMB), M(d.M_SP_INPOS)
    PH, CNT, TRES, TQ, PEAK, DRP, TT, TREAL = (f"D{x}" for x in (d.SP_D_TPH, d.SP_D_TCNT, d.SP_D_TRES, d.SP_D_TQ, d.SP_D_TPEAK, d.SP_D_TDROOP, d.SP_D_TTMP, d.SP_D_TREAL))
    TLIM, THOLD, TRLX, CD101 = f"D{d.SP_D_TLIM}", f"D{d.SP_D_THOLD}", f"D{d.SP_D_TRELAX}", G2(BF['cd101_torque'])
    a0 = d.data_addr(1, d.SP_DATA_NO)
    ident = d.identifier(d.CTRL_INC1, d.PAT_END, acc=0, dec=0)
    b.c("Truc spindle = Axis 1 cua QD75MH4 (U02). KHONG phai khop robot. Don vi lenh: 1 vong = %d don vi (Pr.2/Pr.3 phai dat de dung nhu vay)" % UPR)
    b.c("D500 lenh, D501 so thu tu (PC ghi CUNG MOT lenh MC), D502 ack, D503 ket qua, D504 ly do tu choi, D505 trang thai, D506 sai so can, D507 goc")
    b.c("Lenh: 1 RUN_F (JOG thuan) 2 RUN_R (JOG nguoc) 3 STOP 4 ALIGN (ve goc luc giac, chi chieu thuan) 5 TURNS (xoay D512 don vi, boi nguyen cua 1 vong) 6 RESET 7 TIGHTEN (siet ren thuan toi khi cham gioi han torque D%d %%, toi da D512 don vi)" % d.SP_D_TLIM)
    b.s(f"D{d.SP_D_VER} := {d.SP_VER};    (* phien ban chuong trinh: PC kiem truoc khi dung lenh 7 *)")
    b.c("Goc = Md.20 (32 bit = word cao, word thap) rut gon mod %d bang phep 16 bit tu CA HAI word (D%d, D%d la bien tam). %d khong phai luy thua 2: 2^32 mod %d = %d nen khi Md.20 TRAN 32 bit goc nhay %d don vi (phat hien duoc sau TURNS: trang thai 9; khi JOG thi KHONG phat hien - xem docs/27 muc 1A.4)" % (UPR, d.SP_D_HM, d.SP_D_LM, UPR, UPR, 2 ** 32 % UPR, 2 ** 32 % UPR))
    b.s(f"IF SM402 THEN D{d.SP_D_ACK} := D{d.SP_D_SEQ}; END_IF;\n")
    b.c("Chep Md.26 (trang thai hoat dong truc: 21 = Servo OFF) sang D%d cho PC doc" % d.SP_D_SVST)
    b.s(f"D{d.SP_D_SVST} := {MD26};\n")
    b.c("--- Goc hien tai D507 (0..%d), sai so co dau D506 = (goc mod chu ky) - goc luc giac, trong [-chu ky/2, chu ky/2] ---" % (UPR - 1))
    b.s(mod_upr(G2(BF['md20_pos'] + 1), G2(BF['md20_pos']), TMP) + f"\n{AN} := {TMP};")
    b.s(f"{A0} := {TMP};\nFOR {LP} := 1 TO 7 DO\n    IF ({A0} >= {PER}) AND ({PER} > 0) THEN {A0} := {A0} - {PER}; END_IF;\nEND_FOR;")
    b.s(f"{ER} := {A0} - {OFF};\nIF {ER} * 2 > {PER} THEN {ER} := {ER} - {PER}; END_IF;\nIF {ER} * 2 < -{PER} THEN {ER} := {ER} + {PER}; END_IF;\n")
    b.c("M463 = dang dung + can goc trong dung sai + servo ON (Md.26 khac 21 / 20; phanh luon nha nen servo OFF = truc khong duoc giu) + KHONG can ALIGN lai (M466 = 0): nhieu khoi khac (P_CMD) dung de khoa lien dong khi vao cum ga (D520 = 1)")
    b.s(f"{ALIGNED} := ({ST} = 0) AND (NOT {BUSY}) AND {RDY} AND ({PER} >= {d.SP_MIN_PERIOD}) AND ({ER} <= {TOL}) AND ({ER} >= -{TOL}) AND {SVOK} AND (NOT {NEEDAL});\n")
    b.c("Lenh moi = so thu tu khac ack")
    b.s(f"{P} := D{d.SP_D_SEQ} <> D{d.SP_D_ACK};")
    b.s(f"IF {P} THEN {W} := 0; END_IF;")
    for k, code in d.SP_CMD.items():
        b.s(f"{C[k]} := {P} AND (D{d.SP_D_CMD} = {code});    (* {k} = {code} *)")
    b.s(f"IF {P} AND ((D{d.SP_D_CMD} > {max(d.SP_CMD.values())}) OR (D{d.SP_D_CMD} < 1)) THEN {W} := 12; END_IF;    (* ma lenh la *)\n")
    SAFE, FLT, HBL = M(d.M_SAFE), M(d.M_F_ANY), M(d.M_HBLOST)
    moving = f"(({ST} = 3) OR ({ST} = 4))"
    base = [(1, f"NOT {SAFE}", "mat an toan"), (2, FLT, "co loi chot"), (3, HBL, "mat heartbeat PC"),
            (4, f"NOT {RDY}", "QD75MH4 chua READY"), (5, f"{ERR} OR ({ST} = 9)", "loi truc spindle"),
            (15, f"NOT {SVOK}", "servo chua ON"), (17, M(d.M_STOPLATCH), "nut STOP / con chot STOP")]

    def sp_chain(cmd, cases):
        out = [f"IF {C[cmd]} THEN"]
        for k, (why, cond, note) in enumerate(cases):
            out.append(f"    {'IF' if k == 0 else 'ELSIF'} {cond} THEN {W} := {why};    (* {note} *)")
        return "\n".join(out + ["    END_IF;", "END_IF;", ""])

    b.c("Tu choi co ly do (thu tu = uu tien). STOP luon chap nhan")
    for cmd in ("RUN_F", "RUN_R"):
        other = "2" if cmd == "RUN_F" else "1"
        b.s(sp_chain(cmd, base + [
            (6, f"(D{d.SP_D_SPEED + 1} < 0) OR ((D{d.SP_D_SPEED + 1} = 0) AND ({SPD} = 0))", "toc do quay <= 0"),
            (14, f"{RK} = 1", "che do cum ga: khong quay tu do"), (8, moving, "dang giam toc / can goc / xoay"),
            (7, f"{ST} = {other}", "doi chieu khi chua dung")]))
    pos_ok = f"(D{d.SP_D_POSSPD + 1} < 0) OR ((D{d.SP_D_POSSPD + 1} = 0) AND ({PSP} = 0))"
    b.s(sp_chain("ALIGN", base + [
        (6, pos_ok, "toc do dinh vi <= 0"),
        (13, f"(({PER} <> {d.SP_PERIODS[0]}) AND ({PER} <> {d.SP_PERIODS[1]}) AND ({PER} <> {d.SP_PERIODS[2]}) AND ({PER} <> {d.SP_PERIODS[3]})) OR ({OFF} < 0) OR ({OFF} >= {PER})", "chu ky / goc luc giac khong hop le"),
        (9, f"{d.D_STATUS} = 2", "robot dang chay"), (11, f"({ST} = 1) OR ({ST} = 2)", "dang quay: STOP truoc"), (8, moving, "dang xoay / can")]))
    tmp_chk = mod_upr(f"D{d.SP_D_DIST + 1}", f"D{d.SP_D_DIST}", TMP) + "\n"
    b.c("TURNS: quang duong (D512..D513, 32 bit) phai la BOI NGUYEN cua 1 vong => rut gon mod %d (ca hai word) phai bang 0 (nhu vay goc luc giac khong doi)" % UPR)
    b.s(f"IF {C['TURNS']} THEN\n" + "\n".join("    " + ln for ln in tmp_chk.splitlines()) + "\nEND_IF;")
    b.s(sp_chain("TURNS", base + [
        (6, pos_ok, "toc do dinh vi <= 0"),
        (10, f"((D{d.SP_D_DIST} = 0) AND (D{d.SP_D_DIST + 1} = 0)) OR ({TMP} <> 0)", "quang duong 0 hoac khong phai boi nguyen vong"),
        (9, f"{d.D_STATUS} = 2", "robot dang chay"), (11, f"({ST} = 1) OR ({ST} = 2)", "dang quay: STOP truoc"), (8, moving, "dang xoay / can")]))
    b.s(sp_chain("TIGHTEN", base + [
        (6, pos_ok, "toc do dinh vi <= 0"),
        (10, f"(D{d.SP_D_DIST + 1} < 0) OR ((D{d.SP_D_DIST} = 0) AND (D{d.SP_D_DIST + 1} = 0))", "quang duong toi da phai > 0 (chi siet chieu thuan)"),
        (16, f"({TLIM} < 1) OR ({TLIM} > {d.SP_TLIM_MAX}) OR ({THOLD} < 1) OR ({THOLD} > 5) OR ({TRLX} < 0) OR ({TRLX} > {UPR // 12})", "gioi han torque / thoi gian giu / goc noi khong hop le"),
        (9, f"{d.D_STATUS} = 2", "robot dang chay"), (11, f"({ST} = 1) OR ({ST} = 2)", "dang quay: STOP truoc"), (8, moving, "dang xoay / can")]))
    b.s(f"{A} := {P} AND ({W} = 0);")
    b.s(f"IF {A} THEN D{d.SP_D_RES} := {d.RES_OK};\nELSIF {P} THEN D{d.SP_D_RES} := {d.RES_REJECT};    (* tu choi, ly do o D{d.SP_D_WHY} *)\nEND_IF;\n")
    b.c("RUN: JOG thuan (Y jog_f) / nguoc (Y jog_r), toc do Cd.17 = D510 (phai <= Pr.31). Doi toc do: STOP roi RUN lai (CHUA kiem Cd.17 co doi khi dang JOG)")
    b.s(f"IF {C['RUN_F']} AND {A} THEN {ST} := 1; END_IF;\nIF {C['RUN_R']} AND {A} THEN {ST} := 2; END_IF;")
    b.s(f"IF ({ST} = 1) OR ({ST} = 2) THEN\n    {G2(BF['cd17_jog_speed'])} := {SPD};\n    {G2(BF['cd17_jog_speed'] + 1)} := D{d.SP_D_SPEED + 1};\nEND_IF;\n")
    b.c("Mat heartbeat PC (M103) khi dang quay JOG -> giam toc dung (PC treo thi mui khoan khong quay mai)")
    b.s(f"IF {HBL} AND (({ST} = 1) OR ({ST} = 2)) THEN {ST} := 3; END_IF;\n")
    b.c("Cd.101 = 0 (dung Pr.17) cho moi lan chay thuong; chi TIGHTEN dat gioi han rieng. Dinh torque D%d tinh lai tu moi lan chay" % d.SP_D_TPEAK)
    b.s(f"IF {A} AND ({C['RUN_F']} OR {C['RUN_R']} OR {C['ALIGN']} OR {C['TURNS']}) THEN {CD101} := 0; END_IF;\n"
        f"IF {A} AND ({C['RUN_F']} OR {C['RUN_R']} OR {C['ALIGN']} OR {C['TURNS']} OR {C['TIGHTEN']}) THEN {PEAK} := 0; END_IF;")
    b.s(f"{TQ} := {G2(BF['md104_current'])};\n{TT} := {TQ};\nIF {TT} < 0 THEN {TT} := 0 - {TT}; END_IF;\nIF {BUSY} AND ({TT} > {PEAK}) THEN {PEAK} := {TT}; END_IF;\n")
    b.c("Ghi positioning data No.%d (INC 1 truc, ket thuc) roi yeu cau start. Moi lan can goc / xoay deu qua day" % d.SP_DATA_NO)
    wr = (f"    {G2(a0 + d.OFF_IDENT)} := 16#{ident:04X};\n    {G2(a0 + d.OFF_SPEED)} := {PSP};\n    {G2(a0 + d.OFF_SPEED + 1)} := D{d.SP_D_POSSPD + 1};\n"
          "    %s := %s;\n    %s := %s;\n" )
    b.c("ALIGN: chi di CHIEU THUAN. e = sai so co dau: |e| <= dung sai thi coi nhu da can (khong di chuyen); e > dung sai: di (chu ky - e); e < -dung sai: di -e")
    b.s(f"IF {C['ALIGN']} AND {A} AND (({ER} > {TOL}) OR ({ER} < -{TOL})) THEN\n"
        f"    IF {ER} > {TOL} THEN {REM} := {PER} - {ER}; ELSE {REM} := 0 - {ER}; END_IF;\n"
        + wr % (G2(a0 + d.OFF_ADDR), REM, G2(a0 + d.OFF_ADDR + 1), "0")
        + f"    {G2(BF['cd3_start_no'])} := {d.SP_DATA_NO};\n    {REQ} := TRUE;\n    {ALIGNING} := TRUE;\n    {ST} := 4;\n    D{d.SP_D_TICK} := 0;\nEND_IF;")
    b.s(f"IF {C['TURNS']} AND {A} THEN\n"
        + wr % (G2(a0 + d.OFF_ADDR), DST, G2(a0 + d.OFF_ADDR + 1), f"D{d.SP_D_DIST + 1}")
        + f"    {G2(BF['cd3_start_no'])} := {d.SP_DATA_NO};\n    {REQ} := TRUE;\n    {TURNING} := TRUE;\n    {ST} := 4;\n    D{d.SP_D_TICK} := 0;\nEND_IF;\n")
    b.c("TIGHTEN: INC thuan toi da D512..D513 voi torque gioi han D%d %%. M466 := 1 ngay khi nhan: goc cuoi la bat ky nen M463 phai = 0 cho toi khi PC kiem so vong, ghi D514 = goc moi roi ALIGN" % d.SP_D_TLIM)
    b.s(f"IF {C['TIGHTEN']} AND {A} THEN\n"
        + wr % (G2(a0 + d.OFF_ADDR), DST, G2(a0 + d.OFF_ADDR + 1), f"D{d.SP_D_DIST + 1}")
        + f"    {CD101} := {TLIM};\n    {G2(BF['cd3_start_no'])} := {d.SP_DATA_NO};\n    {REQ} := TRUE;\n    {NEEDAL} := TRUE;\n"
        f"    D{d.SP_D_TPOS0} := {G2(BF['md101_real'])};\n    D{d.SP_D_TPOS0 + 1} := {G2(BF['md101_real'] + 1)};\n"
        f"    D{d.SP_D_TPOS1} := {G2(BF['md101_real'])};\n    D{d.SP_D_TPOS1 + 1} := {G2(BF['md101_real'] + 1)};\n"
        f"    {TRES} := 0;\n    {CNT} := 0;\n    {PH} := 1;\n    {ST} := 4;\n    D{d.SP_D_TICK} := 0;\nEND_IF;\n")
    b.c("STOP: JOG tat (giam toc theo Pr), dang INC thi chot Y stop. Xong khi BUSY tat -> trang thai 0")
    b.s(f"IF {C['STOP']} AND {A} THEN\n    IF {ST} = 4 THEN {STOPL} := TRUE; END_IF;\n"
        f"    IF ({ST} = 1) OR ({ST} = 2) OR ({ST} = 4) THEN {ST} := 3; END_IF;\n    {ALIGNING} := FALSE;\n    {TURNING} := FALSE;\n    {REQ} := FALSE;\nEND_IF;")
    b.s(f"IF ({ST} = 3) AND (NOT {BUSY}) AND (NOT {REQ}) THEN {ST} := 0; END_IF;\nIF {STOPL} AND (NOT {BUSY}) AND (NOT {C['STOP']}) THEN {STOPL} := FALSE; END_IF;\n")
    b.c("M466 = can ALIGN lai: bat khi servo OFF / chua ON (goc Md.20 co the khong con dang tin: truc khong duoc giu, phanh luon nha); chi tat khi mot lenh ALIGN da xong co servo ON (dang trong dung sai thi tat ngay luc chap nhan lenh)")
    b.s(f"IF {C['ALIGN']} AND {A} AND {SVOK} AND ({ER} <= {TOL}) AND ({ER} >= -{TOL}) THEN {NEEDAL} := FALSE; END_IF;\n"
        f"IF ({ST} = 4) AND {BPREV} AND (NOT {BUSY}) AND (NOT {REQ}) AND {ALIGNING} AND {SVOK} AND ({ER} <= {TOL}) AND ({ER} >= -{TOL}) THEN {NEEDAL} := FALSE; END_IF;\n"
        f"IF NOT {SVOK} THEN {NEEDAL} := TRUE; END_IF;\n")
    b.c("Hoan thanh can goc / xoay: BUSY roi xuong. Kiem lai goc: ngoai dung sai -> trang thai 9 (mat dong bo / truot). Khong ap dung khi dang TIGHTEN (pha D%d khac 0)" % d.SP_D_TPH)
    b.s(f"IF ({ST} = 4) AND ({PH} = 0) AND {BPREV} AND (NOT {BUSY}) AND (NOT {REQ}) THEN\n    {ALIGNING} := FALSE;\n    {TURNING} := FALSE;\n"
        f"    IF ({ER} > {TOL}) OR ({ER} < -{TOL}) THEN {ST} := 9; ELSE {ST} := 0; END_IF;\nEND_IF;\n")
    b.c("TIGHTEN, moi lan quet chi doi 1 pha. Do lech = goc lenh D507 - goc that (Md.101), rut gon trong nua vong (dung ngay khi >= %d don vi nen khong bao gio qua nua vong)" % d.SP_TDROOP)
    b.s(f"IF ({ST} = 4) AND ({PH} > 0) THEN")
    b.s("\n".join("    " + ln for ln in mod_upr(G2(BF['md101_real'] + 1), G2(BF['md101_real']), TREAL).splitlines()))
    b.s(f"    {DRP} := {AN} - {TREAL};\n    IF {DRP} > {UPR // 2} THEN {DRP} := {DRP} - {UPR}; END_IF;\n    IF {DRP} < -{UPR // 2} THEN {DRP} := {DRP} + {UPR}; END_IF;")
    b.s("    (* Md.108 word 2 (G%d): b13 = torque limit, b12 = in-position; tach bit bang phep tru 16 bit, bo b15 / b14 truoc *)" % BF['md108_status'])
    b.s(f"    {TT} := {G2(BF['md108_status'])};\n    IF {TT} < 0 THEN {TT} := {TT} + 32767; {TT} := {TT} + 1; END_IF;\n    IF {TT} >= 16384 THEN {TT} := {TT} - 16384; END_IF;\n"
        f"    {TLIMB} := {TT} >= 8192;\n    IF {TT} >= 8192 THEN {TT} := {TT} - 8192; END_IF;\n    {INPOS} := {TT} >= 4096;")
    SLOW = f"({G2(BF['md103_speed'])} < {d.SP_TSLOW}) AND ({G2(BF['md103_speed'])} > -{d.SP_TSLOW})"
    b.s(f"    IF {PH} = 1 THEN    (* dang siet: cham = bit torque limit + truc dung, giu D{d.SP_D_THOLD} x 0,1 s; hoac lech qua lon *)\n"
        f"        IF {TLIMB} AND {SLOW} THEN\n            IF {M(d.M_TICK)} THEN {CNT} := {CNT} + 1; END_IF;\n        ELSE\n            {CNT} := 0;\n        END_IF;\n"
        f"        IF {BUSY} AND (NOT {REQ}) AND (({CNT} >= {THOLD}) OR ({DRP} >= {d.SP_TDROOP})) THEN\n            {STOPL} := TRUE;\n            {TRES} := 1;\n            {PH} := 2;\n"
        f"        ELSIF {BPREV} AND (NOT {BUSY}) AND (NOT {REQ}) THEN\n            {TRES} := 2;\n            {CNT} := 0;\n            {PH} := 4;\n        END_IF;")
    b.s(f"    ELSIF {PH} = 2 THEN    (* da dung: lui lenh = do lech + goc noi (het luc ep, khong lam long ren neu goc noi < do ro luc giac) *)\n"
        f"        IF (NOT {BUSY}) AND (NOT {STOPL}) AND (NOT {SP['start_done']}) THEN\n"
        f"            {REM} := 0 - {DRP} - {TRLX};\n            {CNT} := 0;\n            IF {REM} < 0 THEN\n"
        + "\n".join("            " + ln.strip() for ln in (wr % (G2(a0 + d.OFF_ADDR), REM, G2(a0 + d.OFF_ADDR + 1), "-1")).splitlines())
        + f"\n                {G2(BF['cd3_start_no'])} := {d.SP_DATA_NO};\n                {REQ} := TRUE;\n                {PH} := 3;\n            ELSE\n                {PH} := 4;\n            END_IF;\n        END_IF;")
    b.s(f"    ELSIF {PH} = 3 THEN\n        IF {BPREV} AND (NOT {BUSY}) AND (NOT {REQ}) THEN {PH} := 4; END_IF;")
    b.s(f"    ELSIF {PH} = 4 THEN    (* cho truc that bam kip (in-position, het lech, het cham torque) roi moi bao xong *)\n"
        f"        IF {INPOS} AND (NOT {TLIMB}) AND ({DRP} <= {TOL}) AND ({DRP} >= -{TOL}) THEN\n            D{d.SP_D_TANG} := {AN};\n            {CD101} := 0;\n            {PH} := 0;\n            {ST} := 0;\n"
        f"        ELSE\n            IF {M(d.M_TICK)} THEN {CNT} := {CNT} + 1; END_IF;\n            IF {CNT} >= {d.SP_TSETTLE} THEN\n"
        f"                IF {TRES} = 2 THEN\n                    {TRES} := 1;    (* cham dung luc het quang duong *)\n                    {PH} := 2;\n"
        f"                ELSE\n                    {TRES} := 3;\n                    {PH} := 0;\n                    {ST} := 9;\n                END_IF;\n            END_IF;\n        END_IF;\n    END_IF;")
    b.s(f"    D{d.SP_D_TPOS1} := {G2(BF['md101_real'])};\n    D{d.SP_D_TPOS1 + 1} := {G2(BF['md101_real'] + 1)};\nEND_IF;\n")
    b.c("Qua thoi gian (D521 x 0,1 s), mat an toan, mat servo khi dang quay / can: dung ngay + trang thai 9 (can RESET)")
    b.s(f"IF ({ST} = 4) AND (D{d.SP_D_TIMEOUT} > 0) THEN\n    IF {M(d.M_TICK)} AND (D{d.SP_D_TICK} < 32000) THEN D{d.SP_D_TICK} := D{d.SP_D_TICK} + 1; END_IF;\nELSE\n    D{d.SP_D_TICK} := 0;\nEND_IF;")
    b.s(f"{TMO} := ({ST} = 4) AND (D{d.SP_D_TIMEOUT} > 0) AND (D{d.SP_D_TICK} >= D{d.SP_D_TIMEOUT});")
    b.s(f"IF ({TMO} OR (NOT {SAFE}) OR ((NOT {SVOK}) AND (({ST} = 1) OR ({ST} = 2) OR ({ST} = 4)))) AND ({ST} <> 0) AND ({ST} <> 9) THEN\n    {ST} := 9;\n    {STOPL} := TRUE;\n    {ALIGNING} := FALSE;\n    {TURNING} := FALSE;\n    {REQ} := FALSE;\nEND_IF;")
    b.c("Nut STOP: dang JOG -> giam toc dung; dang can goc / xoay / siet -> 9 (KHONG ve 0: PC hieu 0 la da xoay xong)")
    b.s(f"IF M{d.M_STOPLATCH} THEN\n    IF ({ST} = 1) OR ({ST} = 2) THEN {ST} := 3; END_IF;\n    IF {ST} = 4 THEN {ST} := 9; END_IF;\n"
        f"    {ALIGNING} := FALSE;\n    {TURNING} := FALSE;\n    {REQ} := FALSE;\nEND_IF;")
    b.s(f"IF {ERR} AND ({ST} <> 9) THEN {ST} := 9; {ALIGNING} := FALSE; {TURNING} := FALSE; END_IF;")
    b.s(f"IF {STOPL} AND (NOT {BUSY}) AND (NOT {C['STOP']}) THEN {STOPL} := FALSE; END_IF;\n")
    b.c("STOP / loi / mat an toan / qua thoi gian khi dang TIGHTEN: bo pha, KHONG tu lui")
    b.s(f"IF {ST} <> 4 THEN {PH} := 0; END_IF;\n")
    b.c("RESET (lenh PC, hoac nut RESET khi dang loi): Cd.5 = 1 den khi X loi tat, roi trang thai 0")
    b.s(f"IF ({C['RESET']} AND {A}) OR (M{d.M_RESETP} AND ({ST} = 9)) THEN {RSTP} := TRUE; END_IF;")
    b.s(f"IF {RSTP} THEN\n    IF {ERR} THEN\n        {G2(BF['cd5_err_reset'])} := 1;\n    ELSE\n        {G2(BF['cd5_err_reset'])} := 0;\n        {ST} := 0;\n        {RSTP} := FALSE;\n    END_IF;\nEND_IF;\n")
    b.c("Ack CUOI CUNG: PC thay ack thi D503 / D504 da dung")
    b.s(f"IF {P} THEN D{d.SP_D_ACK} := D{d.SP_D_SEQ}; END_IF;\n")
    b.c("Dau ra QD75MH4 (khoi nay so huu moi Y cua U02): PLC READY, Servo ON, start, stop, JOG")
    b.s(f"{SP['plc_ready']} := SM400;")
    b.c("Servo ON (so tay QD75MH: Y1 = All axis servo ON; Cd.100 = 0 la Servo ON, 1 la Servo OFF, chi co hieu luc khi Y1 ON). Bat khi an toan + khong loi chot + QD75MH4 READY. Mat an toan / loi chot -> Y1 tat -> servo OFF (dung bang phanh dong). Servo ON chua thu tren may")
    b.s(f"{G2(BF['cd100_servo_off'])} := 0;")
    b.s(f"{SP['servo_on']} := {SAFE} AND (NOT {FLT}) AND {RDY};")
    b.s(f"IF {SP['start_done']} OR {ERR} THEN {REQ} := FALSE; END_IF;\n{SP['start']} := {REQ};")
    b.s(f"{SP['stop']} := {STOPL} OR M{d.M_STOPLATCH} OR ((NOT {SAFE}) AND {BUSY});")
    for key, code in (("jog_f", 1), ("jog_r", 2)):
        b.s(f"{SP[key]} := ({ST} = {code}) AND {SAFE} AND {RDY} AND (NOT {ERR}) AND {SVOK};    (* JOG {'thuan' if code == 1 else 'nguoc'} *)")
    b.s(f"{BPREV} := {BUSY};")
    return b


# ten file + loai cho tung ban. ban "il" = tat ca List (du an Simple); ban "st" = tat ca ST (du an Structured)
VARIANTS = {
    "il": ("ladder", [(p_in, "01_P_IN", "txt"), (p_safe, "02_P_SAFE", "txt"), (p_cmd, "03_P_CMD", "txt"), (p_traj, "04_P_TRAJ", "txt"),
                      (p_manual, "05_P_MANUAL", "txt"), (p_fault, "06_P_FAULT", "txt"), (p_out, "07_P_OUT", "txt")]),
    "st": ("st", [(st_in, "01_P_IN", "st"), (st_safe, "02_P_SAFE", "st"), (st_cmd, "03_P_CMD", "st"), (st_traj, "04_P_TRAJ", "st"),
                  (st_manual, "05_P_MANUAL", "st"), (st_fault, "06_P_FAULT", "st"), (st_out, "07_P_OUT", "st"),
                  (st_spindle, "08_P_SPINDLE", "st")]),
}
BLOCKS = [f for f, *_ in VARIANTS["il"][1]]


# ------------------------------------------------------------------ lint ----
def _written(blk):
    if getattr(blk, "is_st", False):
        return blk.written()
    from il_sim import parse, writes
    return [dev for k, t, _ in blk.lines if k == "i" for dev in writes(parse(t))]


def lint(blocks):
    """Moi Y, M, D, bo nho dem chi duoc ghi tu MOT khoi (tru bit yeu cau start M..6 duoc nhieu khoi dat, P_OUT nha)."""
    owner, bad = {}, []
    allowed = {d.m_req(n) for n in AX}
    allowed |= {G(B[n][k]) for n in AX for k in ("cd3_start_no", "cd5_err_reset")}     # lenh QD75 dung chung, loai tru nhau theo trang thai
    for blk in blocks:
        for dev in _written(blk):
            if dev in allowed or dev.startswith(("Z", "T")):
                continue
            if dev in owner and owner[dev] != blk.name:
                bad.append(f"{dev}: {owner[dev]} va {blk.name}")
            owner.setdefault(dev, blk.name)
    return owner, sorted(set(bad))


def main():
    rc = 0
    for var, (folder, items) in VARIANTS.items():
        out = HERE / folder
        if var == "il":
            (out / "chu_thich").mkdir(parents=True, exist_ok=True)
        blocks = []
        print(f"--- ban '{var}' -> {folder}/")
        for fn, name, ext in items:
            blk = fn()
            blk.name = name
            blocks.append(blk)
            (out / f"{name}.{ext}").write_text(blk.paste(), encoding="utf-8")
            if not getattr(blk, "is_st", False):
                (out / "chu_thich" / f"{name}.txt").write_text(blk.doc(), encoding="utf-8")
            print(f"{name}.{ext}: {sum(1 for k, *_ in blk.lines if k == 'i')} " + ("khoi lenh ST" if ext == "st" else "lenh"))
        owner, bad = lint(blocks)
        print("LINT: moi thiet bi ghi tu 1 khoi:", "DAT" if not bad else "LOI " + "; ".join(bad))
        rc |= bool(bad)
    return rc


if __name__ == "__main__":
    sys.exit(main())
