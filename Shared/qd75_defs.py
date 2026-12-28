"""Bang thiet bi DUY NHAT cho QD75D4 + Q10UDEH cua du an (generator ladder, PC, tai lieu cung doc o day).

Dia chi I/O doc tu ThuanMan_RobotCNC.gxw (I/O assignment): QD75D4 o slot 7, dau vao/ra 0A0, 32 diem
-> tin hieu X0A0.., Y0A0.. va bo nho dem U0A\\G...  (QD75MH4 o 020 trong project la module du, xem
Mitsubishi_Code/QD75D4_Cau_Hinh.md).

Truc QD75 (Axis 1..4) -> khop: Axis1 = J2, Axis2 = J1, Axis3 = J4, Axis4 = J3 (config.ini [drive] qd75_axis).
"""

IO_BASE = 0xA0
UNIT = "U0A"                 # = IO_BASE / 16 (hex) -> U0A\\G...
N_AXIS = 4

# ---------------------------------------------------------------- tin hieu I/O ----
def X(off):
    return f"X{IO_BASE + off:03X}"


def Y(off):
    return f"Y{IO_BASE + off:03X}"


def sig(axis):
    """Tin hieu I/O cua truc axis (1..4)."""
    i = axis - 1
    return dict(ready=X(0x0), err=X(0x8 + i), busy=X(0xC + i), start_done=X(0x10 + i), pos_done=X(0x14 + i),
                plc_ready=Y(0x0), stop=Y(0x4 + i), jog_f=Y(0x8 + 2 * i), jog_r=Y(0x9 + 2 * i), start=Y(0x10 + i))


# ---------------------------------------------------------- bo nho dem (word) ----
def G(addr):
    return f"{UNIT}\\G{addr}"


def buf(axis):
    """Dia chi bo nho dem (so nguyen) cua truc axis."""
    i = axis - 1
    return dict(md20_pos=800 + 100 * i,        # Md.20 current feed value (32 bit)
                md22_vel=804 + 100 * i,        # Md.22 feed rate (32 bit)
                md23_err=806 + 100 * i,        # Md.23 axis error No.
                md24_warn=807 + 100 * i,       # Md.24 axis warning No.
                md30_ext=816 + 100 * i,        # Md.30 external I/O signal: b6 = DOG, b4 = CHG (so tay SH-080058, CHUA doc tren may)
                cd3_start_no=1500 + 100 * i,   # Cd.3 positioning start No.
                cd5_err_reset=1502 + 100 * i,  # Cd.5 axis error reset
                cd17_jog_speed=1518 + 100 * i,  # Cd.17 JOG speed (32 bit)
                data1=2000 + 6000 * i)         # positioning data No.1: 10 word / data


def data_addr(axis, no):
    """Dia chi dau cua positioning data No.no (1..600) cua truc axis."""
    return buf(axis)["data1"] + 10 * (no - 1)


# Cau truc 1 positioning data (offset word): +0 identifier, +1 M code, +2 dwell,
#   +4/+5 toc do (Da.8), +6/+7 dia chi dich (Da.6)
OFF_IDENT, OFF_SPEED, OFF_ADDR = 0, 4, 6

# --------------------------------------------- positioning identifier (CHUA KIEM CHUNG) ----
# Da.1 b1-b0 (00 ket thuc, 01 lien tiep, 11 continuous path), Da.5 b3-b2, Da.3 b5-b4, Da.4 b7-b6,
# Da.2 b15-b8 (kieu dieu khien). Ma kieu dieu khien cho 4 truc (0x1A) la GIA DINH.
# Cach kiem chung 1 phut: Mitsubishi_Code/QD75D4_Cau_Hinh.md muc 6 (doc U0A\\G2000 trong monitor).
CTRL_ABS1 = 0x01
CTRL_INC1 = 0x02
CTRL_ABS4 = 0x1A
PAT_END, PAT_CONT, PAT_PATH = 0b00, 0b01, 0b11
ACC_NO, DEC_NO = 1, 1


def identifier(ctrl, pattern, acc=ACC_NO, dec=DEC_NO):
    return (ctrl << 8) | (dec << 6) | (acc << 4) | pattern


# ----------------------------------------------------------- thiet bi PLC (D / M) ----
# Truc 1: GIU NGUYEN theo chuong trinh co san (plc_comm.py dung): D100 dich, D102 toc do, D104 toc do VF1,
#         D200 vi tri, D202 van toc, M20 chay tuyet doi, M21 van toc, M22 dung, M23 reset loi.
# Truc 2..4: khoi moi, khong chong len truc 1, quy dao (M30..M32, D210..D227, D300, D1000..) va nhau.
CMD_D = {1: 100, 2: 110, 3: 120, 4: 130}      # +0 dich (32 bit), +2 toc do (32 bit), +4 toc do JOG (32 bit)
STAT_D = {1: 200, 2: 240, 3: 250, 4: 260}     # +0 vi tri (32 bit), +2 van toc (32 bit), +4 canh bao, +5 ma loi
M_BASE = {1: 20, 2: 40, 3: 50, 4: 60}         # +0 chay ABS, +2 dung, +3 reset loi, +4 JOG+, +5 JOG- (+1 de trong)
M_OFF_MOVE, M_OFF_STOP, M_OFF_RESET, M_OFF_JOGF, M_OFF_JOGR = 0, 2, 3, 4, 5


def dev(axis):
    c, s, m = CMD_D[axis], STAT_D[axis], M_BASE[axis]
    return dict(d_target=f"D{c}", d_speed=f"D{c + 2}", d_jog=f"D{c + 4}",
                d_pos=f"D{s}", d_vel=f"D{s + 2}", d_warn=f"D{s + 4}", d_err=f"D{s + 5}",
                m_move=f"M{m + M_OFF_MOVE}", m_stop=f"M{m + M_OFF_STOP}", m_reset=f"M{m + M_OFF_RESET}",
                m_jogf=f"M{m + M_OFF_JOGF}", m_jogr=f"M{m + M_OFF_JOGR}")


# Quy dao 4 truc noi suy (PLC V2, giao thuc D320)
D_STAGE, STAGE_WORDS, D_COUNT = 1000, 16, "D300"
D_STATUS = "D210"                    # D210 trang thai, D211 doan, D212..215 loi truc 1..4, D220..227 vi tri truc 1..4
D_SINGLE_DATA_NO = 600               # lenh 1 truc (truc 2..4) dung positioning data No.600 de khong de len quy dao
MAX_SEG = 590                        # quy dao dung No.1..590 (con 591..599 du phong)
PLC_IP, PLC_PORT = "192.168.250.52", 5010


# =====================================================================================
# PLC V2: giao thuc lenh PC <-> PLC, bit he thong, nap quy dao theo mieng (gen_plc.py sinh ladder tu day)
# =====================================================================================
# ---- PC -> PLC ----
D_CMD, D_SEQ = 320, 321            # ma lenh, so thu tu (PC +1 moi lenh moi) - ghi CUNG MOT lenh MC (2 word lien tiep)
D_REFAX = 327                      # truc QD75 (1..4) lam truc chuan cua quy dao (Pr.20 = 1), PC ghi truoc khi LOAD
D_TMO = 328                        # thoi gian toi da cho 1 lan chay quy dao (don vi 0.1 s), 0 = khong kiem tra
D_HB = 330                         # heartbeat: PC +1 moi <= 0.5 s
D_POSEXP, D_POSTOL = 340, 348      # vi tri mong doi 4 truc (D340..D347, 32 bit, THEO TRUC QD75) + dung sai (D348, 32 bit)
# ---- PLC -> PC ----
D_ACK, D_RES, D_WHY, D_SYS = 322, 323, 324, 325
D_HBCOPY, D_LOADED, D_NCH, D_TMP = 331, 332, 333, 334     # noi bo PLC (D334..D335 32 bit tam)
D_LIM = 350                        # D350..D365 bien tren / duoi dung sai 4 truc (noi bo)
CMD = dict(LOAD=1, RUN=2, STOP=3, RESET=4, CONFIRM=5)
RES_OK, RES_REJECT = 1, 9
WHY = {0: "khong", 1: "mat an toan phan cung (M100 = 0: E-stop / cua / alarm driver / QD75 chua READY / chua gan du dau vao)",
       2: "dang co loi chot (M139)", 3: "mat heartbeat PC", 4: "quy dao dang chay", 5: "QD75 dang BUSY",
       6: "so doan D300 ngoai 1..%d" % MAX_SEG, 7: "truc chuan D327 ngoai 1..4", 8: "chua nap quy dao (D210 != 1)",
       9: "chua xac nhan goc (M104 = 0)", 10: "co loi truc QD75", 11: "vi tri hien tai lech vi tri mong doi",
       12: "dang nap quy dao", 13: "ma lenh la",
       14: "che do cum ga (D520 = 1) ma spindle chua dung / chua can goc (M463 = 0) - ban ST co 08_P_SPINDLE",
       15: "nut STOP dang nhan / dut day, hoac con chot STOP (M323): nha nut roi RESET"}
SYS = {0: "KHONG AN TOAN", 1: "an toan, chua xac nhan goc", 3: "SAN SANG", 4: "DANG CHAY", 9: "LOI"}
CHUNK = 50                         # so doan chep moi chu ky quet (tranh WDT)

# ---- bit he thong ----
M_SAFE, M_AUTO, M_MANUAL = 100, 101, 102        # an toan phan cung / cho phep chay tu dong / cho phep tay
M_HBLOST, M_HOMED, M_HBCHG = 103, 104, 106
M_STOPL, M_STOPREQ = 107, 108                    # chot dung quy dao, yeu cau dung (1 chu ky)
M_IN_ESTOP, M_IN_DOOR = 110, 111                 # 1 = OK (alias dau vao, xem IO_MAP)
M_IN_ALARM = {1: 112, 2: 113, 3: 114, 4: 115}    # theo truc QD75 (1 = co alarm)
M_RSTPEND = 118                                  # dang cho loi truc het sau RESET (Cd.5 duoc ghi lai moi chu ky)
M_IO_OK = 116                                    # 1 = da gan du dau vao an toan (ladder chi bat khi IO_MAP day du)
M_F_ESTOP, M_F_DOOR, M_F_ALARM, M_F_AXERR, M_F_TMO, M_F_ANY = 120, 121, 122, 126, 128, 139   # M122..M125 alarm truc 1..4
M_PEND, M_ACC = 200, 209                         # co lenh moi, lenh duoc chap nhan
M_C = {"LOAD": 201, "RUN": 202, "STOP": 203, "RESET": 204, "CONFIRM": 205}
M_LOADING, M_ANYBUSY, M_ANYERR, M_POSOK = 210, 216, 217, 230
M_BUSYPREV = 218                                # (ban ST) BUSY o chu ky truoc, de bat canh xuong
D_LOOP = 336                                    # (ban ST) bien dem vong FOR chep quy dao
M_TICK, M_TICKPREV, M_BORROW = 219, 220, 221   # (ban ST) xung 0,1 s (SM410), nho SM410, muon (so sanh vi tri)
M_MPREV = 300                                   # (ban ST) M300..M311: nho nut chay tay chu ky truoc (3 nut x 4 truc) de bat canh len
D_HBTICK, D_RUNTICK, D_RSTTICK = 337, 338, 339  # (ban ST) bo dem xung 0,1 s: heartbeat, qua thoi gian chay, cho reset
D_T1, D_T2 = 370, 371                           # (ban ST) bien tam so sanh vi tri 32 bit bang phep 16 bit
M_POSAX = {1: 241, 2: 242, 3: 243, 4: 244}
# ---- 3 nut cung START / STOP / RESET o chan DOG cua QD75D4 (ban ST, 2026-12-28; CHUA thu tren may) ----
# Md.30 bit 6. STOP = NC (nha 1, nhan / dut day 0); START, RESET = NO (nhan 1). Dung khi Pr.22 bit 6 = 0. KHONG chay OPR khi DOG la nut.
BTN_AXIS = dict(STOP=1, START=2, RESET=3)        # truc QD75: 1A3, 1B3, 2A3
D_BTNST, D_BTNHOME = 380, 381                    # D380 = 100 + 1 STOP + 2 START + 4 RESET dang nhan (0 = chuong trinh cu); D381 = bo dem yeu cau ve HOME
D_BTNTMP, D_BTNSET, D_BTNHOLD = 382, 383, 384    # noi bo: tach bit, on dinh sau bat nguon / STOP (0,1 s), thoi gian giu RESET (0,1 s)
BTN_SETTLE, BTN_HOLD = 5, 20                     # x 0,1 s
M_BSTOP, M_BSTART, M_BRESET = 320, 321, 322      # muc nut (1 = dang nhan)
M_STOPLATCH = 323                                # chot STOP: chan moi lenh chay; KHONG vao M139 (giu servo spindle) va KHONG dung M100 (giu goc)
M_STARTP, M_RESETP = 324, 325                    # xung 1 chu ky quet: START / RESET duoc nhan
M_STARTPREV, M_RSTARM, M_HOMEREQ = 326, 327, 328
T_HB, T_RUN, T_RST = 10, 11, 12                             # T10 = heartbeat (1 s), T11 = qua thoi gian chay


def m_slatch(axis):
    return f"M{M_BASE[axis] + 1}"                # chot dung tay cua truc (P_MANUAL), Y stop do P_OUT ghi


def m_req(axis):
    return f"M{M_BASE[axis] + 6}"                # yeu cau start truc (nhieu noi dat, P_OUT nha va xuat Y start)


# Dau vao that -> alias. None = CHUA GAN (dien theo mach dien thuc te truoc khi chay that, xem CAU_TRUC_CODE_PLC.md).
IO_MAP = dict(estop_ok=None, door_closed=None, alarm_1=None, alarm_2=None, alarm_3=None, alarm_4=None)


# =====================================================================================
# SPINDLE: servo MR-J3-10B (SSCNET) + QD75MH4 (module thu 2, cung khung voi Q10UDEH va QD75D4)  [them 2026-12-17]
# =====================================================================================
# Theo yeu cau nguoi dung 2026-12-17: dau khoan do servo MR-J3-10B dieu khien qua SSCNET, QD75MH4 gan lien bus voi CPU.
# QD75MH4 CHI dung Axis 1 cho spindle (Axis 2..4 de trong). KHONG phai khop robot (robot van 4 bac, J1..J4 qua QD75D4).
# NHUNG GI CHUA KIEM CHUNG tren thiet bi (suy luan tu bo cuc QD75D4 o tren, doc lai so tay QD75MH4 truoc khi nap):
#   - I/O dau 020 (U02): ghi trong .gxw (Mitsubishi_Code/QD75D4_Cau_Hinh.md dong "Slot 2"), truoc day la module du.
#   - bo cuc X/Y va bo nho dem cua QD75MH4 GIONG QD75D4 (Md.20 = 800, Cd.3 = 1500, Cd.5 = 1502, Cd.17 = 1518, data No.1 = 2000).
#     2026-12-17: DA DOI CHIEU so tay QD75MH (qua NotebookLM cua nguoi dung; trich dan, khong co so trang) cho: Md.20 / 21 / 23 / 24 / 26 / 35,
#     Cd.3 / 5 / 16 / 17, Cd.100 = 1551, Md.108 = 876, data No.1 = 2000 + 10 * (no - 1), Y0 / X0 / Y4 / Y8 / Y9 / Y10 / X8 / XC / X10 / X14, Y1 = All axis servo ON.
#     Md.20 = 800 con DO tren may (Buffer Memory Batch Monitor). CON CHUA KIEM tren may: cac Y / X con lai, ma identifier (bit Da.1..Da.4), SERVO ON that.
#   - ma kieu dieu khien INC 1 truc = 0x02 (da dung cho truc 1 o tren), JOG dung tin hieu Y jog + Cd.17.
SP_IO_BASE = 0x20
SP_UNIT = "U02"                       # = SP_IO_BASE / 16 (hex): bo nho dem viet U02\G<so>
SP_UNIT_KEY = 2 * 1_000_000               # CHI cho bo gia lap: khoa bo nho dem cua unit 2 (xem il_sim.G_UNIT_STRIDE)
SP_AXIS = 1                           # Axis cua QD75MH4 noi servo MR-J3-10B
SP_UPR = 10000                        # don vi lenh / 1 vong spindle (Pr.2 = xung encoder / vong, Pr.3 = SP_UPR). Doi tu 16384 ngay 2026-12-17 theo yeu cau nguoi dung
SP_MIN_PERIOD = SP_UPR // 8           # chu ky can goc nho nhat (rut gon mod bang <= 8 buoc cong tru)
# Goc suy ra tu CA HAI word cua Md.20 bang phep 16 bit (xem st_spindle trong gen_plc.py): moi gia tri trung gian < 2 * SP_UPR phai <= 32767.
# 360 / 180 / 90 / 45 do phai chia nguyen ra don vi.
assert SP_UPR <= 16383 and all(SP_UPR * k % 360 == 0 for k in (360, 180, 90, 45)), "SP_UPR khong hop le (<= 16383, chia nguyen cho chu ky 360/180/90/45)"


def spX(off):
    return f"X{SP_IO_BASE + off:03X}"


def spY(off):
    return f"Y{SP_IO_BASE + off:03X}"


def sp_sig():
    """Tin hieu I/O cua truc spindle (Axis 1 cua QD75MH4) - cung bo cuc QD75D4 (suy luan)."""
    return dict(ready=spX(0x0), err=spX(0x8), busy=spX(0xC), start_done=spX(0x10), pos_done=spX(0x14),
                plc_ready=spY(0x0), servo_on=spY(0x1), stop=spY(0x4), jog_f=spY(0x8), jog_r=spY(0x9), start=spY(0x10))


def spG(addr):
    return f"{SP_UNIT}\\G{addr}"


def sp_buf():
    """Bo nho dem truc spindle (cung dia chi nhu truc 1 cua QD75D4, module khac)."""
    return dict(md20_pos=800, md23_err=806, md26_status=809, md108_servo=876, cd3_start_no=1500, cd5_err_reset=1502, cd17_jog_speed=1518,
                cd100_servo_off=1551, data1=2000,
                # siet ren theo torque (so tay QD75MH IB(NA)-0300117-B, trang PDF 244 / 248 / 272; CHUA doc / ghi tren may):
                md101_real=850, md103_speed=854, md104_current=856, md108_status=877, cd101_torque=1552)


SP_DATA_NO = 1                        # positioning data No.1 (INC) dung cho can goc / xoay N vong
SP_PERIODS = tuple(SP_UPR * k // 360 for k in (360, 180, 90, 45))   # chu ky can duoc phep = (10000, 5000, 2500, 1250); 60 do khong nguyen (10000 / 6) -> khong dung

# ---- thiet bi PLC (D / M) cua chuong trinh 08_P_SPINDLE: khoi moi D500..D559, M450..M479, khong chong D100..D371 / D1000.. / M20..M311 ----
SP_D_CMD, SP_D_SEQ, SP_D_ACK, SP_D_RES, SP_D_WHY = 500, 501, 502, 503, 504      # PC ghi D500, D501 CUNG MOT lenh MC
SP_D_STATE, SP_D_ERRU, SP_D_ANGLE = 505, 506, 507                                # trang thai, sai so can (don vi, co dau), goc hien tai (0..UPR-1)
SP_D_SPEED, SP_D_DIST = 510, 512                                                 # toc do quay JOG (don vi/s, 32 bit D510..511), quang duong INC (don vi, 32 bit D512..513)
SP_D_OFFSET, SP_D_PERIOD, SP_D_TOL = 514, 515, 516                              # goc luc giac (0..chu ky-1), chu ky can (don vi), dung sai (don vi)
SP_D_POSSPD = 518                                                               # toc do DINH VI khi can goc / xoay N vong (don vi/s, 32 bit D518..519)
SP_D_RACKREQ = 520                                                              # PC ghi 1 khi se vao cum ga: robot RUN chi duoc khi spindle dung + can goc
SP_D_SVST = 523                                                                  # PLC chep Md.26 (trang thai hoat dong truc, word; 21 = Servo OFF, 20 = servo chua noi / mat nguon) de PC doc
SP_D_TIMEOUT, SP_D_TICK = 521, 522                                              # thoi gian toi da 1 lan can / xoay (0,1 s; 0 = khong kiem tra), bo dem noi bo
SP_D_LOOP, SP_D_TMP, SP_D_ANG0, SP_D_REM = 530, 531, 532, 533                   # bien noi bo: vong FOR, goc tho, goc mod chu ky, quang duong can
SP_D_HM, SP_D_LM = 534, 535                                                     # bien noi bo: word cao / thap rut gon mod SP_UPR (rut gon 32 bit bang phep 16 bit)
# --- siet ren theo torque (lenh TIGHTEN = 7, 2026-12-27). D540..D542 PC ghi; D543..D559 PLC ghi ---
SP_D_TLIM, SP_D_THOLD, SP_D_TRELAX = 540, 541, 542                               # gioi han torque (%, 1..100), giu bao lau moi tinh la cham (x 0,1 s), goc noi sau khi cham (don vi)
SP_D_TPH, SP_D_TCNT, SP_D_TRES = 543, 544, 545                                   # pha (0 = khong siet), bo dem 0,1 s, ket qua (SP_TRES)
SP_D_TQ, SP_D_TPEAK, SP_D_TDROOP = 546, 547, 548                                 # dong motor Md.104 (0,1 %), dinh |Md.104| cua lan chay gan nhat, do lech lenh - that (don vi, co dau, chi luc siet)
SP_D_TTMP, SP_D_TANG = 549, 554                                                  # bien noi bo; goc lenh D507 luc siet xong (don vi)
SP_D_TPOS0, SP_D_TPOS1 = 550, 552                                                # vi tri THAT Md.101 luc bat dau / luc xong (32 bit)
SP_D_TREAL = 555                                                                 # goc that (Md.101 mod SP_UPR)
SP_D_VER = 559                                                                   # phien ban chuong trinh spindle: >= 2 co lenh TIGHTEN (ban cu: 0)
SP_VER = 2
SP_TLIM_MAX = 100                                                                # % tran cung trong PLC: MR-J3 > 100 % o <= 30 v/ph lap lai co the hong driver (so tay trang 197)
SP_TSLOW = 50                                                                    # 0,1 v/ph: |Md.103| nho hon = coi la dung
SP_TDROOP = 1500                                                                 # don vi (54 do): lech lon the nay = ket, du chua thay bit torque limit
SP_TSETTLE = 20                                                                  # x 0,1 s: cho het lech sau khi dung / lui
SP_TRES = {0: "chua xong", 1: "da cham (siet chat)", 2: "het so vong toi da ma chua cham", 3: "khong xoa duoc do lech (con ket)"}
SP_CMD = dict(RUN_F=1, RUN_R=2, STOP=3, ALIGN=4, TURNS=5, RESET=6, TIGHTEN=7)
SP_MD26 = {-2: "cho tung buoc", -1: "loi", 0: "cho (standby)", 1: "dung", 3: "JOG", 8: "dieu khien vi tri", 20: "servo chua noi / mat nguon servo", 21: "Servo OFF"}   # Md.26 (so tay QD75MH, trich qua NotebookLM)
SP_STATE = {0: "dung (ranh)", 1: "quay THUAN (JOG)", 2: "quay NGUOC (JOG)", 3: "dang giam toc / dung", 4: "dang can goc / xoay N vong", 9: "LOI (can RESET)"}
SP_WHY = {0: "khong", 1: "mat an toan phan cung (M100 = 0)", 2: "dang co loi chot (M139)", 3: "mat heartbeat PC",
          4: "QD75MH4 chua READY (X020)", 5: "co loi truc spindle", 6: "toc do <= 0 (D510 hoac D518)", 7: "doi chieu quay khi chua dung",
          8: "spindle dang giam toc / can goc / xoay (dung xong roi gui)", 9: "robot dang chay quy dao (D210 = 2)",
          10: "quang duong D512 bang 0 hoac khong phai boi nguyen cua 1 vong (%d)" % SP_UPR, 11: "spindle dang quay: STOP truoc",
          12: "ma lenh la", 13: "chu ky can D515 khong thuoc %s, hoac goc luc giac D514 ngoai [0, chu ky)" % (SP_PERIODS,),
          14: "dang o che do cum ga (D520 = 1): khong cho spindle quay tu do",
          15: "servo chua ON (Md.26 = 21 hoac 20): cho Servo ON, kiem nguon mach chinh servo, LED servo, loi truc",
          16: "gioi han torque D540 ngoai 1..%d %%, hoac D541 / D542 khong hop le" % SP_TLIM_MAX,
          17: "nut STOP dang nhan / dut day, hoac con chot STOP (M323): nha nut roi RESET"}
(M_SP_PEND, M_SP_ACC, M_SP_CRF, M_SP_CRR, M_SP_CST, M_SP_CAL, M_SP_CTU, M_SP_CRS) = range(450, 458)   # co lenh moi, chap nhan, tung lenh
M_SP_ALIGNING, M_SP_TURNING, M_SP_REQ, M_SP_STOPL, M_SP_BUSYPREV, M_SP_ALIGNED = 458, 459, 460, 461, 462, 463
M_SP_RSTPEND, M_SP_TMO = 464, 465                                                # cho loi het sau RESET, qua thoi gian
M_SP_NEEDAL = 466                                                                # can ALIGN lai: servo da OFF (hoac vua cap dien) tu lan ALIGN cuoi; khi 1 thi M463 (da can) = 0
M_SP_CTI, M_SP_TLIMB, M_SP_INPOS = 468, 469, 470                                  # lenh TIGHTEN; Md.108 b13 (dang cham gioi han torque), b12 (in-position)
