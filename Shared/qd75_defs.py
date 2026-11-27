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
       12: "dang nap quy dao", 13: "ma lenh la"}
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
T_HB, T_RUN, T_RST = 10, 11, 12                             # T10 = heartbeat (1 s), T11 = qua thoi gian chay


def m_slatch(axis):
    return f"M{M_BASE[axis] + 1}"                # chot dung tay cua truc (P_MANUAL), Y stop do P_OUT ghi


def m_req(axis):
    return f"M{M_BASE[axis] + 6}"                # yeu cau start truc (nhieu noi dat, P_OUT nha va xuat Y start)


# Dau vao that -> alias. None = CHUA GAN (dien theo mach dien thuc te truoc khi chay that, xem CAU_TRUC_CODE_PLC.md).
IO_MAP = dict(estop_ok=None, door_closed=None, alarm_1=None, alarm_2=None, alarm_3=None, alarm_4=None)
