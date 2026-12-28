"""Bo gia lap List (mnemonic) Q-series: chay CHINH cac file ladder gen_plc.py sinh ra, khong can PLC / GX Works2.

Chi ho tro tap lenh ma gen_plc.py dung (neu gap lenh la -> bao loi ro, khong doan):
  LD LDI AND ANI OR ORI LDP LDF | ANB ORB | LD/AND/OR + (= <> < <= > >=) 16 bit, them D (32 bit) |
  OUT SET RST | MOV MOVP DMOV BMOV | + - (2 va 3 toan hang) * (16 bit -> 32 bit) D+ D- | FOR NEXT | CALL RET FEND END | nhan Pn
Thiet bi: X Y M (bit, X / Y thap luc phan), T (bo dem 100 ms), D (word), Z0.. (chi so), K H, SM400 / SM402,
bo nho dem U0A\\Gn (+ chi so Z).  Day KHONG phai trinh bien dich GX Works2: no kiem LOGIC, khong kiem tra cu phap that.
"""
import re
import struct

CMP = {"=": lambda a, b: a == b, "<>": lambda a, b: a != b, "<": lambda a, b: a < b,
       "<=": lambda a, b: a <= b, ">": lambda a, b: a > b, ">=": lambda a, b: a >= b}
OUTPUTS = {"OUT", "SET", "RST", "MOV", "MOVP", "DMOV", "BMOV", "+", "-", "*", "D+", "D-", "CALL", "FOR"}
DEST_LAST = {"MOV", "MOVP", "DMOV", "BMOV", "+", "-", "*", "D+", "D-"}


class ILError(Exception):
    pass


def parse(line):
    """'LD<> D321 D322' -> ('LD<>', ['D321', 'D322'])"""
    line = line.split(";")[0].strip()
    if not line:
        return None
    p = line.split()
    return p[0].upper(), p[1:]


def writes(inst):
    """Thiet bi ma lenh ghi (bo chi so Z): dung cho lint."""
    if not inst:
        return []
    op, a = inst
    if op in ("OUT", "SET", "RST"):
        return [_base(a[0])]
    if op in DEST_LAST:
        return [_base(a[-1])]
    return []


def _base(x):
    return re.sub(r"Z\d+$", "", x) if not x.startswith("Z") else x


def i16(x):
    x &= 0xFFFF
    return x - 0x10000 if x & 0x8000 else x


def i32(lo, hi):
    return struct.unpack("<i", struct.pack("<HH", lo & 0xFFFF, hi & 0xFFFF))[0]


G_UNIT_STRIDE = 1_000_000                     # khoang cach dia chi bo nho dem giua cac module (xem PLC._addr)
_ADDR_CACHE = {}                              # op -> (kieu, dia chi goc, Z): chi nho phan tich chuoi, khong nho gia tri Z
_CONST_CACHE = {}                             # op -> int hang K/H hoac None
_MISS = object()


class PLC:
    """Bo nho + may chay List. `qd75` (tuy chon) co ham step(plc, ms) goi truoc moi chu ky quet."""

    def __init__(self, programs, scan_ms=10.0, qd75=None):
        self.prog = []                  # danh sach lenh da parse (cac file noi tiep theo thu tu quet; moi file ket thuc bang END)
        self.label = {}
        for text in programs:
            if isinstance(text, tuple) and text[0] == "ST":          # ("ST", ma nguon) -> chay bang st_sim
                import st_sim
                self.prog.append(("ST", st_sim.parse(text[1])))
                self.prog.append(("END", []))
                continue
            for ln in text.splitlines():
                ins = parse(ln)
                if not ins:
                    continue
                if re.fullmatch(r"P\d+", ins[0]) and not ins[1]:
                    self.label[ins[0]] = len(self.prog)
                    self.prog.append(("LABEL", []))
                else:
                    self.prog.append(ins)
            self.prog.append(("END", []))          # moi chuong trinh mot END
        self.bit = {}                   # X Y M, T contact, SM
        self.w = {}                     # D word (unsigned 16)
        self.g = {}                     # bo nho dem
        self.z = {}
        self.tval = {}                  # T: thoi gian tich luy (ms)
        self.prev = {}                  # nho canh cho tung vi tri lenh
        self.scan_ms, self.t_ms, self.scans = scan_ms, 0.0, 0
        self.qd75 = qd75
        self.ncall = 0

    # ---- toan hang ----
    def _idx(self, op):
        m = re.fullmatch(r"(.*?)(Z(\d+))?", op)
        base, z = m.group(1), m.group(3)
        return base, (i16(self.z.get(int(z), 0)) if z is not None else 0)

    @staticmethod
    def _addr_static(op):
        """Phan tinh cua _addr (chi phu thuoc chuoi op): -> (kieu, dia chi goc, so thanh ghi Z hoac None). Ket qua duoc nho."""
        r = _ADDR_CACHE.get(op)
        if r is not None:
            return r
        if op.upper().startswith("U"):
            mm = re.fullmatch(r"U0?([0-9A-F]+)\\G(\d+)(Z\d+)?", op.upper())
            if not mm:
                raise ILError(f"toan hang bo nho dem la: {op}")
            z = re.fullmatch(r"(.*?)(Z(\d+))?", op).group(3)              # nhu _idx(op)
            unit = int(mm.group(1), 16)
            # module khac U0A (QD75D4) -> dia chi cong them unit * 1_000_000 de bo nho dem cua 2 module khong de len nhau
            r = ("G", int(mm.group(2)) + (0 if unit == 0xA else unit * G_UNIT_STRIDE), None if z is None else int(z))
        elif re.fullmatch(r"Z\d+", op):
            r = ("Z", int(op[1:]), None)
        else:
            m = re.fullmatch(r"(.*?)(Z(\d+))?", op)                       # nhu _idx(op)
            base, z = m.group(1), m.group(3)
            if not (base.startswith("D") and base[1:].isdigit()):
                raise ILError(f"toan hang word la: {op}")
            r = ("D", int(base[1:]), None if z is None else int(z))
        _ADDR_CACHE[op] = r
        return r

    def _addr(self, op):
        """-> (kieu, dia chi): kieu 'D' | 'G' | 'Z'. Gia tri thanh ghi Z doc lai MOI lan goi (chi phan tich chuoi duoc nho)."""
        kind, a, z = self._addr_static(op)
        return kind, (a if z is None else a + i16(self.z.get(z, 0)))

    def _store(self, kind):
        return self.w if kind == "D" else (self.g if kind == "G" else self.z)

    @staticmethod
    def _const(op):
        """Hang K / H -> int (chua cat 16 bit), khong phai hang -> None. Ket qua duoc nho."""
        r = _CONST_CACHE.get(op, _MISS)
        if r is _MISS:
            r = int(op[1:], 16 if op[0] == "H" else 10) if (op[0] in "KH" and re.fullmatch(r"[KH][0-9A-F-]+", op)) else None
            _CONST_CACHE[op] = r
        return r

    def rd(self, op):
        c = self._const(op)
        if c is not None:
            return i16(c)
        k, a = self._addr(op)
        return i16(self._store(k).get(a, 0))

    def rd32(self, op):
        c = self._const(op)
        if c is not None:
            return c
        k, a = self._addr(op)
        s = self._store(k)
        return i32(s.get(a, 0), s.get(a + 1, 0))

    def wr(self, op, v):
        k, a = self._addr(op)
        self._store(k)[a] = int(v) & 0xFFFF

    def wr32(self, op, v):
        k, a = self._addr(op)
        lo, hi = struct.unpack("<HH", struct.pack("<i", ((int(v) + 2 ** 31) % 2 ** 32) - 2 ** 31))
        s = self._store(k)
        s[a], s[a + 1] = lo, hi

    def bit_get(self, op):
        op = op.upper()
        if op == "SM400":
            return True
        if op == "SM402":
            return self.scans == 0
        if op == "SM410":                                   # xung 0,1 s: 50 ms bat / 50 ms tat
            return int(self.t_ms // 50) % 2 == 1
        return bool(self.bit.get(op, False))

    def bit_set(self, op, v):
        self.bit[op.upper()] = bool(v)

    # ---- mot chu ky quet ----
    def scan(self):
        if self.qd75 is not None:
            self.qd75.step(self, self.scan_ms)
        pc, acc, stack, ret, loops = 0, False, [], [], []
        ended = True
        steps = 0
        n = len(self.prog)
        while pc < n:
            steps += 1
            if steps > 400000:
                raise ILError("qua nhieu lenh trong 1 chu ky (vong lap vo han?)")
            op, a = self.prog[pc]
            site = pc
            pc += 1
            if op in ("LABEL",):
                continue
            if op == "ST":
                import st_sim
                st_sim.run(self, a)
                stack, acc, ended = [], False, True
                continue
            if op in ("END", "FEND"):
                if op == "FEND" or not ret:
                    # FEND: ket thuc chuong trinh chinh -> nhay toi END cua chuong trinh nay
                    if op == "FEND":
                        while self.prog[pc - 1][0] != "END":
                            pc += 1
                    ended = True
                    stack, acc = [], False
                continue
            if op == "RET":
                if not ret:
                    raise ILError("RET ngoai chuong trinh con")
                pc = ret.pop()
                continue
            if op == "NEXT":
                cnt, start = loops[-1]
                if cnt - 1 > 0:
                    loops[-1] = (cnt - 1, start)
                    pc = start
                else:
                    loops.pop()
                continue
            # --- tiep diem ---
            base = op
            m = re.fullmatch(r"(LD|AND|OR)(D?)(=|<>|<=|>=|<|>)", op)
            if op in ("LD", "LDI", "AND", "ANI", "OR", "ORI", "LDP", "LDF") or m:
                if m:
                    f = self.rd32 if m.group(2) else self.rd
                    val = CMP[m.group(3)](f(a[0]), f(a[1]))
                    kind = m.group(1)
                elif op in ("LDP", "LDF"):
                    cur = self.bit_get(a[0])
                    pr = self.prev.get(site, False)
                    self.prev[site] = cur
                    val = (cur and not pr) if op == "LDP" else (pr and not cur)
                    kind = "LD"
                else:
                    cur = self.bit_get(a[0])
                    val = (not cur) if op in ("LDI", "ANI", "ORI") else cur
                    kind = {"LD": "LD", "LDI": "LD", "AND": "AND", "ANI": "AND", "OR": "OR", "ORI": "OR"}[op]
                if kind == "LD":
                    if ended:
                        stack = []
                    else:
                        stack.append(acc)
                    acc, ended = val, False
                elif kind == "AND":
                    acc = acc and val
                else:
                    acc = acc or val
                continue
            if op == "ANB":
                acc = stack.pop() and acc
                continue
            if op == "ORB":
                acc = stack.pop() or acc
                continue
            # --- lenh dau ra ---
            ended = True
            if op == "OUT":
                if a[0].upper().startswith("T"):
                    t = a[0].upper()
                    preset = self.rd(a[1]) * 100.0
                    if acc:
                        self.tval[t] = self.tval.get(t, 0.0) + self.scan_ms
                    else:
                        self.tval[t] = 0.0
                    self.bit[t] = acc and self.tval[t] >= preset
                else:
                    self.bit_set(a[0], acc)
            elif op == "SET":
                if acc:
                    self.bit_set(a[0], True)
            elif op == "RST":
                if acc:
                    self.bit_set(a[0], False)
            elif op in ("MOV", "DMOV", "MOVP", "DMOVP"):
                run = acc
                if op.endswith("P"):
                    run = acc and not self.prev.get(site, False)
                    self.prev[site] = acc
                if run:
                    if op.startswith("D"):
                        self.wr32(a[1], self.rd32(a[0]))
                    else:
                        self.wr(a[1], self.rd(a[0]))
            elif op == "BMOV":
                if acc:
                    k, s0 = self._addr(a[0])
                    k2, d0 = self._addr(a[1])
                    cnt = self.rd(a[2])
                    for j in range(cnt):
                        self._store(k2)[d0 + j] = self._store(k).get(s0 + j, 0)
            elif op in ("+", "-", "D+", "D-"):
                if acc:
                    wide = op.startswith("D")
                    rd, wrf = (self.rd32, self.wr32) if wide else (self.rd, self.wr)
                    s1, s2, dst = (a[0], a[1], a[2]) if len(a) == 3 else (a[1], a[0], a[1])
                    if len(a) == 2:                      # D = D op S
                        x, y = rd(a[1]), rd(a[0])
                    else:
                        x, y = rd(s1), rd(s2)
                    wrf(dst, x + y if op.endswith("+") else x - y)
            elif op == "*":
                if acc:
                    self.wr32(a[2], self.rd(a[0]) * self.rd(a[1]))
            elif op == "FOR":
                if acc:
                    loops.append((max(self.rd(a[0]), 1), pc))        # Q CPU: n <= 0 van chay 1 lan
                else:
                    depth = 1
                    while depth:
                        o = self.prog[pc][0]
                        depth += o == "FOR"
                        depth -= o == "NEXT"
                        pc += 1
            elif op in ("CALL", "CALLP"):
                run = acc
                if op == "CALLP":
                    run = acc and not self.prev.get(site, False)
                    self.prev[site] = acc
                if run:
                    ret.append(pc)
                    pc = self.label[a[0].upper()]
                    self.ncall += 1
            else:
                raise ILError(f"lenh chua ho tro: {op} {' '.join(a)}")
        self.scans += 1
        self.t_ms += self.scan_ms
