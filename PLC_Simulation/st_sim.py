"""Bo thong dich tap con ST (Structured Text) de chay CHINH cac file .st gen_plc.py sinh ra tren bo nho PLC cua il_sim.

Tap con ho tro (neu gap thu khac -> bao loi ro, khong doan):
  gan  :=  | IF .. THEN .. ELSIF .. ELSE .. END_IF | FOR v := a TO b DO .. END_FOR
  goi lenh: MOV(TRUE, s, d)  DMOV(TRUE, s, d)  BMOV(TRUE, s, d, n)   (tham so dau la EN)
  bieu thuc: OR AND NOT = <> < <= > >= + - *  ( ) so thap phan, 16#hex, TRUE FALSE, thiet bi truc tiep (D M X Y T SM Z U0A\\Gn..)
Do uu tien toan tu theo IEC 61131-3 (NOT cao hon * cao hon + cao hon so sanh cao hon AND cao hon OR).
Day KHONG phai trinh bien dich GX Works2: no kiem LOGIC, khong kiem tra cu phap that.
"""
import operator
import re

KEYWORDS = {"IF", "THEN", "ELSIF", "ELSE", "END_IF", "FOR", "TO", "DO", "END_FOR", "AND", "OR", "NOT", "TRUE", "FALSE"}
TOKEN = re.compile(r"""\s*(?:
    (?P<num>16\#[0-9A-Fa-f]+|\d+)
  | (?P<id>[A-Za-z_][A-Za-z0-9_]*(?:\\[A-Za-z0-9_]+)?)
  | (?P<op>:=|<=|>=|<>|[<>=+\-*(),;])
)""", re.X)
BIT_DEV = re.compile(r"(?:X|Y|M|SM|TS|TC|F|B)[0-9A-F]+$")


class STError(Exception):
    pass


def strip_comments(text):
    text = re.sub(r"\(\*.*?\*\)", " ", text, flags=re.S)
    return re.sub(r"//[^\n]*", " ", text)


def tokenize(text):
    text, pos, out = strip_comments(text), 0, []
    while pos < len(text):
        if not text[pos:].strip():
            break
        m = TOKEN.match(text, pos)
        if not m or m.end() == pos:
            raise STError(f"ky tu la: {text[pos:pos + 20]!r}")
        pos = m.end()
        kind = m.lastgroup
        out.append((kind, m.group(kind)))
    return out


class Parser:
    def __init__(self, toks):
        self.t, self.i = toks, 0

    def peek(self):
        return self.t[self.i] if self.i < len(self.t) else ("eof", "")

    def take(self, val=None):
        k, v = self.peek()
        if val is not None and v != val:
            raise STError(f"can '{val}' gap '{v}' (token {self.i})")
        self.i += 1
        return k, v

    def block(self, stops):
        out = []
        while self.peek()[1] not in stops:
            if self.peek()[0] == "eof":
                raise STError(f"thieu {'/'.join(stops)}")
            out.append(self.stmt())
        return out

    def stmt(self):
        k, v = self.peek()
        if v == "IF":
            self.take()
            arms, els = [], []
            cond = self.expr()
            self.take("THEN")
            arms.append((cond, self.block({"ELSIF", "ELSE", "END_IF"})))
            while self.peek()[1] == "ELSIF":
                self.take()
                cond = self.expr()
                self.take("THEN")
                arms.append((cond, self.block({"ELSIF", "ELSE", "END_IF"})))
            if self.peek()[1] == "ELSE":
                self.take()
                els = self.block({"END_IF"})
            self.take("END_IF")
            self.take(";")
            return ("if", arms, els)
        if v == "FOR":
            self.take()
            var = self.take()[1]
            self.take(":=")
            a = self.expr()
            self.take("TO")
            b = self.expr()
            self.take("DO")
            body = self.block({"END_FOR"})
            self.take("END_FOR")
            self.take(";")
            return ("for", var, a, b, body)
        if k == "id" and v not in KEYWORDS:
            self.take()
            if self.peek()[1] == "(":
                self.take()
                args = [self.expr()]
                while self.peek()[1] == ",":
                    self.take()
                    args.append(self.expr())
                self.take(")")
                self.take(";")
                return ("call", v, args)
            self.take(":=")
            e = self.expr()
            self.take(";")
            return ("set", v, e)
        raise STError(f"cau lenh la: {v!r} (token {self.i})")

    # --- bieu thuc (IEC) ---
    def expr(self):
        return self._bin(0)

    LEVELS = [{"OR"}, {"AND"}, {"=", "<>"}, {"<", ">", "<=", ">="}, {"+", "-"}, {"*"}]

    def _bin(self, lv):
        if lv == len(self.LEVELS):
            return self.unary()
        e = self._bin(lv + 1)
        while self.peek()[1] in self.LEVELS[lv] and self.peek()[0] in ("op", "id"):
            op = self.take()[1]
            e = ("bin", op, e, self._bin(lv + 1))
        return e

    def unary(self):
        k, v = self.peek()
        if v == "NOT":
            self.take()
            return ("not", self.unary())
        if v == "-":
            self.take()
            return ("neg", self.unary())
        if v == "(":
            self.take()
            e = self.expr()
            self.take(")")
            return e
        self.take()
        if k == "num":
            return ("num", int(v[3:], 16) if v.startswith("16#") else int(v))
        if v == "TRUE":
            return ("num", True)
        if v == "FALSE":
            return ("num", False)
        if k == "id" and v not in KEYWORDS:
            return ("dev", v)
        raise STError(f"bieu thuc la: {v!r}")


def parse(text):
    p = Parser(tokenize(text))
    out = []
    while p.peek()[0] != "eof":
        out.append(p.stmt())
    return out


# ------------------------------------------------------------------ chay ----
_IS_BIT = {}                                  # ten -> bool (chi phu thuoc chuoi ten: nho lai de khoi chay regex moi lan quet)
_BIT_NAME = {}                                # ten bit -> ten doc bit_get (TSn -> Tn)
_BINOP = {"=": operator.eq, "<>": operator.ne, "<": operator.lt, "<=": operator.le, ">": operator.gt, ">=": operator.ge,
          "+": operator.add, "-": operator.sub, "*": operator.mul}


def is_bit(name):
    r = _IS_BIT.get(name)
    if r is None:
        r = _IS_BIT[name] = bool(BIT_DEV.match(name.upper()))
    return r


def ev(plc, e):
    k = e[0]
    if k == "num":
        return e[1]
    if k == "dev":
        n = e[1]
        if is_bit(n):
            b = _BIT_NAME.get(n)
            if b is None:
                b = _BIT_NAME[n] = re.sub(r"^TS", "T", n)
            return plc.bit_get(b)
        return plc.rd(n)
    if k == "not":
        return not ev(plc, e[1])
    if k == "neg":
        return -ev(plc, e[1])
    op = e[1]
    if op == "AND":
        return bool(ev(plc, e[2])) and bool(ev(plc, e[3]))
    if op == "OR":
        return bool(ev(plc, e[2])) or bool(ev(plc, e[3]))
    a, b = ev(plc, e[2]), ev(plc, e[3])
    return _BINOP[op](a, b)


def run(plc, prog):
    """Chay chuong trinh ST: dich cay cu phap thanh closure 1 lan (nho theo id), cung ngu nghia voi run_interp."""
    c = _COMPILED.get(id(prog))
    if c is None or c[0] is not prog:
        c = _COMPILED[id(prog)] = (prog, _cbody(prog))
    c[1](plc)


# ---- dich san (chi tang toc: moi node khong nhan ra / loi khi dich -> goi lai trinh thong dich run_interp / ev) ----
_COMPILED = {}
_SM_SPECIAL = {"SM400", "SM402", "SM410"}


def _i16(x):
    x &= 0xFFFF
    return x - 0x10000 if x & 0x8000 else x


def _store_name(kind):
    return {"D": "w", "G": "g", "Z": "z"}[kind]


def _cread(n):
    """Doc word nhu PLC.rd(n)."""
    from il_sim import PLC
    try:
        c = PLC._const(n)
        if c is not None:
            v = _i16(c)
            return lambda plc: v
        kind, a, z = PLC._addr_static(n)
    except Exception:                                   # toan hang la: de PLC.rd bao loi dung luc chay
        return lambda plc: plc.rd(n)
    st = _store_name(kind)
    if z is None:
        return lambda plc: _i16(getattr(plc, st).get(a, 0))
    return lambda plc: _i16(getattr(plc, st).get(a + _i16(plc.z.get(z, 0)), 0))


def _cwrite(n):
    """Ghi word nhu PLC.wr(n, v)."""
    from il_sim import PLC
    try:
        kind, a, z = PLC._addr_static(n)
    except Exception:
        return lambda plc, v: plc.wr(n, v)
    st = _store_name(kind)
    if z is None:
        def f(plc, v):
            getattr(plc, st)[a] = int(v) & 0xFFFF
    else:
        def f(plc, v):
            getattr(plc, st)[a + _i16(plc.z.get(z, 0))] = int(v) & 0xFFFF
    return f


def _cexpr(e):
    try:
        k = e[0]
        if k == "num":
            v = e[1]
            return lambda plc: v
        if k == "dev":
            n = e[1]
            if is_bit(n):
                b = re.sub(r"^TS", "T", n)
                up = b.upper()
                if up in _SM_SPECIAL:
                    return lambda plc: plc.bit_get(b)
                return lambda plc: bool(plc.bit.get(up, False))
            return _cread(n)
        if k == "not":
            f = _cexpr(e[1])
            return lambda plc: not f(plc)
        if k == "neg":
            f = _cexpr(e[1])
            return lambda plc: -f(plc)
        op = e[1]
        fa, fb = _cexpr(e[2]), _cexpr(e[3])
        if op == "AND":
            return lambda plc: bool(fa(plc)) and bool(fb(plc))
        if op == "OR":
            return lambda plc: bool(fa(plc)) or bool(fb(plc))
        if op in _BINOP:
            o = _BINOP[op]
            return lambda plc: o(fa(plc), fb(plc))
    except Exception:
        pass
    return lambda plc: ev(plc, e)                       # khong nhan ra: thong dich nhu cu


def _cstmt(s):
    try:
        k = s[0]
        if k == "set":
            fv = _cexpr(s[2])
            if is_bit(s[1]):
                up = s[1].upper()

                def f(plc):
                    plc.bit[up] = bool(fv(plc))
                return f
            w = _cwrite(s[1])
            return lambda plc: w(plc, fv(plc))
        if k == "if":
            br = tuple((_cexpr(c), _cbody(b)) for c, b in s[1])
            els = _cbody(s[2])

            def f(plc):
                for c, b in br:
                    if c(plc):
                        b(plc)
                        return
                els(plc)
            return f
        if k == "for":
            _, var, a, b, body = s
            fa, fb, w, fbody = _cexpr(a), _cexpr(b), _cwrite(var), _cbody(body)

            def f(plc):
                for v in range(int(fa(plc)), int(fb(plc)) + 1):
                    w(plc, v)
                    fbody(plc)
            return f
        if k == "call" and s[1].upper() == "MOV" and s[2][2][0] == "dev":
            en, fv, w = _cexpr(s[2][0]), _cexpr(s[2][1]), _cwrite(s[2][2][1])

            def f(plc):
                if en(plc):
                    w(plc, fv(plc))
            return f
    except Exception:
        pass
    one = [s]
    return lambda plc: run_interp(plc, one)             # DMOV / BMOV / lenh la: thong dich nhu cu (bao loi dung luc chay)


def _cbody(prog):
    fs = tuple(_cstmt(s) for s in prog)
    if not fs:
        return lambda plc: None
    if len(fs) == 1:
        return fs[0]

    def f(plc):
        for g in fs:
            g(plc)
    return f


def run_interp(plc, prog):
    """Trinh thong dich goc (duyet cay moi lan quet)."""
    for s in prog:
        k = s[0]
        if k == "set":
            if is_bit(s[1]):
                plc.bit_set(s[1], bool(ev(plc, s[2])))
            else:
                plc.wr(s[1], ev(plc, s[2]))
        elif k == "if":
            for cond, body in s[1]:
                if ev(plc, cond):
                    run(plc, body)
                    break
            else:
                run(plc, s[2])
        elif k == "for":
            _, var, a, b, body = s
            for v in range(int(ev(plc, a)), int(ev(plc, b)) + 1):
                plc.wr(var, v)
                run(plc, body)
        elif k == "call":
            name, args = s[1].upper(), s[2]
            if not ev(plc, args[0]):
                continue
            if name == "MOV":
                plc.wr(_dev(args[2]), ev(plc, args[1]))
            elif name == "DMOV":
                plc.wr32(_dev(args[2]), _val32(plc, args[1]))
            elif name == "BMOV":
                ks, s0 = plc._addr(_dev(args[1]))
                kd, d0 = plc._addr(_dev(args[2]))
                for j in range(int(ev(plc, args[3]))):
                    plc._store(kd)[d0 + j] = plc._store(ks).get(s0 + j, 0)
            else:
                raise STError(f"lenh goi chua ho tro: {name}")


def _dev(e):
    if e[0] != "dev":
        raise STError("tham so dich phai la thiet bi")
    return e[1]


def _val32(plc, e):
    return plc.rd32(e[1]) if e[0] == "dev" else int(e[1])


def writes(prog):
    """Thiet bi ma chuong trinh ST ghi (bo chi so Z): dung cho lint."""
    import re as _re
    out = []
    for s in prog:
        if s[0] == "set":
            out.append(s[1])
        elif s[0] == "if":
            for _, body in s[1]:
                out += writes(body)
            out += writes(s[2])
        elif s[0] == "for":
            out += writes(s[4])
        elif s[0] == "call":
            out.append(_dev(s[2][2]))
    return [x if x.startswith("Z") else _re.sub(r"Z\d+$", "", x) for x in out]
