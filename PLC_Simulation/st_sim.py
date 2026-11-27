"""Bo thong dich tap con ST (Structured Text) de chay CHINH cac file .st gen_plc.py sinh ra tren bo nho PLC cua il_sim.

Tap con ho tro (neu gap thu khac -> bao loi ro, khong doan):
  gan  :=  | IF .. THEN .. ELSIF .. ELSE .. END_IF | FOR v := a TO b DO .. END_FOR
  goi lenh: MOV(TRUE, s, d)  DMOV(TRUE, s, d)  BMOV(TRUE, s, d, n)   (tham so dau la EN)
  bieu thuc: OR AND NOT = <> < <= > >= + - *  ( ) so thap phan, 16#hex, TRUE FALSE, thiet bi truc tiep (D M X Y T SM Z U0A\\Gn..)
Do uu tien toan tu theo IEC 61131-3 (NOT cao hon * cao hon + cao hon so sanh cao hon AND cao hon OR).
Day KHONG phai trinh bien dich GX Works2: no kiem LOGIC, khong kiem tra cu phap that.
"""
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
def is_bit(name):
    return bool(BIT_DEV.match(name.upper()))


def ev(plc, e):
    k = e[0]
    if k == "num":
        return e[1]
    if k == "dev":
        return plc.bit_get(re.sub(r"^TS", "T", e[1])) if is_bit(e[1]) else plc.rd(e[1])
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
    return {"=": a == b, "<>": a != b, "<": a < b, "<=": a <= b, ">": a > b, ">=": a >= b,
            "+": a + b, "-": a - b, "*": a * b}[op]


def run(plc, prog):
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
