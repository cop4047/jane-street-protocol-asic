#!/usr/bin/env python3
"""Assembler for the pin-protocol processor.  The language is described in docs/ISA.md.

    python3 toolchain/asm.py prog.s                 listing on stdout
    python3 toolchain/asm.py prog.s -o prog.hex     $readmemh image: thread t starts at word t * depth
    python3 toolchain/asm.py prog.s -D RATE=9600    replaces the value of an .equ
"""
import argparse
import ast
import keyword
import operator
import os
import re
import sys
from dataclasses import dataclass, field

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import isa  # noqa: E402

N_THREADS = 2
DEFAULT_DEPTH = 64
MAX_DEPTH = 256


class AsmError(Exception):
    pass


@dataclass(frozen=True)
class Pin:
    bank: str      # ui, uo or uio
    index: int

    def code(self, direction):
        """4-bit pin code; inputs are ui, uio and outputs are uo, uio."""
        if self.bank == "uio":
            return 8 + self.index
        if self.bank != {"in": "ui", "out": "uo"}[direction]:
            raise AsmError(f"{self.bank}{self.index} is not an {direction}put pin")
        return self.index


@dataclass
class Program:
    words: list = field(default_factory=lambda: [[] for _ in range(N_THREADS)])
    lines: list = field(default_factory=lambda: [[] for _ in range(N_THREADS)])   # source line number of each word
    labels: list = field(default_factory=lambda: [{} for _ in range(N_THREADS)])


# ------------------------------------------------------------------ expressions
def _q8(clk, hz):
    if clk <= 0 or hz <= 0:
        raise AsmError("clock and rate must be positive")
    q = (2 * 256 * clk + hz) // (2 * hz)       # clocks per bit in 1/256, rounded to nearest
    if not 256 <= q < 1 << 24:
        raise AsmError(f"{clk}/{hz} clocks per bit does not fit the 16.8 timer")
    return q


def _want_pin(p, direction):
    if not isinstance(p, Pin):
        raise AsmError(f"expected a pin, got {p!r}")
    return p.code(direction)


FUNCS = {
    "period": lambda clk, hz: _q8(clk, hz) >> 8,
    "frac": lambda clk, hz: _q8(clk, hz) & 255,
    "inpin": lambda p: _want_pin(p, "in"),
    "outpin": lambda p: _want_pin(p, "out"),
}
BINOPS = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul, ast.FloorDiv: operator.floordiv, ast.Mod: operator.mod,
          ast.BitOr: operator.or_, ast.BitAnd: operator.and_, ast.BitXor: operator.xor, ast.LShift: operator.lshift, ast.RShift: operator.rshift}
COMPARE = {ast.Eq: operator.eq, ast.NotEq: operator.ne, ast.Lt: operator.lt, ast.LtE: operator.le, ast.Gt: operator.gt, ast.GtE: operator.ge}
UNOPS = {ast.USub: operator.neg, ast.Invert: operator.invert, ast.UAdd: operator.pos}


def evaluate(text, names):
    """Integer (or pin) value of an expression.  Only the operators above: nothing in a source file is ever executed."""
    def ev(n):
        if isinstance(n, ast.Constant) and type(n.value) is int:
            return n.value
        if isinstance(n, ast.Name):
            m = re.fullmatch(r"(ui|uo|uio)([0-7])", n.id)
            if m:
                return Pin(m[1], int(m[2]))
            if n.id in names:
                return names[n.id]
            raise AsmError(f"unknown name '{n.id}'")
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id in FUNCS and not n.keywords:
            return FUNCS[n.func.id](*map(ev, n.args))
        if isinstance(n, ast.BinOp) and type(n.op) in BINOPS:
            a, b = ev(n.left), ev(n.right)
            if isinstance(a, int) and isinstance(b, int):
                if isinstance(n.op, ast.LShift) and b > 32:
                    raise AsmError("shift count too large")
                return BINOPS[type(n.op)](a, b)
        if isinstance(n, ast.Compare) and len(n.ops) == 1 and type(n.ops[0]) in COMPARE:
            a, b = ev(n.left), ev(n.comparators[0])
            if isinstance(a, int) and isinstance(b, int):
                return int(COMPARE[type(n.ops[0])](a, b))
        if isinstance(n, ast.UnaryOp) and type(n.op) in UNOPS:
            a = ev(n.operand)
            if isinstance(a, int):
                return UNOPS[type(n.op)](a)
        raise AsmError(f"cannot evaluate '{text}'")
    try:
        return ev(ast.parse(text.strip(), mode="eval").body)
    except (SyntaxError, ZeroDivisionError, TypeError, ValueError) as e:
        raise AsmError(f"bad expression '{text}': {e}") from None


# ------------------------------------------------------------------ statements
IDENT = r"[A-Za-z_]\w*"
KEYWORDS = (set(isa.REGS) | set(isa.ALU) | set(isa.CONDS) | set(isa.CTL) | set(isa.AOPS) | set(isa.EV_BRANCH) | set(FUNCS) | set(isa.CFG)
            | {"wait", "in", "pull", "push", "setf", "clrf", "nop", "drive", "bpin", "sget", "sput"} | set(isa.SIG_BITS))


def _args(text, n, mnem):
    parts, depth, cur = [], 0, ""
    for ch in text:
        depth += (ch == "(") - (ch == ")")
        if ch == "," and depth == 0:
            parts.append(cur)
            cur = ""
        else:
            cur += ch
    parts = [p.strip() for p in parts + [cur]] if text.strip() else []
    if len(parts) != n or not all(parts):
        raise AsmError(f"'{mnem}' takes {n} operand(s)")
    return parts


def _reg(text, writable=False):
    r = text.lower()
    if r not in isa.REGS:
        raise AsmError(f"'{text}' is not a register")
    if writable and r in isa.READ_ONLY:
        raise AsmError(f"register '{r}' is read-only")
    return isa.REGS.index(r)


def _int(text, names, lo, hi, what):
    v = evaluate(text, names)
    if not isinstance(v, int):
        raise AsmError(f"{what} must be a number, not a pin")
    if not lo <= v <= hi:
        raise AsmError(f"{what} {v} is outside {lo}..{hi}")
    return v


def _target(text, names, depth):
    return _int(text, names, 0, depth - 1, "branch target")


def _pin(text, names, direction):
    return _want_pin(evaluate(text, names), direction)


def encode(stmt, names, depth):
    mnem, _, rest = stmt.partition(" ")
    mnem, rest = mnem.lower(), rest.strip()
    if mnem == ".word":
        return _int(rest, names, 0, 0xFFFFFFFF, "word")
    if mnem in isa.ALU:
        ops = _args(rest, 2 if mnem == "mov" else 3, mnem)
        rd, ra, b = _reg(ops[0], True), 0 if mnem == "mov" else _reg(ops[1]), ops[-1]
        if b.lower() in isa.REGS:
            return isa.enc_alu(isa.ALU.index(mnem), rd, ra, _reg(b), False)
        hi = 15 if mnem in ("shl", "shr") else 0xFFFF
        return isa.enc_alu(isa.ALU.index(mnem), rd, ra, _int(b, names, 0 if hi == 15 else -0x8000, hi, "immediate") & 0xFFFF, True)
    if mnem in ("pull", "pull.nb", "push", "push.nb"):
        r, = _args(rest, 1, mnem)
        hi = r.lower().endswith(".h")
        push = mnem.startswith("push")
        return isa.enc_fifo(push, mnem.endswith(".nb"), hi, _reg(r[:-2] if hi else r, not push))
    if mnem in ("sget", "sput"):
        a, b = _args(rest, 2, mnem)
        sig = (b if mnem == "sget" else a).lower()
        if sig not in isa.SIGS:
            raise AsmError(f"'{sig}' is not a signal register")
        if mnem == "sget":
            if sig in isa.SIG_WRITE_ONLY:
                raise AsmError(f"signal register '{sig}' cannot be read")
            return isa.enc_sig(False, _reg(a, True), isa.SIGS[sig])
        if sig not in isa.SIG_WRITABLE:
            raise AsmError(f"signal register '{sig}' is read-only")
        if b.lower() in isa.REGS:
            return isa.enc_sig(True, 0, isa.SIGS[sig], _reg(b))
        return isa.enc_sig(True, 0, isa.SIGS[sig], _int(b, names, -0x8000, 0xFFFF, "immediate") & 0xFFFF, True)
    if mnem == "bpin":                 # bph or bpl, chosen by a constant
        p, level, target = _args(rest, 3, mnem)
        mnem, rest = "bph" if _int(level, names, 0, 1, "level") else "bpl", f"{p}, {target}"
    if mnem in isa.CONDS and "|" not in rest and not (mnem == "djnz" and "," not in rest):
        code, kinds = isa.CONDS[mnem]
        ops = _args(rest, len(kinds) + 1, mnem)
        sel = imm = 0
        for kind, op in zip(kinds, ops):
            if kind == "r":
                sel = _reg(op, mnem == "djnz")
                if mnem == "djnz" and op.lower() == "pc":
                    raise AsmError("'djnz' cannot count in pc")
            elif kind == "i":
                imm = _int(op, names, 0, 0xFFF, "immediate")
            elif kind == "b":
                imm = _int(op, names, 0, 15, "bit number")
            elif kind == "p":
                sel = _pin(op, names, "in")
            elif kind == "f":
                sel = _int(op, names, 0, 3, "flag")
            elif op.lower() in isa.ERRS:
                sel = isa.ERRS[op.lower()]
            else:
                raise AsmError(f"unknown error flag '{op}'")
        return isa.enc_br(code, sel, imm, _target(ops[-1], names, depth))
    return _encode_event(stmt, names, depth)


def _encode_event(stmt, names, depth):
    """Clauses separated by '|', all done in the same clock."""
    wait = wpin = rx = ctl = cond = target = 0
    a = b = None                       # (operation, pin code)
    pins, seen = [], set()

    def once(what):
        if what in seen:
            raise AsmError(f"more than one {what}")
        seen.add(what)

    for clause in stmt.split("|"):
        mnem, _, rest = clause.strip().partition(" ")
        mnem, rest = mnem.lower(), rest.strip()
        if mnem == "wait":
            once("wait")
            kind, _, p = rest.partition(" ")
            kind = kind.lower()
            if kind == "level":        # high or low, chosen by a constant
                p, level = _args(p, 2, "wait level")
                kind = "high" if _int(level, names, 0, 1, "level") else "low"
            if kind not in isa.WAITS[1:]:
                raise AsmError(f"unknown wait '{kind}'")
            wait = isa.WAITS.index(kind)
            if kind in isa.WAITS_WITH_PIN:
                wpin = _pin(_args(p, 1, f"wait {kind}")[0], names, "in")
            else:
                _args(p, 0, f"wait {kind}")
        elif mnem == "drive":          # hi or lo, chosen by a constant
            p, level = _args(rest, 2, mnem)
            pins.append(("hi" if _int(level, names, 0, 1, "level") else "lo", _pin(p, names, "out")))
        elif mnem in isa.AOPS[1:]:
            pins.append((mnem, _pin(_args(rest, 1, mnem)[0], names, "out")))
        elif mnem in ("in", "nop"):
            _args(rest, 0, mnem)
            once(mnem)
            rx |= mnem == "in"
        elif mnem in isa.EV_BRANCH:
            once("branch")
            cond, target = isa.EV_BRANCH[mnem], _target(_args(rest, 1, mnem)[0], names, depth)
        elif mnem in isa.CTL:
            _args(rest, 0, mnem)
            once(mnem)
            ctl |= isa.CTL[mnem]
        elif mnem in ("setf", "clrf"):
            f = _int(_args(rest, 1, mnem)[0], names, 0, 3, "flag")
            once(f"action on flag {f}")
            ctl |= 1 << ((isa.SETF_SHIFT if mnem == "setf" else isa.CLRF_SHIFT) + f)
        else:
            raise AsmError(f"unknown instruction '{mnem}'")

    if ctl:
        if pins or rx or cond or "nop" in seen:
            raise AsmError("control clauses can only be combined with each other and with a wait")
        if ctl & 3 == 3 or ctl & 12 == 12:
            raise AsmError("tstart/thalf and crc0/crc1 exclude each other")
        return isa.enc_ctl(wait, wpin, ctl)
    if cond == isa.JTICK and isa.WAITS[wait] != "edge_or_tick":
        raise AsmError("'jtick' needs 'wait edge_or_tick' in the same instruction")
    # Slot A can do everything, slot B only lo, hi and z.
    pins.sort(key=lambda op: op[0] in isa.BOPS)
    if len(pins) > 2 or (len(pins) == 2 and pins[1][0] not in isa.BOPS):
        raise AsmError("at most two pin operations, and one of them must be lo, hi or z")
    if len(pins) == 2 and (pins[0][1] == pins[1][1] or (pins[0][0] == "outdiff" and pins[0][1] ^ 1 == pins[1][1])):
        raise AsmError("both pin operations drive the same pin")
    a, b = (pins + [("nop", 0), ("nop", 0)])[:2]
    return isa.enc_event(wait, wpin, isa.AOPS.index(a[0]), a[1], isa.BOPS.index(b[0]), b[1], int(rx), cond, target)


def assemble(source, depth=DEFAULT_DEPTH, defines=None):
    """`defines` replaces the values of .equ constants: {name: number or expression}."""
    if not 1 <= depth <= MAX_DEPTH:
        raise AsmError(f"depth must be 1..{MAX_DEPTH}")
    prog, consts, todo, thread = Program(), {**isa.CFG, **isa.SIG_BITS}, [], [0]        # thread: those that the next instructions are for
    defines, used = {k: str(v) for k, v in (defines or {}).items()}, set()
    blocks = []                                   # open .if: [line number, this part is assembled, .else seen, enclosing part is]

    def define(table, name, value):
        if name.lower() in KEYWORDS or name in KEYWORDS or keyword.iskeyword(name) or re.fullmatch(r"(ui|uo|uio)[0-7]", name):
            raise AsmError(f"'{name}' is a reserved word")
        if name in consts or name in table:
            raise AsmError(f"'{name}' is defined twice")
        table[name] = value

    for no, raw in enumerate(source.splitlines(), 1):
        try:
            line = raw.split(";")[0].strip()          # '//' is a division, so only ';' starts a comment
            word, _, rest = line.partition(" ")
            on = not blocks or blocks[-1][1]
            if word == ".if":
                blocks.append([no, on and _int(rest, consts, -1 << 63, 1 << 63, "condition") != 0, False, on])
                continue
            if word in (".else", ".endif"):
                if rest.strip() or not blocks or (word == ".else" and blocks[-1][2]):
                    raise AsmError(f"unexpected '{line}'")
                if word == ".endif":
                    blocks.pop()
                else:
                    _, part, _, outer = blocks[-1]
                    blocks[-1][1:3] = outer and not part, True
                continue
            if not on:
                continue
            m = re.match(rf"({IDENT})\s*:", line)
            if m:
                for t in thread:
                    define(prog.labels[t], m[1], len(prog.words[t]))
                line = line[m.end():].strip()
            if not line:
                continue
            line = re.sub(r"\s+", " ", line)
            if line.startswith(".equ"):
                m = re.fullmatch(rf"\.equ ({IDENT}) (.+)", line)
                if not m:
                    raise AsmError("use: .equ NAME expression")
                if any(m[1] in t for t in prog.labels):
                    raise AsmError(f"'{m[1]}' is defined twice")
                define(consts, m[1], evaluate(defines.get(m[1], m[2]), consts))
                used.add(m[1])
            elif line.startswith(".thread"):
                m = re.fullmatch(r"\.thread ([0-9]+|both)", line)
                if not m or (m[1] != "both" and int(m[1]) >= N_THREADS):
                    raise AsmError(f"use: .thread 0..{N_THREADS - 1} or .thread both")
                thread = list(range(N_THREADS)) if m[1] == "both" else [int(m[1])]
            elif line.startswith(".") and not line.startswith(".word "):
                raise AsmError(f"unknown directive '{line.split()[0]}'")
            else:
                for t in thread:
                    if len(prog.words[t]) >= depth:
                        raise AsmError(f"thread {t} is longer than {depth} instructions")
                    todo.append((no, t, len(prog.words[t]), line))
                    prog.words[t].append(0)
                    prog.lines[t].append(no)
        except AsmError as e:
            raise AsmError(f"line {no}: {e}") from None
    if blocks:
        raise AsmError(f"line {blocks[-1][0]}: '.if' without '.endif'")
    if set(defines) - used:
        raise AsmError(f"no .equ for {', '.join(sorted(set(defines) - used))}")
    for no, t, addr, line in todo:
        try:
            prog.words[t][addr] = encode(line, {**consts, **prog.labels[t]}, depth)
        except (AsmError, ValueError) as e:
            raise AsmError(f"line {no}: {e}") from None
    return prog


def listing(prog):
    out = []
    for t, words in enumerate(prog.words):
        at = {}
        for name, addr in prog.labels[t].items():
            at.setdefault(addr, []).append(name)
        out += [f"; thread {t}: {len(words)} instructions"] if words else []
        for i, w in enumerate(words):
            out += [f"{n}:" for n in at.get(i, [])] + [f"  {i:3d}  {w:08x}  {isa.disasm(w)}"]
    return "\n".join(out)


def hex_image(prog, depth=DEFAULT_DEPTH):
    out = []
    for t, words in enumerate(prog.words):
        if words:
            out += [f"@{t * depth:x}"] + [f"{w:08x}" for w in words]
    return "\n".join(out) + "\n"


def main(argv=None):
    ap = argparse.ArgumentParser(description="pin-protocol processor assembler")
    ap.add_argument("source")
    ap.add_argument("-o", "--output", help="write a $readmemh image")
    ap.add_argument("--depth", type=int, default=DEFAULT_DEPTH, help="instructions per thread (default %(default)s)")
    ap.add_argument("-D", metavar="NAME=VALUE", action="append", default=[], help="replace the value of an .equ")
    args = ap.parse_args(argv)
    try:
        if not all("=" in d for d in args.D):
            raise AsmError("use: -D NAME=VALUE")
        with open(args.source, encoding="utf-8") as f:
            prog = assemble(f.read(), args.depth, dict(d.split("=", 1) for d in args.D))
    except (AsmError, OSError) as e:
        print(f"{args.source}: {e}", file=sys.stderr)
        return 1
    if args.output:
        with open(args.output, "w", encoding="ascii", newline="\n") as f:
            f.write(hex_image(prog, args.depth))
    else:
        print(listing(prog))
    return 0


if __name__ == "__main__":
    sys.exit(main())
