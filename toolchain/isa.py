"""Instruction encoding of the pin-protocol processor (docs/ISA.md), used by the assembler and the disassembler.

model/emu_model.py does NOT import this file: it decodes the words by itself, so that a wrong bit position here shows
up as a disagreement in the tests instead of being shared by both sides.
"""

WAITS = ["none", "tick", "rise", "fall", "edge", "high", "low", "edge_or_tick"]
WAITS_WITH_PIN = {"rise", "fall", "edge", "high", "low", "edge_or_tick"}
AOPS = ["nop", "lo", "hi", "tgl", "out", "outod", "z", "outdiff"]
BOPS = ["nop", "lo", "hi", "z"]
NEXT, DJNZ, JMP, JTICK = range(4)
EV_BRANCH = {"djnz": DJNZ, "jmp": JMP, "jtick": JTICK}

F_ALU, F_BR, F_FIFO, F_CTL, F_SIG = range(5)
ALU = ["mov", "add", "sub", "and", "or", "xor", "shl", "shr"]
REGS = ["x", "y", "z", "osr", "isr", "per", "frac", "cfg", "crcl", "crch", "polyl", "polyh", "pc", "pins", "uo", "uio"]
READ_ONLY = {"pins"}

# branch condition -> (code, operands before the label)
CONDS = {
    "bcrcz": (0, ""), "beq": (1, "ri"), "bne": (2, "ri"), "bltu": (3, "ri"), "bgeu": (4, "ri"),
    "bbs": (5, "rb"), "bbc": (6, "rb"), "bph": (7, "p"), "bpl": (8, "p"), "djnz": (9, "r"),
    "btxe": (10, ""), "brxf": (11, ""), "bfs": (12, "f"), "bfc": (13, "f"), "berr": (14, "e"),
}
COND_NAME = {code: (name, ops) for name, (code, ops) in CONDS.items()}
ERRS = {"overrun": 0, "rxovf": 1, "stuff": 2}

CTL = {"tstart": 1 << 0, "thalf": 1 << 1, "crc0": 1 << 2, "crc1": 1 << 3, "clrerr": 1 << 4, "halt": 1 << 5, "tclr": 1 << 6}
SETF_SHIFT, CLRF_SHIFT = 8, 12

# registers of the signal units, for sget and sput
SIGS = {name: i for i, name in enumerate(["pll_n", "pll_d", "learn", "roles", "unit_n", "unit_d", "pairs", "hunt", "crcs", "race", "do", "baud", "bridge", "now"])}
SIGS.update({name: 16 + i for i, name in enumerate(["rule_d", "rule_n", "rule_line", "rule_frame", "r_cfg", "r_poly", "r_init", "r_left", "r_len", "r_shift", "r_n", "t_cfg", "t_shift", "t_crc"])})
SIG_NAME = {code: name for name, code in SIGS.items()}
SIG_WRITABLE = {"pll_n", "pll_d", "learn", "hunt", "race", "do", "baud", "bridge", "rule_d", "rule_n", "rule_line", "rule_frame"}
SIG_WRITE_ONLY = {"do", "baud"}
SIG_BITS = {"RACE_GOOD": 1 << 0, "RACE_PROOF": 1 << 1, "RACE_BAD": 1 << 2, "RACE_ON": 1 << 3, "RACE_OFF": 1 << 4, "RACE_SLOT": 1 << 5, "RACE_AUTO": 1 << 6, "RACE_BRIDGE": 1 << 7, "BRIDGE_LAST": 1 << 8,
            "LEARN_ARM": 1 << 0, "LEARN_STOP": 1 << 1, "HUNT_START": 1 << 0, "HUNT_END": 1 << 1, "HUNT_ARM": 1 << 2, "HUNT_T1": 1 << 3, "HUNT_ON": 1 << 4}

CFG = {"TXMSB": 1 << 4, "RXMSB": 1 << 5, "CRC_TX": 1 << 6, "CRC_RX": 2 << 6, "TXCRC": 1 << 8, "CRCINV": 1 << 9, "RESYNC": 1 << 10,
       "NRZI": 1 << 11, "MANCH": 2 << 11, "USB": 3 << 11, "DPLL": 1 << 13}


def _f(value, width, what):
    if not 0 <= value < (1 << width):
        raise ValueError(f"{what} {value} does not fit in {width} bits")
    return value


def enc_event(wait=0, wpin=0, aop=0, apin=0, bop=0, bpin=0, rx=0, cond=0, target=0):
    return (_f(wait, 3, "wait") << 28 | _f(wpin, 4, "pin") << 24 | _f(aop, 3, "slot A") << 21 | _f(apin, 4, "pin") << 17
            | _f(bop, 2, "slot B") << 15 | _f(bpin, 4, "pin") << 11 | _f(rx, 1, "rx") << 10 | _f(cond, 2, "branch") << 8
            | _f(target, 8, "target"))


def _fmt(sub):
    return 1 << 31 | sub << 28


def enc_alu(op, rd, ra, b, is_imm):
    return _fmt(F_ALU) | _f(op, 3, "op") << 25 | _f(int(is_imm), 1, "I") << 24 | _f(rd, 4, "rd") << 20 | _f(ra, 4, "ra") << 16 | _f(b, 16, "immediate")


def enc_br(cond, sel, imm, target):
    return _fmt(F_BR) | _f(cond, 4, "condition") << 24 | _f(sel, 4, "select") << 20 | _f(imm, 12, "immediate") << 8 | _f(target, 8, "target")


def enc_fifo(push, nb, hi, reg):
    return _fmt(F_FIFO) | _f(push, 1, "push") << 27 | _f(nb, 1, "nb") << 26 | _f(hi, 1, "hi") << 25 | _f(reg, 4, "register") << 20


def enc_ctl(wait, wpin, bits):
    return _fmt(F_CTL) | _f(wpin, 4, "pin") << 24 | _f(wait, 3, "wait") << 21 | _f(bits, 16, "control bits")


def enc_sig(put, reg, sig, b=0, is_imm=False):
    return (_fmt(F_SIG) | _f(int(put), 1, "put") << 27 | _f(int(is_imm), 1, "I") << 24 | _f(reg, 4, "register") << 20 | (_f(sig, 5, "signal register") & 15) << 16 | sig >> 4 << 25
            | _f(b, 16, "immediate"))


def in_pin(code):
    return f"ui{code}" if code < 8 else f"uio{code - 8}"


def out_pin(code):
    return f"uo{code}" if code < 8 else f"uio{code - 8}"


def _wait_text(kind, pin):
    name = WAITS[kind]
    return f"wait {name}" + (f" {in_pin(pin)}" if name in WAITS_WITH_PIN else "")


def disasm(w):
    """Text that assembles back to the same word (targets as numbers).  Words the assembler never emits give '.word'."""
    text = _disasm(w)
    return text if text is not None else f".word 0x{w:08x}"


def _disasm(w):
    def bits(hi, lo):
        return (w >> lo) & ((1 << (hi - lo + 1)) - 1)

    if not w >> 31:
        wait, wpin, aop, apin, bop, bpin, rx, cond, tgt = (bits(30, 28), bits(27, 24), bits(23, 21), bits(20, 17), bits(16, 15),
                                                           bits(14, 11), bits(10, 10), bits(9, 8), bits(7, 0))
        if ((WAITS[wait] not in WAITS_WITH_PIN and wpin) or (not aop and (apin or bop)) or (not bop and bpin) or (cond == NEXT and tgt)
                or (bop and (apin == bpin or (AOPS[aop] == "outdiff" and apin ^ 1 == bpin)))
                or (cond == JTICK and WAITS[wait] != "edge_or_tick")):
            return None
        parts = [_wait_text(wait, wpin)] if wait else []
        parts += [f"{AOPS[aop]} {out_pin(apin)}"] if aop else []
        parts += [f"{BOPS[bop]} {out_pin(bpin)}"] if bop else []
        parts += ["in"] if rx else []
        parts += [f"{['', 'djnz', 'jmp', 'jtick'][cond]} {tgt}"] if cond else []
        return " | ".join(parts) or "nop"
    sub = bits(30, 28)
    if sub == F_ALU:
        op, imm, rd, ra, b = ALU[bits(27, 25)], bits(24, 24), REGS[bits(23, 20)], bits(19, 16), bits(15, 0)
        if rd in READ_ONLY or (op == "mov" and ra) or (b > 15 and (not imm or op in ("shl", "shr"))):
            return None
        return f"{op} {rd}, " + ("" if op == "mov" else f"{REGS[ra]}, ") + (str(b) if imm else REGS[b])
    if sub == F_BR:
        cond, sel, imm, tgt = bits(27, 24), bits(23, 20), bits(19, 8), bits(7, 0)
        if cond not in COND_NAME:
            return None
        name, ops = COND_NAME[cond]
        if ops == "ri":
            args = [REGS[sel], str(imm)]
        elif imm > 15 or (ops != "rb" and imm):
            return None
        elif ops == "rb":
            args = [REGS[sel], str(imm)]
        elif ops == "r":
            if REGS[sel] in READ_ONLY | {"pc"}:
                return None
            args = [REGS[sel]]
        elif ops == "p":
            args = [in_pin(sel)]
        elif ops == "f" and sel < 4:
            args = [str(sel)]
        elif ops == "e" and sel < 3:
            args = [[k for k, v in ERRS.items() if v == sel][0]]
        elif ops == "" and sel == 0:
            args = []
        else:
            return None
        return f"{name} " + ", ".join(args + [str(tgt)])
    if sub == F_FIFO:
        if bits(24, 24) or bits(19, 0):
            return None
        reg = REGS[bits(23, 20)]
        if not bits(27, 27) and reg in READ_ONLY:
            return None
        return ("push" if bits(27, 27) else "pull") + (".nb " if bits(26, 26) else " ") + reg + (".h" if bits(25, 25) else "")
    if sub == F_CTL:
        wait, wpin, c = bits(23, 21), bits(27, 24), bits(15, 0)
        if (bits(20, 16) or c & 0x80 or not c or (WAITS[wait] not in WAITS_WITH_PIN and wpin) or c & 3 == 3 or c & 12 == 12
                or (c >> SETF_SHIFT) & (c >> CLRF_SHIFT) & 15):
            return None
        parts = [_wait_text(wait, wpin)] if wait else []
        parts += [n for n, b in CTL.items() if c & b]
        parts += [f"setf {i}" for i in range(4) if c >> (SETF_SHIFT + i) & 1]
        parts += [f"clrf {i}" for i in range(4) if c >> (CLRF_SHIFT + i) & 1]
        return " | ".join(parts)
    if sub == F_SIG:
        put, imm, rd, sig, b = bits(27, 27), bits(24, 24), bits(23, 20), bits(25, 25) << 4 | bits(19, 16), bits(15, 0)
        if bits(26, 26) or sig not in SIG_NAME:
            return None
        name = SIG_NAME[sig]
        if put:
            if rd or name not in SIG_WRITABLE or (b > 15 and not imm):
                return None
            return f"sput {name}, {b if imm else REGS[b]}"
        return None if imm or b or REGS[rd] in READ_ONLY or name in SIG_WRITE_ONLY else f"sget {REGS[rd]}, {name}"
    return None
