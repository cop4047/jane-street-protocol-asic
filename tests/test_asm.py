"""Assembler and disassembler.  The expected words are written out from the tables in docs/ISA.md, field by field."""
import random
import subprocess
import sys

import pytest

import asm
import isa
from asm import AsmError, assemble


def one(line, depth=256):
    return assemble(line, depth).words[0][0]


#            31 wait  wpin   opA   pinA   opB  pinB   in  br  target
EVENTS = {
    "nop":                                      "0 000 0000 000 0000 00 0000 0 00 00000000",
    "wait tick":                                "0 001 0000 000 0000 00 0000 0 00 00000000",
    "wait rise ui5":                            "0 010 0101 000 0000 00 0000 0 00 00000000",
    "wait fall uio2":                           "0 011 1010 000 0000 00 0000 0 00 00000000",
    "wait edge ui7 | in":                       "0 100 0111 000 0000 00 0000 1 00 00000000",
    "wait high uio7 | z uio1":                  "0 101 1111 110 1001 00 0000 0 00 00000000",
    "wait low ui1 | tgl uo3":                   "0 110 0001 011 0011 00 0000 0 00 00000000",
    "wait edge_or_tick ui1 | jtick 200":        "0 111 0001 000 0000 00 0000 0 11 11001000",
    "lo uo6":                                   "0 000 0000 001 0110 00 0000 0 00 00000000",
    "hi uio6 | lo uo2":                         "0 000 0000 010 1110 01 0010 0 00 00000000",
    "lo uo2 | out uo1 | wait tick | djnz 3":    "0 001 0000 100 0001 01 0010 0 01 00000011",
    "outod uio0 | z uio1":                      "0 000 0000 101 1000 11 1001 0 00 00000000",
    "outdiff uo4 | hi uo6 | in | jmp 255":      "0 000 0000 111 0100 10 0110 1 10 11111111",
}
OTHERS = {
    # ALU:  1 000 op I rd ra imm
    "mov x, 0x1234":          "1 000 000 1 0000 0000 0001001000110100",
    "mov pc, y":              "1 000 000 0 1100 0000 0000000000000001",
    "add y, z, -1":           "1 000 001 1 0001 0010 1111111111111111",
    "sub osr, isr, per":      "1 000 010 0 0011 0100 0000000000000101",
    "and frac, cfg, 7":       "1 000 011 1 0110 0111 0000000000000111",
    "or crcl, crch, polyl":   "1 000 100 0 1000 1001 0000000000001010",
    "xor polyh, pins, uo":    "1 000 101 0 1011 1101 0000000000001110",
    "shl uio, x, 8":          "1 000 110 1 1111 0000 0000000000001000",
    "shr x, x, y":            "1 000 111 0 0000 0000 0000000000000001",
    # branch: 1 001 cond sel imm12 target
    "bcrcz 1":                "1 001 0000 0000 000000000000 00000001",
    "beq isr, 0xABC, 2":      "1 001 0001 0100 101010111100 00000010",
    "bne x, 1, 2":            "1 001 0010 0000 000000000001 00000010",
    "bltu y, 1, 2":           "1 001 0011 0001 000000000001 00000010",
    "bgeu z, 1, 2":           "1 001 0100 0010 000000000001 00000010",
    "bbs isr, 15, 9":         "1 001 0101 0100 000000001111 00001001",
    "bbc isr, 3, 9":          "1 001 0110 0100 000000000011 00001001",
    "bph uio3, 9":            "1 001 0111 1011 000000000000 00001001",
    "bpl ui3, 9":             "1 001 1000 0011 000000000000 00001001",
    "djnz y, 9":              "1 001 1001 0001 000000000000 00001001",
    "btxe 9":                 "1 001 1010 0000 000000000000 00001001",
    "brxf 9":                 "1 001 1011 0000 000000000000 00001001",
    "bfs 2, 9":               "1 001 1100 0010 000000000000 00001001",
    "bfc 3, 9":               "1 001 1101 0011 000000000000 00001001",
    "berr overrun, 9":        "1 001 1110 0000 000000000000 00001001",
    "berr rxovf, 9":          "1 001 1110 0001 000000000000 00001001",
    "berr stuff, 9":          "1 001 1110 0010 000000000000 00001001",
    "mov cfg, NRZI":          "1 000 000 1 0111 0000 0000100000000000",
    "mov cfg, MANCH | RESYNC | 3": "1 000 000 1 0111 0000 0001010000000011",
    "mov cfg, USB | TXCRC | CRCINV": "1 000 000 1 0111 0000 0001101100000000",
    # FIFO: 1 010 push nb hi 0 reg 0
    "pull osr":               "1 010 0 0 0 0 0011 00000000000000000000",
    "pull.nb osr.h":          "1 010 0 1 1 0 0011 00000000000000000000",
    "push isr.h":             "1 010 1 0 1 0 0100 00000000000000000000",
    "push.nb pins":           "1 010 1 1 0 0 1101 00000000000000000000",
    # control: 1 011 wpin wait 00000 clrf setf 0 tclr halt clrerr crc1 crc0 thalf tstart
    "tstart":                 "1 011 0000 000 00000 0000 0000 0 0 0 0 0 0 0 1",
    "wait fall ui4 | thalf | crc1 | setf 0 | clrf 3": "1 011 0100 011 00000 1000 0001 0 0 0 0 1 0 1 0",
    "crc0 | clrerr | halt | tclr | setf 3": "1 011 0000 000 00000 0000 1000 0 1 1 1 0 1 0 0",
    ".word 0xdeadbeef":       "11011110101011011011111011101111",
}


@pytest.mark.parametrize("line,bits", list(EVENTS.items()) + list(OTHERS.items()))
def test_encoding(line, bits):
    bits = bits.replace(" ", "")
    assert len(bits) == 32
    assert f"{one(line):032b}" == bits


def test_clause_order_does_not_matter():
    assert one("lo uo2 | out uo1 | in | wait tick | djnz 3") == one("djnz 3 | wait tick | in | out uo1 | lo uo2")


def test_disassembly_assembles_to_the_same_word():
    rng = random.Random(1)
    words = [rng.getrandbits(32) for _ in range(8000)]
    # random words rarely have all their unused fields at zero, so clear some fields as well
    masks = [0xF, 0xF00, 0x7800, 0x18000, 0xE0000000, 0xFF0FFFFF, 0xFFFF00, 0x7FFFF800, 0xFFF0FF00, 0x0F000000, 0xFFFFF]
    for _ in range(30000):
        w = rng.getrandbits(32)
        for m in rng.sample(masks, rng.randrange(1, 5)):
            w &= ~m & 0xFFFFFFFF
        words.append(w)
    texts = [isa.disasm(w) for w in words]
    assert sum(not t.startswith(".word") for t in texts) > 5000
    for i in range(0, len(words), 256):
        assert assemble("\n".join(texts[i:i + 256]), 256).words[0] == words[i:i + 256]


@pytest.mark.parametrize("line", list(EVENTS) + [k for k in OTHERS if k[0] != "."])
def test_legal_instructions_are_not_disassembled_as_data(line):
    assert not isa.disasm(one(line)).startswith(".word")


@pytest.mark.parametrize("line,message", [
    ("frob x", "unknown instruction"),
    ("mov x", "2 operand"),
    ("mov q, 1", "not a register"),
    ("mov pins, 1", "read-only"),
    ("pull pins", "read-only"),
    ("mov x, 65536", "outside"),
    ("mov x, -32769", "outside"),
    ("shl x, x, 16", "outside"),
    ("mov x, ui0", "not a pin"),
    ("mov x, nowhere", "unknown name"),
    ("mov x, 1 +", "bad expression"),
    ("mov x, __import__('os')", "cannot evaluate"),
    ("mov x, 1 // 0", "bad expression"),
    ("mov x, 1 << 99", "shift count"),
    ("mov x, 1.5", "cannot evaluate"),
    ("beq x, 4096, 0", "outside"),
    ("bbs x, 16, 0", "outside"),
    ("bfs 4, 0", "outside"),
    ("berr illegal, 0", "unknown error flag"),
    ("djnz pc, 0", "cannot count"),
    ("jmp 64", "outside"),
    ("wait fall uo0", "not an input"),
    ("wait tick ui0", "0 operand"),
    ("wait noon", "unknown wait"),
    ("out ui0", "not an output"),
    ("wait tick | wait tick", "more than one wait"),
    ("in | in", "more than one in"),
    ("jmp 0 | djnz 0", "more than one branch"),
    ("out uo0 | tgl uo1", "at most two pin"),
    ("lo uo0 | lo uo1 | lo uo2", "at most two pin"),
    ("lo uo0 | hi uo0", "same pin"),
    ("outdiff uo0 | lo uo1", "same pin"),
    ("tstart | lo uo0", "control clauses"),
    ("tstart | in", "control clauses"),
    ("tstart | jmp 0", "control clauses"),
    ("tstart | thalf", "exclude"),
    ("crc0 | crc1", "exclude"),
    ("setf 1 | clrf 1", "more than one action"),
    ("wait tick | jtick 0", "jtick"),
    ("a: nop\na: nop", "defined twice"),
    (".equ a 1\na: nop", "defined twice"),
    ("a: nop\n.equ a 1", "defined twice"),
    ("x: nop", "reserved word"),
    ("uo1: nop", "reserved word"),
    ("while: nop", "reserved word"),
    (".equ TXMSB 1", "reserved word"),
    (".equ a", "use: .equ"),
    (".thread 2", "use: .thread"),
    (".org 5", "unknown directive"),
    ("mov per, period(60000000, 100)", "does not fit"),
    ("drive uo0, 2", "level 2 is outside"),
    ("drive uo0", "2 operand"),
    ("wait level ui0", "2 operand"),
    ("wait level uo0, 1", "not an input"),
    ("bpin ui0, 1", "3 operand"),
    ("bpin ui0, ui1, 0", "level must be a number"),
    ("drive uo0, 1 | lo uo0", "same pin"),
    ("mov x, 1 < 2 < 3", "cannot evaluate"),
    ("mov x, ui0 == ui0", "cannot evaluate"),
    (".else", "unexpected"),
    (".endif", "unexpected"),
    (".if 1\n.else\n.else", "unexpected"),
    (".if later", "unknown name"),
    (".if 0\n.endif 1", "unexpected"),
    ("mov per, period(1000, 1010)", "does not fit"),
])
def test_errors_name_the_line(line, message):
    with pytest.raises(AsmError, match=message) as e:
        assemble("\n" + line, 64)
    assert str(e.value).startswith(f"line {2 + line.count(chr(10))}: ")


def test_program_must_fit():
    assert len(assemble("nop\n" * 64).words[0]) == 64
    with pytest.raises(AsmError, match="longer than 64"):
        assemble("nop\n" * 65)


def test_labels_belong_to_their_thread():
    p = assemble("a: nop\n jmp a\n.thread 1\n nop\n nop\na: jmp a ; comment\n.thread 0\nb: jmp b")
    assert [w & 0xFF for w in p.words[0]] == [0, 0, 2]
    assert p.words[1][2] & 0xFF == 2
    with pytest.raises(AsmError, match="unknown name"):
        assemble("a: nop\n.thread 1\n jmp a")


def test_expressions():
    p = assemble(".equ CLK 60_000_000\n.equ RX uio3\n mov per, period(CLK, 115200)\n mov frac, frac(CLK, 115200)\n"
                 "mov cfg, inpin(RX) | RXMSB | CRC_RX\n mov x, ~0 & (7 // 2 + 0x10 * 2 - 1) % 100 ^ 1\n mov x, outpin(uo5) << 2 >> 1")
    assert [w & 0xFFFF for w in p.words[0]] == [520, 213, 11 | 1 << 5 | 2 << 6, 34 ^ 1, 10]    # 60e6/115200 = 520.8333 = 520 + 213.3/256


def test_operations_chosen_by_a_constant():
    for v, (drive, wait, branch) in enumerate((("lo", "low", "bpl"), ("hi", "high", "bph"))):
        assert one(f"drive uo3, {v} | in") == one(f"{drive} uo3 | in")
        assert one(f"tgl uo1 | drive uio3, 1 - {1 - v}") == one(f"tgl uo1 | {drive} uio3")
        assert one(f"wait level uio2, {v} | out uo1") == one(f"wait {wait} uio2 | out uo1")
        assert one(f"wait level ui2, {v} | setf 1") == one(f"wait {wait} ui2 | setf 1")
        assert one(f"bpin ui4, {v}, 9") == one(f"{branch} ui4, 9")


def test_conditional_assembly():
    src = """
        .equ A 1
        .equ B A + 1 ; a comment
        .if A == 1
          mov x, B
          .if B > 2
            frob, this line is never read
            .if nonsense
            .else
            .endif
          .else
l:          mov x, 11
          .endif
        .else
l:        mov x, 12
          .if A
            mov x, 13
          .endif
        .endif
        jmp l"""
    values = lambda **d: [w & 0xFFFF for w in assemble(src, defines=d).words[0][:-1]]
    assert values() == [2, 11]
    assert values(A=0) == [12]
    assert values(A="3 - 1") == [12, 13]
    assert values(B=2) == [2, 11] and values(A="1", B="0") == [0, 11]
    with pytest.raises(AsmError, match="no .equ for C"):
        assemble(src, defines={"C": 1})
    with pytest.raises(AsmError, match="line 2: '.if' without"):
        assemble("nop\n.if 1\nnop")
    assert [one(f"mov x, {e}") & 1 for e in ("1 < 2", "2 <= 1", "1 != 2", "2 > 1", "1 >= 2", "3 == 3")] == [1, 0, 1, 1, 0, 1]
    assert assemble(".equ P uo0\n lo P", defines={"P": "uio3"}).words[0] == [one("lo uio3")]


def test_command_line(tmp_path):
    src, out = tmp_path / "p.s", tmp_path / "p.hex"
    src.write_text("lo uo0\n.thread 1\nhalt\n")
    run = lambda *a: subprocess.run([sys.executable, asm.__file__, *map(str, a)], capture_output=True, text=True)
    assert run(src, "-o", out).returncode == 0
    assert out.read_text() == "@0\n00200000\n@40\nb0000020\n"
    assert "b0000020  halt" in run(src).stdout
    src.write_text(".equ N 1\nmov x, N\n")
    assert "mov x, 1\n" in run(src).stdout and "mov x, 7\n" in run(src, "-D", "N=7").stdout
    assert run(src, "-D", "N").returncode == 1 and "no .equ for M" in run(src, "-D", "M=1").stderr
    src.write_text("bad\n")
    r = run(src, "-o", tmp_path / "none.hex")
    assert r.returncode == 1 and "line 1: unknown instruction 'bad'" in r.stderr and not (tmp_path / "none.hex").exists()
