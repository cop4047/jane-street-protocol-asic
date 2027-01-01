"""SPI host for the pins of tt_um_cop4047_proto_emu: what the RP2350 of the demo board does (docs/HOST.md)."""
import os
import sys

from cocotb.triggers import Timer

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _d in ("toolchain", "model"):
    sys.path.insert(0, os.path.join(ROOT, _d))

STATUS, WPROG, RPROG, PUSH, POP, RUN, ID = range(7)
SCK, MOSI, CS_N = 5, 6, 7                 # ui pins
MISO = 7                                  # uo pin
IDLE = 1 << CS_N


class Host:
    """Bit-bangs SPI mode 0.  `half_ps` is half an SCK period; it need not have anything to do with the core clock, whose period is `clk_ps`."""

    def __init__(self, dut, half_ps, clk_ps):
        self.dut = dut
        self.half = half_ps
        self.fastest_answer = 3 * clk_ps  # docs/HOST.md: to the chip up to clk / 4, from the chip up to clk / 6
        self.lead, self.gap = 4 * half_ps, 8 * half_ps          # CS# low before the first SCK, and high between transactions
        self.pins = IDLE                  # what the host drives on ui[7:5]
        self.user = 0                     # what the test drives on ui[4:0]
        self.drive()

    def drive(self):
        self.dut.ui_in.value = self.pins | self.user

    def set_user(self, value):
        self.user = value & 0x1F
        self.drive()

    def _pin(self, pin, level):
        self.pins = self.pins & ~(1 << pin) | level << pin
        self.drive()

    async def select(self):
        self._pin(CS_N, 0)
        await Timer(self.lead, unit="ps")

    async def deselect(self):
        await Timer(self.half, unit="ps")
        self._pin(CS_N, 1)
        await Timer(self.gap, unit="ps")

    async def bits(self, value, n=8):
        """n bits, MSB first.  The answer is sampled at the rising edge, as an SPI controller does."""
        got = 0
        for i in reversed(range(n)):
            self._pin(MOSI, value >> i & 1)
            await Timer(self.half, unit="ps")
            got = got << 1 | int(self.dut.uo_out.value) >> MISO & 1
            self._pin(SCK, 1)
            await Timer(self.half, unit="ps")
            self._pin(SCK, 0)
        return got

    async def command(self, op, thread=0, data=()):
        """One transaction.  Returns the byte that came back with the command and those that came back with the data."""
        # Faster, the first bit of each answer is sampled before the answer is there.  It is a 0 then, which looks right most of the time.
        assert op not in (STATUS, RPROG, POP, ID) or self.half >= self.fastest_answer, "answers are promised up to clk / 6 only"
        await self.select()
        first = await self.bits(op << 4 | thread)
        rest = [await self.bits(b) for b in data]
        await self.deselect()
        return first, rest

    async def load(self, thread, words, addr=0):
        await self.command(WPROG, thread, [addr] + [w >> s & 0xFF for w in words for s in (24, 16, 8, 0)])

    async def read_program(self, thread, n, addr=0):
        """The word at the address needs one byte of time to be fetched: the first answer after the address byte is a dummy."""
        _, d = await self.command(RPROG, thread, [addr, 0] + [0] * (4 * n))
        return [int.from_bytes(bytes(d[2 + 4 * i:6 + 4 * i]), "big") for i in range(n)]

    async def run(self, mask):
        await self.command(RUN, 0, [mask])

    async def push(self, thread, data):
        return (await self.command(PUSH, thread, data))[1]

    async def pop(self, thread, n):
        return (await self.command(POP, thread, [0] * n))[1]

    async def status(self, thread):
        _, (flags, rx, tx, pc) = await self.command(STATUS, thread, [0] * 4)
        return {"halted": flags >> 7, "illegal": flags >> 6 & 1, "rxovf": flags >> 5 & 1, "overrun": flags >> 4 & 1,
                "flags": flags & 15, "rx": rx, "tx": tx, "pc": pc}
