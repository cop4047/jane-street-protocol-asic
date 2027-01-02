# Pin-protocol processor: instruction set, version 4

Two independent threads each execute one 32-bit instruction per clock. An instruction waits for an event and then, in the
clock in which the event is seen, does all of its work at once: drive up to two pins, shift a bit out, shift a bit in, update the
CRC, count a loop and branch. One protocol bit therefore costs one or two instructions.

`model/emu_model.py` is the reference for every clock; where this text and the model disagree, that is a bug.

## 1. Design decisions

| Decision | Reason | Price |
|---|---|---|
| Two full threads, not one that alternates between two programs | At 60 MHz half a 10BASE-T bit is 3 clocks, which a thread that owns every second clock cannot hit. A thread's timing never depends on what the other one does. | Second copy of the datapath |
| Own program bank per thread | One read port per bank; no arbitration, so no jitter | Threads cannot share code |
| The next address, not the current one, goes to the program store | Taken branches cost nothing, and a RAM with a registered address has the same timing as flip-flops | Critical path is condition → next address → store |
| Free-running timer instead of delay counts in the instructions | Bit times do not depend on the length of the code path and do not drift; a missed deadline sets an error flag | 25 flip-flops per thread |
| CRC as a right-shifting LFSR with a programmable polynomial | One circuit for every CRC up to 32 bits, whatever its bit order | 32 flip-flops per thread more than a fixed polynomial |
| Line codes work inside `out` and `in`, chosen by `cfg` | A 10BASE-T bit has 6 clocks: no time to compute half bits in software. The programs count bits and never see a stuffed one | 8 flip-flops per thread, with the error flag and the two bits of `cfg`; an instruction can take a second pass, which is one more input of the next address |
| Unknown signals are measured by circuits beside the threads, not by programs | Four pins at once and every clock, while both threads go on with their work | About 580 flip-flops, 0.061 mm², the time bases of the threads included (section 6) |
| A thread that gets other rules starts again from the top | The hardware needs no list of what a program could be waiting for, and nothing old is left in a register | A program that races has to read its rules first (section 7) |
| Words go from one thread to the other through a FIFO, not through the host | A protocol comes in and another one goes out without anybody else, and an object crosses whole or not at all | 182 flip-flops, 0.016 mm² (section 8) |
| Pins named in the instruction, except the receive pin | Programs read like a waveform; two pins change in the same clock | 8 instruction bits for the output pins |

State, counted from the definitions below (64 instructions per thread, FIFOs of 8 bytes). This is arithmetic, not a
synthesis result:

| Item | Bits |
|---|---:|
| Program store, 2 × 64 × 32 | 4096 |
| Threads, 2 × (x y z osr isr per 96, frac 8, cfg 14, crc 32, poly 32, pc 6, timer 25, line code 5, error flags 4, halted 1) | 446 |
| FIFO data, 4 × 8 × 8, and pointers, 4 × 8 | 288 |
| Pins: out 16, oe 8, synchroniser and edge detector 48 | 72 |
| Shared flags 4, run bits 2 | 6 |
| Rational time bases, 2 × (n 16, d 16, accumulator 16, tick 1) | 98 |
| Learner 354, and its time base 17 | 371 |
| CRC hunter 109, and its source 2 | 111 |
| Rule dictionary, 8 × 4 × 16 | 512 |
| Race 51; data objects 422, of which 256 are the buffers of the two lanes | 473 |
| Bridge: 16 words of 9 bits, marks 16, pointers 20, 2 | 182 |
| **Total** | **6655** |

The program store is 62 % of it, so it is not made of flip-flops but of four SRAM macros of the PDK. Targets have 8 bits, so a bank can
grow to 256 instructions without a change to the encoding, with larger macros.

## 2. Programmer's view

### Registers (per thread, 16 bits unless noted)

| No. | Name | Use |
|---:|---|---|
| 0 | `x` | general; the loop counter of event instructions |
| 1, 2 | `y`, `z` | general |
| 3 | `osr` | output shift register |
| 4 | `isr` | input shift register |
| 5 | `per` | timer period, whole clocks; 0 stops the timer |
| 6 | `frac` | timer period, 1/256 clocks (8 bits) |
| 7 | `cfg` | configuration, below |
| 8, 9 | `crcl`, `crch` | CRC remainder, bits 15:0 and 31:16 |
| 10, 11 | `polyl`, `polyh` | CRC polynomial, bits 15:0 and 31:16 |
| 12 | `pc` | reads as the address of the instruction itself; writing it jumps |
| 13 | `pins` | read only: synchronised inputs, `uio` in 15:8, `ui` in 7:0 |
| 14 | `uo` | write: high byte selects pins, low byte is their level. Read: output flops |
| 15 | `uio` | write: the same for `uio`, and drives the selected pins. Read: `uio_oe` in 15:8, output flops in 7:0 |

Registers shorter than 16 bits read with zeros above.

### `cfg`

| Bits | Name | Meaning |
|---|---|---|
| 3:0 | receive pin (`inpin(p)`) | sampled by `in` and watched by `RESYNC` |
| 4 | `TXMSB` | 0: `osr` shifts right, bit 0 first. 1: shifts left, bit 15 first |
| 5 | `RXMSB` | 0: bits enter `isr` at bit 15 and move right. 1: at bit 0 and move left |
| 7:6 | `CRC_TX`, `CRC_RX` | 1: feed the bits sent. 2: feed the bits received. 0, 3: neither |
| 8 | `TXCRC` | `out…` sends the CRC register instead of `osr`; the CRC takes in nothing meanwhile |
| 9 | `CRCINV` | `TXCRC` sends the complement |
| 10 | `RESYNC` | every edge on the receive pin restarts the timer at half a period |
| 12:11 | – (0), `NRZI` (1), `MANCH` (2), `USB` (3) | line code of `out…` and `in`, below |
| 13 | `DPLL` | the ticks come from the rational time base instead of the timer, section 6 |
| 15:14 | – | reserved |

Reserved bits ignore writes and read as zero.

### Line codes

They change what `out`, `outod`, `outdiff` and `in` do with a bit. Shift registers, CRC and loop counters always see the decoded bits.

| Code | Sending | Receiving |
|---|---|---|
| `NRZI` | a 0 is the inverse of what the output flop of pin A has, a 1 leaves it as it is | a bit is 1 if the receive pin has the same level as at the last `in` |
| `USB` | NRZI, and after the sixth 1 in a row a 0 that is in no register | NRZI, and the bit after the sixth 1 is dropped; if it is a 1, the error flag `stuff` is set |
| `MANCH` without `RESYNC` | the complement of the bit, then the bit (10BASE-T: a 1 rises in the middle) | no change |
| `MANCH` with `RESYNC` | no change | the timer finds the edges in the middle of the bits, below |

* **Two passes.** An instruction that has to put two symbols on the line, or to drop one, runs twice, and it waits twice if it has a wait: `wait tick | outdiff uo0 | djnz bit` with
  a timer of half a bit sends whole Manchester bits. The first pass drives the pins, samples for the next `in`, and takes its tick; shift registers, CRC, `x` and the
  branch follow in the second one.
* USB: the sixth 1 is delivered at once, and the *next* `in` drops the stuffed bit. So a program sees each bit in the clock in which it was sampled, which it needs
  to notice the end of a packet. A sender puts the stuffed bit on the line before the next instruction, also after the last bit of a CRC.
* USB counts the ones of `out` if an instruction has both `out` and `in`. The count is 0 after the start of the thread and only `USB` changes it.
* Every `in` stores the level for the next NRZI bit, whatever the code is.
* **Manchester receiver.** After each edge that counts, and after `tstart` or `thalf`, the thread is blind for edges until the timer has expired once; that expiry is not a tick. The next edge counts, and
  restarts the timer with a *whole* period. With `per` = 3/4 of a bit the edge between two equal bits is skipped, the one in the middle of the next bit is seen, and a tick means that there was
  none for 6/4 of a bit: the signal has ended. While the thread is blind, waits for edges on *any* pin do not see them.
* Change the code between bits, not between the two passes: `tstart` clears a second pass that is still to come.

### Pins

A 4-bit code names a pin. As an input, 0–7 is `ui0`–`ui7`; as an output, 0–7 is `uo0`–`uo7`. 8–15 is `uio0`–`uio7` either way.

* The host link of the chip shares `ui5`–`ui7` and takes the pin of `uo7` (docs/HOST.md); the other 20 pins are free.
* **Inputs** pass two flip-flops. An instruction in clock *n* sees the level that was at the pin at the clock edge ending clock
  *n* − 2. An *edge* is a difference between the levels seen in clock *n* and clock *n* − 1; edges are not remembered.
* **Outputs** are flip-flops: a pin written in clock *n* changes at the edge that ends clock *n*.
* `uio` pins have an output enable. *Drive* sets it; *release* clears it and leaves the output flop alone, so an open-drain line is
  never driven high for an instant on its way to high impedance. `uo` pins have no enable: a released `uo` pin is high.
* If both threads write a pin in the same clock, thread 0 wins, separately for the level and for the enable.

### Timer

`per` + `frac`/256 is the period in clocks; the fraction is accumulated, so the average is exact and no edge is more than one
clock off. The timer runs by itself while `per` ≠ 0. When it expires a *tick* becomes available, in that same clock; a wait for a tick
takes it. One tick is kept until it is taken. If another arrives before that, one is lost and the `overrun` flag is set.

* `tstart` in clock *n* makes the next tick available in clock *n* + `per`; `thalf`, in clock *n* + ⌊`per`/2⌋ (at least 1 clock later in
  both cases). Both drop a waiting tick and clear the accumulated fraction. An edge under `RESYNC` acts like `thalf`, or like `tstart` with `MANCH`; an explicit
  restart in the same clock takes precedence.
* A wait completing in the clock of a restart still takes its tick.
* A new `per` or `frac` counts from the next reload on. After the change from 0 the timer continues from where it stopped, which is
  zero after reset; use `tstart` to define the phase.

### FIFOs

Each thread has a FIFO of bytes from the host and one to the host (8 deep by default). A byte becomes visible to the other side in
the clock after it was written. A write into a full FIFO is dropped, even if a byte is read in the same clock.

### Shared flags

Four flags are visible to both threads. Changes are seen one clock later. Setting wins over clearing in the same clock.

### Error flags (per thread, sticky)

`stuff`: a seventh 1 in a row was received under `USB`. `overrun`: a tick was lost, also one that nobody wanted because the thread was idle; see the example in section 5. `rxovf`: `push.nb` dropped a byte. `illegal`: a reserved instruction was reached;
the thread has stopped, and only a restart clears it. `clrerr` clears `stuff`, `overrun` and `rxovf`; an error in the same clock stays set.

### Running

While its run bit is 0 a thread is held in reset: `pc` = 0 and all registers, the timer and the error flags are 0. The other
state (pins, FIFOs, shared flags) is not touched by it, only by `rst_n`, which clears all of it. The program store has no reset;
stop the threads before `rst_n`, or load it again (HOST.md). `halt` and
reserved instructions stop the thread at their own address with all of its state intact, the timer and the error flags included.
Addresses wrap at the size of the bank.

## 3. Instructions

Every instruction takes one clock, plus the clocks it waits. While it waits it has no effect.

### Event (bit 31 = 0)

| 30:28 | 27:24 | 23:21 | 20:17 | 16:15 | 14:11 | 10 | 9:8 | 7:0 |
|---|---|---|---|---|---|---|---|---|
| wait | wait pin | op A | pin A | op B | pin B | in | branch | target |

| Code | Wait until | | Op A | | Op B | | Branch |
|---:|---|---|---|---|---|---|---|
| 0 | (no wait) | | – | | – | | next instruction |
| 1 | `tick` | | `lo` drive 0 | | `lo` | | `djnz`: `x` ← `x` − 1, taken if the result is not 0 |
| 2 | `rise p` | | `hi` drive 1 | | `hi` | | `jmp`: always |
| 3 | `fall p` | | `tgl` drive the inverse of the output flop | | `z` | | `jtick`: taken if the wait saw no edge |
| 4 | `edge p` | | `out` shift a bit out, drive it | | | | |
| 5 | `high p` | | `outod` shift a bit out: drive 0, release for 1 | | | | |
| 6 | `low p` | | `z` release | | | | |
| 7 | `edge_or_tick p` | | `outdiff` shift a bit out: drive it, and its inverse on pin A xor 1 | | | | |

* A loop entered with `x` = *N* runs *N* times; 0 means 65536.
* Vacated `osr` bits become 0.
* `edge_or_tick` takes a tick that is available even if an edge ended the wait. `jtick` after any other wait is never taken.
* `in` samples the receive pin in the clock in which the wait completes. `out` and `in` in one instruction are independent.
* If A and B name the same pin, A wins (level and enable separately). The assembler refuses it.

### ALU (31:28 = 1000)

| 27:25 | 24 | 23:20 | 19:16 | 15:0 |
|---|---|---|---|---|
| op | I | rd | ra | immediate, or register number in 3:0 |

`rd` ← `ra` op `b`, with `b` the immediate if I = 1. Ops 0–7: `mov` (`b`), `add`, `sub`, `and`, `or`, `xor`, `shl`, `shr` (logical; count is `b` mod 16).

### Branch (31:28 = 1001)

| 27:24 | 23:20 | 19:8 | 7:0 |
|---|---|---|---|
| condition | select | immediate | target |

| Code | Syntax | Taken if |
|---:|---|---|
| 0 | `bcrcz L` | the 32-bit CRC register is 0 |
| 1–4 | `beq` `bne` `bltu` `bgeu` `r, imm12, L` | `r` =, ≠, <, ≥ the immediate, unsigned |
| 5, 6 | `bbs` `bbc` `r, bit, L` | the bit is 1, 0 (immediate mod 16) |
| 7, 8 | `bph` `bpl` `p, L` | the input is high, low |
| 9 | `djnz r, L` | `r` ← `r` − 1 is not 0. `pc` cannot be counted |
| 10 | `btxe L` | the FIFO from the host is empty |
| 11 | `brxf L` | the FIFO to the host is full |
| 12, 13 | `bfs` `bfc` `flag, L` | the shared flag (select mod 4) is 1, 0 |
| 14 | `berr overrun, L`, `berr rxovf, L`, `berr stuff, L` | the error flag is set (select mod 4: 0, 1, and 2 or 3) |
| 15 | – | reserved |

### FIFO (31:28 = 1010)

| 27 | 26 | 25 | 24 | 23:20 | 19:0 |
|---|---|---|---|---|---|
| 0 pull, 1 push | nb | high | 0 | register | 0 |

`pull r` loads a byte from the host into bits 7:0, `pull r.h` into 15:8; the other half becomes 0. `push r` and `push r.h` send bits 7:0 and 15:8.
They wait while the FIFO is empty or full. With `.nb` they never wait: a pull from an empty FIFO changes nothing, a push into a full one sets
`rxovf`. The `.h` forms match the shift directions: a byte sent MSB first starts in 15:8, one received LSB first ends there.

### Control (31:28 = 1011)

| 27:24 | 23:21 | 20:16 | 15:12 | 11:8 | 7 | 6 | 5 | 4 | 3 | 2 | 1 | 0 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| wait pin | wait | 0 | `clrf` 3:0 | `setf` 3:0 | 0 | `tclr` | `halt` | `clrerr` | `crc1` | `crc0` | `thalf` | `tstart` |

Any combination acts in the clock in which the wait completes. `tclr` drops a waiting tick. `crc0` clears the CRC register, `crc1` sets it to
ones over the width of the polynomial. If both of a pair are set, `thalf` and `crc1` win; the assembler refuses it.

### Signal units (31:28 = 1100)

`sget rd, sig` and `sput sig, reg` or `sput sig, imm16`: sections 6 to 8.

31:28 = 1101 to 1111 are reserved. Bits shown as 0 are ignored by the hardware.

## 4. CRC

For each bit *b*: `crc` ← (`crc` >> 1) xor (`poly` if `crc`[0] xor *b*, else 0).

The polynomial is written bit-reversed over its width *w*, without its highest term, so its highest set bit is always bit *w* − 1. The coefficient
of the highest power is in bit 0, which is the first one on the wire, so `TXCRC` needs no width or bit order setting. A CRC whose
definition shifts left gives the same bits on the wire; only its value in the register is mirrored.

| Use | `poly` | Start | Sent |
|---|---|---|---|
| CRC-32, Ethernet | `0xEDB88320` | ones | inverted |
| CRC-16, USB data | `0xA001` | ones | inverted |
| CRC-5, USB token | `0x14` | ones | inverted |
| CRC-16, polynomial 0x1021 (XMODEM) | `0x8408` | zeros | as is |
| CRC-15, CAN | `0x4CD1` | zeros | as is |
| Even / odd parity | `1` | zeros / ones | as is |

After receiving a message and its CRC, the register is 0 if the CRC is sent as is, and a constant that depends only on the
polynomial if it is sent inverted (`0xDEBB20E3` for Ethernet).

## 5. Assembly language

One instruction per line; `;` starts a comment; `name:` labels an address. The clauses of an event are separated by `|` in any order:

```
        .equ TX uo0
        .equ CLK 60000000
        .thread 0                   ; UART transmitter, 8N1
        hi TX
        mov per, period(CLK, 115200)
        mov frac, frac(CLK, 115200)
        tstart
next:   pull osr
        mov x, 8
        tclr | clrerr               ; forget the ticks that passed while idle
        wait tick | lo TX           ; start bit
bit:    wait tick | out TX | djnz bit
        wait tick | hi TX           ; stop bit
        wait tick
        berr overrun, late          ; a bit was late: tell the host
        jmp next
late:   halt
```

* Event clauses: `wait …`, `lo` `hi` `z` `tgl` `out` `outod` `outdiff` with a pin, `in`, and one of `djnz L`, `jmp L`, `jtick L`. At most two pin operations; one of them must be
  `lo`, `hi` or `z`. `nop` does nothing for a clock.
* Control clauses combine with each other and with a wait: `wait fall ui0 | thalf | crc1`.
* `sget r, sig` and `sput sig, r` or `sput sig, expr`; the names of the signal registers and their constants are in sections 6 to 8.
* `djnz L` counts `x` in an event instruction; `djnz r, L` is the branch instruction.
* A subroutine is called with `mov y, back` and `jmp send`, and returns with `mov pc, y`.
* `.equ NAME expr`, `.thread 0|1`, `.thread both` (the same instructions for both threads), `.word expr`.
* `.if expr` … `.else` … `.endif` assembles one part or the other. They can be nested; the condition can use constants, not labels.
* Three forms take a level from a constant, for programs that serve either polarity: `drive p, v` is `hi p` or `lo p`, `wait level p, v` is `wait high p` or
  `wait low p`, and `bpin p, v, L` is `bph p, L` or `bpl p, L`.
* Expressions: integers, names, pins, labels, `+ - * // % & | ^ ~ << >>`, one comparison (1 or 0), and `period(clk, rate)`, `frac(clk, rate)`, `inpin(p)`, `outpin(p)`. `period` and `frac` round to the nearest 1/256
  clock.

`python3 toolchain/asm.py prog.s` prints a listing. `-D NAME=value` replaces the value of an `.equ`, `-D RATE=9600` or `-D TX=uo4` for example. With `-o prog.hex` it writes a `$readmemh` image, thread *t* at word *t* × depth.

## 6. Signal units

Four circuits that look at a line faster than a program could, for signals about which nobody has told the chip anything. Each thread has a second time base of its own; the learner and the CRC hunter exist once
and belong to both threads. A program reads and writes them with

| 31:28 | 27 | 26 | 25, 19:16 | 24 | 23:20 | 15:0 |
|---|---|---|---|---|---|---|
| 1100 | 0 `sget rd, sig` / 1 `sput sig, b` | 0 | signal register, 5 bits | I | rd (0 for `sput`) | `sput`: immediate, or register number in 3:0 |

| No. | Name | | Content |
|---:|---|---|---|
| 0, 1 | `pll_n`, `pll_d` | read, write | time base of the own thread: *n*/*d* ticks per clock |
| 2 | `learn` | write | bit 0 `LEARN_ARM` begin, bit 1 `LEARN_STOP` use the edges seen so far, 7:4 the pins to look at (0: all four) |
| | | read | 1:0 mode, 3:2 line code, 5:4 busiest pin, 7:6 its partner, 8 credible, 14 busy, 15 done |
| 3 | `roles` | read | two bits per pin, `ui0` in 1:0: 0 quiet, 1 clock, 2 data, 3 frame |
| 4, 5 | `unit_n`, `unit_d` | read | the shortest symbol lasts `unit_d`/`unit_n` clocks: just what `pll_n` and `pll_d` take |
| 6 | `pairs` | read | 5:0 differential, 13:8 the same signal, for the pins 01, 02, 03, 12, 13, 23 |
| 7 | `hunt` | write | bit 0 `HUNT_START`, 1 `HUNT_END`, 2 `HUNT_ARM`, 3 `HUNT_T1` bits of thread 1, 4 `HUNT_ON` take in bits |
| | | read | 3:0 best hypothesis, 4 there is one, 5 it is the only one, 11:8 frames judged, up to 15 |
| 8 | `crcs` | read | one bit per hypothesis that fits all frames so far |

Registers 9 to 11 and 16 to 26 are in section 7, 12, 13 and 27 to 29 in section 8. Other numbers read as 0, and a write to them or to a register that only reads does nothing. If both threads write `learn`, or `hunt`, in the same clock, thread 0 wins. The learner and the hunter are cleared
by `rst_n` only, a time base also while its thread is stopped.

### Rational time base

With `cfg` bit 13 (`DPLL`) all ticks of a thread come from an accumulator: in every clock it goes up by `pll_n`, and when it reaches `pll_d`, that is taken off and there is a tick (Bresenham's line). The average is
exact for every ratio of two 16-bit numbers and no tick is more than one clock off, where the timer rounds the period to 1/256 clock. 115200 baud from 60 MHz is 6/3125.

* `tstart`, `thalf`, `tclr`, `RESYNC`, `MANCH` and `overrun` work as with the timer. After a start the *k*-th tick comes after ⌈*k* *d*/*n*⌉ clocks, after `thalf` ⌊*d*/2⌋/*n* clocks earlier, rounded up in the same way. (The timer rounds half a period down.) So an edge under `RESYNC` puts the phase right in one clock:
  a DPLL without a loop filter. That is right for bursts, which leave no time to lock; it also follows every bit of jitter, as does the timer.
* *n* ≤ *d* is expected. *d* = 0 stops it.
* **Use `tstart` after changing `pll_n` or `pll_d`.** The accumulator keeps its value, and if that is many times the new *d*, there is a tick in every clock until it is worn off.
* The timer runs on, unseen, so a program can change between the two.

### Learner

It watches `ui0`–`ui3` after the synchroniser. Without knowing a protocol it says which pin is a clock, which pins belong together, how long a symbol is and which line code it looks like. It takes about 180 edges of the busiest pin:
16 to find that pin, 16 runs for the shortest one, 16 more of about that length for their average (it looks at up to 64 for that), 128 edges for the statistics, then 11 clocks.

| Result | How it is decided |
|---|---|
| mode 1, clocked | At one of its levels the busiest pin lasts one symbol, with exceptions of at most 1/16 of its edges. The partner is no frame, has at least 8 edges, and 5/8 of them fall into the same level of the clock |
| mode 2, differential; 3, redundant | Two pins with at least 32 edges each, neither with more than twice those of the other, and after 3/4 of the edges the levels are different; equal |
| mode 0, single | none of these |
| role frame | at least 15/16 of the edges of the busiest pin fall into one level of this pin, and it has at most a quarter as many edges |
| line code 2, `MANCH` | runs of one and two symbols, at least 1/8 of two, at most 1/16 of longer ones; pauses do not count. The symbol is half a bit |
| line code 3, `USB` | after a pause of ten symbols or more come six runs of one symbol and a longer one, the SYNC, and no burst begins in another way. A single pulse between two pauses is no burst, and neither are up to six runs of one symbol that end with a pause |
| credible | at least 16 edges, 1/8 of the runs last one symbol, some run was measured from end to end (less than 2^16 clocks), and the first average had four runs, or 2^15 clocks |

* The line code has the numbers of `cfg` 12:11, so a program can shift it there. NRZI without a SYNC cannot be told from plain levels, and is reported as 0.
* If several pins could be the partner, or are the busiest one at the same time, it is the lowest of them.
* Clocked has priority. Data of an SPI bus that look like its clock, or an inverted copy of a clock, are still in `pairs`.
* The symbol is an average over the runs that are not pauses, without rounding, up to 2^16 clocks or 255 symbols in all. For clocked signals it is the shorter phase of the clock.
* A pin has to keep a new level for two clocks, else it was a glitch. The two pins of a pair may change one clock apart.
* It measures again by itself if a run is shorter than 3/4 of the shortest one so far, or if another pin has 128 edges before this one has 96. So a signal that changes meanwhile takes longer, and two pins that send by turns can keep it busy for ever.
  A silent line gives no answer either. `LEARN_STOP` asks for one.
* If the answer is not credible, the other registers hold what was known until then, which can be of an earlier signal: `unit_n` and `unit_d` mean nothing.
* A new `LEARN_ARM` clears the answer. The threads and the pins are not affected by anything it does.

What it cannot do, found by simulation:

* The symbol needs at least 4 clocks (15 Mbit/s), 3 for each half of a Manchester bit, 6 for USB, 8 for the shorter phase of an I2C clock. At exactly 4 clocks with jitter about one measurement in 4,000 misses the length by more than the tests allow.
* It counts the symbols of each run as a whole number. A pause of *g* < ½ symbol behind every byte of a UART therefore makes the symbol about *g*/10 too long, and near half a symbol (1.5 stop bits) the error can reach 5 %. Pauses of whole symbols do no harm.
* **A verdict is statistics, not proof.** A UART with exactly one pause within the measurement is taken for USB if the first byte after it is `0x15` or `0x95`, which look like a SYNC: 84 of 12,000 random ones (0.7 %). With no pause or with many
  it was 0 of 1,500 each. A program that relies on the line code should measure twice.
* A signal that never has a single symbol between two edges, for example a UART that sends only `0xCC`, has no visible symbol length: the shortest run is reported.

### CRC hunter

It answers which CRC the frames of an unknown protocol end with. Four polynomials, a register that starts with zeros or with ones, a CRC sent as it is or inverted: 16 hypotheses are tested at once, one bit per clock. Hypothesis
4 *p* + 2 (starts with ones) + (inverted):

| *p* | CRC | `poly` | Left in the register if it is sent inverted |
|---:|---|---|---|
| 0 | CRC-5, USB token | `0x14` | `0x06` |
| 1 | CRC-8, polynomial 0x07 | `0xE0` | `0xCF` |
| 2 | CRC-15, CAN | `0x4CD1` | `0x300B` |
| 3 | CRC-16, polynomial 0x1021 (CCITT, X.25) | `0x8408` | `0xF0B8` |

It takes in the decoded bits that `in` delivers in one thread, without stuffed bits. A thread writes `HUNT_ARM | HUNT_START | HUNT_ON` before the first frame, `HUNT_START | HUNT_ON` before each other one and `HUNT_END | HUNT_ON` behind each. (Add
`HUNT_T1` every time for the bits of thread 1: each write sets bits 3 and 4 anew.) Nobody has to know where the CRC begins, because message and CRC together leave a constant.

* A hypothesis has to fit every frame since `HUNT_ARM`. A wrong one with *w* bits fits a random frame once in 2^*w* times, so use at least four frames for a CRC-5. One damaged frame removes the right one, too: check the frames otherwise, or arm again.
* `HUNT_END` judges the bits before this clock; a bit in the same clock is not part of that frame. A bit in the clock of `HUNT_START` or `HUNT_ARM` is dropped. `HUNT_END` without a bit since the last command does nothing.
* `HUNT_END | HUNT_START` ends one frame and begins the next.
* If several hypotheses are left, the best one is that with the highest number, which has the longest CRC. Messages of zeros only cannot tell the start values apart.
* No program in `examples/` uses it, and neither does the race: a rule has the CRC that the host has written into it, and the one that the learner makes for slot 7 has none.
* CRC-16 of USB data (`0xA001`) and CRC-32 are not among the four. They are only tested by a program that suspects them, with the CRC of its thread.

## 7. Rules, race and data objects

What a receiver has to know about a protocol fits into 64 bits. The chip keeps eight such **rules** in a dictionary. In a **race** both threads run the same receiver on the same pins, each with the rules
of another slot, and say after every word whether it was good. The one that is clearly ahead leads, and what it receives leaves the chip on `uo6` as **data objects**, without a host. `examples/race.s` is
the receiver and `examples/rules.s` fills the dictionary.

| No. | Name | | Content |
|---:|---|---|---|
| 9 | `race` | write | bit 0 `RACE_GOOD` the bytes since the last report are good; 1 `RACE_PROOF` and their CRC fits; 2 `RACE_BAD` they are not, which counts more than 0 and 1; 3 `RACE_ON`; 4 `RACE_OFF`; 5 `RACE_SLOT` use slot 10:8, only outside of a race; 6 `RACE_AUTO`, together with `RACE_ON`: ask the learner, too; 7 `RACE_BRIDGE`, together with `RACE_ON`: section 8 |
| | | read | 0 on, 1 there is a leader, 2 it is this thread, 6:4 slot, 11:8 score |
| 10 | `do` | write | a byte that this thread has received, 7:0 |
| 11 | `baud` | write | speed of the data objects, clocks per bit − 1; 19 after a reset, 3 Mbaud. Ignored during a race |
| 16–19 | `rule_d`, `rule_n`, `rule_line`, `rule_frame` | read, write | the four words of the slot of this thread. Writes are ignored during a race |
| 20 | `r_cfg` | read | what `cfg` has to be for these rules: `DPLL`; the line code, and `RESYNC` if there is one; `CRC_RX` if there is a CRC; `RXMSB`; data on `ui0`. Without `DPLL`: the rules are clocked |
| 21–23 | `r_poly`, `r_init`, `r_left` | read | CRC: `polyl`, `crcl` before a frame and behind a good one |
| 24, 25 | `r_len`, `r_shift` | read | bits per word; how far a word has to be shifted down in `isr` |
| 26 | `r_n` | read | *n* alone, for `pll_n` |
| 27–29 | `t_cfg`, `t_shift`, `t_crc` | read | the same for a sender, section 8 |

### Rules

| Word | 15:12 | 11:8 | 7:0 |
|---|---|---|---|
| `rule_d` | *d*: a symbol lasts *d*/*n* clocks. 0: the slot is empty | | |
| `rule_n` | DO_ID, the number of the data object (15:8) | | *n* |
| `rule_line` | bits per word, 0 means 16 | 11:10 line code, 9:8 redundancy mode, both as in `learn` | role of each pin, as in `roles` |
| `rule_frame` | 15 data inverted, 14 clock inverted, 13 highest bit first, 12 there is a CRC | 11:8 which one, as in `hunt` | sync header, for Manchester |

`python3 toolchain/rules.py "slot=0 rate=115200 pins=data do=0x10"` calculates them. Reset clears the dictionary; stopping the threads does not. If both threads write a word in the same clock, thread 0 wins. A program that reads a rule while the other thread replaces it: docs/HOST.md, "Replace a rule".

**During a race the pins have the names of their roles**, for each thread those of its own slot: `ui0` is the first data pin, `ui1` the clock, `ui2` the frame signal, `ui3` the other data pin, with the inversions of the rule
on `ui0` and `ui1`. A role that no pin has reads as 0 before the inversion. More pins of a role than that are joined by OR, and an edge of any of them counts; `rules.py` refuses them. So one program serves every pin assignment.

### Race

* It begins with `RACE_ON` and ends with `RACE_OFF` or when one of the threads is stopped. Start both threads with the same command of the host.
* Lane 0 is thread 0 with the even slots, lane 1 thread 1 with the odd ones; empty slots are left out. **When the rules of a lane have failed, or the learner has found some for it, its thread starts again** at address 0 with all registers cleared, as after a stop, also if it has no other slot. (`RACE_ON` itself does not restart it.)
  So a program needs no way out of its waits, and nothing of the old rules is left.
* Score, 0 to 15: a good report is worth 1, or 4 if the CRC fits or the rules are clocked. It counts only if there are bytes, and `RACE_PROOF` only if there are more than those of the CRC, one for CRC-8 and two for CRC-16, which are taken off (one less if the end of the object was lost). A CRC-5 or CRC-15 is not: as far as its bits make whole words, they stay at the end of the payload. A good report without that changes nothing: a lane that only finds empty frames keeps its slot. A bad report takes everything from a lane that does not lead, and 8 from the leader.
* A lane wins with 8 points or more and 4 more than the other one; with 15 if only its rules are clocked or have a CRC; and, while nobody leads, with 15 in any case (lane 0 first). The race goes on behind the leader.
* The leader loses the lead with a bad report at less than 8 points, after **64 edges** on `ui[3:0]` without a byte or a report that counts (here a good one also does if its bytes were lost for lack of space), or when the other lane wins. A line at rest is no reason. Its thread waits until its last frame is out and then
  gets the next slot. That takes at most 310 bits of `uo6` and 4 clocks, 0.10 ms at 3 Mbaud, or 540 bits if the other lane was waiting already when this one lost.
* The other lane gets its next slot after 4 bad reports, or after 256 edges without a sign of life (64 with clocked rules). It cannot win after 63 silent ones. Edges in the same clock count as one.
* Behind 14 bytes without a report, or behind one that found no space, more of them are no sign of life, and both patiences are 256 edges. So a frame may be some 25 bytes long, and one that never ends does not keep a lane.
* With `RACE_AUTO`: when nobody leads and both lanes have tried all of their slots, the learner measures. Its verdict becomes **slot 7**, with words of 8 bits, the lowest bit first or, if it is clocked, the highest, and without a CRC. The DO_ID of the slot stays, and lane 1 takes it at once. If all slots have failed once more, it measures again, and the data of every
  second verdict since `RACE_ON` are inverted, but not if it is a clocked one. A clock never is: at the wrong edge the words are just as whole. Not taken: a verdict that is not credible, one with a line code, because nobody knows the sync header, and a clocked one without a frame signal.

### Data objects

`AA 55 | DO_ID | SLOT | FLAGS | TS low | TS high | LEN | payload, LEN bytes | CRC-8`, on `uo6` as long as the race is on, 8N1. The CRC (polynomial 0x07, begins with 0) covers everything from DO_ID. `toolchain/do_parser.py` reads it.

| FLAGS | |
|---|---|
| 0 | the first frame since this slot has won |
| 1 | the last one: the slot has lost the lead |
| 2 | lane |
| 3 | bytes were lost since the last frame, for lack of space |
| 4 | it contains more than one object, that is, more than one good report |
| 5 | there was a bad report since the last frame |
| 7:6 | redundancy mode of the rules |

* TS counts microseconds at 60 MHz, modulo 2^16: the time of the good report of the first object since the last frame; in a first or last frame, when the slot has won or lost (lost, if it is both).
  From one frame to the next TS never goes back, also if they are of two lanes or of two races. So a host can add up the steps modulo 2^16, as `toolchain/do_parser.py` does, as long as less than 65 ms lie between two frames.
* TS is at most 340 bits of `uo6` and 4 clocks old when SLOT begins, 0.12 ms at 3 Mbaud and 1.45 ms at the slowest speed. So behind a longer silence a host can count the overflows with a clock of its own: `do_parser.py --clock`.
* Each lane collects its bytes in a ring of 16 while it does not lead. What it received before it won is sent, up to 14 bytes. Bytes that a report has called bad are never sent.
* An object may have 14 bytes, with its CRC. If there are 14 in the ring already, a new one pushes out the oldest. From the SLOT byte of a frame to its end nothing is pushed out: then there is room for 16, and what does not fit is lost, together with the rest of
  its object. Bit 3 tells of both.
* If the bytes of a lane come at least 26 bits of `uo6` apart, in objects of up to 8 bytes with their CRC, only the first frame of a lead can have bit 3. docs/FIRMWARE.md has the numbers for larger ones. If they come faster for a while, and then no faster than that, only the first three frames behind the burst can have it (proven: `settle`).
* A frame has 9 bytes besides its payload. Its contents are fixed when SLOT begins; objects that arrive later go together into the next one.
* A frame without a payload has bit 1 or bit 3, and one with bit 4 has at least two bytes or bit 3. Any other one was damaged on its way, also if its CRC fits.
* The CRC notices every disturbance of `uo6` whose wrong data bits all lie within 9 bit times, and every odd number of wrong bits, but for those in LEN (proven: `damage`).
* **The frames of two leads never mix.** A lead is a frame with bit 0, others of the same lane, SLOT, DO_ID and mode, and one with bit 1; only then comes the next one with bit 0. So a host can open something with bit 0 and close it with bit 1. A bit 0 while something is open means that the race has ended in between, or that a frame was damaged on its way.
* If the race ends, a frame that is being sent breaks off. The parser finds the next one. A serial port is in step again after ten bits of rest behind the beginning of the next race, wherever it was; a first frame that comes earlier can be lost. Nothing in the chip sees to this rest.
* Outside of a race `uo6` is an output of the programs: 0 after a reset, and `rules.s`, `race.s` and `bridge.s` do not set it. A serial port takes that for a break, or for bytes without a stop bit. A host ignores them, or a program says `hi uo6` before.

## 8. The bridge between the threads

A FIFO of 16 words from thread 0 to thread 1. With it one thread receives a protocol, the other one sends another, and no host is needed: `examples/bridge.s` translates from any even slot of the dictionary to any slot,
`examples/inline_stamp_relay.s` changes frames while they pass.

| No. | Name | | Content |
|---:|---|---|---|
| 12 | `bridge` | thread 0, write | one word: 7:0 byte, 8 `BRIDGE_LAST` last one of its object. Ignored during a race |
| | | thread 0, read | how many words are in it, 0 to 16 |
| | | thread 1, read | **takes** the next word: 15 there is one, 14 something is missing in front of it, 8 last one of its object, 7:0 byte. 0 if there is none |
| | | thread 1, write | nothing |
| 13 | `now` | read | microseconds at 60 MHz, modulo 2^16, the clock of the data objects |
| 27 | `t_cfg` | read | what `cfg` has to be to send by the rules of this thread: `DPLL`; the line code; `CRC_TX` if there is a CRC, and `CRCINV` if it is sent inverted; `TXMSB`. Bit 5: the rules are clocked |
| 28 | `t_shift` | read | how far a word has to be shifted up in `osr`: 16 minus its length if the highest bit goes first, else 0 |
| 29 | `t_crc` | read | bits of the CRC, 0 if there is none |

* Thread 1 can take a word in the clock after thread 0 has written it. Stopping either thread empties the bridge, a clock later.
* A word that finds the bridge full is lost, also if one is taken in the same clock. The next one that has room has bit 14 set. So a program that checks bit 14 never takes two halves for a whole. Look at the level first if a word must not be lost.
* A program that writes into the bridge and then begins a race with it has to mark its last word with bit 8. If it does not, thread 1 takes the first object that crosses for the rest of the program's. The objects behind it are right.

### A race with a bridge

`RACE_ON | RACE_BRIDGE` begins a race in which **only thread 0 receives**. It runs `race.s` as before, with all the even slots, the watchdog and the restarts, and its data objects leave on `uo6` as before. Thread 1 sends. However slow it is, and whatever it says about words of its own, `uo6` and what thread 0 reads in `race` stay the same in every clock (proven: `twin`).

* What thread 0 receives (`do`) also goes into the bridge. **An object crosses as a whole or not at all**: a good report takes its CRC of 8 or 16 bits off, if it has `RACE_PROOF`, and marks its last byte, a bad one takes the object back. Without `RACE_PROOF` all bytes cross. What was found good waits until the slot leads. Until then a single bad report throws all of it away, and so does the end of the slot's try.
* An object that has no room is lost as a whole, so it can have up to 16 bytes, with its CRC. The word behind anything that did not cross has bit 14. So has the first word behind a bad report, a lost lead, a change of the receiver's slot and the end of the race, also if no byte was waiting then: the signal may have had one that nobody could receive.
* If thread 1 takes one word between any two bytes that thread 0 receives, objects of up to 15 bytes with their CRC can follow each other without a pause, and none is ever without room, from the first moment of a lead on in which thread 1 had nothing left to take.
* It may also fall behind, for a header or a CRC of its own: **bytes of an object, with its CRC, and words that it owes, together up to 15**. It owes one more with each byte that thread 0 receives and one less with each word that it takes, and nothing when there is nothing to take. So with objects of up to 8 bytes nothing is refused if it owes 7 words or fewer whenever a byte comes (proven: `lag`).
* If it has been slower than that and bytes were lost, the bridge does not have to run empty. As soon as it takes a word between any two bytes again, only the object that is just coming can be lost, and the next one crosses, for objects of up to 15 bytes with their CRC (proven: `again`).
* Before the win the objects that lead to it have to fit, too. From an empty bridge on, that is two objects of up to 9 bytes with a CRC-16, 8 with a CRC-8 or by clocked rules, or eight of up to 2 bytes by a plain rule: docs/FIRMWARE.md, "What the search costs behind a bridge" (proven: `early`).
* After a win thread 1 sees all the good objects that are still in the bridge. The leader's later ones are seen in the clock after their report.
* When the signal changes its protocol, thread 0 loses the lead and hunts through the even slots. What thread 1 has not taken yet stays, if it was sent under rules that led.
* Thread 1 is never restarted. Its reports, `do` and `RACE_AUTO` do nothing. It can write `RACE_SLOT | n << 8` at any time, also in the clock of `RACE_ON`, but not in that of `RACE_OFF`, to send by another slot, odd or even: `t_cfg` and the others follow in the next clock. A program should do so between two objects.
* Thread 1 sees the plain pins, not those of the roles.
* **Its outputs go by role instead.** `uo3` to `uo0` follow the pins of its slot, as `ui3` to `ui0` do for a receiver: the program drives data on `uo0`, a clock on `uo1`, a frame signal on `uo2`. The inversions of the rule are applied. A second data pin repeats the first one, or is
  its inverse if the rule is differential. A pin without a role is 0. The change of a slot moves them at once, one clock before the program can.
* It ends as any race does. Then `uo3` to `uo0` are plain pins again.
