# Pin-protocol processor: instruction set, version 1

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
| Line codes work inside `out` and `in`, chosen by `cfg` | A 10BASE-T bit has 6 clocks: no time to compute half bits in software. The programs count bits and never see a stuffed one | 8 flip-flops per thread; an instruction can take a second pass, which is one more input of the next address |
| Pins named in the instruction, except the receive pin | Programs read like a waveform; two pins change in the same clock | 8 instruction bits for the output pins |

State in flip-flops, counted from the definitions below (64 instructions per thread, FIFOs of 8 bytes). This is arithmetic, not a
synthesis result:

| Item | Bits |
|---|---:|
| Program store, 2 × 64 × 32 | 4096 |
| Threads, 2 × (x y z osr isr per 96, frac 8, cfg 13, crc 32, poly 32, pc 6, timer 25, line code 5, error flags 4, halted 1) | 444 |
| FIFO data, 4 × 8 × 8, and pointers, 4 × 8 | 288 |
| Pins: out 16, oe 8, synchroniser and edge detector 48 | 72 |
| Shared flags 4, run bits 2 | 6 |
| **Total** | **4906** |

The program store is 84 % of it, which makes it the first candidate for latches or a RAM macro. Targets have 8 bits, so a bank can
grow to 256 instructions without a change to the encoding.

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
| 15:13 | – | reserved |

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
state (pins, FIFOs, shared flags) is not touched by it, only by `rst_n`, which clears all of it. The program store has no reset. `halt` and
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

31:28 = 1100 to 1111 are reserved. Bits shown as 0 are ignored by the hardware.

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
* `djnz L` counts `x` in an event instruction; `djnz r, L` is the branch instruction.
* A subroutine is called with `mov y, back` and `jmp send`, and returns with `mov pc, y`.
* `.equ NAME expr`, `.thread 0|1`, `.word expr`.
* `.if expr` … `.else` … `.endif` assembles one part or the other. They can be nested; the condition can use constants, not labels.
* Three forms take a level from a constant, for programs that serve either polarity: `drive p, v` is `hi p` or `lo p`, `wait level p, v` is `wait high p` or
  `wait low p`, and `bpin p, v, L` is `bph p, L` or `bpl p, L`.
* Expressions: integers, names, pins, labels, `+ - * // % & | ^ ~ << >>`, one comparison (1 or 0), and `period(clk, rate)`, `frac(clk, rate)`, `inpin(p)`, `outpin(p)`. `period` and `frac` round to the nearest 1/256
  clock.

`python3 toolchain/asm.py prog.s` prints a listing. `-D NAME=value` replaces the value of an `.equ`, `-D RATE=9600` or `-D TX=uo4` for example. With `-o prog.hex` it writes a `$readmemh` image, thread *t* at word *t* × depth.
