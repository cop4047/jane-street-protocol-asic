# A protocol processor with one-clock bit operations, and how far it is verified

*Tiny Tapeout, IHP 130 nm CMOS5L, 8x4 tiles, 60 MHz. State of the RTL: commit `6d9601d`.*

## Abstract

A serial protocol needs an exact place in time for every edge, and a way to say what a bit means. General processors have the second and not the first; fixed peripherals have both, for one protocol. This
chip has two small processors whose instructions wait for an edge or a bit timer and, in the clock in which that happens, drive two pins, shift, update a CRC, count and branch. UART, SPI, I2C, 10BASE-T frames
and low-speed USB packets are programs of 11 to 61 instructions.

This paper describes the design, proves its central claim about time, that neither of its two bit clocks ever drifts, and reports what is known about the correctness of the RTL and on what grounds. Three methods look
for different mistakes: lockstep simulation against a cycle-accurate model, proofs by induction, and hostile stimuli outside the documented limits. The tests and proofs are themselves tested, by breaking the design. It also reports how AI tools were used
for this, what they got wrong, and what caught it.

**Words used for evidence.** *Proven*: by k-induction, for any number of clocks and any input that the stated assumptions allow. *Simulated*: true in the runs that are counted. *Synthesised*: from cells before placement. *Planned*: does not exist
yet. There is no silicon and no finished layout.

| Block | State | Evidence |
|---|---|---|
| Threads, FIFOs, bit timer, host link | on `main` | lockstep, gate-level simulation, mutation, and the proofs of section 4 |
| `proto_dpll`, rational time base (J6) | on `main` | the same, and a proof of its own, which assumes nothing about its inputs |
| `proto_learner` (J6) | on `main` | lockstep, mutation, hostile lines. Proven: its numbers are always usable and it stops when told to. **Not proven: that its answer is right**, which is statistics |
| `crc_hunter` (J6) | on `main` | lockstep and mutation (docs/VERIFICATION.md). Proven: what it is told, which bits it gets, what a program reads of it. **What it makes of the bits is not proven** |
| Binary DO stream, rule dictionary (J7) | planned | the receiving end is modelled in the tests, section 5 |
| `thread_bridge` (J8) | planned | **not verified, because there is nothing to verify.** Its contract is written and shown to be satisfiable, section 4.4 |

## 1. The problem

At 60 MHz half a bit of 10BASE-T has 3 clocks. In that time a receiver has to see an edge, decide what it means, shift, update a CRC-32 and be ready for the next one. A processor that needs an instruction for each of these
steps has too few clocks for them, and the latency of an interrupt is not even constant. The two usual ways out are a circuit for each protocol, which cannot learn a new one, and an FPGA.

The approach here is to make one instruction as wide as one bit of a protocol. Programmable I/O blocks such as the PIO of the RP2040 have shown how far this goes for waveforms. This design adds what frames need: a CRC with any polynomial
up to 32 bits, line codes (NRZI, Manchester, USB bit stuffing) inside the shift instructions, a fractional timer that can be restarted by edges, and error flags for every byte or deadline that is missed.

## 2. Architecture

```
  host SPI --> proto_host_spi --> program stores, run bits, FIFOs
                                       |                |
                     +-----------------+--+          +--+-----------------+
                     | thread 0           |  4 flags | thread 1           |
                     | 64 x 32, FIFOs 8+8 |<-------->| 64 x 32, FIFOs 8+8 |
                     | timer, CRC, codes  |          | timer, CRC, codes  |
                     +---------+----------+          +----------+---------+
  ui, uio --> 2 flip-flops --->|                                |
  uo, uio <------------- output flip-flops, thread 0 wins ------+
```

| Decision | Gain | Price |
|---|---|---|
| One instruction does everything that belongs to one bit | One or two clocks per bit; `wait tick \| out TX \| djnz bit` is a UART transmitter's whole inner loop | 32-bit instructions, a wide decoder |
| Two complete threads, not one that alternates | An edge of one protocol never moves because of the other | A second datapath, 0.038 mm² |
| The next address goes to the program store, not the current one | A taken branch costs no clock | condition → next address → 64:1 multiplexer in one clock: the critical path, 9.82 ns in the whole chip [synthesised, slow corner, no wires] |
| A free-running timer, not delays counted by instructions | Bit times do not depend on the path through the program | 25 flip-flops per thread |
| A second time base with a rate *n*/*d* | A measured rate is used without rounding | 49 flip-flops per thread |
| Program store in flip-flops | Plain static timing and gate-level simulation | two thirds of the cell area, and routing effort. J9 plans to replace it |
| Run bits clear a thread; reset clears only what others can see | No reset tree to most registers | Stopping a thread leaves pins, flags and FIFOs as they are. Section 5.3 shows what follows from that |

Size [synthesised]: 23,884 cells, 5,615 flip-flops, 0.514 mm², 42.5 % of the placement rows. Areas per module and the script that checks them: README.md.

### 2.1 Where bytes can get lost

Between a wire and the host a byte passes a register of a thread and one FIFO. `push` and `pull` wait while the FIFO cannot serve them. A protocol that cannot wait uses `push.nb`, which drops the byte *and sets* `rxovf`. The host has no
"ready" either: a byte it writes into a full FIFO is dropped, and it can read the level first. So a FIFO loses a byte in two cases only, a `push.nb` and a host write, each into a full FIFO, and both are decisions of the program or the host. Section 4.3 proves for `proto_core` and for `proto_host_spi`, each by itself, that there is no third. The few wires between the two in the top level, and the pins, are tested and not proven.

That is a statement about the FIFOs, while a thread runs. What a program does with a byte in its registers is its own business: it can overwrite one, or `pull` into a register that is read-only or too narrow. Section 4.3 also has the case of a thread that is stopped.

## 3. Why the timer does not drift

A bit of 115,200 baud has 520.83 clocks. Rounded to 521, a receiver is off by half a bit after 1,560 bits. That is harmless for a UART, which starts again at every byte, and fatal for a long frame. The timer therefore counts whole clocks in `tcnt` and collects
the fraction in `tacc`. At an expiry it reloads

&nbsp;&nbsp;&nbsp;&nbsp;`tacc' = (tacc + frac) mod 256`, &nbsp; `tcnt' = per - 1 + carry`.

This is Bresenham's line algorithm: time is the long axis, bits are the short one, and an integer remainder stands for the error. Let *e* be the clocks since the last restart, *I* the sum of all periods 256 `per` + `frac` that have been
started since then, plus 256 (`first` - 1), where `first` is the whole or half period of the restart (at least 1).

**Balance.** In every state, 256 (*e* + `tcnt`) + `tacc` = *I*.

*Proof.* After a restart *e* = 0, `tacc` = 0 and `tcnt` = `first` - 1. A clock without an expiry raises *e* by one and lowers `tcnt` by one. A clock with an expiry has `tcnt` = 0; the left side becomes
256 (*e* + 1 + `per` - 1 + *c*) + `tacc` + `frac` - 256 *c*, which is the old one plus 256 `per` + `frac`, as is the right side. ∎

**No drift.** At an expiry `tcnt` = 0, so *e* = ⌊*I* / 256⌋. The tick is never late and less than one clock early, after three bits or after three billion.

The consequence for a design review: the error does not depend on the length of the frame, only on how well `per` + `frac`/256 approximates the bit. That error is at most 1/512 clock per bit.

The rational time base, `proto_dpll`, replaces 256 by a free denominator. `acc` goes up by *n* in every clock, and when it reaches *d*, *d* is subtracted and there is a tick, so 60 MHz / 115,200 baud is exactly 3125/6. The invariants are `acc` = base + Σ*n* - Σ*d*, and
0 ≤ `acc` < *d* if *d* has been constant and *n* ≤ *d* since the last restart. Together they say that after *T* clocks there were exactly ⌊(base + *T n*) / *d*⌋ ticks.
A program can set 0 < *d* < *n*. Then there is a tick in every clock, the first equation still holds modulo 2^16, and the next restart with legal values puts everything right.

## 4. Proofs

`python3 formal/run.py` runs everything in about a minute on 32 threads, with SymbiYosys: k-induction (k = 2) with Yices for the proofs, BtorMC for the covers. The properties are SystemVerilog assertions in checker modules that `bind` attaches to the RTL. The files in `src/` are not changed for them.

| Proof | Subject | What holds, for ever | Assumed |
|---|---|---|---|
| `fifo_2` … `fifo_16` | `proto_fifo`, four depths | Any word that was accepted comes out once, unchanged, after exactly those before it. Level, `full`, `empty` are true. A write into a full FIFO is dropped, also with a read in the same clock | reset at the start |
| `timer` | `proto_thread`, any program | Balance and no drift (section 3). Two expiries are `per` or `per` + 1 clocks apart. The ticks are those of the timer or of `proto_dpll`, as `cfg` says, and both restart together. Every tick is taken, kept, dropped by a restart (an instruction, or an edge under `RESYNC`) or by `tclr`, or reported by `overrun`. A thread that waits stands still, every wait ends exactly when ISA.md says and the thread then goes on or jumps. An instruction that has to run twice, for the codes `MANCH` and `USB`, runs twice and not more; only for a `USB` sender behind five ones the proof leaves open which of the two it is. It halts at a `halt` whose wait is over and at a reserved instruction, for no other reason and not earlier, and a halted thread keeps its state | a thread was cleared before it runs (proven in `core`) |
| `handshake` | `proto_thread`, any program | No push into a full FIFO, no pull from an empty one. A blocked thread keeps its place and its byte. The byte that is pushed is that of the register, for all 16; the byte that is pulled arrives in it, or on the pins that it selects. While an instruction waits it has no effect: no register but the timer's changes, no pin, flag, FIFO or signal unit is touched. Every register, pin and address changes only by an instruction that writes it. Every branch asks what ISA.md says and goes where it says, and `djnz` counts once. A result of the ALU goes to its register or pins. `sput` sends its operand, `sget` fills its register or drives the pins. The CRC hunter gets each decoded bit of `in` once. `stuff` is set by a stuffed bit that is a 1, and only `clrerr` or a stop clears it. `.nb` never waits, and a loss sets `rxovf` | the same, at the start |
| `alu` | `proto_thread` | Each of the eight operations is the one of ISA.md, for all operands | – |
| `host` | `proto_host_spi` | None of its five commands (start and stop, read and write a program word, push, pop) is active in reset, and never two at once. Compared with a receiver and a transmitter written from HOST.md: `push` and `run` act once for each byte, with its value and for the thread that was named, and `pop` takes a byte if there is one. Program words are written and read at the right address, also when it counts up. Every bit on MISO is the one of HOST.md, for all commands, the status byte and the line at rest. The byte that `pop` takes out of a FIFO is the one that the host has read, although it was copied many clocks before | reset at the start; a byte that the host has copied stays in the FIFO until it is popped (proven in `fifo`, as long as nobody else pops); CS# and its edge belong together (proven in `core`) |
| `core` | `proto_core` with an arbitrary instruction in every clock | All of the above for both threads and all four FIFOs. The level of a FIFO changes only by a push or a pop. The host reads and writes the FIFO of the thread it has selected, and a thread sees the bytes, "full" and "empty" of its own FIFOs. Run bits, program writes and reads, and the edge detector do what ISA.md and HOST.md say. Both threads see the pins as they were two clocks before. A pin, an enable or a shared flag changes only if a thread wants it to, and if both do, thread 0 wins. The host sees the errors, the halt and the `pc` of the thread that they belong to. A thread starts with word 0. Each thread is wired to a `proto_dpll` of its own, which runs, stops and restarts with it, `sput` sets its *n* and *d*, and `sget` reads them. The learner and the CRC hunter get the pins, the commands (from thread 0 if both speak) and the bits that ISA.md gives them, and `sget` reads each of their registers under its number | what `host` proves |
| `dpll` | `proto_dpll` | Section 3; the time between two ticks is one of the two whole numbers next to *d/n*. Also what happens outside the contract. Free *n*, *d*, loads and resets in every clock | reset at the start |
| `learner` | `proto_learner` with its `proto_dpll`, any levels in every clock | `unit_n` ≤ `unit_d` in every state, so neither its own time base nor that of a thread that copies the two numbers leaves the contract. "Credible" is said only of a finished answer and never of 0/0. The symbol is the sum of the clocks by the sum of the units of all whole runs but the pauses, as far as they fit. `LEARN_STOP` is answered within 12 clocks. The answer is that quotient, unless a clock was found, and it says "done" and "busy" when that is so. None of the counts behind the verdict wraps, and no subtraction in it goes below zero | reset at the start |
| `bridge_ref0` … `2`, `bridge_lazy0` … `2` | six reference bridges, **not part of the chip** | With room for 0, 1 and 2 bytes, at once or after up to 3 clocks of hesitation on each side, they keep the contract for J8, and share both FIFOs with the host | reset at the start |

### 4.1 "Any byte" without a shadow FIFO

The FIFO proof does not copy the queue. The solver marks one write of its choice, and the checker counts how many words are ahead of it. When that count is zero and the FIFO is read, the marked word has to appear. Because the choice is free, the statement
holds for every word. One more invariant, "the marked word is in `mem[rp + ahead]`", makes it inductive.

### 4.2 Any program

For `core` the program store is replaced by one that returns an arbitrary word in every clock. The real store can do nothing that this one cannot, so the result covers every program, also a broken one, and every moment of loading. The state space of 4,096 program bits is gone at the same time.

### 4.3 No silent loss

`handshake` shows that a thread never offers a byte to a FIFO that would refuse it, and that `push.nb` reports what it drops. `core` shows that a level changes only by a push or a pop, and that the thread and the FIFO see the same byte and the same "full" and "empty". `fifo` shows that what is inside comes out in order. Chained, this is the claim of section 2.1.
An earlier version of this paper made the same claim without the second half of the second step. With all bits inverted on the wire between FIFO and thread, every proof still passed.

There is one precise limit. The instruction in the *last clock before a stop* still acts on the outside: a `pull` there takes a byte that then disappears with the registers of the thread. A host that must not lose it stops the thread when its FIFO is empty.

### 4.4 A contract for the bridge that does not exist yet

The bridge of J8 will take bytes from the FIFO of one thread and put them into the FIFO that the other one reads. `formal/bridge_contract.sv` says what it has to keep: no pop from an empty and no push into a full FIFO, order, value, no more bytes inside than it has room for, and progress on each side. The point
that is easy to miss is the third party: the host link pushes into the same FIFO and *cannot wait*. The bridge has to give way.

The host link is at the other end as well, and an earlier version of the contract had overlooked it. The host reads the FIFO of the sending thread, in two steps: `proto_host_spi` copies the oldest byte when the command is complete, and takes it out of the FIFO when SCK moves on, many clocks later. A bridge that pops in between gets the same byte as the host, and
the pop of the host then throws away the next one, which nobody has seen. Today nobody else pops, and `host` proves that the host always removes the byte it has read. With a bridge that stops being true, unless the bridge leaves the FIFO alone during this time (`host_claim` in the contract).

Six reference bridges keep the contract, and a byte is followed from one end to the other through both real FIFOs. Nine wrong ones fail, each at the assertion made for it: one ignores the pushes of the host, one ignores `full`, one pops a clock early, one stops after a while, one takes a byte that the host has already copied, one spoils the bytes of the host, one takes a byte only while the other side is free, one hesitates a clock longer than it may, one gives the younger of two bytes first. The seventh came from the second model and kept an earlier contract, which had a single condition for both sides: if the two sides are never ready in the same clock, it waits for ever.
This validates the contract. It says nothing about `thread_bridge`; that proof begins when there is RTL to bind to.

**One loss no contract for the bridge can prevent.** The host asks for the level and sees one free place; the bridge fills it; the host pushes, and its byte is dropped. Today a host that asks first loses nothing, because nobody else writes into that FIFO. J8 has to decide: either the host does not push into a FIFO that a bridge feeds, or the bridge
keeps some places free.

### 4.5 A second solver

Until this version everything rested on one solver, Yices. `run.py --engine "smtbmc bitwuzla"` repeats all proofs with another one, and with the same result. That protects against a mistake in a solver, not against one in the translation of the RTL, which both share, nor against one in the method.
For the method there is `--engine "abc pdr"`, which does not use k-induction but looks for an invariant of its own, bit by bit. It confirms `fifo_2`, `fifo_4`, `fifo_8`, `host`, `handshake` and `alu`. In 70 s it did not finish `fifo_16`, `timer`, `dpll` and the six bridges, and its translator refuses `core` and `learner`. So for these there is one method.

### 4.6 Do the proofs notice anything?

A proof can be true and empty. Three checks run against that. The key situations of each proof, such as a period with a carry, a lost tick or a refused byte, have a `cover` that has to be reachable; not every property has one. And the operators of the RTL are changed one at a time, with the generator of `tb/mutation_test.py`:

| File | Changes that compile | Counterexample | No counterexample |
|---|---:|---:|---|
| `proto_fifo.sv` | 23 | 23 | – |
| `proto_dpll.sv` | 35 | 35 | – |
| `proto_learner.sv`, assignments of the counters, the run lengths and the steps; not the comparisons of the verdict, nor `if` conditions | 108 | 85 | 23 say when a measurement is long enough or begins again, or which edges are counted. That decides how good the answer is, and there is no proof about that |
| `proto_thread.sv`, lines that name a signal of the timer, the FIFOs, the ALU, the branches, the second pass or `stuff` | 218 | 218 | – |
| `proto_host_spi.sv` | 147 | 142 | 5 are reset values of the command, the thread and the address, which are written before anything looks at them. They change nothing |

As long as the `dpll` proof assumed *n* ≤ *d*, two changes went unnoticed, and an earlier version of this paper explained that they make no difference. They do, outside the assumption. It is gone now, and so are they.

The third check is `run.py --faults`: mistakes with a name, such as "a halted thread forgets its errors" or "the run bits are swapped", each of which has to break the proof that is responsible for it. There are 88. Most of them were found by searching for changes that *no* proof would notice, and each search was made on proofs that had passed until then:

| Search | Tried | Passed unnoticed |
|---|---:|---:|
| 1. Second model, asked for faults | 15 | 15 |
| 2. Second model, on the repairs | 5 | 5 |
| 3. First model: each sentence of the table above against the properties behind it | 13 | 12 |
| 4. Second model, on the same version as search 3 | 11 | 11 |
| 5. Second model, on the repairs of 3 and 4 | 8 | 8 |
| 6. First model: again the text against the properties | 21 | 21 |
| 7. Second model, on the repairs of 6 | 12 | 12 |

All but one are noticed now, and none of the new properties found a bug in the RTL. The exception is a reset of the output pins that waits for the clock. The translation for the solver makes every reset wait for the clock, so no proof here can tell the two apart; the test `identity_and_status_after_reset` can, and was tried on this fault. After search 5 this paper said that a sixth would probably find something, too. It did: the text claimed the wiring of `proto_core`, and nothing looked at the wires to the learner and the CRC hunter. Twelve faults in them passed, such as commands taken from the wrong thread. Nine more, in the ALU and in the branches, passed as well; only for the ALU did the paper say so. Search 7 found twelve more on the result of search 6. The worst of them: a gate on the wire between thread and FIFO that drops every byte `00`, without a word, although section 2.1 is about just that. Both sides were proven, and the checker sat on the wrong side of the gate. The reviewer found no such fault in `proto_fifo` and `proto_dpll`, whose proofs fix every output in every clock.
What the proofs are worth is what their properties say, and not the number of them. Search 3 shows how such a gap looks: the paper said "a thread that waits stands still", and what was proven was that its
`pc` does. A waiting `djnz` could count, and a waiting instruction could move its pins.

Two kinds of gaps came back again and again. A checker was bound to a *wire* of `proto_core` and not to the *port* of the instance behind it, so a wrong connection between the two was invisible. And there was a property for what an instruction does, but none for what it leaves alone. The repairs are therefore rules and not single cases:
both ends of each connection are compared, and every register, pin and address may change only by an instruction that is listed for it.

The first version of the timer proof missed 27. It took `ticks` and the window of the Manchester receiver from the RTL instead of defining them itself, so it agreed with every mistake in them.

It happened again when J6 was merged. All proofs passed on the new RTL at once, and one mutant showed why that meant little: with `due = cfg_pll ? pll_tick : expire` changed so that the new time base was never used, `timer` still passed. The checker had left out the clocks with `DPLL` set, because there had been nothing to say about
them. It now says which time base the ticks come from and that both restart together, and `core` proves the wires between the two.

## 5. Hostile stimuli

The random boards of `tb/fuzz.py` stay inside the documented limits, so that every failure is a bug. `tb/adversary.py` leaves them. The question is then no longer "is everything right?" but "what is still owed?".

| Attack | Stimulus | What is still owed |
|---|---|---|
| `unknown_baud` | A rate that nobody tells the chip, 9,600 baud to 3 Mbaud, on a line that can be low when the program starts; then bouncing edges, glitches, broken stop bits, and a sender that drifts by 0.5 % | A program measures one training byte: the period is right within -1/8 to +1/4 clock, and every byte arrives |
| `noisy_edges` | Every edge is a burst of up to 7 changes, from 8 % of a bit early to 25 % late, with 1 % clock error | Every byte arrives |
| `line_storm` | Between good bytes: pulses shorter than a clock, noise, breaks, a rate wrong by up to a factor of 8 | Anything during the storm. After 12 bits of rest come a break and a glitch, of which nothing may arrive, and then exactly the bytes that are sent |
| `hostile_learner` | `auto_uart.s` and the learner of the chip behind up to three of: noise, breaks, needles, a square wave, Manchester code, bytes of another rate, cut off in the middle of a bit. Then the true signal, 9 to 130 clocks per bit, from 20 clocks on with pulses of up to one clock on it | It may be wrong for a while. Within 12 blocks of 60 bytes one has to arrive whole, and from then on every byte and nothing else, and the answers have the rate that was measured. If it was measured after the attack, it is the one that follows from the edges on the wire, within an interval that is 0.6 % wide on average; see section 5.4, 5 |
| `hot_shift` | The host stops thread 1 at any clock, in the middle of a bit, and starts another protocol: SPI, I2C, UART of unknown rate, DO frames. An SPI target may start in the middle of a frame | Each protocol that is not broken off again works at once. Before the first one, thread 1 has left the three pins that these programs use driven, and all four flags set. Thread 0 sends a UART stream meanwhile, and none of its start bits moves by a clock |
| `malformed_do` | Frames `AA 55 ID SLOT FLAGS TS16 LEN PAYLOAD CRC8`, damaged in 13 ways, among them a length one above the limit, between sound ones of 5 kinds, such as a frame with a frame in it, and the longest that is allowed. In 40 % of the runs all pauses are whole bits or none, so that a wrong stop bit, if there is one, can throw the receiver out of step | A parser *running on the chip* gives the same verdict for each as an ideal receiver and a parser written from the format, and finds the next good frame |
| `stalled_host` | Good frames without a pause, but the host stops reading for two or three of them, and mostly starts again just before a byte, where no stop bit gives the damage away | The mutilated frame is not called good, but for the 1 in 256 that 8 bits of CRC allow (at most 1 of 24 runs in `tests/test_adversarial.py`; a parser without the CRC check: at least 5), and the frames after the stall arrive |

On the RTL every register of both threads, all pins and the state of the signal units are compared with the model in each clock, and the FIFO levels of the two threads by turns while the host does nothing.

| Run | Scenarios | Clocks | Failed |
|---|---:|---:|---:|
| RTL in lockstep with the model, `make adversarial` | 60 | 1,797,914 | 0 |
| Model alone, `adversary.py 200 1000` | 1,400 | 123.5 million | 0 |

The RTL runs are slower, so they leave out the slow lines: `hostile_learner` has 9 to 14 clocks per bit there, `unknown_baud` 150,000 baud and more, `malformed_do` 800,000 and more. The full ranges are those of the model.

These attacks found no bug in the RTL and none in `examples/uart.s`. Together with the reviews they found five limits of `examples/auto_uart.s`, section 5.4, and several mistakes in the tests, section 6.

### 5.1 Can these tests fail?

With edges that bounce for 80 % of a bit, or with half a bit of rest instead of 12, they do. Every instruction of the programs `AUTOBAUD` and `DO_GATE` is replaced by a `nop`, one at a time. All are noticed but three, and for those `tests/test_adversarial.py` has the reasons. Three parts of the sweep in section 5.3 are left out in turn, and one of the next devices on the pins notices each; without the fourth, `clrf`, only the check of a flag behind an I2C transfer does. No protocol here would miss every single flag, so the harness also looks for itself, and each flag and pin that is left out is noticed.
Receivers without the check of the stop bit, without the check of the start bit, or that wait for a level and not for an edge fail behind a break or a glitch. Each `push` of `DO_GATE` that does not wait is noticed when the host stops in the right byte. A limit for `LEN` that is one too low or one too high is noticed, too.

### 5.2 What an 8-bit CRC is worth

From 40,000 frames for each kind of damage (`python3 tb/adversary.py damage`, on the format alone, not on the chip): single bit errors outside `LEN`, wrong CRCs and cut frames were never accepted. (A cut frame is judged alone here. In a stream it takes the bytes that follow for its own, and then the CRC is right by chance once in 256.) Frames with a wrong bit in `LEN`, with a length that is too short, or with an inserted or a missing byte, got through in up to 0.4 % of the cases, which is what 8 bits can give (1/256).

The larger problem is `LEN`. It is used before the CRC has confirmed it. In a parser without a limit, a frame with one inserted byte made the receiver swallow 66 bytes of what followed, on average. With a limit of 32 bytes for the payload, one instruction in the test program, it was 1.4. **J7 should have such a limit.** The backlog also does not say which CRC-8 is meant,
in which bit order, or what it covers; the tests assume 0x07, least significant bit first, from 0, over everything between `55` and the CRC.

### 5.3 Three things to know for J7 and J8

1. **A protocol change needs a sweep.** A stopped thread leaves its pins driven, its flags set and its FIFOs full. The host has to run a short program that releases them, seven instructions in the test. Without it the next protocol fails. That one knows which pins the programs of the test can leave behind; a general one has to release every pin, and to stop the learner and the CRC hunter, which run on without a thread. The watchdog of J7 has to do the same.
2. **`n` and `d` of the DPLL are not protected.** If a program lowers *d* while a remainder is in the accumulator, there can be a tick in every clock until the remainder is used up. *n* > *d* is outside the contract. ISA.md, section 6, says the same: `tstart` after every change.
3. **The host has no back-pressure, and it pops in two steps.** A bridge has to make way at both ends, and even then a level that the host has read can be out of date when it pushes. See section 4.4.

### 5.4 When a wrong rate stays

`auto_uart.s` notices a wrong rate by one thing only, a low stop bit. The learner does its work, but the program can keep a wrong result that it got from a hostile line, for ever in the first two cases. `tests/test_adversarial.py` shows both, with a square wave before the signal whose symbols are 2.5 and 1.1 times as long as a bit.

1. **No pause of eleven *wrong* bits.** The program looks for a start bit only behind eleven high ones. If it has learned bits that are 2.5 times too long, a line that never rests for 27.5 true bits keeps it there, and it never sees a stop bit. A time limit in the loop `quiet` would end this.
2. **A gap behind every byte.** Bits that are more than 5.3 % too long put bit 7 into the stop bit, and the sample of the stop bit into the gap behind it. With gaps of at least *g* bits this goes unnoticed up to (10 + *g*)/9.5 - 1: 5 % of a gap is enough at 5.8 %, half a bit at 10 %, one bit at 15.8 %. Only `FF` still arrives. Up to 15.8 % two bytes
without a gap end it, because the start bit of the second one is then in the place of the stop bit.
3. **An error below 5 %.** It receives correctly, so there is nothing to notice, but it *sends* with the wrong rate as well: in one run 35.0 clocks, which was the attacker's symbol, instead of 36.7. Learning again now and then would help.
4. **A new rate without `tstart`.** Thread 1 writes `pll_n` and `pll_d` and goes on without the `tstart` that ISA.md asks for (section 5.3, 2). After a much slower rate the old remainder then gives a tick in every clock, for about *d*(old)/*d*(new) clocks, and the pause of eleven bits is counted too fast. The second model found this by reading. In 23 changes to a rate 3 to
48 times faster, measured by hand and without a command to repeat it, a low bit always started the count again before it mattered. The remedy is one instruction, `tstart` after the two writes.

5. **Pauses that are not whole bits.** The learner rounds the time between two edges to whole bits. A pause of *g* < ½ bit then counts with its clocks and not with its bits, and if there is one behind every byte, the bit comes out about *g*/10 too long, on a clean line:

   | Pause behind every byte, bits | 0 | 0.1 | 0.25 | 0.4 | 0.45 | 0.5 | 0.55 | 0.75 | 1 |
   |---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
   | Error of the learned bit, % | 0.0 | +1.0 | +2.4 to +2.9 | +3.9 to +5.3 | +4.4 to +4.6 | -2.2 to +5.5 | -4.1 to -3.5 | -2.3 | 0.0 |
   | Not settled within 12 blocks | 0 | 0 | 0 | 1 of 24 | 9 of 24 | 9 of 24 | 0 | 0 | 0 |

   (`python3 tb/adversary.py pauses`: 24 runs each on the model, at four rates from 12.5 to 52 clocks per bit.) It still receives, and no wrong byte was seen, but it sends with the wrong rate, and learning again gives the same. A pause of half a bit is a UART with **1.5 stop bits**. With 1 or 2 stop bits all is well. docs/FIRMWARE.md had promised 1 %, and this paper 1.5 %. Neither is true for such a sender, and
   both are corrected. A remedy in the chip would be to leave a run out of the sums if it is far from a whole number of bits.

These are limits of a program and, for the fifth, of the learner. A program can be changed after the chip is made, the learner cannot. RTL and model agree on it, so it is a limit of the method and not a slip in the RTL; docs/ISA.md did not mention it, and does now. J7 plans a watchdog for changes of the protocol; it should not rely on stop bits alone.

## 6. How AI tools were used

This section is about the verification work that this paper adds: the proofs, the hostile tests and this text. An AI coding agent (Claude) wrote them from a task description. A second model from another vendor (Gemini, through the `agy` command line) reviewed all three without seeing the reasoning of the first. A person set the
goals and owns the result. Tools decided what is true: solver, simulator, and the comparison with the model.

**The reviewer was worth it.** Its review of the proofs had eight findings, and each was checked against the RTL:

| Finding | Judgement | Consequence |
|---|---|---|
| `run_next` can be 1 in reset, so an assumption of the timer proof does not hold for `proto_core` alone | right; not reachable in the chip | new proof `host`; the assumption is now proven in `core` |
| A `pull` in the clock of a stop loses its byte | right; it is the documented behaviour, but a comment claimed more | claim corrected, section 4.3 |
| The order property of the bridge contract was vacuous without a register | right | second reference bridge, with a register |
| A bridge that stops for ever keeps the contract | right | progress property, fourth wrong bridge |
| Nothing proved that `.nb` does not wait | right | new property |
| The proofs trusted the RTL's own `done` | right | all eight waits are defined again from ISA.md |
| The host could read the FIFO of the wrong thread | right: the proof would have missed it | new properties; also for the first program address |
| A missing assumption made a cover trivial | right | fixed |

Three of its proposals were changes of the RTL. They were not made. Two of the situations cannot occur in the chip, which `host` now proves; the third is documented behaviour. Six faults taken from its scenarios were then put into the RTL, and each breaks a proof.

Its review of the hostile tests also had eight findings. The most serious one was right: a limit of 60,000 clocks was shorter than some scenarios, so these "failed" with any program, and the test that every instruction matters could not fail for the frame parser. After the repair it reported four instructions; one was superfluous, and two pointed at damage that
no scenario had. Also right, and repaired: an assertion that could never fail (now `stalled_host`); a receiver that was never out of step (now the expected result is worked out from the wire); a storm check that ignored false bytes; a sweep that was only tested as a whole. Rejected: that pulses shorter than a clock should not vanish. A flip-flop that samples once per clock sees exactly that.
Its review of this text looked for claims that say more than the evidence. It had six findings, all right, and each is corrected: among them the commands that `host` covers, where bytes can be lost, and measurements that nobody could repeat, which now have a command.

A further review, after J6 was merged, found what the author had not: nothing proved the wires between `proto_dpll` and its thread, a thread that did not stand still while it waited would have passed, and the window of the Manchester receiver was not checked after a stop. All three have properties now. Nine faults made from
that review, six of them in the wiring, were put into copies of the RTL, and each makes a proof fail.

**The most useful review came later,** of proofs that had passed for a while and had been reviewed twice. It was asked for changes of the RTL that no proof would notice, not for opinions. It gave eight findings with 15 faults that could be tried at once, and all 15 were right: the bytes between FIFO and thread, the first clock after a reset, the state of a halted thread, registers other than the first five, the wiring of run
bits, edges and program store. One property was a tautology. The RTL keeps all the new properties; no bug came out of it. For the tests it had six findings. Four were right: a limit in `stalled_host` that could not be exceeded (measuring showed more: without its CRC check the parser passed as well, because the stall always ended where the stop bit gives it away), breaks that were hardly ever checked, lengths above the
limit that the RTL never got on purpose, and the first trap of section 5.4. Rejected: that the bounce of `noisy_edges` is too friendly. It uses up to 0.43 bits of the 0.5 that there are, before the one or two clocks of the synchroniser.

Then the same reviewer was asked to attack the repairs. It found five more faults that all proofs let pass, one of them in the new claim that no counter wraps, and eight mistakes in the new tests and in this text. The worst: the check of the measured rate fell back from 1.5 % to 5.3 % in cases where nothing had disturbed the measurement; the covers of `learner` were reached with a waveform that the chip cannot see; and the
range of the second limit in section 5.4 was wrong. All are corrected, and three controls were added.

**A third round** was made on the published version, after everything had passed once more. It is searches 3 to 5 in section 4.6. The contract for the bridge had four gaps: the host pops in two steps, nothing looked at the bytes of the host in the shared FIFO, the condition for progress was too weak, and its counter too narrow for a large limit. Of the twelve findings about the tests ten led to changes. The worst were that no good frame with more than 12
bytes had ever been sent, so nobody would have noticed a wrong limit; that a "slow" host was still a hundred times faster than the line; and that in half of the runs of `unknown_baud` one bouncing edge came too late, because the waveform was not in order. Rejected: that the test programs should drop bytes instead of waiting, and that they should not use a shared flag. They run beside programs that do
not mind. One number was exaggerated, and measuring showed it: section 5.4, 4.

Left open are bouncing edges for SPI, I2C, Ethernet and USB, and a thread 0 with more than a transmitter in `hot_shift`.

**A fourth round** began with fresh seeds for tests that had always passed, and one of 1,400 failed: the learner was 1.53 % off, where the test allowed 1.5 %. To allow 2 % would have been the obvious repair. The number had never had a reason, only seeds that stayed below it, and looking for one led to the fifth limit of section 5.4. The test now works out from the edges on the wire
what the answer has to be. Its first version was wrong, too: it assumed how far the first estimate of the learner can be off, and the first run with a pause behind every byte broke that.
Search 6 of section 4.6 belongs to this round, and so do the second solver and the bridges with two bytes and with hesitation, for which the contract had parameters that nobody had ever set.

The second model then got the result, with the same question as before. Its twelve faults are search 7, and all of them passed when they were tried. Three findings about the bridge were judged differently. Right: the contract relied on the host popping only what it has claimed (it is an assertion now), and the loss at the end of section 4.4. Rejected: that a full bridge
has to take a byte in the clock in which it gives one away. That would double the rate of a bridge with one register, at the price of a path from the FIFO of one thread to that of the other in one clock, and the contract is about bytes and not about speed. The comment there says so now.

Of the hostile tests it found ten weaknesses, all of them real: eleven mistakes in programs and in the learner, made from its list, passed every attack. The worst was the simplest. A receiver that does not look at the stop bit makes a byte `00` out of every break, and `line_storm` was full of breaks. But it began to look 11 bits after the start of a break, when the byte was already there.
Others: the learner was judged by the edges that it said it had used, so it could use fewer; one of the ways to lose a verdict could not happen in any run, because of the order in which the harness counted; no needle ever fell on the true signal. All eleven are noticed now, nine by the attacks themselves, the other two by controls that are aimed. It had five objections to this text, all right. One was about three measurements that nobody could repeat: two have a command now, and the third is marked.
The repairs of this round have been attacked by changes of the operators (section 4.6) and by these controls, but not by the second model again. After every round so far it has found something.

**What went wrong on the way, and what noticed it**

| Mistake | Noticed by |
|---|---|
| The attribute for a free variable does nothing in this frontend: the net has no driver, and *each reader* gets a value of its own. "Any program" was then a different instruction for the thread and for its checker | an induction that failed for no visible reason. `run.py` now refuses nets without a driver |
| Checkers that copied the RTL's idea of a signal | mutation of the RTL |
| A checker that kept silent about a new function, the ticks of `proto_dpll` | mutation of the RTL, after the merge |
| Stimuli that were too friendly: a receiver that sampled at a random phase passed `unknown_baud` | mutation of the test programs |
| A control that could not fail | the second model |
| A control that passed by luck: only 1 of 200 random attacks left the I2C pins driven, so it depended on the seeds. It is aimed now | a change of the stimuli, after which it failed |
| A chain of proofs with a missing link, and a paper that called it closed | the second model, asked for faults and not for a judgement |
| A checker bound to the wrong side of a wire, once more, after the rule against it had been written down | the second model |
| A tolerance that was only a habit: 1.5 % for the learner | fresh seeds |
| Pulses on the line that the test had just learned to send, in a measurement that said "clean line": the wrong bytes looked like a new bug of the chip | taking the pulses out |
| Twelve copies of an adder in one proof: it noticed all faults, and could not be finished on the right RTL | running it on the right RTL. The ALU has a proof of its own now |
| An assumption that hid two mutants, which were then explained away | taking the assumption out |
| Two oracles that were wrong, the chip was right: a pulse of no length counted as an edge, and a break of three bits was not taken for the byte `FC`, which it is | the comparison with the model of the chip |

The pattern is the same in most of them. Generated tests and proofs look right and pass; that is what they are optimised for. What helps is a second mechanism that expects them to fail.

## 7. What this does not show

* **No layout, no silicon.** Whether the chip runs at 60 MHz is a question for place and route. The gate-level tests use unit delays.
* **Metastability** is not modelled. Inputs change at any phase, but a flip-flop always sees a clean level.
* **The proofs cover the timer, the waits, the FIFOs, the handshakes, the ALU, the branches, the host link and the wiring of `proto_core`,** and of the learner only that its numbers are usable; not what an event does to its pins, the shift registers, the CRC, the line codes, the inside of the CRC hunter, the program store itself, or the wires of the top level. For those there is the lockstep comparison, and it shares an author with the RTL.
* **The checkers and the model are read from the same ISA.md.** A mistake in that document is a mistake in all of them.
* **Assumptions of the tools:** Yosys and its SystemVerilog frontend translate the RTL for every proof, and no second frontend has checked that. The solvers are two, the methods two only for some proofs: section 4.5.
* **The learner has met hostile lines on one pin only,** as the rate finder of `auto_uart.s`. Its verdict about several pins (clock, pairs, frames) is tested in `tb/test_units.py`, with sound signals and jitter.
* **Real devices** have not been connected to anything.

## 8. Repeat it

```
python3 formal/run.py                          # all proofs; OSS CAD Suite on the PATH or in $OSS_CAD_SUITE
python3 formal/run.py core --src DIR           # one proof, on another copy of the RTL
python3 formal/run.py --faults                 # 88 known mistakes, each has to break its proof
python3 formal/run.py --engine "smtbmc bitwuzla"    # the same with another solver
python3 formal/run.py --mutate timer           # do the proofs notice changes?
cd tb && make -j8 adversarial                  # hostile stimuli, RTL and model in lockstep
python3 tb/adversary.py 200 1000               # many more of them, model only
python3 tb/adversary.py damage                 # the table behind section 5.2
python3 tb/adversary.py pauses                 # the table in section 5.4, 5
python3 -m pytest tests/test_adversarial.py    # with the controls
```

A failing scenario prints its kind and seed, and `adversary.draw(kind, seed)` builds it again, `draw(kind, seed, True)` if it was found on the model. Further reading: docs/ISA.md (instructions), docs/HOST.md (host link), docs/FIRMWARE.md (protocols and their limits), docs/VERIFICATION.md (lockstep, mutation, random boards).
