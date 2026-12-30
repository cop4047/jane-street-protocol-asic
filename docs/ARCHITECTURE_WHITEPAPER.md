# A protocol processor with one-clock bit operations, and how far it is verified

*Tiny Tapeout, IHP 130 nm CMOS5L, 8x4 tiles, 60 MHz. State of the RTL: commit `7a1c09a`.*

## Abstract

A serial protocol needs an exact place in time for every edge, and a way to say what a bit means. General processors have the second and not the first; fixed peripherals have both, for one protocol. This
chip has two small processors whose instructions wait for an edge or a bit timer and, in the clock in which that happens, drive two pins, shift, update a CRC, count and branch. UART, SPI, I2C, 10BASE-T frames
and low-speed USB packets are programs of 11 to 61 instructions.

This paper describes the design, proves its central claim about time, that the fractional bit timer never drifts, and reports what is known about the correctness of the RTL and on what grounds. Three methods look
for different mistakes: lockstep simulation against a cycle-accurate model, proofs by induction, and hostile stimuli outside the documented limits. The tests and proofs are themselves tested, by breaking the design. It also reports how AI tools were used
for this, what they got wrong, and what caught it.

**Words used for evidence.** *Proven*: by k-induction, for any number of clocks and any input that the stated assumptions allow. *Simulated*: true in the runs that are counted. *Synthesised*: from cells before placement. *Planned*: does not exist
yet. There is no silicon and no finished layout.

| Block | State | Evidence |
|---|---|---|
| Threads, FIFOs, bit timer, host link | on `main` | lockstep, gate-level simulation, mutation, and the proofs of section 4 |
| `proto_dpll`, rational time base (J6) | an uncommitted draft when this was written | proof ready; it holds for the draft with SHA-256 `376c604c…a2ba0ff`. It runs by itself once the file is in `src/` |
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
| The next address goes to the program store, not the current one | A taken branch costs no clock | condition → next address → 64:1 multiplexer in one clock: the critical path, 8.80 ns [synthesised, slow corner, no wires] |
| A free-running timer, not delays counted by instructions | Bit times do not depend on the path through the program | 25 flip-flops per thread |
| Program store in flip-flops | Plain static timing and gate-level simulation | 75 % of the cell area, and routing effort. J9 plans to replace it |
| Run bits clear a thread; reset clears only what others can see | No reset tree to most registers | Stopping a thread leaves pins, flags and FIFOs as they are. Section 5.3 shows what follows from that |

Size [synthesised]: 19,216 cells, 5,033 flip-flops, 0.444 mm², 36.7 % of the placement rows. Areas per module and the script that checks them: README.md.

### 2.1 Where bytes can get lost

Between a wire and the host a byte passes a register of a thread and one FIFO. `push` and `pull` wait while the FIFO cannot serve them. A protocol that cannot wait uses `push.nb`, which drops the byte *and sets* `rxovf`. The host has no
"ready" either: a byte it writes into a full FIFO is dropped, and it can read the level first. So there are exactly two places where a byte can be lost, both by decision of the program or the host. Section 4.3 proves that there is no third.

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

The rational time base of J6 replaces 256 by a free denominator. `acc` goes up by *n* in every clock, and when it reaches *d*, *d* is subtracted and there is a tick, so 60 MHz / 115,200 baud is exactly 3125/6. The invariants are `acc` = base + Σ*n* - Σ*d*, and
0 ≤ `acc` < *d* while *d* is constant. Together they say that after *T* clocks there were exactly ⌊(base + *T n*) / *d*⌋ ticks.

## 4. Proofs

`python3 formal/run.py` runs everything in about 20 seconds on 32 threads, with SymbiYosys, k-induction (k = 2) and Yices. The properties are SystemVerilog assertions in checker modules that `bind` attaches to the RTL. The files in `src/` are not changed for them.

| Proof | Subject | What holds, for ever | Assumed |
|---|---|---|---|
| `fifo_2` … `fifo_16` | `proto_fifo`, four depths | Any word that was accepted comes out once, unchanged, after exactly those before it. Level, `full`, `empty` are true. A write into a full FIFO is dropped, also with a read in the same clock | reset at the start |
| `timer` | `proto_thread`, any program | Balance and no drift (section 3). Two expiries are `per` or `per` + 1 clocks apart. Every tick is taken, kept, dropped by an instruction, or reported by `overrun`. Every wait ends exactly when ISA.md says | a thread was cleared before it runs (proven in `core`) |
| `handshake` | `proto_thread`, any program | No push into a full FIFO, no pull from an empty one. A blocked thread keeps its place and its byte. `.nb` never waits, and a loss sets `rxovf` | the same, at the start |
| `host` | `proto_host_spi` | No command is active in reset, and never two at once | reset at the start |
| `core` | `proto_core` with an arbitrary instruction in every clock | All of the above for both threads and all four FIFOs. The level of a FIFO changes only by a push or a pop. The host reads and writes the FIFO of the thread it has selected. A thread starts with word 0 | what `host` proves |
| `dpll` | `proto_dpll`, when present | Section 3; the time between two ticks is one of the two whole numbers next to *d/n*. Free *n*, *d*, loads and resets in every clock | *n* ≤ *d*, as its header demands |
| `bridge_ref0`, `bridge_ref1` | two reference bridges, **not part of the chip** | They keep the contract for J8 | reset at the start |

### 4.1 "Any byte" without a shadow FIFO

The FIFO proof does not copy the queue. The solver marks one write of its choice, and the checker counts how many words are ahead of it. When that count is zero and the FIFO is read, the marked word has to appear. Because the choice is free, the statement
holds for every word. One more invariant, "the marked word is in `mem[rp + ahead]`", makes it inductive.

### 4.2 Any program

For `core` the program store is replaced by one that returns an arbitrary word in every clock. The real store can do nothing that this one cannot, so the result covers every program, also a broken one, and every moment of loading. The state space of 4,096 program bits is gone at the same time.

### 4.3 No silent loss

`handshake` shows that a thread never offers a byte to a FIFO that would refuse it, and that `push.nb` reports what it drops. `core` shows that a level changes only by a push or a pop. `fifo` shows that what is inside comes out in order. Chained, this is the claim of section 2.1.

There is one precise limit. The instruction in the *last clock before a stop* still acts on the outside: a `pull` there takes a byte that then disappears with the registers of the thread. A host that must not lose it stops the thread when its FIFO is empty.

### 4.4 A contract for the bridge that does not exist yet

The bridge of J8 will take bytes from the FIFO of one thread and put them into the FIFO that the other one reads. `formal/bridge_contract.sv` says what it has to keep: no pop from an empty and no push into a full FIFO, order, value, no more bytes inside than it has room for, and progress. The point
that is easy to miss is the third party: the host link pushes into the same FIFO and *cannot wait*. The bridge has to give way.

Two reference bridges, without and with a register, keep the contract, and a byte is followed from one end to the other through both real FIFOs. Four wrong ones fail, each at the assertion made for it: one ignores the host, one ignores `full`, one pops a clock early, one stops after a while.
This validates the contract. It says nothing about `thread_bridge`; that proof begins when there is RTL to bind to.

### 4.5 Do the proofs notice anything?

A proof can be true and empty. Two checks run against that. Every situation that a proof speaks about has a `cover` that has to be reachable. And the operators of the RTL are changed one at a time, with the generator of `tb/mutation_test.py`:

| File | Changes that compile | Counterexample | No counterexample |
|---|---:|---:|---|
| `proto_fifo.sv` | 23 | 23 | – |
| `proto_dpll.sv`, draft | 35 | 33 | 2 make no difference: they read bit 16 instead of the sign bit 17, and with *n* ≤ *d* these are equal |
| `proto_thread.sv`, lines that name a signal of the timer or the FIFOs | 119 | 108 | 11 belong to other functions on the same lines: 8 to ALU writes and `berr`, 3 to the line codes of the transmitter. The lockstep tests notice every change of this file (docs/VERIFICATION.md) |

The first version of the timer proof missed 27. It took `ticks` and the window of the Manchester receiver from the RTL instead of defining them itself, so it agreed with every mistake in them.

## 5. Hostile stimuli

The random boards of `tb/fuzz.py` stay inside the documented limits, so that every failure is a bug. `tb/adversary.py` leaves them. The question is then no longer "is everything right?" but "what is still owed?".

| Attack | Stimulus | What is still owed |
|---|---|---|
| `unknown_baud` | A rate that nobody tells the chip, 9,600 baud to 3 Mbaud; then bouncing edges, glitches, broken stop bits, and a sender that drifts by 0.5 % | A program measures one training byte: the period is right within -1/8 to +1/4 clock, and every byte arrives |
| `noisy_edges` | Every edge is a burst of up to 7 changes, from 8 % of a bit early to 25 % late, with 1 % clock error | Every byte arrives |
| `line_storm` | Between good bytes: pulses shorter than a clock, noise, breaks, a rate wrong by up to a factor of 8 | Anything during the storm, but nothing out of a long break; after 12 bits of rest, exactly the bytes that are sent |
| `hot_shift` | The host stops thread 1 at any clock, in the middle of a bit, and starts another protocol: SPI, I2C, UART of unknown rate, DO frames. Some start in the middle of a frame | Each protocol works at once. Thread 0 sends a UART stream meanwhile, and none of its start bits moves by a clock |
| `malformed_do` | Frames `AA 55 ID SLOT FLAGS TS16 LEN PAYLOAD CRC8`, damaged in 11 ways, between sound ones of 4 kinds, such as a frame with a frame in it. In 40 % of the runs a wrong stop bit throws the receiver out of step | A parser *running on the chip* gives the same verdict for each as an ideal receiver and a parser written from the format, and finds the next good frame |
| `stalled_host` | Good frames without a pause, but the host stops reading for two or three of them | What was mutilated is not called good, and the frames after the stall arrive |

On the RTL every register of both threads, all pins and all FIFO levels are compared with the model in each clock.

| Run | Scenarios | Clocks | Failed |
|---|---:|---:|---:|
| RTL in lockstep with the model, `make adversarial` | 54 | 1,179,444 | 0 |
| Model alone, `adversary.py 200 1000` | 1,200 | 75.8 million | 0 |

These attacks found no bug in the RTL and none in `examples/uart.s`. They found several in the tests, section 6.

### 5.1 Can these tests fail?

With edges that bounce for 80 % of a bit, or with half a bit of rest instead of 12, they do. Every instruction of the two test programs is replaced by a `nop`, one at a time. All are noticed but three, and for those `tests/test_adversarial.py` has the reasons. Each part of the sweep in section 5.3 is left out in turn, and each is missed.

### 5.2 What an 8-bit CRC is worth

From 40,000 frames for each kind of damage: single bit errors, wrong CRCs and cut frames were never accepted. Frames with a length that is too short, or with an inserted or a missing byte, got through in up to 0.4 % of the cases, which is what 8 bits can give (1/256).

The larger problem is `LEN`. It is used before the CRC has confirmed it. In a parser without a limit, a frame with one inserted byte made the receiver swallow 66 bytes of what followed, on average. With a limit of 32 bytes for the payload, one instruction in the test program, it was 1.4. **J7 should have such a limit.** The backlog also does not say which CRC-8 is meant,
in which bit order, or what it covers; the tests assume 0x07, least significant bit first, from 0, over everything between `55` and the CRC.

### 5.3 Three things to know for J6 to J8

1. **A protocol change needs a sweep.** A stopped thread leaves its pins driven, its flags set and its FIFOs full. The host has to run a short program that releases them, seven instructions in the test. Without it the next protocol fails. The watchdog of J7 has to do the same.
2. **`n` and `d` of the DPLL are not protected.** If a program lowers *d* while a remainder is in the accumulator, there can be a tick in every clock until the remainder is used up. *n* > *d* is outside the contract. Load the time base after changing them.
3. **The host has no back-pressure.** See section 4.4.

## 6. How AI tools were used

This section is about the verification work that this paper adds: the proofs, the hostile tests and this text. An AI coding agent (Claude) wrote them from a task description. A second model from another vendor (Gemini, through the `agy` command line) reviewed them without seeing the reasoning of the first. A person set the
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
Left open are bouncing edges for SPI, I2C, Ethernet and USB, and a thread 0 with more than a transmitter in `hot_shift`.

**What went wrong on the way, and what noticed it**

| Mistake | Noticed by |
|---|---|
| The attribute for a free variable does nothing in this frontend: the net has no driver, and *each reader* gets a value of its own. "Any program" was then a different instruction for the thread and for its checker | an induction that failed for no visible reason. `run.py` now refuses nets without a driver |
| Checkers that copied the RTL's idea of a signal | mutation of the RTL |
| Stimuli that were too friendly: a receiver that sampled at a random phase passed `unknown_baud` | mutation of the test programs |
| A control that could not fail | the second model |
| Two oracles that were wrong, the chip was right: a pulse of no length counted as an edge, and a break of three bits was not taken for the byte `FC`, which it is | the comparison with the model of the chip |

The pattern is the same in most of them. Generated tests and proofs look right and pass; that is what they are optimised for. What helps is a second mechanism that expects them to fail.

## 7. What this does not show

* **No layout, no silicon.** Whether the chip runs at 60 MHz is a question for place and route. The gate-level tests use unit delays.
* **Metastability** is not modelled. Inputs change at any phase, but a flip-flop always sees a clean level.
* **The proofs cover the timer, the waits, the FIFOs and the handshakes,** not the ALU, the CRC, the line codes or the commands of the host link. For those there is the lockstep comparison, and it shares an author with the RTL.
* **The checkers and the model are read from the same ISA.md.** A mistake in that document is a mistake in all of them.
* **Assumptions of the tools:** Yosys, its SystemVerilog frontend and one solver. No second tool has repeated the proofs.
* **The draft of `proto_dpll`** can change before it is merged. The proof has to be run again then; `run.py` does it as soon as the file exists.
* **Bouncing edges are only owed to the UART.** The programs for SPI and I2C have no filter against glitches, and nothing here says how they behave with them.
* **Real devices** have not been connected to anything.

## 8. Repeat it

```
python3 formal/run.py                          # all proofs; OSS CAD Suite on the PATH or in $OSS_CAD_SUITE
python3 formal/run.py dpll --src DIR           # the DPLL, wherever it is
python3 formal/run.py --mutate timer           # do the proofs notice changes?
cd tb && make -j8 adversarial                  # hostile stimuli, RTL and model in lockstep
python3 tb/adversary.py 200 1000               # many more of them, model only
python3 -m pytest tests/test_adversarial.py    # with the controls
```

A failing scenario prints its kind and seed, and `adversary.draw(kind, seed)` builds it again. Further reading: docs/ISA.md (instructions), docs/HOST.md (host link), docs/FIRMWARE.md (protocols and their limits), docs/VERIFICATION.md (lockstep, mutation, random boards).
