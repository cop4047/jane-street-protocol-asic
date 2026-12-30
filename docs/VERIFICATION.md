# Verification

The question behind every test here is the same: *what would have to be wrong for this to stay green?* The tests are therefore tested too, by breaking the programs
and the RTL on purpose.

## The parts

| Command (in `tb/`) | Compares | With |
|---|---|---|
| `make core` | `proto_core` with random and directed programs | `model/emu_model.py`: all registers of both threads, pins, enables, flags and FIFO levels, in every clock |
| `make units` | time base, learner and CRC hunter in `proto_core` | the same; the signals and CRCs are made without the model |
| `make protocols` | the programs of `examples/` on `proto_core`, 113 scenarios | the same, and the devices of `board.py`, which decode the wires and check their timing |
| `make random` | random boards on `proto_core`; random SPI traffic on the pins of the chip | the same; `HostModel` in `test_random.py`, for every byte that comes back |
| `make top` | the chip through its pins: loading, readback, FIFOs, errors, reset, all programs | directed expectations; the pins of the model in every clock |
| `make gates` | the synthesised netlist with IHP's cell models, unit delays | the tests of `make top`, and one run of the random SPI traffic |
| `make lint` | the RTL | Verilator `-Wall`, no warning |
| `make area` | the netlist | area, cells, latches, longest path, and the exact number of flip-flops |
| `make adversarial` | what no limit promises: unknown rates, the learner behind a hostile line, bouncing edges, noise, a protocol change in the middle of a bit, damaged binary frames | the model in every clock, and what is still owed then; `tb/adversary.py` |
| `make formal` | FIFO, timer, rational time base, waits, handshakes, ALU and branches, for any program; the host link; that the numbers of the learner are always usable | properties written from docs/ISA.md, by induction; `formal/run.py` |
| `make fuzz` | thousands of random boards on the model alone | the devices of `board.py` |
| `make mutate` | every instruction of `examples/`, changed | the scenarios have to notice |
| `make mutate-rtl` | every operator of `src/`, changed | the RTL tests have to notice |

`python3 -m pytest tests` covers the assembler, the model and the programs on the model.

The proofs, the hostile stimuli and what they have shown: [ARCHITECTURE_WHITEPAPER.md](ARCHITECTURE_WHITEPAPER.md).

Three descriptions of the chip are independent of each other: the RTL, the model, which decodes the instructions from docs/ISA.md without the tables of the assembler, and the
devices, which know the protocols and nothing of the programs. An error has to be made twice in the same way to pass. The model and the RTL have the same author, though, so a
misunderstanding of a protocol can be in both; against that there are only the devices, which are written from the specifications.

## Constrained-random boards

`tb/fuzz.py` draws from a seed which programs run and everything around them: bit rate, clock error, jitter, rise times, lengths, kinds of damaged packets, transfers that are broken off, the
phase between the two sides, and how slowly the host reacts. The constraint is docs/FIRMWARE.md: every value is inside the limits promised there. So a failure is always a bug, in the RTL, in a
program, in a device or in that document.

* Half of the boards run two programs that have nothing to do with each other, one in each thread, for example an SPI controller and an I2C target. Each device then also proves that
  the other thread does not move a single edge of its bus.
* Pins that belong to no program get random levels and must never be driven.
* A seed says everything: `python3 fuzz.py 1 1145` repeats board 1145. On the model 1,500 boards take a minute or two, so the wide search happens there, and `make random` plays a part
  of the boards on the RTL in lockstep.

The control: with one random instruction of a board replaced by a `nop`, 100 of 150 single boards fail (`tests/test_fuzz.py` repeats this with 24). The others mostly have an instruction that this
board does not need.

What it found, in the programs:

* **UART, first start bit after an idle line.** The program forgot the ticks of the idle time one instruction too early. A tick in the single clock between that and the wait was kept, and the start bit
  left one clock late, so it was one clock short. At 2.6 Mbaud that is 4 % of a bit. The two instructions have changed places. New scenario: a byte arrives in every clock of a bit.
* **Ethernet, noise that looks like the SFD.** The receiver compared only the 8 bits of the SFD, and five pulses of noise after a good frame could imitate them: flag BAD joined GOOD, without a frame. It
  now compares 16 bits, the SFD and the 8 bits of preamble before it, with as many instructions as before. New scenario: exactly these pulses.

Both scenarios fail with the old programs, with each of the four seeds tried.

And in the testbench:

* The UART check measured the distance of start bits in ideal bit times. The timer rounds the bit to 1/256 clock, as documented, and over many bits that adds up. The check now uses the period that the
  timer has, and allows less: under one clock in either direction, where a start bit 1.5 clocks late was accepted before. Only that made the late start bit visible.
* A run could end while the last byte was still waiting for a slow host. It now ends when the FIFO is empty.

Changing a program can make a test blind. With 16 bits compared, `make mutate` reported that three instructions of the Ethernet receiver were no longer needed by any scenario: random data does not look
like a preamble by chance. Two more scenarios now contain what these instructions are there for: data with a preamble and an SFD in it when the thread starts in the middle of a frame, and a frame whose
FCS ends like an SFD.

`auto_uart.s` and `learn.s` are not on the random boards; they have their own scenarios with random data, rates and pauses.

## Unknown signals

`tb/signals.py` makes nine kinds of signals on random pins: UART, RS-485, a redundant pair, SPI, I2C, USB, Manchester, CAN, and two links at once. It knows which pin is what, how long the symbol is and
which line code it uses, and `make units` and `tests/test_units.py` compare that with the verdict of the learner. The limits in docs/ISA.md, section 6, come from sweeps over some 16,000 such boards on the model.

* **The limits of the decisions need a test of their own.** Real signals are far from them, which is what they were chosen for: the first mutation run showed that `≤` with another constant changed no verdict. `test_corner_values`
  puts counters on both sides of every limit into the RTL and the model and lets both decide. It alone notices 496 of the 615 changes that are noticed in the three new files.
* `test_very_slow_signals` has symbols of up to 200,000 clocks and leaves out the clocks in which nothing happens, in the RTL and in the model alike.
* The CRC frames are built by textbook, highest power first in a register that shifts left, not with the function of the model.

**What a second reviewer found.** A language model from another vendor (Gemini) got the RTL, the model, the programs and the tests, with the order to find faults, twice. Everything it reported was checked by hand; about half was
right, or right in part:

* `auto_uart.s` could stop for ever: if a new rate became known between two instructions of the sender, it waited for ticks of a time base that stood still, or took *n* of one rate and *d* of another. The program now has
  a flag for a new rate and looks again after reading. New scenario: everything in the same few clocks. The old program fails with all four seeds tried.
* A line so slow that no run fits into 16 bits was called credible, with a wrong length.
* A run a little shorter than half the average counted as no symbol at all.
* A pin that began late and was busier could send the learner back to its first step again and again.
* Section 6 of docs/ISA.md was less exact than the RTL in seven places.

It has read the design, not proved it, and it did not see any of this running.

## Random host traffic

`test_host_link` sends random transactions through the SPI pins: every command, also undefined ones, with up to 258 data bytes, at SCK from clk / 50 to the documented limits and in any phase to the
clock, a quarter of them broken off after a random bit, with traffic for other chips in between and resets at any time. The threads run small programs that echo bytes, overflow, stop on an illegal instruction or miss
a tick, so that every status bit has a reason to change. `HostModel` predicts every returned byte. The run goes on until each of these has occurred: every command, a transaction cut inside
a byte and inside the command, both FIFOs full, a thread that waits with a byte in its hand, each error flag, both threads started at once, and a reset.

Not predicted: answers that docs/HOST.md leaves undefined, and answers at an SCK faster than clk / 6, where only the direction to the chip is promised.

## Changed RTL

`tb/mutation_test.py` is adapted from the mutation test of the fpga-pipeline library. There the bugs are chosen by hand, which finds the holes that one suspects. Here the changes are generated: every `&&`, `||`, `==`,
`!=`, `!`, `~`, `+`, `-`, `&`, `|`, `^`, both branches of every `?:`, every `if`, every sized constant, `'0`, single bit selects, and every register assignment, one at a time.

| File | Changes | Noticed | Make no difference | Missed |
|---|---:|---:|---:|---:|
| `proto_thread.sv` | 594 | 594 | 0 | 0 |
| `proto_learner.sv`, `crc_hunter.sv`, `proto_dpll.sv` | 628 | 615 | 13 | 0 |
| `proto_core.sv`, `proto_fifo.sv`, `proto_imem.sv`, `proto_sync2.sv` | 182 | 180 | 2 | 0 |
| `proto_host_spi.sv`, `proto_rst_sync.sv`, top level | 164 | 152 | 12 | 0 |
| Sum | 1,568 | 1,541 | 27 | 0 |

* The unchanged design has to pass the same tests first, a change that does not compile is counted by itself (7 more, not in the table), and a run without a result is never counted as noticed.
* The first shard of random programs alone finds 735 of the 743 changes of `proto_thread.sv` and `proto_core.sv`: a comparison of all registers in every clock leaves little room to hide.
* The 27 without a difference are listed in `EQUIVALENT`, each with its reason: 24 are reset values that are written before anybody can see them, two are bits of the answer register that never reach a
  sampling edge, and one is a read of the program store whose result nobody looks at.
* One change at a time, of these kinds only. Logic that is missing altogether, or wrong in the same way in the model, is not found like this.

**What it found.** An early run missed ten changes in the reset of the SPI receiver: the bit counter, "a byte is complete", "the command is over" and others could have come out of a reset with another value.
Every test raised CS# after a reset, which clears them, too, but on a board nothing guarantees that. The RTL was right; nothing would have noticed if it had not been. `test_host_link` now resets
the chip in the middle of transactions, often in the few clocks after the last bit of a byte, and often leaves CS# low. And a reset synchroniser with one flip-flop less passed everything, because nothing is
metastable in a simulation; `test_reset_goes_through_two_flip_flops` now looks at the reset inside the chip.

In the signal units it found that nothing tested the limits of the decisions, and that nobody would have noticed a CRC hunter that is on after a reset: the bits received before the first command would have
counted as a frame. Both have a test now.

The programs, `make mutate`: 940 of 994 changes are noticed. The other 54, mostly constants with some margin, are in `EQUIVALENT` of `tb/mutate_examples.py` with their reasons.

## What is not covered

* **Nothing is placed and routed.** No clock tree, no wires, no hold check, no static timing analysis with real delays. The gate-level tests use unit delays; they show that synthesis has kept the function, not that it is fast enough.
* **Metastability** is not simulated. The two flip-flops of the synchroniser are there against it; inputs in the tests change at any phase, but a flip-flop always sees a clean 0 or 1.
* **Not everything is proven.** `make formal` proves the FIFO, the timer, the waits, the byte handshakes, the ALU, the branches, the host link and the wiring between threads, FIFOs, pins, signal units and host port for any program and any number of clocks. Of the learner it proves that its numbers are usable, not that they are right. What an event does to its pins, the
  shift registers, the CRC, the line codes, the inside of the CRC hunter and the wires of the top level have only the comparison with the model.
* **No real devices.** The protocols are checked against models in Python, not against chips, transceivers or analysers.
* **No human second reviewer.** All of it has one author; a language model of another vendor has reviewed the signal units (above), the proofs and the hostile tests, not the rest.
