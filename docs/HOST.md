# Host link, pins and RTL structure

## Pins

| Pin | Use |
|---|---|
| `ui[4:0]` | inputs of the programs |
| `ui[5]` | host SPI clock (SCK) |
| `ui[6]` | host SPI data in (MOSI) |
| `ui[7]` | host SPI chip select, active low (CS#) |
| `uo[6:0]` | outputs of the programs; during a race `uo[6]` is the UART of the data objects (docs/ISA.md, section 7), and with a bridge `uo[3:0]` go by the roles of a rule (section 8) |
| `uo[7]` | host SPI data out (MISO); while CS# is high it is 1 if a byte is waiting in either FIFO to the host |
| `uio[7:0]` | programs, with output enable |

The host is whatever drives these pins; on the Tiny Tapeout demo board that is the RP2350. A program can read `ui[7:5]`. If it writes `uo7`, the
flip-flop changes and can be read back, but not the pin. Everything else in docs/ISA.md is unaffected.

## SPI

Mode 0, most significant bit first. CS# frames a transaction: one command byte, then any number of data bytes. Bits 7:4 of the command are the
operation, bit 0 the thread. An incomplete byte is ignored.

| Command | Data from the host | Data to the host |
|---|---|---|
| `0t` status | – | repeats four bytes: `halted illegal rxovf overrun` and the shared flags 3:0; bytes in the FIFO to the host; bytes in the FIFO to the thread; `pc` |
| `1t` write program | address, then words of 4 bytes, most significant first | status byte |
| `2t` read program | address, then anything | undefined byte during the address and the byte after it, then words |
| `3t` push | bytes for the thread; one that finds the FIFO full is dropped | status byte |
| `4t` pop | anything | the oldest bytes; 0 if there is none |
| `50` run | bits 1:0 are the run bits of threads 1 and 0; every byte takes effect at once | status byte |
| `60` identify | – | repeats `50 45 04`, then log2 of the instructions per thread (high half) and of the FIFO depth (low half): `63` |

Others do nothing. The **status byte** comes back with every command byte, and with the data bytes where the table says so. It is a picture from before
the byte it accompanies:

| 7 | 6 | 5 | 4 | 3 | 2 | 1 | 0 |
|---|---|---|---|---|---|---|---|
| thread 1: byte waiting | FIFO to the thread full | halted | error | thread 0: the same | | | |

* Addresses count up by themselves and wrap at the end of the bank.
* **Write or read a program only while its thread is stopped.** The store has one port, and a running thread reads its next instruction in every clock. So what the host writes to a running
  thread is lost, and reading returns what the thread executes. The other thread may run: it has a store of its own.
* A byte leaves the FIFO when the host clocks out its first bit, not before: ending the transaction after *n* bytes takes exactly *n* bytes.
* A 0 from `pop` can be data or an empty FIFO; ask for the level first.
* A reset ends a transaction. If CS# stays low, the next bit is the first one of a new command.
* **Stop both threads before a reset, `50 00`, or load the programs again after it.** `rst_n` clears the run bits and the host link at once, at any moment of the clock, and these choose the address of the program
  store. If a thread runs or the host is loading, the address can move just when the SRAM takes it, and then nobody guarantees what it holds ([how often](VERIFICATION.md#with-the-delays-of-the-layout)). With both threads stopped and CS# high for 5 clocks nothing moves there.
* To restart a thread, clear its run bit and set it again, in one transaction if it has to be quick: `50 00 03`. Threads started by the same byte start
  in the same clock. Stopping a thread clears its error flags, so read them before.
* The design loses its programs when it is deselected or loses power.

### Replace a rule

`examples/rules.s` writes the four words of a slot one after the other, and word 0 makes it a full one. If the host stops the load behind that, the slot has the new rate and the old pins, and the next race uses it. So for a slot that is not empty, send its nine bytes twice, the first time with 0 for `rule_d`: `python3 toolchain/rules.py --replace "slot=0 ..."`.
Then from the first write on the slot is empty or has the whole new rule, wherever the load stops (proven: `whole`). If it has stopped, send all of it again.

* **A stop does not empty the FIFO.** Bytes that `rules.s` has not taken would be the first ones of the next load, and everything behind them would be in the wrong place. Before a stop, wait until the FIFO to the thread is empty and a few clocks more; or let a program pull the rest, or reset the chip.
* A program in thread 1 that writes rules itself loses a word if thread 0 writes one in the same clock, also into another slot, and is not told. Let only one thread write; or let the program in thread 1 read each word back with `sget` and write it again until it is there, in the order 0 in `rule_d`, `rule_n`, `rule_line`, `rule_frame`, `rule_d`, and give the two threads different slots. Then a slot is empty or has the whole new rule from the first word on that was read back, whatever thread 0 writes (proven: `checked`).
* A program can read a slot while the other thread replaces it in this way. `sget` of `rule_d`, `rule_n`, `rule_line` and `rule_frame` in four clocks one after the other gives one rule, the old or the new one, if `rule_d` is not 0. With anything between them, read `rule_d` once more: if it is the same, the four belong together, but only if the new rule has another `rule_d` than the old one (proven: `reread`). During a race nothing of this is needed: no program can write a rule then, and when the learner fills slot 7, thread 1 starts again in the same clock with empty registers. So four words of a slot are one rule, however slowly they are read (proven: `agree`).

### Speed

SCK and CS# are sampled with the core clock; there is no second clock domain. Tested in simulation, with an SCK that drifts through all phases of a 60 MHz clock:

| Transfer | SCK up to | at 60 MHz |
|---|---|---|
| to the chip | clk / 4 | 15 MHz |
| from the chip | clk / 6 | 10 MHz |

Pads and board delay come on top and are not in these numbers. Leave 5 clocks between CS# falling and the first rising edge of SCK, and keep CS# high for 3.
Both programs of 64 instructions take 516 bytes, 0.28 ms at 15 MHz. 15 Mbit/s also keep up with the 10 Mbit/s of an Ethernet frame.

MISO moves on after the *rising* edge of SCK, 2 to 3 clocks later because of the synchroniser. A host that samples at the rising edge gets the bit from before with 2 or
more clocks of hold time, and the synchroniser has almost a whole period instead of half of one.

## Structure

| File | Content |
|---|---|
| `src/tt_um_cop4047_proto_emu.v` | top level: pins, reset synchroniser |
| `src/proto_host_spi.sv` | SPI target, commands |
| `src/proto_core.sv` | input synchronisers, run bits, output pins, shared flags, registers of the signal units |
| `src/proto_thread.sv` | decoder, registers, timer, CRC, next address; one per thread |
| `src/proto_imem.sv` | program store, 64 × 32, two SRAM macros `RM_IHPSG13_1P_64x16_c2` of the PDK; one per thread |
| `src/sram_bb.v` | the ports of the macro, for synthesis and lint |
| `src/proto_fifo.sv` | 8-byte FIFO, two per thread |
| `src/proto_dpll.sv` | rational time base; one per thread and one in the learner |
| `src/proto_learner.sv` | what is on `ui[3:0]`: clock, data, frame, pairs, symbol length, line code |
| `src/crc_hunter.sv` | which CRC the frames end with: four polynomials, 16 hypotheses |
| `src/rule_dict.sv` | dictionary: eight rules of 64 bits, and what a receiver reads from them |
| `src/proto_race.sv` | which of two rules fits the signal: scores, watchdog, next slot, learner |
| `src/do_stream.sv` | data objects: buffers of the lanes, frames, UART on `uo6` |
| `src/thread_bridge.sv` | FIFO from thread 0 to thread 1, in which an object crosses whole or not at all |

`proto_sync2`, `proto_rst_sync` and `proto_fifo` are adapted from `mdp_sync2`, `mdp_rst_sync` and `mdp_fifo` of the fpga-pipeline library: resets were added or made active low, and
the FPGA attributes and the FIFO's head register were dropped.

| Decision | Reason | Price |
|---|---|---|
| The next address goes to the program store, whose output is registered | A taken branch costs no clock, and an SRAM, which registers its address, fits without a change | Clock-to-output of the SRAM, condition, next address and its setup time have to fit in one clock |
| Program store in SRAM macros, 15 µm² per bit; flip-flops with their hold multiplexers had 82 | 4,160 flip-flops and most of the wires less | One port, so no writing to a running thread. The macros need their own power stripes and a fixed place, and their words are not reset |
| One adder per thread for add, subtract, comparisons and counters | Two subtractors less | A multiplexer in front of it |
| `djnz` compares with 1 instead of testing the result for 0 | The branch does not wait for the adder | A 16-bit comparator, shared with `beq` and `bne` |
| The learner compares pairs and pins one after the other, in 11 clocks | One set of comparators for six pairs and four pins; the answer is not needed sooner | A step counter |
| The tick of the rational time base is calculated a clock ahead and stored | Its adder is not in front of condition → next address → store | One flip-flop |
| A lane of the race changes its rules by a restart of its thread | One mechanism for everything a program could be waiting for | The program begins with reading its rules, about 12 clocks |
| The roles of the pins are applied in front of the threads, not in the programs | An instruction names its pins in fixed bits. Now one receiver of 63 instructions serves every pin assignment | Four small multiplexers per thread, in the path of the pin conditions |
| The bridge has four pointers: written, good, visible, taken | An object is taken back by one assignment, whatever its length, and nobody sees a part of it | 10 flip-flops more than a plain FIFO, and a comparator |
| Bytes are buffered before their rules have won | Nothing has to be received again after the decision | 16 bytes per lane |
| The run bit clears a thread; `rst_n` clears the pins, the flags, the pointers of the FIFOs, the host link and the signal units, 1,424 of the 2,622 flip-flops | Outputs go off in reset even without a clock; no reset tree to the threads, the contents of the FIFOs and the program store | After reset a thread needs one clock, in which its run bit is 0 anyway. A reset while a thread runs can cost its program: stop it first, or load it again |

**Which SRAM.** The obvious macro for 64 words of 32 bits with one port does not exist: with one port and 64 words, the PDK has only 16 and 64 bits. These would have been possible, for one thread:

| Macros of the PDK (commit as in `scripts/fetch_cells.sh`) | Area | Access time, slow corner | |
|---|---:|---:|---|
| Two `RM_IHPSG13_1P_64x16_c2` | 30,481 µm² | 5.2 ns | used |
| One `RM_IHPSG13_1P_256x32_c2_bm_bist` | 49,488 µm² | 5.3 ns | three quarters of the words would be of no use |
| One `RM_IHPSG13_2P_64x32_c2` | 52,621 µm² | 5.4 ns | with a second port the host could read and write the program of a running thread |

Areas and times are those of the PDK's library files; the time is from the clock to a rising output, for a slew of 0.35 ns and a load of 0.034 pF, and the difference between the macros hardly changes over the whole table. The second port would cost 0.044 mm² for both threads, and 0.2 ns in every path that begins at a
store. What it would give, no program here needs: a thread is stopped, loaded in 0.14 ms at 15 MHz, and started again from its first instruction, with its registers cleared. Only the first row has been through the layout.

## Size and speed

`scripts/area_report.py` on the IHP sg13cmos5l cells (typical corner) [synthesis, not placed: no clock tree, hold buffers or wires]:

| | |
|---|---:|
| Cells | 18,459, of which 2,622 flip-flops, and 4 SRAM macros |
| Area | 0.354 mm², 29 % of the 1.225 mm² of the 8x4 block |
| Longest path between flip-flops, slow corner (1.08 V, 125 °C) | 8.8 ns of the 16.7 ns at 60 MHz; 14.3 ns if it began and ended at an SRAM |

The path is ABC's estimate without wires, clock-to-output and setup times. With clock tree and extracted wires the layout
has 0.74 ns left at 60 MHz in the slow corner. Layout, area per module and the limits that the script checks: README.md.

## Tests

Everything that runs, and what it cannot find: docs/VERIFICATION.md. In short:

`cd tb && make -j8` under Linux or WSL2 (cocotb, Icarus Verilog, Verilator); `make -j16 gates` after `scripts/fetch_cells.sh` and `scripts/area_report.py`.

* `test_core.py`: the core next to `model/emu_model.py`, all registers of both threads, pins, flags and FIFOs compared in every clock. Directed programs, then
  random programs with random pins, host traffic and restarts. Each random run fails if a wait, pin operation, ALU operation, register, branch
  direction, FIFO form, control bit, or line code with each of its passes has not occurred at least three times.
* `test_units.py`: the time base, the learner and the CRC hunter, compared in the same way, with signals of nine kinds, with frames whose CRC is calculated apart from the model, and with counters that start next to
  the limits of every decision. The dictionary, the race, the bridge and the data objects in the same way: small programs report good and bad words at random, and the run goes on until everything on a list has happened.
* `test_protocols.py`: the programs of `examples/` with devices on the pins, compared in the same way (docs/FIRMWARE.md).
* `test_top.py`: the chip through its pins, by SPI: loading, readback, FIFOs, errors, reset, a UART and the programs of `examples/`, whose pins must be those of
  the model in every clock.
  `make gates` runs it on the synthesised netlist with IHP's cell models. There the program store is tested in eight parts, because the netlist is slow.
  `make timing LAYOUT=dir` runs it on the netlist of a finished layout, with the delays of its wires and cells in three corners; `dir` is the directory `final` of a LibreLane run, and Icarus has to be that of the OSS CAD Suite.
* `test_random.py`: random boards, and random SPI traffic on the pins (docs/VERIFICATION.md). `make gates` and `make timing` have four runs of that traffic, too.
