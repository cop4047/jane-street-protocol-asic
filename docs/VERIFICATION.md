# Verification

The question behind every test here is the same: *what would have to be wrong for this to stay green?* The tests are therefore tested too, by breaking the programs
and the RTL on purpose.

## The parts

| Command (in `tb/`) | Compares | With |
|---|---|---|
| `make core` | `proto_core` with random and directed programs | `model/emu_model.py`: all registers of both threads, pins, enables, flags and FIFO levels, in every clock |
| `make units` | time base, learner, CRC hunter, dictionary, race, bridge and data objects in `proto_core` | the same; the signals and CRCs are made without the model |
| `make protocols` | the programs of `examples/` on `proto_core`, 169 scenarios | the same, and the devices of `board.py`, which decode the wires and check their timing |
| `make random` | random boards on `proto_core`; random SPI traffic on the pins of the chip | the same; `HostModel` in `test_random.py`, for every byte that comes back |
| `make top` | the chip through its pins: loading, readback, FIFOs, errors, reset, all programs | directed expectations; the pins of the model in every clock |
| `make gates` | `build/netlist.v` with IHP's cell models, unit delays: the synthesised netlist, or the routed one. In GitHub Actions the job `netlist` runs it on the netlist that was made there | the tests of `make top`, and four runs of the random SPI traffic |
| `make timing LAYOUT=dir` | the netlist of a finished layout with the delays of its wires and cells, in three corners | the same tests; and each setup, hold and recovery time and pulse width, at every flip-flop and SRAM |
| `make record LAYOUT=dir` | the same netlist while the programs of `examples/` run, typical corner | the same checks; it counts the edges of every net, from which `scripts/power.tcl` gets the power and `scripts/ir_drop.tcl` the voltage drop. With `KEEP=1` the edges themselves stay, for `scripts/peak_drop.py`, and `RECORD_CORNER=fast` takes that corner |
| `make lint` | the RTL | Verilator `-Wall`, no warning |
| `make area` | the netlist | area, cells, latches, longest path, and the exact number of flip-flops |
| `make adversarial` | what no limit promises: unknown rates, the learner behind a hostile line, bouncing edges, noise, a protocol change in the middle of a bit, a race behind noise and devices that are cut off, the same with the bridge while the other side changes its protocol, a dictionary of wrong rules, also for the side that sends, a host that stops and starts again at bad moments, rules that are replaced while a program reads them, two threads that both replace rules, damaged binary frames | the model in every clock, and what is still owed then; `tb/adversary.py` |
| `make formal` | FIFO, timer, rational time base, waits, handshakes, ALU, branches, and what an event does to pins, shift registers, line codes and CRC, for any program; host link and top level; CRC hunter, dictionary, the rules of the race, the data objects, the bridge; that the numbers of the learner are always usable | properties written from docs/ISA.md, by induction; `formal/run.py` |
| `make same` | 167 changes of the RTL that no test notices: that they make no difference | the unit that is not changed, or the whole chip, side by side, by induction; `formal/same.py` |
| `make fuzz` | thousands of random boards on the model alone | the devices of `board.py` |
| `make mutate` | every instruction of `examples/`, changed | the scenarios have to notice |
| `make mutate-rtl` | every operator of `src/`, changed; signals of the other thread or lane; wires that are a clock late; every wire between two modules, tied to 0 and to 1 | the RTL tests have to notice |

`python3 -m pytest tests` covers the assembler, the model, the programs on the model and the viewer in `tools/`, the way from the pins of the RTL to the parser, the demo and the visualizer (`test_e2e_pipeline.py`, with Icarus Verilog), and that Tiny Tapeout, LibreLane, the simulator and the synthesis scripts are given the same source files.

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
* A seed says everything: `python3 tb/fuzz.py 1 1145` repeats board 1145. On the model 1,500 boards take a minute or two, so the wide search happens there, and `make random` plays a part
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
* A race board (seed 3257 at that time) had more data than `uo6` can carry, against docs/FIRMWARE.md. The chip lost bytes and said so in flag 3, but the check looked for them. Now the speed of `uo6` is drawn to fit, and because of that the check allows no loss at all behind the
  first frame.
* Board 5617 said that the chip acknowledges a CAN frame before the slot. It did, by 2 clocks, less than 1 % of a bit: the other node's clock was 0.74 % slow, and since the last edge the two had drifted apart by more than the chip is late. No receiver can avoid that, and the check had allowed one clock for everything. It now
  takes off just the drift that the known clock error explains. What is left was between 3 and 5 clocks in 160 measured boards, whatever the rate, so the check now demands at least 2, where it had accepted -1. docs/FIRMWARE.md states the drift. The first repair was wrong: it counted from the last falling edge, but the receiver follows every edge. The new check
  passed with it as well; only the margins, printed for each board, did not fit.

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

## The race

`examples/race.s` runs with a talker on the pins that changes its protocol in the middle: UART, a clocked link and Manchester bursts, on any pins, inverted or not, with clock error, jitter, damaged words and glitches. The
data objects are read from `uo6` by `toolchain/do_parser.py`, a decoder that shares nothing with the model, and compared with what was said. In every scenario the right slot has to lead to the end of its device, and a hole in the
data has to be admitted by flag 3. Some also limit how many words may be lost before that (none to 4), or allow no good word to be called bad, or, with damaged words, no more than 14 bytes in front that nobody has sent.

* `test_race_soak` replaces the receiver by small programs that call any word good or bad, at any time. It goes on until each of some 30 events has happened: a lane wins, takes over, loses for each of the three reasons,
  fails for each of two, a byte is lost at each of the places where one can be lost, the race ends in the middle of a frame, the learner is asked, and so on. The rounds aim at what is still missing.
* `test_a_reset_in_the_middle_of_a_race` does what its name says. Dictionary, race and frames have their own reset values.
* 4 % of the random boards are races. A sweep over 60 long ones on the model gave the numbers in docs/FIRMWARE.md: how many words are lost after a change, and how many come out wrong.

* `test_how_close_bytes_may_come` goes to the limit at which the data objects begin to lose bytes: 26 bits of `uo6` from one byte to the next, for objects of up to 8 bytes, and 103 for 13. At that distance only the first frame of a lead may say that something was lost, whenever the lead begins. With 25 bits a later one has to say it, or the test does not go where it hurts; the moment is looked for on the model first.
  `tests/test_race.py` does the same for all six sizes in the table of docs/FIRMWARE.md, also with random sizes and pauses, and with a model whose ring pushes out its oldest byte at 13 instead of 14, which has to be noticed.

**What the soak has found**, by comparing the RTL with the model:

* A lane without a sign of life for more than 63 edges could still win on the score that it had from before, and lost the lead again at once.
* The marker for "this lane has tried all of its slots" was updated in the last clock of a race in one of the two and not in the other.

**What the second reviewer has found**, this time in three rounds, 40 reports in all, each checked by hand. The ones that mattered:

* Bytes that arrive while the header of a frame is on the line had no room and were lost. The contents of a frame are now fixed as late as possible, and the ring keeps some room.
* If the end of an object was lost, its data were taken for the CRC and cut off, or half of the CRC was sent as data.
* After the learner had found rules, it was asked again at once if both lanes had been through their slots in the meantime, and a new verdict replaced the one that had just begun its try.
* What a slot was in the middle of when the signal changed counted as a try, so the learner could be asked too early.
* A lane without any valid slot kept the learner waiting for ever.
* A frame longer than the buffer cost the lead. The remedy, more patience, had a hole of its own, which its new test found: a frame that never ends kept the lead for ever, because bytes that were being thrown away still counted as a
  sign of life.
* The third round, after that remedy: if there had been no space for any byte of a long object, the good report about it did not count as a sign of life, so a leader that was only overloaded could lose the lead. And in that state the RTL and
  the model did not agree on when, which neither the soak nor any scenario had met. `test_race_corners` now goes there on purpose, and fails with the RTL as it was.
* An inverted clock was tried in every other round, though a word taken at the wrong edge is as whole as the right one. That could only make things worse.

Not changed, but written down in docs/ISA.md or docs/FIRMWARE.md: slot 7 belongs to the learner, the watchdog counts the edges of all four pins, and a CRC in rules other than Manchester is not checked by `race.s`.

## The bridge and the new programs

`Bridge` in `board.py` puts a device on the pins that speaks by one rule, and a `Listener` on `uo3` to `uo0` that knows only the other rule and checks the length of every symbol, setup times and pauses. What it hears has to be the
tail of what the device has said, without a hole, and after that nothing. In "both sides change while it runs" the device goes from a UART to a clocked link to Manchester, and the host moves the other side from a clocked link to
Manchester with another CRC to a differential UART in the middle of it. Other scenarios change it inside a byte and inside a stop bit, to empty slots, and from a line of 3 kbaud to one of 3.4 Mbaud. No program is loaded and no thread is stopped. All of it runs on the RTL in lockstep.

* `test_bridge_soak` lets thread 0 say anything about anything and steers to 20 events: no room, a good object with a lost byte, a win with words that wait, other rules while words wait, and so on.
* `test_bridge_between_two_programs` checks without the model that every hole is announced by the word behind it.
* `test_bridge_corners` has what the second reviewer asked for, below.
* `test_thread_1_keeps_pace_with_thread_0` sends objects of 1, 2, 14, 15 and 16 bytes without a pause, and thread 1 takes a word as often as one comes, in each of eight phases. Up to 15 bytes none is missing, and with 16 one is in some phases.
* CAN has a node that sends, arbitrates, acknowledges and resynchronises; JTAG a TAP and a controller written from the state diagram of the standard; PS/2 a keyboard that stops after any bit, with the clock high or low; the
  relay two neighbours that check the time in a frame against its arrival. They are on the random boards, too.

**What `make mutate` has found.** These programs were changed instruction by instruction while the devices were written. The first run let 21 of 45 changes of the JTAG controller pass, because the device never compared TMS and TDI
with what the host had asked for. In PS/2 it showed five instructions that did nothing, and that no test had ever stopped the clock in the middle of a byte. The missing test then found a bug: the first edge of a late device was lost if
it came in the one clock in which the program counted a millisecond.

**What the devices have found.** The relay lost the first bit of a frame at its fastest clock. The acknowledgement of CAN came 21 clocks late, too late for 1 Mbit/s on a long cable; it is 4 now.

**What the second reviewer has found.** In the RTL no bug. In the programs, all of them confirmed and fixed: the CAN receiver took any level for the stuffed bit behind a CRC, and the sender could begin a quarter of a bit before the
end of the pause; the TAP updated its registers at the rising edge of TCK and not at the falling one; after an overflow the relay could begin in the middle of a frame. A second round looked at the repairs and found three more: a PS/2 device that stopped with both lines low
spoiled its next byte, one that held the clock low for a millisecond made the host drop the start bit, which was new, and a change of the slot could cut off the stop bit of a UART. A third round found one that the author had just made: `make mutate` said that a `tstart` in `bridge.s` did nothing, so it was taken out, but
without it the first byte behind a change from a slow line to a fast one is garbage. No test had such a pair of rates. Now one has, and the instruction is back. The round also said that no test sends words of other than 8 bits, or a CRC of 5 or 15 bits. The scenario for that found
another bug at once: the sync header was shifted by the length of a word and lost its first bits. The random boards draw the word length, the bit order, the inversion and the CRC of the other side now. In the first round it also named four changes of the RTL that no test would notice, among them
a race that ends while an object without room is on its way, after which the bridge would have stayed closed for good. `test_bridge_corners` goes to each of these places and fails if one was not reached.

A fourth round looked at `bridge.s` alone, and what it said about speed was right: the README had given the limits of the receiver for the side that sends as well. Between two words the program needs up to 9 clocks, so a clocked link goes out at 3.75 MHz and not at 5, and Manchester at 3.3 Mbit/s and not at 6. No test had been near these limits. A sweep on the model found them, and three scenarios are exactly there now, with a listener that allows a symbol no deviation at all. With one clock less per symbol all three fail.

**Behind a hostile line.** `hostile_bridge` in `tb/adversary.py` puts storms and devices that are cut off in front of each device, damages some of its objects, and lets the host change the other side near the end of the second device. What may be missing in front of the first whole object is worked out from the scoring in docs/ISA.md, and is
not a number that happened to pass. What crosses is judged where it crosses, so a slow sender does not hide a wrong object. The controls are six bridges that are broken in the model, one at a time (`test_a_broken_bridge_is_noticed`). Two of them went unnoticed at first: one that never shows the words from before the win, and one that shows words before the rules lead.
The attack now also checks *when* a word becomes visible.

**Behind rules that nobody has checked.** Every other test of the race writes rules that `toolchain/rules.py` has made, or random ones that small test programs use. `hostile_rules` gives random and damaged rules to `race.s` itself, with *n* = 0, *n* > *d* and empty slots whose rest is sound, and afterwards wants a normal race on the same chip without a reset. It found no bug. Two of its four controls
(`test_wrong_rules_do_lead_and_do_no_harm`) went unnoticed at first, because the empty slots held rules that could not have won anyway. In most runs no wrong rule ever leads; the four seeds of the controls include three in which one does.

**When the other side gets such rules.** `hostile_target` is the same for `bridge.s`: while it runs, the host names one to three slots that nobody has checked, and then a sound one. Thread 1 has to take every order, the receiving side must not notice anything, and from the first object on that finds the bridge empty all of them leave whole.
**It found a bug in `bridge.s`.** A slot with *n* = 0 and a *d* has no ticks. The program waited for one before it looked at the next order, so a single wrong word in the dictionary stopped the sending side until the host started the chip again. With the old program the attack hangs in 14 of 48 runs, and each of these has such a slot. The program asks now whether its time base runs before it waits for it, which costs one instruction, its last free one. `toolchain/rules.py` never makes such a rule,
so nothing else had met it. There is a scenario for it, "slots without a rate"; `mutate_examples.py` showed that it had no slot with an *n* and no *d*, so that a second check in the program could be taken out unnoticed, and now it has one. The program as it was is one of three controls (`test_the_sending_side_takes_every_order`). The RTL was right.

**Behind a stop.** `hostile_stop` stops the chip at the moments that hurt most and starts it again without a reset. It found no bug in the RTL. It found a sentence that was missing in docs/FIRMWARE.md: a stop clears a thread and not its pins, so a word that was cut stays on the lines until the next start, and the other side has to drop that frame. Two of the controls went unnoticed at first. One was a hole in the attack, which did not look whether the bridge is empty when a race begins; the other cannot happen with these links.

**The proofs had to follow.** They came from a branch without the bridge, and after the merge six of 35 failed: `race`, `joint`, `dict`, `host`, `core`, `chip`. None of the six had found a bug in the RTL. They did not know the lane that only sends, what a sender reads, the pins that go by role, and the new version number. That is written into the properties now, and
`thread_bridge` has two proofs of its own, one from each branch: ARCHITECTURE_WHITEPAPER.md, section 4.4. The second reviewer was asked for changes that every proof would let pass, and named none. It found two sentences in docs/ISA.md, section 8, that promised more than the RTL does: bit 14 can be set although nothing was lost, and the last clock of a race takes no `RACE_SLOT`.

## Random host traffic

`test_host_link` sends random transactions through the SPI pins: every command, also undefined ones, with up to 258 data bytes, at SCK from clk / 50 to the documented limits and in any phase to the
clock, a quarter of them broken off after a random bit, with traffic for other chips in between and resets at any time. The threads run small programs that echo bytes, overflow, stop on an illegal instruction or miss
a tick, so that every status bit has a reason to change. `HostModel` predicts every returned byte. The run goes on until each of these has occurred: every command, a transaction cut inside
a byte and inside the command, both FIFOs full, a thread that waits with a byte in its hand, each error flag, both threads started at once, and a reset.

Not predicted: answers that docs/HOST.md leaves undefined, and answers at an SCK faster than clk / 6, where only the direction to the chip is promised.

## With the delays of the layout

`make timing LAYOUT=dir` runs the tests of `make gates` on the netlist of a finished layout, with the delay of every wire and of every path through a cell, as OpenSTA has calculated them for each corner (SDF files). On the way the cell models check that every flip-flop and every SRAM
gets its data, the end of its reset and its clock pulse for as long as it needs them. `tb/timing.py` puts the numbers into the models. None may be left over, and no place may stay without one.

Static timing analysis sees every path, and a simulation only those that a test uses. But the analysis believes what it is told: which signal belongs to which clock, and when the inputs change. In the simulation they change at any time, as on a board.

| | Slow, 1.08 V, 125 °C | Typical, 1.20 V, 25 °C | Fast, 1.32 V, -40 °C |
|---|---:|---:|---:|
| Tests passed | 37 of 37 | 37 of 37 | 37 of 37 |
| Setup, hold and recovery times and pulse widths missed, where that must not be | 0 | 0 | 0 |
| Missed at the synchronisers, as expected: the inputs change at any time | 1,520 | 929 | 520 |
| Setup and hold times missed by other flip-flops while a reset began | 5 | 0 | 1 |
| From the falling edge of `rst_n` to the last output that goes off | 4.0 ns | 2.5 ns | 1.7 ns |

* **The table is the run of 1 January 2027, with 37 tests.** Two have been added since, `test_sck_that_rises_with_chip_select` and `test_miso_moves_two_to_three_clocks_after_sck`, and `test_run_stop_and_errors` has become longer. These three were run on the same layout on 2 January and pass in each corner, with nothing missed where that must not be. The other 36 were not repeated.
* **The only ones that miss a setup or hold time are the 16 first flip-flops behind the input pins**, which are there for that. So in none of the tests an input gets into the chip beside its synchroniser. The cell model would make such a value X for ever; for these 16 and the two flip-flops of the reset, and for nothing else,
  that is switched off.
* **Is the checker awake?** With a clock of 5 ns instead of 16.67 the first test fails, with 43 missed times. And the delays are the right ones: along the longest path of the slow corner, from the clock pin through the clock tree, an SRAM and ten buffers, a signal arrives after 8.852 ns, which is the sum of the 32 numbers in the SDF file. The sum of their upper
  limits, with the derate of 5 %, is the 9.46 ns in the report of the static analysis.
* **It has found that a reset can cost a program.** `rst_n` clears the run bits at once, at any moment of the clock, and with them the address of the program store changes. The SRAM wants its address to stand still for up to 0.86 ns behind the clock edge. A running thread in the slow corner, and a reset at 42 points spread over
  one clock: at 3 of them, 14.0 to 14.8 ns behind the edge at the pin, the address moved too early. What the SRAM holds then, nobody says; its model goes on as if nothing had happened, so `test_programs_survive_a_reset` passes all the same. With the threads stopped before the reset, no time was missed at these three points.
  docs/HOST.md asks for that now. In the flip-flops the same race does no harm: those that have a reset are cleared by it, and the others are written before they are read.

Its limits: the middle one of the three numbers that the SDF file has for each delay, without the derate of the static analysis; the wires to the output pins, at most 0.04 ns, are left out; a pulse that is shorter than the delay of a wire or cell disappears in it. Where the library allows a signal to come after the clock edge, or a reset to
end before it, Icarus counts 0, which is stricter. The layout is the one on which the numbers in README.md are based. It was made on a PC; what it shares with the one from GitHub Actions comes next.

**The netlist of GitHub Actions** is the one that would be submitted, and until 1 January 2027 none of these tests had seen it. Now the job `netlist` in `.github/workflows/gds.yaml` takes it out of the artifact `tt_submission`, runs the tests of `make gates` on it, without the delays of the layout, and compares its slacks, area and
wires with README.md. A failed test, or a failed check in the metrics, fails the run. Another number in the table is only reported, because another machine can place the cells a little differently. The annotation also gives the SHA-256 of the netlist, which says whether two layouts have the same one.

In the first run with this job, [`f20088e`](https://github.com/cop4047/jane-street-protocol-asic/actions/runs/53163350346), all 37 tests passed in a job of 4 minutes, all eight rows of the table that are compared were equal, and the netlist had the SHA-256
`6d1e901b39d47fcb5e01df8991cd2b4c6a0d4dc4698f6619095e656df5c5e9df`. That is also the one of the layout on the PC, with every buffer and every filler cell that the layout tools have added. So the tests above, those with delays included, ran on the netlist
that GitHub Actions makes. The delays and the power below come from the wires of the PC's layout. In that run the places of the cells and the wires themselves were not compared, only their sums in the table. That came next.

**The same netlist can be placed and wired in another way**, and then the delays and the power here would be those of another layout. So the job also runs `scripts/layout_hash.py` on the GDS and the extracted wires (SPEF) that would be submitted, and compares four SHA-256 with those of the PC's layout in `scripts/layout.sha256`:
the library cells and macros, the places of all cells and vias, the wires, and the resistances and capacitances. Both files contain the time at which they were written, which is left out, as is the order of the shapes in a cell, which means nothing in GDS. A difference is reported in an annotation and is no error, for the same reason as above. Tried on the PC: extracted and written a second time from the same routed layout,
the GDS had another SHA-256 of its own and the same four here. Of two earlier layouts of this chip, one differs in all four, and the other, whose only difference in the settings of the layout is a smaller margin for hold, in all but the library cells.

**It is the same layout.** In the first run with this comparison, [`cf528f2`](https://github.com/cop4047/jane-street-protocol-asic/actions/runs/53189837378), all four were equal: 184 library cells, macros and vias, 320,436 places, 223,357 shapes and labels of the wires, and the resistances and capacitances of 29,752 nets. The netlist
had the SHA-256 above again, and passed its 37 tests. So the delays and the power in this document were calculated from the same wires as those of the GDS that GitHub Actions makes. The next seventeen runs, from [`dab06c3`](https://github.com/cop4047/jane-street-protocol-asic/actions/runs/53194660963) to [`c5d0598`](https://github.com/cop4047/jane-street-protocol-asic/actions/runs/53289433677), made this layout again, with the same four SHA-256. The last eleven of them ran 39 tests, because two have been added. A new version of the tools can change it, and then the annotation says so.
The files with the delays (SDF) were not compared. They are calculated from this netlist, these wires and the libraries of the PDK.

Would that job notice a wrong netlist? Three were tried on a PC, each with one cell of the routed netlist changed. An XNOR in the place of an XOR failed all of the six tests that were run on it, an SRAM that is never written five of six. **An SRAM with the delay setting `A_DLY` at 0 passed all six.** IHP's model prints an error and calls `$stop`, which a simulation
without a terminal survives. The same had been found in the RTL before, and was repaired only there. `tb/run.py` makes the model end the simulation now, and the netlist fails.

### Power

The 14.7 mW that README.md gave first were the number that LibreLane prints. OpenSTA assumes for it that each input changes every ten clocks, and concludes that behind them hardly anything moves. Here the edges come from the simulation with the delays of the layout, from the clock in which both threads run to the end of the test:

| mW, typical corner, 60 MHz | Clocks | Flip-flops | Logic | Clock tree | Program stores | Sum |
|---|---:|---:|---:|---:|---:|---:|
| Only the clock, no thread runs | – | 3.49 | 0.00 | 4.44 | 2.65 | 10.57 |
| UART | 1,594 | 3.46 | 0.14 | 4.44 | 2.65 | 10.69 |
| USB | 4,438 | 3.49 | 0.16 | 4.44 | 2.65 | 10.73 |
| JTAG | 1,498 | 3.48 | 0.25 | 4.44 | 2.65 | 10.81 |
| I2C | 4,534 | 3.48 | 0.28 | 4.44 | 2.65 | 10.85 |
| SPI, the four modes | 1,590 each | 3.50 | 0.26 to 0.33 | 4.44 | 2.65 | 10.84 to 10.90 |
| CAN | 4,686 | 3.50 | 0.36 | 4.44 | 2.65 | 10.95 |
| Race | 11,407 | 3.56 | 0.66 | 4.44 | 2.65 | 11.31 |
| PS/2, and a halted thread | 4,398 | 3.48 | 1.18 | 4.44 | 2.66 | 11.75 |
| Bridge | 6,924 | 3.61 | 1.26 | 4.44 | 2.65 | 11.96 |
| Relay | 6,146 | 3.51 | 1.61 | 4.44 | 2.65 | 12.20 |
| Ethernet | 2,587 | 3.54 | 1.73 | 4.44 | 2.65 | 12.36 |

* **More than four fifths are the clock**, whatever the chip does: the clock tree, and what 2,622 flip-flops and four SRAMs take for each edge of it. No clock is ever switched off. The library has cells for that, and this chip does not use them. The SRAMs are read in every clock, also while no thread runs.
* **Until 1 January 2027 this table said 13.7 to 17.0 mW, and it was wrong.** OpenSTA had been given the right edges, and two things in its sums were not right for this chip:
  * *The flip-flops were counted about twice, 5 mW too much.* The library gives the energy of a clock edge at a flip-flop for each state of D, Q and RESET_B, and once more without a state, for states that are not in the list. All are, but OpenSTA adds the one without a state always: 0.051 pJ
    for each clock, where the library has 0.021 for a flip-flop that stays at 0. `read_states` in `scripts/record.tcl` now gives it the condition that it has by the rules of the format, none of the others. Without OpenSTA, from the tables of the library and the recorded levels of D and Q, the clock pins of all flip-flops come to 3.49 mW with the edges of Ethernet.
  * *What lies behind the program stores was left out, up to 0.6 mW.* OpenSTA follows activities from the inputs and the flip-flops on, but not from the outputs of an SRAM. For 1,084 cells that change during Ethernet it reported no edge, although it had been told of them. Their power is calculated from the energy of one edge now and added.
  * The row without a thread had a fault of its own: with nothing known about their enable pins, the SRAMs got half of their power. It has the levels recorded during Ethernet now, and no edge but those of the clock.
* **The first try had been wrong, too, and looked right.** `read_vcd` of OpenSTA took the recording without a complaint. It had found 43 of the nets, the ports. `scripts/power.tcl` therefore stops if a single net of the layout is not in the record. For one net the result
  was calculated by hand: half of 0.037 pF, times 1.2 V squared, times 790,000 edges per second, are 21 nW, as in the report. That check was right and not enough: it was about a wire, and the faults were in the flip-flops and in what had been left out.
* Not in these numbers: the pads, what the pins drive, and other corners. The tests are short, and made to find errors, not to be typical traffic. Registers that a program never writes stand still, as on a chip.

### Voltage drop

The tile has no power grid, only 59 vertical stripes of Metal4 for VPWR and 57 for VGND, and J9 drew 41 of each across the SRAMs by a script of its own. LibreLane reports that they lose 0.2 mV. But it is not told where the supply comes in, and then OpenROAD
holds each stripe at its full voltage from end to end. What is left is the resistance of the rails in the rows of cells. So that number says nothing about the stripes.

`scripts/ir_drop.tcl` lets the current in at one end of each stripe only. Where the chip around the tile really connects them was not looked up, and no place is worse for a whole stripe than one of its ends. The currents are those of the power table above, from the same records:

| mV, average, typical corner, 60 MHz | Current enters | VPWR, worst cell | VGND, worst cell | Both, at most | Both at an SRAM, at most |
|---|---|---:|---:|---:|---:|
| Only the clock | everywhere | 0.15 | 0.13 | 0.28 | 0.00 |
| Only the clock | at the bottom | 2.34 | 2.31 | 4.65 | 0.39 |
| Only the clock | at the top | 2.79 | 2.99 | 5.78 | 5.15 |
| Relay | at the bottom | 2.60 | 2.65 | 5.25 | 0.46 |
| Relay | at the top | 3.20 | 3.42 | 6.62 | 5.88 |
| Ethernet, the most power | everywhere | 0.15 | 0.15 | 0.30 | 0.00 |
| Ethernet, the most power | at the bottom | 2.84 | 2.92 | 5.76 | 0.48 |
| Ethernet, the most power | at the top | 3.31 | 3.54 | 6.85 | 6.01 |

* **On average at most 6.9 mV of 1.2 V, 0.6 %.** The two worst cells are not the same one, so the sum is an upper limit. This table said up to 9.5 mV until the [power](#power) was corrected.
* **The busiest piece of a stripe carries 0.25 mA**, and the LEF of the PDK allows 4.2 mA for its 2.1 µm. For a rail it is 0.03 mA of 0.44.
* **The busiest way down from a stripe to a rail carries 0.014 mA**, the most of Ethernet and relay with the supply at either end. Such ways lead from Metal4 through Metal3 and Metal2 to Metal1 at 5,057 places for VPWR and 4,938 for VGND, each with five cuts in every layer of vias.
  One cut may carry 0.4 mA for 11 years at 105 °C, says the process specification of the PDK (SG13CMOS5L, revision 0.2, section 3.5), so one of the five would be enough. The LEF has the same 0.4, but without a unit. The contacts in the cells and the vias in the SRAMs are not in this.
* **By hand:** 10.57 mW at 1.2 V are 8.8 mA, 0.149 mA for each stripe of VPWR. A stripe is 704 µm long and 2.1 or 2.81 µm wide, with 0.103 Ω per square that is 28.4 Ω on average. If the current is taken evenly along it, the mean loss is a third of the product, 1.41 mV. The analysis has 1.23 mV from the bottom and 1.47 mV from the top.

**Right behind a clock edge it is fifteen times as much.** Nearly all of the current is the clock's, and the buffers at the end of its tree and the 2,622 flip-flops take their charge almost at once: 0.6 A for some 50 ps, about 0.9 ns behind the edge at the pin, where the average is 10 mA. What holds the voltage up then are the 53,155 decap cells
that the layout tools put into the gaps. `scripts/peak_drop.py` calculates both nets together through one clock, with every resistance of the stripes, vias and rails, these cells between the nets, and the charge that each cell takes at each edge of the recorded simulation. The clock is the one of Ethernet in which the logic has its highest peak:

| mV, VPWR and VGND together at the worst cell | Current enters | Highest |
|---|---|---:|
| 10 fF per µm² of gate in the decap cells, all charge of the clock nets at the rising edge | at the top | 103 |
| the same | at the bottom | 88 |
| the same | at both ends | 67 |
| 12.1 fF, which is the thickest oxide of the process specification | at the top | 94 |
| half of the charge of the clock nets at the falling edge | at the top | 73 |
| both of these | at both ends | 43 |
| no decap cells at all | at the top | 516 |

* **So for a moment the tile can take most of the 120 mV** by which the 1.08 V of the slow corner are below the nominal voltage. Until 1 January 2027 it said here that it takes less than a tenth, from the average alone.
* It is short, and the same in each clock: in the relay, in the clock in which its logic has the highest peak, it is within 0.1 mV of the one of Ethernet. The worst cells are buffers of the clock tree while they switch. The mean of all cells comes to 33 mV at most, 1.1 ns behind the peak the worst cell is at 25 mV, the falling edge of the clock makes a second peak of half the height, and over the whole clock the mean of the cells is 4.2 mV. A long path waits through all of the clock, so for setup the mean counts, and that is small.
  For hold it is the difference between two neighbours in the clock tree during these picoseconds, which comes next.
* **The decap cells are needed.** LibreLane puts them in by itself. Nothing in this flow checks how much they help, and it does not report this peak.
* **Is the solver right?** With the average currents it has to give the voltages of OpenROAD at every supply pin, to 0.02 mV, or it stops. The charge of the clock tree, counted edge by edge, is 4.259 mW, where OpenSTA has 4.261 for the same cells. With steps of 5 ps instead of 10 the peak is 102 mV and not 103.
* Left out: the capacitance of cells that stand still, of the wells and in the SRAMs, which would make it less, and everything outside the tile, which would make it more. The ends of the stripes are held at their voltage. The table is for the typical corner, and nothing of this has been measured.

**What that does to hold.** A flip-flop that sends early and one that receives late is what hold is afraid of, and a buffer of the clock tree with less voltage is late. In the fast corner, where the slack is smallest, the same charge moves in less time, and the peak is 143 mV. `scripts/peak_hold.py` gives each
of the 422 buffers with something behind them the delay that it has with its own voltage, and OpenSTA calculates the slack again, with the derate of 5 % and the 0.25 ns for the uncertainty of the clock as before:

| Smallest hold slack in ns | Highest drop in mV | Current enters | Without the drop | With it | At an SRAM, with it |
|---|---:|---|---:|---:|---:|
| Typical, Ethernet | 103 | at the top | 0.230 | 0.208 | 0.289 |
| Typical, Ethernet | 88 | at the bottom | 0.230 | 0.208 | 0.290 |
| Typical, Ethernet | 67 | at both ends | 0.230 | 0.208 | 0.290 |
| Fast, Ethernet | 143 | at the top | 0.066 | 0.042 | 0.117 |
| Fast, Ethernet | 123 | at the bottom | 0.066 | 0.042 | 0.117 |
| Fast, Ethernet | 99 | at both ends | 0.066 | 0.042 | 0.117 |
| Fast, relay | 143 | at the top | 0.066 | 0.042 | 0.117 |

* **The drop takes more than a third of the slack in the fast corner, and no hold time is missed.** It is counted against the chip: on the way to the flip-flop that sends, each buffer has the lowest drop of the time in which the edge goes through it, on the way to the one that receives the highest. What both ways share is not counted
  twice. The data get nothing for being slower, too.
* **How much slower is a buffer with less voltage?** The PDK has a second library for each temperature, with a quarter more voltage: 1.65 V beside the 1.32 V of the fast corner, and 1.5 V beside the 1.2 V of the typical one. From one to the other of such a pair the delays of these buffers change by 38 to 58 %, each with its own slew and load. Below 1.32 V there is none, so the curve has to be continued: V / (V - Vt)^1.3, with the Vt that fits both. The exponent
  is an assumption. With 1, the steepest, 0.038 ns are left in the fast corner and 0.202 in the typical one, and with a straight line 0.047 and 0.215.
* **Why does it hardly matter where the current enters?** The buffers on the way to the flip-flop that receives on the worst path have nearly the same drop in all three cases, within 5 mV. So it arises close to them, in the rails and vias, and not along the stripes. The highest drop of the chip is at other buffers.
* **If there were no drop at all on the way to each flip-flop that sends, and 100 mV at every buffer on the way to each that receives**, which cannot be, 0.016 ns would be left.
* With no drop the commands of `peak_hold.py` give the slack of LibreLane's report to the last digit, 0.066263 ns. The supply was calculated with the edges of a simulation in the same corner.
* Left out: that an edge goes from a buffer with one supply to a buffer with another one, which moves the threshold. By hand that is some 1 ps for 20 mV between the middles of the two supplies. Hold is a question of one clock; the clocks are those with the highest peak of the logic.

## Changed RTL

`tb/mutation_test.py` is adapted from the mutation test of the fpga-pipeline library. There the bugs are chosen by hand, which finds the holes that one suspects. Here the changes are generated: every `&&`, `||`, `==`,
`!=`, `!`, `~`, `+`, `-`, `&`, `|`, `^`, both branches of every `?:`, every `if`, every sized constant, `'0`, single bit selects, and every register assignment, one at a time. Since J8 also the limits: `>=` for `>`, `<=` for `<`, and the other way round. These are not in the table; they are below it.

| File | Changes | Noticed | Make no difference | Missed |
|---|---:|---:|---:|---:|
| `proto_thread.sv` | 599 | 599 | 0 | 0 |
| `proto_learner.sv`, `crc_hunter.sv`, `proto_dpll.sv` | 628 | 615 | 13 | 0 |
| `rule_dict.sv`, `proto_race.sv`, `do_stream.sv` | 725 | 716 | 9 | 0 |
| `thread_bridge.sv` | 97 | 95 | 2 | 0 |
| `proto_core.sv`, `proto_fifo.sv`, `proto_imem.sv`, `proto_sync2.sv` | 321 | 317 | 4 | 0 |
| `proto_host_spi.sv`, `proto_rst_sync.sv`, top level | 164 | 152 | 12 | 0 |
| Sum | 2,534 | 2,494 | 40 | 0 |

* The unchanged design has to pass the same tests first, a change that does not compile is counted by itself (8 more, not in the table), and a run without a result is never counted as noticed.
* The first shard of random programs alone finds all 599 changes of `proto_thread.sv`, and the first shard of the race soak 666 of the 716 in the three files of the race: a comparison of all registers in every clock leaves little room to hide.
* **All of them were run again on 1 January 2027.** Until then the table was put together from several runs: when the race, the bridge and the SRAMs were added, only the lines that had changed were tried again. One change was missed, and one that is listed as making no difference was noticed. Both were faults in the tests. They are repaired (below), and the table has the results after that.
* The 40 without a difference are listed in `EQUIVALENT`, each with its reason: 33 are reset values that are written before anybody can see them, two are the same number modulo its width, two are bits of the answer register that never reach a
  sampling edge, two are in the guard that stops a build with program stores of another size (`make lint` rejects both), and one is a read of the program store whose result nobody looks at.
* The limits, `>` for `>=` and the like, came later: 30 changes in all files, 27 noticed. The other three make no difference: the smaller of two equal numbers is either of them, a register gets the value that it has, and 11 + 4 and 14 + 1 are the 15 at which the score stops.
* The wires between the modules came last. None of the changes above touches a connection such as `.clear`, because there is no operator in it. Now every port of every instance is tied to 0 and to 1 (496 changes), and what belongs to one thread or lane is taken from the other one
  (163). Of the 163, 161 are noticed, and two make no difference: a flag is set, or cleared, whichever thread asks.
  Of the 496, 490 were noticed at once and four make no difference: two resets of a time base that `clr` holds at 0 anyway, and the run bits, which the top level does not use. The other two were holes. `pairs` of the learner could read 0 for ever, because the tests looked at the learner and not at what a program gets from it;
  `test_a_program_reads_the_whole_verdict` now judges the 8 bytes that a host receives. And with `uo` tied to 0 the test of the relay waited for ever, which is no verdict; it has a limit now.
* The 496 are from before J9. Of the SRAM store the changes were made again: 32 in `proto_imem.sv`, the 8 of the table and the ports of the macros, and every one in the lines of `proto_core.sv` that J9 has changed. The latter are all noticed. Of the 32 the tests noticed 24. Two of the others are a check of a parameter, which is no hardware, and two let a write show
  at the output, where nobody on the chip looks (the proof `imem` does). The last four were a hole: `A_DLY` of the macro could be 0 against its datasheet, because IHP's model works the same with it. `test_directed_the_delay_input_of_the_srams` notices that now.
* Three kinds of changes had been left out of the generator, and nobody had noticed: constants in hexadecimal, such as the polynomials and the sync bytes, fields at a fixed place, such as `[448 +: 16]`, and a single register in a group that is reset together. They are 166 more changes in ten files, not in the table. The tests notice 136. The other 30 make no difference and are
  in `EQUIVALENT`: all are registers that are not reset and that nobody looks at before they are written, 13 in `proto_race.sv`, 10 in `do_stream.sv`, 6 in `thread_bridge.sv` and one in `proto_core.sv`. The proofs were run on the 66 of them in `thread_bridge.sv`, `do_stream.sv` and `rule_dict.sv` and notice 57; the tests notice the other nine.
* A fourth kind was missing as well: a condition that is **left out**, `a && b` -> `a`. With `||` in place of `&&` the change is so loud that something else notices it. The generator makes them for all files now. They were run for the three units `thread_bridge.sv`, `do_stream.sv` and `rule_dict.sv`, 162 changes, not in the table. The tests notice 154; eight make no difference and are in `EQUIVALENT`, and for each the reason is
  a property that is proven. The proofs notice 155 of the 162; the other seven are five of those eight and two that the tests notice.
* **Then they were run for the other files, 692 changes, and the tests missed 48.** 24 of them make no difference and are in `EQUIVALENT`. The other 24 were holes in the tests, nearly all about two things in one clock, which signals and random programs hardly ever bring. The RTL was right in all of them. Each is noticed now:
  * The learner, 4: another pin reaches its 128 edges in the clock of a run that is too short or of `LEARN_STOP`, and a stop during the evaluation (`test_a_busier_pin_at_the_same_time`).
  * The race, 13: what one thread has on its operand in the clock in which the other one begins the race, and a command that is no report (`test_what_counts_as_a_command`); a word or a report in the clock of the edge that ends the patience with a lane (`test_the_last_edge_of_a_silent_lane`); the end of the race, or a win, in the clock in which the learner is asked or answers (`test_the_learner_at_the_wrong_moment`).
  * `proto_core.sv`, 5: a verdict that is not credible, or about a clock with the frame signal on one certain pin (the same test), and a thread that starts while the host writes a word for the other one (`test_directed_a_start_while_the_host_writes_to_the_other_thread`).
  * The host link, 1: SCK rises in the same clock as CS#, and a byte that nobody has read was gone (`test_sck_that_rises_with_chip_select`).
  * `proto_thread.sv`, 1, which was listed as making no difference until 2 January 2027: `sget` without `done`. The reason was that a thread that stands still is a stopped one, and then the bridge is empty. But a lane that has lost the lead is held while both threads run. If the first instruction of its program is `sget bridge`, the words that are still there are lost, one in each clock (`test_a_lane_that_waits_takes_no_words`).
* A fifth and a sixth kind are about names: a signal is replaced by **its neighbour of the same width**, and two neighbours in what is read are **exchanged**. For the same three units these are 476 changes. The tests notice 468, and eight make no difference. One of the 468 was missed at first: the bridge is full in the clock in which the rules win, and the next object begins just then; `test_bridge_corners` has that now. The proofs notice all but five of the 473 that their frontend compiles, and none of the five is a hole: four of them make no difference, and the fifth changes only marks of words that are thrown away. `-k names`, `-k exchanged` and `-k left-out` select a kind.
* **Then these two kinds were run for the other files as well, 2,062 changes.** 132 of them do not compile. The tests notice 1,883, and 39 make no difference and are in `EQUIVALENT`. Two of the 39 rest on the host: they matter only if SCK rises in the clock in which CS# falls, and docs/HOST.md asks for five clocks there.
  The other eight have no verdict from the tests. Each makes a loop of gates, the simulation never ends, and `make lint` rejects it (`UNOPTFLAT`). Six of the 1,883 were missed at first, and the RTL was right in all of them:
  * The status byte could say "halted" where it has to say "error", for either thread (2 changes), because whoever halted in a test of the status had an error, too. `test_run_stop_and_errors` has both threads in each of four states now.
  * In a race the edges of the frame signal and of the second data pin could be exchanged, or those of the second data pin be wrong (2 changes): no receiver waits for an edge there. `test_every_role_has_its_own_edges` does.
  * `LEARN_STOP` could do nothing during a race with a bridge. `test_both_threads_write_at_once` stops the learner in both kinds of race now.
  * The CRC hunter could get the level of the line instead of the decoded bit. Here the test was there, `test_hunter_soak`, but not in the list for `proto_thread.sv`.
  The changes were made in parts, most of them with the tests from before these four; what was missed was then tried with the new ones.
* One of the 154 was missed at first, and the mistake was in the list of tests: the runner tried only the tests of the bridge on `thread_bridge.sv`, but what it does in a race *without* a bridge is noticed by those of the race. They are in the list now, and `test_bridge_corners` says it directly: the first word behind such a race has no mark that something is missing.
* **A seventh kind is about time: a wire that gets its value a clock too late** (`-k late`). None of the others changes when a signal is there, and that is a mistake which a pipeline register in the wrong place makes. It is made of every `wire` and `assign` that stands in one line, 282 changes in eleven files. 258 are noticed, 10 do not compile, and 14 make no difference.
  In the first run, with the tests from before, two were missed that the chip's documents rule out, and seven more had passed every test that had run on them when it was stopped after 17 minutes. That run was made by mistake with the development version of Icarus (the next point); the numbers above are from version 12. The RTL was right in all nine:
  * The fields of a rule could follow a new slot a clock late (5 changes in `rule_dict.sv`), and so could what `sget race` says. The programs of `examples/` take longer than that to ask. `test_what_a_new_slot_says_at_once` reads each register in the very next instruction, and lets thread 1 change its slot while it drives its pins.
  * `pairs` of the learner could be late, because `learn.s` waits for the end of the measurement: `test_the_verdict_is_read_while_it_is_made` reads in every clock.
  * With a bridge, thread 1 could report in the first clock of a race, when it should not count any more: `test_what_counts_as_a_command` does that now.
  * MISO could move 3 to 4 clocks behind SCK, where docs/HOST.md says 2 to 3. At clk / 6 there is a clock to spare, so every transfer still worked. `test_miso_moves_two_to_three_clocks_after_sck` measures it at the pins.
  The fourteen without a difference are in `EQUIVALENT`. For the seven in the learner, the race and the data objects that is proven: the original and the changed unit, side by side with the same inputs, have the same outputs and registers in every clock (k-induction, with the contract of `formal/race_contract.sv` for two of them, and for one that an edge is a change of the level).
  For four fields of a rule on their way through `proto_core` (`clocked`, `has_crc`, `crc_id`, `do_id`) it is the proof `late` in `formal/`: dictionary, race, data objects and bridge twice, with any of these fields of either lane a clock late in the second copy, and all that leaves the four units is the same in every clock. Only the length of a CRC in a report on a lane without bytes can differ, a wire between the units that nobody uses then. With two clocks it is not true any more (`late_2`).
  Of the three about the host link `h_prog_re` and `h_prog_q` are proven by `formal/same.py`, the next point; `h_pop` rests on the reason given there.
* **Do they really make no difference?** For most of the list the reason was all there was. `formal/same.py` (`make same`) proves 167 of the 174 changes in `EQUIVALENT`, in all twelve files. In ten of them it is the unit and the changed one side by side, the same inputs, and the rest of the chip sees the same of both for any number of clocks (k-induction). What a neighbour does not look at may differ, such as the byte of a FIFO that is empty, and so may the clock behind a reset, in which no thread runs.
  What it takes for granted of the neighbours is named in the file, each with the proof that has it. For each of the twelve files a change that does make a difference has to fail, on a way from the reset, at an output; for the host link there are six, for `proto_core.sv` two.
  **One reason was wrong,** of then 124: `sget` without `done`, above. The first version of `same.py` had called it the same, too, because it took over the reason as a condition: it compared that output only of a thread that runs. The second model was asked for a change that the tool would wrongly let pass, and named this one; the RTL in simulation agreed. The RTL of the chip was right.
  **The host link and the program store** came last, because there the two do differ where nobody looks. So it had to be said who looks, and when. Commands count with what belongs to them: the address in the clock of a write, the thread in that of a push. MISO counts in every clock but the two behind the last bit of a byte, when the next one is not there yet, and but for the two bytes that docs/HOST.md calls undefined.
  The word of a store is the same for both only if both have asked for the same address in the clock before. If not, the changed link gets any word, so a change that asks too late is not excused by an answer that was there anyway. What this takes from the core is proven there: after a reset all is 0, before the first `run` there is nothing to pop (`a_fresh`), and no thread takes the word behind a write (`a_behind`). From docs/HOST.md it takes that SCK does not rise in the clock in which CS# falls.
  **The wires between the units** are `proto_core.sv` and the top level, 17 changes. There the whole chip stands there twice, host link included, and what is compared are its pins in every clock, with any signals on the inputs, and `uo7` of `proto_core`, which a program can write and no pin shows. So nothing has to be taken for granted of a neighbour.
  Three things are said instead. Both chips have the same in their flip-flops and FIFOs before the first reset. Both run the same program, which is any one; that is allowed because it is proven as well that both stores get the same writes and the same addresses. And a store that is asked for the same address again gives the same word again, `a_read` in the proof `imem`.
  All registers are the same in every clock but for four things: `s3` and the time base in a reset and the clock behind it, the thread that the CRC hunter listens to while the hunter is off, and, if `h_prog_q` comes a clock late, the two bytes of `read program` that docs/HOST.md calls undefined, and the words of a thread that runs. In these the two chips do differ, by a clock.
  For the three controls the bytes of the host are given, because a way from the reset through the host link is too long for a search with free inputs. The program is still any one. And 32 changes of `proto_core.sv` that are not in the list were drawn by chance and put to the tool as well: 3 are refused before the proof. It called one of the others the same, `uo7` from another register. At the pins that is true, but the tests of the core notice it; since then `uo7` is compared, too, and it proves none of them the same.
  The other seven: four fields of a rule have the proof `late`, two are a check of a parameter, and `h_pop` a clock later. Of that one the reason said too much: the host gets the same bytes, but a thread that pushes into a full FIFO finds room a clock later, as if SCK had come a clock later.
  The numbers were put together from parts: most changes ran with the runner as it is, the last files with the same tests in another order, because single tests took longer than the 20 minutes that the runner allows, on a PC that was busy with other work, and it was stopped.
* **The simulator has to be Icarus 12.** The development version 14 that comes with the OSS CAD Suite adds wrongly in `proto_core`: with `ra` = 0 and `rb` = `00F8` the ALU gives `01F0`. `test_directed_all_wide_registers` notices it in clock 648, with no change to the RTL; version 12 passes. So `/usr/bin/iverilog` has to come before the suite in `PATH`.
  The one exception is `make timing` (and `make record`), which takes the version of the suite by itself: 12 reads over the checks of setup and hold times. What it simulates is the netlist, with cells in the place of that addition.
* One change at a time, of these kinds only. Logic that is missing altogether, or wrong in the same way in the model, is not found like this.

**What it found.** An early run missed ten changes in the reset of the SPI receiver: the bit counter, "a byte is complete", "the command is over" and others could have come out of a reset with another value.
Every test raised CS# after a reset, which clears them, too, but on a board nothing guarantees that. The RTL was right; nothing would have noticed if it had not been. `test_host_link` now resets
the chip in the middle of transactions, often in the few clocks after the last bit of a byte, and often leaves CS# low. And a reset synchroniser with one flip-flop less passed everything, because nothing is
metastable in a simulation; `test_reset_goes_through_two_flip_flops` now looks at the reset inside the chip.

In the signal units it found that nothing tested the limits of the decisions, and that nobody would have noticed a CRC hunter that is on after a reset: the bits received before the first command would have
counted as a frame. Both have a test now.

In the race it found twenty changes that the soak had not noticed. Eight make no difference, and two were in a condition that another one contains; it is no longer in the RTL. The other ten needed things that random reports do not bring: a
bad word in the very clock in which the lane would have won, both lanes at 15 points in the same clock with different proof, a lane with a single slot, a race that is begun by one thread while the other one writes something
else, a verdict of the learner that cannot be used, and one that comes while the last frame of a lane is still on the line. `test_race_corners` now makes each of them on purpose and fails if one has not happened.

**What running all of it again found.** Two faults in the tests, and none in the chip:

* **A hole.** The race takes a verdict of the learner only if `race.s` can receive by it, and a clock without a frame signal is of no use. That condition in `proto_core.sv` could name another mode, and no simulation noticed; the proof `core` has it. `test_race_corners` now lets the learner hear I2C, a clock without a frame, which has to be refused, and an RS-485 pair, which has to be taken, and fails if one of them has not happened.
* **Tests that read too fast.** Behind the last bit of an answer the SPI transmitter shifts in a 0, and a 1 there is listed as a change that nobody can see, because the next answer is in its place before the host looks. Three tests of whole programs did see it: they asked for the status at SCK = clk / 4, and docs/HOST.md promises answers up to clk / 6. So they took the first bit of each byte before it was there, and passed because it is a 0 in any case. The tests keep to the limit now, and the `Host` of the testbench refuses to read faster.

The programs, `make mutate`: 1,928 of 2,060 changes are noticed: 846 of the 915 in the five programs that came with J8, and 1,082 of 1,145 in the older ones, all run again with the tests of today. The other 132, mostly constants with some margin, are in `EQUIVALENT` of `tb/mutate_examples.py` with their reasons. A change that is listed there and noticed all the same is an error, too: three were, and would have hidden a hole later.

It also found a scenario of the race that had gone blind: frames whose end should look like a sync header did not, because the high level that ends them had not been counted. Without `mov isr, 0` in `race.s` everything still passed.
Now the scenario fails without it.

## The parser and the demo

`toolchain/do_parser.py` and `scripts/demo_cli.py` are what a reader tries first, so they were attacked like the RTL. The second reviewer (Gemini) named eight faults in them; six passed all tests of the parser, the race and the demo. Changing every operator and number of the parser found more. What could have been wrong unnoticed: most
flags of a frame, the count of damaged frames, a frame with an impossible `LEN` or slot whose CRC fits, a capture that is cut between `AA` and `55` behind other bytes, the lowest bit of the time, and in the demo everything about a verdict but its rate, and lost bytes. There is a test for each now.

* The demo judges a recorded race again and again, each time with one thing wrong in what the chip has said: a byte outside of the frames, a damaged frame, a loss, wrong data in one slot, a wrong rate or DO_ID in slot 7. It has to name just that. Unchanged, the same recording passes.
* The demo takes one frame apart, byte by byte, and calculates its CRC once more. These bytes have to be in what the chip has sent, not only in what the parser makes of it.
* **The demo had been tried with a handful of seeds.** With 24 others six ended with "SOMETHING IS WRONG". The chip had done what docs/ISA.md says: a wrong rule led for a moment, so every slot was tried once more before the learner was asked, and by then the unknown UART had said nearly all of its 500 bytes. It says 1,000 now. The check is
  the same, the last quarter of them has to arrive, which are 250 bytes now and not 125. These six, seed 1 and 17 new ones pass. Seed 104, with which none of the 500 had arrived, is in `tests/test_demo.py`.
  The list of the leads showed another fault: a slot that led again after its device had gone was not called a false lead, because it had a device once. Seed 105 has one, and the demo says so now.
* Of 131 changes of the parser 9 are left: the size of a read, how often the output is flushed, a default value, `frozen`, and a search that goes on two bytes behind an `AA 55` and not one, where no other `AA 55` can begin.

**The clock of the host.** The parser turns the 16 bits of TS into a time that goes on, by adding up the steps. So one frame that is a single microsecond older than the one in front of it costs 65 ms, for good. Nobody had looked at that: the only check of the times, in `hostile_race`, allowed three microseconds. The RTL was right. Now `order` proves it, `test_the_times_never_go_back` plays
lanes that win, lose and wait for the line at any time over several races and the overflow, every scenario with a race compares the clock of the parser with that of the chip, and so does the demo. The controls send a new leader in front of a lane that has lost, make a last frame one microsecond too old, and give a slot that has won the time of its first object.
Two of these checks were blind at first. The soak stood still as soon as an object had found no room, because its lanes then had nothing left to report. And the control of the proof passed with the wrong order, because it let one lane win in the clock in which the other one lost: then both have the same time, and there is no wrong order.

**Behind a silence** the steps are not enough: TS looks the same 65.5 ms later. With `--clock` the parser asks the clock of the host how often it has overflowed. `test_a_host_with_a_clock_is_right_behind_any_silence` sends nearly 1,000 frames with silences of up to a minute, a clock that is 50 ppm wrong and bytes that are up to 27 ms late, and every time is right; without the clock, or with bytes 60 ms late, some are not.
The demo looks at the age of every time that it gets, and has to refuse a recording whose times are all 40 µs too old.

**Three limits, from both sides.** On the RTL, `test_how_far_thread_1_may_fall_behind` lets thread 1 stand still for a while: with 15 bytes and owed words together nothing is lost, with 16 a byte is. `test_a_load_that_stops_in_the_middle` stops `rules.s` in any clock and looks for half a rule. Both compare all registers with the model in every clock. The proofs for any size, rule and baud rate are `lag`, `whole` and `age`.

**Three more.** `test_a_rule_that_is_read_while_it_is_replaced` lets one thread write a word in every clock and the other one read, at every distance: four reads in a row are always one rule, slower ones are sometimes not, and then `rule_d` tells, unless both rules have the same rate. All of this has to happen, or the test fails. `test_how_long_a_lane_that_has_lost_waits` looks for the worst moment on the
model and goes there on the RTL. `test_words_of_a_program_in_front_of_a_race` has the two sides of the mark on the last word. The proofs are `reread`, `held` and `taker`. The attack `hostile_load` does the first of them with `rules.s`, a host that gives up in the middle, and a reader that is as slow as the host lets it be; its controls are a rule that is written once, a slow reader that believes four words, and a dictionary that ignores a 0.

**And three behind them.** `test_a_frame_without_a_payload` pushes the good bytes of a leader out one after the other, before its first frame is fixed, and then takes the lead from it: both kinds of empty frames, and no others. Every race of `tb/board.py` looks at each frame for this now, also on the RTL, and two broken models are its controls. `test_a_verdict_while_its_slot_is_read` lets thread 1 read slot 7 slowly while
the learner fills it. `test_words_of_a_program_in_front_of_a_race` goes on behind a mark that is missing, also if the first object of the race is bad. The proofs are `told`, `agree` and `taker`.

**The beginning and the end of things.** `test_what_waits_for_the_win` begins a race with a bridge and sends at once: what fits before the rules lead arrives whole, and one byte more per object costs at least one of them, which is told. Then the same without a pause, in eight phases between the two threads; this test corrected a limit that had been written down too small.
`test_bits_too_many_at_the_ends_of_a_frame` lets a program check frames by each of the 16 CRC settings that a rule can have (four polynomials, two start values, sent as it is or inverted), with equal bits too many or too few in front and behind, and goes to 31, 127 and 254 of them and one less; the periods of the CRC-16 are counted in `tests/test_race.py`. And each race of `tb/board.py` looks at the order of its frames now (`out_of_turn`), on the RTL as well:
no frame stands in the middle of another lead. Six broken models are its controls, two of them behind a hostile line. One of these had to be replaced, because it stopped the lane, so that the attack failed for another reason than the one it was there for. The proofs are `early`, `dict` and `leads`.

**Behind a limit that was broken.** `test_three_frames_behind_a_burst` lets a signal be too fast for a while, and then just slow enough: the last frame that tells of a loss is the third one at most, and there are bursts that need all three. `test_thread_1_stands_still_for_once` does the same with the bridge: thread 1 takes nothing until bytes are lost, and then one word between any two bytes.
With objects of 1, 8 and 15 bytes nothing is lost any more, with 16 it is. `test_two_rules_and_one_frame` lets two rules race that differ only in the inversion of the data, the first value of the CRC or its inversion: the right one wins, in lane 1, but for the one length where nobody can tell, and then lane 0 wins with the wrong one. The proofs are `settle`, `again` and `apart`, and the demo compares such rules, too.
The attack `hostile_burst` goes all the way, with `race.s` and the parser behind `uo6`. Its controls are a byte that finds no room and is not told, one that is pushed out and not told, a ring that refuses the next object as well, and a signal twice as fast as the table allows.

**Two writers, a sender that misbehaves, and the wire.** `test_two_writers` lets thread 0 write words as often as in every clock while thread 1 replaces a rule in another slot and reads each word back: 30 times of 30 in each run the slot is empty or whole. Without reading back a rule is left half in some of the ten others, or the test fails. `test_whatever_thread_1_does` runs one race with a bridge five times out of a reset, with five programs in thread 1, and compares `uo6` clock by clock.
`test_a_disturbance_of_the_wire` tries all wrong data bits within 9 and within 10 bit times, at every place of frames of three lengths. The proofs are `checked`, `twin` and `damage`.

## From the pins to the three programs

`tests/test_e2e_pipeline.py` has no cocotb in it, and the model never stands in for the chip. Two checks of the demo ask the model what the words of a rule mean to a receiver, and the visualizer has the learner of the model. `tb/pipe.v` runs the files of `src/` in Icarus; a host loads the programs and the rules over SPI, devices talk on `ui0` to `ui3`, and the bytes come from `uo6`.

* **The demo judges the RTL.** The chip of `scripts/demo_cli.py` is replaced by one with the RTL behind it, and its `stream` runs as it is: eight rules, four devices, the last one by a rule that is in no slot. Every check of the demo has to pass. Its capture then goes through the command lines of `toolchain/do_parser.py` and `tools/protocol_visualizer.py`, which have to find the same frames, field by field, and in them the last quarter of what each device has said. This takes a little over a minute.
* **The learner and the dictionary of the RTL.** The other two parts of the demo, `learn` and `rules`, run on the RTL as well, with all their checks. Four signals that nobody has described: the chip has to say which pin is what, the line code and the length of a symbol within 1 %, and the visualizer has to find the same pins, pairs, mode and line code in the recording of `ui0` to `ui3`. Two more signals, a redundant pair and USB, are judged by `tb/signals.py`; three mistakes in the RTL that the second model had named for the first version, which passed them, are noticed there.
  Eight rules go in and come back, and the visualizer has to name from the words of the chip what had been asked for. Then a rule is replaced over SPI while the other thread reads its slot again and again: the old rule, an empty slot and the new rule, never half a rule. Four mistakes in the RTL have to be noticed, and each costs just its one answer: no pair is differential, no pin is a frame signal, no code is Manchester, and a slot that cannot be emptied, which shows half a rule.
  The first version of this test had a host that sent all 18 bytes before it read any. Thread 1 waited for room all that time and never saw the empty slot, so the right chip failed, and the control was noticed for the same wrong reason. The control names what has to be seen now.
* **The two orders to the learner that the demo never gives.** Four UARTs that have nothing to do with each other: without an order for the pins the chip measures the busiest one, with one the slowest, and the other three pins count as quiet. And a device that says too little and is silent then gets no answer until the host sends `LEARN_STOP`; then the pin and the length of a symbol are right within 1 %.
  A line that has said nothing at all is answered, too, as not credible. The visualizer finds the same in the recording with `--mask` and `--stop-cycle`. Four mistakes in the RTL have to be noticed, each as what it is: all pins are looked at, two of them always are, the order to stop is lost, and it throws the measurement away.
* **The visualizer reads the recording of the simulator**, a VCD of the pins. It has to find the same frames as the parser, and one framing error, which is right: `uo6` is 0 until the race begins, and a serial port takes that for a break.
* Each time in a short race has to lie, to the microsecond, in the time in which its device was talking.
* Four mistakes in the RTL have to arrive at the other end, each as what it is: a CRC without one term, a wrong bit in the ring, a clock that stands still, and frames that never say that they have more than one object.
* **A race with a bridge.** Thread 0 receives a UART and an SPI controller, and `bridge.s` in thread 1 sends by the rule of slot 3, a UART on a differential pair. What leaves on `uo3` to `uo0` is read by that rule, and it has to be what the devices have sent, in order; the frames on `uo6` go through the two command lines. Then thread 1 hangs instead, and `uo6` has to be the same, clock by clock, as `twin` says. The visualizer gets both sides from one recording and has to find the pair, its pins and its rate by itself. The control is a race that restarts thread 1 when its slot has failed.
* **A disturbed line.** In every second frame of a recorded `uo6` data bits are wrong, within 9 bit times and not in LEN. Both programs refuse just these frames and find all others. The control has one bit time more: that frame is taken, with a wrong DO_ID and SLOT, so behind `AA 55` it is the CRC that refuses the others. Start and stop bits are not disturbed.
* **A race that is stopped in the middle of a frame, and the next one.** The host stops both threads while a frame is on the line, and starts them again with the same rules and another device. docs/ISA.md, section 7, has to hold at the far end: the piece is refused once and nothing else is, all frames of the second race arrive and no byte in front of them, TS does not go back, and the payloads have no hole that no frame tells of. Both programs find the same frames, and the visualizer finds them in the recording of the pins as well. The serial port in this test is not told that the race has ended.
  Two mistakes in the RTL have to be noticed: a clock of the frames that begins again with each race, and a frame of the old race that goes on in the next one. The first version of the test let the second one pass, because it did not count the bytes between the races.
* **A device that is too fast for `uo6`, and then is not.** A UART sends 120 bytes without a pause, one in 8 bits of `uo6` at 3 Mbaud, and then 80 that are 28 bits apart. No byte comes twice, so each says which one it is. Behind each hole in the payloads there has to be a frame with bit 3, fixed after the loss (`told`); of the frames with a byte from behind the burst only the first three can have it, and behind them nothing is missing (`settle_8`).
  The two command lines have to show the same marks, and the demo has to read each of these frames by its own calculation of the CRC and find the end of the stream without a hole. Two mistakes in the RTL have to be noticed: a byte that finds no room and is not told of, and a loss that is told of for ever. The first version of the test let the first one pass, because it accepted a mark in a frame that had been fixed before the loss.
  With this signal a byte is never pushed out without another one that finds no room, so the test cannot tell whether bit 3 is set for the first reason alone. And its objects have one byte, so it says nothing about the rest of an object that is broken. The unit proofs have both.
* **A device with broken objects.** An SPI controller whose frame signal ends inside the last word of eight of its 34 objects, two pairs of them one behind the other. No byte comes twice and each object has time for a frame of its own, so docs/ISA.md says what every frame has to be: the test counts the points by its rules and works out the whole list, with the objects, the marks and the time of each frame.
  No byte of a broken object may leave the chip, bit 5 is in the next frame and in no other, and the second bad report of a pair costs the lead. The parser, the demo and the visualizer have to show the same marks, and the visualizer counts them. Five mistakes in the RTL have to be noticed, each as what it is: bytes that stay in the ring behind a bad report, a bad report that no frame tells of, a lead that no bad report ends, one that ends too early because a bad report takes all points, and a last frame with an old time.
  The last two and the order of the broken objects come from the second model, which was asked for bugs that the first version would pass. What the test still does not see: a bad report in the very clock in which a frame is fixed, a lane without the lead that has four bad reports, and a second lane that receives. The unit proofs `stream` and `race` are for these.
* **CRC-5 and CRC-15**, which the demo does not have. Four Manchester devices on one pin with one rate and one sync header that reads the same from both ends, so the race has nothing but the CRC to go by. Each slot has to lead once, in the order of the devices, and to send every message of its own from there on: the first frame has those that waited for the win, and then there is one for each.
  Two of the devices send as many bits as make whole bytes with their CRC, as a token of USB does. Such a CRC is not taken off, so the visualizer gets the payloads of the RTL and has to name the CRC, the one of 16 that fits. The two checks of the demo about the CRC of a rule get the words that the chip has given back. Five mistakes in the RTL have to be noticed: another polynomial of the CRC-15, another rest of an inverted CRC of either kind, and a CRC of either kind that is taken off as if it had 8 bits.
* **A CRC that nobody has told the chip.** A Manchester device ends its messages with a CRC, and the host knows all of its rule but this. First the rule has no CRC: the messages arrive with theirs in the payload, and the program, the part of `race.s` for Manchester with five instructions more, tells the CRC hunter of the chip where each of them begins and ends. Of 16 hypotheses one is left. The visualizer gets only the data objects of this race and has to name the same one. Then the host writes it into the rule, `race.s` races as it is, and the payloads are the messages without the CRC.
  Once the bits of thread 0 are for the hunter and the CRC is a CRC-16 that is sent inverted, once those of thread 1 and a CRC-8. docs/ISA.md says when each race is won, at the eighth message and at the second, and so what every frame has to be. Behind each frame the program also passes on what the hunter itself makes of it, and the best hypothesis, whether it is the only one, and the number of frames have to follow from the hypotheses that are left. Six mistakes in the RTL have to be noticed, each as what it is: the hunter never takes the bits of thread 1, another rest of an inverted CRC-16, bits in front of a frame that count, a hunter that does not say that one CRC is left, one that counts no frames, and a CRC-8 that is not taken off.
* **TS overflows, and then there is a long silence.** A UART talks while the 16 bits of TS begin again; the host stops the race, and 200 ms later an SPI controller talks in the next one. The time of every frame has to be the true one since the reset, inside the time in which its device was talking, and no older than `age` allows when SLOT begins.
  `do_parser.py --clock` gets the bytes in pieces that are up to 27 ms late and has to find these times, and the visualizer has to show them from its JSON lines. Without a clock both programs are right over the overflow and three times 65,536 µs short behind the silence; so is the visualizer with a recording of the pins, for it does not use the times of the recording. The whole demo has the overflow in its middle as well now.
  The simulator would need minutes for 65 ms, so an idle chip is put ahead by writing its counter of microseconds. One test compares that with a real wait of 20,017 clocks, clock by clock. Once, outside of the suite, the first race was run behind a real wait of 3,886,815 clocks: the same bytes in the same clocks. Two mistakes in the RTL have to be noticed, a counter that stops at its end and one of 15 bits; the short race behind a reset passes with both.
  What the test does not see: the counter between 10 and 60 ms, which is jumped over, and a time that is wrong by a microsecond or that of another object of the same device. The second model named four such changes of `do_stream.sv` (two of them pass only if an object comes in the right clock); with each of them the induction of `stream` fails. They were not searched for a way from the reset.
* **Words of more than a byte, and a dictionary that thread 1 writes.** Three SPI devices on the same pins with the same inversions: words of 16 bits, of 12 with the lowest bit first, and of 13. Clocked rules know no rate, so the race has only the length of the words to go by. `race.s` is for words of up to 8 bits, so the receiver here is its clocked part with a second `do` for each word.
  `rules.s` runs in thread 1, which so writes the rules and the speed of `uo6`, 1.5 Mbaud, and thread 0 reads the rules back. docs/ISA.md says what every frame has to be, with its marks and the span of its time, and the visualizer has to name the three rules from the words that thread 0 has read. The receivers also try to change their rule and the speed during the race, which the chip has to ignore.
  Eight mistakes in the RTL have to be noticed, each as what it is: a word of 16 bits has none, one of 13 has 12, a word that is not shifted down and one that is but must not be, two of the writes of thread 1, and two of the writes during a race. Four of them come from the second model, which was asked what the first version would pass: the 13 bits, the shift too many, and both writes during a race. A fifth, a speed of `uo6` of which only 5 bits arrive, is noticed as well since the speed has more; it has no control of its own.
  What the test does not see: both threads writing in the same clock (the proof `checked`), and a ring or a frame with 16 bytes (`stream` and `receiver`).
* **It is narrow.** The second model named 14 mistakes in the three units and the dictionary that this test would pass, and was asked for just that. One of them, the flag for more than one object, is the fourth control now. The others are for the proofs of the units: each of the 14 breaks one.

`drain`, which tells how long a lane that has lost is held, is the one net that is not a pin; the demo measures it.

## AI-assisted verification, and what is new in the architecture

**Who did what.** A person set the goals, owns the result and has to defend it. An AI coding agent (Claude) wrote most of the RTL, the model, the tests and the proofs from task descriptions. A second model from another vendor (Gemini, through the `agy`
command line) reviewed them without seeing the reasoning of the first. Neither of them decides what is true: that is left to the simulator in lockstep with the model, the solver, the devices written from the protocol specifications, and place and route.

**The problem with it.** A generated test looks right and passes, because that is what it was made for. If the same author writes the RTL, the model and the test, one misunderstanding can be in all three. Five habits are there against that:

| Habit | Why | Example of what it caught |
|---|---|---|
| Break the design on purpose, by a program and not by hand | A test that cannot fail says nothing, and an author picks the bugs that the test finds | The delay setting of the SRAM macros, which decides whether their timing holds in silicon, could be turned over and no test noticed |
| Ask the reviewer for *changes that would pass*, not for an opinion | Every answer can be tried, so a wrong one costs a minute and a right one is a hole | 14 changes named in one review: 13 did pass all proofs |
| Three descriptions with different sources: RTL, model, devices | An error has to be made twice in the same way | The bridge lost the first bits of a sync header |
| Say what was rejected, and why | About half of the findings of the first reviews were wrong | Three proposed changes of the RTL that were not needed |
| Fresh seeds after everything is green | Tolerances grow into the seeds that they were made with | The limit of 1.5 % for the learner had no reason but seeds that stayed below it |

The record of the reviews with their mistakes, those of the AI tools included, is section 6 of [ARCHITECTURE_WHITEPAPER.md](ARCHITECTURE_WHITEPAPER.md).

**What is new, as far as we know.** The nearest relative is the PIO of the RP2040 and RP2350: small state machines that run programs of pin operations. No search of the literature or of patents was made, so this list says how the chip differs from that, not that nobody has done it.

* **One instruction is one bit of a protocol.** Wait for an edge or the bit timer, drive two pins, shift, update a CRC, count and branch, in the same clock. Line codes (Manchester, NRZI, bit stuffing) and any CRC up to 32 bits are inside the shift.
* **The chip finds the protocol by itself.** The learner measures which pin is what, the symbol length and the line code. Two threads *race* on the same signal with different rules, and the one with the good words leads. The other one goes on as a second opinion, so a change of the protocol in the middle of the stream is noticed and followed without a host.
* **A circuit that tells which CRC it is.** The CRC hunter tests 16 hypotheses at once: four polynomials, each with two start values and sent as it is or inverted. It works for a program that asks it. The race does not, and no program in `examples/` does, so it is shown by tests and proofs of its own only.
* **Rules are data and pins have roles.** One receiver program serves every rule of the dictionary and every assignment of pins.
* **Objects cross between protocols whole or not at all.** The bridge takes an object back if the receiver calls it bad, so nothing crosses that has not been called good. What that is worth depends on the rule: with `race.s` it is the CRC for Manchester, if the rule has one, a whole number of words for a clocked link, and only the stop bit for a UART.
* **The proofs hold for any program.** The program store is replaced by one that returns any word in any clock, so what is proven about timing and lost bytes does not depend on the examples.

**J9 as an example.** The program stores became SRAM macros, and all tests passed. This is what they had not shown, and what did:

| Found | By |
|---|---|
| A write enable that also fires in reset would have passed every test, and a reset would have cost a program. `test_programs_survive_a_reset` fails with it now. It cannot show that the moment of the reset matters, too ([above](#with-the-delays-of-the-layout)) | the reviewer, asked for changes that would pass |
| The delay setting `A_DLY` of the macros could be 0. IHP's model prints an error and calls `$stop`, which a simulation without a terminal survives, so all tests passed. A test and a property ask for 1 now | generated changes of `proto_imem.sv` |
| One of the known faults for the proofs quoted a line that no longer existed, so it had stopped to break anything | a check that every fault still finds its place |
| 33 power stripes "shorted" by the macros: 16 bars of Metal4 in their abstract view (LEF) have no Metal4 behind them in the GDS. `scripts/sram_lef.py` checks that and takes them out, and the check of the grid stays on. In the finished layout only the power stripes cross these places | the power grid check after routing |
| Cells packed too closely, and vertical wires all on Metal2 | place and route |
| 4.7 ns too slow at 125 °C and 1.08 V, though every step before the detailed router had said that there was time left: the PDK has no wire values for these steps, and the defaults are half of the real ones | extraction, and a fit of its wires (`scripts/wire_rc.py`) |
| A setting of the clock tree that did nothing, with a comment that praised it | reading the critical path in the report, not the comment |
| 18 edges at the SRAM inputs slower than the timing tables go, up to 0.82 ns of 0.60, which an earlier version of this document listed as a limit of the chip. The smallest buffer of the library drove two macros over 0.4 mm of wire. The last repair of slow edges had brought all of them below 0.35 ns by its own estimate, but then cells are moved and the wires are routed again, and 20 were above the limit. With a margin of 70 % instead of 40 % in that repair no edge is too slow in the finished layout, for 0.009 mm² | asking which cell drives the pin, for every pin in the list of warnings |
| The repair of these edges alone left 0.02 ns of hold slack in the fast corner, where there had been 0.05. A chip that is too slow works with a slower clock, one that misses hold does not. The margin for hold is 0.1 ns now, and 0.07 are left | comparing all corners before and after, not only the number that was to become better |

No simulation could have shown the last six rows.

**The warnings of the layout run.** Zero errors is what the checks at the end say. The list of warnings has 2,179 lines as well, and each kind was followed to its reason:

| Warning | Lines | What is behind it |
|---|---:|---|
| `EST-0026`, missing route to a pin | 2,002 | It says nothing about how many there are: OpenROAD stops printing after 1,000 in each of two steps. The repairs behind the global router estimate wires of nets that they have just changed. After the extraction no net is annotated in part, and the 39 drivers without any wire have nothing to drive: `ena` and 38 loads that balance the clock tree |
| `DRT-0349`, `DRT-0418`: a LEF rule that the router skips, and 78 SRAM pins beside its grid | 170 | The router reaches these pins all the same. It ends with 0 violations, LVS finds every connection, and KLayout checks the finished layout with the rules of the foundry |
| `RSZ-0062`, not all setup violations repaired | 1 | That step asks for 0.2 ns more than necessary and ended with 0.19, by its own estimate of the wires. With extracted wires all paths are met, with at least 0.74 ns |
| `RSZ-0104`, `ena` has one pin | 1 | Tiny Tapeout's enable, which is always 1 for a chip that is selected; the RTL does not use it |
| From LibreLane's own checks | 5 | Two say that the rule checks of KLayout and Magic are off in this run; KLayout's is in the precheck. The others are `ena` again, no limit for the length of a wire, and no given places for the supply in the analysis of the voltage drop, which hides nearly all of it ([with places](#voltage-drop)) |

The checks for setup and hold stop the run if one of the three corners fails, not only the typical one, so a run in GitHub Actions that ends well has met 60 MHz at 1.08 V and 125 °C. Edges that are slower than the timing tables go stop it, too, by `MAX_SLEW_VIOLATION_CORNERS`; LibreLane only warns otherwise. This stop was tried on the layout before, with its 18 slow edges: it fails, and the layout of today passes.

**Do the numbers belong to the configuration?** The run behind them was continued from earlier ones: what has changed since begins behind the first global routing, and only the steps from there on were run again. The first steps of the earliest one did not know the wire values yet. So these steps were run again from the files of this repository: the same netlist, and the same place for each of the 25,479 cells behind the global placement. All later steps had today's settings anyway.

## What is not covered

* **A simulation with real delays shows only the paths that its tests use.** That all others are fast enough, too, says static timing analysis with extracted wires, in the three corners of the PDK and with a derate of 5 %. Both are calculations with the numbers of the PDK, not a measurement.
* **A reset while a thread runs can cost its program.** The SRAM is not made for an address that changes at any time ([above](#with-the-delays-of-the-layout)). Stop the threads first, or load them again.
* **In the fast corner the cells are at -40 °C and the SRAMs at -55 °C.** The PDK has no other library of the macro for 1.32 V. For setup that is as good as equal, with 10 ns left. For hold it is a little too kind: the SRAM wants its inputs held for
  longer the slower it is. The smallest hold slack at an SRAM is 0.13 ns in this corner. With the library of the macro for 25 °C and 1.20 V beside the same fast cells it would be -0.05 ns, 0.18 ns less at most, and that is too strict. The truth lies in between: if the whole
  difference came from the temperature, and evenly, these 15 degrees would cost 0.03 ns, and the smallest slack of the chip would stay the 0.07 ns between two flip-flops. That is an estimate. All these numbers are on top of 0.25 ns for the uncertainty of the clock.
* **The supply outside the tile.** Behind each clock edge the supply of the tile sinks by up to 0.14 V for a moment, and hold survives that ([above](#voltage-drop)). But the calculation holds the ends of the power stripes at their voltage. What the chip around the tile and its bond wires add is not known here. It would be much the same for all
  cells of the tile, and that does little: with 100 mV less at every buffer of the clock tree 0.060 ns of the 0.066 are left. How a buffer behaves below 1.32 V at -40 °C is continued from the libraries at 1.32 and 1.65 V, not taken from one.
* **14 outputs drive more inputs than the cell library recommends**, 9 to 12 instead of 8. LibreLane reports it and goes on. It is a rule of thumb for what these outputs have to charge, and that is checked by itself: no output has too much
  capacitance, and no edge is too slow. The delay of these nets is in the timing analysis.
* **Metastability** is not simulated. The two flip-flops of the synchroniser are there against it; inputs in the tests change at any phase, but a flip-flop always sees a clean 0 or 1.
* **Not everything is proven.** `make formal` covers every file of `src/`, for any program and any number of clocks, but of the learner it proves that its numbers are usable, not that they are right, and of the race that it keeps its rules, not that these find the right slot. Which properties there are, and what reviews found missing in them:
  ARCHITECTURE_WHITEPAPER.md, section 4.
* **No real devices.** The protocols are checked against models in Python, not against chips, transceivers or analysers.
* **CAN is not a conforming node.** It has no error frames and no error counters, so it does not leave the bus when it is the one who is wrong.
* **The race is not proved to be right, only likely.** Two sets of rules can fit the same words, and a UART has nothing but its stop bit. How often the wrong ones lead for a while was measured on random boards, not on recordings of real links.
* **No human second reviewer.** All of it has one author; a language model of another vendor has reviewed the signal units and the race (above), the proofs and the hostile tests, and has compared the documents with the sources, not the rest.
