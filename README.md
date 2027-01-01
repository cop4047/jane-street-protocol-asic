# A programmable serial protocol chip

An entry for the Jane Street ASIC Competition: Tiny Tapeout, IHP 130 nm CMOS5L, 8x4 tiles, 24 pins, 60 MHz.

Instead of one circuit per protocol, the chip has two small processors whose instructions are made of what serial protocols are made of: wait for an edge or for the
bit timer, drive two pins, shift a bit out, shift a bit in, update a CRC, count, branch, all in **one clock**. A protocol is a program of 11 to 64 instructions that a host
loads over SPI. For a signal that nobody has described, the chip measures it first: which pin is the clock, which pins are a pair, how long a bit is, which line code and which CRC.

If it is not known which of several protocols is on the wire, or if that changes while it runs, both processors race: each receives the same signal with other rules from a dictionary, the one whose words are
right leads, and what it receives leaves the chip as numbered, time-stamped data objects on one pin, without a host. Or one processor receives and the other one sends the same objects on by the rules of another protocol. These work today:

| Protocol | Limit found in simulation | Program |
|---|---|---|
| UART, both directions at once | 3 Mbaud with 3 % of clock error | `uart.s` |
| UART that is told no bit rate, and follows it when it changes | 6.6 Mbaud | `auto_uart.s` |
| What is on four unknown pins? | 15 Mbit/s | `learn.s` |
| Which of eight rules does it follow? UART, clocked link or Manchester bursts, also when it changes | 5 Mbaud, 5 MHz, 6 Mbit/s | `race.s`, `rules.s` |
| From any of these protocols to any other, both sides can change while it runs | in: the same; out: 12 Mbaud, 3.75 MHz, 3.3 Mbit/s | `bridge.s` |
| A relay that adds the time and a new CRC to passing frames | 4 MHz | `inline_stamp_relay.s` |
| SPI controller, modes 0–3 | 10 MHz | `spi_controller.s` |
| SPI target, modes 0–3 | 5 MHz | `spi_target.s` |
| I2C controller and target, clock stretching | 1 MHz | `i2c_controller.s`, `i2c_target.s` |
| 10BASE-T Ethernet frames, full duplex, with FCS and link pulses | 10 Mbit/s, edges up to 8 ns off | `ethernet.s` |
| USB low-speed packets, with stuffing, CRC5 and CRC16 | 1.5 Mbit/s, 3 % of clock error | `usb_ls.s` |
| CAN 2.0A and B, with arbitration and acknowledgement | 1 Mbit/s, 0.8 % of clock error | `can_bus.s` |
| JTAG controller and TAP | 4 MHz, 2.5 MHz | `jtag_tap.s` |
| PS/2 host for keyboard and mouse | 16.7 kHz | `ps2_host.s` |

All limits with their reasons: [docs/FIRMWARE.md](docs/FIRMWARE.md).

**What this is not:** there is no silicon. There is a finished layout that meets 60 MHz in static timing analysis; the speeds of the protocols come from simulation of
the RTL and contain no pads or boards. Ethernet, USB and CAN need their line driver, transformer, resistors or transceiver outside the chip, and the host does what lies above packets and frames.

## How it works

```
             ui[7:5]  +-----------------+    programs, run bits, bytes, status
  host SPI ---------->| proto_host_spi  |-------------+---------------------------+
  uo[7]    <----------|                 |             |                           |
                      +-----------------+             v                           v
                                             +------------------+        +------------------+
                                             | thread 0         | shared | thread 1         |
                                             | 64 x 32 program  | flags  | 64 x 32 program  |
                                             | FIFOs 8 in 8 out |<------>| FIFOs 8 in 8 out |
                                             | timer, CRC,      |        | timer, CRC,      |
                                             | shifters, codes  |        | shifters, codes  |
                                             +------------------+        +------------------+
                                                  ^     |                     ^     |
             ui[3:0]  +-----------------+         |     | sget, sput          |     |
             -------->| learner,        |---------+-----|---------------------+     |
                      | CRC hunter      |         |     |                     |     |
                      +-----------------+         |     |                     |     |
             ui, uio  +-----------------+         |     |                     |     |
  pins     ---------->| 2 flip-flops,   |---------+-----|---------------------+     |
                      | edge detector   |         |     |                     |     |
                      +-----------------+         |     |                     |     |
             ui[3:0]  +-----------------+  pins by role, new rules, restart   |     |
             -------->| 8 rules, race,  |---------+-----|---------------------+     |
  uo[6]    <----------| data objects    |<--------------+---------------------------+
   (during a race)    +-----------------+  good, bad, bytes                         |
                      +-----------------+         |                                 |
                      | thread_bridge   |<--------+  sput: words, whole objects     |
                      | 16 words        |---------------------------  sget  ------->|
                      +-----------------+                                           |
                                                        v                           v
  uo, uio  <----------------------------------- output flip-flops and enables, thread 0 wins
```

The loop of the UART transmitter in `examples/uart.s`, for example, is

```
stop:   wait tick | hi TX               ; the stop bit
        pull osr                        ; the next byte from the host
        mov x, 8
        tclr                            ; forget a tick that has passed while there was none
        wait tick | lo TX               ; the start bit
bit:    wait tick | out TX | djnz bit   ; eight data bits, one instruction
        jmp stop
```

| Decision | Why | Price |
|---|---|---|
| Two complete threads instead of one that switches | Half a bit of 10BASE-T is 3 clocks; what one thread does never moves an edge of the other | A second datapath, 0.038 mm² |
| The *next* address goes to the program store | A taken branch costs no clock | Condition, next address and store have to fit in one clock |
| A free-running timer with a fraction of 1/256 clock | Bit times do not depend on the code and do not drift | 25 flip-flops per thread |
| A second time base with a rational rate, *n*/*d* | A measured rate can be used without rounding, and an edge puts the phase right in one clock | 49 flip-flops per thread |
| Learner and CRC hunter beside the threads | They see all pins in every clock, while both threads work | 0.054 mm², with the learner's own time base |
| Two receivers race on the same signal | An answer after some words instead of after trying one rule at a time, and a second opinion that goes on behind the leader | While it lasts, both threads are busy |
| A lane gets other rules by a restart of its thread | One mechanism for everything a program could be waiting for, and nothing old is left | Its program reads its rules first, about 12 clocks |
| Rules name the role of each pin | One receiver of 63 instructions for every pin assignment | Rules, race and data objects together: 0.096 mm² |
| A FIFO between the threads in which an object crosses whole or not at all | Protocol in, other protocol out, without a host, and nothing leaves that was not found good | 0.016 mm² |
| Line codes and CRC inside `out` and `in` | Manchester, NRZI and bit stuffing are too fast for software at 60 MHz | 69 flip-flops per thread, besides an error flag and 6 bits of `cfg` |
| Program store in SRAM macros of the PDK, two of 64 × 16 per thread ([why these](docs/HOST.md#structure)) | It was more than half of the cell area as flip-flops, and is a sixth now | One port: the host cannot write to a running thread. The macros need a fixed place and power stripes of their own |

The instruction set is in [docs/ISA.md](docs/ISA.md), the host link, the pins and the structure of the RTL in [docs/HOST.md](docs/HOST.md).

## Does it fit?

`scripts/area_report.py` synthesises the chip with Yosys on IHP's `sg13cmos5l` cells and fails if a limit is exceeded. [synthesis, not placed: no clock tree, hold buffers or
wires]

| | Result | Limit |
|---|---:|---:|
| Cells | 18,459 | 22,000 |
| Flip-flops | 2,622 | exactly 2,622 |
| Latches | 0 | 0 |
| SRAM macros | 4 | exactly 4 |
| Area of cells and macros | 0.354 mm² | |
| Share of the 8x4 block, 1.225 mm² | 28.9 % | |
| Share of its placement rows, 1.208 mm² | 29.3 % | 34 % |
| Longest path, slow corner, without wires | 8.84 ns | 12.5 ns |
| The same with the clock-to-output and setup times of a program store | 14.34 ns | 16.7 ns |

* The size of the block and its rows is that of the template in
  [tt-support-tools](https://github.com/TinyTapeout/tt-support-tools/blob/199a5c0a961cfa33a6c7e1b92a4194939b6a84e7/tech/ihp-sg13cmos5l/tile_sizes.yaml).
* 34 % is where the placer would run out of room: it spreads the cells to a density of 40 %, because at 50 % the wires did not fit, and at this density it has room for 19 % more cells than there are, buffers included. That the wires of a chip of that size would fit is not shown.
* The number of flip-flops is calculated from the parameters, module by module, and has to be met exactly: a register that nobody meant to have, or one that was optimised away, fails the check.
* 12.5 ns is three quarters of the clock period. The path is the estimate of ABC, without setup and clock-to-output times. The last line adds those of the SRAM, 5.5 ns together, as if the longest path began and ended there.
* With flip-flops as program store it was 29,985 cells, 6,782 flip-flops and 0.627 mm².

| Module, synthesised on its own | Instances | Cells | Flip-flops | Area in mm² | Share |
|---|---:|---:|---:|---:|---:|
| `proto_thread` | 2 | 5,642 | 446 | 0.0761 | 21.4 % |
| `proto_imem`, program store, four SRAM macros | 2 | 2 | 0 | 0.0610 | 17.1 % |
| `rule_dict`, eight rules | 1 | 2,647 | 512 | 0.0528 | 14.8 % |
| `proto_learner` | 1 | 3,004 | 354 | 0.0426 | 12.0 % |
| `do_stream`, buffers and UART of the data objects | 1 | 1,638 | 422 | 0.0370 | 10.4 % |
| `proto_fifo` | 4 | 1,088 | 288 | 0.0234 | 6.6 % |
| `thread_bridge` | 1 | 712 | 182 | 0.0165 | 4.6 % |
| `proto_core`, pins, flags, signal registers | 1 | 1,140 | 112 | 0.0154 | 4.3 % |
| `proto_dpll`, rational time base | 3 | 816 | 51 | 0.0100 | 2.8 % |
| `crc_hunter` | 1 | 434 | 109 | 0.0083 | 2.3 % |
| `proto_race`, scores and watchdog | 1 | 444 | 51 | 0.0061 | 1.7 % |
| `proto_host_spi` | 1 | 313 | 61 | 0.0056 | 1.6 % |
| `proto_sync2`, `proto_rst_sync` | 1 each | 34 | 34 | 0.0017 | 0.4 % |

### Layout

LibreLane 3.1 with the settings of `src/config.json`, the same that `.github/workflows/gds.yaml` runs in GitHub Actions with Tiny Tapeout's action. The numbers are those of a run on a PC. GitHub Actions runs the same checks, and in [`cf528f2`](https://github.com/cop4047/jane-street-protocol-asic/actions/runs/53189837378) it has made the same layout: the same netlist, byte for byte, each cell, via and wire in the same place, and the same resistances and capacitances ([how that was compared](docs/VERIFICATION.md#with-the-delays-of-the-layout)):

| | Result |
|---|---:|
| Rule errors of the detailed router, antenna errors | 0, 0 |
| Tiny Tapeout's precheck, with the rule deck of the foundry in KLayout | passed, 0 errors |
| LVS (Netgen), illegal overlaps (Magic), power grid | 0 errors, 0, all shapes connected |
| Setup slack at 60 MHz with extracted wires: slow corner (1.08 V, 125 °C), typical, fast | 0.74 ns, 6.72 ns, 10.15 ns |
| Hold slack in the same corners, on top of 0.25 ns for the uncertainty of the clock ([the SRAMs in the fast corner](docs/VERIFICATION.md#what-is-not-covered)) | 0.54 ns, 0.23 ns, 0.07 ns |
| Area of cells and macros, with clock tree, repair and hold buffers | 0.507 mm², 42 % of the rows |
| Wires | 1.71 m on Metal2 to Metal4 |
| Time in GitHub Actions, twenty-one runs in a row from [`aec4c7c`](https://github.com/cop4047/jane-street-protocol-asic/actions/runs/53056182491) on, all passed, the last fifteen with the margins of today: [`b869c59`](https://github.com/cop4047/jane-street-protocol-asic/actions/runs/53091898599), [`6b90e53`](https://github.com/cop4047/jane-street-protocol-asic/actions/runs/53100188333), [`166978d`](https://github.com/cop4047/jane-street-protocol-asic/actions/runs/53102770645), [`d3fcc12`](https://github.com/cop4047/jane-street-protocol-asic/actions/runs/53105770684), [`fd016e4`](https://github.com/cop4047/jane-street-protocol-asic/actions/runs/53118335121), [`39345ad`](https://github.com/cop4047/jane-street-protocol-asic/actions/runs/53149866713), [`7c7f35b`](https://github.com/cop4047/jane-street-protocol-asic/actions/runs/53155924183), [`94e7d61`](https://github.com/cop4047/jane-street-protocol-asic/actions/runs/53159721792), [`f20088e`](https://github.com/cop4047/jane-street-protocol-asic/actions/runs/53163350346), [`e8a367d`](https://github.com/cop4047/jane-street-protocol-asic/actions/runs/53173006698), [`3f65c88`](https://github.com/cop4047/jane-street-protocol-asic/actions/runs/53175523162), [`055e8d0`](https://github.com/cop4047/jane-street-protocol-asic/actions/runs/53185517720), [`cf528f2`](https://github.com/cop4047/jane-street-protocol-asic/actions/runs/53189837378), [`dab06c3`](https://github.com/cop4047/jane-street-protocol-asic/actions/runs/53194660963), [`8cfda43`](https://github.com/cop4047/jane-street-protocol-asic/actions/runs/53199069485) | 27 to 44 min to the GDS, 6 to 10 min for the precheck, 3 to 5 min for the tests on the netlist |
| Pins with slower edges than their timing tables go, in all corners | 0; the slowest at an SRAM has 0.35 ns of 0.60 |
| Outputs with more inputs behind them than the cell library recommends; outputs with too much capacitance | 14; 0 |
| Power in the typical corner while both threads run, with every edge of a simulation counted ([each program](docs/VERIFICATION.md#power)) | 15.7 to 17.0 mW, 13.7 of them for the clock alone |
| Average voltage drop in the power stripes and rails, if each stripe got its current at one end only ([how](docs/VERIFICATION.md#voltage-drop)) | at most 9.5 mV of 1.2 V |

`python3 scripts/layout_report.py runs/wokwi/final/metrics.json` compares this table with a run. In GitHub Actions the job `netlist` does that for the layout made there, compares the places of the cells and the wires with `scripts/layout_hash.py`, and runs the tests of `make gates` on its netlist; the three results are annotations of the run. A second workflow, `.github/workflows/docs.yaml`, checks `info.yaml` and `docs/info.md` and builds the page of the datasheet from them.

What it took: the program stores as SRAM macros, cells less dense than they could be, vertical wires on Metal4, and the resistance and capacitance of real wires. The PDK gives none for the steps before routing, and with the defaults of its LEF
the tools took every wire for half as heavy as it is: no violation before the detailed router, 4.7 ns too slow behind it. `scripts/wire_rc.py` measures them on a routed layout.

The layout has 0.153 mm² more in it than the synthesis above. `scripts/layout_area.py` compares the two netlists by what the cells are for:

| mm² | Synthesis | Layout | Cells in the layout |
|---|---:|---:|---:|
| Logic | 0.165 | 0.182 | 16,296 |
| Flip-flops | 0.128 | 0.128 | 2,622 |
| SRAM macros | 0.061 | 0.061 | 4 |
| Buffers for long wires and many inputs | 0.000 | 0.065 | 6,103 |
| Hold buffers | 0.000 | 0.049 | 3,020 |
| Clock tree | 0.000 | 0.012 | 460 |
| Cells for a constant 1 or 0 | 0.000 | 0.009 | 1,207 |
| Antenna diodes | 0.000 | 0.001 | 172 |
| Sum | 0.354 | 0.507 | 29,884 |

Nearly three quarters of the difference are buffers, for wires and for hold. The logic is larger because LibreLane synthesises for speed (`DELAY 4`) and `area_report.py` does not. The cells for a constant are almost all at flip-flops that are not reset: the library has
none without a reset pin, so 1,198 of these pins are tied to 1.

## How do you know that it works?

The RTL is compared with a cycle-accurate model in Python, all registers in every clock. Device models check the protocols on the wires. And the tests are tested, by breaking the
chip on purpose:

| | Result |
|---|---:|
| Scenarios with devices on the pins, RTL and model in lockstep | 169 of 169 pass |
| Random boards inside the documented limits, on the model | 18,000 of 18,000 pass |
| Netlist, synthesised and again routed: loading, all programs and random SPI traffic through the pins | 37 of 37 tests pass on both |
| The routed one again with the delays of its wires and cells, in three corners; every setup and hold time is checked | 37 of 37 in each corner; none missed, except where pins enter the chip and while a reset begins |
| Automatic changes of the RTL, one at a time, that the tests notice | 2,494 of 2,534 |
| Changes that make no difference, each with a written reason | 40 of 2,534 |

The random boards have found two bugs in the programs that all directed tests had passed: a start bit of the UART that could be one clock short, and noise that the Ethernet receiver took for the start of
a frame.

What runs, what it can find and what it cannot: [docs/VERIFICATION.md](docs/VERIFICATION.md).

## Made with AI tools, and checked against them

A person set the goals and owns the result. An AI coding agent (Claude) wrote most of the RTL, tests and proofs, and a second model from another vendor (Gemini) reviewed them. Generated tests look right and pass, so what counts here is what can prove them wrong:
the RTL is broken on purpose at 2,500 places, the reviewer is asked for bugs that would *pass* and each is tried, and the device models follow the protocol specifications and not the chip.

What is new compared with programmable I/O such as the PIO of the RP2040: one instruction is one bit of a protocol, CRC and line code included; the chip finds out an unknown protocol by itself and lets two sets of rules race;
frames cross from one protocol to another whole or not at all; and the proofs about timing and lost bytes hold for any program, not only for the examples. That is a comparison, not a search of the literature.

Both at length, with what the tools got wrong: [docs/VERIFICATION.md](docs/VERIFICATION.md#ai-assisted-verification-and-what-is-new-in-the-architecture).

## Try it

Under Linux or WSL2, with Python 3, Icarus Verilog 12, Verilator 5, `cocotb` 2 and `pytest`:

```
python3 scripts/demo_cli.py                               # the learner, the eight rules and the data objects, on the golden model; Python alone is enough
python3 toolchain/asm.py examples/uart.s -D RATE=9600     # listing of a program
python3 -m pytest tests                                   # assembler, golden model, programs on the model
cd tb && make -j8                                         # lint and every RTL test
```

With Yosys, for the area and the gate-level tests:

```
scripts/fetch_cells.sh                                    # IHP's cell library, pinned and checked
python3 scripts/area_report.py
cd tb && make -j16 gates
make -j16 timing LAYOUT=.../runs/wokwi/final              # with the delays of a finished layout, and the OSS CAD Suite
make -j14 record LAYOUT=.../runs/wokwi/final              # the edges of every net, for the power and the voltage drop: scripts/power.tcl, scripts/ir_drop.tcl
```

| Directory | Content |
|---|---|
| `src/` | the RTL; the top level is `tt_um_cop4047_proto_emu.v` |
| `examples/` | the protocol programs |
| `toolchain/`, `model/` | assembler, cycle-accurate golden model |
| `formal/` | proofs, bound to the RTL: `python3 formal/run.py` |
| `tb/`, `tests/` | cocotb testbenches and device models, tests of the Python code |
| `scripts/` | the demo, synthesis, area check, cell library, numbers from a finished layout |
| `docs/` | instruction set, host link, programs, verification; [SUBMISSION_GUIDE.md](docs/SUBMISSION_GUIDE.md): what is shown, how to check it, what is missing |
