# A programmable serial protocol chip

An entry for the Jane Street ASIC Competition: Tiny Tapeout, IHP 130 nm CMOS5L, 8x4 tiles, 24 pins, 60 MHz.

Instead of one circuit per protocol, the chip has two small processors whose instructions are made of what serial protocols are made of: wait for an edge or for the
bit timer, drive two pins, shift a bit out, shift a bit in, update a CRC, count, branch, all in **one clock**. A protocol is a program of 11 to 61 instructions that a host
loads over SPI. For a signal that nobody has described, the chip measures it first: which pin is the clock, which pins are a pair, how long a bit is, which line code and which CRC. These work today:

| Protocol | Limit found in simulation | Program |
|---|---|---|
| UART, both directions at once | 3 Mbaud with 3 % of clock error | `uart.s` |
| UART that is told no bit rate, and follows it when it changes | 6.6 Mbaud | `auto_uart.s` |
| What is on four unknown pins? | 15 Mbit/s | `learn.s` |
| SPI controller, modes 0–3 | 10 MHz | `spi_controller.s` |
| SPI target, modes 0–3 | 5 MHz | `spi_target.s` |
| I2C controller and target, clock stretching | 1 MHz | `i2c_controller.s`, `i2c_target.s` |
| 10BASE-T Ethernet frames, full duplex, with FCS and link pulses | 10 Mbit/s, edges up to 8 ns off | `ethernet.s` |
| USB low-speed packets, with stuffing, CRC5 and CRC16 | 1.5 Mbit/s, 3 % of clock error | `usb_ls.s` |

All limits with their reasons: [docs/FIRMWARE.md](docs/FIRMWARE.md).

**What this is not:** there is no silicon, and no layout yet. Areas are synthesis results on the real cells of the process, before placement; speeds come from simulation of
the RTL and contain no pads or boards. Ethernet and USB need their line driver, transformer or resistors outside the chip, and the host does what lies above packets and frames.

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
                      | edge detector   |               v                           v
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
| Learner and CRC hunter beside the threads | They see all pins in every clock, while both threads work | 0.06 mm² |
| Line codes and CRC inside `out` and `in` | Manchester, NRZI and bit stuffing are too fast for software at 60 MHz | 69 flip-flops per thread |
| Program store in flip-flops | Ordinary timing analysis and gate-level simulation | Two thirds of the cell area |

The instruction set is in [docs/ISA.md](docs/ISA.md), the host link, the pins and the structure of the RTL in [docs/HOST.md](docs/HOST.md).

## Does it fit?

`scripts/area_report.py` synthesises the chip with Yosys on IHP's `sg13cmos5l` cells and fails if a limit is exceeded. [synthesis, not placed: no clock tree, hold buffers or
wires]

| | Result | Limit |
|---|---:|---:|
| Cells | 23,884 | 26,000 |
| Flip-flops | 5,615 | exactly 5,615 |
| Latches | 0 | 0 |
| Cell area | 0.514 mm² | |
| Share of the 8x4 block, 1.225 mm² | 41.9 % | |
| Share of its placement rows, 1.208 mm² | 42.5 % | 60 % |
| Longest path, slow corner, without wires | 9.82 ns | 12.5 ns |

* The size of the block and its rows is that of the template in
  [tt-support-tools](https://github.com/TinyTapeout/tt-support-tools/blob/199a5c0a961cfa33a6c7e1b92a4194939b6a84e7/tech/ihp-sg13cmos5l/tile_sizes.yaml).
* The number of flip-flops is calculated from the parameters, module by module, and has to be met exactly: a register that nobody meant to have, or one that was optimised away, fails the check.
* 12.5 ns is three quarters of the clock period. The path is the estimate of ABC, without setup and clock-to-output times. Only place and route can say that the chip runs at 60 MHz.

| Module, synthesised on its own | Instances | Cells | Flip-flops | Area in mm² | Share |
|---|---:|---:|---:|---:|---:|
| `proto_imem`, program store | 2 | 11,502 | 4,160 | 0.3349 | 65.1 % |
| `proto_thread` | 2 | 5,608 | 446 | 0.0754 | 14.7 % |
| `proto_learner` | 1 | 3,019 | 354 | 0.0425 | 8.3 % |
| `proto_fifo` | 4 | 1,088 | 288 | 0.0234 | 4.5 % |
| `proto_core`, pins, flags, signal registers | 1 | 827 | 112 | 0.0124 | 2.4 % |
| `proto_dpll`, rational time base | 3 | 816 | 51 | 0.0100 | 1.9 % |
| `crc_hunter` | 1 | 431 | 109 | 0.0083 | 1.6 % |
| `proto_host_spi` | 1 | 314 | 61 | 0.0057 | 1.1 % |
| `proto_sync2`, `proto_rst_sync` | 1 each | 34 | 34 | 0.0017 | 0.3 % |

## How do you know that it works?

The RTL is compared with a cycle-accurate model in Python, all registers in every clock. Device models check the protocols on the wires. And the tests are tested, by breaking the
chip on purpose:

| | Result |
|---|---:|
| Scenarios with devices on the pins, RTL and model in lockstep | 113 of 113 pass |
| Random boards inside the documented limits, on the model | 18,000 of 18,000 pass |
| Synthesised netlist: loading, all programs and random SPI traffic through the pins | 29 of 29 tests pass |
| Automatic changes of the RTL, one at a time, that the tests notice | 1,541 of 1,568 |
| Changes that make no difference, each with a written reason | 27 of 1,568 |

The random boards have found two bugs in the programs that all directed tests had passed: a start bit of the UART that could be one clock short, and noise that the Ethernet receiver took for the start of
a frame.

What runs, what it can find and what it cannot: [docs/VERIFICATION.md](docs/VERIFICATION.md).

## Try it

Under Linux or WSL2, with Python 3, Icarus Verilog 12, Verilator 5, `cocotb` 2 and `pytest`:

```
python3 toolchain/asm.py examples/uart.s -D RATE=9600     # listing of a program
python3 -m pytest tests                                   # assembler, golden model, programs on the model
cd tb && make -j8                                         # lint and every RTL test
```

With Yosys, for the area and the gate-level tests:

```
scripts/fetch_cells.sh                                    # IHP's cell library, pinned and checked
python3 scripts/area_report.py
cd tb && make -j16 gates
```

| Directory | Content |
|---|---|
| `src/` | the RTL; the top level is `tt_um_cop4047_proto_emu.v` |
| `examples/` | the protocol programs |
| `toolchain/`, `model/` | assembler, cycle-accurate golden model |
| `formal/` | proofs, bound to the RTL: `python3 formal/run.py` |
| `tb/`, `tests/` | cocotb testbenches and device models, tests of the Python code |
| `scripts/` | synthesis, area check, cell library |
| `docs/` | instruction set, host link, programs, verification |
