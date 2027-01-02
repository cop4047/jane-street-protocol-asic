# Submission guide

For the [protocol emulator ASIC competition](https://blog.janestreet.com/protocol-emulator-asic-competition/) of Jane Street. What the entry shows, how to check it, and what is still missing before it can be handed in.
The rules quoted here were read on that page on January 1, 2027. It can change; it counts, not this file.

**State: not ready to submit.** The design, the toolchain, the tests and the write-up are there. The repository is public, but a licence is missing: see [Before the deadline](#before-the-deadline).

## In one minute

A chip for pins, not for protocols: two small processors whose instructions are made of what serial protocols are made of, and three things that a microcontroller with bit-banging does not have.

| | What is new | Where |
|---|---|---|
| **It learns** | Nobody tells it what is on four pins. It finds clock, data, frame signal and pairs, the length of a symbol and the line code. Another circuit finds which CRC the frames end with, for a program that asks it; none of the programs here does | `proto_learner`, `crc_hunter`; docs/ISA.md, section 6 |
| **It holds eight rules** | A rule is data, 8 bytes: rate, role of each pin, words, line code, sync header, CRC. Two receivers race on the same signal with different rules, and the one whose words are right leads. If the protocol changes, the watchdog lets go and the race finds the next rule, without a host | `rule_dict`, `proto_race`; section 7 |
| **It reports by itself** | What it receives leaves on one pin as binary data objects with number, time and CRC, and says when something was lost | `do_stream`; section 7 |

With the bridge between the two threads the same objects go out again in another protocol (`thread_bridge`, section 8, `examples/bridge.s`). A rule that makes no sense cannot stop the sending side: that was a bug until an attack found it, docs/VERIFICATION.md.

## Try it: a minute or two, no hardware

Python 3 is enough, without a package.

```
python3 scripts/demo_cli.py                    # all three parts, at the same time in three processes
python3 scripts/demo_cli.py learn              # the learner alone
python3 scripts/demo_cli.py rules              # the dictionary: written by a program, read back by another, and replaced while it is read
python3 scripts/demo_cli.py stream --capture uo6.bin
python3 toolchain/do_parser.py uo6.bin         # the same bytes, read by the parser that a host would use
python3 scripts/demo_cli.py --seed 7 --json    # other pins, rates and data, for a script
```

**What runs here is the golden model, not the RTL and not a chip.** It executes the programs of `examples/`, assembled by `toolchain/asm.py`. The RTL is compared with this model in every clock by the tests below; that is what connects the demo with the chip. Each answer is compared with what the
devices have sent, and the exit code is 1 if one is wrong.

### 1. The learner

With seed 1, one of the four signals:

```
SPI-like link
    on the wire   ui0=clock ui2=frame ui3=data       clocked      levels       29.639 clocks per symbol
    the chip says ui0=clock ui2=frame ui3=data       clocked      levels       29.625 clocks per symbol (-0.05 %), after 108 us    right
```

The first line is what the device does, the second one what `examples/learn.s` has pushed to the host: eight bytes. No rate, pin or protocol was given to it.

### 2. The dictionary

```
slot 2  DO 0x12  08aa 12bd 8820 1fd5  single       manchester 2.556 Mbit/s    8 bits lsb  crc16+ones+inv  ui2=data
...
slot 7  DO 0x77  0000 7700 0000 0000  empty: the learner puts its verdict here
slot 2  crc16+ones+inv: a byte 00 or ff too many at an end of a frame is always noticed; as the proof says
slot 2  and the seven rules that differ from it only in the inversion of the data, +ones or +inv: a frame that is good by one of them is never good by the other, but for frames of 4 bytes, if all three differ; as the proof says
slot 4  crc8: a byte 00 or ff too many at an end of a frame is not noticed if it is 00 in front or 00 behind; as the proof says
slot 4  and the seven rules that differ from it only in the inversion of the data, +ones or +inv: a frame that is good by one of them is never good by the other, but for frames of 2 bytes, if all three differ; as the proof says
Then slot 5 gets another rate while thread 1 reads it 76 times: 17 x old, 2 x empty, 57 x new; half a rule never, that is proven
```

`toolchain/rules.py` makes the bytes of a rule, `examples/rules.s` puts them into the slot, and a second program reads the four words back. The lines about a CRC are advice for whoever writes a rule: one that begins with zeros cannot see a `00` too many, and that is true of every such CRC (docs/FIRMWARE.md, "Which CRC a rule should have"). Whoever does not know a CRC exactly can let several rules race, and the lines about the seven others say when that works: always, but for one length of a frame, and then no race can tell them apart (`apart`, "If nobody knows which CRC it is"). For a slot that is in use there is `rules.py --replace`: wherever the load stops, nobody sees half a rule (`whole`, and `reread` for a program that reads it word by word; docs/HOST.md, "Replace a rule"). The last line shows it: thread 0 takes the new rule from the host while thread 1 reads the slot.

### 3. The race and the data objects

Four devices follow each other on the same pins: a UART, a clocked link, Manchester bursts, and a UART whose rate is in no slot. From here on no host takes part.

```
      1087 us  DO 0x10  slot 0  lane 0  clocked      [ 0]  lost_lead
      1187 us  DO 0x12  slot 2  lane 0  single       [12] 07 60 9f 92 d2 3f cb 59 7b ba db 61 won merged
...
UART, 2.146 Mbit/s               slot 1 leads: the last 60 of 60 bytes are right, 0 went by while it searched
                                 a byte every 45 bits of uo6 or more: 26 are proven to be enough
clocked link, SCK 3.06 MHz       slot 0 leads: the last 140 of 160 bytes are right, 20 went by while it searched
                                 a byte every 25 bits of uo6 or more: 26 are proven to be enough, so it needs its pauses
Manchester, 2.556 Mbit/s         slot 2 leads: the last 174 of 180 bytes are right, 6 went by while it searched
                                 a byte every 30 bits of uo6 or more: 26 are proven to be enough
unknown UART, 1.638 Mbit/s       slot 7 leads: the last 832 of 1000 bytes are right, 168 went by while it searched
                                 a byte every 60 bits of uo6 or more: 26 are proven to be enough
slot 7 now says 1ee9 77d8 8020 0000: 36.634 clocks per bit, the device has 36.633 (+0.00 %)
```

Then it takes one frame apart, from the bytes that the line has carried:

```
One of these frames on the wire, 17 bytes, each with a start and a stop bit:
    sync     aa 55                                           the same for every frame
    DO_ID    11                                              the number of the data object, from the rule
    SLOT     01                                              the rule that has won
    FLAGS    15                                              00010101: 0 won, 1 lost the lead, 2 lane, 3 bytes lost, 4 merged, 5 errors, 7:6 mode
    TS       40 00                                           64 us, low byte first
    LEN      08                                              bytes of payload, at most 16
    payload  4e 0b c0 54 47 4a 53 2a                         what the device has said
    CRC-8    aa                                              0x07 over DO_ID to payload; calculated here: aa
Their times never go back: from 64 to 8466 us, the longest step 997 us
When SLOT begins, TS is 3 to 14 us old; never more than 35 at this speed, that is proven
3 frames have no payload, and each one says why: 3 x the last one of a lead, 0 x all lost; there is no other reason, that is proven
4 leads, one behind the other: each begins with bit 0, 3 have ended with bit 1, and the last one goes on; frames of two leads never mix, that is proven
3 times a lane has lost the lead, and its last frame was out after 9 us at most; never more than 31 at this speed, or 54 if the other lane waited already, that is proven
566 frames, 6302 bytes on the line, 1208 of them payload; 0 frames say that bytes were lost
```

The demo calculates this CRC itself, not with the parser, and fails if it differs. It also fails if a time goes back: `TS` has 16 bits, a host adds up the steps, and one microsecond back would be 65 ms ahead. That it never does is proven, too (`order`), as is that a host can open something with bit 0 and close it with bit 1 (`leads`), and so is how old a time can be when it leaves (`age`). With that a host with a clock of its own is right behind a silence of any length as well: `do_parser.py --clock`.

A frame on `uo6` is `AA 55 | DO_ID | SLOT | FLAGS | TS16 | LEN | payload | CRC-8`, 8N1. The payload is 0 to 16 bytes, so a reader should refuse a larger `LEN` at once. Once a slot leads, a good byte waits at most 700 bits for its place on this line, 0.23 ms at 3 Mbaud, or a frame says that bytes were lost: that is proven, docs/ARCHITECTURE_WHITEPAPER.md, section 4.3.

**What the demo does not hide**

* The search costs bytes. They are counted in the lines above. Behind the first frame of a lead none are lost for lack of space, and the demo fails if one is. The second line of each device says how much room it leaves on `uo6`, and how much is proven to be enough for any signal (docs/FIRMWARE.md, "How fast `uo6` has to be"). Where it leaves less, that nothing is lost is an observation and no proof.
* If a device is faster than that only for a while, bytes are lost, and the next three frames at most say so; behind them nothing is missing again (`settle`). The demo has no such device; `tb/adversary.py`, `hostile_burst`, has.
* A wrong rule can lead for a while. Two UARTs differ in nothing but their stop bits. The demo lists such leads if they happen: "led for a while, though no device follows it", or the kind `false lead` with `--json`. One in front of the unknown UART is expensive: every slot is tried once more before the learner is asked, and with 24 seeds 309 to 607 of its 1,000 bytes went by, and 159 to 269 without such a lead. `--seed 104` shows one, `--seed 105` one of a rule whose device has gone.
* The signals that the learner measures have no pauses inside the data other than whole bits. Pauses that are not whole bits make the measured rate up to 5 % wrong, and it takes longer or does not settle: docs/ARCHITECTURE_WHITEPAPER.md, section 5.4, 5.
* All limits of the programs, with reasons: docs/FIRMWARE.md.

## What is asked for, and where it is

| The page asks for | Here | State |
|---|---|---|
| Public repository, open source | [cop4047/jane-street-protocol-asic](https://github.com/cop4047/jane-street-protocol-asic) opened without a login on January 1, 2027 | **open**: no `LICENSE` file |
| RTL | `src/`, 15 files, SystemVerilog, and a black box for the SRAM macro | there |
| Tests, if possible with open tools | `tb/` (cocotb, Icarus Verilog), `tests/` (pytest), `formal/` (SymbiYosys) | there |
| Passing GDS and precheck of the Tiny Tapeout flow | `.github/workflows/gds.yaml`; README.md, "Layout", links the run | passed thirty-three times in a row, the last time for `6a38e92`, below |
| Architecture and instruction set | docs/ISA.md, docs/HOST.md, docs/ARCHITECTURE_WHITEPAPER.md | there |
| Assembler or toolchain, example programs | `toolchain/`, `examples/`, 16 programs | there |
| Write-up of the verification | docs/VERIFICATION.md, docs/ARCHITECTURE_WHITEPAPER.md, sections 4 to 7 | there |
| How AI tools were used | docs/ARCHITECTURE_WHITEPAPER.md, section 6 | there |
| External parts that the design needs | docs/FIRMWARE.md; README.md, "What this is not" | there |
| 8x4 tiles in `info.yaml` | `tiles: "8x4"` | there |
| Gate-level simulation, recommended | `make gates`, unit delays; README.md: 39 of 39 tests on the synthesised netlist and on the routed one | there |
| Demo, optional | `scripts/demo_cli.py` | there |

The page names flexibility as the main criterion: can the chip be programmed for protocols it was not designed for? The shortest evidence is `examples/`: CAN, JTAG and PS/2 were added as programs. It also favours designs that make the most of the area, and weighs the write-up heavily. For the area: README.md, "Layout", with what the standard cells and the SRAM macros take and what is left. For the write-up: it says what is *not* shown, too.

## Check the evidence

Under Linux or WSL2. Tools: README.md, "Try it"; for the proofs the OSS CAD Suite, on the PATH or in `$OSS_CAD_SUITE`.

| Question | Command | What a pass means |
|---|---|---|
| Do assembler, model, programs and demo work? | `python3 -m pytest tests` | on the model alone, and `tests/test_e2e_pipeline.py` on the RTL: what it does on `uo6` and what it tells its host, read by the parser, the demo and the visualizer |
| Is the RTL the model? | `cd tb && make -j8` | lint, and every RTL test: all registers, in every clock |
| Does it survive what no limit promises? | `cd tb && make -j8 adversarial` | fifteen kinds of attack, among them a hostile race, a hostile bridge, a host that stops and starts at bad moments, slots for the sending side that make no sense, rules that are replaced while a program reads them or by both threads at once, a device that is too fast for a while, and a dictionary full of rules that nobody has checked |
| Is it proven? | `python3 formal/run.py` | k-induction, any number of clocks, any program; under the assumptions listed in the paper, section 4 |
| What do the three units promise, in short? | `python3 formal/run.py order age held receiver told leads resync enough_8 settle_8 taker pace pace_16 lag lag_16 again again_16 early early_17 dict apart apart_all whole whole_once whole_lost reread reread_four reread_slow checked checked_blind twin twin_full late late_2 damage damage_10 agree` | the far ends: what a host reads on `uo6`, in the order of time and how old, where something is missing, that its serial port finds back into step, how far apart bytes have to come so that none is lost, and how soon that is so again behind a burst; what thread 1 collects from the bridge, how fast it has to be, how far it may fall behind and what it costs if it was too slow; that nobody sees half a rule, neither the race nor a program that reads it word by word; how long a lane that has lost the lead waits, when a frame may be empty, and that the frames of two leads never mix; how large the first objects of a device may be if none is to be missing behind the bridge; what a rule means to a receiver and a sender, which damage its CRC always finds and how much gets past it, and which two rules one frame cannot tell apart; how two threads can both write rules, that the side that sends cannot disturb the one that receives, and which disturbance of `uo6` is always noticed; and that four fields of a rule may come a clock late, but not two |
| Would the proofs notice a mistake? | `python3 formal/run.py --faults` | 334 mistakes with a name, each has to break its proof; the proofs have to pass without them first |
| Would the proofs notice a wrong wire? | `python3 formal/run.py --mutate core chip learner -k "port u_"` | every port of every instance, tied to 0 and to 1; six get through, all on two wires that nothing in the chip reads: the run bits at the top level, and the accumulators, which only the tests look at. |
| Would the tests? | `cd tb && make mutate-rtl` | one operator, one condition, one name, one lane or one wire at a time, or a wire that is a clock late; hours. `-k left-out`, `-k late` and the like select a kind |
| And the changes that no test notices? | `cd tb && make same` | 167 of 174 are proven to make no difference; four others have a proof of their own, and for three there is a reason in words |
| Does it fit? | `scripts/fetch_cells.sh`, then `python3 scripts/area_report.py` | cells before placement |

What none of these can show is in docs/ARCHITECTURE_WHITEPAPER.md, section 7, and docs/VERIFICATION.md, "What is not covered". Above all: **no silicon, no real device on the pins**, and that the race finds the right rule is measured, not proven.

## On the board

No chip exists, so nobody has done this. It follows from docs/HOST.md.

1. Select the design, set the clock to 60 MHz, release the reset. A design that is deselected loses power and with it its programs and rules.
2. SPI mode 0 on `ui5` (SCK), `ui6` (MOSI), `ui7` (CS#), `uo7` (MISO); up to clk / 4 to the chip and clk / 6 from it.
3. Send `60`: the answer repeats `50 45 04 63`. If not, stop here.
4. Load `examples/rules.s`, start thread 0 (`50 01`), push the nine bytes that `toolchain/rules.py` prints for each rule, the slot and its four words. Wait until the FIFO to it is empty and a few clocks more, because the last word is written behind the last byte, then stop it (`50 00`).
5. Load both threads of `examples/race.s`, start them in the same clock (`50 03`), connect the signal to `ui0` to `ui3` and a serial port at the rate given to `rules.s` to `uo6`.
6. `python3 toolchain/do_parser.py` reads what that port has recorded.

Until the race begins, and again when it has ended, `uo6` is low: it is an output of the programs then, and these do not set it. A serial port may report a break or bytes without a stop bit. The parser skips what belongs to no frame, and counts it.

## Before the deadline

**January 18, 2027, 11:59 p.m. AoE.** The page says that the submission form came by email to those who signed up, and gives asic-competition@janestreet.com for those who have none.

The first two are done and have to pass again after every change in `src/`:

1. **GDS.** README.md, "Layout", names thirty-three runs in a row in which the job `gds` has passed, in 27 to 44 minutes, the last one for commit `6a38e92`. A run of the same flow on a PC has 0.74 ns left at 60 MHz in the slow corner. Look at the run of the commit that is sent in: it has to pass, too.
2. **Precheck.** The same runs, 6 to 10 minutes. The [template](https://github.com/TinyTapeout/ttihp-verilog-template/blob/main/.github/workflows/gds.yaml) also has `gl_test` and `viewer`, and uses the release `ttihp27a` of the action, where `gds.yaml` here has `main`.
   `gl_test` expects a `test/` directory like that of the template; the tests here are in `tb/`, so it needs an adapter.
3. **`docs/info.md`.** The data sheet is there. `.github/workflows/docs.yaml` checks it and `info.yaml` after each push to `main`, as in the template. Look at that run, too, before sending the form.
4. **`LICENSE`.** The owner has to choose one. Without it the repository is not open source, public or not.
5. **`info.yaml`.** `discord` is empty; it is optional.
6. **One set of numbers.** After the last change of the RTL: tests, proofs, faults, area, gate level, and the tables in README.md and docs/ from that run.
7. Read the page again, open the repository without being logged in, send the form.

Before each push: no `.env`, no keys, no logs and no build outputs. `git status --ignored` shows what is left out.
