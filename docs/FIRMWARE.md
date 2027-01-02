# Protocol programs

Each program is one source file in `examples/`; pins, rates and modes are `.equ` constants at its top, which `asm.py -D NAME=value` replaces. The comment at the top
of each file says which bytes the host exchanges with it.

| File | Thread | Instructions | Pins | What it does |
|---|---:|---:|---|---|
| `uart.s` | 0 and 1 | 11 + 12 | TX `uo0`, RX `ui0` | 8N1 in both directions at once |
| `auto_uart.s` | 0 and 1 | 19 + 28 | TX `uo0`, RX `ui0` | the same without a bit rate: it measures the one of the other side and follows it when it changes |
| `learn.s` | 0 | 19 | `ui0`–`ui3`, listens only | tells the host what is on the pins: clock, data and frame, pairs, symbol length, line code (docs/ISA.md, section 6) |
| `rules.s` | 0 | 22 | none | fills the rule dictionary with what the host sends (docs/ISA.md, section 7), and sets the speed of `uo6` |
| `race.s` | 0 and 1 | 63, the same for both | `ui0`–`ui3` listens only, data objects on `uo6` | finds out which of eight rules a UART, a clocked link or Manchester bursts follow, and follows them when they change |
| `bridge.s` | 1, with `race.s -D BRIDGE=1` in thread 0 | 64 | in `ui0`–`ui3`, out `uo0`–`uo3`, data objects on `uo6` | translates: sends what `race.s` receives by the rules of any other slot, which the host can change while it runs |
| `inline_stamp_relay.s` | 0 and 1 | 32 + 39 | in `ui0`–`ui2`, out `uo0`–`uo2` | sits in a clocked link: each frame goes on with the time of its arrival and a new CRC, before all of it has arrived |
| `spi_controller.s` | 0 | 23 | SCK `uo0`, MOSI `uo1`, CS# `uo2`, MISO `ui0` | modes 0–3, frames of 1–255 bytes |
| `spi_target.s` | 1 | 25 (CPHA 0), 21 (CPHA 1) | SCK `ui1`, MOSI `ui2`, CS# `ui3`, MISO `uio4` | modes 0–3, MISO released while CS# is high |
| `i2c_controller.s` | 0 | 33 | SDA `uio0`, SCL `uio1` | START, repeated START, STOP, ACK/NACK; waits for a target that stretches SCL |
| `i2c_target.s` | 1 | 49 | SDA `uio2`, SCL `uio3` | 7-bit address, reads and writes; stretches SCL while the host is not ready |
| `ethernet.s` | 0 and 1 | 44 + 29 | TX pair `uo0`, `uo1`, RX `ui0` (from a comparator), DV `uo2` | 10BASE-T frames, full duplex: preamble, FCS, frame gap, end of frame, link pulses |
| `usb_ls.s` | 0 and 1 | 46 + 61 | DM `uio0`, DP `uio1` | USB low-speed packets, for either end: SYNC, stuffing, CRC5, CRC16, EOP, keep-alive |
| `can_bus.s` | 0 and 1 | 54 + 64 | TX `uo0`, RX `ui0` (transceiver) | CAN 2.0A and B: data and remote frames, stuffing, CRC-15, arbitration, acknowledgement |
| `jtag_tap.s` | 0 and 1 | 18 + 56 | controller TCK `uo0`, TMS `uo1`, TDI `uo2`, TDO `ui0`; TAP TCK `ui1`, TMS `ui2`, TDI `ui3`, TDO `uio4` | IEEE 1149.1, both ends; the TAP has all 16 states, IDCODE, BYPASS and a register that ends at the host |
| `ps2_host.s` | 0 | 63 | CLK `uio0`, DATA `uio1` | host for a keyboard or mouse: receives with parity and timeouts, sends commands and checks their acknowledgement |

Eight families of protocols, then: UART, SPI, I2C, Ethernet, USB, CAN, JTAG and PS/2.

A controller and a target of the same bus fit into the chip together, because they are written for different threads and pins.

## Limits

Found by varying one time in steps in simulation with a 60 MHz clock, and stated with some reserve. They contain no pad or board delays.

| Program | Limit | Reason |
|---|---|---|
| UART | the other side may be 3 % off in either direction up to 3 Mbaud | At 3 Mbaud a bit has 20 clocks. The receiver is ready for the next start bit 3 clocks after the middle of the stop bit. |
| UART without a bit rate | 9 to 130 clocks per bit (6.6 Mbaud to 460,800 baud) | At 7 clocks the sender leaves gaps between its bytes. Slower lines than this work in single tests, but the measured rate can be 1.3 % off |
| | the first 50 bytes or so are lost, and so is everything until the line has been high for 11 bits | It learns from about 180 edges, then it has to find a start bit |
| | after a change of the rate it learns again when a stop bit is low | At a rate that happens to give correct stop bits, wrong bytes can arrive before that: up to 20 in the tests |
| | the measured rate is right to 0.1 % if there are no pauses, or pauses of whole bits, between the bytes; a pause of *g* < ½ bit behind every byte makes the bit about *g*/10 too long, a longer one below 1 bit too short, up to 5 % | The learner rounds each run to whole bits, so the clocks of such a pause count and its bits do not. It still receives, but it sends with that rate |
| | **1.5 stop bits, or pauses near half a bit behind every byte, are not supported:** it may learn again and again. 1 or 2 stop bits are | The same, at the edge of what a receiver stands: `tests/test_adversarial.py` |
| Race, `race.s` | UART up to 5 Mbaud without pauses; clocked links up to 5 MHz with words of 8 bits, 4 MHz with 1 bit; Manchester up to 6 Mbit/s | Found: 11, 5.5, 7 and 5 clocks per bit, half period or half bit |
| | clocked rules need a frame signal, low during the frame; Manchester needs a sync header and words of 8 bits | It has to know where a word begins |
| | an unknown clocked link is taken at the rising edge of its clock | At the wrong edge the words are just as whole, so nothing here can tell. Say so in a rule if it is known |
| | frames of up to 14 bytes arrive whole, or 13 and 12 besides a CRC-8 or CRC-16. Of longer ones a part arrives, and flag 3 is set; from some 25 bytes on they cost the lead | Size of the buffers; the watchdog |
| | a CRC is checked for Manchester only | A rule for something else should not have one: it counts as proof in the race |
| | the bytes need room on `uo6`, where 9 bytes are added to each frame: the table below | Else bytes are lost, and flag 3 says so |
| | UART rules should be in one lane, all even or all odd slots, and rules with a clock or a CRC in the other one | A stop bit is weak evidence: the rules of another rate can look right for long. Two rules of one lane never run against each other |
| | with other rules it needs up to 256 edges per slot that it has to try | On the random boards half of the UARTs lost 6 words or fewer after a change, 1 of 20 more than 60 (at most 91), the other kinds at most 19 frames. For two known UARTs in different lanes it was 0 or 1 byte |
| | after a change, some words of the new signal can still come out under the old rules, up to 11 from a UART on the random boards | Until a bad one finds less than 8 points. A CRC does not let them through; clocked rules only look for whole words |
| | `ui0`–`ui3` carry one link | Edges of an unrelated signal would run down the watchdog |
| | with `RACE_AUTO` slot 7 belongs to the learner | Give it only a DO_ID, for signals that nobody has described |
| | with `RACE_AUTO` the UART rules belong into the **odd** slots, the lane of slot 7 | What the learner makes of noise is mostly a UART, and if its bytes are all `00` with good stop bits it keeps the lead. A clocked rule in the same lane is then never tried; in the other one it wins |
| | behind noise slot 7 can lead although a rule in the dictionary fits as well | The learner found the link first, and its words are as whole. Of a clocked link it cannot see the order of the bits: one with the lowest bit first comes out **with its bits reversed**. 3 of 300 races with noise in front of every device, 6 of 300 with the UART rules in the even slots. Who knows all rules leaves `RACE_AUTO` out |
| Bridge, `bridge.s` | it receives by the even slots only, within the limits of `race.s` | Thread 1 sends, so there is one receiver; it needs longer to find the right rules than two do |
| | what comes before the rules of the device lead waits, as far as it fits into the 16 words. In the tests nothing of a UART was lost that begins after the chip, and up to 5 frames of 1 to 6 bytes of the others | Nothing crosses that could be wrong |
| | objects of up to 16 bytes with their CRC, words of up to 8 bits | Size of the bridge |
| | the line that goes out has to be fast enough. A UART makes an object of every byte, and a frame around each byte takes time | An object without room is lost as a whole. How far it may fall behind: docs/ISA.md, section 8 |
| | out: UART up to clk / 5 = 12 Mbaud, clocked up to clk / 16 = 3.75 MHz, Manchester up to clk / 18 = 3.3 Mbit/s | The instructions between two words. **A clocked link or Manchester can come in faster than it can go out.** One clock per symbol less, and some symbols are a clock too long |
| | nothing leaves by a slot whose *n* or *d* is 0 | It has no ticks. The host can name another slot at any time |
| | a change of the slot counts from the next frame on; behind a UART from the next word on | A UART has no frames, so the rest of an object leaves by the new slot |
| | in the first two clocks the lines are not at rest yet, and each change to Manchester puts the line high for some 8 symbols, without a frame | The program sets the levels of its first slot; the high level is what ends a frame |
| | if the host stops thread 1 inside a word, its lines stay as they were. At the next start the frame that was cut ends two clocks behind `RACE_SLOT`, and its clock can move in the same moment | A stop clears the thread, not its pins. The other side has to drop that frame |
| | behind Manchester, a change to a UART or a clocked link puts the data line for one clock (17 ns) to the level of a 0 before it goes to rest | The change moves the pins at once, the program sets their levels in the next clock |
| | Manchester goes out with a CRC, UART and clocked links without, whatever their rules say | As `race.s` receives them |
| Relay | clock in up to 4 MHz (found: 5 MHz), the clock out has to be faster; between two frames time for two more bytes | 8 instructions between two bytes. With less time frames are lost as a whole, or leave with a wrong CRC |
| | a frame leaves some three bytes after it has come | The last two could be the CRC, which must not go on |
| | a frame that came damaged goes out with a CRC that is wrong in every bit | Its beginning has left before anybody could know |
| CAN | 1 Mbit/s with 300 ns from one node to the other, whose clock is 0.8 % off | It samples at 3/4 of a bit when it sends, in the middle when it receives. Its acknowledgement begins 4 clocks behind the edge of the slot, 3 of them for the synchroniser. That is by its own clock since the last edge, up to 5 bits ago: against a node whose clock is 0.8 % slow it can begin up to 4 % of a bit early, which is still behind the sample of the bit before |
| | no error frames, no error counters, no retry: it says what has happened | The receiver fills its 64 instructions. A node that must be able to stop others, or itself, needs more |
| | the host has 8 bits of time for the next byte of a frame, and to fetch two bytes of the report | Else the frame is broken, and the other nodes see an error |
| JTAG controller | TCK up to 4 MHz; TDO 2 clocks after the falling edge at 4 MHz, or half a period minus 5 | Synchroniser |
| JTAG TAP | TCK up to clk / 24 = 2.5 MHz (found: 3.75 MHz) | The longest way is that of the 32 bits of IDCODE |
| | TMS and TDI have to stay until the falling edge | It looks at them up to 10 clocks behind the rising one |
| PS/2 | clock of the device 10 to 16.7 kHz, as the specification says | |
| | a clock without a start bit is ignored, and a byte that stops in the middle is dropped within 1 ms, or reported if the host was sending | |
| SPI controller | SCK up to clk / 6 = 10 MHz; no gap between bytes up to clk / 10 = 6 MHz | The instructions between two bytes |
| | MISO has to be right half a period minus 3 clocks after the SCK edge that changes it | Synchroniser, and SCK leaves through a flip-flop |
| SPI target | SCK up to clk / 12 = 5 MHz; CS# low 6 clocks before the first edge and high for at least 8 | It has to watch SCK and CS#, one instruction each |
| | MISO changes up to 5 clocks after the SCK edge | |
| I2C controller | 1 MHz; each clock period is longer by the rise time of SCL | The high time starts when SCL is seen high. |
| I2C target | tested with the shortest times of the 1 MHz mode | |
| Ethernet receiver | each edge up to 8 ns off its place | 60 MHz samples every 16.7 ns, and the receiver has to tell 50 ns from 100 ns after any single edge: 25/3 ns is what is left. That is enough for a clean short link; there is no equaliser and no PLL for a long cable. |
| | bit rate up to 3 % off; 11 bits of the preamble have to arrive | Every bit is measured from the edge of the one before |
| Ethernet transmitter | the host has 0.8 µs per byte and the 8 bytes of the FIFO | Else the frame is broken and flag LATE is set |
| USB receiver | bit rate up to 3 % off; edges 6 clocks (100 ns) off with 1.5 %; EOP from 30 clocks (0.5 µs); 4 of the 8 bits of SYNC may be missing | It samples in the middle, counted from the last edge |
| | ready 16 bits of idle line after its start, or after the next EOP | Before that it cannot know whether a row of ones is data |

**How fast `uo6` has to be.** From one byte of the signal to the next there have to be this many bit times of `uo6`. Then only the first frame of a lead can say that bytes were lost (flag 3), for what came before it, and behind it nothing is:

| Bytes of an object, with its CRC | up to 8 | 9 | 10 | 11 | 12 | 13 |
|---|---:|---:|---:|---:|---:|---:|
| Bits of `uo6` from one byte to the next | 26 | 29 | 34 | 41 | 57 | 103 |

A UART makes an object of every byte, and each takes at least 10 of its bits. So `uo6` needs 2.6 times its rate, and a little more: the distance is the one between two `sput do` of the receiver, which follow the edges of the signal and move with them by a clock or two. With 3 Mbaud on `uo6` that is enough for a UART of 1.1 Mbaud without pauses. It is proven for any signal that keeps the distance (`enough_8` to `enough_13`, docs/ARCHITECTURE_WHITEPAPER.md, section 4.3), and signals that are 1 to 3 bits closer do lose a byte.
Objects of 14 bytes have no such number: they fit, but one that waits beside them can be too much. A signal that has pauses between its objects can do with less.

**If the signal is faster only for a while,** bytes are lost, and the frames say so. From the first byte on behind which the distances of the table hold again, for objects no larger than in its column, only the next three frames of the lead can have flag 3, and behind the third nothing is lost any more, although the ring was full and need not run empty (proven: `settle_8` to `settle_13`).
The first of them can have been fixed with a full ring, the second one tells of what came while the first was sent, and the third one of the rest of an object that was broken then. `test_three_frames_behind_a_burst` has signals that need all three, on the RTL.

**What the search costs behind a bridge.** Until the rules of thread 0 lead, every good object waits in the 16 words of the bridge. So the first objects of a device arrive whole only if all of those that win fit, without their CRC, and the CRC of the last one:

| Rules of the device | Objects that win | Bytes of an object, with its CRC | The same, if more objects follow without a pause |
|---|---:|---:|---:|
| CRC-16 | 2 | 9 | 9 |
| CRC-8 | 2 | 8 | 8 |
| clocked, without a CRC | 2 | 8 | 7 |
| a UART without a CRC | 8 | 2 | 1 |

Of larger ones those that do not fit any more are lost as a whole, and the word behind them says so. For the last column thread 1 has to take one word between any two bytes, from the win on, and what has waited has to leave one word free. It is proven for an empty bridge and for reports that are all good (`early`, docs/ARCHITECTURE_WHITEPAPER.md, section 4.4), and one byte more is too much. It counts from the first object that `race.s`
receives by the right slot: what went by while it tried other slots is lost in any case. `bridge.s` sends frames of its own around the bytes and does not always take a word for each one; the third column holds for it, the last one does not have to.

**Which CRC a rule should have,** if the protocol leaves a choice: one that begins with ones and is sent inverted (`+ones+inv`). A receiver that begins too early or ends too late sees bits too many, and on a line that rests or hangs they are all equal. So many of them, in front of a frame or behind it, nobody notices, nor as many that are missing; any smaller number is always noticed:

| CRC | zeros | ones |
|---|---:|---:|
| CRC-5 | 31 | 31 |
| CRC-8 | 127 | 254 |
| CRC-15 | 127 | 254 |
| CRC-16 | 32,767 | 65,534 |

**Without `+ones` a single zero too many in front is not noticed, nor is any number of them, and without `+inv` the same is true behind the frame.** A byte `00` can then be added or lost there, and the CRC fits. That is a property of every such CRC and not of this chip (proven for the numbers that a receiver gets from the dictionary: `dict`). `python3 scripts/demo_cli.py rules` tries it for its rules.

**If nobody knows which CRC it is,** several rules with the same polynomial can race. They differ in the inversion of the data (`datainv`), in `+ones` or in `+inv`. Whether a frame can be good by two of them does not depend on its data, only on its length. For frames of whole bytes, up to 16 with the CRC, rules that differ in one of the three or in two never take the same frame for good.
Rules that differ in all three do for one length, and there always: 9 bytes with a CRC-5, 2 with a CRC-8, 4 with a CRC-16, with their CRC; with a CRC-15 there is none. If all frames of a device have that length, no number of them tells the two rules apart, and lane 0 wins a race between them. So look at a device whose frames differ in length (proven: `apart`; the demo tries this for its rules, too).

Both threads of `usb_ls.s` only build and check packets. Which packet follows which, addresses, retries and the 1 ms frames are the business of the host, and so is the turnaround time: a USB device has to answer
within a few bit times, for which the packet has to be in the FIFO in time, or the program has to be extended. Ethernet and USB also need their analogue parts outside the chip: a line driver,
transformer and comparator, or the resistors of a USB port.

The I2C controller has no timeout for a target that holds SCL for ever, and does not check for a second controller: it reports the bytes that were on the bus, so the host
can compare. The host gets a thread out of any wait by stopping and starting it; every program then releases its `uio` pins first.

`overrun` means nothing to the host in these programs, because their timers run on while a thread waits for the host. Ethernet and USB have flags or report bytes for it, see the top of each file.

## Tests

`tb/board.py` has the devices on the other end of the wires: UART, SPI and I2C controllers and targets, an Ethernet station, a USB port, a CAN node, a JTAG controller and TAP and a PS/2 keyboard with an unrelated bit rate, delays, pauses, glitches, transfers that are broken off,
traffic for others, slow edges and stretching. They are written from the protocols and check the timing on the wires, I2C against the minimum times of the I2C-bus
specification for 100 kHz, 400 kHz and 1 MHz.

| Command (in `tb/`) | What runs |
|---|---|
| `make protocols` | every scenario on the RTL; all registers, pins and FIFOs are compared with `model/emu_model.py` in every clock |
| `make top`, `make gates` | each program loaded over SPI, controller wired to target, on the chip's pins or the netlist; pins compared with the model in every clock |
| `make random`, `make fuzz` | random boards inside the limits above, two unrelated programs at a time among them (docs/VERIFICATION.md) |
| `python3 -m pytest ../tests/test_examples.py` | the scenarios on the model alone, with more seeds, and that they fail outside the limits above |
| `make mutate` | every instruction of every program is changed in several ways on the model; the scenarios have to notice |

The last one leaves the changes that make no difference, such as one clock more of a delay; `tb/mutate_examples.py` lists each of them with its reason.
