# A protocol processor with one-clock bit operations, and how far it is verified

*Tiny Tapeout, IHP 130 nm CMOS5L, 8x4 tiles, 60 MHz. State of the RTL: commit `0db14a4`.*

## Abstract

A serial protocol needs an exact place in time for every edge, and a way to say what a bit means. General processors have the second and not the first; fixed peripherals have both, for one protocol. This
chip has two small processors whose instructions wait for an edge or a bit timer and, in the clock in which that happens, drive two pins, shift, update a CRC, count and branch. UART, SPI, I2C, 10BASE-T frames
and low-speed USB packets are programs of 11 to 61 instructions. A race between the two finds out which of eight known protocols is on the pins, and sends what it receives as framed data objects.

This paper describes the design, proves its central claim about time, that neither of its two bit clocks ever drifts, and reports what is known about the correctness of the RTL and on what grounds. Three methods look
for different mistakes: lockstep simulation against a cycle-accurate model, proofs by induction, and hostile stimuli outside the documented limits. The tests and proofs are themselves tested, by breaking the design. It also reports how AI tools were used
for this, what they got wrong, and what caught it.

**Words used for evidence.** *Proven*: by k-induction, for any number of clocks and any input that the stated assumptions allow. *Simulated*: true in the runs that are counted. *Synthesised*: from cells before placement. *Planned*: does not exist
yet. There is a finished layout, but no silicon.

| Block | State | Evidence |
|---|---|---|
| Threads, FIFOs, bit timer, host link | on `main` | lockstep, gate-level simulation, mutation, and the proofs of section 4 |
| `proto_dpll`, rational time base (J6) | on `main` | the same, and a proof of its own, which assumes nothing about its inputs |
| `proto_learner` (J6) | on `main` | lockstep, mutation, hostile lines. Proven: its numbers are always usable and it stops when told to. **Not proven: that its answer is right**, which is statistics |
| `crc_hunter` (J6) | on `main` | lockstep and mutation (docs/VERIFICATION.md). Proven: what it is told, which bits it gets, what it makes of them, what a program reads of it |
| Rule dictionary, race, data objects (J7) | on `main` | the same, and proofs of all three units and of the wires between them. **Not proven: that the race finds the right rules**, which is statistics, with a limit in section 5.5 |
| `thread_bridge` (J8) | on `main` | lockstep, mutation, a hostile line, and proofs of the unit and of its wires, section 4.4. **Not proven: that `examples/bridge.s` sends what it takes out**; that is simulated |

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
| The next address goes to the program store, not the current one | A taken branch costs no clock | SRAM output → condition → next address → SRAM input in one clock: at most 14.3 ns, of which 5.5 are the SRAM's own [synthesised, slow corner, no wires] |
| A free-running timer, not delays counted by instructions | Bit times do not depend on the path through the program | 25 flip-flops per thread |
| A second time base with a rate *n*/*d* | A measured rate is used without rounding | 49 flip-flops per thread |
| Program store in four SRAM macros of the PDK (J9) | 4,160 flip-flops less, 0.27 mm², and a layout that can be routed | one port: a running thread needs it in every clock, so the host cannot write to its program |
| Rules are data, and a race decides between them | One receiver of 63 instructions for every protocol of the dictionary and every pin assignment; it follows a change without a host | 0.096 mm² for dictionary, race and data objects; a wrong rule can lead for a while |
| Run bits clear a thread; reset clears what others can see, and the signal units | No reset tree to 1,198 of 2,622 flip-flops, most of them in the threads and the FIFOs | Stopping a thread leaves pins, flags and FIFOs as they are. Section 5.3 shows what follows from that |

Size [synthesised]: 18,459 cells, 2,622 flip-flops and 4 SRAM macros, 0.354 mm², 29.3 % of the placement rows. Areas per module and the script that checks them: README.md.

### 2.1 Where bytes can get lost

Between a wire and the host a byte passes a register of a thread and one FIFO. `push` and `pull` wait while the FIFO cannot serve them. A protocol that cannot wait uses `push.nb`, which drops the byte *and sets* `rxovf`. The host has no
"ready" either: a byte it writes into a full FIFO is dropped, and it can read the level first. So a FIFO loses a byte in two cases only, a `push.nb` and a host write, each into a full FIFO, and both are decisions of the program or the host. Section 4.3 proves for `proto_core` and for `proto_host_spi` that there is no third, and `chip` that the two are connected and that the pins are the right ones.

That is a statement about the FIFOs, while a thread runs. What a program does with a byte in its registers is its own business: it can overwrite one, or `pull` into a register that is read-only or too narrow. Section 4.3 also has the case of a thread that is stopped.

The data objects of a race have no "ready" either, and a UART that can be slower than the signal. There the promise is another one: a byte may be lost, but the next frame says so in flag 3. Section 4.3 has the proof.

### 2.2 Which protocol is it?

A dictionary holds up to eight rules: length of a symbol, role of each pin, words, line code, CRC. Both threads run the same receiver on the same pins, each with the rule of another slot, and report every word or frame as good or bad. `proto_race` keeps the score. The one that is clearly ahead leads, and `do_stream` sends its bytes on `uo6` as data objects, `AA 55 | DO_ID | SLOT | FLAGS | TS | LEN | payload | CRC-8`. The race goes on
behind the leader, so a change of the protocol is noticed by the rules that fit it. If no rule fits, the learner can measure the signal and make one of its own, slot 7.

| Decision | Gain | Price |
|---|---|---|
| Two rules at a time, not eight receivers | No hardware per protocol; the rules are tried by the threads that are there anyway | Up to 256 edges for each rule that has to give way |
| Bytes are kept until they are called good, and those from before the lead are sent afterwards | A bad word is never sent once it is known to be bad; the last 14 bytes from before the decision are not lost | Two rings of 16 bytes; an object may not be longer than 14 |
| Old and new rules overlap: the lane that loses sends its last frame first | Nothing that was good is thrown away at a change | Its thread stands still meanwhile: at most 310 bits of `uo6`, 0.10 ms at 3 Mbaud, or 540 if the other lane waited already (proven: `held`) |
| Score and patience in hardware, receiver in software | A new protocol needs no new chip | The hardware has to trust the reports of a program |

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

`python3 formal/run.py` runs everything. That took 798 s with six jobs on a shared machine with 32 threads, beside the faults and all the tests, before `settle`, `again` and `apart` were added. It uses SymbiYosys: k-induction (k = 2) for the proofs, with Yices, and with Bitwuzla for `joint`, `agree`, `taker`, `dict`, `whole`, `reread`, `pace`, `lag`, `age`, `held`, `leads`, `early`, `again`, `apart`, `damage`, `twin`, `late`, `checked` and the `enough` and `settle` proofs, BtorMC for the covers. The properties are SystemVerilog assertions in checker modules that `bind` attaches to the RTL. The files in `src/` are not changed for them.

| Proof | Subject | What holds, for ever | Assumed |
|---|---|---|---|
| `fifo_2` … `fifo_16` | `proto_fifo`, four depths | Any word that was accepted comes out once, unchanged, after exactly those before it. Level, `full`, `empty` are true. A write into a full FIFO is dropped, also with a read in the same clock | reset at the start |
| `timer` | `proto_thread`, any program | Balance and no drift (section 3). Two expiries are `per` or `per` + 1 clocks apart. The ticks are those of the timer or of `proto_dpll`, as `cfg` says, and both restart together. Every tick is taken, kept, dropped by a restart (an instruction, or an edge under `RESYNC`) or by `tclr`, or reported by `overrun`. A thread that waits stands still, every wait ends exactly when ISA.md says and the thread then goes on or jumps. An instruction that has to run twice, for the codes `MANCH` and `USB`, runs twice and not more. It halts at a `halt` whose wait is over and at a reserved instruction, for no other reason and not earlier, and a halted thread keeps its state | nothing runs in the very first clock (proven in `core`); see section 4.7 |
| `handshake` | `proto_thread`, any program | No push into a full FIFO, no pull from an empty one. A blocked thread keeps its place and its byte. The byte that is pushed is that of the register, for all 16; the byte that is pulled arrives in it, or on the pins that it selects. While an instruction waits it has no effect: no register but the timer's changes, no pin, flag, FIFO or signal unit is touched. Every register, pin and address changes only by an instruction that writes it. Every branch asks what ISA.md says and goes where it says, and `djnz` counts once. A result of the ALU goes to its register or pins. `sput` sends its operand, `sget` fills its register or drives the pins. The CRC hunter gets each decoded bit of `in` once. `stuff` is set by a stuffed bit that is a 1, and only `clrerr` or a stop clears it. `.nb` never waits, and a loss sets `rxovf` | the same, at the start |
| `event` | `proto_thread`, any program | What an event does in the clock in which its wait is over. Each pin asks for itself what the two slots want of it, for all eight and four actions; "if both name the same pin, A wins", level and enable separately. The symbol on the line for NRZI, Manchester and USB, with the stuffed bit; the bit that is received; both shift registers in both directions; the CRC, step by step, sent and received; `crc0`, `crc1`; which of two passes it is, and where the thread goes then | the same |
| `alu` | `proto_thread` | Each of the eight operations is the one of ISA.md, for all operands | – |
| `host` | `proto_host_spi` | None of its five commands (start and stop, read and write a program word, push, pop) is active in reset, and never two at once. Compared with a receiver and a transmitter written from HOST.md: `push` and `run` act once for each byte, with its value and for the thread that was named, and `pop` takes a byte if there is one. Program words are written and read at the right address, also when it counts up. Every bit on MISO is the one of HOST.md, for all commands, the status byte and the line at rest. The byte that `pop` takes out of a FIFO is the one that the host has read, although it was copied many clocks before | reset at the start; a byte that the host has copied stays in the FIFO until it is popped (proven in `fifo`, as long as nobody else pops); CS# and its edge belong together (proven in `core`) |
| `core` | `proto_core` with an arbitrary instruction in every clock | What `fifo`, `timer` and `handshake` say, for both threads and all four FIFOs; `event` and `alu` are about one thread by itself. The level of a FIFO changes only by a push or a pop. The host reads and writes the FIFO of the thread it has selected, and a thread sees the bytes, "full" and "empty" of its own FIFOs. Run bits, program writes and reads, and the edge detector do what ISA.md and HOST.md say. Both threads see the pins as they were two clocks before. A pin, an enable or a shared flag changes only if a thread wants it to, and if both do, thread 0 wins. The host sees the errors, the halt and the `pc` of the thread that they belong to. A thread starts with word 0. Each thread is wired to a `proto_dpll` of its own, which runs, stops and restarts with it, `sput` sets its *n* and *d*, and `sget` reads them. The learner and the CRC hunter get the pins, the commands (from thread 0 if both speak) and the bits that ISA.md gives them, and `sget` reads each of their registers under its number. During a race each thread sees the pins under the names of its own rule, `uo6` belongs to the data objects, a thread that is held does nothing and one that has lost starts again with word 0. With a bridge thread 1 sees the plain pins, and `uo3` to `uo0` go by the roles, the inversions and the pairs of its rule. The bridge hears lane 0 and the writes of thread 0, only `sget bridge` of thread 1 takes a word, and stopping either thread empties it | what `host` proves |
| `stream`, `stream_any` | `do_stream` | On the wire: whole frames only, every bit *baud* + 1 clocks, no gap, header, LEN bytes, and the CRC-8 of just these bytes, computed again bit by bit. Any one byte that a thread has delivered is followed: it comes out once, in order, with its value, and only if a report has called it good. **No loss without flag 3.** A lane that has lost the lead is cleared only when nothing of it is left. A byte is pushed out if there are 14 and only then, and never out of the frame on the line. Once the lane of a good byte leads, it goes on the line or is pushed out, with flag 3, within 700 bits. An object of up to 14 bytes that arrives while no frame of its lane is fixed is there as a whole, and of what came before a win the last 14 bytes are never pushed out | what `race` proves, and that the rule of a lane that leads does not change (both proven in `joint`) |
| `receiver` | `do_stream`, from the other end of `uo6` | A serial port that samples each bit once, at any clock of that bit, and a parser written from ISA.md behind it accept every frame that the chip sends to its end, and refuse none. What they get are the slot, DO_ID, flags, time and payload that the chip had | the same as `stream`; the receiver is told when a race begins and ends |
| `damage`; `damage_10` | `do_stream`, and wrong bits on the way to the host | Any data bits behind `AA 55` but those of LEN arrive wrong. Whether the CRC fits depends on the wrong bits alone and not on what was sent. An odd number of them never fits; two fit if and only if they are 127 apart, so never with 8 bytes of payload or fewer; and wrong bits that all lie within 9 bit times of `uo6` never fit. With 10 that is not true: `damage_10` has to fail | the same as `stream` |
| `order` | `do_stream`, the times of its frames | TS never goes back from one frame to the next, to the clock, also if the two are of different lanes or races. `toolchain/do_parser.py` adds up the steps modulo 2^16, so one microsecond back would put the clock of the host 65 ms ahead for good | the same as `stream` |
| `age` | `do_stream`, the times of its frames | When the contents of a frame are fixed, its TS is at most 340 bits of `uo6` and 4 clocks old, at every baud rate, so never more than 1,451 µs. That is its true age, not one modulo 65,536 | the same as `stream` |
| `held` | `do_stream`, a lane that has lost the lead | Its last frame is out after at most 310 bits of `uo6` and 4 clocks, or 540 bits and 4 clocks if the other lane was waiting already, at every baud rate. So long its thread stands still | the same as `stream` |
| `told` | `do_stream`, the holes in its data | Any one byte that was pushed out or had no room is followed. Before the first byte from behind it goes on the line, a frame that was fixed after the loss has had flag 3: the same frame or an earlier one. So as long as no frame has it, the payloads put together are without a hole, and a lane that has lost the lead leaves none untold. And an empty frame has a reason: one without a payload is the last one of its lane or has flag 3, and one with flag 4 has two bytes or more, or flag 3 | the same as `stream` |
| `leads` | `do_stream`, what a host makes of flags 0 and 1 | The frames of two leads never mix, although two lanes share the line and one can win while the other one still sends. Behind a frame with flag 0 come the others of this lead, with the same lane, slot, DO_ID and mode and without flag 0, up to the one with flag 1; then the next lead begins with flag 0. No win is without its first frame, and no lead is over before its last one. A host needs nothing but its last frame to know this | the same as `stream` |
| `resync` | `do_stream`, and a serial port that nobody tells when a race begins or ends | Outside of a race the line can do anything, so the port can be anywhere in a byte when one begins. After ten bits of rest it is in step, and then it gets every byte as the chip has it, to the end of the race. Without the rest it can be out of step: a cover shows it | the same as `stream`; the port knows the speed |
| `enough_8` … `enough_13` | `do_stream`, when nothing is lost | If the bytes of a lane come at least 26 bits of `uo6` apart, in objects of up to 8 bytes with their CRC, none is refused, and while it leads none is pushed out once the contents of its first frame are fixed: only the first frame of a lead can have flag 3. The same for 9 to 13 bytes, with 29, 34, 41, 57 and 103 bits | the same as `stream`; the distance and the size, for the lane that is looked at |
| `settle_8` … `settle_13` | `do_stream`, a lane that leads, behind a burst | Whatever came before, and however fast: if from some byte on the bytes come as far apart as in `enough`, in objects of that size, only the first three frames whose contents are fixed from then on can have flag 3. Behind the third no byte is refused or pushed out, and behind the second only the rest of an object that was broken before | the same as `stream`; the distance from that byte on, and the size, also of the objects before it |
| `race` | `proto_race` | The rules of ISA.md, section 7, written down again with whole numbers: score, lead, takeover, both patiences, the next slot, the restart of a thread. With a bridge thread 1 never reports, wins or starts again, it chooses its slot itself, and the learner is not asked. There is never more than one leader. With `RACE_AUTO` the learner is asked when nobody leads and every filled slot of both lanes has been tried as a whole, *and then it is*, in that clock, but for one case: the first slot of a lane was emptied in the very clock of `RACE_ON` | what the buffers prove; the dictionary is locked during a race, and a held thread writes nothing (all proven in `joint`) |
| `joint` | `proto_core` with all three units and any program | Every assumption that `stream`, `race`, `bridge` and `bridge_counts` make about each other and about the threads, as assertions, all at once. With a bridge, `uo6` and thread 1 agree about every object: if both have had room for all of it, it leaves on both with the same length, or on neither. In a race with a bridge, two good objects with a CRC or by clocked rules win in the next clock, or eight of any kind, unless that clock brings a bad report; and a win comes in the clock behind a good report or never | the learner never says 0 clocks (proven in `learner`) |
| `agree` | `proto_core` with any program, during a race | `uo6` and thread 1 get the **same bytes** of an object, not only as many. While the rules of thread 0 lead, no good word waits in the bridge. No program changes a rule; the learner fills slot 7 and nothing else, and leaves its DO_ID alone. What it fills in can be used: 0 < *n* ≤ *d*, words of 8 bits, no line code and no CRC, and a clocked rule has a frame signal. A program that reads the four words of its slot during a race, as slowly as it likes, has one rule, in slot 7, too: in the clock in which the learner fills it thread 1 starts again with empty registers | that a credible verdict has such an *n* and *d* (proven in `learner`); how many bytes the two buffers hold, and that it is as many in both (proven in `joint`, from the same file) |
| `dict` | `rule_dict` | Any word is the last one written to it. What a receiver and a sender read for a rule follows from its four words by the tables of ISA.md; the verdict of the learner arrives in slot 7 and leaves its DO_ID alone. The numbers for the two sides belong together: any word that a sender shifts out by them is the same word at the receiver, and any CRC that it sends leaves just what the receiver compares with. And what such a CRC is worth: one wrong bit, or any burst no longer than the CRC, always leaves something else, in a message of any length. So does any odd number of wrong bits, but for the CRC-5, and so do two that are fewer than 31, 127, 127 or 32,767 places apart (CRC-5, 8, 15, 16). And what gets past it: whatever was wrong before, exactly one of the 2^width endings of a frame makes up for it. If the receiver begins or ends at the wrong bit, and the bits too many or too few are all equal: in front nobody notices any number of zeros if the CRC begins with zeros, and behind if it is not inverted; otherwise it takes 31, 127, 127 or 32,767 zeros, or 31, 254, 254 or 65,534 ones | reset at the start |
| `whole`; `whole_once`, `whole_lost` | `rule_dict`, a slot that is replaced | If a rule is written twice, the first time with 0 in word 0, then from the first write on both threads see an empty slot or the whole new rule, in every clock and wherever the writing stops. Two controls have to fail: the rule written once, and a writer in thread 1 that does not know that thread 0 has won a conflict | reset at the start; nothing else. The claim ends when somebody else writes into the slot, the learner fills it, or a word of thread 1 is lost to one of thread 0 |
| `reread`; `reread_four`, `reread_slow` | `rule_dict`, a slot that a program reads word by word while it is replaced | Four reads in four clocks, in the order of the words, are one rule if the first word is not 0. With pauses between them they are, if word 0 is read once more, is the same, and the old and the new rule differ in it. Two controls have to fail: a slow reader without the fifth word, and one with it if both rules have the same rate | reset at the start; nothing else. For one load of the kind of `whole`; the claim ends like that one |
| `apart`; `apart_all` | `rule_dict`, two rules of one protocol and one frame | Two receivers take what the dictionary says for their slots and read the same bits, any bits. If the rules have the same polynomial and differ in the inversion of the data, in the first value of the CRC or in its inversion, in one or two of them, no frame of whole bytes up to 16 is good by both. If they differ in all three, that is so but for one length for each CRC but the CRC-15, and with that length a frame is good by both or by neither. `apart_all` claims it without the exception and has to fail | reset at the start; nobody writes during a race and a receiver keeps its slot (both proven in `agree`) |
| `checked`; `checked_blind` | `rule_dict`, two threads that both write rules | Thread 1 is not told if thread 0 writes a word in the same clock and its own is lost. If it reads each word back and writes it again until it is there, in the order 0 in word 0, words 1 to 3, word 0, then from the first word on that it has read back both threads see an empty slot or the whole new rule, and behind the fifth the rule is there. Thread 0 may write at any time, and a word is lost only if it does so in the same clock. A writer that does not look has to fail | reset at the start. The claim ends when the other thread writes into the same slot, or the learner fills it |
| `bridge` | `thread_bridge` | How many words there are, are good and can be seen, in every clock. Any one word comes out once, in order, with its value and marks, or is taken back with its object. An object crosses as a whole or not at all. The word behind any one hole tells of it. An object that has room when it begins is never refused, whatever thread 1 does, and crosses with all its bytes but the CRC: up to 16 bytes if the bridge is empty. One of 17 never crosses. Outside of a race, as many words find room as were free when thread 0 last looked at the level | a race ends with its last clock and only so; a thread writes one register in a clock; a report is good or bad (all proven in `joint`) |
| `taker` | `thread_bridge`, from its far end | A thread 1 that takes words whenever it likes, and begins a new object behind each bit 8, collects what thread 0 has received: byte *n* of an object is byte *n* of an object, bit 8 comes with the last byte in front of the CRC and with no other, bit 14 only with the first one, and no byte of a CRC is ever seen | the same three. Words of `sput bridge` may be in the bridge, too; if the last one of them has no bit 8, the first object that crosses in the race has a wrong beginning, and no other |
| `pace`; `pace_16` | `thread_bridge` | While the rules lead, and once thread 1 has had nothing left to take: if it takes one word between any two bytes that come, no byte is refused, for objects of up to 15 bytes with their CRC, back to back, without end. With 16 that is not true: `pace_16` is a control that has to fail | the same three; the pace and the size |
| `lag`; `lag_16` | `thread_bridge` | The same for a thread 1 that stands still now and then, because its own header or CRC is on the line. It owes one word for each byte that has come and one less for each that it takes, and nothing if there is nothing to take. If no byte comes while it owes more than *L* words, and objects have up to *M* bytes with their CRC, no byte is refused as long as *M* + *L* ≤ 15. The solver chooses *M* and *L*, so this is every pair. With 16 it is not true: `lag_16` has to fail | the same three; that no byte comes earlier, and the size |
| `again`; `again_16` | `thread_bridge`, behind a thread 1 that was too slow | While the rules lead, and from the first byte on in front of which thread 1 has taken a word again or had nothing to take, and as long as it does so between any two bytes: no byte is refused for lack of space, however full the bridge was, and every later object of up to 15 bytes with its CRC crosses as a whole. Only the one that had lost a byte before is lost. With 16 it is not true: `again_16` has to fail | the same three; the pace from then on, and the size |
| `twin`; `twin_full` | `thread_bridge`, `proto_race` and `do_stream`, each twice | Two chips side by side in which thread 0, the pins, the dictionary and the host do the same and thread 1 does not: it takes words early, late or never, and reports what it likes. In a race with a bridge `uo6` is the same in both in every clock, and so is all that thread 0 reads in `race`. The same words with the same marks go into both bridges until one of them has refused a word. Without that condition it is not true: `twin_full` has to fail | a thread that waits for its last frame says nothing (proven in `joint`); each race begins with `RACE_BRIDGE`; an order that begins or ends a race, and the speed of `uo6`, are the same in both. What thread 0 could learn from the level of the bridge, flags or pins is not in it; `race.s` looks at none of them |
| `late`; `late_2` | `rule_dict`, `proto_race`, `do_stream` and `thread_bridge`, each twice | In the second copy any of four fields of a rule (`clocked`, `has_crc`, `crc_id`, `do_id`), of either lane, reach the race and the data objects a clock too late; the solver chooses which. All that leaves the four units, to the threads, the pins and the host, is the same in both in every clock, and so are their registers. With two clocks it is not true: `late_2` has to fail | a thread does one thing in a clock, and one that waits for its last frame does none (proven in `joint`). That the rest of the chip does the same if it sees the same is why both copies may have the same inputs |
| `early`; `early_17` | `thread_bridge`, before the lead | If the bridge is empty when a slot begins its try, and the objects that win fit into its 16 words, no byte is refused: up to 9 bytes with a CRC-16, 8 with a CRC-8 or by clocked rules, 2 of a plain rule. If they go on without a pause, thread 1 takes a word between any two bytes, and what has waited leaves one word free, none is refused behind the win either. The solver chooses the size, the CRC and the kind of the rules. With 17 words it is not true: `early_17` has to fail | the same three; the size and the pace; how soon the race decides (proven in `joint`) |
| `bridge_counts` | `thread_bridge` | The same unit a second time, from properties that another branch wrote. It follows a word and not a hole, and it says that the words waiting without a report are never marked as an end | the same three, and that a race is over in the clock behind its last one (all proven in `joint`) |
| `hunter` | `crc_hunter` | Its registers and its verdict are those of ISA.md, section 6, for any bits and commands. And what it is for: a sender takes any one of the 16 hypotheses and sends frames of any length and content with that CRC, and after any number of them this hypothesis has not been ruled out | reset at the start |
| `imem` | `proto_imem` with IHP's model of the SRAM | Any word is the last one written to it, it comes a clock after its address, and a write leaves the output as it is | – |
| `chip` | the top level | The host link and the core get the same signals from each other; SCK, MOSI, CS#, MISO and all other pins are where HOST.md says; the reset ends in step with the clock, two clocks late | – |
| `dpll` | `proto_dpll` | Section 3; the time between two ticks is one of the two whole numbers next to *d/n*. Also what happens outside the contract. Free *n*, *d*, loads and resets in every clock | reset at the start |
| `learner` | `proto_learner` with its `proto_dpll`, any levels in every clock | `unit_n` ≤ `unit_d` in every state, so neither its own time base nor that of a thread that copies the two numbers leaves the contract. "Credible" is said only of a finished answer and never of 0/0. The symbol is the sum of the clocks by the sum of the units of all whole runs but the pauses, as far as they fit. `LEARN_STOP` is answered within 12 clocks. The answer is that quotient, unless a clock was found, and it says "done" and "busy" when that is so. None of the counts behind the verdict wraps, and no subtraction in it goes below zero | reset at the start |
| `bridge_ref0` … `2`, `bridge_lazy0` … `2` | six reference bridges, **not part of the chip** | With room for 0, 1 and 2 bytes, at once or after up to 3 clocks of hesitation on each side, they keep the contract of section 4.4, and share both FIFOs with the host | reset at the start |

### 4.1 "Any byte" without a shadow FIFO

The FIFO proof does not copy the queue. The solver marks one write of its choice, and the checker counts how many words are ahead of it. When that count is zero and the FIFO is read, the marked word has to appear. Because the choice is free, the statement
holds for every word. One more invariant, "the marked word is in `mem[rp + ahead]`", makes it inductive.

### 4.2 Any program

For `core` the program store is replaced by one that returns an arbitrary word in every clock. The real store can do nothing that this one cannot, so the result covers every program, also a broken one, and every moment of loading. The state space of 4,096 program bits is gone at the same time.

### 4.3 No silent loss

`handshake` shows that a thread never offers a byte to a FIFO that would refuse it, and that `push.nb` reports what it drops. `core` shows that a level changes only by a push or a pop, and that the thread and the FIFO see the same byte and the same "full" and "empty". `fifo` shows that what is inside comes out in order. Chained, this is the claim of section 2.1.
An earlier version of this paper made the same claim without the second half of the second step. With all bits inverted on the wire between FIFO and thread, every proof still passed.

The data objects are the other place where bytes can go. There the checker keeps a debt: every byte that is pushed out or refused sets it, only the FLAGS byte of a frame can pay it, and a lane cannot be cleared while it owes something. The proof does not say how many bytes get lost, nor does the frame.

It does say how long a good byte can wait. Once its lane leads, or has led, it is on the line or is pushed out after at most 700 bits of `uo6`: 220 of a frame that has just been fixed without it, 250 of the last frame of the other lane, and 230 of its own frame in front of it. With two clocks of rest for each of the three frames that is at most 14,006 clocks at 3 Mbaud, 0.23 ms. This is a bound, not
a measurement, and nothing shows that a race can reach it. Before the lead is won there is no bound: that is up to the signal. The induction for it failed at first, for a good reason: it needs to know which of two lanes that have both lost was the last to win, and the contract between the two units did not say so. `r_last` says it now, and `race` and `joint` prove it.

The times of these frames are proven in order without a wide counter (`formal/order_props.sv`). The solver chooses one moment, any, and every time that is kept gets one bit: taken behind this moment, or not. If a frame from before the moment could follow one from behind it, the times would go back. The case to think about is two lanes that wait for the line at once. A takeover
stamps both in the same clock, so the order of sending matters only if the leader failed first and the other lane won later, while the last frame of the first one still waited. Then the older lane has to be served first, and it is.

**When is nothing lost?** docs/FIRMWARE.md used to say that the payload "has to leave some room" on `uo6`. `formal/enough_props.sv` has the number: 26 bits of `uo6` from one byte to the next, for objects of up to 8 bytes. An exhaustive search over a model of one ring found the candidates, and the induction rests on one quantity, *S* · (bytes in the ring) + (time since the last byte, at most *S*), where *S* is the distance.
A new byte does not raise it, one unit of time adds 1 at most, a byte that leaves takes *S* away. So from "no more than 14 when the frame is fixed" it follows how full the ring is at every later bit of the frame, and with *S* = 26 the 17th byte never comes before the first one leaves, 50 bits later: 14 + 50/25 would just be one too many. This is also where a deeper ring would have paid:
the price of the 16 bytes is that `uo6` has to be 2.6 times as fast as a UART without pauses. The proof counts the two clocks of rest between two frames as whole bits, so for larger objects it asks for 1 or 2 bits more than the worst signals that are known (`test_a_little_closer_and_a_byte_is_lost`).

**How old is a time?** A host that adds up the steps of TS is wrong by 65,536 µs behind each longer silence, and nothing in the frames tells it. With a clock of its own it can count the overflows, if a time is never very old when it arrives, and that is `formal/age_props.sv`. The worst case is a takeover. The lane that loses has just fixed a frame with *a* bytes, 60 + 10*a* bits are still to come, and behind it its last one
with *b* bytes takes 90 + 10*b*. The first bound that I had added up was 500 bits, two full frames and 30 bits of its own. But all these bytes are in one ring of 16 and nothing is added after the loss, so *a* + *b* ≤ 16 and the sum is 340. `test_how_old_a_time_can_be` comes within 7 clocks of it. The proof counts bits, clocks of rest and clocks, and links them by "a bit has at most 256 clocks", so there is no product with the baud rate.

**How long does a lane wait that has lost?** Until then it tries no other rule, so this is a part of the time that a change of the protocol costs. `formal/held_props.sv` has the limit. If the other lane took the lead, it is the same sum as above without the 30 bits of the next frame: 60 + 10*a* + 90 + 10*b* ≤ 310. The longer case needs two losses in a row: the new leader loses while the last frame of the
old one is still to come. Then it waits for the same 310 bits and for its own last frame behind them. That one has 14 bytes at most and not 16, because a ring gets its last two places only while a frame of its own lane is on the line: 310 + 90 + 140 = 540. On the RTL `test_how_long_a_lane_that_has_lost_waits` comes to 6,122 of 6,204 clocks and to 10,721 of 10,804 at 3 Mbaud.

There is one precise limit. The instruction in the *last clock before a stop* still acts on the outside: a `pull` there takes a byte that then disappears with the registers of the thread. A host that must not lose it stops the thread when its FIFO is empty.

### 4.4 The bridge, and a contract for one that was not built

**The one on the chip** is a FIFO of its own between the two threads, and the host is on neither side of it. Its proof, `formal/thread_bridge_props.sv`, counts words where the RTL has pointers: how many there are, how many a report has called good, how many thread 1 can take. Then it follows, instead of a copy of all 16 words, any *one* word and any *one* hole, which the solver chooses:

* The word comes to thread 1 once, in its turn, with its value and both marks, or it is taken back with its whole object. During a race thread 1 gets nothing that no report has called good, and nothing from rules that have not led.
* Behind a word that is not the last one of its object the next one is there already. So an object crosses as a whole or not at all, which `bridge.s` takes for granted.
* The next word that thread 1 gets from behind a hole has bit 14. Nothing is missing in silence.

Bit 14 says a little more than that, and docs/ISA.md, section 8, has it too: it is also set behind a bad report, a lost lead or the end of a race if no byte was waiting then. The proof fixes this as the RTL does it. For a program that is the safe side, a warning too many and none too few.

Three things are assumed: a race ends with its last clock and only so, a thread does not write a byte and a report in the same clock, and a report is good or bad. `joint` has the same lines as assertions, with the real race and any program.

There are two proofs of this unit. Two branches wrote one each, `formal/thread_bridge_props.sv` and `formal/thread_bridge_count_props.sv`, and the merge kept both: they were not derived from each other, so a slip in one has a second chance to be noticed. An early version of the second one kept a copy of all 16 words, and the solver was still busy with the induction after more than a minute. Following one word is what made it small.

**The contract** is for another design, one that takes bytes from the FIFO of one thread and puts them into the FIFO that the other one reads. It was written before the RTL, and it is kept because it shows why the bridge became a FIFO of its own. `formal/bridge_contract.sv` says what such a bridge has to keep: no pop from an empty and no push into a full FIFO, order, value, no more bytes inside than it has room for, and progress on each side. The point
that is easy to miss is the third party: the host link pushes into the same FIFO and *cannot wait*. The bridge has to give way.

The host link is at the other end as well, and an earlier version of the contract had overlooked it. The host reads the FIFO of the sending thread, in two steps: `proto_host_spi` copies the oldest byte when the command is complete, and takes it out of the FIFO when SCK moves on, many clocks later. A bridge that pops in between gets the same byte as the host, and
the pop of the host then throws away the next one, which nobody has seen. On the chip nobody else pops, and `host` proves that the host always removes the byte it has read. With such a bridge that would stop being true, unless it leaves the FIFO alone during this time (`host_claim` in the contract).

Six reference bridges keep the contract, and a byte is followed from one end to the other through both real FIFOs. Nine wrong ones fail, each at the assertion made for it: one ignores the pushes of the host, one ignores `full`, one pops a clock early, one stops after a while, one takes a byte that the host has already copied, one spoils the bytes of the host, one takes a byte only while the other side is free, one hesitates a clock longer than it may, one gives the younger of two bytes first. The seventh came from the second model and kept an earlier contract, which had a single condition for both sides: if the two sides are never ready in the same clock, it waits for ever.
This validates the contract. It says nothing about `thread_bridge`, which works in another way.

**One loss no such contract can prevent.** The host asks for the level and sees one free place; the bridge fills it; the host pushes, and its byte is dropped. That was the reason for a FIFO of its own: a host that asks first still loses nothing, because nobody else writes into the FIFOs of the host.

### 4.5 A second solver

`run.py --engine "smtbmc bitwuzla"` repeats all proofs with one solver, and `smtbmc yices` with the other. All 27 proofs and nine controls that there were with J9 passed with both. Since then `race`, `dict`, `bridge`, `bridge_counts`, `stream_any`, `stream` and `core` were repeated with Bitwuzla, and `joint`, which uses it now, with Yices. `leads`, `early`, `again`, `apart`, `settle_8` and `settle_13`, which use it as well, have been proven with Yices, too. `agree`, `taker`, `pace`, `lag`, `whole`, `reread`, `age`, `held`, the `enough` proofs, `settle_9` to `settle_12`, `late` and the newest lines of `dict` have only been proven with Bitwuzla; Yices did not finish `agree`, `taker`, `dict` and `enough_8` in the time it was given, which was 25 minutes for `taker` and under a minute for the last two. That protects against a mistake in a solver, not against one in the translation of the RTL, which both share, nor against one in the method.

For the method there is `--engine "abc pdr"`. It does not use k-induction but looks for an invariant of its own, bit by bit. Each proof had 25 minutes, several side by side on a shared machine. The first two rows are from the version with all proofs but `settle`, `again` and `apart`, which were tried when they had been added; the third is from the 27 proofs of J9:

| | Proofs |
|---|---|
| Confirmed without induction, 20 | `fifo_2` … `fifo_16`, `handshake`, `alu`, `event`, `hunter`, `race`, `dict`, `whole`, `reread`, `imem`, `host`, and the six bridges |
| Not finished, 8 | `bridge`, `taker`, `pace`, `lag`, `early`, `again`, `apart`, `settle_8` |
| Not finished with J9, 9 | `timer`, `stream` (and `stream_any`, the same proof), `thread_bridge`, which is called `bridge_counts` today, `dpll`, `learner`, `joint`, `core`, `chip` |
| Not tried | `agree`, `late`, and the newer proofs about `do_stream`: `receiver`, `order`, `age`, `told`, `held`, `leads`, `resync`, `enough_8` … `enough_13`, `settle_9` … `settle_13` |

So for all but the first row there is one method. `--engine "aiger rIC3 -e ic3"`, another program of the same kind, did not finish the nine of the third row in 20 minutes either. Without `-e ic3` it does, but for `core`, where it was stopped because the memory of that machine ran short, 15 GB and shared: then it tries several methods at once, k-induction among them, so that is a third opinion about the solver and not a second one about the method.

An earlier version said that the translator of ABC refuses `core` and `learner`. The reason was an index beyond the end of a vector, which reads undefined bits, and the format has none. `run.py` now makes inputs of them that can have any value. The solvers of the induction treat them in the same way, which was tried with a small circuit: neither "undefined is always 0" nor "always 1" can be proven.

**The other method found a mistake in the list of faults**, section 4.6: one of them was no fault.

### 4.6 Do the proofs notice anything?

A proof can be true and empty. Three checks run against that. The key situations of each proof, such as a period with a carry, a lost tick or a refused byte, have a `cover` that has to be reachable; not every property has one. And the operators of the RTL are changed one at a time, with the generator of `tb/mutation_test.py`:

| File | Changes that compile | Counterexample | No counterexample |
|---|---:|---:|---|
| `proto_fifo.sv` | 23 | 23 | – |
| `proto_dpll.sv` | 35 | 35 | – |
| `proto_learner.sv`, assignments of the counters, the run lengths and the steps; not the comparisons of the verdict, nor `if` conditions | 108 | 85 | 23 say when a measurement is long enough or begins again, or which edges are counted. That decides how good the answer is, and there is no proof about that |
| `proto_thread.sv`, every line, with four proofs | 593 | 592 | The one left is the wire that carries the number of a signal register; `core` compares it |
| `proto_host_spi.sv` | 147 | 142 | 5 are reset values of the command, the thread and the address, which are written before anything looks at them. They change nothing |
| `proto_race.sv` | 382 | 377 | 5 change nothing: +2 for -2 in a number of two bits, +8 for -8 in one of four, two reset values that are written again before they are read, and a limit of the score where both ways give 15 |
| `do_stream.sv` | 223 | 221 | 2 let an empty ring begin at another place |
| `thread_bridge.sv` | 94 | 92 | 2 are the reset value of the marks, and a mark is written with its word before anybody reads it |
| `rule_dict.sv`, `crc_hunter.sv`, `proto_imem.sv` | 211 | 208 | 3 are reset values of the hunter, which `start` writes again |
| `proto_core.sv`, also its wires | 685 | 683 | 2: the accumulator of the time base, which only the tests look at |
| top level, also its wires | 126 | 124 | 2: the run bits, which it does not use |
| `proto_learner.sv`, only the wires to its time base | 15 | 13 | 2: the accumulator again |

The last three rows are the newest; search 11 below is where they come from. They include every port of every instance, tied to 0 and to 1, and in `proto_core.sv` each signal of a thread taken from the other one. The same exchange of the lanes in `do_stream.sv`, `proto_race.sv` and `rule_dict.sv` is noticed in 104 of 104 cases. For `proto_core.sv` and the top level
no counterexample was searched for if the induction failed, so for most of these changes the evidence is that the proof is lost.

The rows of `proto_core.sv` and the top level are from the version with the SRAM of J9. The six files from `proto_race.sv` to `proto_imem.sv` were run again with J8, and those in the row of `proto_imem.sv` once more with the SRAM of J9, now with the ports of the two macros. Since J8 the generator also exchanges `>` and `>=`; the rows above them do not have these changes.

For `do_stream.sv`, `proto_learner.sv` and 8 changes of `proto_race.sv` "counterexample" means that the induction fails. The way from a reset to the violation is too long to be searched, so nothing shows that it exists.

As long as the `dpll` proof assumed *n* ≤ *d*, two changes went unnoticed, and an earlier version of this paper explained that they make no difference. They do, outside the assumption. It is gone now, and so are they.

The third check is `run.py --faults`: mistakes with a name, such as "a halted thread forgets its errors" or "the run bits are swapped", each of which has to break the proof that is responsible for it. There are 332, of which 71 came with J8, 5 with the SRAM of J9 and 83 with the last seventeen extensions. Most of the others were found by searching for changes that *no* proof would notice, and each search was made on proofs that had passed until then:

| Search | Tried | Passed unnoticed |
|---|---:|---:|
| 1. Second model, asked for faults | 15 | 15 |
| 2. Second model, on the repairs | 5 | 5 |
| 3. First model: each sentence of the table above against the properties behind it | 13 | 12 |
| 4. Second model, on the same version as search 3 | 11 | 11 |
| 5. Second model, on the repairs of 3 and 4 | 8 | 8 |
| 6. First model: again the text against the properties | 21 | 21 |
| 7. Second model, on the repairs of 6 | 12 | 12 |
| 8. Second model, on the proofs of J7 and of the events | 14 | 13 |
| 9. Second model, on the repairs of 8 | 9 | 9 |
| 10. Second model, on the repairs of 9: bridge, dictionary, data objects and their wires | 0 | – |
| 11. By machine, on the same version: the wires to the learner's time base, and the programs exchanged | 14 | 12 |
| 12. Second model, on the version with the bound for a waiting byte: data objects, dictionary, bridge and race | 1 | 0 |
| 13. Second model, the same question about the bridge, the dictionary, the data objects and their wires | 0 | – |
| 14. By machine, on the same version: every condition of an `&&` or `\|\|` in these three units left out | 162 | 7, none of them a hole: five change nothing, two change marks of words that are thrown away in the same clock |
| 15. By machine, the same three units: a signal replaced by a neighbour of the same width, and neighbours exchanged in what is read | 473 | 5, none of them a hole: four change nothing, one changes marks of words that are thrown away |
| 16. Second model, on the version with `receiver` | 0 | – |
| 17. Second model, on the version with `order` and `taker` | 6 | not tried: all six are the reset that waits for the clock, the exception below |
| 18. Second model, the same version, asked also for sentences of ISA.md that no property covers | 0 | – |

"Breaks the proof" is less than it sounds. On `main`, before the proofs of this branch came to it, there were 209 faults. For 203 of them the induction fails, and that can begin in a state that the chip never reaches. So each was searched for a way from the reset to a violation, with one or more of bounded model checking, `abc pdr` and rIC3, and four minutes or more for each try. 181 have one. For the other 28, most of them in `do_stream` and the learner, where such a way takes long, none was found in this time, and nothing says that there is one.
**One fault had none because it was no fault.** "A verdict replaces a leader" left out `!locked` in two places of `proto_race`, and `abc pdr` *proved* the changed race. The learner is never asked while somebody leads, and a winner ends the question, so the two conditions say nothing new. The fault now lets the question outlive a winner as well, which has a counterexample, and the reason is a property, `a_learns_alone`. `run.py --faults` says how many faults it notices only because the induction fails. Today that is 323 of 329.
The nine faults of the newest proofs, `leads`, `early` and the lemmas in `joint`, were searched in the same way. Seven have a way from the reset. For the two in the order of the frames ("a new leader does not wait for the last frame of the old one", "a lane is done with the frame in which it has lost the lead") five engines found none in their time, 14 or 20 minutes each. A simulation did: `test_race_soak` of `tb/test_units.py` begins with a reset, and on both it fails within 6,200 clocks. The six faults for `settle`, `again` and `apart` were searched, too. Four have a way from the reset with bounded model checking and with `abc pdr`. For the two in the ring ("a ring that has refused a byte refuses the next object", "nothing is pushed out of a full ring") neither engine found one in 9 minutes; `test_race_soak` and `test_three_frames_behind_a_burst` fail on both, within 5,200 clocks. The other faults of this branch have not been searched like this.

All but one are noticed now, and none of the new properties found a bug in the RTL. The exception is a reset of the output pins that waits for the clock. The translation for the solver makes every reset wait for the clock, so no proof here can tell the two apart; the test `identity_and_status_after_reset` can, and was tried on this fault. After search 5 this paper said that a sixth would probably find something, too. It did: the text claimed the wiring of `proto_core`, and nothing looked at the wires to the learner and the CRC hunter. Twelve faults in them passed, such as commands taken from the wrong thread. Nine more, in the ALU and in the branches, passed as well; only for the ALU did the paper say so. Search 7 found twelve more on the result of search 6. The worst of them: a gate on the wire between thread and FIFO that drops every byte `00`, without a word, although section 2.1 is about just that. Both sides were proven, and the checker sat on the wrong side of the gate. The reviewer found no such fault in `proto_fifo` and `proto_dpll`, whose proofs fix every output in every clock.
In search 10 the second model found nothing to propose. Search 11 was made on just that version and found **a chip in which each thread runs the program of the other one**, and `core`, `chip` and `joint` passed. The reason is the trick of section 4.2: the program store is replaced by one that returns any word, and so nobody asked whose words they are. `a_store` compares the
two ends of that wire now. Nor had anything been said about the wires between the learner and its time base: both sides were proven, and 11 of the 13 changes between them that matter passed. All are noticed now. That a reviewer finds nothing is no proof, and neither is an empty list from a generator that does not know about wires.
In search 12 the second model named one change, a first lap that begins with an empty slot, so that the learner would never be asked, and explained why every property lets it pass. It was tried, and the proof failed. But only the induction did, at a line that is there for another purpose. `a_lap_begins` now says it directly.
What the proofs are worth is what their properties say, and not the number of them. Search 3 shows how such a gap looks: the paper said "a thread that waits stands still", and what was proven was that its
`pc` does. A waiting `djnz` could count, and a waiting instruction could move its pins.

Search 8 was made on proofs of J7 that had passed, with all covers reached and some fifty named faults noticed. Half of what it found has one cause: **a property that says "only if" and not "if".** "The learner is asked only when every slot has failed" is true of a race that never asks it. So is "a byte is pushed out only if there are 14" of a ring that never pushes one out. The covers did not help, because each of these things still happened
in some other case. The properties are equations now, and that took a second definition of what a try is. The first mutation run then found the same mistake once more, two lines further on: a verdict of the learner that is never installed. It also found that nothing said which slot a thread sees after a reset.

Searches 13 and 14 found no hole in these three units. What was missing was of another kind: **sentences of ISA.md that followed from the proofs, but that no property said.** "An object can have up to 16 bytes, with its CRC" is one, "up to 14 bytes" from before the win another, and that the data objects and the bridge hold the same bytes was true because both are compared with the same operand. They are properties now. Those with a limit were tried with one that is one off,
or has a cover just beyond it, so they are not true by accident.

`leads`, `early` and the ends of a frame in `dict`, which came later, are of this kind as well. They found no bug in the RTL, and the nine faults that came with them show less than the others: for each of them an older property, of `stream`, `bridge` or `race`, fails as well. What is new is the promise, in the words of somebody who uses the chip, and two of its numbers. One of these was wrong at first.
I had written that objects behind the win have to be smaller than those in front of it, 6 bytes instead of 9, "and one more is too much". The proof passed, because it assumed more than it needed. The test on the RTL that was to show the loss did not find one. **A proof says that a limit is enough; only a test or a control on the other side says that it is not too careful.**
Another assumption of the first version, how soon a race decides, had only been read in the RTL. It is an assertion in `joint` now. No second model has seen these three: its quota was used up.

Two other kinds of gaps came back again and again. A checker was bound to a *wire* of `proto_core` and not to the *port* of the instance behind it, so a wrong connection between the two was invisible. And there was a property for what an instruction does, but none for what it leaves alone. The repairs are therefore rules and not single cases:
both ends of each connection are compared, and every register, pin and address may change only by an instruction that is listed for it.

The first version of the timer proof missed 27. It took `ticks` and the window of the Manchester receiver from the RTL instead of defining them itself, so it agreed with every mistake in them.

It happened again when J6 was merged. All proofs passed on the new RTL at once, and one mutant showed why that meant little: with `due = cfg_pll ? pll_tick : expire` changed so that the new time base was never used, `timer` still passed. The checker had left out the clocks with `DPLL` set, because there had been nothing to say about
them. It now says which time base the ticks come from and that both restart together, and `core` proves the wires between the two.

### 4.7 Assumptions that were not true, or not any more

**One went stale.** The proofs of a thread assumed that a thread which runs was cleared in the clock before. That had been true, and `core` proved it. In J7 the race restarts a thread by clearing it in one clock and running it in the next *without ever lowering its run bit*. After the merge `core` failed at just this assertion. The assumption is now "nothing runs in the very first clock", the thread proofs hold with it, and
a cover shows the restart. If the assumption had stood in the thread proofs alone, without its counterpart, all of them would have gone on passing, about a situation that no longer covers the chip.

**One was never proven, and the text said it was.** `stream` and `race` assume things about each other. A comment in the file with these assumptions said that in the proof of `proto_core` all of them are assertions. No proof loaded that file there. Two units that each rely on the other can both be wrong and both be proven. The second model noticed. It also saw that one of the assumptions mentioned an output of the unit under proof, so that a
certain mistake of that unit contradicted the assumption and was left out instead of found. `joint` has both units, any program, and every one of these lines as an assertion. It takes one fact from outside, and `learner` proves that in the same words. No assumption had been false.

**One became false with J8.** `race_contract.sv` said that the lane with the number *l* always has a slot with that parity. With a bridge thread 1 may choose any slot. `do_stream` never needed the line for lane 1, so it is gone there, and `race` proves it for the races where it is true.

## 5. Hostile stimuli

The random boards of `tb/fuzz.py` stay inside the documented limits, so that every failure is a bug. `tb/adversary.py` leaves them. The question is then no longer "is everything right?" but "what is still owed?".

| Attack | Stimulus | What is still owed |
|---|---|---|
| `unknown_baud` | A rate that nobody tells the chip, 9,600 baud to 3 Mbaud, on a line that can be low when the program starts; then bouncing edges, glitches, broken stop bits, and a sender that drifts by 0.5 % | A program measures one training byte: the period is right within -1/8 to +1/4 clock, and every byte arrives |
| `noisy_edges` | Every edge is a burst of up to 7 changes, from 8 % of a bit early to 25 % late, with 1 % clock error | Every byte arrives |
| `line_storm` | Between good bytes: pulses shorter than a clock, noise, breaks, a rate wrong by up to a factor of 8 | Anything during the storm. After 12 bits of rest come a break and a glitch, of which nothing may arrive, and then exactly the bytes that are sent |
| `hostile_learner` | `auto_uart.s` and the learner of the chip behind up to three of: noise, breaks, needles, a square wave, Manchester code, bytes of another rate, cut off in the middle of a bit. Then the true signal, 9 to 130 clocks per bit, from 20 clocks on with pulses of up to one clock on it, and all the time much faster noise on the three pins beside it | It may be wrong for a while. Within 12 blocks of 60 bytes one has to arrive whole, and from then on every byte and nothing else, and the answers have the rate that was measured. If it was measured after the attack, it is the one that follows from the edges on the wire, within an interval that is 0.6 % wide on average; see section 5.4, 5 |
| `hot_shift` | The host stops thread 1 at any clock, in the middle of a bit, and starts another protocol: SPI, I2C, UART of unknown rate, DO frames. An SPI target may start in the middle of a frame | Each protocol that is not broken off again works at once. Before the first one, thread 1 has left the three pins that these programs use driven, and all four flags set. Thread 0 sends a UART stream meanwhile, and none of its start bits moves by a clock |
| `malformed_do` | Frames `AA 55 ID SLOT FLAGS TS16 LEN PAYLOAD CRC8`, damaged in 13 ways, among them a length one above the limit, between sound ones of 5 kinds, such as a frame with a frame in it, and the longest that is allowed. In 40 % of the runs all pauses are whole bits or none, so that a wrong stop bit, if there is one, can throw the receiver out of step | A parser *running on the chip* gives the same verdict for each as an ideal receiver and a parser written from the format, and finds the next good frame |
| `hostile_race` | `examples/race.s` with up to eight rules, UART, clocked links and Manchester. In front of each device a storm on some of the pins that it will use, or another device that is cut off in the middle of a bit and leaves its pins as they are; and among the words of some devices with a CRC or a clock there are damaged ones. Each device lasts as long as the rules of its lane may take to give way. Then the data objects from `uo6` are damaged on their way to `toolchain/do_parser.py` | The right rules lead to the end of each device, no damaged object with a CRC or a clock comes out, and a hole in the data is admitted by flag 3. Every frame has the DO_ID, the mode and the lane of its slot, no frame tells of a loss that has not happened, and its time lies between the SLOT byte of the frame before and its own. With `RACE_AUTO` slot 7 may be the one that leads: section 5.5. The parser loses no whole frame, and takes no damaged one for good but for the 1 in 256 |
| `hostile_bridge` | The storms and broken devices of `hostile_race` in front of `race.s` with the bridge, while `bridge.s` sends by another rule. The host changes that rule near the end of the second device | What has crossed was sent by the device, whole. The last objects of each device leave whole, in order and by the timing of the rule that holds then, and nothing behind them. What is missing in front is explained by the score of docs/ISA.md. Words become visible when the rules lead, neither before nor later |
| `hostile_rules` | Eight rules that nobody has checked: random bits, sound rules with one wrong bit, empty slots whose other three words are sound. `examples/race.s` runs by them on devices and storms, until the host stops one thread or both at any clock. Then it writes sound rules, without a reset, and starts the race again | Nothing is said about who leads by wrong rules. But `uo6` carries whole frames only, with the lane, DO_ID and mode of their slot, no empty slot leads while its lane has others, no byte has more bits than its rule (looked at if the lowest bit comes first), and no rule has changed, except slot 7 to a complete verdict of the learner. The second race is judged as if the chip came out of a reset |
| `hostile_target` | `race.s` with the bridge receives from a sound device, and the host names one to three slots for `bridge.s` that nobody has checked: no *n*, no *d*, *n* > *d*, or words of random bits, with at most 110 clocks for a symbol. Then a sound one | What leaves by the wrong rules is not judged. But thread 1 takes every order within 40,000 clocks, the data objects are right all the time, and from the first object on that finds the bridge empty all of them leave whole, in order and by the timing of the sound rule |
| `hostile_stop` | `race.s` with the bridge receives from one device, and the host stops the chip two to six times and starts it again, without a reset and without loading anything. It waits for a bad moment: half an object in the bridge, words that wait for the win, words that thread 1 has not taken, a frame on `uo6`, a slot that has just won | Two clocks behind a stop the race is off, the bridge is empty and has no marks, and `uo6` is not driven. The next race begins in the first slot with no points. No object with a CRC or a clock crosses that the device has not sent since the last start, and from the first object on that finds the rules found and the bridge empty all of them leave whole, in order and by the timing of their rule |
| `hostile_load` | The host replaces rules in two to eight slots with `examples/rules.s`, 60 and more one after the other, and gives up three in ten of them behind any byte: it stops thread 0 and begins with another rule. Thread 1 reads the same slots all the time, either four words in four clocks, or so slowly that it waits for the host behind every word, and the host is deaf for up to 400 clocks now and then | Each rule that the reader believes by docs/HOST.md, "Replace a rule", was sent by the host, and never an older one behind a newer one. At the end each slot has the last rule that was sent whole |
| `hostile_writers` | The host replaces rules through both threads at once, 60 and more with `rules.s` in thread 0 and 120 and more with a program in thread 1 that reads each word back, each thread in slots of its own | In no clock has a slot half a rule or an older one again, and at the end each has the last rule that was sent. In each of the eight runs of `tests/test_adversarial.py` both threads write in the same clock at least five times. Its controls, a writer that does not read back and one that does not empty the slot first, are noticed |
| `hostile_burst` | `examples/race.s` and one device whose slot leads. Its bytes come every 5 to 20 bits of `uo6`, far faster than it can tell them, and from any byte on, also in the middle of an object, only as fast as docs/FIRMWARE.md allows; objects of 1 to 13 bytes, a clocked link or a UART, and up to three bursts | The slot keeps the lead and nothing is called bad. Frames without flag 3 that follow each other have no hole, neither in them nor between them. From the fourth frame behind a burst on no frame has flag 3, and the data are complete to the end |
| `stalled_host` | Good frames without a pause, but the host stops reading for two or three of them, and mostly starts again just before a byte, where no stop bit gives the damage away | The mutilated frame is not called good, but for the 1 in 256 that 8 bits of CRC allow (at most 1 of 24 runs in `tests/test_adversarial.py`; a parser without the CRC check: at least 5), and the frames after the stall arrive |

On the RTL every register of both threads, all pins and the state of the signal units are compared with the model in each clock, and the FIFO levels of the two threads by turns while the host does nothing.

| Run | Scenarios | Clocks | Failed |
|---|---:|---:|---:|
| RTL in lockstep with the model, `make adversarial` | 96 | 5,283,692 | 0 |
| Model alone, `adversary.py 200 1000`, before the six attacks from `hostile_bridge` to `hostile_burst` were added | 1,600 | 164,171,651 | 0 |
| Model alone, `hostile_bridge`, wide, seeds 5000 to 5095 | 96 | 22,668,965 | 0 |
| Model alone, `hostile_stop`, wide, seeds 0 to 15 | 16 | 2,664,942 | 0 |

The RTL runs are slower, so they leave out the slow lines: `hostile_learner` has 9 to 14 clocks per bit there, `unknown_baud` 150,000 baud and more, `malformed_do` 800,000 and more. The full ranges are those of the model.

These attacks found no bug in the RTL and none in `examples/uart.s`. `hostile_target` found one in `examples/bridge.s`: a slot with *n* = 0 stopped its thread for good (docs/VERIFICATION.md). Together with the reviews they found five limits of `examples/auto_uart.s`, section 5.4, one of the race, section 5.5, and several mistakes in the tests, section 6.

### 5.1 Can these tests fail?

With edges that bounce for 80 % of a bit, or with half a bit of rest instead of 12, they do. Every instruction of the programs `AUTOBAUD` and `DO_GATE` is replaced by a `nop`, one at a time. All are noticed but three, and for those `tests/test_adversarial.py` has the reasons. Three parts of the sweep in section 5.3 are left out in turn, and one of the next devices on the pins notices each; without the fourth, `clrf`, only the check of a flag behind an I2C transfer does. No protocol here would miss every single flag, so the harness also looks for itself, and each flag and pin that is left out is noticed.
Receivers without the check of the stop bit, without the check of the start bit, or that wait for a level and not for an edge fail behind a break or a glitch. Each `push` of `DO_GATE` that does not wait is noticed when the host stops in the right byte. A limit for `LEN` that is one too low or one too high is noticed, too. Six broken bridges are noticed, too. So are four chips on which wrong rules do harm: one that empties a slot whose rules have failed, one that changes a DO_ID, one that tries empty slots, and one on which a lead outlives its race. Three broken versions of the race are noticed: a receiver that takes a low stop bit for good, one that takes a wrong CRC for good, and a leader that is never too silent. So is a parser that skips the whole of a damaged frame. Of the sending side three controls are noticed: `bridge.s` as it was, with one or the other half of its repair left out, and a chip on which the order for the sender reaches the receiver as well.
For `hostile_stop` nine things outlive a stop, one at a time, and each is noticed. One is missing there: an object without room. These links never fill the bridge (at most 13 of 16 words in 40 runs), so the attack cannot meet it; the proof `bridge` and `test_bridge_corners` do.

### 5.2 What an 8-bit CRC is worth

From 40,000 frames for each kind of damage (`python3 tb/adversary.py damage`, on the format alone, not on the chip): single bit errors outside `LEN`, wrong CRCs and cut frames were never accepted. (A cut frame is judged alone here. In a stream it takes the bytes that follow for its own, and then the CRC is right by chance once in 256.) Frames with a wrong bit in `LEN`, with a length that is too short, or with an inserted or a missing byte, got through in up to 0.4 % of the cases, which is what 8 bits can give (1/256).

Two wrong bits are not always noticed either. The polynomial 0x07 has the period 127, so two bits that are 127 apart cancel, and a frame is that long from a payload of 9 bytes on. `test_two_wrong_bits` tries every pair in the bytes between `55` and the end: none gets through with a payload of 0 or 8 bytes, one with 9 and 44 with 16. No odd number of wrong bits and no burst of up to 8 bits gets through, in the order in which the CRC takes them.

**On the wire the order is another one.** The CRC takes the highest bit of a byte first and a UART sends the lowest one first, so wrong bits that are neighbours on the wire, on both sides of a stop bit, can be 16 apart for the CRC. The textbook sentence about bursts says nothing about them. `damage` has the number for `uo6`: wrong data bits that all lie within 9 bit times are always noticed, whatever the frame says and however long it is. Within 10 two patterns are not, and `test_a_disturbance_of_the_wire` finds just these two by trying all. This is without `LEN`, and for wrong data bits only: a wrong start or stop bit is for the serial port to notice.

The larger problem is `LEN`. It is used before the CRC has confirmed it. In a parser without a limit, a frame with one inserted byte made the receiver swallow 66 bytes of what followed, on average. With a limit of 16 bytes for the payload, one instruction in the test program, it was 0.8. An earlier version of this paper asked J7 for such a limit. The chip never sends more than 16, which `stream` proves, so **a receiver should reject a larger `LEN` at once**.
That version also had to guess the CRC. J7 has settled it, polynomial 0x07, highest bit first, from 0, over everything between `55` and the CRC, and the tests, which had guessed the other bit order, now use the one of the chip.

### 5.3 Three things to know for J7 and J8

1. **A protocol change needs a sweep.** A stopped thread leaves its pins driven, its flags set and its FIFOs full. The host has to run a short program that releases them, seven instructions in the test. Without it the next protocol fails. That one knows which pins the programs of the test can leave behind; a general one has to release every pin, and to stop the learner and the CRC hunter, which run on without a thread. A race needs no sweep between its rules: its programs only listen, and the restart clears every register of the thread.
2. **`n` and `d` of the DPLL are not protected.** If a program lowers *d* while a remainder is in the accumulator, there can be a tick in every clock until the remainder is used up. *n* > *d* is outside the contract. ISA.md, section 6, says the same: `tstart` after every change.
3. **The host has no back-pressure, and it pops in two steps.** A bridge between the FIFOs has to make way at both ends, and even then a level that the host has read can be out of date when it pushes. J8 therefore has a FIFO of its own, section 4.4.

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

These are limits of a program and, for the fifth, of the learner. A program can be changed after the chip is made, the learner cannot. RTL and model agree on it, so it is a limit of the method and not a slip in the RTL; docs/ISA.md did not mention it, and does now. The watchdog of J7 does not rely on stop bits alone, it also counts edges. Section 5.5 shows a case in which both are satisfied and the rules are wrong.

### 5.5 When the learner overtakes the dictionary

With `RACE_AUTO` the learner is asked when all rules have failed. In front of a hostile line that happens although the dictionary has the right rule for the next device: the storm has made every slot fail. The verdict then comes from the storm, or from the first symbols of the device, and goes to slot 7. Two things can follow, and RTL and model agree on both.

1. **The same link under another name.** The learner has found the device itself. Its words are as whole as those of the rule in the dictionary, so there is no reason why it should lose the lead. For a UART only the DO_ID is another one. For a clocked link the order of the bits cannot be seen from outside, slot 7 takes the highest first, and a link that sends the lowest first comes out **with its bits reversed**, in frames whose CRC fits.
2. **Wrong rules that nothing contradicts.** In seed 2049 slot 7 was a UART on one pin of a clocked link. Its bytes were all `00`, but most of their stop bits were good, and what a bad one costs, 8 points, eight good ones bring back. The right rule was in slot 1. Slots 1 and 7 belong to the same thread, so as long as slot 7 led it was never tried.

The second has a remedy without a change of the chip. docs/FIRMWARE.md already asked for all UART rules in one lane and all rules with a clock or a CRC in the other. With `RACE_AUTO` the UART lane has to be the odd one, that of slot 7. The same race with the same signal, only with the slot numbers moved, then ends right; `tests/test_adversarial.py` has both halves.
It is no complete remedy. In the odd lane slot 7 cannot keep the right rules from being tried, but it can interrupt them. In another race it took the clock line for a UART, bytes `F0` without end, and stood at 15 points behind the right leader. One damaged word took 8 of that one's 15 points, slot 7 was ahead by more than 4 and led, until the right rules had come round again and had four whole frames.

| 300 races with `RACE_AUTO`, the same signals | UART rules in even slots | in odd slots |
|---|---:|---:|
| Right rules, or slot 7 with the same words, to the end of every device | 300 | 300 |
| A device that slot 7 has kept from its own rule (case 1) | 6 | 3 |

So case 2 is rare: none in these 600, and the one above was the only one in 72 earlier races, 38 of them with `RACE_AUTO`, in which the UART rules could be in either lane. The difference in the second row is too small to be certain. Case 1 does not go away. Who knows all protocols on the line leaves `RACE_AUTO` out, and a host should treat data from slot 7 as a guess.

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

**A fifth round** came with J7. The merge itself was the first test: four of the proofs failed on the new RTL. One checker was not finished, one had the old version number of the chip in it. `core` failed at the assumption of section 4.7 that had become false, and `chip`, which contains the core, failed with it. That is what proofs are for after the day on which they are written.

The proofs of the new units passed soon, and the second model got them with the usual question. Its 14 faults are search 8. It said that all of them would pass; they were tried against the proofs as they were, and 13 did. It also had six findings about the assumptions. Right: that nothing discharged what `stream` and `race` assume of each other, that two assumptions could hide a mistake of the unit under proof, that one did not
hold in a reset, and that the covers of `stream` all relied on one given stimulus. Only in part: that the two units prove each other in a circle. What `do_stream` tells the race comes from its registers alone, so within a clock there is no circle, but nobody had said so, and `joint` makes the question go away.

The same question about the repairs was search 9, with nine more faults, and all nine passed when they were tried. Two of them had been found and repaired by the author while the reviewer was still reading. The other seven had one root. The checker of `do_stream` counted bytes for itself, but *when* a byte leaves, when a frame is fixed and when a lane is done it still asked the RTL, and the
one of `proto_race` had no word about who led last. A checker with a hole of that kind follows the RTL into every mistake. All of these moments are now told from the bytes on the line. This is the same lesson as with `ticks` in the first timer proof, and it had to be learned again for a new unit. Of its remarks about assumptions, three were taken over: two did not hold in a reset, and `joint` had too few covers. Not changed: an assumption
of `host` that mentions a register of the unit under proof, because `chip` has the same line as an assertion about both units together. The repairs of search 9 have not been attacked again, except by the changes of the operators.

Then it got the tests of the race, and named ten mistakes in the model, the parser and the programs that no hostile test would notice. Seven were tried. Five of them are noticed by the attacks now: a time that is always 0, a loss that is told in every frame, a mode that is missing, a register that a clocked receiver does not clear, and a learner that is not told which pin to watch. For the last one the author's first repair did nothing: the noise on the other pins,
which a comment called much busier, was slower than the signal. Trying the fault showed it. The sixth, a lost DO_ID of slot 7, needs a race that slot 7 wins, and is left to one aimed test. The seventh, a guard in the sender of `auto_uart.s`, is not noticed by these attacks, but by an older scenario, "everything in the same few clocks", with each of six seeds. The remaining three, the time after its overflow and two ways to stop a unit, belong to other tests and proofs. The five remarks about the oracles were right.
The worst: as soon as slot 7 had sent a single byte, a device that nobody had received could be excused. It is now only if slot 7 leads when the device ends.

**A sixth round** came with J8. After the merge six of the 35 proofs failed. None of the six had found a bug in the RTL: the specifications did not know the lane that only sends, what a sender reads, the pins that go by role, and the new version number. They have been extended, not weakened. One line had become false, "lane *l* has a slot with this parity": with a bridge thread 1 may
choose any slot. `do_stream` does not need it for that lane, and `race` proves it for all others.

`--faults` had a hole of its own: a proof that fails *without* any fault "notices" every fault. After the merge that would have been true of all six. It now runs each proof on the unchanged RTL first, and gives no verdict if that fails.

The second model was asked again for changes that no proof would notice, and for the first time it named none. It read the files once and ran nothing, so that is weaker evidence than it sounds. It did find the sentence about bit 14 above, and that the learner is not asked if one thread empties the first slot of its lane in the very clock in which the other one begins the race. The proof excludes that case, and says so.

**A seventh round** was the merge with J9, the program store in SRAM. `core` and `imem` had been brought up to it on `main`. The check that each thread gets the words of its *own* store was not there, and it is now. The macro has an input, `A_DLY`, that its datasheet wants at 1. IHP's model works the same with 0: it prints a message and calls `$stop`, and the tests went on and passed. So neither a proof nor a test noticed it. Now both do, `a_dly` in `imem` and a test of its own in `tb/test_core.py`. In the RTL it was right all the time.

**An eighth round** extended the proofs of the data objects, the dictionary and the bridge, and added `hostile_rules`. The generator of `tb/mutation_test.py` had left out three kinds of changes, which nobody had noticed because it counts what it makes and not what it does not: constants in hexadecimal, so all polynomials and the sync bytes; fields at a fixed place; and a single register in a group that is reset together.
docs/VERIFICATION.md has the numbers. The second model read the new proofs and the attack. It was wrong about its one fault, see search 12, and right about a comment, one clock of rest between two frames where there are two, and about holes in the attack: `uo7` was not looked at, slot 7 could become anything, the host always stopped both threads, and bytes lost in the second race were excused.

**A ninth round** looked at the other end of the wire (`receiver`), at stops (`hostile_stop`) and once more at the generator of changes, which now also takes a neighbour's signal for the right one. The left-out conditions had been tried on three units only. On the other files there were 23 that no test had noticed, in the learner, the race, the wiring around them and the host link, nearly all about two things in the same clock. There is a test for each now; docs/VERIFICATION.md has them. The RTL was right each time.
The second model read `receiver` and `hostile_stop`. It found no property that is true for an empty reason, and six gaps in the attack. Four are closed, one of them in part; two, about the registers of a thread behind a stop, are left to the proofs `handshake` and `core`.

**A tenth round** asked what a user of the three units relies on and no property said. The order of the times was one (`order`), what thread 1 collects another (`taker`), and what the CRC of a rule is worth the third. None of them found a bug in the RTL. The faults that were added for them are noticed by older properties as well, so they do not close a hole there; they say directly what had only followed.
That `a_never_back` can fail by itself was tried once: with all other assertions taken out and the new leader sent first, the solver finds the way from the reset to the wrong order, and with the RTL as it is it finds none within the same 280 clocks.
The second model named no new kind of fault and three comments that said more than is proven. One of them called the step of a CRC linear, which nothing had shown; `a_linear` does now.

**An eleventh round** began with the second model. It named no fault, but five sentences of ISA.md that no property covers. One of them led somewhere: "If the race ends, a frame that is being sent breaks off. The parser finds the next one." Every receiver here had been told when a race ends, in the proof as well as in the tests of the times.
A real port is not. If the next race sends within ten bits, the port can still be inside of a byte that nobody has sent, and the first frame can be lost. `resync` proves that ten bits are enough, and `test_a_host_is_not_told_that_a_race_ends` plays it on the model: 110 races with the rest lost no frame, 2 of 25 without it did.
The first version of the proof had a comment that was wrong, that `race.s` leaves `uo6` high between two races. It does not set it at all, and after a reset it is low. ISA.md says so now, and the proof lets the line do anything there.
`told`, the two lines about wrong bits and the one about the level of the bridge say directly what had only followed; their faults are noticed by older properties, too.
The second model has not read the new properties: its quota was used up. So nobody but their author has reviewed `told`, `resync` and the new lines in the checkers of the bridge and the dictionary.
In the same round the last two kinds of changes, wrong names and exchanged neighbours, were tried on the tests for the files outside of the three units. Six of 2,062 showed a gap in the tests and none a fault of the RTL (docs/VERIFICATION.md).

**A twelfth round** looked for a promise without a number, and found "some room on `uo6`" (`enough_8` to `enough_13`), how fast thread 1 has to be (`pace`), and what gets past a CRC. The RTL was right. The first version of `pace` was not: it let thread 1 take its word in the same clock in which the next byte comes, and then a full bridge refuses this byte, as ISA.md says.
The comment in `enough` first said that its numbers were the smallest that hold. The signals that were to show it lost a byte only 2 and 3 bits further down for objects of 10, 12 and 13 bytes, so it does not say that any more. The faults that were added are noticed by older properties, too; that the new ones can fail shows `pace_16`, and for the other one a model whose ring pushes bytes out at 13.
The second model has not read this round either: its quota was still used up.

**A thirteenth round** asked what a user of the three units has to know and no document said: how far thread 1 may fall behind (`lag`), whether anybody can see half a rule (`whole`), and how old a time can be (`age`). The RTL was right, and one use of it was not safe. `rules.s` writes word 0 first, so a load that stops behind it leaves a slot that counts as full, with the new rate and the old pins. Nobody had written that down.
It needs no change of the program: the host sends the rule twice, the first time without a rate (docs/HOST.md, "Replace a rule"). Two of the three checkers were wrong in their first version, and the solver said so: `whole` did not begin with a reset, and `age` went on counting for a time that had left already and took the last frame of a lane for a full one.
The test that stops a load in any clock hardly ever did: nearly all of its stops came when the load was over. The check that it has seen both said so. The second model has not read this round.

**A fourteenth round** went through the sentences that these proofs leave out. `taker` gave up as soon as a program had put a word into the bridge; now it holds if the program has marked its last one. "Its thread stands still meanwhile" had no number (`held`). And `whole` is about the race, which sees a rule at once, while a program reads it word by word (`reread`). The RTL was right.
The first version of `reread` asked for a fifth read in every case. A cover that should have shown why could not be reached: a writer that goes the same way never overtakes a reader that has a word in every clock, so four are enough, and only a slow reader needs the fifth. The faults that were added are noticed by older properties as well; that the new ones can fail show the two controls of `reread`, and for `held` the RTL, which comes within 1 or 2 % of both limits. The second model has not read this round: its quota was used up.

**A fifteenth round** took the exceptions that the fourteenth had left. What a program does to the bridge if it forgets its last mark is over with one object, and no stop is needed (`taker`). The warning about slot 7 in docs/HOST.md was not needed: nobody can have words of two verdicts (`agree`).
And nobody had said when a frame may be empty (`told`). The RTL was right each time. All eight new faults are noticed, but only two of them first by a new line; the others break older ones as well. `agree` needed one more fact about the two units side by side, that only a lane that waits is told that its last frame is out; `joint` proves it from the same file.
Three of the new tests were wrong at first and the chip was not: one asked the bridge for a 17th word, one did not expect a thread that starts again to win again, and one looked at the registers of the thread from before. The second model has not read this round: its quota was used up.

**A sixteenth round** asked what happens when a limit has been broken for a while. `enough` and `pace` begin with a ring or a bridge that is not full, so they said nothing about a signal that had been too fast, or a thread 1 that had been too slow. Now `settle` and `again` say that both recover at once, without running empty, and how much that costs: three frames, and one object. The third question was how far a race can be trusted if somebody writes down all
rules that an unknown CRC could have (`apart`). The answer has an exception that nobody had expected: for one length of a frame, two rules that differ in everything but the polynomial are both right, always. The RTL was right each time. Two controls have to fail (`again_16`, `apart_all`), and for the three frames the RTL needs all three. The attack `hostile_burst` asks the same of the whole way, from the pins through `race.s` to the parser.
Its first version was wrong twice: it took the misread bytes of a UART receiver that had begun in the middle of a byte for an error, and it slowed the device down only between two objects, where no more than one frame tells of a loss. And two of its four controls were not noticed at first, one because the bytes were closer than the table allows but not closer than the line can take, and one because the seeds had no burst that only pushes bytes out.
The changes of the RTL got a new kind, a wire that is a clock late. It found gaps in the tests, docs/VERIFICATION.md has them; the proofs and the RTL were right. The second model has not read this round: its quota was used up.

**A seventeenth round** took three more sentences that were only half said. "Let only one thread write" rules was advice without a way out; there is one without a lock (`checked`). "Thread 1 sends", and nobody had said that it cannot disturb the thread that receives (`twin`, two chips side by side). And "a burst of up to 8 bits" was true in the order of the CRC, not in the order of the wire (`damage`). The RTL was right each time.
And of the three programs that read the data objects only the parser had ever seen the RTL; the demo and the visualizer knew the model. `tests/test_e2e_pipeline.py` gives them what the RTL does on `uo6` (docs/VERIFICATION.md, "From the pins to the three programs"). It was wrong four times before it was right, and the chip was not: it took `overrun` for an error, which docs/ISA.md sets for a tick that nobody wanted, too; it asked for a race of more than 300 µs, a guess, where this one has 258, and the control for the clock had "noticed" its mistake by the same guess; it did not expect the break that `uo6` is before a race; and it took a message of the simulator for an answer. It compares each time with the device now.
The second model has read this round. It listed the assumptions of the three checkers, all of which their comments or the table in section 4 name, and 14 changes of the RTL that the new test would not notice. Each of them breaks the proof of its unit (`bridge`, `dict`, `race` or `stream`, induction). One also belonged into the test: nobody there looked at the flag for more than one object.
The ten new faults were searched for a way from the reset with bounded model checking. Nine have one; for "the sender gets the next slot, too" none was found in 400 s at that time. There is one (next round). The two in the CRC are noticed first by `stream`, whose checker `damage` loads.

**An eighteenth round** looked for what was still only searched up to a depth, or only argued. No proof was: each is an induction, and bounded model checking is left to the controls, which have to fail. Two other things were. The list of changes that make no difference said of four late fields of a rule that the steps of the argument "fit together" had been read, not proven. `late` proves it for all four units at once, and the steps are gone. And "the sender gets the next slot, too" has a way from the reset: thread 1 is started again behind 64 edges of the pins, about 70 clocks, which is further than a search with free inputs had come. With an edge in every clock it takes seconds.
The three new faults have a way from the reset to an output of `late` as well, two of them by a stimulus that was given for the same reason. `tests/test_e2e_pipeline.py` has a race with a bridge now, where that fault is the control, and a disturbed `uo6`.
The second model has read `late` and these tests. It found nothing wrong in the proof: not in its wires, its assumptions or the outputs that it compares. Of its ways in which the tests could pass for a wrong reason three are closed: the counts of damaged and skipped bytes were not compared, an old report could have been read again, and a disturbance of `AA 55` alone is refused without the CRC. Left as they are: only the last quarter of each device is asked for, as in the demo, and the control of the bridge sees that the line is wrong, not why.

**A nineteenth round** asked the same two questions again. There is still no proof that is only searched up to a depth. What was only argued was the rest of the list of changes that make no difference: 175 reasons in words, and for most of them nothing else. `formal/same.py` puts a unit and the changed one side by side, by induction, and proves 123 of them, in eight files. One reason was wrong: `sget` without `done` was said to matter only for a stopped thread, when the bridge is empty. A lane that has lost the lead is held while both threads run, and then the changed chip loses words. The RTL is right, no test had noticed, and one does now. The proof `handshake` had noticed it all along, and the list had explained that away.
The tool had made the same mistake at first, because its author copied the reason into what is compared. The second model found it when it was asked for a change that the tool would wrongly call the same. It also found that the new end-to-end test, a race that is stopped in the middle of a frame, did not count skipped and damaged bytes and would have accepted a clock that stands still between the races; it does not any more. Left as they are: 51 changes, in the host link, `proto_core.sv`, `proto_imem.sv` and the top level, whose outputs differ in clocks in which nobody should look, or that would need two whole chips. But for the four late fields, which `late` has, these are still words.

**A twentieth round** took the host link and the program store out of these 51: 27 more are proven, 150 of 174 together. Their outputs do differ where nobody looks, and to copy that from the reasons would have been the mistake of the last round once more. So the changed host link has an input of its own for what it asks the core, with any value, and it is that of the other one only where both have asked the same question. Six changes that do make a difference have to fail, at an output.
For one entry the reason had said too much: if the host's pop comes a clock late the host gets the same bytes, but a thread that pushes into a full FIFO finds room a clock later. It is not called the same any more, and stays in the list with that reason. All 314 changes of the two files that are not in the list were put to the tool as well: 7 are refused before the proof (six by the frontend, one is a loop), and it proves none of the others the same but for the four of `A_DLY`, a setting of the macro that its model ignores. The proof `imem` asks for that one.
The end-to-end test has a device now that is too fast for `uo6` for a while. Its first version accepted a mark in a frame that had been fixed before the loss, and one of its own controls showed that. The second model has read both. It named two changes of `do_stream.sv` about lost bytes that the new test would pass, because its objects have one byte; the unit proofs notice both. It found no assumption that is neither proven nor in docs/HOST.md, but for one: that the two copies of a store begin with the same words.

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
| A comment, "in the proof of `proto_core` all of it is an assertion", about a file that no proof of `proto_core` loaded | the second model |
| Another "mistake" for `--faults` that changes nothing, and was counted as noticed, because the induction failed in a state that is never reached | a method without induction, which proved the changed RTL |
| Properties that say "only if" where the document says "if and only if" | the second model, and once more the mutation of the RTL |
| A "mistake" for `--faults` that changes nothing: a condition that another one contains | it was missed, and looking for the reason |
| A new test that noticed a change which makes no difference: it had given a lane points without an object, and no chip can be in that state | the list of such changes, which a test must not notice |
| A named fault that replaced another one: two entries of a Python dict with the same title, and the first was gone without a word | counting them. `tests/test_sources.py` does it now |
| Damage to a stream of frames that could not be told from the next good frame, so that a right parser was called wrong | a fresh seed |
| Devices that were too short to be found: the chip had the right rules, four words before the end. The first repair counted edges and forgot the points that a leader needs | fresh seeds, twice |
| Races drawn against the advice of docs/FIRMWARE.md, and a second reading of that advice, which did not go far enough | a fresh seed; the same race with other slot numbers |
| An attack with "empty" slots that nobody could have used if they were tried, and controls that did nothing for that reason | the controls |
| A proof that took 10 to 18 minutes: two solvers were there, and nobody had asked which one is faster | a new property that Yices did not finish in 150 s and Bitwuzla did in 19 |
| Two oracles that were wrong, the chip was right: a pulse of no length counted as an edge, and a break of three bits was not taken for the byte `FC`, which it is | the comparison with the model of the chip |
| D+ and D- the wrong way round in the pinout of `info.yaml`, the page that a board is wired by. The devices of the tests read the program and not the data sheet | the second model, asked for statements that the sources contradict. `tests/test_sources.py` compares them now |

The pattern is the same in most of them. Generated tests and proofs look right and pass; that is what they are optimised for. What helps is a second mechanism that expects them to fail.

## 7. What this does not show

* **No silicon.** The layout has no rule, LVS or timing errors in the three corners of the PDK (README.md), with 0.74 ns left in the slow one. That is an analysis with the models of the PDK, not a measurement. The gate-level tests ran on the routed netlist with these models' delays as well, which shows the paths that the tests use ([VERIFICATION.md](VERIFICATION.md#with-the-delays-of-the-layout)).
* **Metastability** is not modelled. Inputs change at any phase, but a flip-flop always sees a clean level.
* **There is a proof about every file of the RTL, but not of everything in it.** Of the learner only that its numbers are usable, not that its verdict is right. Of the race only that it follows its rules, not that these find the right slot: that is measured, on simulated signals. Of the CRC hunter that it never rules out the right CRC, not how soon it rules out the wrong ones. That a whole program is right is not proven for any program.
* **Ten of the 18 searches for faults that no proof notices have each found some,** the first nine and the eleventh. The tenth, by reading alone and about J7 and J8, found none. The twelfth, once more by reading, named one that they do notice, and the last six, about three of the units, found no new hole. Nothing says that the next one would not find more.
* **The checkers and the model are read from the same ISA.md.** A mistake in that document is a mistake in all of them.
* **Assumptions of the tools:** Yosys and its SystemVerilog frontend translate the RTL for every proof, and no second frontend has checked that. The solvers are two, the methods two only for 20 of the proofs: section 4.5.
* **The learner has met hostile lines on one pin only,** as the rate finder of `auto_uart.s`. Its verdict about several pins (clock, pairs, frames) is tested in `tb/test_units.py`, with sound signals and jitter.
* **Real devices** have not been connected to anything.

## 8. Repeat it

```
python3 formal/run.py                          # all proofs; OSS CAD Suite on the PATH or in $OSS_CAD_SUITE
python3 formal/run.py core --src DIR           # one proof, on another copy of the RTL
python3 formal/run.py --faults                 # 332 known mistakes, each has to break its proof
python3 formal/run.py --engine "smtbmc bitwuzla"    # the same with another solver
python3 formal/run.py race --engine "abc pdr"  # one proof without induction; section 4.5 says for which ones that ends
python3 formal/run.py --mutate timer           # do the proofs notice changes?
python3 formal/same.py                         # changes that are listed as making no difference: do they make none?
cd tb && make -j8 adversarial                  # hostile stimuli, RTL and model in lockstep
python3 tb/adversary.py 200 1000               # many more of them, model only
python3 tb/adversary.py damage                 # the table behind section 5.2
python3 tb/adversary.py pauses                 # the table in section 5.4, 5
python3 -m pytest tests/test_adversarial.py    # with the controls
```

A failing scenario prints its kind and seed, and `adversary.draw(kind, seed)` builds it again, `draw(kind, seed, True)` if it was found on the model. Further reading: docs/ISA.md (instructions), docs/HOST.md (host link), docs/FIRMWARE.md (protocols and their limits), docs/VERIFICATION.md (lockstep, mutation, random boards).
