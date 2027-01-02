# Protocol Catalog

Reference catalog of the serial protocol programs, autonomous protocol-learning units, rule dictionary encodings, cross-protocol bridge/relay pipelines, and binary Data Object (DO) telemetry formats implemented for the 60 MHz dual-thread pin-protocol ASIC.

All instruction counts below are verified directly with `toolchain/asm.py`, and all timing limits, register definitions, and hardware capabilities come directly from `examples/*.s`, `docs/ISA.md`, `docs/FIRMWARE.md`, `docs/HOST.md`, `toolchain/rules.py`, `toolchain/do_parser.py`, and `model/emu_model.py`.

---

## 1. Platform Summary

| Resource | Specification |
|---|---|
| Core clock | 60 MHz (`CLK = 60000000`) |
| Execution model | Two independent threads (`thread 0`, `thread 1`) with 32-bit instructions and 16-bit registers, 1 instruction/clock + event wait |
| Program store | 64 × 32-bit instructions per thread (ISA branch target field supports up to 256) |
| Host interface | SPI Mode 0 MSB-first on `ui[5]` (SCK), `ui[6]` (MOSI), `ui[7]` (CS#), `uo[7]` (MISO); up to 15 MHz write / 10 MHz read in simulation |
| Host FIFOs | 8-byte TX (host → thread) and 8-byte RX (thread → host) per thread |
| Timing hardware | Per-thread 16.8 fractional timer (`per`, `frac`) and rational `n/d` DPLL (`pll_n`, `pll_d`) |
| Line codes (hardware) | Plain levels (`0`), `NRZI` (`1`), `MANCH` (`2`), `USB` (`3`, NRZI + 6-ones bit stuffing) |
| CRC engine (hardware) | Per-thread 32-bit programmable right-shifting LFSR (`polyl`/`polyh`, `crcl`/`crch`) |
| Autonomous signal units | 4-pin `ui[3:0]` protocol learner, 16-hypothesis CRC hunter, 8-slot 64-bit rule dictionary, 2-lane race engine, `uo[6]` DO-frame UART, 16-word thread-to-thread bridge |

> **Pin reservation:** `ui[7:5]` and `uo[7]` belong to the host SPI link. The remaining 20 pins (`ui[4:0]`, `uo[6:0]`, `uio[7:0]`) are available to protocol programs. During an active race, `uo[6]` is driven by the DO-frame UART; during a bridged race (`RACE_ON | RACE_BRIDGE`), `uo[3:0]` are routed by role from thread 1's active rule slot.

---

## 2. Master Program Matrix

All 16 programs in `examples/` assemble with `python3 toolchain/asm.py examples/<file> [-D NAME=VALUE]`:

| Program | Family | Threads | Assembled Instructions (T0 / T1) | Default Pins | Documented Simulation Limit |
|---|---|---|---:|---|---|
| `examples/uart.s` | UART | 0 & 1 | 11 / 12 | TX `uo0`, RX `ui0` | 3 Mbaud, ±3 % clock error |
| `examples/auto_uart.s` | UART + Learner | 0 & 1 | 19 / 28 | TX `uo0`, RX `ui0` | 9–130 clk/bit (6.6 Mbaud–460.8 kbaud) |
| `examples/learn.s` | Signal Learner | 0 | 19 / 0 | `ui0`–`ui3` (listen only) | ≥ 4 clk/symbol (15 Mbit/s) |
| `examples/rules.s` | Rule Loader | 0 | 22 / 0 | none (configures `uo6` baud) | — |
| `examples/race.s` | Multi-Protocol Race | 0 & 1 (or 0 with `BRIDGE=1`) | 63 / 63 (63 / 0) | `ui0`–`ui3` in, `uo6` DO out | UART 5 Mbaud, clocked 5 MHz (8b) / 4 MHz (1b), Manchester 6 Mbit/s |
| `examples/bridge.s` | Cross-Protocol Bridge | 1 (paired with `race.s -D BRIDGE=1`) | 0 / 64 | `ui0`–`ui3` in, `uo0`–`uo3` out, `uo6` DO | Same receiver limits; objects ≤ 16 B (incl. CRC), words ≤ 8 b |
| `examples/inline_stamp_relay.s` | Cut-Through Relay | 0 & 1 | 32 / 39 | `ui0`–`ui2` in, `uo0`–`uo2` out | Clock in ≤ 4 MHz (5 MHz found); clock out faster than in |
| `examples/spi_controller.s` | SPI | 0 | 23 / 0 | SCK `uo0`, MOSI `uo1`, CS# `uo2`, MISO `ui0` | SCK ≤ 10 MHz (`clk/6`); gapless ≤ 6 MHz (`clk/10`) |
| `examples/spi_target.s` | SPI | 1 | 0 / 25 (`CPHA=0`) or 0 / 21 (`CPHA=1`) | SCK `ui1`, MOSI `ui2`, CS# `ui3`, MISO `uio4` | SCK ≤ 5 MHz (`clk/12`) |
| `examples/i2c_controller.s` | I2C | 0 | 33 / 0 | SDA `uio0`, SCL `uio1` | 1 MHz Fast-Mode Plus, clock stretching |
| `examples/i2c_target.s` | I2C | 1 | 0 / 49 | SDA `uio2`, SCL `uio3` | 1 MHz Fast-Mode Plus, stretches SCL when host stalls |
| `examples/ethernet.s` | 10BASE-T Ethernet | 0 & 1 | 44 / 29 | TX `uo0`/`uo1`, RX `ui0`, DV `uo2` | 10 Mbit/s, edges up to ±8 ns, ±3 % bit rate |
| `examples/usb_ls.s` | USB Low-Speed | 0 & 1 | 46 / 61 | DM `uio0`, DP `uio1` | 1.5 Mbit/s, ±3 % rate (±1.5 % with 100 ns edge jitter) |
| `examples/can_bus.s` | CAN 2.0A / 2.0B | 0 & 1 | 54 / 64 | TX `uo0`, RX `ui0` | 1 Mbit/s, 300 ns propagation, ±0.8 % clock error |
| `examples/jtag_tap.s` | JTAG (IEEE 1149.1) | 0 & 1 | 18 / 56 | Ctrl `uo0`–`uo2`/`ui0`; TAP `ui1`–`ui3`/`uio4` | Controller ≤ 4 MHz; TAP ≤ 2.5 MHz (`clk/24`) |
| `examples/ps2_host.s` | PS/2 | 0 | 63 / 0 | CLK `uio0`, DATA `uio1` | Device clock 10–16.7 kHz |

> Controller and target programs for SPI and I2C use disjoint threads and pins, so both ends can be loaded into the chip simultaneously.

---

## 3. Protocol Profiles by Family

### 3.1 Asynchronous Serial (UART)

* **`examples/uart.s`** — Full-duplex 8N1 UART.
  * **Configurable `.equ`:** `CLK` (`60000000`), `RATE` (`115200`), `TX` (`uo0`), `RX` (`ui0`).
  * **Host contract:** Push bytes to thread 0 TX FIFO to transmit back-to-back; pop received bytes from thread 1 RX FIFO. Bytes with a low stop bit are dropped; `rxovf` indicates host FIFO overflow.
* **`examples/auto_uart.s`** — Rate-blind full-duplex 8N1 UART driven by the hardware learner and rational `DPLL` time base.
  * **Configurable `.equ`:** `TX` (`uo0`), `RX` (`ui0`).
  * **Behavior:** Thread 1 arms `learn` on `RX`, waits for a credible plain-levels verdict (`~180` edges / `~50` bytes), signals thread 0 via shared flags `1` (rate known) and `2` (rate updated), and waits for 11 consecutive high bit times, sampled twice per bit, to establish byte alignment. Then it receives with `unit_n`/`unit_d` in its rational time base. A framing error (low stop bit) triggers re-learning.
  * **Caveats:** 1 or 2 stop bits are supported; 1.5 stop bits (inter-byte pauses near 0.5 symbol) are not supported.

### 3.2 Synchronous Clocked Buses (SPI & I2C)

* **`examples/spi_controller.s`** — SPI master supporting modes 0–3, MSB-first, 1–255 bytes per frame.
  * **Configurable `.equ`:** `CLK`, `RATE` (`1000000`), `CPOL` (`0`), `CPHA` (`0`), `SCK` (`uo0`), `MOSI` (`uo1`), `CS` (`uo2`), `MISO` (`ui0`).
  * **Host contract:** Host writes frame length `n` (`1..255`) followed by `n` transmit bytes; host receives `n` MISO bytes. SCK automatically pauses if the host FIFO stalls.
* **`examples/spi_target.s`** — SPI slave supporting modes 0–3, MSB-first.
  * **Configurable `.equ`:** `CPOL`, `CPHA`, `SCK` (`ui1`), `MOSI` (`ui2`), `CS` (`ui3`), `MISO` (`uio4`, must be `uio`), `SELECTED` (`0`, shared flag).
  * **Host contract:** Host pre-loads reply bytes (`0xFF` transmitted if empty); every complete 8-bit word received is pushed to the host. `MISO` is released (`z`) whenever `CS#` is high. Requires `CS#` low ≥ 6 clocks before the first SCK edge and high ≥ 8 clocks between frames.
* **`examples/i2c_controller.s`** — Single-controller open-drain I2C master supporting Standard (100 kHz), Fast (400 kHz), and Fast-Mode Plus (1 MHz) with clock stretching.
  * **Configurable `.equ`:** `CLK`, `RATE` (`400000`), `SDA` (`uio0`), `SCL` (`uio1`), `HOLD` (`18`), `START` (`0`), `STOP` (`1`).
  * **Host contract:** 2 bytes in per bus byte (`command` with bit 0 = START/repeated START, bit 1 = STOP, bit 7 = 9th bit `1` release / `0` ACK; then `data`, `0xFF` for read) and 2 bytes out (`bus byte`, `9th bit` where `0` = ACK).
* **`examples/i2c_target.s`** — 7-bit addressed open-drain I2C target with read/write support and automatic SCL stretching.
  * **Configurable `.equ`:** `ADDR` (`0x42`), `SDA` (`uio2`), `SCL` (`uio3`), `SETUP` (`8`), `WANTED` (`1`, shared flag).
  * **Host contract:** Host receives written payload bytes (address byte stripped) and supplies read bytes when `WANTED` is set. START, repeated START, and STOP are detected during every non-driven bit.

### 3.3 High-Speed Framed, Differential & Stuffed Buses (Ethernet, USB, CAN)

* **`examples/ethernet.s`** — Full-duplex 10BASE-T Ethernet PHY framing (Manchester, 10 Mbit/s, CRC-32 FCS, 9.6 µs IFG, 16 ms Normal Link Pulses).
  * **Configurable `.equ`:** `CLK`, `RATE` (`10000000`), `TX` (`uo0`), `TXN` (`uo1`, must be `TX ^ 1`), `RX` (`ui0`), `DV` (`uo2`), `GAP` (`576`), `LINK` (`1667`), flags `LATE=0`, `GOOD=1`, `BAD=2`.
  * **CRC:** `poly = 0xEDB88320`, init all-ones, sent inverted; valid received frame leaves `0xDEBB20E3`.
  * **Host contract:** Thread 0 reads 16-bit little-endian frame length then payload bytes (padded to 60 B by host) and appends preamble, SFD (`0xD5`), FCS, and 300 ns end-of-frame idle. Thread 1 outputs bytes from destination MAC through FCS, raises `DV` during the frame, and sets `GOOD` or `BAD`. Requires external line driver, transformer, and RX comparator.
* **`examples/usb_ls.s`** — USB 1.5 Mbit/s Low-Speed packet transceiver (`NRZI` + 6-ones bit stuffing, SYNC `0x80`, CRC-5 tokens, CRC-16 data, SE0 EOP, keep-alive).
  * **Configurable `.equ`:** `CLK`, `RATE` (`1500000`), `DM` (`uio0`), `DP` (`uio1`, must be `DM ^ 1`), `LATE` (`0`).
  * **CRCs:** Token CRC-5 `poly = 0x14` (residue `0x06`); Data CRC-16 `poly = 0xA001` (residue `0xB001`), both init ones and sent inverted.
  * **Host contract:** Thread 0 takes length (`0` = keep-alive EOP, `1` = handshake PID, `3` = token PID + 11-bit addr/ep, `1+n` = data PID + payload). Thread 1 emits `(1, byte)` pairs from PID through CRC, terminated by `2` (intact) or `3` (corrupt/overflow). Host handles higher-layer USB protocol and turnaround timing.
* **`examples/can_bus.s`** — CAN 2.0A (11-bit ID) and CAN 2.0B (29-bit ID) data and remote frames with 5-bit stuffing, CRC-15 (`poly = 0x4CD1`, init zeros, non-inverted), bitwise arbitration, and ACK slot generation.
  * **Configurable `.equ`:** `CLK`, `RATE` (`500000`), `TX` (`uo0`, fixed to `uo0`), `RX` (`ui0`), `CRC15` (`0x4CD1`), `LATE` (`18`), `SENDING` (`0`).
  * **Host contract:** Thread 0 takes bit count (SOF through last data bit) and MSB-aligned bytes, and returns `0` (ACKed), `1` (no ACK), or `2` (arbitration lost / bus mismatch). Thread 1 outputs `(1, byte)` pairs followed by `2` (intact, triggers ACK unless `SENDING`) or `3` (error). No error frames, error counters, or automatic retries.

### 3.4 Debug & Peripheral Buses (JTAG & PS/2)

* **`examples/jtag_tap.s`** — IEEE 1149.1 JTAG controller (thread 0) and full 16-state TAP controller (thread 1).
  * **Configurable `.equ`:** `CLK`, `RATE` (`1000000`), controller `TCKO=uo0`, `TMSO=uo1`, `TDIO=uo2`, `TDOI=ui0`; TAP `TCK=ui1`, `TMS=ui2`, `TDI=ui3`, `TDO=uio4` (must be `uio`), `IDH=0x1CA5`, `IDL=0xF00D`, `IR_ID=2`, `IR_USER=8`.
  * **TAP instructions (4-bit IR):** `2` selects 32-bit `IDCODE`, `8` selects 8-bit host-backed `USER` register, all other opcodes select 1-bit `BYPASS`.
* **`examples/ps2_host.s`** — Bidirectional open-drain PS/2 host for keyboards/mice with odd parity (`polyl = 1`, `crc1`), device-generated clock, and 1 ms / 15 ms timeouts.
  * **Configurable `.equ`:** `CLK`, `PCLK` (`uio0`), `PDAT` (`uio1`).
  * **Host contract:** Push command bytes to send to device; receive 2-byte status tuples: `(1, byte)` valid device byte, `(3, byte)` parity/stop error, `(2, byte)` host command ACKed, `(4, byte)` NACK / timeout / aborted.

### 3.5 Autonomous Discovery, Multi-Protocol Race, Bridge & Inline Relay

* **`examples/learn.s`** — Host-controlled front-end to the `ui[3:0]` hardware learner. Host sends `1 + 16*mask` (`LEARN_ARM`) or `2` (`LEARN_STOP`); thread 0 returns 8 bytes: `learn` (16-bit LE), `roles` (8-bit), `pairs` (16-bit LE), `unit_n` (8-bit), `unit_d` (16-bit LE).
* **`examples/rules.s`** — Loads the 8-slot rule dictionary (persists across thread stops, cleared on `rst_n`) and sets the `uo[6]` DO UART divider (`BIT - 1`, default `BIT = 20` → 3 Mbaud). Expects 9 bytes per slot matching `toolchain/rules.py` output: `[slot, rule_d_lo, rule_d_hi, rule_n_lo, rule_n_hi, rule_line_lo, rule_line_hi, rule_frame_lo, rule_frame_hi]`.
* **`examples/race.s`** — Universal 63-instruction receiver running in both threads (even slots on lane 0 / thread 0, odd slots on lane 1 / thread 1). Supports UART (5–8b LSB or 8b MSB), clocked links (1–8b with active-low frame pin), and Manchester bursts (8b + sync header + optional CRC). During a race, pins are remapped by role (`ui0` = data, `ui1` = clock, `ui2` = frame, `ui3` = partner data). Winning lane's confirmed bytes stream out autonomously on `uo[6]` as binary DO frames.
  * **Recommended slot allocation:** Place UART rules in one lane (and specifically in **odd** slots when `RACE_AUTO` is enabled, since slot 7 belongs to the learner) and clocked/CRC rules in the other lane. Note that behind noise, slot 7 can take the lead even when a dictionary rule also matches, and for an unknown clocked link the learner cannot infer bit order (so an LSB-first clocked link arrives bit-reversed unless specified in a dictionary rule).
* **`examples/bridge.s`** — Autonomous protocol translator running on thread 1 alongside `race.s -D BRIDGE=1` on thread 0. Confirmed objects cross the 16-word `thread_bridge` atomically (an 8- or 16-bit CRC that `race.s` has checked, which it does for Manchester, is stripped by hardware) and are retransmitted on `uo[3:0]` (role-mapped) using any target rule slot (changeable dynamically by pushing a slot number from the host).
* **`examples/inline_stamp_relay.s`** — Cut-through clocked-link relay (`ui0`–`ui2` → `uo0`–`uo2`). Thread 0 receives MSB-first bytes with X.25 CRC-16 (`0x8408`, init ones, inverted, residue `0xF0B8`), buffers 2 trailing bytes so the incoming CRC is never forwarded, timestamps frame arrival using `sget z, now`, and forwards payload + 16-bit big-endian timestamp + fresh CRC-16 via thread 1. Damaged or truncated frames emit a non-inverted (guaranteed-invalid) CRC so downstream receivers discard them.

---

## 4. Rule Dictionary Encoding (`toolchain/rules.py`)

Each of the 8 dictionary slots (`0..7`) stores four 16-bit words (`64 bits` total):

| Word | Register | Bits 15:12 | Bits 11:8 | Bits 7:0 |
|---|---|---|---|---|
| 0 | `rule_d` | `d` (16-bit denominator; symbol length = `d / n` clocks; `0` = empty slot) | | |
| 1 | `rule_n` | `DO_ID` (bits 15:8, 0–255) | | `n` (bits 7:0, 1–255) |
| 2 | `rule_line` | `bits & 15` (`0` means 16) | `11:10` line code, `9:8` redundancy mode | Pin roles (`ui0` in `1:0` … `ui3` in `7:6`: `0` quiet, `1` clock, `2` data, `3` frame) |
| 3 | `rule_frame` | `15` datainv, `14` clkinv, `13` msb, `12` crc_en | `11:10` CRC poly, `9` init ones, `8` inverted | `7:0` sync header (Manchester) |

### Supported CRC Rules in `rule_frame[12:8]`

| `rules.py` name | Poly index (`11:10`) | Reversed `polyl` | Width | Residue (if `+inv`) |
|---|---:|---|---:|---|
| `crc5` | `0` | `0x14` | 5 | `0x06` |
| `crc8` | `1` | `0xE0` | 8 | `0xCF` |
| `crc15` | `2` | `0x4CD1` | 15 | `0x300B` |
| `crc16` | `3` | `0x8408` | 16 | `0xF0B8` |

Append `+ones` (all-ones initial remainder) and/or `+inv` (inverted transmitted CRC) as needed, e.g. `crc16+ones+inv`.

### Example `toolchain/rules.py` Recipes

```bash
# Slot 0: 115200 baud 8N1 UART on ui0, DO_ID 0x10
python3 toolchain/rules.py "slot=0 rate=115200 pins=data mode=single code=levels do=0x10"

# Slot 1: 1 MHz clocked link (ui0=data, ui1=clock, ui2=frame), MSB-first, DO_ID 0x21 (rate counts symbols, and a clock period has two)
python3 toolchain/rules.py "slot=1 rate=2000000 pins=data,clock,frame mode=clocked msb do=0x21"

# Slot 2: 1 Mbit/s Manchester bursts with SFD 0xD5 and X.25 CRC-16, DO_ID 0x32 (rate counts symbols, and a Manchester bit has two)
python3 toolchain/rules.py "slot=2 rate=2000000 pins=data mode=single code=manchester sync=0xD5 crc=crc16+ones+inv do=0x32"

# Slot 7 with RACE_AUTO: left empty (rule_d = 0) for the learner's verdict, with only its DO_ID 0x70.
# toolchain/rules.py always makes a complete rule, which would race like any other, so send these nine bytes to examples/rules.s (shown decoded here)
python3 tools/protocol_visualizer.py rule-decode --bytes 07 00 00 00 70 00 00 00 00
```

---

## 5. Binary Data Object (DO) Wire Format (`uo[6]`)

During any active race (`RACE_ON`), `do_stream.sv` serializes confirmed objects on `uo[6]` as 8N1 UART frames (default `baud = 19` → 20 clocks/bit = 3 Mbaud at 60 MHz):

```
+------+------+-------+------+-------+-------+-------+-----+--------------------+-------+
| 0xAA | 0x55 | DO_ID | SLOT | FLAGS | TS_LO | TS_HI | LEN | PAYLOAD (0..16 B)  | CRC-8 |
+------+------+-------+------+-------+-------+-------+-----+--------------------+-------+
  sync   sync   type    0..7   bits   us[7:0] us[15:8] len   value (LEN bytes)    SMBUS
```

* **Header size:** 8 bytes (`SYNC` through `LEN`); **trailer:** 1 byte (`CRC-8`); total wire size = `9 + LEN` bytes (`9..25` bytes).
* **CRC-8/SMBUS:** Polynomial `0x07`, initial value `0x00`, MSB-first, computed over `DO_ID .. PAYLOAD[-1]` (all bytes after `AA 55`). Published check value: `crc8(b"123456789") == 0xF4`.
* **Timestamp (`TS`):** 16-bit little-endian microsecond counter (`cycles // 60 & 0xFFFF`). For normal frames, records the good report of the first object in the frame; for `won` or `lost_lead` frames, records when the lead was gained or lost (`lost_lead` wins if both are set). `toolchain/do_parser.py` unwraps overflows into a monotonic `time` field provided consecutive frames are ≤ 65.535 ms apart.
* **Buffer limits:** 16-byte ring per lane; up to 14 bytes are retained while no frame of that lane is being sent, before the win and after it (older bytes evicted with `FLAGS.lost` set); up to 16 bytes fit from the `SLOT` byte of its frame to the end, and what does not fit then is lost, also with `FLAGS.lost`.

### `FLAGS` Byte Bitfield

| Bit(s) | Mask | Name | Meaning |
|---:|---|---|---|
| `0` | `0x01` | `won` | First frame emitted since this slot won the race |
| `1` | `0x02` | `lost_lead` | Final frame: this slot has lost the lead |
| `2` | `0x04` | `lane` | Lane / thread that produced the frame (`0` or `1`) |
| `3` | `0x08` | `lost` | One or more bytes were dropped for lack of buffer space since the last frame |
| `4` | `0x10` | `merged` | Payload contains bytes from more than one good report |
| `5` | `0x20` | `errors` | At least one bad report occurred since the last frame |
| `7:6` | `0xC0` | `mode` | Redundancy mode of the slot's rule: `0` single, `1` clocked, `2` differential, `3` redundant |

---

## 6. Hardware Learner, CRC Hunter & Thread Bridge Reference

### 6.1 Protocol Learner (`proto_learner.sv`, `ui[3:0]`)

Observes `ui[3:0]` post-synchronizer with a 2-clock glitch filter and transitions through `IDLE → FIND → TMIN → AVG → MEAS → EVAL → IDLE` (~180 edges of the busiest pin plus 11 evaluation clocks):

| Classification | Hardware Decision Rule (`docs/ISA.md`, section 6) |
|---|---|
| `mode = 1` (`clocked`) | Busiest pin lasts 1 symbol on one level with ≤ 1/16 exceptions; partner is not `frame`, has ≥ 8 edges, and ≥ 5/8 fall in the same clock level |
| `mode = 2` (`differential`) / `3` (`redundant`) | Two pins with ≥ 32 edges each, neither > 2× the other's edges, and ≥ 3/4 of edges yield opposite levels (`differential`) or equal levels (`redundant`) |
| `mode = 0` (`single`) | None of the above |
| `role = frame` | ≥ 15/16 of busiest pin's edges fall within one level of this pin, and it has ≤ 1/4 as many edges |
| `code = 2` (`manchester`) | Runs of 1 and 2 symbols, ≥ 1/8 are 2-symbol runs, ≤ 1/16 are > 2 symbols (pauses excluded); symbol = half-bit |
| `code = 3` (`usb`) | After a pause of ≥ 10 symbols, every burst starts with 6 single-symbol runs followed by a longer run (SYNC); single pulses between pauses ignored |
| `credible` (`learn[8]`) | ≥ 16 edges, ≥ 1/8 single-symbol runs, at least one complete run < 2¹⁶ clocks measured, and first average had ≥ 4 runs or ≥ 2¹⁵ clocks |

**Documented limits:** Minimum symbol length is 4 clocks (15 Mbit/s), 3 clocks per Manchester half-bit, 6 clocks for USB, 8 clocks for the shorter phase of an I2C clock. Plain NRZI without a USB SYNC is reported as `levels` (`0`).

### 6.2 CRC Hunter (`crc_hunter.sv`)

Evaluates 16 hypotheses simultaneously (`index = 4*p + 2*ones + inverted`) on the decoded `in` bit stream of thread 0 or thread 1:

| Index | Key | Polynomial (`poly`) | Init | Sent |
|---:|---|---|---|---|
| `0..3` | `crc5[+ones][+inv]` | `0x14` (CRC-5, USB token) | 0 / ones | as-is / inverted |
| `4..7` | `crc8[+ones][+inv]` | `0xE0` (CRC-8, poly `0x07`) | 0 / ones | as-is / inverted |
| `8..11` | `crc15[+ones][+inv]` | `0x4CD1` (CRC-15, CAN) | 0 / ones | as-is / inverted |
| `12..15` | `crc16[+ones][+inv]` | `0x8408` (CRC-16, CCITT / X.25) | 0 / ones | as-is / inverted |

> USB data CRC-16 (`0xA001`) and Ethernet CRC-32 (`0xEDB88320`) are handled directly by the per-thread CRC register rather than the 16-hypothesis hunter.

### 6.3 Thread-to-Thread Bridge (`thread_bridge.sv`, `docs/ISA.md`, section 8)

16-word FIFO from thread 0 to thread 1 used by `examples/bridge.s` (with `race.s -D BRIDGE=1`) and `examples/inline_stamp_relay.s`:

| Register | No. | Access | Meaning |
|---|---:|---|---|
| `bridge` | `12` | T0 write / read | Write `7:0` byte + bit `8` (`BRIDGE_LAST`) outside a race; read current occupancy (`0..16`) |
| `bridge` | `12` | T1 read | Pops next word: bit `15` valid, bit `14` discontinuity/drop preceding this word, bit `8` last byte of object, `7:0` byte (`0` when empty) |
| `now` | `13` | read | 16-bit microsecond counter at 60 MHz (`cycles // 60 & 0xFFFF`), shared with DO timestamps |
| `t_cfg` | `27` | read | Derived transmitter `cfg` for the active rule slot of the thread that reads it, with a bridge thread 1 (`DPLL`, line code, `CRC_TX`, `CRCINV`, `TXMSB`, bit `5` = clocked) |
| `t_shift` | `28` | read | Left-shift amount in `osr` (`16 - bits` if MSB-first, else `0`) |
| `t_crc` | `29` | read | CRC bit width for the same slot (`0` if none) |

During `RACE_ON | RACE_BRIDGE`, only thread 0 receives (even slots) while thread 1 transmits on role-mapped `uo[3:0]`; confirmed objects cross atomically, an 8- or 16-bit CRC is stripped by hardware if the report has `RACE_PROOF`, and objects that fail or overflow are discarded whole without partial leakage.

---

## 7. Visualization & Analysis Workflows (`tools/protocol_visualizer.py`)

`tools/protocol_visualizer.py` combines `toolchain/do_parser.py`, `toolchain/rules.py`, and `model/emu_model.py` (`Learner`, `CrcHunter`, and `Rules`) into a single offline CLI and interactive REPL producing both ASCII and self-contained HTML reports (inline SVG + CSS + vanilla JS, zero external network assets).

### Decode & Visualize a Captured `uo[6]` DO Stream

```bash
# Raw binary capture -> ASCII timeline + reassembled streams + frame TLV dissection + uo[6] 8N1 waveform + offline HTML report
python3 tools/protocol_visualizer.py analyze capture.bin \
    --rule "slot=0 rate=115200 pins=data do=0x10" \
    --rule "slot=1 rate=2000000 pins=data,clock,frame mode=clocked msb do=0x21" \
    --streams --frame 0 --frame-wave \
    --html timeline.html \
    --json-out summary.json

# Filter by DO_ID, lane, slot, mode, flag, time window, or payload hex/ASCII substring
python3 tools/protocol_visualizer.py analyze capture.bin --do-id 0x21 --min-us 2000 --max-us 3500 --search deadbeef

# Inspect declared signals, widths, timescale, and time span of any IEEE 1364 VCD dump
python3 tools/protocol_visualizer.py vcd-info sim_dump.vcd --json-out vcd_signals.json

# Demodulate a sampled 8N1 uo[6] digital logic trace (JSON/CSV or IEEE 1364 VCD) into binary DO TLV frames
python3 tools/protocol_visualizer.py analyze uo_trace.json \
    --format uart --bit-clocks auto --bit-index 6 --html timeline.html
python3 tools/protocol_visualizer.py analyze sim_dump.vcd \
    --format vcd --signal uo_out[6] --clock clk --bit-clocks auto --html timeline.html
# Combined single-VCD analysis: decode uo[6] DO frames, learn ui[3:0], and verify bridged uo[3:0] in one HTML report
python3 tools/protocol_visualizer.py analyze sim_dump.vcd \
    --format vcd --signal uo_out[6] --ui-signal ui_in[3:0] --bridge-signal uo_out[3:0] \
    --clock clk --bit-clocks auto --html combined.html
# Clockless logic-analyzer VCD resampled uniformly every 10 VCD ticks
python3 tools/protocol_visualizer.py analyze logic_dump.vcd \
    --format vcd --signal uo6 --clock "" --sample-period 10 --bit-clocks 20 --html timeline.html

# Pipe directly from toolchain/do_parser.py --json
python3 toolchain/do_parser.py --json capture.bin | \
    python3 tools/protocol_visualizer.py analyze - --format json --html timeline.html
```

### Run Assembled `race.s` / `bridge.s` Simulations, Learner, CRC Hunter & Rule Decoder

```bash
# Run real assembled examples/race.s (and optional examples/bridge.s) on model/emu_model.Emu,
# capturing uo[6] DO frames + ui[3:0] learner verdict + bridged uo[3:0] verification + IEEE 1364 VCD + offline HTML report
python3 tools/protocol_visualizer.py simulate \
    --signal uart --payload "HELLO-RACE-ASIC!" --unit 20 --baud-clocks 20 \
    --vcd-out sim_race.vcd --html sim_race.html --json-out sim_race.json
python3 tools/protocol_visualizer.py simulate \
    --rule "slot=0 clocks=20 pins=data mode=single code=levels do=0x51" \
    --rule "slot=1 clocks=16 pins=data,clock,frame mode=clocked msb do=0x52" \
    --signal uart --payload "BRIDGE-UART-TO-SPI-TEST!" --unit 20 --bridge-to 1 --html bridge_sim.html
python3 tools/protocol_visualizer.py simulate --signal manchester --unit 20 --baud-clocks 20 --html manch_sim.html
# Autonomous unknown-protocol discovery via RACE_AUTO (installs learned rule into slot 7 and streams DO frames)
python3 tools/protocol_visualizer.py simulate --auto --auto-do-id 0x70 --signal spi --unit 20 --baud-clocks 20 --html auto_sim.html

# Analyze a recorded 4-pin ui[3:0] sample file (VCD bus, bit-select/slice, or comma-separated pins; JSON array/object; or CSV)
python3 tools/protocol_visualizer.py learn samples.json --html learned.html
python3 tools/protocol_visualizer.py learn sim_dump.vcd --signal ui_in[3:0] --clock clk --html learned.html
python3 tools/protocol_visualizer.py learn logic_la.vcd --signal mosi,sck,cs,- --clock clk --html learned.html
python3 tools/protocol_visualizer.py learn sim_dump.vcd --signal ui_in[2],ui_in[0],ui_in[1],- --clock clk --html learned.html
python3 tools/protocol_visualizer.py learn edge_only.vcd --signal ui_in --clock "" --sample-period 10 --html learned.html

# Synthesize and learn built-in signals (uart, spi, manchester, rs485, redundant, usb, silent)
python3 tools/protocol_visualizer.py learn --demo spi --unit 16 --html spi_learn.html --json-out spi_verdict.json

# Run the 16-hypothesis hardware CRC hunter on hex or bitstring frames
python3 tools/protocol_visualizer.py crc --hex b1d65dd1 4e29a3d9 f0aa555a 35cc96db --html crc.html

# Decode four 16-bit rule dictionary words or 9-byte examples/rules.s payloads (from toolchain/rules.py)
python3 tools/protocol_visualizer.py rule-decode 0c35 1006 8002 0000 --slot 0
python3 tools/protocol_visualizer.py rule-decode --bytes 00 35 0c 06 10 02 80 00 00

# Full end-to-end demo (multi-protocol DO race + SPI learner waveform)
python3 tools/protocol_visualizer.py demo --signal spi --html demo_report.html --json-out demo_summary.json
```

### Interactive Exploration REPL

```bash
python3 tools/protocol_visualizer.py interactive
```

Supported REPL commands: `demo`, `load <path> [auto|bin|hex|json|uart|vcd] [bit_clocks|auto] [bit_index] [signal] [clock] [sample_period]`, `rule <spec>`, `rules`, `rule-decode <w0> <w1> <w2> <w3> | --bytes <hex...>`, `summary`, `streams [width]`, `timeline [width]`, `frame <idx>`, `frame-wave <idx>`, `filter [lane=.. slot=.. do=.. mode=.. flag=.. min_us=.. max_us=.. text=.. | clear]`, `learn <kind|path> [unit|signal] [clock] [sample_period]`, `simulate [uart|spi|manchester|rs485|redundant] [unit=N] [baud=N] [bridge_to=N] [auto] [payload=S]`, `vcd-info <path>`, `vcd-export <output.vcd>`, `crc [--hex] [--lsb] <frame...>`, `wave [ui|uo] [start] [step] [width]`, `html <path>`, `json <path>`, `help`, `quit`.
