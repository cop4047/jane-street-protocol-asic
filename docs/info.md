<!-- The page of the Tiny Tapeout datasheet. -->

## How it works

Two small processors, each with 64 instructions of 32 bits, work beside each other at 60 MHz. One instruction does in one clock what belongs to one bit of a serial protocol: wait for an edge or for the bit timer, drive two pins, shift, update a CRC,
count and branch. So a protocol is a program of 11 to 64 instructions. There are programs for UART, SPI, I2C, 10BASE-T frames, low-speed USB packets, CAN, JTAG and PS/2.

If the protocol on the pins is not known, circuits beside the processors measure it (clock, data and frame pins, symbol length, line code, CRC), and both processors race with different rules from a dictionary. The one with the good words leads,
and what it receives leaves the chip as data objects with a number, a time stamp and a CRC on `uo[6]`. Or the second processor sends the same objects on in another protocol.

Each program is stored in two SRAM macros of 64 x 16 bits from IHP's PDK.

## How to test

The host, on the demo board the RP2350, is an SPI controller in mode 0 on `ui[5]` (SCK), `ui[6]` (MOSI), `ui[7]` (CS#) and `uo[7]` (MISO), with at most a sixth of the chip's clock.

1. Clock the chip with 60 MHz, release the reset and send `60 00 00 00 00 00`. Behind the command byte the chip answers `50 45 04 63`, then again from the start.
2. Assemble a program: `python3 toolchain/asm.py examples/uart.s -D RATE=9600`.
3. Load it: command `10` for thread 0 or `11` for thread 1, the address `00`, then the words, most significant byte first. The thread has to stand still.
4. Start both threads with `50 03`. Send bytes with `30`, fetch them with `41`. A terminal on `uo[0]` and `ui[0]` sees them.

All commands: docs/HOST.md. What each program needs and how fast it is: docs/FIRMWARE.md.

## External hardware

None for UART, SPI and JTAG at 3.3 V. I2C and PS/2 need pull-up resistors, CAN a transceiver, 10BASE-T a line driver with a transformer, and low-speed USB its resistors.
