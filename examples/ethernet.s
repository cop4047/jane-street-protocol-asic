; 10BASE-T Ethernet frames, full duplex.  Thread 0 sends, thread 1 receives.
;   thread 0  from the host: number of bytes (low byte, high byte), then that many bytes from the destination address on, padded to 60 by the
;             host.  Preamble, SFD and FCS are added.  The host has to keep up with 10 Mbit/s: flag LATE tells that it did not, and that
;             the frame on the wire is broken.  Frames are at least 9.6 us apart; a link pulse is sent after 16 ms without a frame.
;   thread 1  to the host: the bytes from the destination address to the FCS.  DV is high during a frame.  Before it falls, either flag GOOD
;             or flag BAD is set: wrong FCS, not a whole number of bytes, or the FIFO was full.  The next frame clears both.
;             If the signal ends right behind the SFD, BAD is set and DV stays low.
; TX and TX xor 1 are the two ends of the transmit pair, both low when idle.  RX comes from a comparator, high while RD+ is above RD-.

        .equ CLK  60000000
        .equ RATE 10000000
        .equ TX   uo0
        .equ TXN  uo1                   ; has to be TX xor 1
        .equ RX   ui0
        .equ DV   uo2
        .equ GAP  576                   ; clocks: 9.6 us
        .equ LINK 1667                  ; gaps between link pulses: 16 ms
        .equ LATE 0
        .equ GOOD 1
        .equ BAD  2

        .thread 0
        mov polyl, 0x8320
        mov polyh, 0xEDB8
idle:   lo TX | lo TXN
        mov x, LINK
        mov per, GAP
        mov frac, 0
        tstart
gap:    wait tick
        btxe quiet
        pull y                          ; length
        pull z.h
        or y, y, z
first:  btxe first                      ; do not start before there is a byte to send
        mov cfg, MANCH | CRC_TX
        mov per, period(CLK, 2 * RATE)  ; half a bit
        mov frac, frac(CLK, 2 * RATE)
        mov x, 31
        tstart | clrerr | clrf LATE
pre:    mov osr, 1                      ; 31 times 1, 0: at most two instructions fit between two bits
        wait tick | outdiff TX
        wait tick | outdiff TX | djnz pre
        mov osr, 3                      ; and 1, 1
        wait tick | outdiff TX
        wait tick | outdiff TX
        crc1
byte:   pull osr
        wait tick | outdiff TX
        mov x, 7
bit:    wait tick | outdiff TX | djnz bit
        djnz y, byte
        mov cfg, MANCH | TXCRC | CRCINV
        wait tick | outdiff TX
        mov x, 31
fcs:    wait tick | outdiff TX | djnz fcs
        mov x, 6
end:    wait tick | hi TX | lo TXN | djnz end   ; 300 ns high: end of the frame
        berr overrun, late
        jmp idle
late:   setf LATE
        jmp idle
quiet:  djnz x, gap
        mov x, 5
pulse:  hi TX | djnz pulse              ; 100 ns with the jump
        jmp idle

        .thread 1
        mov cfg, inpin(RX) | MANCH | RESYNC | CRC_RX
        mov per, (3 * CLK // RATE) // 4 ; edges count from 3/4 of a bit after the last one, and 6/4 without one is the end
        mov frac, (3 * CLK * 64 // RATE) & 255
        mov polyl, 0x8320
        mov polyh, 0xEDB8
        tstart
quiet:  mov x, 4                        ; not into the middle of a frame: there the first tick can be a wrong one, because the timer may
still:  wait edge_or_tick RX | lo DV | jtick none       ; follow the edges between the bits until two different bits come
        jmp quiet
none:   djnz x, still
idle:   mov isr, 0                      ; the end of a frame and the high level after it could look like an SFD
hunt:   wait edge_or_tick RX | in       ; between frames the ticks fill isr with the level at rest
        xor y, isr, 0xD555              ; the SFD and 8 bits of preamble: a few pulses of noise can look like the SFD alone
        bne y, 0, hunt
        crc1 | clrerr | clrf GOOD | clrf BAD
byte:   mov x, 8                        ; at most four instructions fit between two bits
bit:    wait edge_or_tick RX | jtick end
        in | hi DV | djnz bit
        push.nb isr.h
        jmp byte
end:    bne x, 8, bad
        berr rxovf, bad
        xor crcl, crcl, 0x20E3          ; what an intact FCS leaves
        xor crch, crch, 0xDEBB
        bcrcz good
bad:    setf BAD
        lo DV | jmp idle
good:   setf GOOD
        lo DV | jmp idle
