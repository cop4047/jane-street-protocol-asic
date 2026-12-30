; CAN 2.0 data and remote frames with 11 or 29 bits of identifier, up to 1 Mbit/s.  Needs a transceiver.  Thread 0 sends, thread 1 receives and acknowledges.
;   thread 0  from the host: the number of bits from SOF to the last one of the data; then these bits, highest first, in bytes.  The first byte has as many as are over,
;               in its upper end, or 8.  An 11-bit frame begins with 0, ID, RTR, 0, 0, DLC (4): 19 bits and the data, so that its first byte has 3 of them.
;               Stuffed bits, CRC, delimiters, the pause before and behind are added.  The next byte has to be there 8 bits after the one before.
;             to the host: 0 somebody has acknowledged it, 1 nobody has, 2 lost: another node was stronger, or the bus is not what was sent.  It is not repeated.
;   thread 1  to the host: 1 and a byte for every byte, then 2 if the frame was intact or 3 if not.  The bytes: SOF and 5 bits of the ID (00 before them); the 6 others, RTR, IDE;
;               the 8 last bits up to the DLC, or 4 bytes for 29 bits of ID, whose first one has only one new bit; the data.  Its own frames come back, too.
; It sends no error frames and has no error counters.  A damaged frame is not acknowledged.

        .equ CLK  60000000
        .equ RATE 500000
        .equ TX   uo0                   ; has to be uo0
        .equ RX   ui0
        .equ CRC15 0x4CD1
        .equ LATE 18                    ; clocks from a sample to the timer that places the acknowledgement
        .equ SENDING 0                  ; flag: this frame is from thread 0, which must not acknowledge itself

        .thread 0
        hi TX
        clrf SENDING
        mov polyl, CRC15
        mov per, period(CLK, 4 * RATE)  ; a quarter of a bit
        mov frac, frac(CLK, 4 * RATE)
next:   mov cfg, inpin(RX) | RXMSB | TXMSB | CRC_TX
        pull z
        pull osr.h
        mov isr, 1                      ; what was on the bus, with the stuffed bits
        tstart
busy:   mov x, 45                       ; the bus is free after 11 bits of high level, and this can begin 1/4 bit before the end of the acknowledge slot
quiet:  wait tick
        bpl RX, busy
        djnz x, quiet
        tstart | crc0 | setf SENDING    ; at once: a node that has begun a moment ago must not be far ahead
        out TX | jmp sample
bit:    wait tick | out TX
sample: wait tick
        wait tick
        wait tick | in                  ; after 3/4 of the bit
        xor y, uo, isr
        bbs y, 0, lost
        and y, isr, 0x1F
        beq y, 0, one                   ; five of a kind: the next one is the other kind, and in no register
        beq y, 0x1F, zero
        djnz z, more
        bbs cfg, 8, tail
        or cfg, cfg, TXCRC
        mov z, 15
more:   bbs cfg, 8, bit
        and y, z, 7
        bne y, 0, bit
        pull osr.h
        jmp bit
one:    wait tick | hi TX | jmp sample
zero:   wait tick | lo TX | jmp sample
tail:   wait tick | hi TX               ; the CRC delimiter
        mov x, 6
ack:    wait tick | djnz ack
        wait tick | in                  ; 3/4 of the acknowledge slot
        and y, isr, 1
told:   push y
        clrf SENDING
        jmp next
lost:   hi TX
        clrf SENDING                    ; now it is a frame of somebody else
        mov y, 2
        bbs cfg, 8, told
flush:  djnz z, left                    ; the rest of it is still in the FIFO, or will be
        jmp told
left:   and x, z, 7
        bne x, 0, flush
        pull x
        jmp flush

        .thread 1
        mov polyl, CRC15
        mov per, period(CLK, RATE)
        mov frac, frac(CLK, RATE)
again:  mov cfg, inpin(RX) | RXMSB | RESYNC | CRC_RX
sync:   mov x, 10
rest:   wait tick
        bpl RX, sync
        djnz x, rest
        mov isr, 0
        mov y, 1                        ; what was on the bus, with the stuffed bits
        mov osr, 2                      ; two bytes, the first one of 6 bits
        mov x, 6
        sput pll_n, head                ; the time base is not used: here it says where to go on
        wait low RX | crc0
rbit:   wait tick
        shl y, y, 1
        bpl RX, old
        or y, y, 1
old:    and z, y, 0x3F                  ; this one and the five before it
        beq z, 0, err
        beq z, 0x3F, err
        beq z, 1, rbit                  ; stuffed
        beq z, 0x3E, rbit
        in | djnz rbit
        beq osr, 0, part
        mov z, 1
        push z                          ; if the host is late, bits are missing and the CRC is wrong
        push isr
        mov x, 8
        djnz osr, rbit
part:   sget pc, pll_n
head:   sput pll_n, dlc
        mov osr, 1
        mov x, 5
        bbc isr, 0, rbit
        mov osr, 4                      ; a long identifier: 25 bits more
        mov x, 1
        jmp rbit
dlc:    sput pll_n, sum
        bbs isr, 6, sum                 ; a remote frame has no data
        and osr, isr, 15
        bltu osr, 9, some
        mov osr, 8
some:   bne osr, 0, rbit
sum:    sput pll_n, rtail               ; osr is 0: the CRC is not for the host
        mov x, 15
        jmp rbit
delim:  bbc y, 0, err
        bcrcz ok
err:    mov z, 3
report: push z
        jmp again
rtail:  mov cfg, inpin(RX) | RXMSB | RESYNC     ; the CRC is complete.  The delimiter comes in like a bit, because a stuffed one can be before it
        sput pll_n, delim
        mov x, 1
        jmp rbit
ok:     mov z, 2
        bfs SENDING, report
        mov cfg, inpin(RX) | RXMSB      ; its own edge must not move the timer
        mov per, period(CLK, 2 * RATE) - LATE
        tstart                          ; the acknowledge slot begins half a bit after the sample of the delimiter, which was LATE clocks ago
        mov per, period(CLK, RATE)
        wait tick | lo TX
        wait tick | hi TX | jmp report
