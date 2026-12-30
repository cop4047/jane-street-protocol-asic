; PS/2 host, for a keyboard or a mouse, thread 0.  Both lines are open drain with pull-ups, and the device makes the clock, also for what the host sends.
;   from the host: bytes for the device
;   to the host:   two bytes each time: 1 and a byte from the device; 3 and one with a wrong parity or stop bit; 2 and a byte that the device has acknowledged;
;                  4 and one that it has not, or for which it made no clock within 15 ms, or that it broke off
; A byte from the device that does not go on for a millisecond is forgotten.  The host waits for the end of a byte before it sends.

        .equ CLK  60000000
        .equ PCLK uio0
        .equ PDAT uio1

        .thread 0
        z PCLK | z PDAT
        mov polyl, 1                    ; a CRC of one bit is the parity
        mov per, period(CLK, 1000)
rest:   btxe free                       ; what follows is a start bit only if the clock has been high before
        jmp send
free:   bpl PCLK, rest
idle:   btxe look
        jmp send
look:   bph PCLK, idle                  ; the start bit
        mov cfg, inpin(PDAT) | CRC_RX
        crc1
        mov x, 9
        bph PDAT, rest                  ; a start bit is low
rbit:   tstart
        wait edge_or_tick PCLK | jtick rest
        wait edge_or_tick PCLK | jtick rest
        in | djnz rbit
        shr y, isr, 7
        wait edge_or_tick PCLK | jtick rest
        wait edge_or_tick PCLK | jtick rest
        mov z, 1
        bpl PDAT, bad
        bcrcz tell
bad:    mov z, 3
tell:   push z
        push y
        jmp rest

send:   pull y
        mov osr, y
        lo PCLK                         ; stops the device
        mov per, period(CLK, 9000)
        tstart
        wait tick
        lo PDAT                         ; the start bit, which also asks for a clock
        mov per, period(CLK, 1000)
        mov cfg, CRC_TX
        crc1
        z PCLK
        tstart
        wait edge_or_tick PCLK | jtick fail     ; it rises, or somebody else holds it low
        mov x, 8
        mov z, 15
slow:   mov isr, CLK // 2000            ; a millisecond of two instructions each
first:  bpl PCLK, put
        djnz isr, first
        djnz z, slow
        jmp fail
sbit:   tstart
        wait edge_or_tick PCLK | jtick fail
        wait edge_or_tick PCLK | jtick fail
put:    outod PDAT | djnz sbit          ; it changes while the clock is low
        mov cfg, TXCRC
        mov x, 3
last:   wait edge_or_tick PCLK | jtick fail
        wait edge_or_tick PCLK | jtick fail
        outod PDAT                      ; the parity, the stop bit, and that again
        crc1
        djnz x, last
        mov z, 2
        bpl PDAT, tell
fail:   z PDAT
        mov z, 4
        jmp tell
