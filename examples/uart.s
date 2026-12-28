; Full-duplex UART, 8 data bits, no parity, 1 stop bit.
;   thread 0  sends every byte of its FIFO on TX, without a gap while the FIFO is not empty
;   thread 1  receives on RX.  A byte with a low stop bit is dropped; `rxovf` tells that the FIFO was full and a byte is lost
; The timer also runs while the line is idle, so `overrun` is set and means nothing here.

        .equ CLK  60000000
        .equ RATE 115200
        .equ TX   uo0
        .equ RX   ui0

        .thread 0
        hi TX
        mov per, period(CLK, RATE)
        mov frac, frac(CLK, RATE)
        tstart
stop:   wait tick | hi TX               ; the stop bit, and one bit of idle line at the very start
        pull osr
        mov x, 8
        tclr                            ; forget a tick that has passed while the FIFO was empty: a tick that is kept starts the bit too late
        wait tick | lo TX               ; the start bit: a whole number of bits after the stop bit began, one if a byte was waiting
bit:    wait tick | out TX | djnz bit
        jmp stop

        .thread 1
        mov cfg, inpin(RX)
        mov per, period(CLK, RATE)
        mov frac, frac(CLK, RATE)
        jmp start
check:  bpl RX, start                   ; no stop bit
        push.nb isr.h
start:  wait fall RX | thalf            ; ticks are now in the middle of the bits
        wait tick
        bph RX, start                   ; a glitch, not a start bit
        mov x, 8
rbit:   wait tick | in | djnz rbit
        wait tick | jmp check           ; the middle of the stop bit: three clocks later the next start bit may come
