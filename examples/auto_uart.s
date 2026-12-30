; Full-duplex UART, 8N1, that needs no bit rate: it measures the one of the other side and changes with it.  No host is involved in that.
;   thread 1  learns the rate from about 180 edges on RX (50 bytes), then receives.  Flag 1 is set while the rate is known, flag 2 if it is a new one.
;             A low stop bit means that the rate may have changed: the byte is dropped, and it learns again.
;   thread 0  sends every byte of its FIFO on TX with the rate of the other side, and waits while that is not known
; The time base is the rational one: n/d bits per clock, as measured, without rounding.

        .equ TX   uo0
        .equ RX   ui0

        .thread 0
        hi TX
        mov cfg, DPLL
ready:  bfc 1, ready
        btxe ready                      ; nothing to send: the rate may change meanwhile
        bfs 2, tune
        pull osr
        mov x, 8
        tclr
        wait tick | lo TX
bit:    wait tick | out TX | djnz bit
stop:   wait tick | hi TX               ; the stop bit
        jmp ready
tune:   sget x, unit_n
        sget y, unit_d
        bfc 1, ready                    ; it is learning again, so what was read may be nothing
        sput pll_n, x
        sput pll_d, y
        tstart | clrf 2
        jmp stop                        ; one bit of idle line with the new rate

        .thread 1
        mov cfg, DPLL | inpin(RX)
learn:  clrf 1
        sput learn, LEARN_ARM | 16 << inpin(RX)
poll:   sget x, learn
        bbc x, 15, poll
        and x, x, 0x10C                 ; credible, plain levels
        bne x, 0x100, learn
        sget z, unit_n
        sget x, unit_d
        sput pll_d, x
        setf 1 | setf 2
idle:   add y, z, z                     ; two ticks per bit: with one, a single low bit could be between two samples
        sput pll_n, y
        mov x, 22                       ; eleven high bits: no byte has so many, so what comes then is a start bit
quiet:  wait tick
        bpl RX, idle
        djnz x, quiet
        sput pll_n, z
        bph RX, start                   ; and it has not begun in the two clocks before, unseen
        jmp idle
check:  bpl RX, learn                   ; no stop bit
        push.nb isr.h
start:  wait fall RX | thalf            ; ticks are now in the middle of the bits
        wait tick
        bph RX, start
        mov x, 8
rbit:   wait tick | in | djnz rbit
        wait tick | jmp check
