; SPI controller (master), modes 0 to 3, MSB first, thread 0.
;   from the host: n (1 to 255), then the n bytes of one frame
;   to the host:   the n bytes received in it
; SCK pauses while the host is late with a byte or has not fetched the answers.
; At least 3 clocks per half period of SCK; from 5 on the bytes follow each other without a gap.

        .equ CLK  60000000
        .equ RATE 1000000               ; of SCK
        .equ CPOL 0                     ; level of SCK between the frames
        .equ CPHA 0                     ; 0: sample at the first edge of a bit, 1: at the second
        .equ SCK  uo0
        .equ MOSI uo1
        .equ CS   uo2
        .equ MISO ui0

        .equ SHIFT  CPOL ^ CPHA         ; level of SCK after the edge at which the data changes
        .equ SAMPLE SHIFT ^ 1

        .thread 0
        hi CS | drive SCK, CPOL
        mov cfg, inpin(MISO) | TXMSB | RXMSB
        mov per, period(CLK, 2 * RATE)  ; a tick is half a period of SCK
        mov frac, frac(CLK, 2 * RATE)
frame:  pull y
        beq y, 0, frame
        lo CS
        tstart
byte:   pull osr.h
        tclr                            ; after a pause the next half period has to be a whole one
        wait tick | out MOSI | drive SCK, SHIFT
        mov x, 8
        jmp smp
bit:    wait tick | out MOSI | drive SCK, SHIFT
smp:    wait tick | in | drive SCK, SAMPLE | djnz bit
        push isr
        djnz y, byte
        tclr
        wait tick | drive SCK, CPOL
        wait tick | hi CS
        wait tick                       ; CS stays high for at least two half periods
        wait tick
        jmp frame
