; I2C controller (master), thread 0, for a bus with one controller.  The pins only pull down; the bus needs pull-ups.
; Every byte on the bus takes two bytes from the host and returns two:
;   from the host: command: bit 0 START (or repeated START) before the byte, bit 1 STOP after it,
;                           bit 7 the ninth bit: 1 releases SDA (for every write, and for the last byte of a read), 0 is ACK
;                  data:    the byte to write, 0xFF to read
;   to the host:   the byte that was on the bus, then its ninth bit: 0 is ACK
; Between two bytes SCL is held low until the host has sent the next one.
; A target may stretch SCL anywhere: the high time is counted from the edge that is seen on the bus, so a slow edge is covered as well.

        .equ CLK  60000000
        .equ RATE 400000                ; up to 1000000; the rise time of SCL makes the bus slower than that
        .equ SDA  uio0
        .equ SCL  uio1
        .equ HOLD 18                    ; clocks from SCL low to a new SDA, 0.3 us
        .equ START 0                    ; bits of the command
        .equ STOP  1

        .equ FAST RATE > 100000         ; low : high is 2 : 1 as these modes demand; 1 : 1 up to 100 kHz
        .equ BIT  CLK // RATE - 3       ; 3 clocks pass between releasing SCL and seeing it high
        .equ LOW  BIT * (1 + FAST) // (2 + FAST)

        .thread 0
        z SDA | z SCL
        mov cfg, inpin(SDA) | TXMSB | RXMSB
        mov per, LOW
next:   pull z
        pull osr.h
        and y, z, 0x80
        or osr, osr, y                  ; nine bits: the data and the ninth
        bbc z, START, data
        tstart
        z SDA                           ; SCL is still low if this START is a repeated one
        wait tick | z SCL
        wait high SCL | tstart
        wait tick | lo SDA
        wait tick | lo SCL
data:   tstart                          ; SCL is low, for a whole period from here on
        mov x, 9
bit:    mov y, HOLD
hold:   djnz y, hold
        outod SDA
        wait tick | z SCL
        .if FAST
        wait high SCL | thalf
        .else
        wait high SCL | tstart
        .endif
        in
        wait tick | lo SCL | djnz bit
        shr y, isr, 1
        push y
        and y, isr, 1
        push y
        bbc z, STOP, next
        tstart
        wait tick | lo SDA
        wait tick | z SCL
        wait high SCL | tstart
        wait tick | z SDA | jmp next    ; the next START takes longer than the bus has to be free
