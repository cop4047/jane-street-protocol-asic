; I2C target (slave), 7-bit address, thread 1.  The pins only pull down; the bus needs pull-ups.
;   from the host: the bytes that a controller reads
;   to the host:   the bytes that a controller writes, without the address
; SCL is stretched while the FIFO to the host is full, and while a controller reads and there is no byte from the host.  Flag WANTED
; is set while the target takes a byte from the host: set and an empty FIFO means that the controller is waiting.  A byte is taken from the FIFO only after the controller has asked for it, so none is lost at the end of a read.
; START, repeated START and STOP are recognised in every bit that the target does not drive.

        .equ ADDR 0x42
        .equ SDA  uio2
        .equ SCL  uio3
        .equ SETUP 8                    ; clocks from a new SDA to the end of stretching
        .equ WANTED 1

        .thread 1
        z SDA | z SCL
        clrf WANTED
        mov cfg, inpin(SDA) | TXMSB | RXMSB
idle:   wait fall SDA
        bpl SCL, idle
start:  mov y, addr                     ; SDA fell while SCL was high
        wait low SCL

rx:     mov x, 8                        ; receive a byte, then jump to y with SCL low
rbit:   wait high SCL | in
zero:   bpl SCL, fell                   ; while SCL is high, SDA only changes for STOP and START
        bpl SDA, zero
one:    bpl SCL, fell                   ; SDA is high, or it rose: STOP, and the next thing is a START
        bph SDA, one
        bph SCL, start                  ; it fell: START, unless SCL fell first
fell:   djnz x, rbit
        mov pc, y

addr:   and z, isr, 0xFE
        bne z, ADDR << 1, idle
        lo SDA                          ; ACK
        wait high SCL
        wait low SCL
        bbs isr, 0, tx                  ; the controller reads
        z SDA
more:   mov y, data
        jmp rx
data:   lo SCL
        push isr
        lo SDA                          ; ACK
        mov z, SETUP
set1:   djnz z, set1
        z SCL
        wait high SCL
        wait low SCL | z SDA | jmp more

tx:     lo SCL
        setf WANTED
        pull osr.h
        clrf WANTED
        or osr, osr, 0x80               ; the ninth bit is the controller's
        mov x, 8
        outod SDA
        mov z, SETUP
set2:   djnz z, set2
        z SCL
tbit:   wait high SCL
        wait low SCL | outod SDA | djnz tbit
        wait high SCL | in
        wait low SCL
        bbc isr, 0, tx                  ; ACK: one more
        jmp idle
