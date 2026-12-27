; USB low-speed packets, 1.5 Mbit/s, for either end of the cable.  Thread 0 sends, thread 1 receives, on the same two pins.
;   thread 0  from the host: number of bytes, then the PID and the rest of the packet without its CRC.  SYNC, CRC, stuffing and EOP are added.
;               handshake: 1, PID.   data: 1 + n, PID, n bytes.   token: 3, PID, address and endpoint in the low 11 bits of two bytes.
;               0 sends an EOP alone, the keep-alive of a low-speed port.
;             Flag LATE tells that the host was too slow and the packet on the wire is broken.
;   thread 1  to the host: 1 and a byte for every byte from the PID to the CRC, then 2 if the packet was intact or 3 if not.  It also reports
;             the packets of thread 0.  A 3 without bytes also comes after the FIFO was full: packets may be missing there.
; J, the idle state, is DM high and DP low: the pull-up is at DM.

        .equ CLK  60000000
        .equ RATE 1500000
        .equ DM   uio0
        .equ DP   uio1                  ; has to be DM xor 1
        .equ LATE 0
        .equ CRC5  0x14                 ; polynomials, and what an intact CRC leaves
        .equ LEFT5 0x06
        .equ CRC16 0xA001
        .equ LEFT16 0xB001

        .thread 0
        z DM | z DP
        mov per, period(CLK, RATE)
        mov frac, frac(CLK, RATE)
idle:   pull y
        beq y, 0, start
        pull z                          ; the PID
start:  tstart | clrerr | clrf LATE
        hi DM | lo DP
        beq y, 0, eop
        mov cfg, USB | CRC_TX
        mov osr, 0x80                   ; SYNC
        mov x, 8
sync:   wait tick | outdiff DM | djnz sync
        mov osr, z
        mov x, 8
pid:    wait tick | outdiff DM | djnz pid
        bbc z, 0, eop                   ; a handshake
        bbc z, 1, token
        mov polyl, CRC16
        crc1
        mov z, 16
        jmp more
token:  mov polyl, CRC5
        crc1
        mov z, 5
        pull osr
        pull x.h
        or osr, osr, x
        mov y, 1
        mov x, 11
        jmp bit
byte:   pull osr
        mov x, 8
bit:    wait tick | outdiff DM | djnz bit
more:   djnz y, byte
        mov cfg, USB | TXCRC | CRCINV
        mov x, z
crc:    wait tick | outdiff DM | djnz crc
eop:    wait tick | lo DM | lo DP
        wait tick
        wait tick | hi DM
        berr overrun, late
leave:  wait tick | z DM | z DP
        jmp idle
late:   setf LATE                       ; before the bus is free again
        jmp leave

        .thread 1
        mov cfg, inpin(DM) | USB | RESYNC | CRC_RX
        mov per, period(CLK, RATE)
        mov frac, frac(CLK, RATE)
        tstart
quiet:  mov x, 2
ones:   clrerr
still:  wait tick | in                  ; a packet may be on the line: wait for its end, or for seven ones, twice because the first
        berr stuff, seven               ; sample has nothing to be compared with and can make seven out of six
        bph DM, still
        bph DP, still
        jmp idle
seven:  djnz x, ones
idle:   wait high DM | in               ; J
        mov isr, 0xFFFF
        wait fall DM                    ; a tick of the idle line could come just after this edge and read the first K twice
hunt:   wait tick | in
        shr y, isr, 12
        beq y, 15, idle                 ; that was no SYNC
        bne y, 8, hunt                  ; the end of SYNC; its first bits may be missing
        clrerr
        mov z, 0
byte:   mov x, 8
bit:    mov y, crcl
        wait tick | in
        bph DM, ok
        bpl DP, eop                     ; both low: that was not a bit, and y is the CRC before it
ok:     berr stuff, bad
        djnz x, bit
        brxf bad                        ; the host always gets whole pairs, and the end
        mov x, 1
        push x
        brxf late
        push isr.h
        bne z, 0, byte
        mov polyl, 0                    ; that was the PID
        mov crcl, 1
        mov z, 1
        bbc isr, 8, byte                ; a handshake: nothing may follow
        mov polyl, CRC16
        mov z, LEFT16
        bbs isr, 9, start
        mov polyl, CRC5
        mov z, LEFT5
start:  crc1
        jmp byte
eop:    berr stuff, wrong
        bne x, 8, wrong
        beq z, 0, wrong
        xor y, y, z
        mov x, 2
        beq y, 0, tell
wrong:  mov x, 3
tell:   brxf slow
        push x
        jmp idle
slow:   push x
        jmp bad                         ; the host has to know that packets may be missing
late:   push isr.h
bad:    mov x, 3
        push x                          ; no telling where in a packet the line is by now
        jmp quiet
