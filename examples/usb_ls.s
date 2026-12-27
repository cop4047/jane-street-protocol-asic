; USB low-speed packets, 1.5 Mbit/s, for either end of the cable.  Thread 0 sends, thread 1 receives, on the same two pins.
;   thread 0  from the host: number of bytes, then the PID and the rest of the packet without its CRC.  SYNC, CRC, stuffing and EOP are added.
;               handshake: 1, PID.   data: 1 + n, PID, n bytes.   token: 3, PID, address and endpoint in the low 11 bits of two bytes.
;               0 sends an EOP alone, the keep-alive of a low-speed port.
;             Flag LATE tells that the host was too slow and the packet on the wire is broken.
;   thread 1  to the host: 1 and a byte for every byte from the PID to the CRC, then 2 if the packet was intact or 3 if not.  It also reports
;             the packets of thread 0.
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
        tstart | clrerr | clrf LATE
        hi DM | lo DP
        beq y, 0, eop
        pull z                          ; the PID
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
        wait tick | z DM | z DP
        berr overrun, late
        jmp idle
late:   setf LATE
        jmp idle

        .thread 1
        mov cfg, inpin(DM) | USB | RESYNC | CRC_RX
        mov per, period(CLK, RATE)
        mov frac, frac(CLK, RATE)
        tstart
quiet:  clrerr
still:  wait tick | in                  ; seven bits without an edge: no packet
        berr stuff, idle
        jmp still
idle:   mov isr, 0xFFFF
hunt:   wait tick | in
        shr y, isr, 12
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
eop:    bne x, 8, wrong
        beq z, 0, wrong
        xor y, y, z
        mov x, 2
        beq y, 0, tell
wrong:  mov x, 3
tell:   brxf slow
        push x
        jmp idle
late:   push isr.h
bad:    mov x, 3
slow:   push x                          ; no telling where in a packet the line is by now
        jmp quiet
