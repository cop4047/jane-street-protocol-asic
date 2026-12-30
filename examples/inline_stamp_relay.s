; A relay in the middle of a clocked link: every frame goes on with the time of its arrival and a new CRC, and leaves before all of it has arrived (cut-through).
;   in   ui0 data, ui1 clock, ui2 frame signal, low during a frame.   out   uo0, uo1, uo2, the same.   Highest bit first, taken at the rising edge of the clock
;   in   payload, CRC-16.   out   payload, time in microseconds (16 bits, high byte first; docs/ISA.md, section 8), CRC-16 over both
; The CRC is that of X.25: polynomial 0x1021, begins with ones, sent inverted.
;   thread 0   receives.  It holds back two bytes, because they can be the CRC, which must not go on
;   thread 1   sends.  The bridge between them needs no host
; A frame that is damaged has already left when that is known.  So its new CRC is sent not inverted, which is wrong in every bit: whoever checks it drops the frame.
; The same if the bridge had no room for one of its bytes.  Less than a byte besides the CRC is no frame: nothing of it is sent.
; The clock that comes in has up to 4 MHz.  The one that goes out has to be faster, and between two frames there has to be time for two more bytes.

        .equ CLK  60000000
        .equ RATE 5000000               ; of the clock that goes out; it pauses if a byte is not there yet
        .equ DIN  ui0
        .equ CIN  ui1
        .equ FIN  ui2
        .equ DOUT uo0
        .equ COUT uo1
        .equ FOUT uo2
        .equ CRC16 0x8408
        .equ LEFT  0xF0B8               ; what an intact CRC leaves

        .thread 0
        mov cfg, inpin(DIN) | RXMSB | CRC_RX
        mov polyl, CRC16
skip:   wait high FIN                   ; never join in the middle of a frame
idle:   wait low FIN | crc1
        sget z, now
        mov y, 0                        ; whole bytes so far
        mov x, 8
        jmp low                         ; the clock may be high already
next:   add y, y, 1
        bltu y, 3, byte
        sput bridge, osr                ; now that there are two more behind it this one cannot be of the CRC
byte:   shr osr, isr, 8                 ; the older one of the last two
        mov x, 8
high:   bph FIN, over
        bph CIN, high
low:    bph FIN, over
        bpl CIN, low
        in | djnz high
        jmp next
over:   bltu y, 3, idle                 ; nothing of it has gone on
room:   sget y, bridge                  ; the end of a frame must not get lost, or two of them would become one
        bgeu y, 15, room
        shr y, z, 8
        or y, y, BRIDGE_LAST            ; no more payload: the time
        sput bridge, y
        and z, z, 0xFF
        bne x, 8, bad                   ; it has ended inside a byte
        xor y, crcl, LEFT
        beq y, 0, send
bad:    or z, z, BRIDGE_LAST            ; here the mark says that the frame is damaged
send:   sput bridge, z
        jmp skip                        ; if it had to wait for room and the next frame has begun meanwhile, that one is lost

        .thread 1
        mov uo, 0x0705                  ; data and frame signal high, clock low
        mov per, period(CLK, 2 * RATE)
        mov frac, frac(CLK, 2 * RATE)
        mov polyl, CRC16
idle1:  mov cfg, TXMSB | CRC_TX
        mov isr, more                   ; isr says where to go on after a byte
        mov z, 0                        ; bits 14 and 8 tell that something is wrong
first:  sget y, bridge
        bbc y, 15, first
        lo FOUT
        crc1
kind:   bbc y, 8, byte1
        and y, y, 0x40FF                ; the high byte of the time
        mov isr, low1
byte1:  or z, z, y
        shl osr, y, 8
        mov x, 8
go:     tstart                          ; the clock is high meanwhile
bit:    wait tick | out DOUT | lo COUT
        wait tick | hi COUT | djnz bit
        mov pc, isr
more:   sget y, bridge
        bbs y, 15, kind
        jmp more
low1:   sget y, bridge                  ; thread 0 has written it right behind the other one
        mov isr, crc
        jmp byte1
crc:    and z, z, 0x4100
        mov cfg, TXMSB | TXCRC | CRCINV
        beq z, 0, good
        mov cfg, TXMSB | TXCRC
good:   mov isr, end
        mov x, 16
        jmp go
end:    wait tick | lo COUT
        wait tick | hi FOUT
        mov x, 4
gap:    wait tick | djnz gap
        jmp idle1
