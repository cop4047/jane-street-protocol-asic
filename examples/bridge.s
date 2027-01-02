; From one protocol to another without a host.  Thread 0 receives what race.s receives, by whichever of the even slots of the dictionary fits, also when that
; changes; this program in thread 1 sends every object that was found good by the rules of another slot.  Load race.s with -D BRIDGE=1 and this one, fill the
; dictionary before with rules.s, and start both threads with the same command.
;   thread 1   from the host, if it wants to: the number of another slot to send by, at any time.  It counts from the next frame on, and from the next word on
;              if the old slot is a UART, which has no frames: then the rest of an object leaves by the new slot
; What a rule says about ui3 to ui0 here holds for uo3 to uo0 (docs/ISA.md, section 8): pins, inversion, pairs.
;   UART        each word with its start and stop bit
;   clocked     an object is a frame: frame signal low, data change with the falling edge of the clock
;   Manchester  an object is a frame: 16 bits of preamble, sync header, words, CRC, at least 8 symbols of high level, then low
; Words of up to 8 bits; the CRC is that of the new rule and is sent by Manchester only.  One symbol of a clocked rule is half a period of its clock.
; The shortest symbol is 5 clocks for a UART, 8 for a clocked rule and 9 for Manchester: so long are the ways from one word to the next.

        .equ TO 1                       ; the slot to begin with

        .thread 1
        mov x, RACE_SLOT | TO << 8
change: sput race, x
setup:  mov uo, 0x0705                  ; data and frame signal high, clock low.  Behind the change of the slot, or the old line would see it, too
        sget cfg, t_cfg
        sget x, r_n
        beq x, 0, order                 ; no ticks: nothing can leave before the host names another slot
        sput pll_n, x
        sget x, rule_d
        beq x, 0, order                 ; the same, the slot is empty
        sput pll_d, x
        sget polyl, r_poly
        tstart                          ; or what is left of a slow period would be many ticks of a fast one
        bbc cfg, 12, idle
        mov x, 8                        ; the high level behind a Manchester frame ends it, and the line rests low
rest:   wait tick | djnz rest
        lo uo0

idle:   btxe look
order:  pull x.h
        or x, x, RACE_SLOT
        sget y, pll_d
        beq y, 0, change                ; no slot so far had a rate, so there are no ticks.  Once one had, they go on: neither n nor d is ever set to 0
        wait tick | jmp change          ; the stop bit of a UART ends first
look:   sget y, bridge                  ; once its first word is here all of an object is
        bbc y, 15, idle
        bbs cfg, 12, manch
        bbs cfg, 5, clocked
        tclr                            ; just before the wait: a tick that is kept starts the bit too early or too late
        wait tick | lo uo0 | jmp data   ; the start bit of a UART

clocked: lo uo2
        tstart
data:   sget x, t_shift
        shl osr, y, x
        sget x, r_len
        bbs cfg, 5, cbit
bit:    wait tick | out uo0 | djnz bit
        bbs cfg, 12, next
        wait tick | hi uo0 | jmp idle   ; the stop bit

cbit:   wait tick | out uo0 | lo uo1
        wait tick | hi uo1 | djnz cbit
next:   bbs y, 8, end
        sget y, bridge
        jmp data
end:    bbs cfg, 12, crc
        wait tick | lo uo1
        wait tick | hi uo2 | hi uo0     ; the levels at rest, so that a change of the slot begins with them
        mov x, 8
gap:    wait tick | djnz gap
        jmp idle

manch:  mov osr, 0x5555
        mov x, 16
        tstart
pre:    wait tick | out uo0 | djnz pre  ; two ticks for each bit
        sget osr, rule_frame
        bbc cfg, 4, low
        shl osr, osr, 8                 ; the header has 8 bits, whatever a word has
low:    mov x, 8
sync:   wait tick | out uo0 | djnz sync
        sget crcl, r_init
        jmp data
crc:    sget x, t_crc
        beq x, 0, over
        or cfg, cfg, TXCRC
cbits:  wait tick | out uo0 | djnz cbits
over:   wait tick | hi uo0 | jmp setup
