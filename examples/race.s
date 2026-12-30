; Which protocol is it?  Both threads run this receiver on the same signal, each with the rules of another slot of the dictionary, until one of them is clearly
; ahead.  What that one receives leaves the chip as data objects on uo6.  No host is involved.  rules.s fills the dictionary before.
;   UART       a word is good if its stop bit is.  Words of 5 to 8 bits, or of 8 if the highest one comes first
;   clocked    a frame is good if it has whole words.  Needs a frame signal, low during the frame; takes the data at the rising edge of the clock.  Words of 1 to 8 bits
;   Manchester a frame begins with the sync header and ends with the signal.  It is good if its CRC fits; without a CRC in the rules it always is.
;              Words of 8 bits
; The race starts a thread again, here at the top, whenever it gives it other rules.  So nothing in here has to give up, or to look what has changed.
; During the race the pins are named after their role: ui0 data, ui1 clock, ui2 frame, whatever pins these are on.

        .equ AUTO RACE_AUTO             ; 0: do not try rules that the learner has found (they would go to slot 7)
        .equ BRIDGE 0                   ; 1: only thread 0 receives, with the even slots, and bridge.s in thread 1 sends what it gets

        .if BRIDGE
        .thread 0
        sput race, RACE_ON | RACE_BRIDGE
        .else
        .thread both
        sput race, RACE_ON | AUTO       ; does nothing if it is on
        .endif
        sget cfg, r_cfg
        sget z, r_shift
        bbc cfg, 13, frame              ; without the time base: clocked
        sget x, r_n
        sput pll_n, x
        sget y, rule_d
        sput pll_d, y
        bbc cfg, 12, start

        ; ---- Manchester
        shr x, y, 1                     ; its receiver needs ticks after 3/4 of a bit, which is 3/2 of a symbol
        add y, y, x
        sput pll_d, y
        sget polyl, r_poly
        sget frac, rule_frame           ; the sync header; the timer that frac is for stands still
        jmp hunt
wrong:  sput race, RACE_BAD
fresh:  mov isr, 0                      ; half a header may be left of the last frame
hunt:   wait edge_or_tick ui0 | in      ; between frames the ticks fill isr with the level at rest
        shr y, isr, z
        xor y, y, frac
        and y, y, 0xFF
        bne y, 0, hunt
        sget crcl, r_init
mword:  sget x, r_len
mbit:   wait edge_or_tick ui0 | jtick end
        in | djnz mbit
        shr isr, isr, z
        sput do, isr
        jmp mword
end:    sget y, r_left
        xor y, y, crcl
        bne y, 0, wrong
        sput race, RACE_PROOF
        jmp fresh

        ; ---- UART
stop:   sput race, RACE_BAD             ; the stop bit is low
start:  wait fall ui0 | thalf           ; ticks are now in the middle of the bits.  No RESYNC: a square wave of any rate would be good words, 0x55
        wait tick
        bph ui0, start                  ; a glitch, not a start bit
        sget x, r_len
ubit:   wait tick | in | djnz ubit
        shr isr, isr, z
        sput do, isr                    ; before the stop bit is there: if that is bad, the byte is forgotten
        wait tick
        bpl ui0, stop
        sput race, RACE_GOOD
        jmp start

        ; ---- clocked.  If it begins inside a word, the first frame is no whole number of words; if between two, only its beginning is missing
odd:    sput race, RACE_BAD             ; not a whole number of words
frame:  wait low ui2
word:   sget x, r_len
        mov isr, 0
high:   bph ui2, over
        bph ui1, high
low:    bph ui2, over
        bpl ui1, low
        in | djnz high
        shr isr, isr, z
        sput do, isr
        jmp word
over:   sget y, r_len
        xor y, y, x
        bne y, 0, odd
        sput race, RACE_GOOD            ; counts only if there was a word
        jmp frame
