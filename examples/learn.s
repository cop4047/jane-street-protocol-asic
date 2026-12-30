; What is on ui0 to ui3?  The chip finds out by itself: clock, data and frame pins, differential or redundant pairs, symbol length and line code.
;   thread 0  the host sends the command for `learn`: 1 + 16 * pins to begin (pins 0: all four), 2 to end now with the edges seen so far.
;             The answer has 8 bytes: result, low byte first; roles; pairs, low byte first; unit_n; unit_d, low byte first (docs/ISA.md, section 6).
; It only listens: no pin is driven.

        .thread 0
order:  pull y
        sput learn, y
watch:  btxe look                       ; another command may come before there is an answer
        jmp order
look:   sget x, learn
        bbc x, 15, watch
        push x
        push x.h
        sget x, roles
        push x
        sget x, pairs
        push x
        push x.h
        sget x, unit_n
        push x
        sget x, unit_d
        push x
        push x.h
        jmp order
