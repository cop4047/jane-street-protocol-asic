; Fills the rule dictionary, which then stays until a reset.  Not during a race: stop both threads, run this one, stop it, and start race.s in both.
;   thread 0  from the host, for each slot: its number, then four words, low byte first: rule_d, rule_n, rule_line, rule_frame
;             (docs/ISA.md, section 7; toolchain/rules.py makes these nine bytes)
; It also sets the speed of the data objects on uo6.

        .equ BIT 20                     ; clocks per bit: 3 Mbaud

        .thread 0
        sput baud, BIT - 1
slot:   pull x
        shl x, x, 8
        or x, x, RACE_SLOT
        sput race, x
        mov z, first
        jmp word
first:  sput rule_d, x
        mov z, second
        jmp word
second: sput rule_n, x
        mov z, third
        jmp word
third:  sput rule_line, x
        mov z, fourth
        jmp word
fourth: sput rule_frame, x
        jmp slot
word:   pull x
        pull y.h
        or x, x, y
        mov pc, z
