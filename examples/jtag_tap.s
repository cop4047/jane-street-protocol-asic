; JTAG, IEEE 1149.1, both ends.  Thread 0 is the controller, thread 1 a TAP with IDCODE, BYPASS and a data register of 8 bits that ends at the host.
;   thread 0  from the host: number of bits, 1 to 8; the levels of TMS; those of TDI, both lowest bit first
;             to the host:   what was on TDO, the last bit in bit 7
;   thread 1  from the host: what register USER gives next time it is captured, 0 if there is nothing
;             to the host:   what was shifted into USER, at every update
; The TAP has all 16 states: a state is a place in the program.  Its instruction register has 4 bits: 2 IDCODE (after a reset), 8 USER, all others BYPASS.
; TDO is driven only while something is shifted.  TCK up to clk / 24.

        .equ CLK  60000000
        .equ RATE 1000000
        .equ TCKO uo0
        .equ TMSO uo1
        .equ TDIO uo2
        .equ TDOI ui0
        .equ TCK  ui1
        .equ TMS  ui2
        .equ TDI  ui3
        .equ TDO  uio4                  ; has to be a uio pin
        .equ IDH  0x1CA5                ; version 1
        .equ IDL  0xF00D                ; bit 0 has to be 1
        .equ IR_ID   2
        .equ IR_USER 8

        .thread 0
        hi TMSO | hi TDIO
        lo TCKO
        mov cfg, inpin(TDOI)
        mov per, period(CLK, 2 * RATE)
        mov frac, frac(CLK, 2 * RATE)
next:   pull x
        pull z
        pull osr
        tclr
bit:    wait tick | out TDIO | lo TCKO
        bbs z, 0, one
        lo TMSO | jmp rise
one:    hi TMSO
rise:   shr z, z, 1
        wait tick | in | hi TCKO | djnz bit
        push isr.h
        wait tick | lo TCKO
        jmp next

        .thread 1
        mov cfg, inpin(TDI)
reset:  mov y, IR_ID
        z TDO
tlr:    wait rise TCK                   ; Test-Logic-Reset
        bph TMS, tlr
run:    wait rise TCK                   ; Run-Test/Idle
        bpl TMS, run
sdr:    mov z, 0                        ; Select-DR-Scan
        wait rise TCK
        bpl TMS, cap
        mov z, 1                        ; Select-IR-Scan
        wait rise TCK
        bph TMS, reset
cap:    beq z, 1, capir                 ; Capture: osr is the register, x the place where TDI enters
        beq y, IR_ID, capid
        mov osr, 0
        mov x, 1
        bne y, IR_USER, capt
        pull.nb osr
        mov x, 0x80
        jmp capt
capir:  mov osr, 1
        mov x, 8
        jmp capt
capid:  mov osr, IDL                    ; 32 bits: isr is the upper half
        mov isr, IDH
        mov x, 0x8000
        mov z, 2
capt:   wait rise TCK
        bph TMS, ex1
shift:  wait fall TCK | out TDO         ; Shift
        wait rise TCK
        beq z, 2, long
        bpl TDI, put
        jmp set
long:   bbc isr, 0, put
set:    or osr, osr, x
put:    in
        bpl TMS, shift
ex1:    wait fall TCK | z TDO           ; Exit1
        wait rise TCK
        bph TMS, upd
pause:  wait rise TCK                   ; Pause
        bpl TMS, pause
        wait rise TCK                   ; Exit2
        bpl TMS, shift
upd:    wait fall TCK                   ; Update, which the standard wants at the falling edge
        beq z, 0, updr
        bne z, 1, updt
        mov y, osr
updr:   beq z, 1, updt
        bne y, IR_USER, updt
        push.nb osr
updt:   wait rise TCK
        bph TMS, sdr
        jmp run
