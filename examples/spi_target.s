; SPI target (slave), modes 0 to 3, MSB first, thread 1.
;   from the host: the bytes to answer with; 0xFF is sent when there is none
;   to the host:   every complete byte received; `rxovf` tells that the FIFO was full and one is lost
; MISO is driven only while CS is low.  Flag SELECTED is set during a frame.
; A frame may end anywhere: an incomplete byte is dropped, in both directions.  A byte that was loaded for the bit after the last
; one, which never came, is kept for the next frame.
; SCK up to clk / 12; CS low at least 6 clocks before the first edge of SCK, and high for at least 8.

        .equ CPOL 0
        .equ CPHA 0
        .equ SCK  ui1
        .equ MOSI ui2
        .equ CS   ui3
        .equ MISO uio4                  ; has to be a uio pin
        .equ SELECTED 0

        .equ NONE 0xFF01                ; osr if the FIFO is empty: the low half of a byte from the FIFO is 0

        .thread 1
        mov cfg, inpin(MOSI) | TXMSB | RXMSB
        z MISO
idle:   wait high CS | clrf SELECTED    ; never join in the middle of a frame
        mov osr, NONE
        wait low CS | setf SELECTED
        pull.nb osr.h

        .if CPHA == 0
first:  out MISO | jmp byte
done:   push.nb isr
byte:   mov x, 8
lead:   bph CS, end                     ; only here SCK can stop for good, so only here CS has to be watched
        bpin SCK, CPOL, lead
        in | djnz trail
        mov osr, NONE
        pull.nb osr.h
        wait level SCK, CPOL | out MISO | jmp done
trail:  wait level SCK, CPOL | out MISO | jmp lead

end:    z MISO
        clrf SELECTED
        bne x, 8, idle                  ; some bits of this byte were sent: it is gone
        bbs osr, 1, idle                ; NONE, shifted by one bit
        shr osr, osr, 1                 ; put back the bit that was on MISO; the flip-flop still has it
        bbc uio, outpin(MISO) - 8, keep
        or osr, osr, 0x8000
keep:   wait low CS | setf SELECTED
        jmp first

        .else
byte:   mov x, 8
lead:   bph CS, end
        bpin SCK, CPOL, lead
        out MISO
        wait level SCK, CPOL | in | djnz lead
        push.nb isr
        mov osr, NONE
        pull.nb osr.h
        jmp byte

end:    z MISO
        clrf SELECTED
        bne x, 8, idle
        bbs osr, 0, idle
        wait low CS | setf SELECTED
        jmp byte
        .endif
