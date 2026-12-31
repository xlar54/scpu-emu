; cliprobe -- does the 65816 in the SuperCPU delay a pending IRQ by one
; instruction after CLI / PLP (like the 6502), and is it taken after CLI/SEI?
; Each test arms a raster IRQ with I=1 so the line is already low, then runs
; the sequence. The handler records (stacked return PCL - test label) and the
; stacked P. Output: three lines "Tn dd pp" ; dd=FF means the IRQ never came.
;   T1 CLI/INX/INX : dd=02 latency, dd=01 none
;   T2 CLI/SEI     : dd=02 pp has I(04) set = taken after SEI ; dd=01 pp I clear = none
;   T3 PLP/INX/INX : dd=02 latency, dd=01 none
        * = $0801
        .word (+), 10
        .byte $9e
        .text "2061"
        .byte 0
+       .word 0

start   sei
        lda #$7f
        sta $dc0d
        lda $dc0d
        lda $0314
        sta oldv
        lda $0315
        sta oldv+1
        lda #<handler
        sta $0314
        lda #>handler
        sta $0315

        jsr arm
        lda #<t1
        sta base
t1      cli
        inx
        inx
        sei
        nop
        ldy #0
        jsr store

        jsr arm
        lda #<t2
        sta base
t2      cli
        sei
        nop
        nop
        sei
        ldy #2
        jsr store

        jsr arm
        php
        pla
        and #$fb
        pha
        lda #<t3
        sta base
t3      plp
        inx
        inx
        sei
        nop
        ldy #4
        jsr store

        lda #0
        sta $d01a
        lda #$ff
        sta $d019
        lda oldv
        sta $0314
        lda oldv+1
        sta $0315
        lda #$81
        sta $dc0d
        cli

        ldy #0
ploop   lda #'T'
        jsr $ffd2
        tya
        lsr a
        clc
        adc #'1'
        jsr $ffd2
        lda #' '
        jsr $ffd2
        lda res,y
        jsr hex
        lda #' '
        jsr $ffd2
        lda res+1,y
        jsr hex
        lda #13
        jsr $ffd2
        iny
        iny
        cpy #6
        bne ploop
        rts

arm     sei
        lda #$ff
        sta gotd
        sta gotp
        lda #$1b
        sta $d011
        lda #$80
        sta $d012
        lda #$ff
        sta $d019
        lda #$01
        sta $d01a
-       lda $d019
        and #$01
        beq -
        rts

store   lda gotd
        sta res,y
        lda gotp
        sta res+1,y
        rts

handler tsx
        lda $0105,x
        sec
        sbc base
        sta gotd
        lda $0104,x
        sta gotp
        lda #0
        sta $d01a
        lda #$ff
        sta $d019
        pla
        tay
        pla
        tax
        pla
        rti

hex     pha
        lsr a
        lsr a
        lsr a
        lsr a
        jsr nib
        pla
        and #$0f
nib     cmp #10
        bcc +
        adc #6
+       adc #'0'
        jmp $ffd2

base    .byte 0
gotd    .byte 0
gotp    .byte 0
oldv    .word 0
res     .fill 6, 0
