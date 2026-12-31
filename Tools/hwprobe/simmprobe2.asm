; SCPU-EMU hardware probe 2: which address bit feeds which SIMM line under
; each $D078 value. Same method as simmprobe.asm (three tag passes), single-bit
; probe addresses. Eight pages, one per config, any key; file "SIMMOUT2".
; Build: 64tass -a -o simmprobe2.prg simmprobe2.asm

        .cpu "65816"
        .enc "none"

NPROBE  = 50
TOTAL   = 400
ptr     = $fb
rp      = $f7
bp      = $f9

        * = $0801
        .word eol, 10
        .byte $9e
        .text "2061"
        .byte 0
eol     .word 0

        * = $080d
start   sei
        sta $d07e
        clc
        xce
        sep #$20
        rep #$10
        .as
        .xl
        ldy #0
        sty rp
        stz pass
passloop
        jsr fill
        stz cfg
cfgloop lda cfg
        sta $d078
        ldx #0
ploop   lda probes,x
        sta ptr
        lda probes+1,x
        sta ptr+1
        lda probes+2,x
        sta ptr+2
        lda [ptr]
        ldy rp
        sta res,y
        iny
        sty rp
        inx
        inx
        inx
        cpx #NPROBE*3
        bne ploop
        inc cfg
        lda cfg
        cmp #8
        bne cfgloop
        lda #4
        sta $d078
        inc pass
        lda pass
        cmp #3
        bne passloop

        ldx #0
        ldy #0
-       lda res+TOTAL*2,x
        sta disp,y
        iny
        lda res+TOTAL,x
        sta disp,y
        iny
        lda res,x
        sta disp,y
        iny
        inx
        cpx #TOTAL
        bne -

        sec
        xce
        .as
        .xs
        sta $d07f
        lda #14
        sta $d020
        cli

        lda #<disp
        sta bp
        lda #>disp
        sta bp+1
        lda #0
        sta cfg
pg      lda #$93
        jsr $ffd2
        lda #'C'
        jsr $ffd2
        lda cfg
        ora #$30
        jsr $ffd2
        lda #13
        jsr $ffd2
        lda #0
        sta tmpx
        sta col
pp      ldx #3
        jsr prhex
        inc col
        lda col
        cmp #5
        bne sp
        lda #0
        sta col
        lda #13
        bne pc
sp      lda #' '
pc      jsr $ffd2
        inc tmpx
        lda tmpx
        cmp #NPROBE
        bne pp
        jsr key
        inc cfg
        lda cfg
        cmp #8
        bne pg

        lda #nameend-name
        ldx #<name
        ldy #>name
        jsr $ffbd
        ldx $ba
        cpx #8
        bcs +
        ldx #8
+       lda #1
        ldy #0
        jsr $ffba
        lda #<disp
        sta ptr
        lda #>disp
        sta ptr+1
        lda #ptr
        ldx #<bufend
        ldy #>bufend
        jsr $ffd8
        rts

prhex   ldy #0
        lda (bp),y
        pha
        lsr
        lsr
        lsr
        lsr
        jsr nib
        pla
        and #15
        jsr nib
        inc bp
        bne +
        inc bp+1
+       dex
        bne prhex
        rts
nib     cmp #10
        bcc +
        adc #6
+       adc #$30
        jmp $ffd2

key     jsr $ffe4
        beq key
        rts

        .as
        .xl
fill    lda #$02
        sta bank
fb1     lda bank
        sta m0+3
        sta m1+3
        sta m2+3
        sta $d020
        lda pass
        beq f0
        cmp #1
        beq f1
        ldx #0
        lda bank
m2      sta @l $000000,x
        inx
        bne m2
        bra fnext
f0      ldx #0
-       txa
m0      sta @l $000000,x
        inx
        bne -
        bra fnext
f1      ldx #0
f1o     rep #$20
        txa
        xba
        sep #$20
        ldy #256
m1      sta @l $000000,x
        inx
        dey
        bne m1
        cpx #0
        bne f1o
fnext   inc bank
        lda bank
        cmp #$f8
        bne fb1
        rts

probes
        .long $020001, $020002, $020004, $020008, $020010
        .long $020020, $020040, $020080, $020100, $020200
        .long $020400, $020800, $021000, $022000, $024000
        .long $028000, $030000, $040000, $080000, $100000
        .long $200000, $400000, $800000, $f60001, $f60002
        .long $f60004, $f60008, $f60010, $f60020, $f60040
        .long $f60080, $f60100, $f60200, $f60400, $f60800
        .long $f61000, $f62000, $f64000, $f68000, $f70000
        .long $021800, $0a1000, $0a0800, $f61800, $821000
        .long $f01000, $7f1000, $7f0800, $3f1800, $0f1800

name    .text "@0:SIMMOUT2"
nameend
pass    .byte 0
cfg     .byte 0
bank    .byte 0
tmpx    .byte 0
col     .byte 0

disp    .fill TOTAL*3
bufend
res     .fill TOTAL*3
