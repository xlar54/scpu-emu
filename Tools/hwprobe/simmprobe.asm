; SCPU-EMU hardware probe: SIMM address mapping under $D078, and register reads.
; Run on a real SuperCPU (16MB fitted) from a fresh power-on. Overwrites all
; SIMM RAM. Results on screen (4 pages, any key) and in the file "SIMMOUT".
;
; Method: every SIMM cell is tagged with one byte of its own address (three
; passes: low, high, bank). After each pass, for each $D078 value 0..7, the
; probe addresses are read: the three bytes read ARE the address of the cell
; that answered. Open bus shows as something that is not a tag.
; Build: 64tass -a -o simmprobe.prg simmprobe.asm

        .cpu "65816"
        .enc "none"

NPROBE  = 14
ptr     = $fb           ; 24-bit pointer fb/fc/fd
rp      = $f7           ; 16-bit result index
bp      = $f9           ; 16-bit print pointer

        * = $0801
        .word eol, 10
        .byte $9e
        .text "2061"
        .byte 0
eol     .word 0

        * = $080d
start   sei
        ldx #15
-       lda $d0b0,x
        sta b0closed,x
        dex
        bpl -
        sta $d07e               ; open the hardware registers
        ldx #15
-       lda $d0b0,x
        sta b0open,x
        dex
        bpl -

        clc
        xce                     ; native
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

; write test: the cells still hold their bank tag. Under each config write
; tag^FF, read it back, put the tag back. Stored: readback ^ tag (FF = the
; write landed where the read looks, 00 = it did not).
        ldy #0
        sty rp
        stz cfg
wcfg    lda cfg
        sta $d078
        ldx #0
wloop   lda probes,x
        sta ptr
        lda probes+1,x
        sta ptr+1
        lda probes+2,x
        sta ptr+2
        lda [ptr]
        sta tag
        eor #$ff
        sta [ptr]
        lda [ptr]
        eor tag
        ldy rp
        sta wres,y
        iny
        sty rp
        lda tag
        sta [ptr]
        inx
        inx
        inx
        cpx #NPROBE*3
        bne wloop
        inc cfg
        lda cfg
        cmp #8
        bne wcfg
        lda #4
        sta $d078

; reorder res[pass][cfg][probe] into disp[cfg][probe] = bank, high, low
        ldx #0
        ldy #0
-       lda res+224,x
        sta disp,y
        iny
        lda res+112,x
        sta disp,y
        iny
        lda res,x
        sta disp,y
        iny
        inx
        cpx #112
        bne -

        sec
        xce                     ; emulation
        .as
        .xs
        sta $d07f               ; close the registers
        ldx #0
-       lda $d070,x
        sta d07closed,x
        inx
        cpx #16
        bne -
        ldx #15
-       lda $d0b0,x
        sta b0after1,x
        dex
        bpl -
        sta $d07e
        ldx #0
-       lda $d070,x
        sta d07open,x
        inx
        cpx #16
        bne -
        ldx #15
-       lda $d0b0,x
        sta b0after2,x
        dex
        bpl -
        sta $d07b               ; software speed: fast
        sta $d07f
        lda #14
        sta $d020
        cli

; ---- page 1: registers
        lda #$93
        jsr $ffd2
        lda #<b0closed
        sta bp
        lda #>b0closed
        sta bp+1
        ldx #0
p1      stx tmpx
        lda #<lbl
        clc
        adc lblofs,x
        tay
        lda #>lbl
        adc #0
        jsr prstr
        ldx #16
        jsr prhex
        lda #13
        jsr $ffd2
        ldx tmpx
        inx
        cpx #6
        bne p1
        jsr key

; ---- pages 2 and 3: the read map
        lda #<disp
        sta bp
        lda #>disp
        sta bp+1
        lda #0
        sta cfg
pg      lda #$93
        jsr $ffd2
pc      lda #'C'
        jsr $ffd2
        lda cfg
        ora #$30
        jsr $ffd2
        lda #13
        jsr $ffd2
        lda #0
        sta tmpx
pp      ldx #3
        jsr prhex
        lda #' '
        jsr $ffd2
        inc tmpx
        lda tmpx
        cmp #5
        beq nl
        cmp #10
        beq nl
        cmp #NPROBE
        bne pp
nl      lda #13
        jsr $ffd2
        lda tmpx
        cmp #NPROBE
        bne pp
        inc cfg
        lda cfg
        cmp #4
        beq pk
        cmp #8
        bne pc
pk      jsr key
        lda cfg
        cmp #8
        bne pg

; ---- page 4: write test
        lda #$93
        jsr $ffd2
        lda #<wres
        sta bp
        lda #>wres
        sta bp+1
        lda #0
        sta cfg
pw      ldx #NPROBE
        jsr prhex
        lda #13
        jsr $ffd2
        inc cfg
        lda cfg
        cmp #8
        bne pw

; ---- save the raw results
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
        lda #<b0closed
        sta ptr
        lda #>b0closed
        sta ptr+1
        lda #ptr
        ldx #<bufend
        ldy #>bufend
        jsr $ffd8
        rts

; A/Y = string (zero terminated); wait: A = high, Y = low
prstr   sta ptr+1
        sty ptr
        ldy #0
-       lda (ptr),y
        beq +
        jsr $ffd2
        iny
        bne -
+       rts

; print X bytes at (bp) as hex, advance bp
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

; ---- tag fill, native mode, A8 X16. pass 0 low byte, 1 high byte, 2 bank.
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

probes  .long $020123, $021923, $0ffffe, $100123, $200123
        .long $f62023, $f70123, $400123, $800123, $03a5c7
        .long $0a5b6d, $f1e2d3, $7ffffe, $123456

lbl
l0      .text "B0 CLOSED", 13, 0
l1      .text "B0 OPEN", 13, 0
l2      .text "D07X CLOSED", 13, 0
l3      .text "B0 AFTER", 13, 0
l4      .text "D07X OPEN", 13, 0
l5      .text "B0 AFTER2", 13, 0
lblofs  .byte l0-lbl, l1-lbl, l2-lbl, l3-lbl, l4-lbl, l5-lbl
name    .text "@0:SIMMOUT"
nameend

pass    .byte 0
cfg     .byte 0
bank    .byte 0
tag     .byte 0
tmpx    .byte 0

; results, in the order page 1 prints them (and the file holds them)
b0closed .fill 16
b0open   .fill 16
d07closed .fill 16
b0after1 .fill 16
d07open  .fill 16
b0after2 .fill 16
disp    .fill 336
wres    .fill 112
bufend
res     .fill 336
