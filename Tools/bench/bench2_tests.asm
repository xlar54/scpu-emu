; ============================ baselines =====================================
t_base1 #head 1
b1l     #tail b1l
        rts
t_base2 #head 2
b2l     #tail b2l
        rts
t_basen clc
        xce
        rep #$30
        .al
        .xl
        ldy #2
bno     ldx #0
bnl     dex
        bne bnl
        dey
        bne bno
        sec
        xce
        .as
        .xs
        rts

; ============================ page 1: processor =============================
; NEVER pass an operand with a comma: 64tass splits macro arguments on it, so
; `#r8 lda buf,x` assembled as LDA BUF and `#r8 sta ($fd),y` as STA ($FD). The
; indexed rows below use .rept directly. (Found 2026-12-31; every earlier
; "(ZP),Y" and "ABS,X" number was really the unindexed form.)
r8      .macro
        .rept 8
        \1
        .endrept
        .endm

t_nop   #head 2
l01     #r8 nop
        #tail l01
        rts
t_imm   #head 2
l02     #r8 lda #$55
        #tail l02
        rts
t_ldzp  #head 2
l03     #r8 lda $02
        #tail l03
        rts
t_stzp  #head 2
l04     #r8 sta $02
        #tail l04
        rts
t_inzp  #head 2
l05     #r8 inc $02
        #tail l05
        rts
t_ldab  #head 2
l06     #r8 lda buf
        #tail l06
        rts
t_stab  #head 2
l07     #r8 sta buf
        #tail l07
        rts
t_ldax  #head 2
l08     .rept 8
        lda buf,x
        .endrept
        #tail l08
        rts
t_ldiy  #head 2
l09     .rept 8
        lda ($fb),y
        .endrept
        #tail l09
        rts
t_stiy  #head 2
l10     .rept 8
        sta ($fd),y
        .endrept
        #tail l10
        rts
t_ldix  #head 2
l09x    .rept 8
        lda ($22),y
        .endrept
        #tail l09x
        rts
t_stix  #head 2
l10x    .rept 8
        sta ($22),y
        .endrept
        #tail l10x
        rts
t_phpl  #head 2
l11     .rept 8
        pha
        pla
        .endrept
        #tail l11
        rts
t_jsr   #head 2
l12     #r8 jsr dummy
        #tail l12
dummy   rts
t_jmp   #head 2
l13     .rept 8
        jmp *+3
        .endrept
        #tail l13
        rts
t_long  #head 2
l14     #r8 lda $01e000
        #tail l14
        rts
t_rom   #head 2
l15     #r8 lda $e000
        #tail l15
        rts
t_nlda  clc
        xce
        rep #$30
        .al
        .xl
        ldy #2
n1o     ldx #0
n1l     #r8 lda buf
        dex
        bne n1l
        dey
        bne n1o
        sec
        xce
        .as
        .xs
        rts
t_nadc  clc
        xce
        rep #$30
        .al
        .xl
        ldy #2
n2o     ldx #0
n2l     #r8 adc #$1234
        dex
        bne n2l
        dey
        bne n2o
        sec
        xce
        .as
        .xs
        rts
t_nsta  clc
        xce
        rep #$30
        .al
        .xl
        ldy #2
n3o     ldx #0
n3l     #r8 sta buf
        dex
        bne n3l
        dey
        bne n3o
        sec
        xce
        .as
        .xs
        rts
; the NOP row again, running from $C200 instead of $08xx
t_hi    lda #2
        sta oc
        ldx #0
        ldy #0
        jmp hicode
hisrc   .logical hicode
hl      #r8 nop
        dex
        bne hl
        dey
        bne hl
        dec oc
        bne hl
        rts
        .here
hiend
t_sram  #head 2
srops   #r8 lda $020000
        #tail srops
        rts

; ============================ page 2: the C64 side ==========================
t_w4s   #head 1
        lda $0400
l20     sta $0400
        #tail l20
        rts
t_w4c   #head 1
l21     txa
        sta $0400
        #tail l21
        rts
t_w4g   #head 1
l22     txa
        sta $0400
        .fill 20, $ea
        #tail l22
        rts
t_r4    #head 1
l23     lda $0400
        #tail l23
        rts
t_wns   ldx #3
        jsr setopt
        #head 1
        lda buf
l24     sta buf
        #tail l24
        ldx #2
        jmp setopt
t_wnc   ldx #3
        jsr setopt
        #head 1
l25     txa
        sta buf
        #tail l25
        ldx #2
        jmp setopt
t_wnz   ldx #3
        jsr setopt
        #head 1
l26     txa
        sta $02
        #tail l26
        ldx #2
        jmp setopt
t_wcs   #head 1
        lda $d800
l27     sta $d800
        #tail l27
        rts
t_wcc   #head 1
l28     txa
        sta $d800
        #tail l28
        rts
t_rc    #head 1
l29     lda $d800
        #tail l29
        rts
t_rvic  #head 1
l30     lda $d012
        #tail l30
        rts
t_wvic  #head 1
        lda $d020
l31     sta $d020
        #tail l31
        rts
t_rcia  #head 1
l32     lda $dc01
        #tail l32
        rts
t_rscpu #head 1
l33     lda $d0b0
        #tail l33
        rts
t_spd   #head 1
l34     sta $d07a
        sta $d07b
        #tail l34
        rts
t_spdf  #head 1
l35     sta $d07b
        #tail l35
        rts
; the first row of page 1 again, to show whether a slow start was a one-off
t_nop2  jmp t_nop
