; scpubench2 -- SuperCPU 64 per-instruction timing (real card vs SCPU-EMU)
;
; LOAD"SCPUBENCH2",8 : RUN.  Two pages; press a key between them. The screen
; is blank while each page is measured.
;
; Every row times ONE kind of instruction (or one short unit), repeated, with
; the cost of the empty loop subtracted. Columns:
;
;   CYCLES  raw elapsed C64 cycles for the row
;   T       time per instruction in 20 MHz clock ticks (50 ns)
;   N       the 65816's documented cycle count for it
;
; On an ideal 20 MHz machine T equals N. T above N is time the machine adds.
; Page 1 is processor and memory; page 2 is everything that touches the C64.
;
; Build: 64tass -o scpubench2.prg scpubench2.asm

        .cpu "65816"
        * = $0801
        .word (+), 10
        .byte $9e
        .text "2061"
        .byte 0
+       .word 0

tp      = $f7
buf     = $c000
hicode  = $c200
ESIZE   = 22            ; 14 name, 2 routine, 4 units, 1 nominal, 1 baseline
NP1     = 21
NP2     = 17

head    .macro
        lda #\1
        sta oc
        ldx #0
        ldy #0
        .endm
tail    .macro
        dex
        bne \1
        dey
        bne \1
        dec oc
        bne \1
        .endm

start   jsr havescpu
        beq +
        lda #<s_none
        ldy #>s_none
        jmp prstr
+       sei
        cld
        lda #$7f
        sta $dd0d
        lda $dd0d
        jsr detstd
        jsr saveopt
        ldx #2
        jsr setopt
        sta $d07b
        lda #<buf
        sta $fb
        sta $fd
        lda #>buf
        sta $fc
        sta $fe
        ; page-crossing pointer: buf+$ff, so every Y but 0 crosses into the
        ; next page. Does the real card charge the extra cycle?
        lda #<(buf+$ff)
        sta $22
        lda #>(buf+$ff)
        sta $23
        ldx #hiend-hisrc-1
-       lda hisrc,x
        sta hicode,x
        dex
        bpl -
        lda $0400
        sta scr0
        lda $d800
        sta col0

        ; SuperRAM row only if the DOS pointers show free expansion RAM
        lda #NP1
        sta rows1
        lda $d27f
        beq nosram
        cmp $d27d
        beq nosram
        bcc nosram
        lda $d27d
        cmp #2
        bcc nosram
        ldx #28
-       sta srops+3,x
        dex
        dex
        dex
        dex
        bpl -
        jmp +
nosram  dec rows1
+
        jsr blank
        lda #<t_base1
        ldy #>t_base1
        jsr runraw
        ldx #3
-       lda elapsed,x
        sta base,x
        dex
        bpl -
        lda #<t_base2
        ldy #>t_base2
        jsr runraw
        ldx #3
-       lda elapsed,x
        sta base+4,x
        dex
        bpl -
        lda #<t_basen
        ldy #>t_basen
        jsr runraw
        ldx #3
-       lda elapsed,x
        sta base+8,x
        dex
        bpl -

        lda #<tab1
        ldy #>tab1
        ldx rows1
        jsr runpage
        jsr unblank
        lda #<s_t1
        ldy #>s_t1
        jsr prstr
        jsr prstd
        lda #<s_head
        ldy #>s_head
        jsr prstr
        lda #<tab1
        ldy #>tab1
        ldx rows1
        jsr prpage

        cli
-       jsr $ffe4
        beq -
        sei

        jsr blank
        lda #<tab2
        ldy #>tab2
        ldx #NP2
        jsr runpage
        lda scr0
        sta $0400
        lda col0
        sta $d800
        jsr unblank
        lda #<s_t2
        ldy #>s_t2
        jsr prstr
        jsr prstd
        lda #<s_head
        ldy #>s_head
        jsr prstr
        lda #<tab2
        ldy #>tab2
        ldx #NP2
        jsr prpage

        jsr restopt
        sta $d07b
        cli
        rts

blank   lda $d011
        and #$ef
        sta $d011
        jsr waitframe
        jmp waitframe
unblank lda $d011
        ora #$10
        sta $d011
        rts

; time the routine at A/Y
runraw  sta tvec
        sty tvec+1
runone  jsr waitframe
        jsr tstart
        jsr calltest
        jmp tstop
calltest
        jmp (tvec)

; measure X rows of the table at A/Y into res[]
runpage sta tp
        sty tp+1
        stx tleft
        lda #0
        sta ri
-       ldy #14
        lda (tp),y
        sta tvec
        iny
        lda (tp),y
        sta tvec+1
        jsr runone
        ldx ri
        ldy #0
-       lda elapsed,y
        sta res,x
        inx
        iny
        cpy #4
        bne -
        stx ri
        jsr nextrow
        dec tleft
        bne --
        rts

nextrow clc
        lda tp
        adc #ESIZE
        sta tp
        bcc +
        inc tp+1
+       rts

; print X rows of the table at A/Y from res[]
prpage  sta tp
        sty tp+1
        stx tleft
        lda #0
        sta ri
prrow   ldy #0
-       lda (tp),y
        jsr CHROUT
        iny
        cpy #14
        bne -
        ldx ri
        ldy #0
-       lda res,x
        sta num,y
        sta diff,y
        inx
        iny
        cpy #4
        bne -
        stx ri
        lda #8
        jsr prdec
        ; diff = elapsed - baseline, floored at zero
        ldy #21
        lda (tp),y
        asl
        asl
        tax
        sec
        lda diff
        sbc base,x
        sta diff
        lda diff+1
        sbc base+1,x
        sta diff+1
        lda diff+2
        sbc base+2,x
        sta diff+2
        lda diff+3
        sbc base+3,x
        sta diff+3
        bcs +
        lda #0
        sta diff
        sta diff+1
        sta diff+2
        sta diff+3
+       ; num = diff * K   (K = 20 MHz ticks per C64 cycle, x100)
        lda #<1956
        ldx #>1956
        ldy palflag
        beq +
        lda #<2030
        ldx #>2030
+       sta kk
        stx kk+1
        lda #0
        sta num
        sta num+1
        sta num+2
        sta num+3
        ldx #16
-       asl num
        rol num+1
        rol num+2
        rol num+3
        asl kk
        rol kk+1
        bcc +
        clc
        lda num
        adc diff
        sta num
        lda num+1
        adc diff+1
        sta num+1
        lda num+2
        adc diff+2
        sta num+2
        lda num+3
        adc diff+3
        sta num+3
+       dex
        bne -
        ldy #16
-       lda (tp),y
        sta den-16,y
        iny
        cpy #20
        bne -
        jsr div32
        lda #100
        sta den
        lda #0
        sta den+1
        sta den+2
        sta den+3
        jsr div32
        lda rem
        sta frac
        lda #5
        jsr prdec
        lda #'.'
        jsr CHROUT
        lda frac
        ldx #$30
-       cmp #10
        bcc +
        sbc #10
        inx
        bne -
+       pha
        txa
        jsr CHROUT
        pla
        ora #$30
        jsr CHROUT
        ldy #20
        lda (tp),y
        sta num
        lda #0
        sta num+1
        sta num+2
        sta num+3
        lda #4
        jsr prdec
        jsr nextrow
        dec tleft
        beq +
        lda #13
        jsr CHROUT
        jmp prrow
+       rts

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

ent     .macro
        .text \1
        .word \2
        .dword \3
        .byte \4, \5
        .endm
U8      = 65536 * 2 * 8         ; 8 copies, two passes
U1      = 65536

tab1    #ent "NOP           ", t_nop,  U8, 2, 1
        #ent "LDA #IMM      ", t_imm,  U8, 2, 1
        #ent "LDA ZP        ", t_ldzp, U8, 3, 1
        #ent "STA ZP        ", t_stzp, U8, 3, 1
        #ent "INC ZP        ", t_inzp, U8, 5, 1
        #ent "LDA ABS       ", t_ldab, U8, 4, 1
        #ent "STA ABS       ", t_stab, U8, 4, 1
        #ent "LDA ABS,X     ", t_ldax, U8, 4, 1
        #ent "LDA (ZP),Y    ", t_ldiy, U8, 5, 1
        #ent "STA (ZP),Y    ", t_stiy, U8, 6, 1
        #ent "PHA PLA       ", t_phpl, U8, 7, 1
        #ent "JSR RTS       ", t_jsr,  U8, 12, 1
        #ent "JMP           ", t_jmp,  U8, 3, 1
        #ent "LDA LONG BK1  ", t_long, U8, 5, 1
        #ent "LDA ROM E000  ", t_rom,  U8, 4, 1
        #ent "16B LDA ABS   ", t_nlda, U8, 5, 2
        #ent "16B ADC #IMM  ", t_nadc, U8, 3, 2
        #ent "16B STA ABS   ", t_nsta, U8, 5, 2
        #ent "LDA (ZP),Y PGX", t_ldix, U8, 6, 1
        #ent "STA (ZP),Y PGX", t_stix, U8, 6, 1
        #ent "LDA SUPERRAM  ", t_sram, U8, 5, 1

tab2    #ent "W 0400 SAME   ", t_w4s,  U1, 4, 0
        #ent "W 0400 CHANGE ", t_w4c,  U1, 6, 0
        #ent "W 0400 CHG+40 ", t_w4g,  U1, 46, 0
        #ent "R 0400        ", t_r4,   U1, 4, 0
        #ent "NOOPT W SAME  ", t_wns,  U1, 4, 0
        #ent "NOOPT W CHANGE", t_wnc,  U1, 6, 0
        #ent "NOOPT W ZP CHG", t_wnz,  U1, 5, 0
        #ent "W D800 SAME   ", t_wcs,  U1, 4, 0
        #ent "W D800 CHANGE ", t_wcc,  U1, 6, 0
        #ent "R D800        ", t_rc,   U1, 4, 0
        #ent "R D012        ", t_rvic, U1, 4, 0
        #ent "W D020        ", t_wvic, U1, 4, 0
        #ent "R DC01        ", t_rcia, U1, 4, 0
        #ent "R D0B0        ", t_rscpu, U1, 4, 0
        #ent "W D07A+D07B   ", t_spd,  U1, 8, 0
        #ent "W D07B        ", t_spdf, U1, 4, 0
        #ent "NOP AGAIN     ", t_nop2, U8, 2, 1

s_t1    .text 147, "SCPUBENCH2 P1 CPU   ", 0
s_t2    .text 147, "SCPUBENCH2 P2 BUS   ", 0
s_head  .text 13, "TEST            CYCLES       T   N", 13, 0
s_none  .text "NO SUPERCPU FOUND", 13, 0

tvec    .word 0
tleft   .byte 0
rows1   .byte 0
ri      .byte 0
oc      .word 0
frac    .byte 0
scr0    .byte 0
col0    .byte 0
kk      .word 0
diff    .dword 0
base    .fill 12
res     .fill 4 * 22

        .include "common.asm"
