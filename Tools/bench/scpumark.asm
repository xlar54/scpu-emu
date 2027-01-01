; scpumark -- the whole SuperCPU 64 benchmark in one program
;
; LOAD"SCPUMARK",8 : RUN.  No keys are needed while it measures (about forty
; seconds: the screen is blank for the first half, then three animations run).
; It ends on a SUMMARY page; SPACE steps through the detail pages, Q quits.
;
;   SUMMARY  seven headline figures, each beside the figure a real CMD
;            SuperCPU 64 gave and as a percentage of it, and one accuracy score
;            (100 less each row's distance from the real figure, averaged;
;            a row that is too fast loses as much as one too slow)
;   CPU      scpubench2 page 1: one instruction per row (CYCLES, T, N)
;   BUS      scpubench2 page 2: everything that touches the C64
;   DISPLAY  scpuanim: PLASMA, SCROLL, BITMAP in cycles and frames a second
;
; The measured code is the SAME source as scpubench2 and scpuanim
; (bench2_tests.asm, anim_tests.asm) and sits at the same addresses -- the
; instruction rows at $0ADD, the animations at $4086 with the same low bytes
; as the original $0986 -- because a loop branch or an indexed read that
; crosses a page costs a cycle, and the real card's reference figures were
; taken with that layout. So a row here can be compared with any earlier run.
;
; The summary's REAL column is an NTSC machine (README.md has the full tables):
;   CPU SPEED      20 MHz x (documented cycles / measured time) over the
;                  twenty instruction rows; SuperRAM is left out
;   SCREEN WRITE   C64 cycles per changed write to $0400
;   COLOUR WRITE   C64 cycles per changed write to $D800
;   VIC/CIA ACCESS C64 cycles per access, mean of R D012, W D020, R DC01
;   PLASMA/SCROLL/BITMAP  frames a second; the percentage compares cycles, so
;                  it is right on PAL too although the REAL fps shown is NTSC
;
; Build: 64tass -o scpumark.prg scpumark.asm

        .cpu "65816"
        * = $0801
        .word (+), 10
        .byte $9e
        .text "2061"
        .byte 0
+       .word 0

tp      = $f7
rp      = $24           ; result pointer (2)
buf     = $c000
hicode  = $c200
scr     = $fb
col     = $fd
FRAMES  = 1024
ESIZE   = 22            ; 14 name, 2 routine, 4 units, 1 nominal, 1 baseline
NP1     = 21
NP2     = 17
NCPU    = 20            ; rows of page 1 in the CPU SPEED figure (no SuperRAM)
        .weak
STARTPAGE = 0           ; -D STARTPAGE=n opens on a detail page (for testing)
        .endweak

AHI     = $4086         ; where the animation code runs (original: $0986)
xs      = $476d         ; original: $106d -- indexed, so the low byte matters
avars   = $4795
passes  = avars
frame   = avars+1
eflag   = avars+2
row     = avars+3
cnt     = avars+4
xi      = avars+5
yi      = avars+6
t1      = avars+7
t2      = avars+8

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

start   jmp main

        .include "common.asm"

        .cerror * > $0add, "no room before the instruction rows"
        .fill $0add - *, 0
        .include "bench2_tests.asm"
        .cerror * != $1062, "instruction rows moved"

; ============================ main ==========================================
main    jsr havescpu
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
        ; The animation block is stored after the program and may straddle
        ; $2000, which BITMAP clears. Copy it up once; a second RUN finds the
        ; copy still at $4086 and must not copy the wiped original again.
        lda copied
        bne +
        jsr copyhi
        inc copied
+       ldx #2
        jsr setopt
        sta $d07b
        lda #<buf
        sta $fb
        sta $fd
        lda #>buf
        sta $fc
        sta $fe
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

        lda #<res1
        sta rp
        lda #>res1
        sta rp+1
        lda #<tab1
        ldy #>tab1
        ldx rows1
        jsr runpage
        lda #<res2
        sta rp
        lda #>res2
        sta rp+1
        lda #<tab2
        ldy #>tab2
        ldx #NP2
        jsr runpage
        lda scr0
        sta $0400
        lda col0
        sta $d800
        jsr unblank

        ; ---- the three animations, exactly as scpuanim runs them ------------
        lda #0
        sta $d020
        sta $d021
        lda #147
        jsr CHROUT
        ldx #2
        jsr setopt
        jsr waitframe
        jsr tstart
        jsr plasma
        jsr tstop
        ldx #3
-       lda elapsed,x
        sta r1,x
        dex
        bpl -
        jsr waitframe
        jsr tstart
        jsr scroll
        jsr tstop
        ldx #3
-       lda elapsed,x
        sta r2,x
        dex
        bpl -
        ldx #3
        jsr setopt
        jsr waitframe
        jsr tstart
        jsr bitmap
        jsr tstop
        ldx #3
-       lda elapsed,x
        sta r3,x
        dex
        bpl -

        lda #$1b
        sta $d011
        lda #$15
        sta $d018
        jsr restopt
        sta $d07b
        lda #14
        sta $d020
        lda #6
        sta $d021
        cli
        lda #STARTPAGE
        sta page

show    lda page
        asl
        tax
        lda ptab+1,x
        pha
        lda ptab,x
        pha
        rts
ptab    .word pg0-1, pg1-1, pg2-1, pg3-1

keys    lda #<s_hint
        ldy #>s_hint
        jsr prstr
-       jsr $ffe4
        beq -
        cmp #'Q'
        beq +
        inc page
        lda page
        and #3
        sta page
        jmp show
+       lda #147
        jmp CHROUT

; ---- CPU page ----------------------------------------------------------------
pg1     lda #<s_t1
        ldy #>s_t1
        jsr prstr
        jsr prstd
        lda #<s_head
        ldy #>s_head
        jsr prstr
        lda #<res1
        sta rp
        lda #>res1
        sta rp+1
        lda #<tab1
        ldy #>tab1
        ldx rows1
        jsr prpage
        jmp keys

; ---- BUS page ----------------------------------------------------------------
pg2     lda #<s_t2
        ldy #>s_t2
        jsr prstr
        jsr prstd
        lda #<s_head
        ldy #>s_head
        jsr prstr
        lda #<res2
        sta rp
        lda #>res2
        sta rp+1
        lda #<tab2
        ldy #>tab2
        ldx #NP2
        jsr prpage
        jmp keys

; ---- DISPLAY page ------------------------------------------------------------
pg3     lda #<s_t3
        ldy #>s_t3
        jsr prstr
        jsr prstd
        lda #13
        jsr CHROUT
        lda #13
        jsr CHROUT
        lda #<s_p
        ldy #>s_p
        ldx #r1-r1
        jsr result
        lda #<s_s
        ldy #>s_s
        ldx #r2-r1
        jsr result
        lda #<s_b
        ldy #>s_b
        ldx #r3-r1
        jsr result
        jmp keys

; print one result line: name at A/Y, result at r1+X
result  stx rx
        jsr prstr
        ldx rx
        ldy #0
-       lda r1,x
        sta num,y
        inx
        iny
        cpy #4
        bne -
        lda #8
        jsr prdec
        lda #<s_cyc
        ldy #>s_cyc
        jsr prstr
        jsr fps10
        lda #5
        jsr pr1dp
        lda #<s_fps
        ldy #>s_fps
        jsr prstr
        lda #13
        jmp CHROUT

; ---- SUMMARY page ------------------------------------------------------------
pg0     lda #<s_t0
        ldy #>s_t0
        jsr prstr
        jsr prstd
        lda #<s_h0
        ldy #>s_h0
        jsr prstr
        lda #0
        sta tot
        sta tot+1

        ; CPU SPEED: MHz x 100 = sum(N) * 200000 / sum(T x 100)
        lda #<s_n0
        ldy #>s_n0
        jsr prstr
        lda #<tab1
        sta tp
        lda #>tab1
        sta tp+1
        lda #<res1
        sta rp
        lda #>res1
        sta rp+1
        lda #NCPU
        sta tleft
        lda #0
        sta sumn
        ldx #3
-       sta sumt,x
        dex
        bpl -
-       jsr rowt
        clc
        lda sumt
        adc num
        sta sumt
        lda sumt+1
        adc num+1
        sta sumt+1
        lda sumt+2
        adc num+2
        sta sumt+2
        lda sumt+3
        adc num+3
        sta sumt+3
        ldy #20
        lda (tp),y
        clc
        adc sumn
        sta sumn
        jsr nextrow
        jsr nextres
        dec tleft
        bne -
        lda #$40                ; 200000 = $030D40
        sta diff
        lda #$0d
        sta diff+1
        lda #$03
        sta diff+2
        lda #0
        sta diff+3
        sta kk+1
        lda sumn
        sta kk
        jsr mulkk
        ldx #3
-       lda sumt,x
        sta den,x
        dex
        bpl -
        jsr div32
        lda #0
        jsr sumval

        ; SCREEN WRITE: W 0400 CHANGE, raw cycles / 65536
        lda #<s_n1
        ldy #>s_n1
        jsr prstr
        ldx #1*4
        jsr bus1
        lda #1
        jsr sumval

        ; COLOUR WRITE: W D800 CHANGE
        lda #<s_n2
        ldy #>s_n2
        jsr prstr
        ldx #8*4
        jsr bus1
        lda #2
        jsr sumval

        ; VIC/CIA ACCESS: (R D012 + W D020 + R DC01) / 3
        lda #<s_n3
        ldy #>s_n3
        jsr prstr
        clc
        lda res2+40
        adc res2+44
        sta diff
        lda res2+41
        adc res2+45
        sta diff+1
        lda res2+42
        adc res2+46
        sta diff+2
        lda res2+43
        adc res2+47
        sta diff+3
        clc
        lda diff
        adc res2+48
        sta diff
        lda diff+1
        adc res2+49
        sta diff+1
        lda diff+2
        adc res2+50
        sta diff+2
        lda diff+3
        adc res2+51
        sta diff+3
        lda #100
        sta kk
        lda #0
        sta kk+1
        jsr mulkk
        lda #0                  ; / (3 * 65536)
        sta den
        sta den+1
        sta den+3
        lda #3
        sta den+2
        jsr div32
        lda #3
        jsr sumval

        lda #<s_n4
        ldy #>s_n4
        jsr prstr
        lda #4
        jsr fpsrow
        lda #<s_n5
        ldy #>s_n5
        jsr prstr
        lda #5
        jsr fpsrow
        lda #<s_n6
        ldy #>s_n6
        jsr prstr
        lda #6
        jsr fpsrow

        ; accuracy = mean of the seven rows' closeness to the real card
        lda #<s_ov
        ldy #>s_ov
        jsr prstr
        lda tot
        sta num
        lda tot+1
        sta num+1
        lda #0
        sta num+2
        sta num+3
        sta den+1
        sta den+2
        sta den+3
        lda #7
        sta den
        jsr div32
        lda #3
        jsr prdec
        lda #<s_ov2
        ldy #>s_ov2
        jsr prstr
        jmp keys

; num = raw cycles of BUS row X/4, x 100 / 65536
bus1    ldy #0
-       lda res2,x
        sta diff,y
        inx
        iny
        cpy #4
        bne -
        lda #100
        sta kk
        lda #0
        sta kk+1
        jsr mulkk
        lda num+2
        sta num
        lda num+3
        sta num+1
        lda #0
        sta num+2
        sta num+3
        rts

; one summary row whose value x 100 is in num; A = row (0-3). Prints the
; value, the real card's figure and the percentage, and adds it to the total.
sumval  sta srow
        ldx #3
-       lda num,x
        sta val,x
        dex
        bpl -
        lda #8
        jsr pr2dp
        jsr prreal
        ldx srow
        lda rdir,x
        bne lowb
        ldx #3                  ; higher is better: value * 100 / real
-       lda val,x
        sta diff,x
        dex
        bpl -
        jsr k100
        jsr realden
        jmp sv2
lowb    jsr realden             ; lower is better: real * 100 / value
        ldx #3
-       lda den,x
        sta diff,x
        dex
        bpl -
        jsr k100
        ldx #3
-       lda val,x
        sta den,x
        dex
        bpl -
sv2     jsr div32
prpct   lda num+1               ; accuracy: a row counts 100 less its distance
        bne pzero               ; from 100 either way, so too fast costs as
        lda num                 ; much as too slow and the two cannot cancel
        cmp #101
        bcc padd
        lda #200
        sec
        sbc num
        bcs padd
pzero   lda #0
padd    clc
        adc tot
        sta tot
        bcc +
        inc tot+1
+       lda #6
        jsr prdec
        lda #13
        jmp CHROUT

k100    lda #100
        sta kk
        lda #0
        sta kk+1
        jmp mulkk

prreal  lda srow
        asl
        tax
        lda rstr,x
        ldy rstr+1,x
        jmp prstr

realden lda srow
        asl
        tax
        lda real100,x
        sta den
        lda real100+1,x
        sta den+1
        lda #0
        sta den+2
        sta den+3
        rts

; one fps row; A = row (4-6)
fpsrow  sta srow
        sec
        sbc #4
        asl
        asl
        sta rx
        jsr fps10
        lda #9
        jsr pr1dp
        jsr prreal
        ldx rx
        ldy #0
-       lda realc,x
        sta num,y
        lda r1,x
        sta den,y
        inx
        iny
        cpy #4
        bne -
        jsr div32
        jmp prpct

; num = fps x 10 for the result at r1+rx
; fps*10 = FRAMES * clock * 10 / elapsed, both sides pre-divided by 4
fps10   ldx rx
        ldy #0
-       lda r1,x
        sta den,y
        inx
        iny
        cpy #4
        bne -
        lsr den+3
        ror den+2
        ror den+1
        ror den
        lsr den+3
        ror den+2
        ror den+1
        ror den
        lda den
        ora den+1
        ora den+2
        ora den+3
        beq fz
        ldx #3
        lda palflag
        beq ntk
-       lda kpal,x
        sta num,x
        dex
        bpl -
        bmi go
ntk     lda kntsc,x
        sta num,x
        dex
        bpl ntk
go      jmp div32
fz      lda #0
        sta num
        sta num+1
        sta num+2
        sta num+3
        rts

kntsc   .dword FRAMES * 1022727 * 10 / 4
kpal    .dword FRAMES * 985248 * 10 / 4

; ============================ measuring and printing ========================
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

; measure X rows of the table at A/Y into the results at (rp)
runpage sta tp
        sty tp+1
        stx tleft
-       ldy #14
        lda (tp),y
        sta tvec
        iny
        lda (tp),y
        sta tvec+1
        jsr runone
        ldy #3
-       lda elapsed,y
        sta (rp),y
        dey
        bpl -
        jsr nextrow
        jsr nextres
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
nextres clc
        lda rp
        adc #4
        sta rp
        bcc +
        inc rp+1
+       rts

; num = T x 100 for the table row at (tp) with its result at (rp):
; (elapsed - baseline, floored at zero) * K / units, K = 20 MHz ticks per C64
; cycle x 100
rowt    ldy #3
-       lda (rp),y
        sta diff,y
        dey
        bpl -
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
+       lda #<1956
        ldx #>1956
        ldy palflag
        beq +
        lda #<2030
        ldx #>2030
+       sta kk
        stx kk+1
        jsr mulkk
        ldy #16
-       lda (tp),y
        sta den-16,y
        iny
        cpy #20
        bne -
        jmp div32

; num = diff * kk (kk is 16 bit and is destroyed)
mulkk   lda #0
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
        rts

; print num / 100 right aligned in A columns, a point and two decimals
pr2dp   pha
        lda #100
        jsr setden
        jsr div32
        lda rem
        sta frac
        pla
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
        jmp CHROUT

; print num / 10 right aligned in A columns, a point and one decimal
pr1dp   pha
        lda #10
        jsr setden
        jsr div32
        lda rem
        sta frac
        pla
        jsr prdec
        lda #'.'
        jsr CHROUT
        lda frac
        ora #$30
        jmp CHROUT

setden  sta den
        lda #0
        sta den+1
        sta den+2
        sta den+3
        rts

; print X rows of the table at A/Y from the results at (rp)
prpage  sta tp
        sty tp+1
        stx tleft
prrow   ldy #0
-       lda (tp),y
        jsr CHROUT
        iny
        cpy #14
        bne -
        ldy #3
-       lda (rp),y
        sta num,y
        dey
        bpl -
        lda #8
        jsr prdec
        jsr rowt
        lda #5
        jsr pr2dp
        ldy #20
        lda (tp),y
        jsr setden              ; A, 0, 0, 0 -- then move it to num
        ldx #3
-       lda den,x
        sta num,x
        dex
        bpl -
        lda #4
        jsr prdec
        jsr nextrow
        jsr nextres
        dec tleft
        beq +
        lda #13
        jsr CHROUT
        jmp prrow
+       rts

; copy the animation block to AHI in whole pages. (The first version wrote
; `#>(aend - astore) + 1`, which 64tass reads as the high byte of the sum: six
; pages, so the last 132 bytes -- the plasma's character and colour tables and
; the end of the pixel masks -- stayed zero and PLASMA ran invisibly and fast.)
APAGES  = (aend - astore + 255) / 256
        .cerror AHI + APAGES * 256 > xs + 40, "the copy overruns the animation variables"
copyhi  lda #<astore
        sta tp
        lda #>astore
        sta tp+1
        lda #<AHI
        sta rp
        lda #>AHI
        sta rp+1
        ldx #APAGES
        ldy #0
-       lda (tp),y
        sta (rp),y
        iny
        bne -
        inc tp+1
        inc rp+1
        dex
        bne -
        rts

; ============================ tables ========================================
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

; the real CMD SuperCPU 64 (NTSC), for the summary
rdir    .byte 0, 1, 1, 1                ; 0 = higher is better
real100 .word 1995, 100, 100, 200       ; value x 100, rows 0-3
realc   .dword 340387300, 108890600, 446833700  ; real cycles x 100, rows 4-6
rstr    .word s_r0, s_r1, s_r2, s_r3, s_r4, s_r5, s_r6
s_r0    .text "   19.95", 0
s_r1    .text "    1.00", 0
s_r2    .text "    1.00", 0
s_r3    .text "    2.00", 0
s_r4    .text "   307.6", 0
s_r5    .text "   961.7", 0
s_r6    .text "   234.3", 0

s_t0    .text 147, "SCPUMARK 1  SUMMARY   ", 0
s_t1    .text 147, "SCPUMARK 1  CPU     ", 0
s_t2    .text 147, "SCPUMARK 1  BUS     ", 0
s_t3    .text 147, "SCPUMARK 1  DISPLAY   ", 0
s_head  .text 13, "TEST            CYCLES       T   N", 13, 0
s_h0    .text 13, 13, "                     THIS    REAL %REAL", 13, 0
s_n0    .text "CPU SPEED MHZ ", 0
s_n1    .text "SCREEN WRITE  ", 0
s_n2    .text "COLOUR WRITE  ", 0
s_n3    .text "VIC/CIA ACCESS", 0
s_n4    .text "PLASMA FPS    ", 0
s_n5    .text "SCROLL FPS    ", 0
s_n6    .text "BITMAP FPS    ", 0
s_ov    .text 13, "ACCURACY ", 0
s_ov2   .text "% VS A REAL SUPERCPU 64", 13, 13
        .text "WRITE AND ACCESS ROWS: C64 CYCLES EACH", 13
        .text "1024 FRAMES PER ANIMATION", 13, 0
s_hint  .text 13, "SPACE = NEXT PAGE   Q = QUIT", 0
s_p     .text "PLASMA ", 0
s_s     .text "SCROLL ", 0
s_b     .text "BITMAP ", 0
s_cyc   .text " CYC ", 0
s_fps   .text " FPS", 0
s_none  .text "NO SUPERCPU FOUND", 13, 0

tvec    .word 0
tleft   .byte 0
rows1   .byte 0
oc      .word 0
frac    .byte 0
scr0    .byte 0
col0    .byte 0
kk      .word 0
diff    .dword 0
val     .dword 0
sumt    .dword 0
sumn    .byte 0
tot     .word 0
srow    .byte 0
rx      .byte 0
page    .byte 0
copied  .byte 0
r1      .dword 0
r2      .dword 0
r3      .dword 0
base    .fill 12
res1    .fill 4 * NP1
res2    .fill 4 * NP2

        .cerror * > $2000, "program data reaches the bitmap"

; ---- the animations: stored here, run at AHI ---------------------------------
astore  .logical AHI
        .include "anim_tests.asm"
        .here
aend
        .cerror aend - astore != $0684, "animation block changed size"
