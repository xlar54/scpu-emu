; scpubench -- SuperCPU 64 timing comparison (real card vs SCPU-EMU)
;
; LOAD"SCPUBENCH",8 : RUN.  Takes about half a minute; the screen blanks and
; returns once per test. Each test is a fixed amount of work timed in C64
; cycles by CIA2, run twice: display on (badlines present) and display off.
;
;   ON / OFF   elapsed C64 cycles, display on / display blanked
;   XON / XOFF 65816 cycles executed per C64 cycle. A 20 MHz card with
;              nothing in its way reads 19.55 on NTSC and 20.30 on PAL.
;
; Lower ON/OFF is faster. Run it on both machines and compare line by line.
; Tests marked * are limited by the C64 bus, not by the processor.
;
; Build: 64tass -o scpubench.prg scpubench.asm

        .cpu "65816"
        * = $0801
        .word (+), 10
        .byte $9e
        .text "2061"
        .byte 0
+       .word 0

tp      = $f7           ; test table pointer (2)
buf     = $c000         ; scratch RAM, not mirrored in BASIC optimisation
ESIZE   = 15            ; table entry: 9 name, 2 routine, 4 nominal*100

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
        jsr setopt      ; BASIC optimisation for everything not marked
        sta $d07b       ; turbo

        lda #<s_title
        ldy #>s_title
        jsr prstr
        jsr prstd
        lda #<s_b0
        ldy #>s_b0
        jsr prstr
        lda $d0b0
        jsr prhex
        lda #<s_b5
        ldy #>s_b5
        jsr prstr
        lda $d0b5
        jsr prhex
        lda #<s_head
        ldy #>s_head
        jsr prstr

        ; SuperRAM test only if the DOS pointers show free expansion RAM
        lda #NTESTS
        sta tleft
        lda $d27f
        beq nosram
        cmp $d27d
        beq nosram
        bcc nosram
        lda $d27d
        cmp #2
        bcc nosram
        sta sr1+3
        sta sr2+3
        jmp +
nosram  dec tleft
+
        lda #<tests
        sta tp
        lda #>tests
        sta tp+1

nexttest
        ldy #9
        lda (tp),y
        sta tvec
        iny
        lda (tp),y
        sta tvec+1

        jsr runone
        ldx #3
-       lda elapsed,x
        sta reson,x
        dex
        bpl -
        lda $d011
        and #$ef
        sta $d011
        jsr waitframe
        jsr runone
        ldx #3
-       lda elapsed,x
        sta resoff,x
        dex
        bpl -
        lda $d011
        ora #$10
        sta $d011

        ldy #0
-       lda (tp),y
        jsr CHROUT
        iny
        cpy #9
        bne -
        jsr space
        ldx #3
-       lda reson,x
        sta num,x
        dex
        bpl -
        lda #7
        jsr prdec
        jsr space
        ldx #3
-       lda resoff,x
        sta num,x
        dex
        bpl -
        lda #7
        jsr prdec
        jsr space
        ldx #3
-       lda reson,x
        sta den,x
        dex
        bpl -
        jsr ratio
        jsr space
        ldx #3
-       lda resoff,x
        sta den,x
        dex
        bpl -
        jsr ratio

        clc
        lda tp
        adc #ESIZE
        sta tp
        bcc +
        inc tp+1
+       dec tleft
        beq +
        lda #13
        jsr CHROUT
        jmp nexttest
+
        jsr restopt
        sta $d07b
        cli
        rts

; one timed run of the current test, started at the top of a frame
runone  jsr waitframe
        jsr tstart
        jsr calltest
        jmp tstop
calltest
        jmp (tvec)

; print nominal*100 / den as NN.NN   (den preset by caller)
ratio   lda den
        ora den+1
        ora den+2
        ora den+3
        bne +
        lda #<s_dash
        ldy #>s_dash
        jmp prstr
+       ldy #11
-       lda (tp),y
        sta num-11,y
        iny
        cpy #15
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
        lda #2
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

; ============================ the tests ====================================
; Every loop is 65536 iterations (X and Y both count 256) times "oc".
; Cycle counts in the table are the 65816 emulation-mode figures for the
; loop body plus 5 for DEX/BNE.

t_nop   lda #4
        sta oc
nopbody ldx #0
        ldy #0
-       nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        dex
        bne -
        dey
        bne -
        dec oc
        bne -
        rts

t_zp    lda #5
        sta oc
        ldx #0
        ldy #0
-       inc $fb
        lda $fb
        sta $fc
        dex
        bne -
        dey
        bne -
        dec oc
        bne -
        rts

t_absrd lda #5
        sta oc
        ldx #0
        ldy #0
-       lda buf,x
        adc buf+256,x
        eor buf
        dex
        bne -
        dey
        bne -
        dec oc
        bne -
        rts

t_abswr lda #6
        sta oc
        ldx #0
        ldy #0
-       sta buf,x
        sta buf+256
        dex
        bne -
        dey
        bne -
        dec oc
        bne -
        rts

t_stack lda #4
        sta oc
        ldx #0
        ldy #0
-       pha
        pla
        jsr dummy
        dex
        bne -
        dey
        bne -
        dec oc
        bne -
dummy   rts

t_indy  lda #5
        sta oc
        lda #<buf
        sta $fb
        sta $fd
        lda #>buf
        sta $fc
        lda #>buf+1
        sta $fe
        ldx #0
        ldy #0
-       lda ($fb),y
        sta ($fd),y
        dex
        bne -
        dey
        bne -
        dec oc
        bne -
        rts

; native mode, 16-bit accumulator and index registers
t_16    clc
        xce
        rep #$30
        .al
        .xl
        ldy #4
t16o    ldx #0
-       lda buf
        clc
        adc #$1234
        sta buf+2
        dex
        bne -
        dey
        bne t16o
        sec
        xce
        .as
        .xs
        rts

; 16K block move inside bank 0, $4000 -> $8000, forty times
t_mvn   lda #40
        sta oc
        lda #0
        sta oc+1
        phb
        clc
        xce
        rep #$30
        .al
        .xl
-       lda #$3fff
        ldx #$4000
        ldy #$8000
        mvn 0,0
        dec oc
        bne -
        sec
        xce
        .as
        .xs
        plb
        rts

; long reads from bank 1 (the ROM image)
t_long  lda #5
        sta oc
        ldx #0
        ldy #0
-       lda $01e000,x
        eor $01e100,x
        dex
        bne -
        dey
        bne -
        dec oc
        bne -
        rts

; BASIC ROM floating point: SQR(2), 64 times
t_sqr   lda #64
        sta oc
-       lda #<ftwo
        ldy #>ftwo
        jsr $bba2       ; MOVFM
        jsr $bf71       ; SQR
        dec oc
        bne -
        rts
ftwo    .byte $82, $00, $00, $00, $00

; the NOP loop again with the KERNAL's 60 Hz interrupt running
t_irq   lda #4
        sta oc
        cli
        jsr nopbody
        sei
        rts

; * back-to-back mirrored writes: rewrite screen RAM with its own contents
t_scrwr lda #2
        sta oc
        ldx #0
        ldy #0
-       lda $0400,x
        sta $0400,x
        dex
        bne -
        dey
        bne -
        dec oc
        bne -
        rts

; * one mirrored write every 49 cycles: the write buffer should hide it
t_spars lda #2
        sta oc
        lda $0400
        ldx #0
        ldy #0
-       sta $0400
        .fill 20, $ea
        dex
        bne -
        dey
        bne -
        dec oc
        bne -
        rts

; * no optimisation: every RAM write is mirrored
t_noopt ldx #3
        jsr setopt
        lda #2
        sta oc
        ldx #0
        ldy #0
-       sta buf,x
        dex
        bne -
        dey
        bne -
        dec oc
        bne -
        ldx #2
        jmp setopt

; * colour RAM rewritten with its own contents
t_color ldx #0
        ldy #0
-       lda $d800,x
        sta $d800,x
        dex
        bne -
        dey
        bne -
        rts

; * VIC register read
t_vicrd lda #2
        sta oc
        ldx #0
        ldy #0
-       lda $d012
        dex
        bne -
        dey
        bne -
        dec oc
        bne -
        rts

; * VIC register write (border colour rewritten with itself)
t_vicwr lda #2
        sta oc
        lda $d020
        ldx #0
        ldy #0
-       sta $d020
        dex
        bne -
        dey
        bne -
        dec oc
        bne -
        rts

; * CIA register read
t_ciard lda #2
        sta oc
        ldx #0
        ldy #0
-       lda $dc01
        dex
        bne -
        dey
        bne -
        dec oc
        bne -
        rts

; the NOP loop with the software 1 MHz switch on: should read 1.00
t_1mhz  lda #1
        sta oc
        sta $d07a
        jsr nopbody
        sta $d07b
        rts

; cost of switching speed: 1 MHz on, straight back to turbo
t_spd   ldx #0
        ldy #0
-       sta $d07a
        sta $d07b
        dex
        bne -
        dey
        bne -
        rts

; SuperRAM read and write in the first free expansion bank (contents kept)
t_sram  lda #4
        sta oc
        ldx #0
        ldy #0
sr1     lda $020000,x
sr2     sta $020000,x
        dex
        bne sr1
        dey
        bne sr1
        dec oc
        bne sr1
        rts

ent     .macro
        .text \1
        .word \2
        .dword (\3) * 65536 * 100
        .endm

tests   #ent "NOP LOOP ", t_nop,   21 * 4
        #ent "ZERO PAGE", t_zp,    16 * 5
        #ent "ABS READ ", t_absrd, 17 * 5
        #ent "ABS WRITE", t_abswr, 14 * 6
        #ent "STACK JSR", t_stack, 24 * 4
        #ent "INDIRECT ", t_indy,  16 * 5
        #ent "16BIT ADD", t_16,    20 * 4
        .text "MVN 16K  "
        .word t_mvn
        .dword 7 * 16384 * 40 * 100
        #ent "LONG READ", t_long,  15 * 5
        .text "BASIC SQR"
        .word t_sqr
        .dword SQRNOM * 100
        #ent "NOP + IRQ", t_irq,   21 * 4
        #ent "*SCREENWR", t_scrwr, 14 * 2
        #ent "*SPARSEWR", t_spars, 49 * 2
        #ent "*NOOPT WR", t_noopt, 10 * 2
        #ent "*COLOR WR", t_color, 14 * 1
        #ent "*VIC READ", t_vicrd, 9 * 2
        #ent "*VIC WRIT", t_vicwr, 9 * 2
        #ent "*CIA READ", t_ciard, 9 * 2
        #ent "1MHZ NOP ", t_1mhz,  21 * 1
        #ent "SPD SWTCH", t_spd,   13 * 1
        #ent "SUPERRAM ", t_sram,  15 * 4
NTESTS  = 21
SQRNOM  = 2803850       ; 65816 cycles for 64 x SQR(2), measured in VICE xscpu64

s_title .text 147, "SCPUBENCH 1  ", 0
s_b0    .text " B0:", 0
s_b5    .text " B5:", 0
s_head  .text 13, "TEST           ON     OFF   XON  XOFF", 13, 0
s_none  .text "NO SUPERCPU FOUND", 13, 0
s_dash  .text "  -  ", 0

tvec    .word 0
tleft   .byte 0
oc      .word 0
frac    .byte 0
reson   .dword 0
resoff  .dword 0

        .include "common.asm"
