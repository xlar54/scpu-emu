; common.asm -- shared by scpubench.asm and scpuanim.asm (64tass)
;
; Timing uses CIA2 timers A+B cascaded as one 32-bit down counter clocked by
; PHI2, so every figure is in C64 cycles (1.0227 MHz NTSC, 0.9852 MHz PAL).
; The CIA is real silicon on both the real SuperCPU and the Pi card, which
; makes it the one clock both machines share.

CHROUT  = $ffd2
strp    = $f9           ; string pointer (2)

; ---- start the 32-bit cycle counter ---------------------------------------
tstart  lda #0
        sta $dd0e
        sta $dd0f
        lda #$ff
        sta $dd04
        sta $dd05
        sta $dd06
        sta $dd07
        lda #%01010001  ; B: count A underflows, force load, start
        sta $dd0f
        lda #%00010001  ; A: PHI2, continuous, force load, start
        sta $dd0e
        rts

; ---- stop it; elapsed = cycles since tstart --------------------------------
tstop   lda #0
        sta $dd0e
        lda $dd04
        eor #$ff
        sta elapsed
        lda $dd05
        eor #$ff
        sta elapsed+1
        lda $dd06
        eor #$ff
        sta elapsed+2
        lda $dd07
        eor #$ff
        sta elapsed+3
        rts

; ---- wait for the top of the next frame ------------------------------------
waitframe
-       bit $d011
        bpl -
-       bit $d011
        bmi -
        rts

; ---- PAL/NTSC: palflag = 0 NTSC, 1 PAL --------------------------------------
detstd  lda #0
        sta maxr
-       bit $d011
        bmi -
-       bit $d011
        bpl -
-       lda $d012
        cmp maxr
        bcc +
        sta maxr
+       bit $d011
        bmi -
        lda #0
        ldx maxr
        cpx #$20
        bcc +
        lda #1
+       sta palflag
        rts

; ---- num = num / den, rem = remainder (all 32 bit) --------------------------
div32   lda #0
        sta rem
        sta rem+1
        sta rem+2
        sta rem+3
        ldx #32
-       asl num
        rol num+1
        rol num+2
        rol num+3
        rol rem
        rol rem+1
        rol rem+2
        rol rem+3
        sec
        lda rem
        sbc den
        tay
        lda rem+1
        sbc den+1
        sta dtmp
        lda rem+2
        sbc den+2
        sta dtmp+1
        lda rem+3
        sbc den+3
        bcc +
        sta rem+3
        lda dtmp+1
        sta rem+2
        lda dtmp
        sta rem+1
        sty rem
        inc num
+       dex
        bne -
        rts

; ---- print num as decimal, right aligned in A columns -----------------------
prdec   sta width
        lda #0
        sta ndig
-       lda #10
        sta den
        lda #0
        sta den+1
        sta den+2
        sta den+3
        jsr div32
        lda rem
        ora #$30
        pha
        inc ndig
        lda num
        ora num+1
        ora num+2
        ora num+3
        bne -
        sec
        lda width
        sbc ndig
        bcc +
        beq +
        tax
-       lda #$20
        jsr CHROUT
        dex
        bne -
+
-       pla
        jsr CHROUT
        dec ndig
        bne -
        rts

; ---- print zero-terminated string at A (lo) / Y (hi) ------------------------
prstr   sta strp
        sty strp+1
        ldy #0
-       lda (strp),y
        beq +
        jsr CHROUT
        iny
        bne -
+       rts

; ---- print A as two hex digits ----------------------------------------------
prhex   pha
        lsr
        lsr
        lsr
        lsr
        jsr +
        pla
        and #$0f
+       cmp #10
        bcc +
        adc #6
+       adc #$30
        jmp CHROUT

space   lda #$20
        jmp CHROUT

; ---- print "NTSC" or "PAL" ---------------------------------------------------
prstd   lda palflag
        bne +
        lda #<s_ntsc
        ldy #>s_ntsc
        jmp prstr
+       lda #<s_pal
        ldy #>s_pal
        jmp prstr
s_ntsc  .text "NTSC", 0
s_pal   .text "PAL ", 0

; ---- SuperCPU present?  Z set = yes ------------------------------------------
; $D0BC bit 7 reads 1 on a stock machine (nothing decodes it), 0 on a SuperCPU.
havescpu
        lda $d0bc
        and #$80
        rts

; ---- optimisation mode: save / select / restore ------------------------------
; mode in X: 0 = $D074 (VIC bank 2), 1 = $D075 (bank 1), 2 = $D076 (BASIC,
; mirror only $0400-$07FF), 3 = $D077 (none, mirror everything)
saveopt lda $d0b4
        rol
        rol
        rol
        and #3
        sta oldopt
        rts
setopt  sta $d07e
        sta $d074,x
        sta $d07f
        rts
restopt ldx oldopt
        jmp setopt

elapsed .dword 0
num     .dword 0
den     .dword 0
rem     .dword 0
dtmp    .word 0
width   .byte 0
ndig    .byte 0
maxr    .byte 0
palflag .byte 0
oldopt  .byte 0
