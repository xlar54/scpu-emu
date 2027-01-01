; scpuanim -- SuperCPU 64 display benchmark (real card vs SCPU-EMU)
;
; LOAD"SCPUANIM",8 : RUN.  Three animations, each a fixed 1024 frames drawn as
; fast as the machine can go, timed in C64 cycles by CIA2:
;
;   PLASMA  text screen: 1000 characters and 1000 colours computed and
;           written per frame (BASIC optimisation, screen RAM mirrored)
;   SCROLL  the whole text screen moved one cell per frame, 1000 mirrored
;           writes back to back
;   BITMAP  hires bitmap, a moving curve of 256 points drawn and erased per
;           frame (no optimisation: every write is mirrored)
;
; The result screen gives cycles and frames per second for each. Watch the
; animations too: tearing, missing cells or stale pixels on one machine and
; not the other are findings in themselves.
;
; Build: 64tass -o scpuanim.prg scpuanim.asm

        .cpu "65816"
        * = $0801
        .word (+), 10
        .byte $9e
        .text "2061"
        .byte 0
+       .word 0

scr     = $fb
col     = $fd
FRAMES  = 1024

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
        sta $d07b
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
        lda #14
        sta $d020
        lda #6
        sta $d021
        lda #<s_title
        ldy #>s_title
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
        cli
        rts

; print one result line: name at A/Y, result at r1+X
result  stx rx
        jsr prstr
        ldx rx
        ldy #0
-       lda r1,x
        sta num,y
        sta den,y
        inx
        iny
        cpy #4
        bne -
        lda #8
        jsr prdec
        lda #<s_cyc
        ldy #>s_cyc
        jsr prstr
        ldx rx
        ldy #0
-       lda r1,x
        sta den,y
        inx
        iny
        cpy #4
        bne -
        ; fps*10 = FRAMES * clock * 10 / elapsed, both sides pre-divided by 4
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
        beq +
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
go      jsr div32
        lda #10
        sta den
        lda #0
        sta den+1
        sta den+2
        sta den+3
        jsr div32
        lda rem
        pha
        lda #5
        jsr prdec
        lda #'.'
        jsr CHROUT
        pla
        ora #$30
        jsr CHROUT
        lda #<s_fps
        ldy #>s_fps
        jsr prstr
+       lda #13
        jmp CHROUT

kntsc   .dword FRAMES * 1022727 * 10 / 4
kpal    .dword FRAMES * 985248 * 10 / 4

; ============================ PLASMA ========================================
plasma  lda #FRAMES / 256
        sta passes
        lda #0
        sta frame
pframe  lda frame
        asl
        clc
        adc frame
        sta t1          ; frame * 3
        ldx #39
-       lda x7,x
        clc
        adc t1
        tay
        lda sintab,y
        sta xs,x
        dex
        bpl -
        lda #<$0400
        sta scr
        sta col
        lda #>$0400
        sta scr+1
        lda #>$d800
        sta col+1
        lda frame
        asl
        asl
        clc
        adc frame
        sta t2          ; frame * 5
        lda #0
        sta row
prow    ldx row
        lda y11,x
        clc
        adc t2
        tax
        lda sintab,x
        sta yv+1
        ldy #39
pcell   lda xs,y
        clc
yv      adc #0
        ror
        lsr
        lsr
        lsr
        lsr
        tax
        lda chartab,x
        sta (scr),y
        lda coltab,x
        sta (col),y
        dey
        bpl pcell
        clc
        lda scr
        adc #40
        sta scr
        sta col
        bcc +
        inc scr+1
        inc col+1
+       inc row
        lda row
        cmp #25
        bne prow
        inc frame
        beq +
        jmp pframe
+       dec passes
        beq +
        jmp pframe
+       rts

; ============================ SCROLL ========================================
scroll  lda #FRAMES / 256
        sta passes
        lda #0
        sta frame
sframe  lda $0400
        pha
        ldx #0
-       lda $0401,x
        sta $0400,x
        inx
        bne -
-       lda $0501,x
        sta $0500,x
        inx
        bne -
-       lda $0601,x
        sta $0600,x
        inx
        bne -
-       lda $0701,x
        sta $0700,x
        inx
        cpx #$e7
        bne -
        pla
        sta $07e7
        inc frame
        bne sframe
        dec passes
        bne sframe
        rts

; ============================ BITMAP ========================================
bitmap  lda #$20
        sta scr+1
        lda #0
        sta scr
        tay
        ldx #$20
-       sta (scr),y
        iny
        bne -
        inc scr+1
        dex
        bne -
        lda #$10
        ldx #0
-       sta $0400,x
        sta $0500,x
        sta $0600,x
        sta $0700,x
        inx
        bne -
        lda #$3b
        sta $d011
        lda #$18
        sta $d018
        lda #FRAMES / 256
        sta passes
        lda #0
        sta frame
        sta eflag
bframe  lda frame
        jsr curve
        lda eflag
        beq +
        lda frame
        sec
        sbc #8
        jsr curve
+       inc frame
        lda frame
        cmp #8
        bne +
        sta eflag
+       lda frame
        bne bframe
        dec passes
        bne bframe
        rts

; XOR-plot the 256-point curve for phase A
curve   sta yi
        asl
        sta xi
        lda #0
        sta cnt
cloop   ldx yi
        lda siny,x
        tay
        lda ylo,y
        sta scr
        lda yhi,y
        sta scr+1
        ldx xi
        lda sintab,x
        tax
        and #$f8
        tay
        lda (scr),y
        eor mask,x
        sta (scr),y
        clc
        lda xi
        adc #3
        sta xi
        clc
        lda yi
        adc #2
        sta yi
        inc cnt
        bne cloop
        rts

; ============================ tables ========================================
sintab  .for i = 0, i < 256, i += 1
        .byte 127.5 + 127.5 * sin(i * pi / 128.0)
        .next
siny    .for i = 0, i < 256, i += 1
        .byte 99.5 + 95.5 * sin(i * pi / 128.0)
        .next
x7      .for i = 0, i < 40, i += 1
        .byte (i * 7) & 255
        .next
y11     .for i = 0, i < 25, i += 1
        .byte (i * 11) & 255
        .next
; bitmap row address for y, plus 32 so x 0-255 sits centred on the screen
ylo     .for i = 0, i < 200, i += 1
        .byte <($2000 + (i >> 3) * 320 + (i & 7) + 32)
        .next
yhi     .for i = 0, i < 200, i += 1
        .byte >($2000 + (i >> 3) * 320 + (i & 7) + 32)
        .next
mask    .for i = 0, i < 256, i += 1
        .byte $80 >> (i & 7)
        .next
chartab .byte $20, $2e, $2c, $3a, $3b, $2d, $2b, $3d
        .byte $2a, $23, $25, $00, $66, $e6, $a0, $a0
coltab  .byte 6, 6, 14, 14, 4, 4, 10, 10, 8, 7, 7, 1, 13, 13, 5, 3

s_title .text 147, 5, "SCPUANIM 1  1024 FRAMES EACH  ", 0
s_p     .text "PLASMA ", 0
s_s     .text "SCROLL ", 0
s_b     .text "BITMAP ", 0
s_cyc   .text " CYC ", 0
s_fps   .text " FPS", 0
s_none  .text "NO SUPERCPU FOUND", 13, 0

r1      .dword 0
r2      .dword 0
r3      .dword 0
xs      .fill 40
passes  .byte 0
frame   .byte 0
eflag   .byte 0
row     .byte 0
cnt     .byte 0
xi      .byte 0
yi      .byte 0
t1      .byte 0
t2      .byte 0
rx      .byte 0

        .include "common.asm"
