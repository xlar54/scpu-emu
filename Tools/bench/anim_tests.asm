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
