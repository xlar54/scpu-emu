# SuperCPU 64 timing comparison

One program, `scpumark`, to run on a real CMD SuperCPU 64 and on the Pi card.
It times itself with CIA2 timers A+B cascaded into a 32-bit PHI2 counter, so
every figure is in C64 cycles and comes from real silicon on both machines.

    LOAD"SCPUMARK",8   then RUN     about forty seconds, no keys needed

(`scpumark.d64` holds it; `scpumark.prg` is the bare program.) The screen is
blank for the first half, then three animations run, then it stops on a
SUMMARY page. SPACE steps through the pages, Q quits.

| Page | What it shows |
|---|---|
| SUMMARY | seven headline figures, each beside the real card's figure and as a percentage of it, and one ACCURACY score: 100 less each row's distance from the real figure in either direction, averaged, so a too-fast row cannot cancel a too-slow one |
| CPU | one instruction per row: raw cycles, `T` (time per instruction in 20 MHz ticks) and `N` (the documented cycle count). `T` = `N` on an ideal machine |
| BUS | everything that touches the C64: screen and colour RAM, VIC, CIA, SuperCPU registers |
| DISPLAY | PLASMA, SCROLL and BITMAP, 1024 frames each, in cycles and frames a second |

The summary rows: CPU SPEED is 20 MHz x documented cycles / measured time over
the twenty instruction rows (SuperRAM left out); SCREEN WRITE and COLOUR WRITE
are C64 cycles per changed write to `$0400` and `$D800`; VIC/CIA ACCESS is the
mean of R D012, W D020 and R DC01 in C64 cycles; the three animation rows are
frames a second. The REAL column is the NTSC CMD SuperCPU 64 measured in this
file; the animation percentages compare cycles, so they hold on PAL too.

Use the same C64 and the same switch positions (Turbo, JiffyDOS as you
normally run) on both machines.

`scpumark` replaces three earlier programs -- `scpubench`, `scpubench2` and
`scpuanim` -- whose sources are in git history up to commit 19b7881. Its CPU
and BUS pages are scpubench2's two pages and its DISPLAY page is scpuanim,
assembled from the same source at the same addresses (a loop branch or an
indexed read that crosses a page costs a cycle), so every scpubench2 and
scpuanim figure below compares directly with a scpumark run. The sections
that follow describe those programs and record their results.

## scpubench (retired; not part of scpumark)

21 fixed workloads, each run with the display on and again with it blanked.

| Column | Meaning |
|---|---|
| `ON`, `OFF` | elapsed C64 cycles, display on / blanked. Lower is faster. |
| `XON`, `XOFF` | 65816 cycles executed per C64 cycle. An unobstructed 20 MHz card reads 19.55 on NTSC, 20.30 on PAL. |

The header shows `$D0B0` and `$D0B5` so the two machines' identity and switch
state can be checked against each other.

| Test | What it exercises |
|---|---|
| NOP LOOP | raw instruction rate |
| ZERO PAGE, ABS READ, ABS WRITE, INDIRECT | RAM access in the common addressing modes, unmirrored |
| STACK JSR | PHA/PLA/JSR/RTS |
| 16BIT ADD | native mode, 16-bit registers |
| MVN 16K | block move inside bank 0 |
| LONG READ | long addressing into bank 1 |
| BASIC SQR | 64 x SQR(2) in the BASIC ROM |
| NOP + IRQ | the NOP loop with the KERNAL's 60 Hz interrupt running |
| *SCREENWR | back-to-back mirrored writes to screen RAM |
| *SPARSEWR | one mirrored write every 49 cycles (the write buffer should hide it) |
| *NOOPT WR | writes with optimisation off, everything mirrored |
| *COLOR WR | colour RAM writes |
| *VIC READ, *VIC WRIT, *CIA READ | I/O register access |
| 1MHZ NOP | the NOP loop with the software 1 MHz switch on; should read about 1.00 |
| SPD SWTCH | cost of switching 1 MHz on and straight back to turbo |
| SUPERRAM | read and write in the first free expansion bank; omitted when the DOS pointers at `$D27C-$D27F` show none |

Tests marked `*` are limited by the C64 bus rather than the processor.

Everything is non-destructive on screen: mirrored-write tests rewrite memory
with its own contents. `$4000-$BFFF` and `$C000-$C1FF` are used as scratch.

The X columns use hand-counted 65816 cycle totals, except BASIC SQR, whose
total was measured in VICE xscpu64.

## scpuanim

Three animations of 1024 frames each, drawn flat out, with cycles and frames
per second reported at the end:

- **PLASMA** — text screen, 1000 characters and 1000 colours computed and
  written per frame.
- **SCROLL** — the whole text screen moved one cell per frame.
- **BITMAP** — hires bitmap with optimisation off, a 256-point curve drawn and
  erased per frame.

Watch them as well as timing them: tearing, missing cells or stale pixels on
one machine and not the other are findings in themselves.

## scpubench2

    LOAD"SCPUBENCH2",8   then RUN     two pages, press a key between them

Written after the first results showed the real card is not uniformly fast.
Each row times one kind of instruction, repeated, with the empty loop's cost
subtracted:

| Column | Meaning |
|---|---|
| `CYCLES` | raw elapsed C64 cycles for the row |
| `T` | time per instruction in 20 MHz clock ticks (50 ns) |
| `N` | the 65816's documented cycle count for it |

On an ideal 20 MHz machine `T` equals `N`; `T` above `N` is time the machine
adds. Page 1 covers the processor and memory by addressing mode, 16-bit native
mode, code running from `$C200`, ROM and bank 1 reads and SuperRAM. Page 2
covers the C64 side: mirrored writes of an unchanged value against a changing
one, spaced writes, colour RAM, VIC, CIA and SuperCPU registers, and the speed
switch. `NOP AGAIN` repeats the first row late in each page, to show whether a
slow first row was a one-off.

## Build

    64tass -o scpubench.prg scpubench.asm
    64tass -o scpuanim.prg scpuanim.asm
    64tass -o scpubench2.prg scpubench2.asm

`common.asm` holds the timer, decimal print and SuperCPU register helpers.
`scpubench.d64` carries all three programs.

## Reference: VICE xscpu64, NTSC

VICE is not the target, but these show the programs working. VICE does not
model the write buffer's backpressure, so its `*` figures are not a guide to
the real card.

    NOP LOOP 19.51   BASIC SQR 19.51   *SCREENWR 13.98   *VIC READ 4.21
    PLASMA 307.7 FPS   SCROLL 1021.4 FPS   BITMAP 234.4 FPS

## Measured 2026-12-31, NTSC

Real: CMD SuperCPU 64 (LCD monitor in the photographs). Card: SCPU-EMU K552
(CRT in the photographs). The first round was reported with the two labels
swapped; the assignment here is the one the data supports -- the real card
charges every mirrored write exactly one C64 cycle whether or not the value
changes, and its SuperRAM reads carry a DRAM penalty this emulator's model
does not have for a repeated cell. A few card digits were partly obscured (`~`).

### scpubench

| Test | Real ON | Real OFF | Real XOFF | Card ON | Card OFF | Card XOFF |
|---|---:|---:|---:|---:|---:|---:|
| NOP LOOP | 282475 | 282028 | 19.51 | 579441 | 306937 | 17.93 |
| ZERO PAGE | 268666 | 268656 | 19.51 | ~319083 | 319229 | 16.42 |
| ABS READ | 285450 | 285431 | 19.51 | ~342700 | ~342900 | 16.24 |
| ABS WRITE | 282199 | 282133 | 19.51 | 292818 | 292770 | 18.80 |
| STACK JSR | 322349 | 322302 | 19.52 | 327093 | 326997 | 19.24 |
| INDIRECT | 268719 | 268677 | 19.51 | 273052 | 272994 | 19.20 |
| 16BIT ADD | 268709 | 268654 | 19.51 | 399742 | 399685 | 13.11 |
| MVN 16K | 235148 | 235110 | 19.51 | 248552 | 248495 | 18.46 |
| LONG READ | 251983 | 251900 | 19.51 | 257027 | 257028 | 19.12 |
| BASIC SQR | 143694 | 143694 | 19.51 | 186773 | 186867 | 15.00 |
| NOP + IRQ | 282064 | 282067 | 19.51 | 307623 | 307745 | 17.88 |
| *SCREENWR | 139228 | 131209 | 13.98 | 96101 | 96069 | 19.10 |
| *SPARSEWR | 348524 | 328898 | 19.52 | 379439 | 379377 | 16.92 |
| *NOOPT WR | 139329 | 131298 | 9.98 | 69165 | 68842 | 19.03 |
| *COLOR WR | 69615 | 65615 | 13.98 | 209637 | 197274 | 4.65 |
| *VIC READ | 279521 | 262418 | 4.49 | 418763 | 393079 | 3.00 |
| *VIC WRIT | 278581 | 262420 | 4.49 | 419052 | 394397 | 2.99 |
| *CIA READ | 279523 | 262418 | 4.49 | 334862 | 314217 | 3.75 |
| 1MHZ NOP | 1488151 | 1393630 | 0.98 | 1486712 | 1393201 | 0.98 |
| SPD SWTCH | 418186 | 393661 | 2.16 | 844127 | 794710 | 1.07 |
| SUPERRAM | 218884 | 218800 | 17.97 | 205508 | 205526 | 19.13 |

### scpuanim

| | Real cycles | Real FPS | Card cycles | Card FPS |
|---|---:|---:|---:|---:|
| PLASMA | 3403873 | 307.6 | 6378847 | 164.1 |
| SCROLL | 1088906 | 961.7 | 1238168 | 845.8 |
| BITMAP | 4468337 | 234.3 | 4369477 | 239.6 |

### scpubench2, page 1

The card's `T` is unreliable: its empty loop is slower than the real one, so
the subtraction under-reads. Compare the raw cycles.

| Test | N | Real cycles | Real T | Card cycles | Card T | Card / real |
|---|---:|---:|---:|---:|---:|---:|
| NOP (first row) | 2 | 140864 | 2.00 | 322177 | 4.69 | 2.29 |
| LDA #IMM | 2 | 140864 | 2.00 | 165899 | 1.78 | 1.18 |
| LDA ZP | 3 | 194485 | 3.00 | 202513 | 2.46 | 1.04 |
| STA ZP | 3 | 194485 | 3.00 | 238354 | 3.13 | 1.23 |
| INC ZP | 5 | 301727 | 5.00 | 444322 | 6.97 | 1.47 |
| LDA ABS | 4 | 248106 | 4.00 | 252924 | 3.40 | 1.02 |
| STA ABS | 4 | 254809 | 4.12 | 320012 | 4.65 | 1.26 |
| LDA ABS,X | 4 | 248106 | 4.00 | 252920 | 3.40 | 1.02 |
| LDA (ZP),Y | 5 | 301727 | 5.00 | 359550 | 5.39 | 1.19 |
| STA (ZP),Y | 6 | 301727 | 5.00 | 442524 | 6.94 | 1.47 |
| PHA PLA | 7 | 408969 | 7.00 | 470429 | 7.46 | 1.15 |
| JSR RTS | 12 | 677074 | 12.00 | 679477 | 11.36 | 1.00 |
| JMP | 3 | 201188 | 3.12 | 205093 | 2.51 | 1.02 |
| LDA LONG BK1 | 5 | 301727 | 5.00 | 303539 | 4.34 | 1.01 |
| LDA ROM E000 | 4 | 248106 | 4.00 | 252897 | 3.40 | 1.02 |
| 16B LDA ABS | 5 | 301623 | 5.00 | 360944 | 5.30 | 1.20 |
| 16B ADC #IMM | 3 | 194381 | 3.00 | 307279 | 4.29 | 1.58 |
| 16B STA ABS | 5 | 301623 | 5.00 | 622219 | 10.17 | 2.06 |
| NOP AT C200 | 2 | 140864 | 2.00 | 170185 | 1.86 | 1.21 |
| NOP AGAIN | 2 | 140864 | 2.00 | 170640 | 1.87 | 1.21 |
| LDA SUPERRAM | 5 | 360895 | 6.10 | 305083 | 4.37 | 0.85 |

The real card reads `T` = `N` on every row but three: STA ABS and JMP carry
0.12 (a page-crossing loop branch, one cycle in eight), SuperRAM costs 6.10,
and STA (ZP),Y measures 5.00 against a documented 6.

### scpubench2, page 2

65536 units per row; "per unit" is C64 cycles each, loop included.

| Test | Real cycles | Real per unit | Card cycles | Card per unit |
|---|---:|---:|---:|---:|
| W 0400 SAME | 65540 | 1.00 | 38490 | 0.59 |
| W 0400 CHANGE | 65540 | 1.00 | 50604 | 0.77 |
| W 0400 CHG+40 | 170973 | 2.61 | 230625 | 3.52 |
| R 0400 | 30218 | 0.46 | 30898 | 0.47 |
| NOOPT W SAME | 65550 | 1.00 | 36558 | 0.56 |
| NOOPT W CHANGE | 65550 | 1.00 | 49401 | 0.75 |
| NOOPT W ZP CHG | 65550 | 1.00 | 48873 | 0.75 |
| W D800 SAME | 65540 | 1.00 | 156975 | 2.40 |
| W D800 CHANGE | 65540 | 1.00 | 196032 | 2.99 |
| R D800 | 30218 | 0.46 | 38382 | 0.59 |
| R D012 | 131076 | 2.00 | 196836 | 3.00 |
| W D020 | 131077 | 2.00 | 196846 | 3.00 |
| R DC01 | 131076 | 2.00 | 156938 | 2.39 |
| R D0B0 | 30218 | 0.46 | 41296 | 0.63 |
| W D07A+D07B | 393220 | 6.00 | 786772 | 12.01 |
| W D07B | 131076 | 2.00 | 50386 | 0.77 |
| NOP AGAIN | 140864 | - | 170465 | - |

## K553 on the card (2026-12-31, NTSC, photos 1000007741-43)

Only the rows that could be read off the CRT photos; the middle of both
scpubench2 pages was too blurred.

| scpubench2 row | real | K552 | K553 | K553 / real |
|---|---|---|---|---|
| NOP (first row after LOAD) | 140864 | 322177 | 142070 | 1.01 |
| LDA # | 140864 | 165899 | 152125 | 1.08 |
| LDA ZP | 194485 | 202513 | 194637 | 1.00 |
| STA ZP | 194485 | 238354 | 216423 | 1.11 |
| INC ZP | 301727 | 444322 | 342227 | 1.13 |
| LDA ABS | 248106 | 252924 | 248309 | 1.00 |
| STA ABS | 254809 | 320012 | 302917 | 1.19 |
| LDA ABS,X | 248106 | 252920 | 248309 | 1.00 |
| 16B STA ABS | 301623 | 622219 | 590073 | 1.96 |
| NOP AT C200 | 140864 | 170185 | 142863 | 1.01 |
| NOP AGAIN | 140864 | 170640 | 142146 | 1.01 |
| LDA SUPERRAM | 360895 | 305083 | 301982 | 0.84 |

C64 cycles per unit, page 2: W 0400 SAME 1.01 (real 1.00, K552 0.59);
W 0400 CHANGE 1.06 (1.00, 0.77); CHG+40 2.95 (2.61, 3.52); R 0400 0.46 (0.46).

scpuanim fps, real / K552 / K553: PLASMA 307.6 / 164.1 / 191.8;
SCROLL 961.7 / 845.8 / 835.6; BITMAP 234.3 / 239.6 / 224.8.

## K554 on the card (2026-12-31, NTSC, photos 1000007744-45)

Read off CRT photos; digits in the middle rows are approximate.

| scpubench2 row | real | K553 | K554 | K554 / real |
|---|---|---|---|---|
| NOP | 140864 | 142070 | 142139 | 1.01 |
| LDA # | 140864 | 152125 | 151042 | 1.07 |
| LDA ZP | 194485 | 194637 | 194793 | 1.00 |
| STA ZP | 194485 | 216423 | ~218931 | 1.13 |
| INC ZP | 301727 | 342227 | ~345847 | 1.15 |
| LDA ABS | 248106 | 248309 | 248301 | 1.00 |
| STA ABS | 254809 | 302917 | ~254993 | 1.00 |
| LDA (ZP),Y | 301727 | 348966 | ~341947 | 1.13 |
| STA (ZP),Y | 301727 | 470139 | ~382732 | 1.27 |
| PHA PLA | 408969 | 409453 | ~409472 | 1.00 |
| JSR RTS | 677074 | 677270 | ~677251 | 1.00 |
| 16B LDA ABS | 301623 | 320338 | ~301814 | 1.00 |
| 16B ADC #IMM | 194381 | 275402 | ~221246 | 1.14 |
| 16B STA ABS | 301623 | 590078 | ~301851 | 1.00 |
| LDA SUPERRAM | 360895 | 301982 | 301936 | 0.84 |

Page 2, C64 cycles per unit: W 0400 SAME 1.01, CHANGE 1.07, CHG+40 2.94
(real 2.61), R 0400 0.46; NOOPT W SAME 1.02, CHANGE 1.09, ZP CHG 1.08;
W D07A+D07B 12.0 (real 6.0); W D07B 0.69 (real 2.00).

## K555 on the card (2026-12-31, NTSC, photos 1000007746-47)

STA ZP 194709 (1.00), INC ZP 302016 (1.00), 16B ADC #IMM 194592 (1.00),
LDA #IMM 149799 (1.06). LDA (ZP),Y and STA (ZP),Y were not legible
(315383/345383 and 358819/328819). All other page-1 rows 1.00-1.01.
Page 2: W 0400 SAME 1.01, CHANGE 1.06, CHG+40 2.89.

scpubench2 page 1 now has `LDA (ZP),Y PGX` and `STA (ZP),Y PGX` (pointer at
buf+$FF, so 255 of 256 accesses cross a page) in place of the two repeat NOP
rows; page 2 keeps its `NOP AGAIN`.

## CORRECTION (2026-12-31): the indexed rows were never indexed

64tass splits macro arguments on a comma, so `#r8 lda ($fb),y` assembled as
`LDA ($FB)`, `#r8 sta ($fd),y` as `STA ($FD)` and `#r8 lda buf,x` as `LDA BUF`.
Every "LDA (ZP),Y", "STA (ZP),Y" and "LDA ABS,X" figure above this note -- real
card and ours -- is the UNINDEXED form. In particular "the real card measures
STA (ZP),Y at 5.00 against a documented 6" is wrong: 5 is simply the correct
count for `STA (dp)`. The rows now use `.rept`, the PGX rows use a pointer at
$22/$23 (the first attempt used $F9, which is the print routine's string
pointer), and the PRG bytes were checked ($91, $B1, $BD present).

K556 card, old mislabelled rows (so really LDA (dp) / STA (dp)): 347324 and
337728 against a real 301727, i.e. 1.15x and 1.12x on the generic path. K557
gives both a fast case.

## K557 and the real card, true indexed rows (2026-12-31, typed by Scott)

| Row | real | K557 | K557 / real |
|---|---|---|---|
| LDA ABS,X | 248106 | 248298 | 1.00 |
| LDA (ZP),Y | 301727 | 301911 | 1.00 |
| STA (ZP),Y | 355348 | 355472 | 1.00 |
| LDA (ZP),Y PGX | 355139 | 355252 | 1.00 |
| STA (ZP),Y PGX | 355348 | 355470 | 1.00 |

The real card is the datasheet: LDA (dp),Y 5 cycles plus one on a page cross
(355139 is 255 crossings in 256), STA (dp),Y 6 always. Our core already
charged exactly that.

## K557 on the card: scpuanim and scpubench2 page 2 (2027-01-01, typed by Scott)

scpuanim, real / K553 / K557 FPS: PLASMA 307.6 / 191.8 / 192.6; SCROLL
961.7 / 835.6 / 838.2; BITMAP 234.3 / 224.8 / 224.3. The interpreter fixes
in K554-K557 did not move these: what is left is bus-side.

| Page-2 row | Real cycles | K557 cycles | Real per unit | K557 per unit |
|---|---:|---:|---:|---:|
| W 0400 SAME | 65540 | 66362 | 1.00 | 1.01 |
| W 0400 CHANGE | 65540 | 69882 | 1.00 | 1.07 |
| W 0400 CHG+40 | 170973 | 191739 | 2.61 | 2.93 |
| R 0400 | 30218 | 30221 | 0.46 | 0.46 |
| NOOPT W SAME | 65550 | 66782 | 1.00 | 1.02 |
| NOOPT W CHANGE | 65550 | 71399 | 1.00 | 1.09 |
| NOOPT W ZP CHG | 65550 | 70565 | 1.00 | 1.08 |
| W D800 SAME | 65540 | 156830 | 1.00 | 2.39 |
| W D800 CHANGE | 65540 | 165056 | 1.00 | 2.52 |
| R D800 | 30218 | 33574 | 0.46 | 0.51 |
| R D012 | 131076 | 196846 | 2.00 | 3.00 |
| W D020 | 131077 | 196780 | 2.00 | 3.00 |
| R DC01 | 131076 | 156805 | 2.00 | 2.39 |
| R D0B0 | 30218 | 36314 | 0.46 | 0.55 |
| W D07A+D07B | 393220 | 786454 | 6.00 | 12.00 |
| W D07B | 131076 | 41032 | 2.00 | 0.63 |
| NOP AGAIN | 140864 | 142072 | - | - |

## K558 on the card: posted colour RAM writes (2027-01-01, typed by Scott)

COLOUR_POST 1: a colour RAM write made at 20MHz is recorded and delivered
with the mirror traffic instead of being a synchronous bus write.

| Row | Real cycles | K557 | K558 | Real per unit | K557 | K558 |
|---|---:|---:|---:|---:|---:|---:|
| W D800 SAME | 65540 | 156830 | 67059 | 1.00 | 2.39 | 1.02 |
| W D800 CHANGE | 65540 | 165056 | 68954 | 1.00 | 2.52 | 1.05 |
| R D800 | 30218 | 33574 | 34285 | 0.46 | 0.51 | 0.52 |

scpuanim, real / K557 / K558 FPS: PLASMA 307.6 / 192.6 / 282.3 (63% -> 92%
of real); SCROLL 961.7 / 838.2 / 838.7; BITMAP 234.3 / 224.3 / 225.1.
Mario and Metal Dust checked on the machine: OK.

## K559-K563: synchronous VIC/CIA access cost (2027-01-01, typed by Scott)

C64 cycles per access, scpubench2 page 2 (loop is one access + DEX + BNE):

| Row | Real | K558 | K559 | K562 | Note |
|---|---:|---:|---:|---:|---|
| R D012 | 2.00 | 3.00 | 2.39 | 2.76 | K559: no precise pre-access settle in turbo |
| W D020 | 2.00 | 3.00 | 2.39 | 2.76 | K562: interrupt sample staggered, WORSE, removed in K563 |
| R DC01 | 2.00 | 2.39 | 2.39 | 2.55 | |

scpuanim PLASMA: K558 282.3, K559 282.2, K562 272.6 FPS (real 307.6).

Why 2.39. An access ends at a PHI2 falling edge and the next one catches the
next edge, so back-to-back accesses cost two cycles only while the software
between them stays under roughly 1150-1250 ARM cycles. Measured with the
"iogap" histogram in the reset capture (K560, 128 ARM a bin): without a batch
boundary in the gap, CIA 640-900 and VIC 900-1150; with one, CIA 1280-1535
and VIC read 1536-1790. A boundary (one per 8 instructions) is about 200 ARM
of tick plus about 240 of interrupt sample; there is no hidden wait in it.
Splitting the two across different gaps makes two gaps miss instead of one.
Closing the rest needs about 300-600 ARM off the per-access path itself.

K564 (one colour allowance query per installment; sweep guarded; per-stop
poll cap): PLASMA 280.5 FPS (K563 274.0, K559 282.2, real 307.6); W D800
SAME 1.02, W D800 CHANGE 1.08, R D800 0.53.

K564 W D020 read 2.58 where K563 read 2.39 with no change on that path: a
16-byte code shift and an 8-byte shift of every embedded CSuperCPU member
(CODEX, from the two ELF files). Builds are NOT comparable below a few per
cent; new CSuperCPU members go at the class tail.

K568-K573 were measured by the firmware itself (see "Unattended runs" below),
and K570 compared settings inside ONE binary, which removes the layout effect
(two identical runs agree to about 0.03% on the I/O rows):

| batch | R D012 | W D020 | R DC01 | NOP  | PLASMA |
|-------|--------|--------|--------|------|--------|
| 8     | 2.39   | 2.40   | 2.39   | 2.03 | 280.3  |
| 16    | 2.23   | 2.24   | 2.23   | 2.12 | 274.1  |
| 32    | 2.19   | 2.19   | 2.19   | 2.32 | 254.0  |

A longer batch is not a gain: I/O stops at 2.19 while plain code and PLASMA
get slower and interrupt sampling gets coarser. K571 tried shrinking the batch
toward the end of the budget instead of single-stepping the last 80 cycles; it
passed the host Mario and Metal Dust runs and then did not boot on the card.
Both are removed. Register access stays at 2.39 (real 2.00).

K573 (the build kept): R D012 2.39, W D020 2.43, R DC01 2.39, W D800 SAME 1.02,
W D800 CHANGE 1.08, PLASMA 278.2, SCROLL 830.6, BITMAP 226.0 (K572, same code,
other layout: W D020 2.40, PLASMA 281.4). Mario and Metal Dust fine on both.

## Unattended runs

This is compiled OUT by default: set `SCPU_AUTOBENCH` to 1 in
`Source/App/boot.cpp` and rebuild to use it. Release builds never run it.

The firmware can run these programs itself and save the screens to the Pi card,
so nobody has to load, type or photograph anything. On the Pi card:

- copy `scpumark.prg` to `SCPU/autobench.prg`;
- delete `SCPU/autobench.txt`.

Power on. Eight seconds after BASIC is up the firmware pokes the program into
memory, types RUN, records the summary and then each detail page (pressing
SPACE between them), writes `SCPU/autobench.txt` plus the usual reset capture,
and resets. (A second program in `SCPU/autobench2.prg`, one result screen, is
run afterwards if present.) The next boot is an ordinary one and turns the
border green to say the report is complete. A run whose report did not reach
the card is retried up to three times and never shows green.

`SCPU/autobench.var`, a list of up to eight integers, repeats the whole run
once per value and records the value in each section header, for comparing a
setting inside one binary. The value drives nothing until code is wired to it.
Neither file is part of `make sdcard` or a release.
