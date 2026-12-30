/*
   SCPU-EMU - CMD SuperCPU emulation for the C64/C128 using a RAD Expansion Unit

   Shared single-access macros over the RAD DMA primitives.

   Every macro here assumes two things are in scope at the call site:
     * 'register u32 g2' -- the cached GPIO level word;
     * 'armCycleCounter' -- the file-local cycle-counter anchor the
       WAIT_UP_TO_CYCLE macros compare against.
   This is the same contract RAD uses; it is what lets these expand to a handful
   of instructions with no memory traffic in the timing-critical window.

   Derived from the RAD Expansion Unit framework
   Copyright (c) 2022, 2023 Carsten Dachsbacher <frenetic@dachsbacher.de>
   Copyright (c) 2026 SCPU-EMU contributors

   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
*/
#ifndef _rad_lowlevel_h
#define _rad_lowlevel_h

#include "lowlevel_dma.h"

// Keep the complete physical read in one known-good out-of-line code body.
// The C128 positional diagnostics proved that expanding p1/p2/p3 into large
// callers changes the result even though the source sequence is identical.
// forceRAM bypasses the runtime /GAME I/O selector. The write buffer uses it
// when it verifies or repairs physical DRAM underneath $D000-$DFFF; ordinary
// guest-visible accesses leave it false and therefore reach the real chips.
u8 radDirectRead( u16 addr, bool forceRAM = false );
void radDirectWrite( u16 addr, u8 value, bool forceRAM = false );

// Align to the start of a fresh C64 cycle: wait out the CPU half-cycle, then
// the VIC half-cycle, then re-anchor the ARM cycle counter.
// K515: the resync is the freshest BA reference a write can have. The VIC
// changes BA only in its own half, so the level seen after the CPU half-wait
// is the whole previous cycle's; if it was high, BA cannot fall before the
// falling edge the counter is re-anchored at, and that edge is stamped as
// the last-high time for the write grace window (HANDLE_BUS_AVAILABLE). A
// write issued in cycle 12 of a badline resyncs through cycle 11 and stamps
// 12.0; its own BA check at 12.24 then finds the fall 0.24 cycles old.
#define BUS_RESYNC {			\
	WAIT_FOR_CPU_HALFCYCLE		\
	const bool baHighPrev__ = ( g2 & bBA ) != 0;	\
	WAIT_FOR_VIC_HALFCYCLE		\
	RESTART_CYCLE_COUNTER		\
	if ( baHighPrev__ ) radBALastHighHost = armCycleCounter; }

// Bounded half-cycle waits, for use before we know a machine is actually there.
// The plain WAIT_FOR_*_HALFCYCLE macros spin on PHI2 forever, which is correct
// once the C64 is known to be running but hangs the firmware outright if it is
// powered off, unplugged or held in reset -- there are simply no edges to see.
//
// A PAL half-cycle is ~500ns and each iteration is a single GPIO read, so a
// normal wait completes in well under a thousand iterations. The cap below is
// several orders of magnitude beyond that and only trips when the clock is dead.
#define RAD_HALFCYCLE_TIMEOUT_ITERS 2000000u

#define WAIT_FOR_CPU_HALFCYCLE_BOUNDED( okFlag ) {			\
	u32 _i = 0; okFlag = true;								\
	do {													\
		g2 = read32( ARM_GPIO_GPLEV0 );						\
		if ( ++_i > RAD_HALFCYCLE_TIMEOUT_ITERS )			\
			{ okFlag = false; break; }						\
	} while ( VIC_HALF_CYCLE ); }

#define WAIT_FOR_VIC_HALFCYCLE_BOUNDED( okFlag ) {			\
	u32 _i = 0; okFlag = true;								\
	do {													\
		g2 = read32( ARM_GPIO_GPLEV0 );						\
		if ( ++_i > RAD_HALFCYCLE_TIMEOUT_ITERS )			\
			{ okFlag = false; break; }						\
	} while ( CPU_HALF_CYCLE ); }

// Unsynchronised access: only valid when the caller has already resynced and
// knows it is at a cycle boundary.
#define RAD_POKE( a, v ) { busWriteByte_p1( g2, a, v ); busWriteByte_p2( g2, false ); }
// The SID ($D400-$D7FF) drives the data bus later than every other chip, so
// its reads sample at their own configured point. All other reads must use
// WAIT_CYCLE_READ: coupling them to WAIT_CYCLE_WRITEDATA made the documented
// read-timing control a no-op and sampled a real C64 later than RAD's tuned
// Pi-3 point. See busReadByte_p3.
#define RAD_READ_SAMPLE_AT( a ) \
	( ( ( (a) & 0xFC00 ) == 0xD400 ) ? (u32)busTiming.WAIT_CYCLE_READ_SID \
	                                         : (u32)busTiming.WAIT_CYCLE_READ )
#define RAD_PEEK( a, v ) {                                                      \
	busReadByte_p1( g2, a );                                                    \
	busReadByte_p2( g2 );                                                       \
	busReadByte_p3( g2, v, false, RAD_READ_SAMPLE_AT( a ) );                    \
}

// Burst access, valid only between busBeginBurstWrites()/busEndBurstWrites().
#define RAD_BURST_POKE( a, v ) { busWriteByteBurst_p1( g2, a, v ); busWriteByteBurst_p2( g2, false ); }

// Self-synchronising access. Costs an extra cycle of alignment; use the
// unsynchronised forms inside tight loops that already track the phase.
#define RAD_SPOKE( a, v ) { radDirectWrite( (u16)(a), (u8)(v) ); }
#define RAD_SPEEK( a, v ) { (v) = radDirectRead( (u16)(a) ); }

#endif
