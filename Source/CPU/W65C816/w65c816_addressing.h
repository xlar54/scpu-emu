/*
   SCPU-EMU - CMD SuperCPU emulation for the C64/C128 using a RAD Expansion Unit
   Copyright (c) 2026 SCPU-EMU contributors

   WDC 65C816 effective-address calculation and stack access.

   This is where 65816 emulators go wrong, so it lives in its own file with the
   reasoning attached. The wrapping rules are NOT uniform across addressing
   modes -- each one wraps differently, several change behaviour between
   emulation and native mode, and a 6502 exercises none of it. Getting one wrong
   produces software that works for months and then corrupts memory in one
   specific program.

   Verified against VICE's 65816core.c, the WDC datasheet, Bruce Clark's
   "65C816 Opcodes" and SingleStepTests/65816. The full derivation, including
   what is measured and what is still open, is in
   Docs/SuperCPU64/65816-reference.md section 2.

   THE MASTER RULE -- three address classes, and every mode belongs to one:

     Bank 0, 16-bit wrap   the direct page; the stack; the POINTER of every
                           indirect mode; the pointer of JMP (a) and JMP [a]
     Bank K, 16-bit wrap   instruction fetches; branch targets; PER; the
                           POINTER of JMP/JSR (a,X)
     24-bit, no wrap       the DATA of every mode -- absolute, absolute indexed,
                           long, and the resolved target of every indirect

   PBR supplies the bank for instruction fetches only. DBR supplies the bank for
   data. Direct page, stack and pointer fetches ignore both. Both bank registers
   are live in emulation mode -- E=1 does not force them to zero.

   THE RULES, each with the trap it sets:

   Direct page, dp
       ea = (operand + D) & 0xFFFF, always in bank 0.
       Trap: it wraps within bank 0, not within a page, and never leaves bank 0
       however large D is.

   Direct page indexed, dp,X and dp,Y
       In EMULATION mode with D page-aligned (D & 0xFF == 0):
           ea = ((operand + index) & 0xFF) + D
       i.e. it wraps at $FF exactly like a 6502. Otherwise:
           ea = (operand + index + D) & 0xFFFF
       Trap: the same instruction wraps two different ways depending on mode and
       on the low byte of D. This is the single most commonly botched rule. All
       three conditions matter -- E=1 AND DL=$00 AND a mode a 65C02 also had.

   Indirect pointers, (dp), (dp,X), (dp),Y
       The pointer is read from bank 0, and its HIGH BYTE also wraps inside the
       page under the same E=1, DL=$00 condition -- see W65C816_DP_POINTER_WRAP
       below, which is the one genuinely unresolved question in this file.

   Indirect long, [dp] and [dp],Y, and PEI
       Explicitly EXCLUDED from the page wrap by the datasheet: these run off the
       end of the direct page into whatever follows. The bank comes from the
       pointer, not DBR.

   Absolute, abs
       ea = operand | (DBR << 16). The DATA bank, not the program bank.

   Absolute indexed, abs,X and abs,Y
       ea = (operand + index + (DBR << 16)) & 0xFFFFFF
       Trap: this CARRIES INTO THE NEXT BANK, in BOTH modes. Indexing off the top
       of a bank silently continues into the one above, which no 6502 can do.
       This is the only addressing difference between emulation mode and a real
       6502, so it is exempt from the differential test rather than "fixed".

   Absolute long, long and long,X
       ea = full 24-bit operand (+ index), no wrap. The bank comes from the
       instruction, so DBR is ignored. There is no long,Y.

   Stack relative, sr and (sr),Y
       ea = (operand + S) & 0xFFFF, always bank 0. These are "new" modes and are
       NEVER confined to page 1, even in emulation. The indirect form then
       applies DBR and may cross a bank.

   Program counter
       Execution wraps WITHIN the program bank: the PC is 16-bit and PBR does
       not increment when it rolls over, mid-instruction included. Branches, BRL
       and PER all wrap in bank K too.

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
#ifndef _w65c816_addressing_h
#define _w65c816_addressing_h

#include "w65c816.h"
#ifdef SCPU_HOST_BUILD
#include <stdio.h>
#include <stdlib.h>
#endif
#include "../../SuperCPU/memory_map.h"

// The fast-bus plumbing. See attachFastBus() in w65c816.h for why this exists.
inline void CW65C816::attachFastBus( CSuperCPUMemoryMap *map )
{
	m_FastBus = map;
	m_Bus     = map;
}

// See the note on the in-class declarations for the measurement and for why
// the attribute has to appear in both places.
__attribute__((always_inline))
inline u8 CW65C816::busRead8( u32 addr )
{
	preciseTimelineBeforeAccess( addr, false );
	return m_FastBus ? m_FastBus->read8( addr ) : m_Bus->read8( addr );
}

__attribute__((always_inline))
inline void CW65C816::busWrite8( u32 addr, u8 v )
{
	preciseTimelineBeforeAccess( addr, true );
	if ( m_FastBus ) m_FastBus->write8( addr, v ); else m_Bus->write8( addr, v );
}

inline bool CW65C816::busIRQ()
{
	return m_FastBus ? m_FastBus->irqAsserted() : m_Bus->irqAsserted();
}

inline bool CW65C816::busNMI()
{
	return m_FastBus ? m_FastBus->nmiAsserted() : m_Bus->nmiAsserted();
}

inline void CW65C816::busInterrupts( bool &irq, bool &nmi )
{
	if ( m_FastBus ) m_FastBus->sampleIRQNMIFast( irq, nmi );
	else { irq = m_Bus->irqAsserted(); nmi = m_Bus->nmiAsserted(); }
}

inline bool CW65C816::busFineTicks()
{
	// K521: the maintained byte, not the nine-term predicate. The host build
	// evaluates both and dies on the one unsafe disagreement (the predicate
	// true, the byte clear), so a missed arming site is a test failure.
#ifdef SCPU_HOST_BUILD
	if ( !m_FastBus ) return false;
	const bool full = m_FastBus->fineTicksRequired();
	if ( full && !m_FastBus->fineTicksFlag() )
	{
		fprintf( stderr, "K521: fine-tick flag clear while the predicate is true\n" );
		abort();
	}
	return full;
#else
	return m_FastBus ? m_FastBus->fineTicksFlag() : false;
#endif
}

inline u32 CW65C816::busPreciseCycleAccess( u32 addr, bool write )
{
	return m_FastBus ? m_FastBus->preciseCycleAccess( addr, write )
	                 : m_Bus->preciseCycleAccess( addr, write );
}

inline void CW65C816::busTick( u32 n )
{
	if ( m_FastBus ) m_FastBus->tick( n ); else m_Bus->tick( n );
}

// The physical phase trim for the settle that follows. See tickPhaseTrim in
// cpu_bus.h: it never touches the logical ledger, which is why it is a
// separate call and not an argument to busTick.
inline void CW65C816::busPhaseTrim( s32 c64Cycles )
{
	if ( m_FastBus ) m_FastBus->tickPhaseTrim( c64Cycles );
	else             m_Bus->tickPhaseTrim( c64Cycles );
}

inline void CW65C816::settleBusThrough( u64 logicalCycle )
{
	if ( logicalCycle <= m_BusSettledCycles ) return;
	busTick( (u32)( logicalCycle - m_BusSettledCycles ) );
	m_BusSettledCycles = logicalCycle;
}

__attribute__((always_inline))
inline void CW65C816::preciseTimelineBeforeAccess( u32 addr, bool write )
{
	if ( !__builtin_expect( m_PreciseAccessTimeline, false ) ) return;
	// K553: only $D000-$D03F of bank 0 can be a placed VIC access (see
	// CC64Memory::preciseVICCycleAccess, the fast bus's only answer). For any
	// other address the armed hook does exactly one thing, count the cycle,
	// so LDA/STA/INC abs on ordinary memory no longer pay a call and a
	// capability query per access. Other buses keep the full hook.
	if ( m_FastBus && ( addr & ( SCPU_ADDR_MASK & ~0x3Fu ) ) != 0x00D000u )
	{
		++m_PreciseAccessCycle;
		return;
	}
	preciseTimelineBeforeAccessArmed( addr, write );
}

// noinline and inline together in ONE declaration, and neither on the
// in-class one: GCC warns at every include site (-Wattributes) if a later
// declaration adds inline-ness to a noinline function or the reverse.
__attribute__((noinline)) inline
void CW65C816::preciseTimelineBeforeAccessArmed( u32 addr, bool write )
{
	const u8 cycle = ++m_PreciseAccessCycle;
	// Cycles 2 and 3 are the absolute operand fetches. They cannot be the
	// physical VIC data access and skipping the capability query here keeps the
	// very common STA-absolute-to-RAM path to one extra virtual call, not three.
	if ( cycle < 4 ) return;
	const u32 lag = busPreciseCycleAccess( addr & SCPU_ADDR_MASK, write );
	if ( lag && cycle > lag )
	{
		// An access on cycle N starts only after cycles 1..N-lag have retired.
		// m_Cycles still denotes this instruction's starting boundary here.
		// Lag is 1 for every placed access: the primitive resyncs to the falling
		// edge after its entry and drives in that cycle, and a turnaround write
		// pays its K243 idle pass INSIDE that resync (radDirectWrite), so no
		// access needs to enter a cycle early any more. When the aimed point has
		// already passed -- the RMW's write directly after its own read -- the
		// settle is a no-op, the entry is inside the dummy-write cycle, and the
		// resync-as-pass lands the write on the 6510's cycle. (K425 bisect: the
		// bias-8 aim encoding is suspended; this is the exact K420 decode.)
		// VSP_AIM_READ / VSP_AIM_WRITE are a PHYSICAL phase trim and nothing
		// else: whole C64 cycles added to the real-time deadline of the settle
		// that places this access. They never enter the logical cycle handed to
		// settleBusThrough. The previous form added them there, so an RMW write
		// aimed +6 at cycle 6 with lag 2 settled the ledger through start+10 of
		// a six-cycle instruction: the epilogue settle became a no-op, the next
		// instruction's cycle-4 pre-read settle was skipped because its +3 was
		// already "paid", and m_EmuCycles, the CIA deadlines and the interrupt
		// sample ran ahead of the instruction that owned those cycles (CODEX,
		// CHT 7000; host-measured lead = max( 0, aim - 2 )). The trim goes to
		// the bus BEFORE the settle so the settle that runs next consumes it;
		// a settle that is a no-op here (the $D019 acknowledge write directly
		// after its own read) leaves it pending for the semantic write that
		// follows. Both default to 0 and cost one byte test; the settle below is
		// the exact K420 form, and the guard above guarantees cycle > lag.
		//
		// ASYMMETRY, unchanged, because a sweep will show it and it should not
		// look like a fault: a settle can only ever WAIT. A positive trim moves
		// the exit later by that many cycles; a negative one can only recover
		// slack the natural placement had left, and past that it is a no-op.
		// Negative readings that stop changing are the floor, not a broken knob.
		{
			// VSP_AIM_WRITE is applied by CC64Memory at the catch-up launch
			// (K498), not as a settle trim: measured in the host model, a trim
			// here landed before the catch-up and its slack swallowed it, and
			// the INC received it a second time. m_PreciseAimWrite is kept for
			// the startup readback only.
			// The hook's unit is QUARTER cycles (K502). A read carries
			// VSP_AIM_READ in whole cycles; a write carries the write lead as a
			// negative trim, so its settle exits early enough for the heavier
			// write path to enter the primitive mid-cycle (see ICpu::setWriteLead).
			const s32 trimQuarters = write ? -(s32)m_WriteLeadQuarters
			                               : 4 * (s32)m_PreciseAimRead;
			if ( trimQuarters )
				busPhaseTrim( trimQuarters );
			settleBusThrough( m_Cycles + (u32)( cycle - lag ) );
		}
	}
}

// UNRESOLVED (U1 in Docs/SuperCPU64/65816-reference.md). With E=1 and DL=$00,
// does the pointer high byte of (dp), (dp,X) and (dp),Y wrap inside the direct
// page? LDA ($FF),Y -- is the high byte at $0000 or $0100?
//
// Wrap:    WDC datasheet 8.2.1 (which lists [d], [d],Y and PEI as the ONLY
//          exceptions), Bruce Clark 5.11, and VICE, which special-cases it
//          deliberately in INDIRECT_X_FUNC and INDIRECT_Y_FUNC.
// No wrap: SingleStepTests -- but that suite is emulator-generated rather than
//          a hardware capture, and it produced exactly one distinguishing case.
//
// Three sources including WDC's own exception list beat one generator, and the
// wrap is also what keeps EA_IZX/EA_IZY in CM6502 agreeing with us for the
// differential test. It is a one-line difference nobody would notice, so it is
// named here: if a SuperCPU ever meets a logic analyser, this is the flag to
// flip, and Tests/CPU/test_w65c816_addressing.cpp pins the current choice.
#define W65C816_DP_POINTER_WRAP 1

// --- instruction stream ----------------------------------------------------
// Fetches come from the program bank and the PC wraps within it.

inline u8 CW65C816::fetch8()
{
	// K553: the generic path's operand bytes come through the same window the
	// fast switch uses (see f8W in w65c816.cpp, whose precise-timeline rule
	// this repeats): cycles 2 and 3 only advance the access counter, anything
	// later gives the window up and takes the full path.
	if ( m_IPLeft )
	{
		if ( __builtin_expect( m_PreciseAccessTimeline, false ) )
		{
			if ( m_PreciseAccessCycle >= 3 ) { m_IPLeft = 0; goto full; }
			++m_PreciseAccessCycle;
		}
		m_IPLeft--;
		m_FastBus->noteWindowRead();
		m_PC = (u16)( m_PC + 1 );
		return *m_IP++;
	}
full:
	u8 v = busRead8( ( (u32)m_PBR << 16 ) | m_PC );
	m_PC = (u16)( m_PC + 1 );		// wraps within the bank; PBR unchanged
	return v;
}

inline u16 CW65C816::fetch16()
{
	u16 lo = fetch8();
	return (u16)( lo | ( (u16)fetch8() << 8 ) );
}

inline u32 CW65C816::fetch24()
{
	u32 lo = fetch16();
	return lo | ( (u32)fetch8() << 16 );
}

// --- data access -----------------------------------------------------------

inline u8 CW65C816::read8( u32 addr )
{
	return busRead8( addr & SCPU_ADDR_MASK );
}

inline void CW65C816::write8( u32 addr, u8 v )
{
	busWrite8( addr & SCPU_ADDR_MASK, v );
}

// 16-bit data accesses carry into the next byte with 24-bit wrap, so a word at
// $12FFFF continues at $130000. Data is never bank-confined.
inline u16 CW65C816::read16( u32 addr )
{
	u16 lo = read8( addr );
	return (u16)( lo | ( (u16)read8( addr + 1 ) << 8 ) );
}

inline void CW65C816::write16( u32 addr, u16 v )
{
	write8( addr, (u8)( v & 0xFF ) );
	write8( addr + 1, (u8)( v >> 8 ) );
}

// Bank 0 accessor, for pointers and vectors, which never leave it.
inline u16 CW65C816::read16Bank0( u16 addr )
{
	u16 lo = read8( addr );
	return (u16)( lo | ( (u16)read8( (u16)( addr + 1 ) ) << 8 ) );
}

// The direct-page pointer read used by (dp), (dp,X) and (dp),Y. Differs from
// read16Bank0 only in the high byte's wrap -- see W65C816_DP_POINTER_WRAP.
inline u16 CW65C816::readDPPointer( u32 ptr )
{
	u8 lo = read8( (u16)ptr );

	u16 hiAddr;
#if W65C816_DP_POINTER_WRAP
	if ( m_E && !( m_D & 0xFF ) )
		hiAddr = (u16)( ( m_D & 0xFF00 ) | ( ( ptr + 1 ) & 0xFF ) );
	else
#endif
		hiAddr = (u16)( ptr + 1 );

	return (u16)( lo | ( (u16)read8( hiAddr ) << 8 ) );
}

// The read-modify-write tail, which is NOT one behaviour but two:
//
//   E=1        read, write, write -- the original byte goes back first. WDC kept
//              the NMOS dummy write in emulation mode deliberately, because a
//              drop-in 6502 replacement has to do it. This is what makes
//              INC $D019 and LSR $D019 acknowledge VIC-II interrupts: the write
//              of the ORIGINAL value has bit 0 set and clears the latch. Without
//              it a raster handler re-enters forever -- a hang, not a cosmetic
//              difference.
//   E=0, m=1   read, read, write -- an internal cycle instead.
//   E=0, m=0   the two writes go HIGH BYTE FIRST, the reverse of the reads.
//              Only observable against I/O, but that is where it matters.
inline void CW65C816::rmwWrite( u32 addr, u16 original, u16 v )
{
	if ( m_E )
	{
		// The NMOS-style dummy write puts the ORIGINAL value back -- for shadow
		// and for every register without write-triggered latch semantics it is
		// a no-op. On the physical bus, though, a write directly after the RMW's
		// own read pays the transceiver-turnaround idle cycle (K243: a real C64
		// loses the write without it), which would displace the SEMANTIC edge
		// -- the new-value write -- one cycle late. For precise-timeline VIC
		// targets the dummy is therefore not driven at all: the turnaround idle
		// then occupies exactly the bus cycle the 6510 spends on the dummy, and
		// the new value lands on its true cycle. Register-visible state is
		// identical either way. $D019 is the exception -- there the old-value
		// write IS the interrupt acknowledge -- so it keeps both writes and
		// accepts the one-cycle-late ack it has always had here.
		if ( m_PreciseAccessTimeline
		     && ( addr & 0x3F ) != 0x19
		     && busPreciseCycleAccess( addr & SCPU_ADDR_MASK, true ) )
		{
			m_PreciseAccessCycle++;		// the phantom access still owns its cycle
			write8( addr, (u8)v );
			return;
		}
		write8( addr, (u8)original );
		write8( addr, (u8)v );
		return;
	}

	if ( memory8() )
	{
		write8( addr, (u8)v );
		return;
	}

	write8( operandNext( addr ), (u8)( v >> 8 ) );
	write8( addr, (u8)( v & 0xFF ) );
}

// --- stack -----------------------------------------------------------------
// Emulation mode has TWO stack behaviours, and which one applies is a per
// instruction property, not a per-access one. The datasheet names the "new"
// set explicitly: JSL, JSR (a,X), PEA, PEI, PER, PHD, PLD, RTL. Everything a
// 65C02 had -- every PH*/PL*, JSR abs, RTS, RTI, BRK -- plus COP and all
// hardware interrupts is "old".
//
//   old   confined to page 1: only SL moves, so PHA at S=$0100 writes $000100
//         and leaves S=$01FF.
//   new   a full 16-bit pointer for the duration: PEA at S=$0100 writes $000100
//         and then $0000FF, running off the bottom of the page.
//
// Either way applyE() puts S back inside page 1 at the end of the instruction,
// which is why the final S is identical for both classes.
//
// Native mode has one form: a full 16-bit pointer, always in bank 0.

inline void CW65C816::push8( u8 v )
{
	write8( m_S, v );
	m_S = m_E ? (u16)( 0x0100 | ( ( m_S - 1 ) & 0xFF ) ) : (u16)( m_S - 1 );
}

inline u8 CW65C816::pull8()
{
	m_S = m_E ? (u16)( 0x0100 | ( ( m_S + 1 ) & 0xFF ) ) : (u16)( m_S + 1 );
	return read8( m_S );
}

inline void CW65C816::push16( u16 v )
{
	push8( (u8)( v >> 8 ) );
	push8( (u8)( v & 0xFF ) );
}

inline u16 CW65C816::pull16()
{
	u16 lo = pull8();
	return (u16)( lo | ( (u16)pull8() << 8 ) );
}

// The "new" forms: 16-bit S even in emulation mode.
inline void CW65C816::push8New( u8 v )
{
	write8( m_S, v );
	m_S = (u16)( m_S - 1 );
}

inline u8 CW65C816::pull8New()
{
	m_S = (u16)( m_S + 1 );
	return read8( m_S );
}

inline void CW65C816::push16New( u16 v )
{
	push8New( (u8)( v >> 8 ) );
	push8New( (u8)( v & 0xFF ) );
}

inline u16 CW65C816::pull16New()
{
	u16 lo = pull8New();
	return (u16)( lo | ( (u16)pull8New() << 8 ) );
}

// --- effective addresses ---------------------------------------------------
// These compute addresses only. Cycle counts come from w65c816Cycles() using
// the table, so the one thing these do report is m_PageCross.

// dp
inline u32 CW65C816::eaDirect()
{
	u8 off = fetch8();
	m_EABank0 = true;
	return (u32)( (u16)( off + m_D ) );		// bank 0, 16-bit wrap
}

// dp,X and dp,Y -- see the header comment; this is the rule most often wrong.
inline u32 CW65C816::eaDirectIndexed( u16 index )
{
	u8 off = fetch8();
	m_EABank0 = true;

	if ( m_E && !( m_D & 0xFF ) )
	{
		// Emulation mode with an aligned direct page: wrap at $FF, 6502 style.
		return (u32)( (u8)( off + index ) + m_D );
	}

	return (u32)( (u16)( off + index + m_D ) );
}

// abs -- relative to the DATA bank
inline u32 CW65C816::eaAbsolute()
{
	u16 a = fetch16();
	m_EABank0 = false;
	return ( (u32)m_DBR << 16 ) | a;
}

// abs,X and abs,Y -- a true 24-bit add, so it carries into the next bank
inline u32 CW65C816::eaAbsoluteIndexed( u16 index )
{
	u16 base = fetch16();
	m_EABank0 = false;

	if ( ( base ^ (u16)( base + index ) ) & 0xFF00 )
		m_PageCross = true;

	return ( ( ( (u32)m_DBR << 16 ) | base ) + index ) & SCPU_ADDR_MASK;
}

// long and long,X -- the bank comes from the instruction, so DBR is ignored
inline u32 CW65C816::eaLong()
{
	m_EABank0 = false;
	return fetch24() & SCPU_ADDR_MASK;
}

inline u32 CW65C816::eaLongIndexed( u16 index )
{
	m_EABank0 = false;
	return ( fetch24() + index ) & SCPU_ADDR_MASK;
}

// (dp) -- pointer read from bank 0, result relative to DBR
inline u32 CW65C816::eaIndirect()
{
	u32 ptr = eaDirect();
	u16 target = readDPPointer( ptr );
	m_EABank0 = false;			// the pointer was bank 0; the data is not
	return ( (u32)m_DBR << 16 ) | target;
}

// (dp,X) -- index applied to the pointer, before the indirection
inline u32 CW65C816::eaIndirectX()
{
	u32 ptr = eaDirectIndexed( getX() );
	u16 target = readDPPointer( ptr );
	m_EABank0 = false;
	return ( (u32)m_DBR << 16 ) | target;
}

// (dp),Y -- index applied after, and may cross a bank
inline u32 CW65C816::eaIndirectY()
{
	u32 ptr = eaDirect();
	u16 target = readDPPointer( ptr );
	m_EABank0 = false;
	const u16 y = getY();

	if ( ( target ^ (u16)( target + y ) ) & 0xFF00 )
		m_PageCross = true;

	return ( ( ( (u32)m_DBR << 16 ) | target ) + y ) & SCPU_ADDR_MASK;
}

// [dp] -- 24-bit pointer, so the bank comes from the pointer itself. Excluded
// from the direct-page wrap by the datasheet: this runs off the end of the page.
inline u32 CW65C816::eaIndirectLong()
{
	u32 ptr = eaDirect();
	u32 target = read8( (u16)ptr )
	           | ( (u32)read8( (u16)( ptr + 1 ) ) << 8 )
	           | ( (u32)read8( (u16)( ptr + 2 ) ) << 16 );
	m_EABank0 = false;
	return target & SCPU_ADDR_MASK;
}

// [dp],Y
inline u32 CW65C816::eaIndirectLongY()
{
	return ( eaIndirectLong() + getY() ) & SCPU_ADDR_MASK;
}

// sr -- stack relative, always bank 0, never confined to page 1
inline u32 CW65C816::eaStackRelative()
{
	u8 off = fetch8();
	m_EABank0 = true;
	return (u32)( (u16)( off + m_S ) );
}

// (sr),Y -- pointer from bank 0, then DBR and Y, and may cross a bank
inline u32 CW65C816::eaStackRelativeIndirectY()
{
	u32 ptr = eaStackRelative();
	u16 target = read16Bank0( (u16)ptr );
	m_EABank0 = false;
	return ( ( ( (u32)m_DBR << 16 ) | target ) + getY() ) & SCPU_ADDR_MASK;
}

#endif
