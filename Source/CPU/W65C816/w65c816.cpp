/*
   SCPU-EMU - CMD SuperCPU emulation for the C64/C128 using a RAD Expansion Unit
   Copyright (c) 2026 SCPU-EMU contributors

   WDC 65C816 interpreter. See w65c816.h for the design, w65c816_addressing.h
   for the address wrapping and stack rules, and w65c816_opcodes.cpp for the
   lengths and cycle counts -- which are TABLE DRIVEN here on purpose. The
   dispatch below computes addresses and results; it never counts cycles, so a
   cycle count and the opcode table cannot drift apart.

   The full derivation of everything here, including what is measured and what
   is still open, is in Docs/SuperCPU64/65816-reference.md.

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
#include "w65c816.h"
#include "w65c816_addressing.h"
#include "w65c816_opcodes.h"

CW65C816::CW65C816()
	: m_C( 0 ), m_X( 0 ), m_Y( 0 ), m_S( 0x01FD ), m_D( 0 ),
	  m_PC( 0 ), m_PBR( 0 ), m_DBR( 0 ),
	  m_P( W65_M | W65_X | W65_I ), m_E( true ),
	  m_Stopped( false ), m_Waiting( false ),
	  m_NativeInstructions( 0 ),
	  m_Bus( 0 ), m_FastBus( 0 ), m_Cycles( 0 ), m_BusSettledCycles( 0 ),
	  m_RunBreak( false ),
	  m_NMIPrevLevel( false ), m_NMIPending( false ),
	  m_M8( true ), m_X8( true ), m_CycKey( 0 ),
	  m_PreciseAccessCycle( 0 ), m_PreciseAccessTimeline( false ),
	  m_Pending( W65_PEND_SAMPLE ),
	  m_PageCross( false ), m_BranchTaken( false ), m_EABank0( false )
{

	// One-time build of the packed cycle table; bare-metal single-threaded
	// init, so a plain flag is sufficient.
	static bool s_LUTReady = false;
	if ( !s_LUTReady ) { w65c816InitCycleLUT(); s_LUTReady = true; }
	applyE();
}

void CW65C816::reset()
{
	// RESET always lands in emulation mode with 8-bit registers, which is why a
	// stock C64 KERNAL runs unmodified on a SuperCPU. The datasheet leaves SL
	// indeterminate; $01FD is CM6502's convention, chosen so the differential
	// test starts both cores in the same place.
	m_E   = true;
	m_P   = (u8)( W65_M | W65_X | W65_I );
	m_C   = 0;
	m_X   = 0;
	m_Y   = 0;
	m_S   = 0x01FD;
	m_D   = 0;
	m_DBR = 0;
	m_PBR = 0;

	m_Stopped = false;
	m_Waiting = false;
	m_NMIPrevLevel = false;
	m_NMIPending = false;
	m_RunBreak = false;
	m_Cycles = 0;
	m_BusSettledCycles = 0;
	m_PreciseAccessCycle = 0;
	m_PreciseAccessTimeline = false;
	m_NativeInstructions = 0;
	m_PageCross = false;
	m_BranchTaken = false;
	m_EABank0 = false;

	m_PC = read16Bank0( (u16)W65_VEC_EMU_RESET );

	applyE();
	m_Pending = 0;		// K543: reset drops a carried W65_PEND_IOLD
	rebuildPending();
}

// ---------------------------------------------------------------------------
// ALU
// ---------------------------------------------------------------------------

void CW65C816::opADC( u16 v )
{
	const bool m8 = memory8();
	const u16  a  = getAcc();
	const u32  c  = ( m_P & W65_C ) ? 1 : 0;
	const u16  sb = m8 ? 0x0080 : 0x8000;

	if ( m_P & W65_D )
	{
		// The 65816's decimal mode is the 65C02's, not the NMOS 6502's: N and Z
		// are computed from the final BCD result, so they are valid. V is still
		// computed the NMOS way -- from the top digit BEFORE its +6 fixup --
		// which makes it meaningless for BCD, but it is what the chip produces
		// and the differential test will compare it.
		//
		// Unlike the 65C02 there is NO extra cycle in decimal mode.
		const int nd = m8 ? 2 : 4;
		u32 result = 0, pre = 0, carry = c;

		for ( int i = 0; i < nd; i++ )
		{
			const int sh = i * 4;
			u32 dg = ( ( a >> sh ) & 0xF ) + ( ( v >> sh ) & 0xF ) + carry;
			carry = 0;

			if ( i == nd - 1 )
				pre = result | ( dg << sh );		// raw top digit, for V

			if ( dg > 9 ) { dg += 6; carry = 1; }
			result |= ( dg & 0xF ) << sh;
		}

		setFlag( W65_C, carry != 0 );
		setFlag( W65_V, ( ( ~( a ^ v ) & ( a ^ pre ) ) & sb ) != 0 );
		setAcc( (u16)result );
		if ( m8 ) setZN8( (u8)result ); else setZN16( (u16)result );
		return;
	}

	const u32 r = (u32)a + (u32)v + c;
	setFlag( W65_V, ( ( ~( a ^ v ) & ( a ^ r ) ) & sb ) != 0 );
	setFlag( W65_C, r > ( m8 ? 0xFFu : 0xFFFFu ) );
	setAcc( (u16)r );
	if ( m8 ) setZN8( (u8)r ); else setZN16( (u16)r );
}

void CW65C816::opSBC( u16 v )
{
	const bool m8   = memory8();
	const u16  a    = getAcc();
	const u32  c    = ( m_P & W65_C ) ? 1 : 0;
	const u16  sb   = m8 ? 0x0080 : 0x8000;
	const u32  mask = m8 ? 0xFFu : 0xFFFFu;

	// Subtraction is addition of the complement, and C and V come out of that
	// binary result in BOTH modes -- only N and Z differ in decimal.
	const u16 vc  = (u16)( ~v & mask );
	const u32 bin = (u32)a + (u32)vc + c;

	setFlag( W65_C, bin > mask );
	setFlag( W65_V, ( ( ( a ^ v ) & ( a ^ ( bin & mask ) ) ) & sb ) != 0 );

	if ( m_P & W65_D )
	{
		const int nd = m8 ? 2 : 4;
		u32 result = 0;
		s32 borrow = (s32)( 1 - c );

		for ( int i = 0; i < nd; i++ )
		{
			const int sh = i * 4;
			s32 dg = (s32)( ( a >> sh ) & 0xF ) - (s32)( ( v >> sh ) & 0xF ) - borrow;
			borrow = 0;
			if ( dg < 0 ) { dg -= 6; borrow = 1; }
			result |= ( (u32)dg & 0xF ) << sh;
		}

		setAcc( (u16)result );
		if ( m8 ) setZN8( (u8)result ); else setZN16( (u16)result );
		return;
	}

	setAcc( (u16)bin );
	if ( m8 ) setZN8( (u8)bin ); else setZN16( (u16)bin );
}

void CW65C816::opCMP( u16 reg, u16 v, bool eightBit )
{
	const u32 r = (u32)reg - (u32)v;
	setFlag( W65_C, reg >= v );
	if ( eightBit ) setZN8( (u8)r ); else setZN16( (u16)r );
}

void CW65C816::opBIT( u16 v, bool immediate )
{
	// BIT #imm is the odd one out: it sets only Z, leaving N and V alone. Every
	// other form copies the operand's top two bits into N and V.
	setFlag( W65_Z, ( getAcc() & v ) == 0 );

	if ( !immediate )
	{
		const u16 nb = memory8() ? 0x0080 : 0x8000;
		const u16 vb = memory8() ? 0x0040 : 0x4000;
		setFlag( W65_N, ( v & nb ) != 0 );
		setFlag( W65_V, ( v & vb ) != 0 );
	}
}

// ---------------------------------------------------------------------------
// Interrupts
// ---------------------------------------------------------------------------

// WHAT THE RING CANNOT SEE FOR ITSELF. One call per interrupt -- 240 a second
// in Mario -- into state the memory layer already holds. Nothing here reads the
// bus, the GPIO pins or a CIA; see CC64Memory::interruptContext.
void CW65C816::noteInterruptContext( bool freshSample, bool carriedLine )
{
	if ( !m_IntRingTargetDue || !m_FastBus ) return;
	const u64 ctx = m_FastBus->interruptContext();
	W65InterruptEntry &e = m_IntRing[ ( m_IntRingHead - 1 ) % W65_INT_RING ];
	e.compare = (u16)ctx;
	e.d01a = (u8)( ctx >> 16 );
	e.raster = (u8)( ctx >> 24 );
	e.rasterAge4 = (u8)( ctx >> 32 );
	e.iflags = (u8)( (u8)( ctx >> 40 )
	               | ( freshSample ? SCPU_IRQCTX_FRESH_SAMPLE : 0 )
	               | ( carriedLine ? SCPU_IRQCTX_LINE_CARRIED : 0 ) );
}

void CW65C816::serviceInterrupt( u32 vectorNative, u32 vectorEmu, bool isBRKorCOP )
{
	// Interrupts and COP use the "old" stack class, so they stay inside page 1
	// in emulation mode.
	if ( m_E )
	{
		// Emulation mode pushes exactly what a 6502 does: three bytes, no
		// program bank, and bit 4 of the pushed P distinguishes BRK and COP
		// from a hardware interrupt. There is no settable B flag -- it is an
		// internal signal that only selects that bit. Because x is held at 1 in
		// emulation mode the byte comes out identical to an NMOS 6502's, which
		// is what lets CM6502 stand in for this core.
		push16( m_PC );
		push8( isBRKorCOP ? (u8)( m_P | W65_B ) : (u8)( m_P & ~W65_B ) );
	} else
	{
		// Native mode pushes four bytes, program bank first. There is no B bit
		// at all here: bit 4 is X and is pushed verbatim, BRK included. A
		// native-mode handler must not test it -- BRK and IRQ are distinguished
		// only by having separate vectors.
		push8( m_PBR );
		push16( m_PC );
		push8( m_P );
	}

	// Push P first, THEN set I and clear D. Clearing D on interrupt entry is a
	// real divergence from the NMOS 6502, which leaves it alone: a program that
	// takes an interrupt while in decimal mode behaves differently on a
	// SuperCPU than on a stock C64. That is hardware behaviour, not our bug.
	m_P |= W65_I;
	m_P = (u8)( m_P & ~W65_D );

	// PBR is cleared in both modes -- but in emulation it is not saved, so an
	// interrupt taken while executing outside bank 0 cannot be returned from.
	m_PBR = 0;

	// A SuperCPU redirects interrupt vector fetches into its own EPROM
	// whenever it is acting as an accelerator, which is why neither KERNAL
	// image needs a native vector table and why a 65816 program may keep its
	// own code across $FFE4-$FFEF. See CC64Memory::interruptRerouteActive.
	const u16 vec = (u16)( m_E ? vectorEmu : vectorNative );
	if ( m_FastBus && m_FastBus->interruptRerouteActive( m_E ) )
		m_PC = m_FastBus->rerouteVector( vec );
	else
		m_PC = read16Bank0( vec );
	applyE();
}

// ---------------------------------------------------------------------------
// Interpreter
// ---------------------------------------------------------------------------

u32 CW65C816::step()
{
	const u32 used = stepNoTick();
	settleBusThrough( m_Cycles );
	return used;
}


// ---------------------------------------------------------------------------
// Emulation-mode fast path helpers. Always-inline twins of the generic
// accessors: at -Os the generic ones stay out of line, and the entire point
// of the fast switch below is that a hot opcode flattens into straight-line
// code with no calls at all. Bodies are byte-identical to their generic
// counterparts; cycle counts flow through the SAME inline w65c816Cycles, so
// drift is structurally impossible.
// ---------------------------------------------------------------------------

__attribute__((always_inline)) inline u8 CW65C816::rd8E( u32 addr )
{
	addr &= SCPU_ADDR_MASK;
	preciseTimelineBeforeAccess( addr, false );
	return m_FastBus ? m_FastBus->read8( addr ) : m_Bus->read8( addr );
}

__attribute__((always_inline)) inline void CW65C816::wr8E( u32 addr, u8 v )
{
	addr &= SCPU_ADDR_MASK;
	preciseTimelineBeforeAccess( addr, true );
	if ( m_FastBus ) m_FastBus->write8( addr, v ); else m_Bus->write8( addr, v );
}

__attribute__((always_inline)) inline u8 CW65C816::f8E()
{
	const u8 v = rd8E( ( (u32)m_PBR << 16 ) | m_PC );
	m_PC = (u16)( m_PC + 1 );
	return v;
}

#ifdef SCPU_HOST_BUILD
bool CW65C816::s_NoFastPath = false;
#endif

// K523: an operand byte through the instruction's window when there is one.
// Exactly f8E() otherwise. The precise-timeline counter advances as
// preciseTimelineBeforeAccessArmed would for an operand fetch (cycles 2 and
// 3 return before its capability query); anything later takes the full path.
__attribute__((always_inline)) inline u8 CW65C816::f8W( const u8 *&ip )
{
	if ( !ip ) return f8E();
	if ( __builtin_expect( m_PreciseAccessTimeline, false ) )
	{
		if ( m_PreciseAccessCycle >= 3 ) { ip++; return f8E(); }
		++m_PreciseAccessCycle;
	}
	m_FastBus->noteWindowRead();
	m_PC = (u16)( m_PC + 1 );
	return *ip++;
}

// E-mode "old" stack: S stays inside page 1, exactly as push8/pull8 do
// when m_E is set.
__attribute__((always_inline)) inline void CW65C816::pushE8( u8 v )
{
	wr8E( m_S, v );
	m_S = (u16)( 0x0100 | ( ( m_S - 1 ) & 0xFF ) );
}

__attribute__((always_inline)) inline u8 CW65C816::pullE8()
{
	m_S = (u16)( 0x0100 | ( ( m_S + 1 ) & 0xFF ) );
	return rd8E( m_S );
}

__attribute__((always_inline)) inline void CW65C816::znE( u8 v )
{
	m_P = (u8)( ( m_P & (u8)~( W65_Z | W65_N ) )
	          | ( v == 0 ? W65_Z : 0 ) | ( v & 0x80 ) );
}

__attribute__((always_inline)) inline u32 CW65C816::emuDoneE( u32 used )
{
	m_Cycles += used;
	return used;
}

// Single-step entry: force the full cold prologue, so behaviour is
// byte-identical to the historical per-instruction path. The differential
// suite runs through here.
u32 CW65C816::stepNoTick()
{
	rebuildPending();
	return stepInner();
}

// The resolved form of stepInner's precise-access-timeline predicate,
// indexed by ( m_E << 8 ) | opcode.
//
// MEASURED in the shipped object, disassembled with the project's own
// aarch64-none-elf-objdump: the || chain this replaces is exactly 16
// instructions (opcode+0x74 / and / cmp / cset, cmp $9C / cset, orr, then the
// m_E-only tail: and $1F / sub $0C / and / cmp / b.ls, cmp $1C / cset), after
// excluding the PC increment, the m_PreciseAccessCycle store and the m_E load
// that the dispatch test shares. The table form is 4 (adrp, add, one orr to
// build the index, ldrb).
//
// BUT NOT 16 ON EVERY INSTRUCTION, and the distinction matters: the chain has
// two short-circuit exits, one after the three unconditional forms and one on
// m_E. The E=1 path executes all 16; the E=0 path leaves after 9. Weighted by
// the measured E split of the TI benchmark (64.3% E=1) the baseline mean is
// ~13.5, so the honest saving is ~9.5 per emulated instruction, not 16-4=12.
// An earlier round of this work charged the E=1 worst case to 100% of
// instructions and overstated the gain by ~25%; do not repeat that.
//
// WHY 512 AND NOT 256: a 256-entry two-bit form (bit 0 unconditional, bit 1
// E-only, masked by m_E ? 3 : 1) was built and measured first and reached
// only 11, because GCC spent `mov w5,#1 / mov w4,#3 / csel` on the mask.
// Folding m_E into the INDEX makes it one `orr w2,w20,w1,lsl #8`.
//
// INVALIDATION: there is none. The only inputs are the opcode byte and m_E,
// both read at the point the original predicate read them -- verified in the
// disassembly, where a single m_E load feeds both this index and the dispatch
// test, exactly as it fed the old chain and the dispatch. No $00/$01 write,
// SCPU register window, bootmap, DOS extension, C128 mode, REU or
// ultimax/cartridge line can change a correct entry, which is what makes this
// safer than a write-decode cache.
//
// Tests/CPU/test_w65c816.cpp's w65c816_precise_form_table_matches_the_predicate
// enumerates all 256 opcodes x both m_E values against the original
// expression -- a COMPLETE proof over the table's entire domain, not a
// sample. Verified to bite: flipping the single byte for opcode $8D in the
// E=1 half takes the suite from 682844 checks / 0 failed to 9 failed, because
// the behavioural test w65c816_precise_vic_store_with_turnaround_enters_one_
// cycle_early catches it too. One wrong byte cannot hide.
//
// $8C, $8D and $9C are unconditional, so they are set in BOTH halves. The
// E-only forms are $xC/$xD/$xE on EVEN high nibbles, plus $1C: note that
// $xC/$xD/$xE on ODD high nibbles have low five bits $1C/$1D/$1E and so are
// NOT included -- $BC is absent from this table on purpose.
const bool CW65C816::s_PreciseForm[ 512 ] = {
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
};

// K553: the instruction body is ONE always-inline function instantiated ONCE,
// inside stepBatch's loop. As a standalone function it saved and restored
// twelve callee-saved registers around every emulated instruction -- 6 stp,
// 6 ldp, a bl and a ret, measured in the K552 object at stepInner+0x00..0x1c
// and every exit -- about a quarter of what a two-cycle instruction costs.
// Inside the loop that frame is paid once per batch of eight.
__attribute__((always_inline)) inline u32 CW65C816::stepBody()
{
	// The opcode fetch itself is cycle 1. Exact access sequencing is enabled
	// only after that fetch identifies a supported bus-only form.
	m_PreciseAccessTimeline = false;
	m_PreciseAccessCycle = 0;

	if ( m_Pending )
	{
	// Cold prologue. Ordering is load-bearing and kept verbatim from the
	// per-instruction original: stopped -> sample -> NMI -> WAI -> IRQ.

	// STP stops the clock, and only RESET restarts it -- not IRQ, not NMI. Burn
	// a cycle and keep ticking the bus so the C64 around us carries on.
	// K543, measured on the real SuperCPU (Tools/hwprobe/cliprobe): the
	// interrupt decision after an instruction that changes I is made with the
	// OLD I. CLI/PLP/REP with IRQ already low run one more instruction first;
	// CLI/SEI takes the IRQ after the SEI, with I=1 on the stack. The bit
	// lives for exactly this one prologue.
	u8 irqMask = (u8)( m_P & W65_I );
	if ( m_Pending & W65_PEND_IOLD )
	{
		irqMask = m_IPrev;
		m_Pending &= (u8)~W65_PEND_IOLD;
	}

	if ( m_Stopped )
	{
		m_Cycles += 1;
		return 1;
	}

	// NMI is edge triggered, IRQ level triggered. One combined sample pays
	// the cache-refresh check once for both lines. Between bus ticks the
	// cache cannot change, so the batch loop requests a sample only for its
	// first instruction; a high-but-masked IRQ line keeps W65_PEND_IRQLINE
	// set so CLI still takes the interrupt on the very next instruction.
	bool irq = ( m_Pending & W65_PEND_IRQLINE ) != 0;
	// Whether the level acted on below was SAMPLED here or reused from the
	// cache. One local on a path that already branches on the same bit; the
	// interrupt ring records it so "a stale sampled IRQ level let us in" stops
	// being a candidate that can only be argued about.
	const bool freshSample = ( m_Pending & W65_PEND_SAMPLE ) != 0;
	// And whether the asserted line was CARRIED IN from an earlier sample
	// rather than found here. Both locals are bits of a byte already loaded.
	const bool carriedLine = irq;
	if ( m_Pending & W65_PEND_SAMPLE )
	{
		bool nmiLevel = false;
		busInterrupts( irq, nmiLevel );
		if ( nmiLevel && !m_NMIPrevLevel ) m_NMIPending = true;
		m_NMIPrevLevel = nmiLevel;
		m_Pending = (u8)( ( m_Pending
		            & (u8)~( W65_PEND_SAMPLE | W65_PEND_IRQLINE | W65_PEND_NMI ) )
		          | ( irq ? W65_PEND_IRQLINE : 0 )
		          | ( m_NMIPending ? W65_PEND_NMI : 0 ) );
	}

	if ( m_NMIPending && !( m_DeferNativeNMI && !m_E ) )
	{
		m_NMIPending = false;
		m_Waiting = false;
		m_Pending &= (u8)~( W65_PEND_NMI | W65_PEND_WAITING );
		m_NMIsTaken++;
		m_LastNMITakeCycles = m_Cycles;
		noteInterruptEntry( true );
		noteInterruptContext( freshSample, carriedLine );
		if ( m_FastBus ) m_FastBus->noteNMITaken();
		const u32 c = m_E ? 7 : 8;
		serviceInterrupt( W65_VEC_NATIVE_NMI, W65_VEC_EMU_NMI, false );
		// m_PC is the vector's destination only now; see noteInterruptTarget.
		noteInterruptTarget();
		m_Cycles += c;
		return c;
	}
	if ( m_NMIPending && m_DeferNativeNMI && !m_E )
		m_NMIsDeferred++;

	// WAI parks the processor until an interrupt appears. It resumes even when
	// the interrupt is masked -- and that second exit is the whole point of the
	// instruction: with I=1 and IRQ asserted, execution simply continues at the
	// instruction after the WAI without going near the handler.
	if ( m_Waiting )
	{
		if ( !irq )
		{
			m_Cycles += 1;
			return 1;
		}
		m_Waiting = false;
		m_Pending &= (u8)~W65_PEND_WAITING;
	}

	if ( irq && !irqMask )
	{
		m_IRQsTaken++;
		// Before serviceInterrupt pushes: the ring wants the PC we are
		// LEAVING and the S we are leaving it with, not the vector.
		noteInterruptEntry( false );
		noteInterruptContext( freshSample, carriedLine );
		// K523: delivery state, never behind the diagnostic ring's freeze.
		if ( m_FastBus ) m_FastBus->noteIRQTaken();
		else m_Bus->noteIRQTaken();		// K531: the generic bus path too
		const u32 c = m_E ? 7 : 8;
		serviceInterrupt( W65_VEC_NATIVE_IRQ, W65_VEC_EMU_IRQ, false );
		// Which RUNG this interrupt entered. Mario re-points $FFFE three times
		// a frame, so the entry PC alone cannot say whether the $0991 rung --
		// the one that writes $9F88 at $09B0 -- is still being reached.
		noteInterruptTarget();
		m_Cycles += c;
		return c;
	}
	}

	// Captured before dispatch: REP, SEP, PLP, RTI and XCE change the register
	// widths mid-instruction, but their own cycle counts are the ones for the
	// state they started in -- so the epilogue indexes the table with this
	// LOCAL, never the live member.
	// f8E(), not fetch8(), and NOT because this is emulation mode -- this is
	// the SHARED opcode fetch, native mode included, and the E in the name is
	// historical. GCC leaves fetch8 and busRead8 out of line at -Os, so this
	// one line cost three bl/ret pairs and two stack frames on every
	// instruction the machine executes: stepInner+0x890 is `bl fetch8` in the
	// K449-era object, with the relocation to prove it, and removing it takes
	// the object's `bl fetch8` sites from 25 to 24. The E twins are
	// always_inline and their bodies are byte-identical to the generic
	// accessors -- see the note above them -- and every address this fetch can
	// form, (PBR << 16) | PC, is at most 0xFFFFFF and so already inside
	// SCPU_ADDR_MASK (0x00FFFFFF, Common/types.h:58), which makes rd8E's extra
	// mask a no-op.
	// If f8E() ever acquires a genuine dependency on m_E, this line has to go
	// back to fetch8() or grow its own always_inline twin.
	// K523: one window for the opcode and up to three operand bytes. The
	// opcode read skips the precise-timeline hook: at this point the hook
	// still carries the PREVIOUS instruction's state, its only effect on a
	// non-$Dxxx address is a counter increment, and that counter is reset
	// three lines below. The window never serves a $Dxxx address.
	const u8 *ip = m_FastBus
	    ? m_FastBus->readWindow( ( (u32)m_PBR << 16 ) | m_PC, 4 ) : nullptr;
	// K556 (CODEX): formed only from a real pointer; nullptr + 4 is undefined.
	const u8 * const ipEnd = ip ? ip + 4 : nullptr;
	u8 opcode;
	if ( ip )
	{
		m_FastBus->noteWindowRead();
		m_PC = (u16)( m_PC + 1 );
		opcode = *ip++;
	}
	else
		opcode = f8E();

	// Non-indexed absolute forms have no hidden internal cycle before their
	// data access: the interpreter's fetch/read/write order is the literal
	// bus-cycle order, so counting accesses IS counting cycles. Three column
	// families cover them:
	//
	//   x0C  TSB BIT JMP STY LDY CPY CPX   (JMP performs no 4th access and is
	//                                       therefore gated but inert)
	//   x0D  ORA AND EOR ADC STA LDA CMP SBC
	//   x0E  ASL ROL LSR ROR STX LDX DEC INC
	//
	// The READS matter as much as the stores: cycle-exact guest code derives
	// its notion of "now" from LDA/CMP/BIT $D012, and a raster poll whose real
	// placement is end-of-instruction poisons every access that follows it.
	// Indexed and indirect forms carry internal cycles the access counter
	// cannot see and stay on end-of-instruction timing.
	// Same predicate, same inputs, same point in the instruction; only its
	// COST changes. It was 16 instructions on the E=1 path and 9 on the E=0
	// path; the table is 4. No `!= 0` here: s_PreciseForm is a bool array, so
	// GCC stores the byte straight through, and comparing against zero would
	// put back the cmp/cset this table exists to remove. See s_PreciseForm
	// above for the measurement and for why there is nothing to invalidate.
	m_PreciseAccessTimeline =
	    s_PreciseForm[ ( (u32)m_E << 8 ) | opcode ];
	m_PreciseAccessCycle = 1;

	// --- emulation-mode fast path ---------------------------------------
	// The statically hottest opcodes of 6502-era code, flattened: fetch,
	// address, access and flags inline, cycle count from the same reference
	// function the generic epilogue's table was generated from. Each body
	// mirrors its generic case byte for byte -- the differential suite
	// single-steps this same path with m_E set and proves it.
	//
	// Deliberately absent (see the judged spec): PLP/RTI/REP/SEP/XCE (width
	// changes), new-stack ops, read-modify-writes (dummy-write order),
	// dp,X / (dp) forms (wrap rules), ADC/SBC (decimal). A miss falls into
	// the generic switch WITHOUT re-fetching -- I/O fetches read once.
	//
	// E-mode invariants relied on: S in page 1, m=x forced, XH/YH=0.
	// K525: THE SAME FAST PATH IN NATIVE MODE WITH 8-BIT A AND 8-BIT INDEX.
	// Metal Dust's frame loop is native 8/8 code (LDA long,X / STA abs,X /
	// TAY / LDA abs,Y / STA $DBxx,X / DEX / BPL, 780 times a frame) and got
	// nothing from the emulation-mode cases. With m=x=1 every body below is
	// the same operation at the same cycle count, with four exceptions that
	// are handled where they occur: a taken branch pays no page-cross cycle,
	// the (dp),Y pointer does not wrap in page, and JSR/RTS use the 16-bit
	// stack and are left to the generic path. m_CycKey bit 0 = m8, bit 1 =
	// x8; emulation mode always has both. XH/YH are zero whenever x=1.
#ifdef SCPU_HOST_BUILD
	if ( ( m_CycKey & 3 ) == 3 && !s_NoFastPath )
#else
	if ( ( m_CycKey & 3 ) == 3 )
#endif
	{
#ifdef SCPU_HOST_BUILD
		// The generic path counts native instructions after this block; a fast
		// native instruction returns before it. Counted here and taken back on
		// a miss, so the host counter means what it always meant.
		if ( !m_E ) m_NativeInstructions++;
#endif
		switch ( opcode )
		{
		case 0xA9:	// LDA #
		{
			const u8 n = f8W( ip ); setA( n ); znE( n );
			return emuDoneE( 2 );
		}
		case 0xA5:	// LDA dp
		{
			const u32 a = (u32)( (u16)( f8W( ip ) + m_D ) );
			const u8 n = rd8E( a ); setA( n ); znE( n );
			return emuDoneE( 3 + ( ( m_D & 0xFF ) != 0 ) );
		}
		case 0xAD:	// LDA abs
		{
			const u8 lo = f8W( ip ); const u8 hi = f8W( ip );
			const u8 n = rd8E( ( (u32)m_DBR << 16 ) | lo | ( (u16)hi << 8 ) );
			setA( n ); znE( n );
			return emuDoneE( 4 );
		}
		case 0xBD:	// LDA abs,X   -- mirrors eaAbsoluteIndexed
		case 0xB9:	// LDA abs,Y
		{
			const u8 lo = f8W( ip ); const u8 hi = f8W( ip );
			const u16 base = (u16)( lo | ( (u16)hi << 8 ) );
			const u16 idx = ( opcode == 0xBD ) ? m_X : m_Y;
			const bool crossed = ( ( base ^ (u16)( base + idx ) ) & 0xFF00 ) != 0;
			const u8 n = rd8E( ( ( ( (u32)m_DBR << 16 ) | base ) + idx ) & SCPU_ADDR_MASK );
			setA( n ); znE( n );
			return emuDoneE( 4 + crossed );
		}
		case 0xA2:	// LDX #
		{
			m_X = f8W( ip ); znE( (u8)m_X );
			return emuDoneE( 2 );
		}
		case 0xA0:	// LDY #
		{
			m_Y = f8W( ip ); znE( (u8)m_Y );
			return emuDoneE( 2 );
		}
		case 0x85:	// STA dp
		{
			const u32 a = (u32)( (u16)( f8W( ip ) + m_D ) );
			wr8E( a, getA() );
			return emuDoneE( 3 + ( ( m_D & 0xFF ) != 0 ) );
		}
		case 0x8D:	// STA abs
		{
			const u8 lo = f8W( ip ); const u8 hi = f8W( ip );
			wr8E( ( (u32)m_DBR << 16 ) | lo | ( (u16)hi << 8 ), getA() );
			return emuDoneE( 4 );
		}
		case 0x49:	// EOR #
		{
			const u8 n = (u8)( getA() ^ f8W( ip ) ); setA( n ); znE( n );
			return emuDoneE( 2 );
		}
		case 0x29:	// AND #
		{
			const u8 n = (u8)( getA() & f8W( ip ) ); setA( n ); znE( n );
			return emuDoneE( 2 );
		}
		case 0x09:	// ORA #
		{
			const u8 n = (u8)( getA() | f8W( ip ) ); setA( n ); znE( n );
			return emuDoneE( 2 );
		}
		case 0xC9:	// CMP #  -- mirrors opCMP(getAcc(), imm, true)
		{
			const u8 n = f8W( ip ); const u8 a = getA();
			m_P = (u8)( ( m_P & (u8)~W65_C ) | ( a >= n ? W65_C : 0 ) );
			znE( (u8)( a - n ) );
			return emuDoneE( 2 );
		}
		case 0xE8: m_X = (u8)( m_X + 1 ); znE( (u8)m_X ); return emuDoneE( 2 );	// INX
		case 0xCA: m_X = (u8)( m_X - 1 ); znE( (u8)m_X ); return emuDoneE( 2 );	// DEX
		case 0xC8: m_Y = (u8)( m_Y + 1 ); znE( (u8)m_Y ); return emuDoneE( 2 );	// INY
		case 0x88: m_Y = (u8)( m_Y - 1 ); znE( (u8)m_Y ); return emuDoneE( 2 );	// DEY
		case 0x10: case 0x30: case 0x90: case 0xB0: case 0xD0: case 0xF0:
		{
			static const u8 flagSel[ 4 ] = { W65_N, W65_V, W65_C, W65_Z };
			const s8 disp = (s8)f8W( ip );
			const u16 target = (u16)( m_PC + disp );
			const bool crossed = ( ( m_PC ^ target ) & 0xFF00 ) != 0;
			const bool cond = ( ( m_P & flagSel[ opcode >> 6 ] ) != 0 )
			               == ( ( opcode & 0x20 ) != 0 );
			if ( cond ) m_PC = target;
			// The page-cross cycle exists in emulation mode only.
			return emuDoneE( 2 + ( cond ? 1 + ( crossed && m_E ) : 0 ) );
		}
		case 0x4C:	// JMP abs
		{
			const u8 lo = f8W( ip ); const u8 hi = f8W( ip );
			m_PC = (u16)( lo | ( (u16)hi << 8 ) );
			return emuDoneE( 3 );
		}
		case 0x20:	// JSR abs -- "old" stack, PC-1 pushed high byte first
		{
			if ( !m_E ) break;		// native stack: generic path, nothing fetched yet
			const u8 lo = f8W( ip ); const u8 hi = f8W( ip );
			const u16 ret = (u16)( m_PC - 1 );
			pushE8( (u8)( ret >> 8 ) );
			pushE8( (u8)( ret & 0xFF ) );
			m_PC = (u16)( lo | ( (u16)hi << 8 ) );
			return emuDoneE( 6 );
		}
		case 0x60:	// RTS -- low byte pulled first
		{
			if ( !m_E ) break;
			const u8 lo = pullE8(); const u8 hi = pullE8();
			m_PC = (u16)( ( lo | ( (u16)hi << 8 ) ) + 1 );
			return emuDoneE( 6 );
		}
		// K521: more of BASIC/KERNAL's statically hottest forms. Same rules as
		// above: fetch before access, cycles from the reference table, and
		// the differential suite single-steps each against the 6502 core.
		case 0xA6:	// LDX dp
		{
			const u32 a = (u32)( (u16)( f8W( ip ) + m_D ) );
			m_X = rd8E( a ); znE( (u8)m_X );
			return emuDoneE( 3 + ( ( m_D & 0xFF ) != 0 ) );
		}
		case 0xA4:	// LDY dp
		{
			const u32 a = (u32)( (u16)( f8W( ip ) + m_D ) );
			m_Y = rd8E( a ); znE( (u8)m_Y );
			return emuDoneE( 3 + ( ( m_D & 0xFF ) != 0 ) );
		}
		case 0x86:	// STX dp
		{
			const u32 a = (u32)( (u16)( f8W( ip ) + m_D ) );
			wr8E( a, (u8)m_X );
			return emuDoneE( 3 + ( ( m_D & 0xFF ) != 0 ) );
		}
		case 0x84:	// STY dp
		{
			const u32 a = (u32)( (u16)( f8W( ip ) + m_D ) );
			wr8E( a, (u8)m_Y );
			return emuDoneE( 3 + ( ( m_D & 0xFF ) != 0 ) );
		}
		case 0xAA: m_X = getA(); znE( (u8)m_X ); return emuDoneE( 2 );	// TAX
		case 0xA8: m_Y = getA(); znE( (u8)m_Y ); return emuDoneE( 2 );	// TAY
		case 0x8A: setA( (u8)m_X ); znE( (u8)m_X ); return emuDoneE( 2 );	// TXA
		case 0x98: setA( (u8)m_Y ); znE( (u8)m_Y ); return emuDoneE( 2 );	// TYA
		case 0xB1:	// LDA (dp),Y
		case 0x91:	// STA (dp),Y -- eaIndirectY + readDPPointer, E-mode wrap rule
		case 0xB2:	// LDA (dp)    K557: the same pointer read with no index;
		case 0x92:	// STA (dp)    measured 1.14x / 1.12x real on the generic path
		{
			const u32 ptr = (u32)( (u16)( f8W( ip ) + m_D ) );
			const u16 hiAddr = ( !m_E || ( m_D & 0xFF ) ) ? (u16)( ptr + 1 )
			                 : (u16)( ( m_D & 0xFF00 ) | ( ( ptr + 1 ) & 0xFF ) );
			// K555: both pointer bytes through ONE window when they are
			// adjacent ordinary RAM -- the same rule and the same bytes as two
			// rd8E calls, which re-derive the read gate (~25 ARM instructions)
			// each. Measured on the card: LDA (ZP),Y was 1.13x a real
			// SuperCPU. These opcodes are never precise-timeline forms, so
			// rd8E's hook has nothing to do here either way.
			const u8 *pw = ( m_FastBus && hiAddr == (u16)( ptr + 1 ) && hiAddr != 0 )
			             ? m_FastBus->readWindow( ptr, 2 ) : nullptr;
			u8 plo, phi;
			if ( pw )
			{
				m_FastBus->noteWindowRead(); m_FastBus->noteWindowRead();
				plo = pw[ 0 ]; phi = pw[ 1 ];
			}
			else
			{
				plo = rd8E( ptr );
				phi = rd8E( hiAddr );
			}
			const u16 target = (u16)( plo | ( (u16)phi << 8 ) );
			const bool indexed = ( opcode & 1 ) != 0;		// $B1/$91 against $B2/$92
			const u16 y = indexed ? (u8)m_Y : 0;
			const u32 ea = ( ( ( (u32)m_DBR << 16 ) | target ) + y ) & SCPU_ADDR_MASK;
			const u32 dl = ( m_D & 0xFF ) != 0;
			if ( !( opcode & 0x20 ) )						// the two stores
			{
				wr8E( ea, getA() );
				return emuDoneE( 5 + indexed + dl );
			}
			const bool crossed = ( ( target ^ (u16)( target + y ) ) & 0xFF00 ) != 0;
			const u8 n = rd8E( ea ); setA( n ); znE( n );
			return emuDoneE( 5 + dl + crossed );
		}
		// K525: indexed stores and the long forms.
		case 0x9D:	// STA abs,X
		case 0x99:	// STA abs,Y   -- eaAbsoluteIndexed; a store always pays the index cycle
		{
			const u8 lo = f8W( ip ); const u8 hi = f8W( ip );
			const u16 base = (u16)( lo | ( (u16)hi << 8 ) );
			const u16 idx = ( opcode == 0x9D ) ? m_X : m_Y;
			wr8E( ( ( ( (u32)m_DBR << 16 ) | base ) + idx ) & SCPU_ADDR_MASK, getA() );
			return emuDoneE( 5 );
		}
		case 0xAF:	// LDA long
		case 0xBF:	// LDA long,X  -- eaLong / eaLongIndexed: a 24-bit add
		{
			const u8 lo = f8W( ip ); const u8 hi = f8W( ip ); const u8 bk = f8W( ip );
			const u32 base = (u32)lo | ( (u32)hi << 8 ) | ( (u32)bk << 16 );
			const u32 ea = ( base + ( opcode == 0xBF ? m_X : 0u ) ) & SCPU_ADDR_MASK;
			const u8 n = rd8E( ea ); setA( n ); znE( n );
			return emuDoneE( 5 );
		}
		case 0x8F:	// STA long
		case 0x9F:	// STA long,X
		{
			const u8 lo = f8W( ip ); const u8 hi = f8W( ip ); const u8 bk = f8W( ip );
			const u32 base = (u32)lo | ( (u32)hi << 8 ) | ( (u32)bk << 16 );
			const u32 ea = ( base + ( opcode == 0x9F ? m_X : 0u ) ) & SCPU_ADDR_MASK;
			wr8E( ea, getA() );
			return emuDoneE( 5 );
		}
		// --- K553 ----------------------------------------------------------
		// Measured against a real SuperCPU with Tools/bench/scpubench2: the
		// generic path could not keep pace on these (INC dp took 1.47x real
		// time, ADC # 1.58x). Each body is the generic case with the operand
		// bytes through the window; the arithmetic and the read-modify-write
		// tail CALL the generic helpers (opADC, opSBC, rmwWrite), so decimal
		// mode, the E-mode dummy write and the placed-VIC special case are
		// the same code, not a copy of it.
		#define W65F_DL          ( ( m_D & 0xFF ) != 0 )
		#define W65F_DP()        ( (u32)( (u16)( f8W( ip ) + m_D ) ) )
		#define W65F_ABS( ea )   const u8 lo = f8W( ip ); const u8 hi = f8W( ip ); \
		                         const u32 ea = ( (u32)m_DBR << 16 ) | lo | ( (u16)hi << 8 )
		case 0xEA: return emuDoneE( 2 );	// NOP
		// K555: binary add inline. opADC/opSBC are out of line with the width
		// and decimal selection inside; binary mode is one add, and SBC is the
		// same add of the complement (opSBC's own formulation). Decimal mode
		// still goes through them. C is bit 0 and V is bit 6, so both come
		// straight out of the sum by shifting.
		#define W65F_ADD8( val, inv )                                            \
		{                                                                        \
			const u8 q = ( val );                                                \
			if ( __builtin_expect( ( m_P & W65_D ) != 0, 0 ) )                   \
			{ if ( inv ) opSBC( q ); else opADC( q ); }                          \
			else                                                                 \
			{                                                                    \
				const u32 aa = getA();                                           \
				const u32 qq = (u8)( ( inv ) ? ~q : q );                         \
				const u32 r  = aa + qq + ( m_P & W65_C );                        \
				m_P = (u8)( ( m_P & (u8)~( W65_C | W65_V | W65_Z | W65_N ) )     \
				          | ( r >> 8 )                                           \
				          | ( ( ( ~( aa ^ qq ) & ( aa ^ r ) ) & 0x80 ) >> 1 )    \
				          | ( ( r & 0xFF ) == 0 ? W65_Z : 0 ) | ( r & 0x80 ) );  \
				setA( (u8)r );                                                   \
			}                                                                    \
		}
		case 0x69: W65F_ADD8( f8W( ip ), 0 ); return emuDoneE( 2 );	// ADC #
		case 0xE9: W65F_ADD8( f8W( ip ), 1 ); return emuDoneE( 2 );	// SBC #
		case 0x65: { const u32 a = W65F_DP(); W65F_ADD8( rd8E( a ), 0 ); return emuDoneE( 3 + W65F_DL ); }
		case 0xE5: { const u32 a = W65F_DP(); W65F_ADD8( rd8E( a ), 1 ); return emuDoneE( 3 + W65F_DL ); }
		case 0x6D: { W65F_ABS( a ); W65F_ADD8( rd8E( a ), 0 ); return emuDoneE( 4 ); }
		case 0xED: { W65F_ABS( a ); W65F_ADD8( rd8E( a ), 1 ); return emuDoneE( 4 ); }
		#undef W65F_ADD8
		case 0xC5:	// CMP dp
		case 0xCD:	// CMP abs
		{
			u32 ea; u32 cyc;
			if ( opcode == 0xC5 ) { ea = W65F_DP(); cyc = 3 + W65F_DL; }
			else                  { W65F_ABS( a ); ea = a; cyc = 4; }
			const u8 n = rd8E( ea ); const u8 a8 = getA();
			m_P = (u8)( ( m_P & (u8)~W65_C ) | ( a8 >= n ? W65_C : 0 ) );
			znE( (u8)( a8 - n ) );
			return emuDoneE( cyc );
		}
		case 0xE0:	// CPX #
		case 0xC0:	// CPY #
		{
			const u8 n = f8W( ip ); const u8 r = (u8)( opcode == 0xE0 ? m_X : m_Y );
			m_P = (u8)( ( m_P & (u8)~W65_C ) | ( r >= n ? W65_C : 0 ) );
			znE( (u8)( r - n ) );
			return emuDoneE( 2 );
		}
		case 0x0A: { const u8 a8 = getA(); const u8 n = (u8)( a8 << 1 );	// ASL A
			m_P = (u8)( ( m_P & (u8)~W65_C ) | ( a8 >> 7 ) ); setA( n ); znE( n ); return emuDoneE( 2 ); }
		case 0x4A: { const u8 a8 = getA(); const u8 n = (u8)( a8 >> 1 );	// LSR A
			m_P = (u8)( ( m_P & (u8)~W65_C ) | ( a8 & 1 ) ); setA( n ); znE( n ); return emuDoneE( 2 ); }
		case 0x2A: { const u8 a8 = getA(); const u8 n = (u8)( ( a8 << 1 ) | ( m_P & W65_C ) );	// ROL A
			m_P = (u8)( ( m_P & (u8)~W65_C ) | ( a8 >> 7 ) ); setA( n ); znE( n ); return emuDoneE( 2 ); }
		case 0x6A: { const u8 a8 = getA(); const u8 n = (u8)( ( a8 >> 1 ) | ( ( m_P & W65_C ) << 7 ) );	// ROR A
			m_P = (u8)( ( m_P & (u8)~W65_C ) | ( a8 & 1 ) ); setA( n ); znE( n ); return emuDoneE( 2 ); }
		case 0xE6: case 0xC6:	// INC dp, DEC dp
		case 0x06: case 0x46: case 0x26: case 0x66:	// ASL, LSR, ROL, ROR dp
		case 0xEE: case 0xCE:	// INC abs, DEC abs
		case 0x0E: case 0x4E: case 0x2E: case 0x6E:	// ASL, LSR, ROL, ROR abs
		{
			u32 ea; u32 cyc;
			if ( ( opcode & 0x0F ) == 0x06 ) { ea = W65F_DP(); cyc = 5 + W65F_DL; }
			else                             { W65F_ABS( a ); ea = a; cyc = 6; }
			const u8 n = rd8E( ea );
			u8 t;
			switch ( opcode >> 4 )
			{
			case 0xE: t = (u8)( n + 1 ); break;
			case 0xC: t = (u8)( n - 1 ); break;
			case 0x0: t = (u8)( n << 1 );
			          m_P = (u8)( ( m_P & (u8)~W65_C ) | ( n >> 7 ) ); break;
			case 0x4: t = (u8)( n >> 1 );
			          m_P = (u8)( ( m_P & (u8)~W65_C ) | ( n & 1 ) ); break;
			case 0x2: t = (u8)( ( n << 1 ) | ( m_P & W65_C ) );
			          m_P = (u8)( ( m_P & (u8)~W65_C ) | ( n >> 7 ) ); break;
			default:  t = (u8)( ( n >> 1 ) | ( ( m_P & W65_C ) << 7 ) );
			          m_P = (u8)( ( m_P & (u8)~W65_C ) | ( n & 1 ) ); break;
			}
			rmwWrite( ea, n, t );
			znE( t );
			return emuDoneE( cyc );
		}
		case 0x48:	// PHA -- push8: page-1 wrap in emulation mode only
			wr8E( m_S, getA() );
			m_S = m_E ? (u16)( 0x0100 | ( ( m_S - 1 ) & 0xFF ) ) : (u16)( m_S - 1 );
			return emuDoneE( 3 );
		case 0x68:	// PLA -- pull8
		{
			m_S = m_E ? (u16)( 0x0100 | ( ( m_S + 1 ) & 0xFF ) ) : (u16)( m_S + 1 );
			const u8 n = rd8E( m_S ); setA( n ); znE( n );
			return emuDoneE( 4 );
		}
		#undef W65F_DL
		#undef W65F_DP
		#undef W65F_ABS
		case 0x18: m_P = (u8)( m_P & ~W65_C ); return emuDoneE( 2 );	// CLC
		case 0x38: m_P |= W65_C;               return emuDoneE( 2 );	// SEC
		default: break;	// fall to the generic switch, opcode in hand
		}
#ifdef SCPU_HOST_BUILD
		if ( !m_E ) m_NativeInstructions--;
#endif
	}
	// K554: NATIVE MODE WITH A 16-BIT ACCUMULATOR. Measured on the card against
	// a real SuperCPU (SCPUBENCH2, K553): 16B LDA ABS 1.06x, 16B ADC # 1.42x,
	// 16B STA ABS 1.96x, where the 8-bit forms of the same instructions were at
	// 1.00-1.19x -- every one of these went through the generic switch, its
	// width tests and its table epilogue. Same rules as the block above: fetch
	// before access, low byte before high, and the differential suite steps
	// each case against the generic path in both index widths. m=0 implies
	// native mode, so there is no page-1 stack and no branch page-cross cycle.
	// Index-register cases test x at the case; XH/YH are zero whenever x=1.
#ifdef SCPU_HOST_BUILD
	else if ( !( m_CycKey & 1 ) && !s_NoFastPath )
#else
	else if ( !( m_CycKey & 1 ) )
#endif
	{
#ifdef SCPU_HOST_BUILD
		m_NativeInstructions++;
#endif
		#define W65N_DL        ( ( m_D & 0xFF ) != 0 )
		#define W65N_IMM( n )  const u8 n##L = f8W( ip ); const u8 n##H = f8W( ip ); \
		                       const u16 n = (u16)( n##L | ( (u16)n##H << 8 ) )
		#define W65N_ZN( v )   m_P = (u8)( ( m_P & (u8)~( W65_Z | W65_N ) )          \
		                                 | ( (u16)( v ) == 0 ? W65_Z : 0 )           \
		                                 | ( ( (u16)( v ) >> 8 ) & 0x80 ) )
		// dp operand: the second byte wraps inside bank 0 (m_EABank0 rule).
		#define W65N_RDDP( n ) const u32 ea = (u32)( (u16)( f8W( ip ) + m_D ) );     \
		                       const u8 n##L = rd8E( ea );                           \
		                       const u8 n##H = rd8E( (u32)( (u16)( ea + 1 ) ) );     \
		                       const u16 n = (u16)( n##L | ( (u16)n##H << 8 ) )
		// abs operand: the second byte carries into the next bank.
		#define W65N_RDABS( n ) W65N_IMM( op );                                      \
		                       const u32 ea = ( (u32)m_DBR << 16 ) | op;             \
		                       const u8 n##L = rd8E( ea );                           \
		                       const u8 n##H = rd8E( ea + 1 );                       \
		                       const u16 n = (u16)( n##L | ( (u16)n##H << 8 ) )
		switch ( opcode )
		{
		case 0xA9: { W65N_IMM( n );   m_C = n; W65N_ZN( n ); return emuDoneE( 3 ); }			// LDA #
		case 0xA5: { W65N_RDDP( n );  m_C = n; W65N_ZN( n ); return emuDoneE( 4 + W65N_DL ); }	// LDA dp
		case 0xAD: { W65N_RDABS( n ); m_C = n; W65N_ZN( n ); return emuDoneE( 5 ); }			// LDA abs
		case 0x85:	// STA dp
		{
			const u32 ea = (u32)( (u16)( f8W( ip ) + m_D ) );
			wr8E( ea, (u8)m_C );
			wr8E( (u32)( (u16)( ea + 1 ) ), (u8)( m_C >> 8 ) );
			return emuDoneE( 4 + W65N_DL );
		}
		case 0x8D:	// STA abs
		{
			W65N_IMM( op );
			const u32 ea = ( (u32)m_DBR << 16 ) | op;
			wr8E( ea, (u8)m_C );
			wr8E( ea + 1, (u8)( m_C >> 8 ) );
			return emuDoneE( 5 );
		}
		// K555: the 16-bit twin of W65F_ADD8 above.
		#define W65N_ADD16( q, inv )                                             \
		{                                                                        \
			if ( __builtin_expect( ( m_P & W65_D ) != 0, 0 ) )                   \
			{ if ( inv ) opSBC( q ); else opADC( q ); }                          \
			else                                                                 \
			{                                                                    \
				const u32 aa = m_C;                                              \
				const u32 qq = (u16)( ( inv ) ? ~q : q );                        \
				const u32 r  = aa + qq + ( m_P & W65_C );                        \
				m_P = (u8)( ( m_P & (u8)~( W65_C | W65_V | W65_Z | W65_N ) )     \
				          | ( r >> 16 )                                          \
				          | ( ( ( ~( aa ^ qq ) & ( aa ^ r ) ) & 0x8000 ) >> 9 )  \
				          | ( ( r & 0xFFFF ) == 0 ? W65_Z : 0 )                  \
				          | ( ( r >> 8 ) & 0x80 ) );                             \
				m_C = (u16)r;                                                    \
			}                                                                    \
		}
		case 0x69: { W65N_IMM( n );   W65N_ADD16( n, 0 ); return emuDoneE( 3 ); }
		case 0xE9: { W65N_IMM( n );   W65N_ADD16( n, 1 ); return emuDoneE( 3 ); }
		case 0x65: { W65N_RDDP( n );  W65N_ADD16( n, 0 ); return emuDoneE( 4 + W65N_DL ); }
		case 0xE5: { W65N_RDDP( n );  W65N_ADD16( n, 1 ); return emuDoneE( 4 + W65N_DL ); }
		case 0x6D: { W65N_RDABS( n ); W65N_ADD16( n, 0 ); return emuDoneE( 5 ); }
		case 0xED: { W65N_RDABS( n ); W65N_ADD16( n, 1 ); return emuDoneE( 5 ); }
		#undef W65N_ADD16
		case 0xC9:	// CMP #
		{
			W65N_IMM( n );
			m_P = (u8)( ( m_P & (u8)~W65_C ) | ( m_C >= n ? W65_C : 0 ) );
			W65N_ZN( m_C - n );
			return emuDoneE( 3 );
		}
		case 0x1A: m_C = (u16)( m_C + 1 ); W65N_ZN( m_C ); return emuDoneE( 2 );	// INC A
		case 0x3A: m_C = (u16)( m_C - 1 ); W65N_ZN( m_C ); return emuDoneE( 2 );	// DEC A
		case 0xE8: case 0xCA: case 0xC8: case 0x88:	// INX DEX INY DEY
		{
			u16 &reg = ( opcode == 0xE8 || opcode == 0xCA ) ? m_X : m_Y;
			const u16 d = ( opcode == 0xE8 || opcode == 0xC8 ) ? 1 : 0xFFFF;
			if ( m_CycKey & 2 ) { reg = (u8)( reg + d ); znE( (u8)reg ); }
			else                { reg = (u16)( reg + d ); W65N_ZN( reg ); }
			return emuDoneE( 2 );
		}
		case 0xA2: case 0xA0:	// LDX # / LDY #
		{
			u16 &reg = ( opcode == 0xA2 ) ? m_X : m_Y;
			if ( m_CycKey & 2 ) { reg = f8W( ip ); znE( (u8)reg ); return emuDoneE( 2 ); }
			W65N_IMM( n ); reg = n; W65N_ZN( n );
			return emuDoneE( 3 );
		}
		case 0x10: case 0x30: case 0x90: case 0xB0: case 0xD0: case 0xF0:
		{
			static const u8 flagSelN[ 4 ] = { W65_N, W65_V, W65_C, W65_Z };
			const s8 disp = (s8)f8W( ip );
			const bool cond = ( ( m_P & flagSelN[ opcode >> 6 ] ) != 0 )
			               == ( ( opcode & 0x20 ) != 0 );
			if ( cond ) m_PC = (u16)( m_PC + disp );
			return emuDoneE( 2 + cond );
		}
		case 0x18: m_P = (u8)( m_P & ~W65_C ); return emuDoneE( 2 );	// CLC
		case 0x38: m_P |= W65_C;               return emuDoneE( 2 );	// SEC
		case 0xEA: return emuDoneE( 2 );								// NOP
		default: break;
		}
		#undef W65N_DL
		#undef W65N_IMM
		#undef W65N_ZN
		#undef W65N_RDDP
		#undef W65N_RDABS
#ifdef SCPU_HOST_BUILD
		m_NativeInstructions--;
#endif
	}

	// Only the generic path consumes these scratch fields. Fast E-mode opcodes
	// use locals and avoid three stores plus the generic cycle epilogue.
	m_PageCross = false;
	m_BranchTaken = false;
	m_EABank0 = false;
	// K553: hand the rest of the operand window to fetch8().
	m_IP = ip;
	m_IPLeft = ip ? (u8)( ipEnd - ip ) : 0;

	// Captured before dispatch: REP, SEP, PLP, RTI and XCE change the register
	// widths mid-instruction, but their own cycle counts are the ones for the
	// state they started in -- so the epilogue indexes the table with this
	// LOCAL, never the live member.
	const u8 cycKey = m_CycKey;
	const bool m8Entry = ( cycKey & 1 ) != 0;
	const bool x8Entry = ( cycKey & 2 ) != 0;
	const bool eEntry  = ( cycKey & 4 ) != 0;

	// K518: host builds only. The firmware has no reader (Source/ and Tools/
	// print nothing from it; the one assertion is test_kernal_65816.cpp:152),
	// and this was a load-add-store on every native instruction.
	#ifdef SCPU_HOST_BUILD
	if ( !m_E ) m_NativeInstructions++;
	#endif

	u32 ea = 0;
	u16 v  = 0;
	u16 t  = 0;

	// Every branch shares this. The target wraps inside the program bank -- a
	// branch cannot leave it.
	#define W65_BRANCH( cond )                                          \
		{                                                               \
			s8 disp = (s8)fetch8();                                     \
			u16 target = (u16)( m_PC + disp );                          \
			if ( ( m_PC ^ target ) & 0xFF00 ) m_PageCross = true;       \
			if ( cond ) { m_BranchTaken = true; m_PC = target; }        \
		}

	switch ( opcode )
	{
	// --- LDA ---------------------------------------------------------------
	case 0xA9: v = immediateM();                    setAcc( v ); setZNM( v ); break;
	case 0xA5: ea = eaDirect();                     v = readM( ea ); setAcc( v ); setZNM( v ); break;
	case 0xB5: ea = eaDirectIndexed( getX() );      v = readM( ea ); setAcc( v ); setZNM( v ); break;
	case 0xAD: ea = eaAbsolute();                   v = readM( ea ); setAcc( v ); setZNM( v ); break;
	case 0xBD: ea = eaAbsoluteIndexed( getX() );    v = readM( ea ); setAcc( v ); setZNM( v ); break;
	case 0xB9: ea = eaAbsoluteIndexed( getY() );    v = readM( ea ); setAcc( v ); setZNM( v ); break;
	case 0xAF: ea = eaLong();                       v = readM( ea ); setAcc( v ); setZNM( v ); break;
	case 0xBF: ea = eaLongIndexed( getX() );        v = readM( ea ); setAcc( v ); setZNM( v ); break;
	case 0xA1: ea = eaIndirectX();                  v = readM( ea ); setAcc( v ); setZNM( v ); break;
	case 0xB1: ea = eaIndirectY();                  v = readM( ea ); setAcc( v ); setZNM( v ); break;
	case 0xB2: ea = eaIndirect();                   v = readM( ea ); setAcc( v ); setZNM( v ); break;
	case 0xA7: ea = eaIndirectLong();               v = readM( ea ); setAcc( v ); setZNM( v ); break;
	case 0xB7: ea = eaIndirectLongY();              v = readM( ea ); setAcc( v ); setZNM( v ); break;
	case 0xA3: ea = eaStackRelative();              v = readM( ea ); setAcc( v ); setZNM( v ); break;
	case 0xB3: ea = eaStackRelativeIndirectY();     v = readM( ea ); setAcc( v ); setZNM( v ); break;

	// --- LDX / LDY ---------------------------------------------------------
	case 0xA2: m_X = immediateX();                                 setZNX( m_X ); break;
	case 0xA6: ea = eaDirect();                  m_X = readX( ea ); setZNX( m_X ); break;
	case 0xB6: ea = eaDirectIndexed( getY() );   m_X = readX( ea ); setZNX( m_X ); break;
	case 0xAE: ea = eaAbsolute();                m_X = readX( ea ); setZNX( m_X ); break;
	case 0xBE: ea = eaAbsoluteIndexed( getY() ); m_X = readX( ea ); setZNX( m_X ); break;

	case 0xA0: m_Y = immediateX();                                 setZNX( m_Y ); break;
	case 0xA4: ea = eaDirect();                  m_Y = readX( ea ); setZNX( m_Y ); break;
	case 0xB4: ea = eaDirectIndexed( getX() );   m_Y = readX( ea ); setZNX( m_Y ); break;
	case 0xAC: ea = eaAbsolute();                m_Y = readX( ea ); setZNX( m_Y ); break;
	case 0xBC: ea = eaAbsoluteIndexed( getX() ); m_Y = readX( ea ); setZNX( m_Y ); break;

	// --- STA ---------------------------------------------------------------
	case 0x85: ea = eaDirect();                  writeM( ea, getAcc() ); break;
	case 0x95: ea = eaDirectIndexed( getX() );   writeM( ea, getAcc() ); break;
	case 0x8D: ea = eaAbsolute();                writeM( ea, getAcc() ); break;
	case 0x9D: ea = eaAbsoluteIndexed( getX() ); writeM( ea, getAcc() ); break;
	case 0x99: ea = eaAbsoluteIndexed( getY() ); writeM( ea, getAcc() ); break;
	case 0x8F: ea = eaLong();                    writeM( ea, getAcc() ); break;
	case 0x9F: ea = eaLongIndexed( getX() );     writeM( ea, getAcc() ); break;
	case 0x81: ea = eaIndirectX();               writeM( ea, getAcc() ); break;
	case 0x91: ea = eaIndirectY();               writeM( ea, getAcc() ); break;
	case 0x92: ea = eaIndirect();                writeM( ea, getAcc() ); break;
	case 0x87: ea = eaIndirectLong();            writeM( ea, getAcc() ); break;
	case 0x97: ea = eaIndirectLongY();           writeM( ea, getAcc() ); break;
	case 0x83: ea = eaStackRelative();           writeM( ea, getAcc() ); break;
	case 0x93: ea = eaStackRelativeIndirectY();  writeM( ea, getAcc() ); break;

	// --- STX / STY / STZ ---------------------------------------------------
	case 0x86: ea = eaDirect();                writeX( ea, m_X ); break;
	case 0x96: ea = eaDirectIndexed( getY() ); writeX( ea, m_X ); break;
	case 0x8E: ea = eaAbsolute();              writeX( ea, m_X ); break;

	case 0x84: ea = eaDirect();                writeX( ea, m_Y ); break;
	case 0x94: ea = eaDirectIndexed( getX() ); writeX( ea, m_Y ); break;
	case 0x8C: ea = eaAbsolute();              writeX( ea, m_Y ); break;

	case 0x64: ea = eaDirect();                  writeM( ea, 0 ); break;
	case 0x74: ea = eaDirectIndexed( getX() );   writeM( ea, 0 ); break;
	case 0x9C: ea = eaAbsolute();                writeM( ea, 0 ); break;
	case 0x9E: ea = eaAbsoluteIndexed( getX() ); writeM( ea, 0 ); break;

	// --- transfers ---------------------------------------------------------
	// Width follows the DESTINATION register. The TCS/TSC/TCD/TDC group is the
	// most commonly mis-implemented on the chip: TCS sets no flags at all, and
	// the other three set N and Z from all 16 bits even when m=1 or E=1.
	case 0xAA: m_X = index8() ? (u16)( m_C & 0xFF ) : m_C; setZNX( m_X ); break;	// TAX
	case 0xA8: m_Y = index8() ? (u16)( m_C & 0xFF ) : m_C; setZNX( m_Y ); break;	// TAY
	case 0x8A: setAcc( getX() ); setZNM( getAcc() ); break;						// TXA
	case 0x98: setAcc( getY() ); setZNM( getAcc() ); break;						// TYA
	case 0xBA: m_X = index8() ? (u16)( m_S & 0xFF ) : m_S; setZNX( m_X ); break;	// TSX
	case 0x9A: m_S = m_E ? (u16)( 0x0100 | ( m_X & 0xFF ) ) : getX(); break;		// TXS, no flags
	case 0x9B: m_Y = index8() ? (u16)( m_X & 0xFF ) : m_X; setZNX( m_Y ); break;	// TXY
	case 0xBB: m_X = index8() ? (u16)( m_Y & 0xFF ) : m_Y; setZNX( m_X ); break;	// TYX
	case 0x5B:																	// TCD
		// The one m_D writer without an applyE call: refresh the key's dp bit.
		m_D = m_C; setZN16( m_D );
		m_CycKey = (u8)( ( m_CycKey & ~8 ) | ( ( ( m_D & 0xFF ) != 0 ) ? 8 : 0 ) );
		break;
	case 0x7B: m_C = m_D; setZN16( m_C ); break;								// TDC
	case 0x1B: m_S = m_E ? (u16)( 0x0100 | ( m_C & 0xFF ) ) : m_C; break;		// TCS, no flags, low byte only in emulation
	case 0x3B: m_C = m_S; setZN16( m_C ); break;								// TSC, returns the full $01xx in emulation
	case 0xEB:																	// XBA
		// Ignores M, X and E entirely, and sets N and Z from the new 8-bit low
		// byte even when the accumulator is 16-bit.
		m_C = (u16)( ( m_C >> 8 ) | ( m_C << 8 ) );
		setZN8( (u8)( m_C & 0xFF ) );
		break;

	// --- stack -------------------------------------------------------------
	// "old" class: confined to page 1 in emulation mode.
	case 0x48: if ( memory8() ) push8( getA() ); else push16( m_C ); break;	// PHA
	case 0xDA: if ( index8() ) push8( (u8)m_X ); else push16( m_X ); break;	// PHX
	case 0x5A: if ( index8() ) push8( (u8)m_Y ); else push16( m_Y ); break;	// PHY
	case 0x08: push8( m_E ? (u8)( m_P | W65_B ) : m_P ); break;				// PHP
	case 0x8B: push8( m_DBR ); break;										// PHB
	case 0x4B: push8( m_PBR ); break;										// PHK

	case 0x68:																// PLA
		if ( memory8() ) { u8 b = pull8(); setAcc( b ); setZN8( b ); }
		else             { m_C = pull16(); setZN16( m_C ); }
		break;
	case 0xFA:																// PLX
		if ( index8() ) { m_X = pull8(); setZN8( (u8)m_X ); }
		else            { m_X = pull16(); setZN16( m_X ); }
		break;
	case 0x7A:																// PLY
		if ( index8() ) { m_Y = pull8(); setZN8( (u8)m_Y ); }
		else            { m_Y = pull16(); setZN16( m_Y ); }
		break;
	case 0x28:																// PLP
		// In emulation mode this cannot touch m or x; applyE() re-asserts them.
		{
			const u8 oldI = (u8)( m_P & W65_I );
			m_P = pull8();
			applyE();
			noteIChange( oldI );
		}
		break;
	// K534: PLB is a "new"-class pull as well. In emulation mode with S=$01FF
	// the silicon reads $0200 and only then puts S back in page 1; pull8()
	// wrapped first and read $0100 (SingleStepTests ab.e, 10 of 3000).
	case 0xAB: m_DBR = pull8New(); setZN8( m_DBR ); applyE(); break;				// PLB

	// "new" class: a full 16-bit stack pointer even in emulation mode, so these
	// run off the bottom of page 1 rather than wrapping inside it.
	case 0x0B: push16New( m_D ); applyE(); break;										// PHD
	case 0x2B: m_D = pull16New(); setZN16( m_D ); applyE(); break;					// PLD
	case 0xF4: push16New( fetch16() ); applyE(); break;								// PEA -- pushes its operand literally, reads no memory
	case 0xD4:																// PEI -- reads, and is exempt from the direct-page wrap
		ea = eaDirect();
		push16New( read16Bank0( (u16)ea ) );
		applyE();
		break;
	case 0x62:																// PER
		{
			s16 disp = (s16)fetch16();
			push16New( (u16)( m_PC + disp ) );
			applyE();
		}
		break;

	// --- logic -------------------------------------------------------------
	#define W65_SETACC( expr ) { setAcc( (u16)( expr ) ); setZNM( getAcc() ); }

	case 0x29: v = immediateM();                 W65_SETACC( getAcc() & v ) break;
	case 0x25: ea = eaDirect();                  v = readM( ea ); W65_SETACC( getAcc() & v ) break;
	case 0x35: ea = eaDirectIndexed( getX() );   v = readM( ea ); W65_SETACC( getAcc() & v ) break;
	case 0x2D: ea = eaAbsolute();                v = readM( ea ); W65_SETACC( getAcc() & v ) break;
	case 0x3D: ea = eaAbsoluteIndexed( getX() ); v = readM( ea ); W65_SETACC( getAcc() & v ) break;
	case 0x39: ea = eaAbsoluteIndexed( getY() ); v = readM( ea ); W65_SETACC( getAcc() & v ) break;
	case 0x2F: ea = eaLong();                    v = readM( ea ); W65_SETACC( getAcc() & v ) break;
	case 0x3F: ea = eaLongIndexed( getX() );     v = readM( ea ); W65_SETACC( getAcc() & v ) break;
	case 0x21: ea = eaIndirectX();               v = readM( ea ); W65_SETACC( getAcc() & v ) break;
	case 0x31: ea = eaIndirectY();               v = readM( ea ); W65_SETACC( getAcc() & v ) break;
	case 0x32: ea = eaIndirect();                v = readM( ea ); W65_SETACC( getAcc() & v ) break;
	case 0x27: ea = eaIndirectLong();            v = readM( ea ); W65_SETACC( getAcc() & v ) break;
	case 0x37: ea = eaIndirectLongY();           v = readM( ea ); W65_SETACC( getAcc() & v ) break;
	case 0x23: ea = eaStackRelative();           v = readM( ea ); W65_SETACC( getAcc() & v ) break;
	case 0x33: ea = eaStackRelativeIndirectY();  v = readM( ea ); W65_SETACC( getAcc() & v ) break;

	case 0x09: v = immediateM();                 W65_SETACC( getAcc() | v ) break;
	case 0x05: ea = eaDirect();                  v = readM( ea ); W65_SETACC( getAcc() | v ) break;
	case 0x15: ea = eaDirectIndexed( getX() );   v = readM( ea ); W65_SETACC( getAcc() | v ) break;
	case 0x0D: ea = eaAbsolute();                v = readM( ea ); W65_SETACC( getAcc() | v ) break;
	case 0x1D: ea = eaAbsoluteIndexed( getX() ); v = readM( ea ); W65_SETACC( getAcc() | v ) break;
	case 0x19: ea = eaAbsoluteIndexed( getY() ); v = readM( ea ); W65_SETACC( getAcc() | v ) break;
	case 0x0F: ea = eaLong();                    v = readM( ea ); W65_SETACC( getAcc() | v ) break;
	case 0x1F: ea = eaLongIndexed( getX() );     v = readM( ea ); W65_SETACC( getAcc() | v ) break;
	case 0x01: ea = eaIndirectX();               v = readM( ea ); W65_SETACC( getAcc() | v ) break;
	case 0x11: ea = eaIndirectY();               v = readM( ea ); W65_SETACC( getAcc() | v ) break;
	case 0x12: ea = eaIndirect();                v = readM( ea ); W65_SETACC( getAcc() | v ) break;
	case 0x07: ea = eaIndirectLong();            v = readM( ea ); W65_SETACC( getAcc() | v ) break;
	case 0x17: ea = eaIndirectLongY();           v = readM( ea ); W65_SETACC( getAcc() | v ) break;
	case 0x03: ea = eaStackRelative();           v = readM( ea ); W65_SETACC( getAcc() | v ) break;
	case 0x13: ea = eaStackRelativeIndirectY();  v = readM( ea ); W65_SETACC( getAcc() | v ) break;

	case 0x49: v = immediateM();                 W65_SETACC( getAcc() ^ v ) break;
	case 0x45: ea = eaDirect();                  v = readM( ea ); W65_SETACC( getAcc() ^ v ) break;
	case 0x55: ea = eaDirectIndexed( getX() );   v = readM( ea ); W65_SETACC( getAcc() ^ v ) break;
	case 0x4D: ea = eaAbsolute();                v = readM( ea ); W65_SETACC( getAcc() ^ v ) break;
	case 0x5D: ea = eaAbsoluteIndexed( getX() ); v = readM( ea ); W65_SETACC( getAcc() ^ v ) break;
	case 0x59: ea = eaAbsoluteIndexed( getY() ); v = readM( ea ); W65_SETACC( getAcc() ^ v ) break;
	case 0x4F: ea = eaLong();                    v = readM( ea ); W65_SETACC( getAcc() ^ v ) break;
	case 0x5F: ea = eaLongIndexed( getX() );     v = readM( ea ); W65_SETACC( getAcc() ^ v ) break;
	case 0x41: ea = eaIndirectX();               v = readM( ea ); W65_SETACC( getAcc() ^ v ) break;
	case 0x51: ea = eaIndirectY();               v = readM( ea ); W65_SETACC( getAcc() ^ v ) break;
	case 0x52: ea = eaIndirect();                v = readM( ea ); W65_SETACC( getAcc() ^ v ) break;
	case 0x47: ea = eaIndirectLong();            v = readM( ea ); W65_SETACC( getAcc() ^ v ) break;
	case 0x57: ea = eaIndirectLongY();           v = readM( ea ); W65_SETACC( getAcc() ^ v ) break;
	case 0x43: ea = eaStackRelative();           v = readM( ea ); W65_SETACC( getAcc() ^ v ) break;
	case 0x53: ea = eaStackRelativeIndirectY();  v = readM( ea ); W65_SETACC( getAcc() ^ v ) break;

	#undef W65_SETACC

	// --- BIT ---------------------------------------------------------------
	case 0x89: opBIT( immediateM(), true );  break;
	case 0x24: ea = eaDirect();                  opBIT( readM( ea ), false ); break;
	case 0x34: ea = eaDirectIndexed( getX() );   opBIT( readM( ea ), false ); break;
	case 0x2C: ea = eaAbsolute();                opBIT( readM( ea ), false ); break;
	case 0x3C: ea = eaAbsoluteIndexed( getX() ); opBIT( readM( ea ), false ); break;

	// --- TRB / TSB ---------------------------------------------------------
	case 0x14: ea = eaDirect();   v = readM( ea ); setFlag( W65_Z, ( getAcc() & v ) == 0 ); rmwWrite( ea, v, (u16)( v & ~getAcc() ) ); break;
	case 0x1C: ea = eaAbsolute(); v = readM( ea ); setFlag( W65_Z, ( getAcc() & v ) == 0 ); rmwWrite( ea, v, (u16)( v & ~getAcc() ) ); break;
	case 0x04: ea = eaDirect();   v = readM( ea ); setFlag( W65_Z, ( getAcc() & v ) == 0 ); rmwWrite( ea, v, (u16)( v |  getAcc() ) ); break;
	case 0x0C: ea = eaAbsolute(); v = readM( ea ); setFlag( W65_Z, ( getAcc() & v ) == 0 ); rmwWrite( ea, v, (u16)( v |  getAcc() ) ); break;

	// --- ADC / SBC ---------------------------------------------------------
	case 0x69: opADC( immediateM() ); break;
	case 0x65: ea = eaDirect();                  opADC( readM( ea ) ); break;
	case 0x75: ea = eaDirectIndexed( getX() );   opADC( readM( ea ) ); break;
	case 0x6D: ea = eaAbsolute();                opADC( readM( ea ) ); break;
	case 0x7D: ea = eaAbsoluteIndexed( getX() ); opADC( readM( ea ) ); break;
	case 0x79: ea = eaAbsoluteIndexed( getY() ); opADC( readM( ea ) ); break;
	case 0x6F: ea = eaLong();                    opADC( readM( ea ) ); break;
	case 0x7F: ea = eaLongIndexed( getX() );     opADC( readM( ea ) ); break;
	case 0x61: ea = eaIndirectX();               opADC( readM( ea ) ); break;
	case 0x71: ea = eaIndirectY();               opADC( readM( ea ) ); break;
	case 0x72: ea = eaIndirect();                opADC( readM( ea ) ); break;
	case 0x67: ea = eaIndirectLong();            opADC( readM( ea ) ); break;
	case 0x77: ea = eaIndirectLongY();           opADC( readM( ea ) ); break;
	case 0x63: ea = eaStackRelative();           opADC( readM( ea ) ); break;
	case 0x73: ea = eaStackRelativeIndirectY();  opADC( readM( ea ) ); break;

	case 0xE9: opSBC( immediateM() ); break;
	case 0xE5: ea = eaDirect();                  opSBC( readM( ea ) ); break;
	case 0xF5: ea = eaDirectIndexed( getX() );   opSBC( readM( ea ) ); break;
	case 0xED: ea = eaAbsolute();                opSBC( readM( ea ) ); break;
	case 0xFD: ea = eaAbsoluteIndexed( getX() ); opSBC( readM( ea ) ); break;
	case 0xF9: ea = eaAbsoluteIndexed( getY() ); opSBC( readM( ea ) ); break;
	case 0xEF: ea = eaLong();                    opSBC( readM( ea ) ); break;
	case 0xFF: ea = eaLongIndexed( getX() );     opSBC( readM( ea ) ); break;
	case 0xE1: ea = eaIndirectX();               opSBC( readM( ea ) ); break;
	case 0xF1: ea = eaIndirectY();               opSBC( readM( ea ) ); break;
	case 0xF2: ea = eaIndirect();                opSBC( readM( ea ) ); break;
	case 0xE7: ea = eaIndirectLong();            opSBC( readM( ea ) ); break;
	case 0xF7: ea = eaIndirectLongY();           opSBC( readM( ea ) ); break;
	case 0xE3: ea = eaStackRelative();           opSBC( readM( ea ) ); break;
	case 0xF3: ea = eaStackRelativeIndirectY();  opSBC( readM( ea ) ); break;

	// --- CMP / CPX / CPY ---------------------------------------------------
	#define W65_CMPA( src ) opCMP( getAcc(), src, m8Entry )

	case 0xC9: W65_CMPA( immediateM() ); break;
	case 0xC5: ea = eaDirect();                  W65_CMPA( readM( ea ) ); break;
	case 0xD5: ea = eaDirectIndexed( getX() );   W65_CMPA( readM( ea ) ); break;
	case 0xCD: ea = eaAbsolute();                W65_CMPA( readM( ea ) ); break;
	case 0xDD: ea = eaAbsoluteIndexed( getX() ); W65_CMPA( readM( ea ) ); break;
	case 0xD9: ea = eaAbsoluteIndexed( getY() ); W65_CMPA( readM( ea ) ); break;
	case 0xCF: ea = eaLong();                    W65_CMPA( readM( ea ) ); break;
	case 0xDF: ea = eaLongIndexed( getX() );     W65_CMPA( readM( ea ) ); break;
	case 0xC1: ea = eaIndirectX();               W65_CMPA( readM( ea ) ); break;
	case 0xD1: ea = eaIndirectY();               W65_CMPA( readM( ea ) ); break;
	case 0xD2: ea = eaIndirect();                W65_CMPA( readM( ea ) ); break;
	case 0xC7: ea = eaIndirectLong();            W65_CMPA( readM( ea ) ); break;
	case 0xD7: ea = eaIndirectLongY();           W65_CMPA( readM( ea ) ); break;
	case 0xC3: ea = eaStackRelative();           W65_CMPA( readM( ea ) ); break;
	case 0xD3: ea = eaStackRelativeIndirectY();  W65_CMPA( readM( ea ) ); break;

	#undef W65_CMPA

	case 0xE0: opCMP( getX(), immediateX(), x8Entry ); break;
	case 0xE4: ea = eaDirect();   opCMP( getX(), readX( ea ), x8Entry ); break;
	case 0xEC: ea = eaAbsolute(); opCMP( getX(), readX( ea ), x8Entry ); break;

	case 0xC0: opCMP( getY(), immediateX(), x8Entry ); break;
	case 0xC4: ea = eaDirect();   opCMP( getY(), readX( ea ), x8Entry ); break;
	case 0xCC: ea = eaAbsolute(); opCMP( getY(), readX( ea ), x8Entry ); break;

	// --- INC / DEC ---------------------------------------------------------
	case 0x1A: setAcc( (u16)( getAcc() + 1 ) ); setZNM( getAcc() ); break;	// INC A
	case 0x3A: setAcc( (u16)( getAcc() - 1 ) ); setZNM( getAcc() ); break;	// DEC A
	case 0xE8: m_X = index8() ? (u16)( (u8)( m_X + 1 ) ) : (u16)( m_X + 1 ); setZNX( m_X ); break;
	case 0xC8: m_Y = index8() ? (u16)( (u8)( m_Y + 1 ) ) : (u16)( m_Y + 1 ); setZNX( m_Y ); break;
	case 0xCA: m_X = index8() ? (u16)( (u8)( m_X - 1 ) ) : (u16)( m_X - 1 ); setZNX( m_X ); break;
	case 0x88: m_Y = index8() ? (u16)( (u8)( m_Y - 1 ) ) : (u16)( m_Y - 1 ); setZNX( m_Y ); break;

	#define W65_INCDEC( addrExpr, delta )                                       \
		{ ea = addrExpr; v = readM( ea ); t = (u16)( v + (delta) );              \
		  rmwWrite( ea, v, t ); setZNM( t ); }

	case 0xE6: W65_INCDEC( eaDirect(),                  1 ) break;
	case 0xF6: W65_INCDEC( eaDirectIndexed( getX() ),   1 ) break;
	case 0xEE: W65_INCDEC( eaAbsolute(),                1 ) break;
	case 0xFE: W65_INCDEC( eaAbsoluteIndexed( getX() ), 1 ) break;

	case 0xC6: W65_INCDEC( eaDirect(),                  -1 ) break;
	case 0xD6: W65_INCDEC( eaDirectIndexed( getX() ),   -1 ) break;
	case 0xCE: W65_INCDEC( eaAbsolute(),                -1 ) break;
	case 0xDE: W65_INCDEC( eaAbsoluteIndexed( getX() ), -1 ) break;

	#undef W65_INCDEC

	// --- shifts and rotates ------------------------------------------------
	#define W65_ASL_BODY  { const u16 top = memory8() ? 0x80 : 0x8000;            \
	                        setFlag( W65_C, ( t & top ) != 0 ); t = (u16)( t << 1 ); }
	#define W65_LSR_BODY  { setFlag( W65_C, ( t & 1 ) != 0 ); t = (u16)( t >> 1 );  \
	                        if ( memory8() ) t = (u16)( t & 0x7F ); }
	#define W65_ROL_BODY  { const u16 top = memory8() ? 0x80 : 0x8000;            \
	                        const u16 cin = ( m_P & W65_C ) ? 1 : 0;              \
	                        setFlag( W65_C, ( t & top ) != 0 );                   \
	                        t = (u16)( ( t << 1 ) | cin ); }
	#define W65_ROR_BODY  { const u16 top = memory8() ? 0x80 : 0x8000;            \
	                        const u16 cin = ( m_P & W65_C ) ? top : 0;            \
	                        setFlag( W65_C, ( t & 1 ) != 0 );                     \
	                        t = (u16)( ( t >> 1 ) | cin );                        \
	                        if ( memory8() ) t = (u16)( t & 0xFF ); }

	#define W65_SHIFT_ACC( body ) { t = getAcc(); body; setAcc( t ); setZNM( getAcc() ); }
	#define W65_SHIFT_MEM( addrExpr, body )                                     \
		{ ea = addrExpr; v = readM( ea ); t = v; body;                          \
		  rmwWrite( ea, v, t ); setZNM( t ); }

	case 0x0A: W65_SHIFT_ACC( W65_ASL_BODY ) break;
	case 0x4A: W65_SHIFT_ACC( W65_LSR_BODY ) break;
	case 0x2A: W65_SHIFT_ACC( W65_ROL_BODY ) break;
	case 0x6A: W65_SHIFT_ACC( W65_ROR_BODY ) break;

	case 0x06: W65_SHIFT_MEM( eaDirect(),                  W65_ASL_BODY ) break;
	case 0x16: W65_SHIFT_MEM( eaDirectIndexed( getX() ),   W65_ASL_BODY ) break;
	case 0x0E: W65_SHIFT_MEM( eaAbsolute(),                W65_ASL_BODY ) break;
	case 0x1E: W65_SHIFT_MEM( eaAbsoluteIndexed( getX() ), W65_ASL_BODY ) break;

	case 0x46: W65_SHIFT_MEM( eaDirect(),                  W65_LSR_BODY ) break;
	case 0x56: W65_SHIFT_MEM( eaDirectIndexed( getX() ),   W65_LSR_BODY ) break;
	case 0x4E: W65_SHIFT_MEM( eaAbsolute(),                W65_LSR_BODY ) break;
	case 0x5E: W65_SHIFT_MEM( eaAbsoluteIndexed( getX() ), W65_LSR_BODY ) break;

	case 0x26: W65_SHIFT_MEM( eaDirect(),                  W65_ROL_BODY ) break;
	case 0x36: W65_SHIFT_MEM( eaDirectIndexed( getX() ),   W65_ROL_BODY ) break;
	case 0x2E: W65_SHIFT_MEM( eaAbsolute(),                W65_ROL_BODY ) break;
	case 0x3E: W65_SHIFT_MEM( eaAbsoluteIndexed( getX() ), W65_ROL_BODY ) break;

	case 0x66: W65_SHIFT_MEM( eaDirect(),                  W65_ROR_BODY ) break;
	case 0x76: W65_SHIFT_MEM( eaDirectIndexed( getX() ),   W65_ROR_BODY ) break;
	case 0x6E: W65_SHIFT_MEM( eaAbsolute(),                W65_ROR_BODY ) break;
	case 0x7E: W65_SHIFT_MEM( eaAbsoluteIndexed( getX() ), W65_ROR_BODY ) break;

	#undef W65_SHIFT_ACC
	#undef W65_SHIFT_MEM
	#undef W65_ASL_BODY
	#undef W65_LSR_BODY
	#undef W65_ROL_BODY
	#undef W65_ROR_BODY

	// --- jumps and subroutines ---------------------------------------------
	case 0x4C: m_PC = fetch16(); break;									// JMP abs
	case 0x6C:															// JMP (abs)
		// Pointer from BANK 0, and the 6502's $xxFF page-wrap bug is fixed --
		// the increment is a proper 16-bit one. There must be no equivalent of
		// CM6502::rd16WrapPage() anywhere in this core.
		ea = fetch16();
		m_PC = read16Bank0( (u16)ea );
		break;
	case 0x7C:															// JMP (abs,X)
		// Pointer from the PROGRAM bank, not bank 0 -- the opposite of JMP (abs)
		// directly above, and easy to read past in the datasheet.
		{
			u16 ptr = (u16)( fetch16() + getX() );
			m_PC = (u16)( read8( ( (u32)m_PBR << 16 ) | ptr )
			     | ( (u16)read8( ( (u32)m_PBR << 16 ) | (u16)( ptr + 1 ) ) << 8 ) );
		}
		break;
	case 0x5C:															// JML long
		{
			u32 target = fetch24();
			m_PC  = (u16)( target & 0xFFFF );
			m_PBR = (u8)( target >> 16 );
		}
		break;
	case 0xDC:															// JML [abs] -- pointer from bank 0
		ea = fetch16();
		m_PC  = read16Bank0( (u16)ea );
		m_PBR = read8( (u16)( ea + 2 ) );
		break;

	case 0x20:															// JSR abs -- "old" stack
		{
			u16 target = fetch16();
			push16( (u16)( m_PC - 1 ) );	// the address of the last operand byte, 6502 style
			m_PC = target;
		}
		break;
	case 0xFC:															// JSR (abs,X) -- "new" stack, pointer from PBR
		{
			// K533 (CODEX, WDC table 5-7 2a): the return address is pushed
			// BETWEEN the two operand bytes, so an operand overlapping the
			// stack reads the pushed byte.
			const u8 low = fetch8();
			push16New( m_PC );
			const u8 high = fetch8();
			const u16 ptr = (u16)( (u16)( low | ( (u16)high << 8 ) ) + getX() );
			const u8 targetLow = read8( ( (u32)m_PBR << 16 ) | ptr );
			const u8 targetHigh = read8( ( (u32)m_PBR << 16 ) | (u16)( ptr + 1 ) );
			m_PC = (u16)( targetLow | ( (u16)targetHigh << 8 ) );
			applyE();
		}
		break;
	case 0x22:															// JSL long -- "new" stack, 3 bytes
		{
			// K533 (CODEX, WDC table 5-7 4c): old PBR is pushed BEFORE the
			// new bank byte is fetched.
			const u16 target = fetch16();
			push8New( m_PBR );
			const u8 newBank = fetch8();
			push16New( (u16)( m_PC - 1 ) );
			m_PC  = target;
			m_PBR = newBank;
			applyE();
		}
		break;

	case 0x60: m_PC = (u16)( pull16() + 1 ); break;						// RTS
	case 0x6B:															// RTL -- "new" stack, 3 bytes
		// The +1 is a 16-bit increment with NO carry into the bank: a stacked
		// $xx:FFFF resumes at $xx:0000. Mismatching JSL/RTL with JSR/RTS is
		// unrecoverable, which is why they are kept next to each other here.
		m_PC  = (u16)( pull16New() + 1 );
		m_PBR = pull8New();
		applyE();
		break;
	case 0x40:															// RTI -- "old" stack
		m_P = pull8();
		m_PC = pull16();
		if ( !m_E ) m_PBR = pull8();
		// RTI restores m and x from the stacked P -- and can therefore zero XH
		// and YH -- but it never restores E.
		applyE();
		break;

	// --- branches ----------------------------------------------------------
	case 0x10: W65_BRANCH( !( m_P & W65_N ) ) break;					// BPL
	case 0x30: W65_BRANCH(  ( m_P & W65_N ) ) break;					// BMI
	case 0x50: W65_BRANCH( !( m_P & W65_V ) ) break;					// BVC
	case 0x70: W65_BRANCH(  ( m_P & W65_V ) ) break;					// BVS
	case 0x90: W65_BRANCH( !( m_P & W65_C ) ) break;					// BCC
	case 0xB0: W65_BRANCH(  ( m_P & W65_C ) ) break;					// BCS
	case 0xD0: W65_BRANCH( !( m_P & W65_Z ) ) break;					// BNE
	case 0xF0: W65_BRANCH(  ( m_P & W65_Z ) ) break;					// BEQ
	case 0x80:															// BRA
		// Always taken, so its 3-cycle base already includes what the other
		// branches pay conditionally; only the emulation-mode page cross is
		// extra. That is why the table gives it W65C_PE rather than W65C_BR.
		W65_BRANCH( true )
		break;
	case 0x82:															// BRL
		{
			s16 disp = (s16)fetch16();
			m_PC = (u16)( m_PC + disp );	// wraps inside the program bank
		}
		break;

	// --- flags -------------------------------------------------------------
	case 0x18: m_P = (u8)( m_P & ~W65_C ); break;						// CLC
	case 0x38: m_P |= W65_C; break;										// SEC
	case 0x58: { const u8 oldI = (u8)( m_P & W65_I ); m_P = (u8)( m_P & ~W65_I ); noteIChange( oldI ); } break;	// CLI
	case 0x78: { const u8 oldI = (u8)( m_P & W65_I ); m_P |= W65_I; noteIChange( oldI ); } break;	// SEI
	case 0xB8: m_P = (u8)( m_P & ~W65_V ); break;						// CLV
	case 0xD8: m_P = (u8)( m_P & ~W65_D ); break;						// CLD
	case 0xF8: m_P |= W65_D; break;										// SED

	// REP and SEP can modify ANY status bit -- SEP #$04 is a legal, unidiomatic
	// SEI. In emulation mode they cannot touch m or x; applyE() enforces that at
	// the end of the instruction, and every other named bit still changes.
	case 0xC2: { const u8 oldI = (u8)( m_P & W65_I ); m_P = (u8)( m_P & ~fetch8() ); applyE(); noteIChange( oldI ); } break;	// REP #imm
	case 0xE2: { const u8 oldI = (u8)( m_P & W65_I ); m_P = (u8)( m_P |  fetch8() ); applyE(); noteIChange( oldI ); } break;	// SEP #imm

	case 0xFB:															// XCE
		{
			// The only way in or out of native mode -- not PLP, not RTI, not
			// REP/SEP. Entering emulation forces SH=$01 and DESTROYS XH and YH,
			// while B survives: narrowing the accumulator never loses data,
			// narrowing the index registers always does. applyE() does both.
			// D, DBR, PBR and PC are untouched by a mode change.
			const bool oldE = m_E;
			m_E = ( m_P & W65_C ) != 0;
			setFlag( W65_C, oldE );
			applyE();
		}
		break;

	// --- block moves -------------------------------------------------------
	// One byte per execution, with the PC parked on the opcode until the count
	// runs out. That is what makes a 64KB move interruptible: an interrupt taken
	// between bytes pushes the address of the MVN/MVP itself, and RTI re-enters
	// the instruction, picking up from X, Y and C. A handler must preserve all
	// three.
	//
	// THE TRAP: the operands appear in the object code as DESTINATION bank then
	// SOURCE bank, the reverse of how the assembler mnemonic reads. The
	// direction is also the opposite of WDC's names -- $54 "Block Move
	// Negative" increments. Go by increment/decrement and ignore both names.
	case 0x54:															// MVN
	case 0x44:															// MVP
		{
			const u8 dstBank = fetch8();
			const u8 srcBank = fetch8();
			const bool up = ( opcode == 0x54 );

			write8( ( (u32)dstBank << 16 ) | getY(),
			        read8( ( (u32)srcBank << 16 ) | getX() ) );

			// DBR is not consulted for addressing, but IS set to the
			// destination bank, destroying whatever it held.
			m_DBR = dstBank;

			if ( index8() )
			{
				// With 8-bit index registers the move is confined to page 0 of
				// each bank, because XH and YH are architecturally $00.
				// Practically useless, but this is what it does.
				m_X = (u16)( ( up ? ( m_X + 1 ) : ( m_X - 1 ) ) & 0xFF );
				m_Y = (u16)( ( up ? ( m_Y + 1 ) : ( m_Y - 1 ) ) & 0xFF );
			} else
			{
				m_X = (u16)( up ? ( m_X + 1 ) : ( m_X - 1 ) );
				m_Y = (u16)( up ? ( m_Y + 1 ) : ( m_Y - 1 ) );
			}

			// C is the byte count MINUS ONE, always the full 16 bits whatever M
			// says. C=0 moves one byte; C=$FFFF moves 65536.
			m_C = (u16)( m_C - 1 );

			if ( m_C != 0xFFFF )
				m_PC = (u16)( m_PC - 3 );		// park on the opcode and re-execute
		}
		break;

	// --- interrupts and control -------------------------------------------
	// BRK and COP skip their signature byte, so the pushed PC is the opcode
	// address plus two. Both execute regardless of I.
	case 0x00: fetch8(); serviceInterrupt( W65_VEC_NATIVE_BRK, W65_VEC_EMU_BRK, true ); break;
	case 0x02: fetch8(); serviceInterrupt( W65_VEC_NATIVE_COP, W65_VEC_EMU_COP, true ); break;

	case 0xDB: m_Stopped = true; m_Pending |= W65_PEND_STOPPED; break;	// STP
	case 0xCB: m_Waiting = true; m_Pending |= W65_PEND_WAITING; break;	// WAI
	case 0xEA: break;													// NOP

	case 0x42:															// WDM
		// Reserved for future expansion and a plain TWO-byte no-op on every
		// chip WDC has shipped. Treating it as one byte desynchronises the
		// instruction stream. A WDM in a C64 program means the CPU is executing
		// data, which is worth knowing but is not ours to trap.
		fetch8();
		break;
	}

	#undef W65_BRANCH

	// Base cycles come from the packed table; only the penalties that depend
	// on runtime facts remain, and most opcodes have none.
	const u8 enc = w65c816CycleLUT[ cycKey ][ opcode ];
	u32 used = enc & 0x0F;
	if ( enc & 0xF0 )
	{
		if ( ( enc & W65CL_P ) && m_PageCross ) used++;
		if ( ( enc & W65CL_BR ) && m_BranchTaken )
		{
			used++;
			// The page-cross penalty on a taken branch is emulation-mode only.
			if ( ( cycKey & 4 ) && m_PageCross ) used++;
		}
		if ( ( enc & W65CL_PE ) && m_PageCross ) used++;
	}
	m_IPLeft = 0;
	m_Cycles += used;
	return used;
}

// Up to n instructions back to back, stopping early exactly where run()'s old
// per-instruction loop did: a run break, STP, or the bus asking for
// per-instruction ticks (which is also what catches the arming write itself).
u32 CW65C816::stepBatch( u32 n )
{
	u32 used;
	do
	{
		used = stepBody();
		if ( m_RunBreak || m_Stopped )
			break;
		if ( busFineTicks() )
			break;
	} while ( --n );
	return used;
}

u32 CW65C816::stepInner()
{
	return stepBatch( 1 );
}

u64 CW65C816::run( u64 nCycles )
{
	// The hot loop ticks the bus in BATCHES of up to eight instructions. The
	// tick path -- pacer debt, IEC countdowns, interrupt-cache credit -- runs
	// millions of times a second, and per-instruction it was one of the larger
	// single costs the PMU could see. Every consumer of tick granularity
	// already tolerates far more than ~24 cycles of slack: the pacer looks at
	// the clock every 20 cycles at 20MHz, the IEC windows are 50000-cycle
	// countdowns, and the interrupt cache refreshes on a ~20-cycle credit.
	// step() itself still ticks per call, for tests and single-stepping.
	//
	// EXCEPT while the serial bus is mid-transaction: batching lets a handful
	// of instructions run back to back at ARM speed before the pacer catches
	// up, which compresses the real-time spacing of consecutive bus-line
	// edges from microseconds to nanoseconds -- drives intermittently miss
	// edges sampled that close together. busFineTicks() drops the loop to
	// per-instruction ticks for the duration; it also catches the arming
	// write itself, because the check runs after every instruction.
	// The batch runs up to eight instructions with NO interrupt bookkeeping
	// between them: the interrupt cache can only refresh inside busTick, so
	// sampling is requested once per batch (W65_PEND_SAMPLE below) and the
	// pending byte keeps the cold prologue out of the loop entirely. Ticks
	// are accounted by cycle delta rather than a per-instruction accumulator.
	//
	// The fixed batch is only entered with more than 80 cycles of budget
	// left: the most expensive single instruction is 9 cycles (see the
	// max-cycles host assert), so eight of them cannot overrun the bound.
	// Below that the tail runs one instruction at a time, preserving the
	// exact stopping point.
	const u64 start = m_Cycles;
	m_RunBreak = false;
	rebuildPending();

	while ( m_Cycles - start < nCycles && !m_RunBreak )
	{
		// Hypothesis-free hang detector, sampled here and not in stepInner:
		// see the W65_PROG_ block in the header for why one PC in eight is
		// enough and what it costs. stepInner is deliberately not recompiled
		// by this, so its object size stays the turbo-is-untouched proof.
		noteProgressSample();
		if ( nCycles - ( m_Cycles - start ) > 80 )
		{
			// Serial-bus edge pacing needs per-instruction ticks; stepBatch
			// stops after the instruction that arms them.
			stepBatch( 8 );
		}
		else
		{
			stepBatch( 1 );
		}

		// K570/K571 measured two more ideas inside one binary (autobench):
		// a 16- or 32-instruction batch took I/O from 2.39 to 2.23 / 2.19 C64
		// cycles an access but made plain code and PLASMA slower and interrupt
		// sampling coarser; shrinking the batch toward the end of the budget
		// instead of single-stepping the last 80 cycles passed the host Mario
		// and Metal Dust runs and then failed to boot on the card. Neither is
		// here. The batch is 8 and the tail is one instruction at a time.
		// K562 tried requesting this sample half-way through the batch so it
		// and the tick fell in different gaps between bus accesses. Measured on
		// the card it was WORSE (R DC01 2.39 -> 2.55, R D012 2.39 -> 2.76): each
		// half alone is enough to push a gap past the cycle, so two gaps in
		// eight missed instead of one. Removed in K563; do not retry it.
		settleBusThrough( m_Cycles );
		m_Pending |= W65_PEND_SAMPLE;
		if ( m_Stopped )
			break;
	}
	return m_Cycles - start;
}
