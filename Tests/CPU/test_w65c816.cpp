/*
   SCPU-EMU - WDC 65C816 core tests: everything the differential test cannot
   reach, which is everything that makes a 65816 not a 6502.

   Where a case below cites a specific address or register value, it is a worked
   example from Docs/SuperCPU64/65816-reference.md, most of which were measured
   against SingleStepTests, VICE and the WDC datasheet rather than reasoned out.
   Keeping the numbers is the point: they are evidence, not illustration.

   Copyright (c) 2026 SCPU-EMU contributors, GPLv3 -- see w65c816.h.
*/
#include "../test_framework.h"
#include "../../Source/CPU/W65C816/w65c816.h"
#include "../../Source/CPU/W65C816/w65c816_opcodes.h"

#define W65T_LOG 512

// A full 24-bit address space, logging every access so tests can assert on the
// exact addresses an instruction touches -- which is where the wrapping rules
// live. 16MB is allocated once and shared; each fixture clears what it needs.
static u8 s_Mem[ 1 << 24 ];

class CW65Bus : public ICpuBus
{
public:
	struct Access { u32 addr; u8 value; bool write; u64 ticksBefore; };
	Access m_Log[ W65T_LOG ];
	u32    m_LogCount;
	bool   m_IRQ, m_NMI;
	u64    m_Ticks;
	u32    m_TickLog[ W65T_LOG ];
	u32    m_TickLogCount;
	bool   m_PreciseVICCycles;
	bool   m_TurnaroundLag;

	CW65Bus()
		: m_LogCount( 0 ), m_IRQ( false ), m_NMI( false ), m_Ticks( 0 ),
		  m_TickLogCount( 0 ), m_PreciseVICCycles( false ),
		  m_TurnaroundLag( false ) {}

	u8 read8( scpu_addr_t a ) override
	{
		u8 v = s_Mem[ a & 0xFFFFFF ];
		log( a, v, false );
		return v;
	}

	void write8( scpu_addr_t a, u8 v ) override
	{
		s_Mem[ a & 0xFFFFFF ] = v;
		log( a, v, true );
	}

	bool irqAsserted() override { return m_IRQ; }
	bool nmiAsserted() override { return m_NMI; }
	u32 preciseCycleAccess( scpu_addr_t a, bool write ) const override
	{
		// The whole canonical VIC page, like the production gate: stabiliser
		// code touches $D012 as much as $D011, and a fixture claiming a single
		// register turns every new test into an address-matching puzzle.
		// m_TurnaroundLag mimics the bus reporting a pending read->write
		// turnaround: writes then ask for entry one cycle early (lag 2).
		if ( !m_PreciseVICCycles || ( a & 0xFFFFC0 ) != 0x00D000 ) return 0;
		return ( write && m_TurnaroundLag ) ? 2u : 1u;
	}
	void tick( u32 n ) override
	{
		m_Ticks += n;
		if ( m_TickLogCount < W65T_LOG ) m_TickLog[ m_TickLogCount++ ] = n;
	}

	void clearLog() { m_LogCount = 0; }

	// Reads and writes are logged together, but tests usually care about one or
	// the other. These pick out the nth of each kind.
	bool nthWrite( u32 n, u32 &addr, u8 &value ) const
	{
		u32 seen = 0;
		for ( u32 i = 0; i < m_LogCount; i++ )
			if ( m_Log[ i ].write && seen++ == n )
			{
				addr = m_Log[ i ].addr; value = m_Log[ i ].value; return true;
			}
		return false;
	}

	u32 writeCount() const
	{
		u32 n = 0;
		for ( u32 i = 0; i < m_LogCount; i++ ) if ( m_Log[ i ].write ) n++;
		return n;
	}

	bool nthAccessAt( u32 address, bool write, u32 n, u64 &ticksBefore ) const
	{
		u32 seen = 0;
		for ( u32 i = 0; i < m_LogCount; i++ )
			if ( m_Log[ i ].addr == address && m_Log[ i ].write == write
			     && seen++ == n )
			{
				ticksBefore = m_Log[ i ].ticksBefore;
				return true;
			}
		return false;
	}

	// True if any read touched exactly this address.
	bool readAddress( u32 addr ) const
	{
		for ( u32 i = 0; i < m_LogCount; i++ )
			if ( !m_Log[ i ].write && m_Log[ i ].addr == addr ) return true;
		return false;
	}

private:
	void log( u32 a, u8 v, bool w )
	{
		if ( m_LogCount < W65T_LOG )
		{
			m_Log[ m_LogCount ].addr  = a & 0xFFFFFF;
			m_Log[ m_LogCount ].value = v;
			m_Log[ m_LogCount ].write = w;
			m_Log[ m_LogCount ].ticksBefore = m_Ticks;
			m_LogCount++;
		}
	}
};

struct W65Fixture
{
	CW65Bus  bus;
	CW65C816 cpu;

	W65Fixture( const u8 *code, u32 len, u32 org = 0x000200 )
	{
		std::memset( s_Mem, 0, 1 << 24 );
		std::memcpy( &s_Mem[ org ], code, len );
		s_Mem[ 0xFFFC ] = (u8)( org & 0xFF );
		s_Mem[ 0xFFFD ] = (u8)( ( org >> 8 ) & 0xFF );
		cpu.attachBus( &bus );
		cpu.reset();
		bus.clearLog();
	}

	void run( u32 instructions )
	{
		for ( u32 i = 0; i < instructions; i++ ) cpu.step();
	}
};

// CLC : XCE -- the standard way into native mode. Two instructions.
#define GO_NATIVE 0x18, 0xFB

// REP #$30 -- 16-bit accumulator and index registers.
#define WIDE_ALL 0xC2, 0x30

// ---------------------------------------------------------------------------
// Mode switching
// ---------------------------------------------------------------------------

TEST( w65c816_reset_enters_emulation_mode )
{
	const u8 code[] = { 0xEA };
	W65Fixture f( code, sizeof( code ), 0x1234 );

	CHECK( f.cpu.m_E );
	CHECK_EQ( f.cpu.m_PC, 0x1234 );
	CHECK_EQ( f.cpu.m_S, 0x01FD );
	CHECK_EQ( f.cpu.m_D, 0 );
	CHECK_EQ( f.cpu.m_DBR, 0 );
	CHECK_EQ( f.cpu.m_PBR, 0 );
	CHECK( ( f.cpu.m_P & W65_I ) != 0 );
	CHECK( ( f.cpu.m_P & W65_D ) == 0 );
	CHECK( f.cpu.memory8() );
	CHECK( f.cpu.index8() );
}

TEST( w65c816_xce_enters_and_leaves_native_mode )
{
	// CLC XCE  -> native, then SEC XCE -> back to emulation.
	const u8 code[] = { GO_NATIVE, 0x38, 0xFB };
	W65Fixture f( code, sizeof( code ) );

	f.run( 2 );
	CHECK( !f.cpu.m_E );
	CHECK( ( f.cpu.m_P & W65_C ) != 0 );	// the old E came back in C

	// m and x were being HELD at 1, not set; they simply become writable.
	CHECK( ( f.cpu.m_P & W65_M ) != 0 );
	CHECK( ( f.cpu.m_P & W65_X ) != 0 );

	f.run( 2 );
	CHECK( f.cpu.m_E );
	CHECK( ( f.cpu.m_P & W65_C ) == 0 );
}

TEST( w65c816_entering_emulation_destroys_index_high_bytes_but_keeps_b )
{
	// Native, 16-bit everything: load A=$1234, X=$5678, Y=$9ABC, S=$0234, then
	// SEC XCE back to emulation.
	//
	// The datasheet is explicit and this is the most-missed detail on the chip:
	// narrowing the ACCUMULATOR never loses data -- B survives and is still
	// reachable via XBA -- while narrowing the INDEX registers always does.
	const u8 code[] = {
		GO_NATIVE,
		WIDE_ALL,
		0xA9, 0x34, 0x12,		// LDA #$1234
		0xA2, 0x78, 0x56,		// LDX #$5678
		0xA0, 0xBC, 0x9A,		// LDY #$9ABC
		0x48,					// PHA          (so TCS has something safe to do)
		0x68,					// PLA
		0xA9, 0x34, 0x02,		// LDA #$0234
		0x1B,					// TCS
		0xA9, 0x34, 0x12,		// LDA #$1234
		0x38, 0xFB				// SEC XCE
	};
	W65Fixture f( code, sizeof( code ) );
	f.run( 13 );

	CHECK( f.cpu.m_E );
	CHECK_EQ( f.cpu.m_S, 0x0134 );		// SH forced to $01, SL preserved
	CHECK_EQ( f.cpu.m_X, 0x0078 );		// XH destroyed
	CHECK_EQ( f.cpu.m_Y, 0x00BC );		// YH destroyed
	CHECK_EQ( f.cpu.m_C, 0x1234 );		// A AND B both preserved

	// And B really is still reachable.
	const u8 xba[] = { 0xEB };
	std::memcpy( &s_Mem[ f.cpu.m_PC ], xba, sizeof( xba ) );
	f.cpu.step();
	CHECK_EQ( f.cpu.getA(), 0x12 );
}

TEST( w65c816_narrowing_x_destroys_the_high_bytes_immediately )
{
	// SEP #$10 : REP #$10 : the high bytes must already be gone. Not deferred,
	// not lazily masked.
	const u8 code[] = {
		GO_NATIVE, WIDE_ALL,
		0xA2, 0x78, 0x56,		// LDX #$5678
		0xE2, 0x10,				// SEP #$10   x=1
		0xC2, 0x10				// REP #$10   x=0 again
	};
	W65Fixture f( code, sizeof( code ) );
	f.run( 4 );
	CHECK_EQ( f.cpu.m_X, 0x5678 );

	f.run( 1 );					// SEP #$10
	CHECK_EQ( f.cpu.m_X, 0x0078 );

	f.run( 1 );					// REP #$10 -- widening cannot bring it back
	CHECK_EQ( f.cpu.m_X, 0x0078 );
}

TEST( w65c816_emulation_mode_holds_m_and_x_against_rep )
{
	// REP #$3F in emulation clears C, Z, I and D but leaves m and x at 1.
	const u8 code[] = { 0x38, 0xF8, 0x78, 0xC2, 0x3F };	// SEC SED SEI REP #$3F
	W65Fixture f( code, sizeof( code ) );
	f.run( 4 );

	CHECK( ( f.cpu.m_P & W65_C ) == 0 );
	CHECK( ( f.cpu.m_P & W65_D ) == 0 );
	CHECK( ( f.cpu.m_P & W65_I ) == 0 );
	CHECK( ( f.cpu.m_P & W65_M ) != 0 );
	CHECK( ( f.cpu.m_P & W65_X ) != 0 );
}

// ---------------------------------------------------------------------------
// Address wrapping -- the worked examples
// ---------------------------------------------------------------------------

TEST( w65c816_direct_page_indexed_stays_in_bank_zero )
{
	// Native, D=$6524, X=$9A85, LDA $D1,X. The raw sum is $1_007A; truncating
	// to 16 bits gives EA $00007A, NOT $01007A. 2553 measured cases, all in
	// bank 0.
	const u8 code[] = {
		GO_NATIVE, WIDE_ALL,
		0xA9, 0x24, 0x65,		// LDA #$6524
		0x5B,					// TCD
		0xA2, 0x85, 0x9A,		// LDX #$9A85
		0xE2, 0x20,				// SEP #$20   8-bit accumulator, so one read
		0xB5, 0xD1				// LDA $D1,X
	};
	W65Fixture f( code, sizeof( code ) );
	f.run( 7 );

	s_Mem[ 0x00007A ] = 0x5A;
	s_Mem[ 0x01007A ] = 0xA5;
	f.bus.clearLog();
	f.cpu.step();

	CHECK_EQ( f.cpu.getA(), 0x5A );
	CHECK( f.bus.readAddress( 0x00007A ) );
	CHECK( !f.bus.readAddress( 0x01007A ) );
}

TEST( w65c816_direct_page_16bit_operand_wraps_within_bank_zero )
{
	// D=$FF00, m=0, LDA $FF: low byte from $00FFFF, HIGH byte from $000000 --
	// the direct page is confined to bank 0, so the operand cannot run on into
	// bank 1.
	const u8 code[] = {
		GO_NATIVE, WIDE_ALL,
		0xA9, 0x00, 0xFF,		// LDA #$FF00
		0x5B,					// TCD
		0xA5, 0xFF				// LDA $FF
	};
	W65Fixture f( code, sizeof( code ) );
	f.run( 5 );

	s_Mem[ 0x00FFFF ] = 0x34;
	s_Mem[ 0x000000 ] = 0x12;
	s_Mem[ 0x010000 ] = 0xEE;		// what a 24-bit continuation would pick up
	f.bus.clearLog();
	f.cpu.step();

	CHECK_EQ( f.cpu.m_C, 0x1234 );
	CHECK( f.bus.readAddress( 0x000000 ) );
	CHECK( !f.bus.readAddress( 0x010000 ) );
}

TEST( w65c816_emulation_direct_page_indexed_wraps_at_ff_when_aligned )
{
	// Emulation, D=$C700 (DL=$00), X=$B2, LDA $EA,X: ($EA+$B2)&$FF = $9C, so
	// EA $00C79C. A plain 16-bit add would give $00C89C. 21/21 measured.
	const u8 code[] = {
		GO_NATIVE, WIDE_ALL,
		0xA9, 0x00, 0xC7,		// LDA #$C700
		0x5B,					// TCD
		0x38, 0xFB,				// SEC XCE  -- back to emulation, D survives
		0xA2, 0xB2,				// LDX #$B2
		0xB5, 0xEA				// LDA $EA,X
	};
	W65Fixture f( code, sizeof( code ) );
	f.run( 8 );

	CHECK( f.cpu.m_E );
	CHECK_EQ( f.cpu.m_D, 0xC700 );		// D survives a mode change

	s_Mem[ 0x00C79C ] = 0x5A;
	s_Mem[ 0x00C89C ] = 0xA5;
	f.bus.clearLog();
	f.cpu.step();

	CHECK_EQ( f.cpu.getA(), 0x5A );
}

TEST( w65c816_emulation_direct_page_indexed_does_not_wrap_when_unaligned )
{
	// The SAME instruction with DL != 0 uses the full 16-bit add, even in
	// emulation mode. The datasheet's own example: D=$3401, X=1, LDA $FF,X
	// reads $3501, not $3401. All three conditions have to hold for the 8-bit
	// wrap -- E=1 AND DL=$00 AND a mode a 65C02 had.
	const u8 code[] = {
		GO_NATIVE,
		0xF4, 0x01, 0x34,		// PEA #$3401
		0x2B,					// PLD
		0x38, 0xFB,				// SEC XCE
		0xA2, 0x01,				// LDX #$01
		0xB5, 0xFF				// LDA $FF,X
	};
	W65Fixture f( code, sizeof( code ) );
	f.run( 7 );

	CHECK( f.cpu.m_E );
	CHECK_EQ( f.cpu.m_D, 0x3401 );

	s_Mem[ 0x003501 ] = 0x5A;
	s_Mem[ 0x003401 ] = 0xA5;
	f.bus.clearLog();
	f.cpu.step();

	CHECK_EQ( f.cpu.getA(), 0x5A );
}

TEST( w65c816_indirect_long_runs_off_the_end_of_the_direct_page )
{
	// [d], [d],Y and PEI are the three modes the datasheet EXCLUDES from the
	// direct-page wrap. With E=1 and D=$2F00, LDA [$FE] reads its pointer from
	// $002FFE, $002FFF and $003000 -- past the end of the page.
	const u8 code[] = {
		GO_NATIVE,
		0xF4, 0x00, 0x2F,		// PEA #$2F00
		0x2B,					// PLD
		0x38, 0xFB,				// SEC XCE
		0xA7, 0xFE				// LDA [$FE]
	};
	W65Fixture f( code, sizeof( code ) );
	f.run( 6 );

	CHECK( f.cpu.m_E );
	CHECK_EQ( f.cpu.m_D, 0x2F00 );

	s_Mem[ 0x002FFE ] = 0x11;
	s_Mem[ 0x002FFF ] = 0x22;
	s_Mem[ 0x003000 ] = 0x33;		// bank byte, from OUTSIDE the direct page
	s_Mem[ 0x332211 ] = 0x5A;
	f.bus.clearLog();
	f.cpu.step();

	CHECK( f.bus.readAddress( 0x003000 ) );
	CHECK_EQ( f.cpu.getA(), 0x5A );
}

TEST( w65c816_dp_pointer_high_byte_wraps_in_page )
{
	// U1, pinned. E=1, D=$0000, LDA ($FF),Y: does the pointer's high byte come
	// from $0000 (wrap) or $0100 (no wrap)?
	//
	// The datasheet lists only [d], [d],Y and PEI as exceptions; Bruce Clark
	// and VICE both wrap; SingleStepTests does not. We wrap. If a real SuperCPU
	// ever meets a logic analyser and disagrees, flip
	// W65C816_DP_POINTER_WRAP -- and this test is where the decision is
	// recorded, so it should fail loudly rather than quietly change meaning.
	const u8 code[] = { 0xA0, 0x00, 0xB1, 0xFF };		// LDY #$00 : LDA ($FF),Y
	W65Fixture f( code, sizeof( code ) );

	s_Mem[ 0x0000FF ] = 0x34;		// pointer low
	s_Mem[ 0x000000 ] = 0x12;		// pointer high, WRAPPED
	s_Mem[ 0x000100 ] = 0xEE;		// pointer high, unwrapped
	s_Mem[ 0x001234 ] = 0x5A;
	s_Mem[ 0x00EE34 ] = 0xA5;

	f.run( 2 );

#if W65C816_DP_POINTER_WRAP
	CHECK_EQ( f.cpu.getA(), 0x5A );
#else
	CHECK_EQ( f.cpu.getA(), 0xA5 );
#endif
}

TEST( w65c816_absolute_indexed_carries_into_the_next_bank )
{
	// Emulation, DBR=$7C, X=$93, LDA $FFA9,X -> $7D003C. A true 24-bit add, in
	// BOTH modes. 17/17 measured bank-crossing cases carried; none wrapped.
	const u8 code[] = {
		0xA9, 0x7C,				// LDA #$7C
		0x48,					// PHA
		0xAB,					// PLB      DBR = $7C
		0xA2, 0x93,				// LDX #$93
		0xBD, 0xA9, 0xFF		// LDA $FFA9,X
	};
	W65Fixture f( code, sizeof( code ) );
	f.run( 4 );

	CHECK_EQ( f.cpu.m_DBR, 0x7C );

	s_Mem[ 0x7D003C ] = 0x5A;
	s_Mem[ 0x7C003C ] = 0xA5;
	f.bus.clearLog();
	f.cpu.step();

	CHECK_EQ( f.cpu.getA(), 0x5A );
	CHECK( f.bus.readAddress( 0x7D003C ) );
}

TEST( w65c816_long_indexed_is_a_24bit_add )
{
	// X=$000A, m=0, LDA $12FFFE,X -> low byte from $130008, high from $130009.
	const u8 code[] = {
		GO_NATIVE, WIDE_ALL,
		0xA2, 0x0A, 0x00,			// LDX #$000A
		0xBF, 0xFE, 0xFF, 0x12		// LDA $12FFFE,X
	};
	W65Fixture f( code, sizeof( code ) );
	f.run( 4 );

	s_Mem[ 0x130008 ] = 0x34;
	s_Mem[ 0x130009 ] = 0x12;
	f.bus.clearLog();
	f.cpu.step();

	CHECK_EQ( f.cpu.m_C, 0x1234 );
	CHECK( f.bus.readAddress( 0x130008 ) );
	CHECK( f.bus.readAddress( 0x130009 ) );
}

TEST( w65c816_program_counter_wraps_inside_its_bank )
{
	// An instruction at the very top of a bank is followed by the one at
	// $xx0000, not by the next bank. PBR does not increment.
	const u8 code[] = { 0xEA };
	W65Fixture f( code, sizeof( code ), 0x12FFFF );

	f.cpu.m_PBR = 0x12;
	f.cpu.m_PC  = 0xFFFF;
	s_Mem[ 0x12FFFF ] = 0xE8;		// INX
	s_Mem[ 0x120000 ] = 0xE8;		// INX

	f.cpu.step();
	CHECK_EQ( f.cpu.m_PBR, 0x12 );
	CHECK_EQ( f.cpu.m_PC, 0x0000 );
	CHECK_EQ( f.cpu.m_X, 1 );
}

// ---------------------------------------------------------------------------
// The stack, and the old/new split
// ---------------------------------------------------------------------------

TEST( w65c816_native_stack_is_16bit_and_wraps_in_bank_zero )
{
	// Native, m=0, PHA with S=$0001: writes AH at $000001, AL at $000000, and
	// leaves S=$FFFF. 0 of 40000 measured native stack accesses left bank 0.
	const u8 code[] = {
		GO_NATIVE, WIDE_ALL,
		0xA9, 0x01, 0x00,		// LDA #$0001
		0x1B,					// TCS
		0xA9, 0x34, 0x12,		// LDA #$1234
		0x48					// PHA
	};
	W65Fixture f( code, sizeof( code ) );
	f.run( 6 );
	CHECK_EQ( f.cpu.m_S, 0x0001 );

	f.bus.clearLog();
	f.cpu.step();

	u32 addr = 0; u8 value = 0;
	CHECK_EQ( f.bus.writeCount(), 2 );
	CHECK( f.bus.nthWrite( 0, addr, value ) );
	CHECK_EQ( addr, 0x000001 );		// high byte first
	CHECK_EQ( value, 0x12 );
	CHECK( f.bus.nthWrite( 1, addr, value ) );
	CHECK_EQ( addr, 0x000000 );
	CHECK_EQ( value, 0x34 );
	CHECK_EQ( f.cpu.m_S, 0xFFFF );
}

TEST( w65c816_emulation_old_stack_wraps_inside_page_one )
{
	// JSR abs with S=$0100: writes $000100 then $0001FF -- it wraps INSIDE the
	// page. This is the "old" class, everything a 65C02 had.
	const u8 code[] = {
		0xA2, 0x00,				// LDX #$00
		0x9A,					// TXS      S = $0100
		0x20, 0x00, 0x30		// JSR $3000
	};
	W65Fixture f( code, sizeof( code ) );
	f.run( 2 );
	CHECK_EQ( f.cpu.m_S, 0x0100 );

	f.bus.clearLog();
	f.cpu.step();

	u32 addr = 0; u8 value = 0;
	CHECK_EQ( f.bus.writeCount(), 2 );
	CHECK( f.bus.nthWrite( 0, addr, value ) );
	CHECK_EQ( addr, 0x000100 );
	CHECK( f.bus.nthWrite( 1, addr, value ) );
	CHECK_EQ( addr, 0x0001FF );		// wrapped, NOT $0000FF
	CHECK_EQ( f.cpu.m_S, 0x01FE );
}

TEST( w65c816_emulation_new_stack_runs_off_the_bottom_of_page_one )
{
	// PEA with S=$0100: writes $000100 then $0000FF -- it does NOT wrap. PEA is
	// on the datasheet's "new" list along with JSL, JSR (a,X), PEI, PER, PHD,
	// PLD and RTL. Note the final S is back inside page 1 either way, which is
	// what makes this so easy to get wrong.
	const u8 code[] = {
		0xA2, 0x00,				// LDX #$00
		0x9A,					// TXS      S = $0100
		0xF4, 0x34, 0x12		// PEA #$1234
	};
	W65Fixture f( code, sizeof( code ) );
	f.run( 2 );
	CHECK_EQ( f.cpu.m_S, 0x0100 );

	f.bus.clearLog();
	f.cpu.step();

	u32 addr = 0; u8 value = 0;
	CHECK_EQ( f.bus.writeCount(), 2 );
	CHECK( f.bus.nthWrite( 0, addr, value ) );
	CHECK_EQ( addr, 0x000100 );
	CHECK_EQ( value, 0x12 );
	CHECK( f.bus.nthWrite( 1, addr, value ) );
	CHECK_EQ( addr, 0x0000FF );		// off the bottom of the page
	CHECK_EQ( value, 0x34 );
	CHECK_EQ( f.cpu.m_S, 0x01FE );	// but S still lands inside page 1
}

TEST( w65c816_emulation_jsl_pushes_three_bytes_off_the_page )
{
	// JSL with S=$0100: $000100, $0000FF, $0000FE, leaving S=$01FD.
	const u8 code[] = {
		0xA2, 0x00,					// LDX #$00
		0x9A,						// TXS
		0x22, 0x00, 0x40, 0x05		// JSL $054000
	};
	W65Fixture f( code, sizeof( code ) );
	f.run( 2 );

	f.bus.clearLog();
	f.cpu.step();

	u32 addr = 0; u8 value = 0;
	CHECK_EQ( f.bus.writeCount(), 3 );
	CHECK( f.bus.nthWrite( 0, addr, value ) ); CHECK_EQ( addr, 0x000100 );
	CHECK( f.bus.nthWrite( 1, addr, value ) ); CHECK_EQ( addr, 0x0000FF );
	CHECK( f.bus.nthWrite( 2, addr, value ) ); CHECK_EQ( addr, 0x0000FE );
	CHECK_EQ( f.cpu.m_S, 0x01FD );
	CHECK_EQ( f.cpu.m_PBR, 0x05 );
	CHECK_EQ( f.cpu.m_PC, 0x4000 );
}

TEST( w65c816_jsl_rtl_roundtrip_across_banks )
{
	const u8 code[] = { 0x22, 0x00, 0x40, 0x05, 0xE8 };		// JSL $054000 : INX
	W65Fixture f( code, sizeof( code ) );

	s_Mem[ 0x054000 ] = 0x6B;		// RTL

	f.cpu.step();
	CHECK_EQ( f.cpu.m_PBR, 0x05 );
	CHECK_EQ( f.cpu.m_PC, 0x4000 );

	f.cpu.step();
	CHECK_EQ( f.cpu.m_PBR, 0x00 );
	CHECK_EQ( f.cpu.m_PC, 0x0204 );	// the instruction after the JSL

	f.cpu.step();
	CHECK_EQ( f.cpu.m_X, 1 );
}

TEST( w65c816_stack_relative_is_never_confined_to_page_one )
{
	// d,S is a "new" mode: with S=$0180 and an offset of $F0, the address is
	// $000270, well outside page 1.
	const u8 code[] = {
		0xA2, 0x80,				// LDX #$80
		0x9A,					// TXS      S = $0180
		0xA3, 0xF0				// LDA $F0,S
	};
	W65Fixture f( code, sizeof( code ) );
	f.run( 2 );

	s_Mem[ 0x000270 ] = 0x5A;
	f.bus.clearLog();
	f.cpu.step();

	CHECK_EQ( f.cpu.getA(), 0x5A );
	CHECK( f.bus.readAddress( 0x000270 ) );
}

// ---------------------------------------------------------------------------
// Read-modify-write
// ---------------------------------------------------------------------------

TEST( w65c816_emulation_rmw_emits_the_dummy_write )
{
	// The behaviour a C64 raster handler depends on. INC $D019 must write the
	// ORIGINAL byte first: bit 0 of $81 is set and clears the VIC-II latch,
	// while bit 0 of the incremented $82 is not.
	const u8 code[] = { 0xEE, 0x19, 0xD0 };		// INC $D019
	W65Fixture f( code, sizeof( code ) );

	s_Mem[ 0x00D019 ] = 0x81;
	f.cpu.step();

	u32 addr = 0; u8 value = 0;
	CHECK_EQ( f.bus.writeCount(), 2 );
	CHECK( f.bus.nthWrite( 0, addr, value ) );
	CHECK_EQ( addr, 0x00D019 );
	CHECK_EQ( value, 0x81 );		// the original, which acknowledges
	CHECK( f.bus.nthWrite( 1, addr, value ) );
	CHECK_EQ( value, 0x82 );
}

TEST( w65c816_precise_vic_sta_settles_before_final_bus_cycle_once )
{
	const u8 code[] = { 0x8D, 0x11, 0xD0 };		// STA $D011
	W65Fixture f( code, sizeof( code ) );
	f.cpu.setA( 0x1B );
	f.bus.m_PreciseVICCycles = true;
	f.cpu.step();

	u64 at = 0;
	CHECK( f.bus.nthAccessAt( 0x00D011, true, 0, at ) );
	CHECK_EQ( at, 3u );			// opcode + low + high precede the write
	CHECK_EQ( f.bus.m_Ticks, 4u );	// final access cycle paid exactly once
	CHECK_EQ( f.bus.m_TickLogCount, 2u );
	CHECK_EQ( f.bus.m_TickLog[ 0 ], 3u );
	CHECK_EQ( f.bus.m_TickLog[ 1 ], 1u );
}

TEST( w65c816_precise_vic_rmw_places_read_and_both_writes_on_distinct_cycles )
{
	const u8 code[] = { 0xCE, 0x11, 0xD0 };		// DEC $D011
	W65Fixture f( code, sizeof( code ) );
	s_Mem[ 0x00D011 ] = 0x1B;
	f.bus.m_PreciseVICCycles = true;
	f.cpu.step();

	u64 at = 0;
	CHECK( f.bus.nthAccessAt( 0x00D011, false, 0, at ) );
	CHECK_EQ( at, 3u );			// read is bus cycle 4
	// The NMOS dummy write (old value back, bus cycle 5) is NOT driven to a
	// precise VIC target: on the physical bus its slot is occupied by the
	// read->write turnaround idle, and driving it as well would displace the
	// semantic new-value edge one cycle late. Register state is identical.
	CHECK_EQ( f.bus.writeCount(), 1u );
	CHECK( f.bus.nthAccessAt( 0x00D011, true, 0, at ) );
	CHECK_EQ( at, 5u );			// write-new keeps its true cycle-6 placement
	CHECK_EQ( f.bus.m_Ticks, 6u );
	CHECK_EQ( f.bus.m_TickLog[ 0 ], 3u );
}

TEST( w65c816_precise_vic_d019_rmw_keeps_the_acknowledge_write )
{
	// $D019's old-value write IS the VIC interrupt acknowledge -- INC/LSR
	// $D019 clears the latch through it -- so the dummy suppression must
	// exempt it even though it sits inside the precise VIC page.
	const u8 code[] = { 0xCE, 0x19, 0xD0 };		// DEC $D019
	W65Fixture f( code, sizeof( code ) );
	s_Mem[ 0x00D019 ] = 0x81;
	f.bus.m_PreciseVICCycles = true;
	f.cpu.step();

	CHECK_EQ( f.bus.writeCount(), 2u );
	u64 at = 0;
	CHECK( f.bus.nthAccessAt( 0x00D019, true, 0, at ) );	// acknowledge
	CHECK( f.bus.nthAccessAt( 0x00D019, true, 1, at ) );	// new value
}

TEST( w65c816_precise_vic_store_with_turnaround_enters_one_cycle_early )
{
	// With a read->write turnaround pending, the bus asks for lag 2: the
	// settle before the store retires one cycle FEWER, because the write
	// primitive will spend that cycle idling the bus before it drives. The
	// instruction still pays its full four cycles overall.
	const u8 code[] = { 0x8D, 0x11, 0xD0 };		// STA $D011
	W65Fixture f( code, sizeof( code ) );
	f.cpu.setA( 0x1B );
	f.bus.m_PreciseVICCycles = true;
	f.bus.m_TurnaroundLag = true;
	f.cpu.step();

	u64 at = 99;
	CHECK( f.bus.nthAccessAt( 0x00D011, true, 0, at ) );
	CHECK_EQ( at, 2u );			// entry after TWO retired cycles, not three
	CHECK_EQ( f.bus.m_Ticks, 4u );
	CHECK_EQ( f.bus.m_TickLogCount, 2u );
	CHECK_EQ( f.bus.m_TickLog[ 0 ], 2u );
	CHECK_EQ( f.bus.m_TickLog[ 1 ], 2u );
}

TEST( w65c816_precise_aim_never_advances_the_ledger_past_the_instruction )
{
	// VSP_AIM_* is a PHYSICAL phase trim. Through ICpuBus it is tickPhaseTrim,
	// which this bus ignores -- so from here the aim must be INVISIBLE: DEC
	// $D011 / INC $D011 tick the same six and six cycles at every aim, in the
	// same three settles each, and the ticked total never leads cpu.cycles().
	// Before the fix the aim was added to the LOGICAL settle point: aim 6
	// ticked the DEC through start+10, the INC's cycle-4 pre-read settle was
	// skipped and the INC's write settled through ITS start+10 (host-measured
	// lead = max( 0, aim - 2 )); a negative aim settled the write at the
	// read's own point. Either way the ledger stopped being the instruction.
	for ( int aim = -6; aim <= 6; aim++ )
	{
		const u8 code[] = { 0xCE, 0x11, 0xD0, 0xEE, 0x11, 0xD0 };	// DEC / INC $D011
		W65Fixture f( code, sizeof( code ) );
		s_Mem[ 0x00D011 ] = 0x17;
		f.bus.m_PreciseVICCycles = true;
		f.bus.m_TurnaroundLag = true;
		f.cpu.setPreciseAim( 0, aim );

		f.cpu.step();						// DEC
		CHECK_EQ( f.bus.m_Ticks, f.cpu.cycles() );		// ledger == instruction end
		CHECK_EQ( f.bus.m_TickLogCount, 3u );			// read +3, write +4, epilogue +6
		CHECK_EQ( f.bus.m_TickLog[ 0 ], 3u );
		CHECK_EQ( f.bus.m_TickLog[ 1 ], 1u );
		CHECK_EQ( f.bus.m_TickLog[ 2 ], 2u );

		f.cpu.step();						// INC
		CHECK_EQ( f.bus.m_Ticks, f.cpu.cycles() );
		CHECK_EQ( f.bus.m_TickLogCount, 6u );
		CHECK_EQ( f.bus.m_TickLog[ 3 ], 3u );			// the pre-read settle RAN
		CHECK_EQ( f.bus.m_TickLog[ 4 ], 1u );
		CHECK_EQ( f.bus.m_TickLog[ 5 ], 2u );
		u64 at = 99;
		CHECK( f.bus.nthAccessAt( 0x00D011, false, 1, at ) );
		CHECK_EQ( at, 9u );					// INC's read at ITS cycle 4
		CHECK( f.bus.nthAccessAt( 0x00D011, true, 1, at ) );
		CHECK_EQ( at, 10u );					// INC's write entered at +4 (lag 2)
	}
}

TEST( w65c816_non_vic_store_keeps_end_of_instruction_tick )
{
	const u8 code[] = { 0x8D, 0x00, 0x04 };		// STA $0400
	W65Fixture f( code, sizeof( code ) );
	f.bus.m_PreciseVICCycles = true;
	f.cpu.step();

	u64 at = 99;
	CHECK( f.bus.nthAccessAt( 0x000400, true, 0, at ) );
	CHECK_EQ( at, 0u );
	CHECK_EQ( f.bus.m_Ticks, 4u );
	CHECK_EQ( f.bus.m_TickLogCount, 1u );
	CHECK_EQ( f.bus.m_TickLog[ 0 ], 4u );
}

TEST( w65c816_precise_vic_read_settles_before_the_data_cycle )
{
	// The READS are as timing-critical as the stores: a stabilised raster
	// handler derives "now" from LDA/CMP/BIT $D012, and if that read's real
	// placement is end-of-instruction the guest's own synchronisation is
	// poisoned before any store happens. Same shape as STA: three cycles
	// retired before the access, the epilogue pays the fourth.
	const u8 code[] = { 0xAD, 0x11, 0xD0 };		// LDA $D011
	W65Fixture f( code, sizeof( code ) );
	s_Mem[ 0x00D011 ] = 0x1B;
	f.bus.m_PreciseVICCycles = true;
	f.cpu.step();

	u64 at = 99;
	CHECK( f.bus.nthAccessAt( 0x00D011, false, 0, at ) );
	CHECK_EQ( at, 3u );
	CHECK_EQ( f.bus.m_Ticks, 4u );
	CHECK_EQ( f.bus.m_TickLogCount, 2u );
	CHECK_EQ( f.bus.m_TickLog[ 0 ], 3u );
	CHECK_EQ( f.bus.m_TickLog[ 1 ], 1u );
}

TEST( w65c816_precise_vic_compare_settles_before_the_data_cycle )
{
	// CMP $D012 -- the classic last step of a double-IRQ stabiliser.
	const u8 code[] = { 0xCD, 0x12, 0xD0 };		// CMP $D012
	W65Fixture f( code, sizeof( code ) );
	s_Mem[ 0x00D012 ] = 0x36;
	f.bus.m_PreciseVICCycles = true;
	f.cpu.setA( 0x36 );
	f.cpu.step();

	u64 at = 99;
	CHECK( f.bus.nthAccessAt( 0x00D012, false, 0, at ) );
	CHECK_EQ( at, 3u );
	CHECK_EQ( f.bus.m_Ticks, 4u );
}

TEST( w65c816_precise_vic_indexed_form_stays_end_of_instruction )
{
	// Indexed absolute can carry internal cycles the access counter cannot
	// see (crossing reads, all indexed stores and RMWs), so the family must
	// NOT claim the precise timeline: a wrong claim would place an access a
	// cycle early, which for VSP is worse than the coarse timing it replaces.
	const u8 code[] = { 0xBD, 0x10, 0xD0 };		// LDA $D010,X
	W65Fixture f( code, sizeof( code ) );
	s_Mem[ 0x00D011 ] = 0x1B;
	f.bus.m_PreciseVICCycles = true;
	f.cpu.m_X = 0x01;
	f.cpu.step();

	u64 at = 99;
	CHECK( f.bus.nthAccessAt( 0x00D011, false, 0, at ) );
	CHECK_EQ( at, 0u );			// end-of-instruction: nothing retired early
	CHECK_EQ( f.bus.m_TickLogCount, 1u );
}

TEST( w65c816_native_rmw_has_no_dummy_write )
{
	// In native mode the chip runs an internal cycle instead. One write.
	const u8 code[] = { GO_NATIVE, 0xEE, 0x19, 0xD0 };
	W65Fixture f( code, sizeof( code ) );
	f.run( 2 );

	s_Mem[ 0x00D019 ] = 0x81;
	f.bus.clearLog();
	f.cpu.step();

	CHECK_EQ( f.bus.writeCount(), 1 );

	u32 addr = 0; u8 value = 0;
	CHECK( f.bus.nthWrite( 0, addr, value ) );
	CHECK_EQ( value, 0x82 );
}

TEST( w65c816_native_16bit_rmw_writes_the_high_byte_first )
{
	// Reads run low->high, writes run high->low. Only observable against I/O,
	// but that is exactly where it matters. 4971/4971 measured.
	const u8 code[] = { GO_NATIVE, WIDE_ALL, 0xEE, 0x00, 0x40 };	// INC $4000
	W65Fixture f( code, sizeof( code ) );
	f.run( 3 );

	s_Mem[ 0x004000 ] = 0xFF;
	s_Mem[ 0x004001 ] = 0x00;
	f.bus.clearLog();
	f.cpu.step();

	u32 addr = 0; u8 value = 0;
	CHECK_EQ( f.bus.writeCount(), 2 );
	CHECK( f.bus.nthWrite( 0, addr, value ) );
	CHECK_EQ( addr, 0x004001 );		// high byte first
	CHECK_EQ( value, 0x01 );
	CHECK( f.bus.nthWrite( 1, addr, value ) );
	CHECK_EQ( addr, 0x004000 );
	CHECK_EQ( value, 0x00 );
}

// ---------------------------------------------------------------------------
// Block moves
// ---------------------------------------------------------------------------

TEST( w65c816_mvn_operand_order_is_destination_then_source )
{
	// Object code $54 dd ss. The assembler mnemonic reads source-first, which
	// is the reverse -- so decoding by mnemonic order copies the wrong way.
	//
	// Move 4 bytes from bank $6D to bank $3D.
	const u8 code[] = {
		GO_NATIVE, WIDE_ALL,
		0xA2, 0x00, 0x10,		// LDX #$1000   source offset
		0xA0, 0x00, 0x20,		// LDY #$2000   destination offset
		0xA9, 0x03, 0x00,		// LDA #$0003   count-1, so four bytes
		0x54, 0x3D, 0x6D		// MVN  dd=$3D ss=$6D
	};
	W65Fixture f( code, sizeof( code ) );
	f.run( 6 );

	for ( int i = 0; i < 4; i++ ) s_Mem[ 0x6D1000 + i ] = (u8)( 0xA0 + i );

	// Four bytes means four executions -- the PC stays parked on the opcode.
	const u16 opcodePC = f.cpu.m_PC;
	for ( int i = 0; i < 3; i++ )
	{
		f.cpu.step();
		CHECK_EQ( f.cpu.m_PC, opcodePC );	// still parked: interruptible
	}
	f.cpu.step();
	CHECK_EQ( f.cpu.m_PC, opcodePC + 3 );	// and only now does it advance

	for ( int i = 0; i < 4; i++ )
		CHECK_EQ( s_Mem[ 0x3D2000 + i ], (u8)( 0xA0 + i ) );

	CHECK_EQ( f.cpu.m_DBR, 0x3D );		// DBR is left at the DESTINATION bank
	CHECK_EQ( f.cpu.m_C, 0xFFFF );
	CHECK_EQ( f.cpu.m_X, 0x1004 );		// one past the end
	CHECK_EQ( f.cpu.m_Y, 0x2004 );
}

TEST( w65c816_mvp_decrements )
{
	// $44 decrements, despite WDC calling it "Block Move Positive". Copy four
	// bytes ending at $6D1003 down to a block ending at $3D2003.
	const u8 code[] = {
		GO_NATIVE, WIDE_ALL,
		0xA2, 0x03, 0x10,		// LDX #$1003
		0xA0, 0x03, 0x20,		// LDY #$2003
		0xA9, 0x03, 0x00,		// LDA #$0003
		0x44, 0x3D, 0x6D		// MVP
	};
	W65Fixture f( code, sizeof( code ) );
	f.run( 6 );

	for ( int i = 0; i < 4; i++ ) s_Mem[ 0x6D1000 + i ] = (u8)( 0xA0 + i );

	for ( int i = 0; i < 4; i++ ) f.cpu.step();

	for ( int i = 0; i < 4; i++ )
		CHECK_EQ( s_Mem[ 0x3D2000 + i ], (u8)( 0xA0 + i ) );

	CHECK_EQ( f.cpu.m_X, 0x0FFF );		// one before the start
	CHECK_EQ( f.cpu.m_Y, 0x1FFF );
}

TEST( w65c816_mvn_moves_one_byte_when_c_is_zero )
{
	// C is the count MINUS ONE, so C=0 moves exactly one byte.
	const u8 code[] = {
		GO_NATIVE, WIDE_ALL,
		0xA2, 0x00, 0x10,
		0xA0, 0x00, 0x20,
		0xA9, 0x00, 0x00,		// LDA #$0000
		0x54, 0x3D, 0x6D
	};
	W65Fixture f( code, sizeof( code ) );
	f.run( 6 );

	s_Mem[ 0x6D1000 ] = 0x5A;
	s_Mem[ 0x6D1001 ] = 0xA5;

	const u16 opcodePC = f.cpu.m_PC;
	f.cpu.step();

	CHECK_EQ( f.cpu.m_PC, opcodePC + 3 );	// done after one byte
	CHECK_EQ( s_Mem[ 0x3D2000 ], 0x5A );
	CHECK_EQ( s_Mem[ 0x3D2001 ], 0x00 );
	CHECK_EQ( f.cpu.m_C, 0xFFFF );
}

// ---------------------------------------------------------------------------
// Interrupts
// ---------------------------------------------------------------------------

TEST( w65c816_native_interrupt_pushes_four_bytes_with_the_program_bank )
{
	const u8 code[] = { GO_NATIVE, 0x00, 0x00 };	// CLC XCE BRK
	W65Fixture f( code, sizeof( code ) );

	s_Mem[ 0xFFE6 ] = 0x00;		// native BRK vector -> $3000
	s_Mem[ 0xFFE7 ] = 0x30;

	f.run( 2 );
	f.cpu.m_PBR = 0x00;
	const u16 sBefore = f.cpu.m_S;
	f.bus.clearLog();
	f.cpu.step();

	CHECK_EQ( f.cpu.m_PC, 0x3000 );
	CHECK_EQ( f.cpu.m_PBR, 0x00 );
	CHECK_EQ( f.bus.writeCount(), 4 );		// PBR, PCH, PCL, P
	CHECK_EQ( sBefore - f.cpu.m_S, 4 );		// four bytes, not three

	// Push order: program bank first.
	u32 addr = 0; u8 value = 0;
	CHECK( f.bus.nthWrite( 0, addr, value ) );
	CHECK_EQ( addr, ( 0x000000 | sBefore ) );
	CHECK_EQ( value, 0x00 );				// the PBR
}

TEST( w65c816_native_brk_pushes_x_flag_not_a_break_bit )
{
	// In native mode bit 4 of the pushed P is the X flag, verbatim. There is no
	// B bit at all; BRK is distinguished from IRQ only by its vector, so a
	// native handler must not test bit 4.
	const u8 code[] = {
		GO_NATIVE,
		0xC2, 0x10,				// REP #$10   x = 0
		0x00, 0x00				// BRK
	};
	W65Fixture f( code, sizeof( code ) );

	s_Mem[ 0xFFE6 ] = 0x00;
	s_Mem[ 0xFFE7 ] = 0x30;

	f.run( 3 );
	const u16 sBefore = f.cpu.m_S;
	f.cpu.step();

	// The P byte is the last of the four pushed, so it sits at S+1.
	const u8 pushed = s_Mem[ ( sBefore - 3 ) & 0xFFFF ];
	CHECK( ( pushed & W65_X ) == 0 );		// x was 0 and is pushed as 0
}

TEST( w65c816_emulation_brk_pushes_the_break_bit )
{
	const u8 code[] = { 0x00, 0x00 };		// BRK
	W65Fixture f( code, sizeof( code ) );

	s_Mem[ 0xFFFE ] = 0x00;
	s_Mem[ 0xFFFF ] = 0x30;

	const u16 sBefore = f.cpu.m_S;
	f.cpu.step();

	CHECK_EQ( f.cpu.m_PC, 0x3000 );
	CHECK_EQ( sBefore - f.cpu.m_S, 3 );		// three bytes in emulation mode

	const u8 pushed = s_Mem[ ( sBefore - 2 ) & 0xFFFF ];
	CHECK( ( pushed & W65_B ) != 0 );

	// And the pushed PC is the address after the signature byte.
	const u16 pushedPC = (u16)( s_Mem[ ( sBefore - 1 ) & 0xFFFF ]
	                  | ( s_Mem[ sBefore & 0xFFFF ] << 8 ) );
	CHECK_EQ( pushedPC, 0x0202 );
}

TEST( w65c816_wai_resumes_without_the_handler_when_irq_is_masked )
{
	// The second exit, and the entire point of WAI: with I=1 and IRQ asserted,
	// execution continues at the instruction AFTER the WAI without going near
	// the handler.
	const u8 code[] = { 0x78, 0xCB, 0xE8 };		// SEI : WAI : INX
	W65Fixture f( code, sizeof( code ) );

	f.cpu.step();				// SEI
	f.cpu.step();				// WAI -- parks

	f.cpu.step();				// no IRQ yet: burns a cycle
	CHECK_EQ( f.cpu.m_X, 0 );

	f.bus.m_IRQ = true;
	f.cpu.step();				// wakes and runs the INX
	CHECK_EQ( f.cpu.m_X, 1 );
	CHECK_EQ( f.cpu.m_PC, 0x0203 );
}

// K543: measured on the real SuperCPU with Tools/hwprobe/cliprobe.prg
// (T1 02 20 / T2 02 24 / T3 02 20). With IRQ already low under I=1, the
// instruction after a CLI or PLP still runs before the interrupt is taken,
// and CLI/SEI takes it after the SEI with I=1 on the stack.
TEST( w65c816_cli_delays_a_pending_irq_by_one_instruction )
{
	const u8 code[] = { 0x58, 0xE8, 0xE8 };		// CLI : INX : INX
	W65Fixture f( code, sizeof( code ) );
	s_Mem[ 0xFFFE ] = 0x00;
	s_Mem[ 0xFFFF ] = 0xE0;
	f.bus.m_IRQ = true;

	f.cpu.step();				// CLI
	f.cpu.step();				// the first INX still runs
	CHECK_EQ( f.cpu.m_X, 1 );
	CHECK_EQ( f.cpu.m_PC, 0x0202 );
	f.cpu.step();				// now the IRQ
	CHECK_EQ( f.cpu.m_PC, 0xE000 );
	CHECK_EQ( s_Mem[ 0x0100 | ( ( f.cpu.m_S + 2 ) & 0xFF ) ], 0x02 );	// stacked return = label + 2
}

TEST( w65c816_cli_sei_takes_the_irq_after_the_sei )
{
	const u8 code[] = { 0x58, 0x78, 0xEA };		// CLI : SEI : NOP
	W65Fixture f( code, sizeof( code ) );
	s_Mem[ 0xFFFE ] = 0x00;
	s_Mem[ 0xFFFF ] = 0xE0;
	f.bus.m_IRQ = true;

	f.cpu.step();				// CLI
	f.cpu.step();				// SEI runs
	CHECK_EQ( f.cpu.m_PC, 0x0202 );
	f.cpu.step();				// IRQ taken although I is set
	CHECK_EQ( f.cpu.m_PC, 0xE000 );
	CHECK_EQ( s_Mem[ 0x0100 | ( ( f.cpu.m_S + 2 ) & 0xFF ) ], 0x02 );
	CHECK( ( s_Mem[ 0x0100 | ( ( f.cpu.m_S + 1 ) & 0xFF ) ] & 0x04 ) != 0 );	// stacked P has I set
}

TEST( w65c816_plp_delays_a_pending_irq_by_one_instruction )
{
	const u8 code[] = { 0xA9, 0x20, 0x48, 0x28, 0xE8, 0xE8 };	// LDA #$20 : PHA : PLP : INX : INX
	W65Fixture f( code, sizeof( code ) );
	s_Mem[ 0xFFFE ] = 0x00;
	s_Mem[ 0xFFFF ] = 0xE0;
	f.bus.m_IRQ = true;

	f.cpu.step(); f.cpu.step();
	f.cpu.step();				// PLP clears I
	f.cpu.step();				// the first INX still runs
	CHECK_EQ( f.cpu.m_X, 1 );
	f.cpu.step();
	CHECK_EQ( f.cpu.m_PC, 0xE000 );
	CHECK_EQ( s_Mem[ 0x0100 | ( ( f.cpu.m_S + 2 ) & 0xFF ) ], 0x05 );
}

TEST( w65c816_stp_stops_until_reset )
{
	const u8 code[] = { 0xDB, 0xE8 };		// STP : INX
	W65Fixture f( code, sizeof( code ) );

	f.cpu.step();
	CHECK( f.cpu.m_Stopped );

	// Neither IRQ nor NMI restarts it, and the bus keeps ticking so the C64
	// around us carries on.
	f.bus.m_IRQ = true;
	f.bus.m_NMI = true;
	const u64 ticksBefore = f.bus.m_Ticks;
	for ( int i = 0; i < 10; i++ ) f.cpu.step();
	CHECK_EQ( f.cpu.m_X, 0 );
	CHECK( f.bus.m_Ticks > ticksBefore );

	f.cpu.reset();
	CHECK( !f.cpu.m_Stopped );
}

// ---------------------------------------------------------------------------
// Odds and ends that are easy to get wrong
// ---------------------------------------------------------------------------

TEST( w65c816_transfer_group_flag_behaviour )
{
	// TCS sets NO flags. TSC, TCD and TDC set N and Z from all 16 bits, even in
	// emulation mode. This group is the most commonly mis-implemented on the
	// chip.
	const u8 code[] = {
		0xA9, 0x00,		// LDA #$00     A = 0
		0x1B,			// TCS          must not set Z
		0x3B,			// TSC          C = $01xx, so Z clear and N clear
		0xEB			// XBA          B should now hold $01
	};
	W65Fixture f( code, sizeof( code ) );

	f.run( 2 );

	// LDA #$00 set Z, and TCS sets no flags at all -- so Z must still be set.
	// A TCS that "helpfully" updated the flags would clear it, since S is now
	// $0100 rather than zero.
	CHECK( ( f.cpu.m_P & W65_Z ) != 0 );
	CHECK_EQ( f.cpu.m_S, 0x0100 );

	f.cpu.step();							// TSC
	CHECK_EQ( f.cpu.m_C, 0x0100 );
	CHECK( ( f.cpu.m_P & W65_Z ) == 0 );	// $0100 is not zero, over 16 bits
	CHECK( ( f.cpu.m_P & W65_N ) == 0 );

	f.cpu.step();							// XBA
	CHECK_EQ( f.cpu.getA(), 0x01 );			// B held $01 and is now A
	CHECK( ( f.cpu.m_P & W65_Z ) == 0 );
}

TEST( w65c816_xba_sets_flags_from_the_new_low_byte )
{
	// XBA ignores M, X and E entirely, and its flags always describe the new
	// 8-bit low byte -- even with a 16-bit accumulator.
	const u8 code[] = {
		GO_NATIVE, WIDE_ALL,
		0xA9, 0x80, 0x00,		// LDA #$0080   B=$00, A=$80
		0xEB					// XBA          -> B=$80, A=$00
	};
	W65Fixture f( code, sizeof( code ) );
	f.run( 5 );

	CHECK_EQ( f.cpu.m_C, 0x8000 );
	CHECK( ( f.cpu.m_P & W65_Z ) != 0 );	// from the new low byte, $00
	CHECK( ( f.cpu.m_P & W65_N ) == 0 );	// NOT from bit 15
}

TEST( w65c816_bit_immediate_only_sets_zero )
{
	// BIT #imm is the odd one out: N and V are left alone.
	const u8 code[] = {
		0xA9, 0x0F,		// LDA #$0F
		0x89, 0xC0,		// BIT #$C0     top bits set, but immediate
		0x24, 0x10		// BIT $10      same operand from memory
	};
	W65Fixture f( code, sizeof( code ) );
	s_Mem[ 0x000010 ] = 0xC0;

	f.run( 2 );
	CHECK( ( f.cpu.m_P & W65_Z ) != 0 );	// $0F & $C0 == 0
	CHECK( ( f.cpu.m_P & W65_N ) == 0 );	// untouched
	CHECK( ( f.cpu.m_P & W65_V ) == 0 );	// untouched

	f.cpu.step();
	CHECK( ( f.cpu.m_P & W65_N ) != 0 );	// now copied from the operand
	CHECK( ( f.cpu.m_P & W65_V ) != 0 );
}

TEST( w65c816_jmp_indirect_x_takes_its_pointer_from_the_program_bank )
{
	// JMP (a) reads its pointer from bank 0; JMP (a,X) reads its from PBR. The
	// two sit next to each other in the opcode map and go opposite ways.
	const u8 code[] = { 0xA2, 0x02, 0x7C, 0x00, 0x30 };	// LDX #$02 : JMP ($3000,X)
	W65Fixture f( code, sizeof( code ), 0x050200 );

	f.cpu.m_PBR = 0x05;
	f.cpu.m_PC  = 0x0200;

	s_Mem[ 0x053002 ] = 0x00;		// pointer in bank 5, where PBR points
	s_Mem[ 0x053003 ] = 0x40;
	s_Mem[ 0x003002 ] = 0xEE;		// a decoy in bank 0
	s_Mem[ 0x003003 ] = 0xEE;

	f.run( 2 );
	CHECK_EQ( f.cpu.m_PC, 0x4000 );
	CHECK_EQ( f.cpu.m_PBR, 0x05 );	// JMP (a,X) does not change the bank
}

TEST( w65c816_16bit_decimal_subtract )
{
	// Bruce Clark's worked example: A=$0001, m=0, d=1, c=1, SBC #$2003 gives
	// A=$7998 with n=0, z=0, c=0. Four-digit BCD, and the carry reports the
	// result leaving the range 0..9999.
	const u8 code[] = {
		GO_NATIVE, WIDE_ALL,
		0xF8,					// SED
		0x38,					// SEC
		0xA9, 0x01, 0x00,		// LDA #$0001
		0xE9, 0x03, 0x20		// SBC #$2003
	};
	W65Fixture f( code, sizeof( code ) );
	f.run( 7 );

	CHECK_EQ( f.cpu.m_C, 0x7998 );
	CHECK( ( f.cpu.m_P & W65_N ) == 0 );
	CHECK( ( f.cpu.m_P & W65_Z ) == 0 );
	CHECK( ( f.cpu.m_P & W65_C ) == 0 );
}

TEST( w65c816_16bit_decimal_add )
{
	// $9999 + $0001 in four-digit BCD wraps to $0000 with carry out.
	const u8 code[] = {
		GO_NATIVE, WIDE_ALL,
		0xF8, 0x18,				// SED CLC
		0xA9, 0x99, 0x99,		// LDA #$9999
		0x69, 0x01, 0x00		// ADC #$0001
	};
	W65Fixture f( code, sizeof( code ) );
	f.run( 7 );

	CHECK_EQ( f.cpu.m_C, 0x0000 );
	CHECK( ( f.cpu.m_P & W65_C ) != 0 );
	CHECK( ( f.cpu.m_P & W65_Z ) != 0 );
	CHECK( ( f.cpu.m_P & W65_N ) == 0 );
}

TEST( w65c816_wdm_is_two_bytes )
{
	// Treating $42 as one byte desynchronises the instruction stream.
	const u8 code[] = { 0x42, 0xFF, 0xE8 };		// WDM $FF : INX
	W65Fixture f( code, sizeof( code ) );

	f.cpu.step();
	CHECK_EQ( f.cpu.m_PC, 0x0202 );

	f.cpu.step();
	CHECK_EQ( f.cpu.m_X, 1 );
}

TEST( w65c816_immediate_width_follows_m_and_x )
{
	// After REP #$20 an LDA # takes a 16-bit operand and is three bytes long.
	// This is why REP and SEP change the length of already-assembled code.
	CHECK_EQ( w65c816Length( 0xA9, true,  true  ), 2 );
	CHECK_EQ( w65c816Length( 0xA9, false, true  ), 3 );
	CHECK_EQ( w65c816Length( 0xA2, true,  true  ), 2 );
	CHECK_EQ( w65c816Length( 0xA2, true,  false ), 3 );

	// ...but REP, SEP, BRK, COP and WDM are always two bytes.
	CHECK_EQ( w65c816Length( 0xC2, false, false ), 2 );
	CHECK_EQ( w65c816Length( 0xE2, false, false ), 2 );
	CHECK_EQ( w65c816Length( 0x00, false, false ), 2 );
	CHECK_EQ( w65c816Length( 0x42, false, false ), 2 );

	// And JSL is four bytes where the 6502 table calls $22 a one-byte JAM.
	CHECK_EQ( w65c816Length( 0x22, true, true ), 4 );
	CHECK_EQ( w65c816Length( 0x0B, true, true ), 1 );	// PHD, one byte
}

TEST( w65c816_every_opcode_is_defined )
{
	// All 256 encodings are real instructions. A blank row would mean the table
	// is incomplete rather than that the program did something odd.
	for ( u32 op = 0; op < 256; op++ )
	{
		CHECK( w65c816Opcodes[ op ].mnemonic != 0 );
		CHECK( w65c816Opcodes[ op ].mnemonic[ 0 ] != '\0' );
		CHECK( w65c816Opcodes[ op ].baseCycles >= 1 );
		CHECK( w65c816Opcodes[ op ].baseCycles <= 8 );
	}
}

TEST( w65c816_precise_form_table_matches_the_predicate )
{
	// s_PreciseForm is a pure accelerator for the || chain stepInner used to
	// evaluate on every emulated instruction, and it has NO state inputs at
	// all -- the opcode and m_E are its only inputs -- so there is nothing to
	// invalidate and this enumeration is a COMPLETE proof over the table's
	// whole domain, not a sample.
	//
	// Verified to bite: flipping the single table byte for opcode $8D in the
	// E=1 half takes the suite from 682844 checks / 0 failed to 9 failed --
	// this test plus the behavioural
	// w65c816_precise_vic_store_with_turnaround_enters_one_cycle_early, which
	// exercises the same opcode's access timing end to end.
	for ( u32 e = 0; e < 2; e++ )
		for ( u32 op = 0; op < 256; op++ )
		{
			const u8 lowFive = (u8)( op & 0x1F );
			const bool want =
			       op == 0x8C || op == 0x8D || op == 0x9C
			    || ( e && ( lowFive == 0x0C || lowFive == 0x0D
			             || lowFive == 0x0E || op == 0x1C ) );
			CHECK_EQ( CW65C816::s_PreciseForm[ ( e << 8 ) | op ], want );
		}
}

TEST( w65c816_dispatch_consumes_exactly_the_table_length )
{
	// Every opcode must advance the PC by exactly what the table says. This is
	// the check that catches an instruction-stream desync at its source rather
	// than as corruption somewhere else entirely.
	//
	// Control-flow instructions move the PC for their own reasons and are
	// checked elsewhere; block moves park it deliberately.
	for ( u32 op = 0; op < 256; op++ )
	{
		const char *m = w65c816Opcodes[ op ].mnemonic;

		// Anything that legitimately redirects execution.
		if ( std::strcmp( m, "JMP" ) == 0 || std::strcmp( m, "JML" ) == 0
		  || std::strcmp( m, "JSR" ) == 0 || std::strcmp( m, "JSL" ) == 0
		  || std::strcmp( m, "RTS" ) == 0 || std::strcmp( m, "RTL" ) == 0
		  || std::strcmp( m, "RTI" ) == 0 || std::strcmp( m, "BRK" ) == 0
		  || std::strcmp( m, "COP" ) == 0 || std::strcmp( m, "MVN" ) == 0
		  || std::strcmp( m, "MVP" ) == 0 || std::strcmp( m, "STP" ) == 0
		  || std::strcmp( m, "WAI" ) == 0 || std::strcmp( m, "BRL" ) == 0
		  || m[ 0 ] == 'B' )		// every branch
			continue;

		// XCE and the width instructions change the widths mid-instruction, but
		// their own length is fixed, so they are fine to include.
		const u8 code[] = { (u8)op, 0x00, 0x00, 0x00, 0xEA };
		W65Fixture f( code, sizeof( code ) );

		const u16 before = f.cpu.m_PC;
		f.cpu.step();
		const u16 advanced = (u16)( f.cpu.m_PC - before );
		const u8  expected = w65c816Length( (u8)op, true, true );

		if ( advanced != expected )
		{
			std::printf( "\n  $%02X %s advanced %u, table says %u",
			             (unsigned)op, m, advanced, expected );
			CHECK( false );
			return;
		}
	}

	CHECK( true );
}

TEST( w65c816_no_instruction_exceeds_ten_cycles )
{
	// run()'s batch loop enters a fixed eight-instruction batch only when
	// more than 80 cycles of budget remain, on the guarantee that no single
	// instruction costs more than 10. This pins that guarantee against the
	// cycle table: if a future correction pushes an instruction past 10, the
	// batch could overrun its budget and this must fail loudly.
	u32 worst = 0;
	for ( u32 op = 0; op < 256; op++ )
		for ( int m8 = 0; m8 <= 1; m8++ )
			for ( int x8 = 0; x8 <= 1; x8++ )
				for ( int e = 0; e <= 1; e++ )
					for ( int dp = 0; dp <= 1; dp++ )
						for ( int px = 0; px <= 1; px++ )
							for ( int bt = 0; bt <= 1; bt++ )
							{
								const u32 c = w65c816Cycles( (u8)op, m8 != 0, x8 != 0,
								                             e != 0, dp != 0, px != 0, bt != 0 );
								if ( c > worst ) worst = c;
							}
	CHECK( worst <= 10 );
}

TEST( w65c816_cycle_lut_reproduces_the_reference_exactly )
{
	// The packed table folds every state-dependent adjustment at generation
	// time and keeps only runtime penalties as residual bits. This proves the
	// pair reproduces w65c816Cycles() bit-for-bit over every state, opcode
	// and penalty combination -- 16K equalities -- so the cycle-exact
	// differential suite never has to discover a divergence the hard way.
	w65c816InitCycleLUT();
	for ( u32 key = 0; key < 16; key++ )
	{
		const bool m8 = ( key & 1 ) != 0;
		const bool x8 = ( key & 2 ) != 0;
		const bool e  = ( key & 4 ) != 0;
		const bool dp = ( key & 8 ) != 0;
		for ( u32 op = 0; op < 256; op++ )
			for ( int px = 0; px <= 1; px++ )
				for ( int bt = 0; bt <= 1; bt++ )
				{
					const u8 enc = w65c816CycleLUT[ key ][ op ];
					u32 used = enc & 0x0F;
					if ( enc & 0xF0 )
					{
						if ( ( enc & W65CL_P ) && px ) used++;
						if ( ( enc & W65CL_BR ) && bt )
						{
							used++;
							if ( ( key & 4 ) && px ) used++;
						}
						if ( ( enc & W65CL_PE ) && px ) used++;
					}
					const u32 ref = w65c816Cycles( (u8)op, m8, x8, e, dp,
					                               px != 0, bt != 0 );
					CHECK_EQ( used, ref );
				}
	}
}


// ---------------------------------------------------------------------------
// The hypothesis-free hang detector
//
// These two exist because the instrument they replace was wrong in a way no
// test would have caught: the stack-anomaly detector tested S < $0110, the
// signature of the one hang it was written for, and reported zero anomalies on
// a machine that was visibly hung by a different mechanism. So the positive
// case below is deliberately a hang that leaves the stack, the flags and the
// vectors perfectly intact -- the case the old detector is blind to.
// ---------------------------------------------------------------------------

TEST( w65c816_progress_detector_confirms_a_stall_that_never_touches_the_stack )
{
	// JMP $0200 at $0200. Forward progress stops; S, P and the vectors are
	// untouched and no interrupt is ever taken.
	static const u8 code[] = { 0x4C, 0x00, 0x02 };
	W65Fixture f( code, sizeof code );
	CHECK_EQ( (u32)f.cpu.m_ProgEnable, 1u );

	// The SHIPPED thresholds, not test-only ones: 48 epochs of 65536 batch
	// samples. A detector proved against relaxed constants is a different
	// detector from the one that runs on the card. Three cycles an
	// instruction and eight instructions a batch puts the confirm at roughly
	// 75M emulated cycles; the bound is generous and the loop exits early.
	while ( !f.cpu.m_ProgConfirmed && f.cpu.cycles() < 400000000ull )
		f.cpu.run( 4000000 );

	CHECK_EQ( f.cpu.m_ProgConfirmed, 1u );
	CHECK_EQ( f.cpu.m_IntRingFrozen, 1u );
	// The whole point of the new detector, stated as an assertion: the old one
	// would have reported nothing here.
	CHECK_EQ( f.cpu.m_StackAnomalies, 0u );
	// The footprint IS the hang: one 16-byte code cell, at $0200.
	CHECK_EQ( f.cpu.m_ProgCellCount, 1u );
	CHECK_EQ( (u32)f.cpu.m_ProgCells[ 0 ] << 4, 0x0200u );
}

TEST( w65c816_progress_detector_does_nothing_at_all_when_disabled )
{
	static const u8 code[] = { 0x4C, 0x00, 0x02 };
	W65Fixture f( code, sizeof code );

	// Disabled means not even an epoch rolls, so HANG_WATCH 0 is a real off
	// switch and not just a suppressed verdict -- which matters because the
	// throughput figures have to be measurable with the instrument out of the
	// way.
	f.cpu.m_ProgEnable = 0;
	f.cpu.run( 10000000 );
	CHECK_EQ( f.cpu.m_ProgEpochs, 0u );
	CHECK_EQ( f.cpu.m_ProgConfirmed, 0u );

	f.cpu.m_ProgEnable = 1;
	f.cpu.run( 10000000 );
	CHECK( f.cpu.m_ProgEpochs > 0 );
}

// ---------------------------------------------------------------------------
// K525: the fast path against the generic path, in both modes it runs in
// ---------------------------------------------------------------------------
//
// The flattened cases were written for emulation mode and proven there against
// CM6502. K525 lets them run in native mode with 8-bit A and index, where there
// is no second core to compare with -- so the comparison is the generic switch
// of the same core. One instruction, random registers and memory, executed
// twice from identical state: once normally, once with s_NoFastPath forcing
// the generic path. Registers, flags, cycles, bus ticks and every bus access
// in order must match.

static inline u8 k525Fill( u32 a )
{
	u32 h = a * 2654435761u;
	h ^= h >> 15; h *= 2246822519u; h ^= h >> 13;
	return (u8)h;
}

struct K525Regs
{
	u16 c, x, y, s, d, pc; u8 pbr, dbr, p; bool e; u64 cycles; u64 ticks;
};

static void k525Load( W65Fixture &f, const K525Regs &r )
{
	f.cpu.m_C = r.c; f.cpu.m_X = r.x; f.cpu.m_Y = r.y; f.cpu.m_S = r.s;
	f.cpu.m_D = r.d; f.cpu.m_PC = r.pc; f.cpu.m_PBR = r.pbr;
	f.cpu.m_DBR = r.dbr; f.cpu.m_P = r.p; f.cpu.m_E = r.e;
	f.cpu.applyE();
	f.bus.m_Ticks = 0; f.bus.m_TickLogCount = 0;
	f.bus.clearLog();
}

static void k525Save( W65Fixture &f, K525Regs &r, u64 cyclesBefore )
{
	r.c = f.cpu.m_C; r.x = f.cpu.m_X; r.y = f.cpu.m_Y; r.s = f.cpu.m_S;
	r.d = f.cpu.m_D; r.pc = f.cpu.m_PC; r.pbr = f.cpu.m_PBR;
	r.dbr = f.cpu.m_DBR; r.p = f.cpu.m_P; r.e = f.cpu.m_E;
	r.cycles = f.cpu.cycles() - cyclesBefore; r.ticks = f.bus.m_Ticks;
}

TEST( w65c816_fast_path_matches_generic_path_native_and_emulation )
{
	// opcode, total length
	static const u8 ops[][ 2 ] = {
		{0xA9,2},{0xA5,2},{0xAD,3},{0xBD,3},{0xB9,3},{0xA2,2},{0xA0,2},{0x85,2},
		{0x8D,3},{0x49,2},{0x29,2},{0x09,2},{0xC9,2},{0xE8,1},{0xCA,1},{0xC8,1},
		{0x88,1},{0x10,2},{0x30,2},{0x90,2},{0xB0,2},{0xD0,2},{0xF0,2},{0x4C,3},
		{0x20,3},{0x60,1},{0xA6,2},{0xA4,2},{0x86,2},{0x84,2},{0xAA,1},{0xA8,1},
		{0x8A,1},{0x98,1},{0xB1,2},{0x91,2},{0x9D,3},{0x99,3},{0xAF,4},{0xBF,4},
		{0x8F,4},{0x9F,4},{0x18,1},{0x38,1},
		// K553
		{0xEA,1},{0x69,2},{0xE9,2},{0x65,2},{0xE5,2},{0x6D,3},{0xED,3},{0xC5,2},
		{0xCD,3},{0xE0,2},{0xC0,2},{0x0A,1},{0x4A,1},{0x2A,1},{0x6A,1},{0xE6,2},
		{0xC6,2},{0x06,2},{0x46,2},{0x26,2},{0x66,2},{0xEE,3},{0xCE,3},{0x0E,3},
		{0x4E,3},{0x2E,3},{0x6E,3},{0x48,1},{0x68,1},
		// K554 (the 16-bit accumulator block adds these two)
		{0x1A,1},{0x3A,1},
		// K557
		{0xB2,2},{0x92,2},
	};
	const u32 nOps = sizeof( ops ) / sizeof( ops[ 0 ] );

	const u8 boot[] = { 0xEA };
	W65Fixture f( boot, sizeof( boot ) );
	for ( u32 a = 0; a < ( 1u << 24 ); a++ ) s_Mem[ a ] = k525Fill( a );

	u32 seed = 0x5C9D525u;
	auto rnd = [ &seed ]() -> u32
	{
		seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5; return seed;
	};

	u32 mismatches = 0;
	// 0 = native 8/8, 1 = emulation, K554: 2 = native m16 x8, 3 = native m16 x16
	for ( u32 mode = 0; mode < 4; mode++ )
	for ( u32 o = 0; o < nOps; o++ )
	for ( u32 trial = 0; trial < 400; trial++ )
	{
		K525Regs in;
		in.e   = ( mode == 1 );
		in.c   = (u16)rnd();
		in.x   = (u16)( rnd() & ( mode == 3 ? 0xFFFF : 0xFF ) );
		in.y   = (u16)( rnd() & ( mode == 3 ? 0xFFFF : 0xFF ) );
		in.s   = in.e ? (u16)( 0x0100 | ( rnd() & 0xFF ) ) : (u16)rnd();
		in.d   = ( rnd() & 1 ) ? (u16)( rnd() & 0xFF00 ) : (u16)rnd();
		// Keep the instruction clear of the bank edge: PC wrap inside an
		// instruction is the generic fetch's business, not this comparison's.
		in.pc  = (u16)( rnd() % 0xFFF0 );
		in.pbr = (u8)rnd();
		in.dbr = (u8)rnd();
		in.p   = (u8)( rnd() | W65_M | W65_X );
		if ( mode >= 2 ) in.p = (u8)( in.p & ~W65_M );
		if ( mode == 3 ) in.p = (u8)( in.p & ~W65_X );
		in.cycles = 0; in.ticks = 0;

		const u32 at = ( (u32)in.pbr << 16 ) | in.pc;
		u8 code[ 4 ];
		code[ 0 ] = ops[ o ][ 0 ];
		for ( u32 i = 1; i < 4; i++ ) code[ i ] = (u8)rnd();
		// Sometimes aim absolute forms at the page edge so the crossing
		// arithmetic is exercised far more often than chance would.
		if ( ( rnd() & 3 ) == 0 ) code[ 1 ] = (u8)( 0xF0 | ( rnd() & 0x0F ) );

		K525Regs out[ 2 ];
		CW65Bus::Access log[ 2 ][ 16 ];
		u32 logCount[ 2 ];

		for ( u32 pass = 0; pass < 2; pass++ )
		{
			// A 16-bit immediate is one byte longer than the table says.
			const u32 len = ops[ o ][ 1 ] + ( mode >= 2 && ops[ o ][ 1 ] < 4 ? 1 : 0 );
			for ( u32 i = 0; i < len; i++ ) s_Mem[ at + i ] = code[ i ];
			k525Load( f, in );
			CW65C816::s_NoFastPath = ( pass == 1 );
			const u64 before = f.cpu.cycles();
			f.cpu.step();
			CW65C816::s_NoFastPath = false;
			k525Save( f, out[ pass ], before );
			logCount[ pass ] = f.bus.m_LogCount;
			for ( u32 i = 0; i < f.bus.m_LogCount && i < 16; i++ )
			{
				log[ pass ][ i ] = f.bus.m_Log[ i ];
				if ( f.bus.m_Log[ i ].write )
					s_Mem[ f.bus.m_Log[ i ].addr ] = k525Fill( f.bus.m_Log[ i ].addr );
			}
			for ( u32 i = 0; i < 4; i++ ) s_Mem[ at + i ] = k525Fill( at + i );
		}

		bool same = out[ 0 ].c == out[ 1 ].c && out[ 0 ].x == out[ 1 ].x
		    && out[ 0 ].y == out[ 1 ].y && out[ 0 ].s == out[ 1 ].s
		    && out[ 0 ].d == out[ 1 ].d && out[ 0 ].pc == out[ 1 ].pc
		    && out[ 0 ].pbr == out[ 1 ].pbr && out[ 0 ].dbr == out[ 1 ].dbr
		    && out[ 0 ].p == out[ 1 ].p && out[ 0 ].e == out[ 1 ].e
		    && out[ 0 ].cycles == out[ 1 ].cycles
		    && out[ 0 ].ticks == out[ 1 ].ticks
		    && logCount[ 0 ] == logCount[ 1 ];
		for ( u32 i = 0; same && i < logCount[ 0 ] && i < 16; i++ )
			same = log[ 0 ][ i ].addr == log[ 1 ][ i ].addr
			    && log[ 0 ][ i ].value == log[ 1 ][ i ].value
			    && log[ 0 ][ i ].write == log[ 1 ][ i ].write
			    && log[ 0 ][ i ].ticksBefore == log[ 1 ][ i ].ticksBefore;

		if ( !same && mismatches++ < 6 )
		{
			std::printf( "  K525 mismatch: %s op %02X %02X %02X %02X  X=%02X Y=%02X D=%04X DBR=%02X\n"
			             "    fast:    C=%04X X=%04X Y=%04X S=%04X PC=%04X P=%02X cyc=%u ticks=%u acc=%u\n"
			             "    generic: C=%04X X=%04X Y=%04X S=%04X PC=%04X P=%02X cyc=%u ticks=%u acc=%u\n",
			             in.e ? "emu" : "native", code[ 0 ], code[ 1 ], code[ 2 ], code[ 3 ],
			             in.x, in.y, in.d, in.dbr,
			             out[ 0 ].c, out[ 0 ].x, out[ 0 ].y, out[ 0 ].s, out[ 0 ].pc, out[ 0 ].p,
			             (unsigned)out[ 0 ].cycles, (unsigned)out[ 0 ].ticks, (unsigned)logCount[ 0 ],
			             out[ 1 ].c, out[ 1 ].x, out[ 1 ].y, out[ 1 ].s, out[ 1 ].pc, out[ 1 ].p,
			             (unsigned)out[ 1 ].cycles, (unsigned)out[ 1 ].ticks, (unsigned)logCount[ 1 ] );
			for ( u32 pass = 0; pass < 2; pass++ )
				for ( u32 i = 0; i < logCount[ pass ] && i < 16; i++ )
					std::printf( "      %u %c %06X=%02X @%u\n", (unsigned)pass,
					             log[ pass ][ i ].write ? 'W' : 'R',
					             (unsigned)log[ pass ][ i ].addr, log[ pass ][ i ].value,
					             (unsigned)log[ pass ][ i ].ticksBefore );
		}
	}
	CHECK_EQ( mismatches, 0u );
}
