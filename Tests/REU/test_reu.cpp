/*
   SCPU-EMU - REU register file and transfer engine.

   The unit is pure logic with a two-method host interface, so every transfer
   mode, the trigger paths and the register end-states can be checked here with
   no hardware and no C64. What CANNOT be checked here is whether a transfer
   into screen memory actually reaches the physical machine -- that depends on
   the host implementation mirroring, and is called out in reu_wiring.h.
*/
#include "../test_framework.h"
#include "../../Source/REU/reu.h"

#include <cstring>

namespace {

// A plain 64K array standing in for C64 memory. Records access counts so a
// test can prove a fixed-address transfer really did hammer one location.
struct FakeHost : public IREUHost
{
	u8  mem[ 0x10000 ];
	u32 reads;
	u32 writes;

	FakeHost() : reads( 0 ), writes( 0 ) { std::memset( mem, 0, sizeof mem ); }

	u8 reuHostRead( u16 addr ) override { reads++; return mem[ addr ]; }
	void reuHostWrite( u16 addr, u8 value ) override
	{
		writes++;
		mem[ addr ] = value;
	}
};

// Set up a transfer without executing it. Command is written last by the
// caller, because writing it with bit 7 set is what starts things.
void program( CREU &reu, u16 c64, u32 reuAddr, u16 length )
{
	reu.write( 0xDF02, (u8)( c64 & 0xFF ) );
	reu.write( 0xDF03, (u8)( c64 >> 8 ) );
	reu.write( 0xDF04, (u8)( reuAddr & 0xFF ) );
	reu.write( 0xDF05, (u8)( ( reuAddr >> 8 ) & 0xFF ) );
	reu.write( 0xDF06, (u8)( ( reuAddr >> 16 ) & 0x07 ) );
	reu.write( 0xDF07, (u8)( length & 0xFF ) );
	reu.write( 0xDF08, (u8)( length >> 8 ) );
}

// Execute now: type in the low bits, EXECUTE set, $FF00 decode disabled.
u8 runNow( u8 type ) { return (u8)( 0x80 | 0x10 | type ); }

} // namespace

TEST( reu_size_selectors_map_to_the_documented_sizes )
{
	struct { u8 sel; u32 bytes; } cases[] = {
		{ REUSIZE_NONE, 0 },
		{ REUSIZE_128K,   128u * 1024u },
		{ REUSIZE_256K,   256u * 1024u },
		{ REUSIZE_512K,   512u * 1024u },
		{ REUSIZE_2MB,   2048u * 1024u },
		{ REUSIZE_4MB,   4096u * 1024u },
		{ REUSIZE_16MB, 16384u * 1024u },
	};
	for ( u32 i = 0; i < sizeof cases / sizeof cases[ 0 ]; i++ )
	{
		CREU reu;
		CHECK( reu.init( cases[ i ].sel ) );
		CHECK_EQ( reu.sizeBytes(), cases[ i ].bytes );
		CHECK_EQ( reu.present(), cases[ i ].bytes != 0 );
	}
}

TEST( reu_unknown_selector_is_absent_not_rounded )
{
	// A typo must produce no unit, never a different one: a machine that
	// silently has the wrong REU is harder to diagnose than one with none.
	CREU reu;
	CHECK( reu.init( 99 ) );
	CHECK( !reu.present() );
	CHECK_EQ( reu.sizeBytes(), 0u );
}

TEST( reu_absent_unit_declines_every_access )
{
	// Declining rather than answering matters: software probes for an REU by
	// writing and reading back, and a device that answers but never transfers
	// is worse than no device at all.
	CREU reu;
	reu.init( REUSIZE_NONE );
	u8 v = 0x11;
	CHECK( !reu.read( 0xDF00, v ) );
	CHECK( !reu.write( 0xDF01, 0x90 ) );
	CHECK_EQ( v, 0x11 );
}

TEST( reu_ignores_addresses_that_are_not_its_own )
{
	CREU reu;
	reu.init( REUSIZE_512K );
	u8 v = 0;
	CHECK( !reu.read( 0xDEFF, v ) );
	CHECK( !reu.read( 0xDF0B, v ) );
	CHECK( !reu.write( 0xDF7E, 0x00 ) );	// RAMLink strobe, not ours
}

TEST( reu_stash_moves_c64_memory_into_expansion_ram )
{
	CREU reu; FakeHost host;
	reu.init( REUSIZE_512K );
	reu.attachHost( &host );

	for ( u32 i = 0; i < 256; i++ ) host.mem[ 0x1000 + i ] = (u8)( i ^ 0x5A );

	program( reu, 0x1000, 0x020000, 256 );
	reu.write( 0xDF01, runNow( 0 ) );

	for ( u32 i = 0; i < 256; i++ )
		CHECK_EQ( reu.peek( 0x020000 + i ), (u8)( i ^ 0x5A ) );
	CHECK_EQ( reu.bytesMoved(), 256u );
	CHECK_EQ( reu.lastTransferCycles(), 256u );
}

TEST( reu_fetch_moves_expansion_ram_into_c64_memory )
{
	CREU reu; FakeHost host;
	reu.init( REUSIZE_512K );
	reu.attachHost( &host );

	for ( u32 i = 0; i < 256; i++ ) reu.poke( 0x030000 + i, (u8)( i + 3 ) );

	program( reu, 0x2000, 0x030000, 256 );
	reu.write( 0xDF01, runNow( 1 ) );

	for ( u32 i = 0; i < 256; i++ )
		CHECK_EQ( host.mem[ 0x2000 + i ], (u8)( i + 3 ) );
}

TEST( reu_swap_exchanges_both_sides )
{
	CREU reu; FakeHost host;
	reu.init( REUSIZE_512K );
	reu.attachHost( &host );

	for ( u32 i = 0; i < 64; i++ )
	{
		host.mem[ 0x0400 + i ] = (u8)( 0xA0 + i );
		reu.poke( 0x000100 + i, (u8)( 0x10 + i ) );
	}

	program( reu, 0x0400, 0x000100, 64 );
	reu.write( 0xDF01, runNow( 2 ) );

	for ( u32 i = 0; i < 64; i++ )
	{
		CHECK_EQ( host.mem[ 0x0400 + i ], (u8)( 0x10 + i ) );
		CHECK_EQ( reu.peek( 0x000100 + i ), (u8)( 0xA0 + i ) );
	}
}

TEST( reu_verify_reports_a_match_without_fault )
{
	CREU reu; FakeHost host;
	reu.init( REUSIZE_512K );
	reu.attachHost( &host );

	for ( u32 i = 0; i < 128; i++ )
	{
		host.mem[ 0x0800 + i ] = (u8)i;
		reu.poke( 0x001000 + i, (u8)i );
	}

	program( reu, 0x0800, 0x001000, 128 );
	reu.write( 0xDF01, runNow( 3 ) );

	u8 status = 0;
	CHECK( reu.read( 0xDF00, status ) );
	CHECK( ( status & 0x40 ) != 0 );	// end of block
	CHECK( ( status & 0x20 ) == 0 );	// no fault
	CHECK_EQ( reu.verifyFaults(), 0u );
}

TEST( reu_verify_stops_at_the_first_mismatch )
{
	// Stopping early is the behaviour, not an optimisation: software reads the
	// address registers afterwards to report WHERE the comparison failed.
	CREU reu; FakeHost host;
	reu.init( REUSIZE_512K );
	reu.attachHost( &host );

	for ( u32 i = 0; i < 128; i++ )
	{
		host.mem[ 0x0800 + i ] = (u8)i;
		reu.poke( 0x001000 + i, (u8)i );
	}
	reu.poke( 0x001000 + 10, 0xFF );	// break byte 10

	program( reu, 0x0800, 0x001000, 128 );
	reu.write( 0xDF01, runNow( 3 ) );

	u8 status = 0;
	CHECK( reu.read( 0xDF00, status ) );
	CHECK( ( status & 0x20 ) != 0 );	// fault
	CHECK_EQ( reu.verifyFaults(), 1u );
	CHECK_EQ( reu.bytesMoved(), 11u );	// stopped on the offending byte
}

TEST( reu_status_bits_clear_on_read )
{
	// This is the entire acknowledge mechanism -- there is no separate write
	// to dismiss them -- so the side effect is load-bearing.
	CREU reu; FakeHost host;
	reu.init( REUSIZE_512K );
	reu.attachHost( &host );

	program( reu, 0x1000, 0x000000, 16 );
	reu.write( 0xDF01, runNow( 0 ) );

	u8 first = 0, second = 0;
	CHECK( reu.read( 0xDF00, first ) );
	CHECK( ( first & 0x40 ) != 0 );
	CHECK( reu.read( 0xDF00, second ) );
	CHECK( ( second & 0x40 ) == 0 );
}

TEST( reu_size_bit_distinguishes_the_large_units )
{
	CREU small, large;
	small.init( REUSIZE_256K );
	large.init( REUSIZE_512K );

	u8 s = 0, l = 0;
	small.read( 0xDF00, s );
	large.read( 0xDF00, l );
	CHECK( ( s & 0x10 ) == 0 );
	CHECK( ( l & 0x10 ) != 0 );
}

TEST( reu_length_zero_means_a_full_64k )
{
	CREU reu; FakeHost host;
	reu.init( REUSIZE_512K );
	reu.attachHost( &host );

	program( reu, 0x0000, 0x000000, 0 );
	reu.write( 0xDF01, runNow( 0 ) );
	CHECK_EQ( reu.bytesMoved(), 0x10000u );
}

TEST( reu_autoload_restores_the_programmed_registers )
{
	// Autoload is why a repeated block move costs one register write instead
	// of five, so the shadow must hold what the PROGRAM asked for rather than
	// where the last transfer finished.
	CREU reu; FakeHost host;
	reu.init( REUSIZE_512K );
	reu.attachHost( &host );

	program( reu, 0x1000, 0x000200, 64 );
	reu.write( 0xDF01, (u8)( 0x80 | 0x20 | 0x10 | 0 ) );	// autoload + run now

	u8 lo = 0, hi = 0;
	reu.read( 0xDF02, lo ); reu.read( 0xDF03, hi );
	CHECK_EQ( (u16)( lo | ( hi << 8 ) ), (u16)0x1000 );

	u8 rl = 0, rh = 0;
	reu.read( 0xDF04, rl ); reu.read( 0xDF05, rh );
	CHECK_EQ( (u16)( rl | ( rh << 8 ) ), (u16)0x0200 );
}

TEST( reu_without_autoload_the_addresses_advance )
{
	CREU reu; FakeHost host;
	reu.init( REUSIZE_512K );
	reu.attachHost( &host );

	program( reu, 0x1000, 0x000200, 64 );
	reu.write( 0xDF01, runNow( 0 ) );

	u8 lo = 0, hi = 0;
	reu.read( 0xDF02, lo ); reu.read( 0xDF03, hi );
	CHECK_EQ( (u16)( lo | ( hi << 8 ) ), (u16)( 0x1000 + 64 ) );
}

TEST( reu_fixed_address_bits_hold_one_side_still )
{
	CREU reu; FakeHost host;
	reu.init( REUSIZE_512K );
	reu.attachHost( &host );

	for ( u32 i = 0; i < 32; i++ ) reu.poke( 0x000000 + i, (u8)( 0x80 + i ) );

	// Fix the C64 address: every byte lands on the same location, so only the
	// last one survives -- which is how a fill works.
	reu.write( 0xDF0A, 0x80 );
	program( reu, 0x3000, 0x000000, 32 );
	reu.write( 0xDF01, runNow( 1 ) );

	CHECK_EQ( host.mem[ 0x3000 ], (u8)( 0x80 + 31 ) );
	CHECK_EQ( host.mem[ 0x3001 ], (u8)0 );
	CHECK_EQ( host.writes, 32u );	// it really did write 32 times
}

TEST( reu_ff00_trigger_waits_then_fires )
{
	// Programs use this to line a transfer up with a known point in their own
	// instruction stream, so arming must NOT transfer.
	CREU reu; FakeHost host;
	reu.init( REUSIZE_512K );
	reu.attachHost( &host );

	for ( u32 i = 0; i < 16; i++ ) host.mem[ 0x0500 + i ] = (u8)( i + 1 );

	program( reu, 0x0500, 0x000400, 16 );
	reu.write( 0xDF01, (u8)( 0x80 | 0 ) );		// EXECUTE, $FF00 decode ENABLED

	CHECK_EQ( reu.transfers(), 0u );			// armed only
	CHECK_EQ( reu.peek( 0x000400 ), (u8)0 );

	reu.noteFF00Write();

	CHECK_EQ( reu.transfers(), 1u );
	CHECK_EQ( reu.peek( 0x000400 ), (u8)1 );
}

TEST( reu_a_stray_ff00_write_does_nothing_when_nothing_is_armed )
{
	CREU reu; FakeHost host;
	reu.init( REUSIZE_512K );
	reu.attachHost( &host );
	reu.noteFF00Write();
	CHECK_EQ( reu.transfers(), 0u );
}

TEST( reu_large_units_are_addressable_above_512k_through_the_registers )
{
	// The size selectors advertise 2MB, 4MB and 16MB, and the RAM really is
	// allocated -- but the guest can only reach it through $DF04/05/06. If the
	// bank register decodes fewer bits than the fitted size needs, everything
	// above that boundary is unreachable and silently aliases low memory,
	// which looks to software like an REU that lies about its size.
	//
	// Every other test here reaches expansion RAM through poke()/peek(), the
	// backdoor, so none of them can see this.
	CREU reu; FakeHost host;
	reu.init( REUSIZE_2MB );
	reu.attachHost( &host );

	host.mem[ 0x1000 ] = 0x5A;
	reu.poke( 0x000000, 0x11 );			// sentinel at the aliasing target

	reu.write( 0xDF02, 0x00 );			// C64 base $1000
	reu.write( 0xDF03, 0x10 );
	reu.write( 0xDF04, 0x00 );			// REU base $100000 (1MB)
	reu.write( 0xDF05, 0x00 );
	reu.write( 0xDF06, 0x10 );
	reu.write( 0xDF07, 0x01 );			// one byte
	reu.write( 0xDF08, 0x00 );
	reu.write( 0xDF01, 0x90 );			// execute, stash

	CHECK_EQ( reu.peek( 0x100000 ), (u8)0x5A );	// landed where asked
	CHECK_EQ( reu.peek( 0x000000 ), (u8)0x11 );	// and did NOT alias to zero
}

TEST( reu_expansion_address_aliases_within_the_fitted_size )
{
	// A real unit decodes a fixed number of address lines, so an address past
	// the fitted size wraps onto lower memory. Size-probing software depends
	// on exactly that, which is why this is a mask and not a bounds check.
	CREU reu; FakeHost host;
	reu.init( REUSIZE_128K );
	reu.attachHost( &host );

	reu.poke( 0x000010, 0x77 );
	CHECK_EQ( reu.peek( 0x020010 ), (u8)0x77 );	// 128K above wraps to the same cell
}

TEST( reu_interrupt_needs_both_the_enable_and_the_cause )
{
	CREU reu; FakeHost host;
	reu.init( REUSIZE_512K );
	reu.attachHost( &host );

	// Enable the line but mask the end-of-block cause: no interrupt.
	reu.write( 0xDF09, 0x80 );
	program( reu, 0x1000, 0x000000, 8 );
	reu.write( 0xDF01, runNow( 0 ) );
	u8 status = 0;
	reu.read( 0xDF00, status );
	CHECK( ( status & 0x80 ) == 0 );

	// Enable both: interrupt pending.
	reu.write( 0xDF09, (u8)( 0x80 | 0x40 ) );
	program( reu, 0x1000, 0x000000, 8 );
	reu.write( 0xDF01, runNow( 0 ) );
	reu.read( 0xDF00, status );
	CHECK( ( status & 0x80 ) != 0 );
}

TEST( reu_execute_bit_clears_when_the_transfer_completes )
{
	// A program polling the command register learns the unit is idle this way.
	CREU reu; FakeHost host;
	reu.init( REUSIZE_512K );
	reu.attachHost( &host );

	program( reu, 0x1000, 0x000000, 8 );
	reu.write( 0xDF01, runNow( 0 ) );

	u8 cmd = 0;
	CHECK( reu.read( 0xDF01, cmd ) );
	CHECK( ( cmd & 0x80 ) == 0 );
}

TEST( reu_transfer_without_a_host_completes_rather_than_hanging )
{
	// Nothing to transfer against must still report end-of-block: a program
	// polling for completion would otherwise spin forever.
	CREU reu;
	reu.init( REUSIZE_512K );
	program( reu, 0x1000, 0x000000, 16 );
	reu.write( 0xDF01, runNow( 0 ) );

	u8 status = 0;
	reu.read( 0xDF00, status );
	CHECK( ( status & 0x40 ) != 0 );
}

TEST( reu_reset_clears_registers_but_keeps_expansion_contents )
{
	// The hardware does not clear expansion RAM, and software has kept data
	// across a warm reset.
	CREU reu;
	reu.init( REUSIZE_512K );
	reu.poke( 0x001234, 0xC7 );
	program( reu, 0x4321, 0x001234, 99 );

	reu.reset();

	CHECK_EQ( reu.peek( 0x001234 ), (u8)0xC7 );
	u8 lo = 0, hi = 0;
	reu.read( 0xDF02, lo ); reu.read( 0xDF03, hi );
	CHECK_EQ( (u16)( lo | ( hi << 8 ) ), (u16)0 );
}

// --- integration: is the unit actually REACHABLE through the machine? -------
// The tests above prove the REU's logic in isolation. They would all still pass
// if nothing ever routed an access to it. These prove the wiring, which is the
// half that silently rots -- and the half that had no coverage at all when the
// under-I/O fix landed.

#include "../../Source/REU/reu_wiring.h"

namespace {

// Every optional IIOInterceptor method has a harmless default. A forwarding
// class that forgets one therefore compiles and silently changes machine
// policy. Distinctive answers here make the chain's complete contract testable.
struct PolicyPrimary : public IIOInterceptor
{
	bool dos;
	u16 lastWriteAddress;
	u8 lastWriteValue;

	PolicyPrimary() : dos( false ), lastWriteAddress( 0 ), lastWriteValue( 0 ) {}

	bool ioRead( u16 addr, u8 &value ) override
	{
		if ( addr != 0xDEAD ) return false;
		value = 0xA5;
		return true;
	}
	bool ioWrite( u16 addr, u8 value ) override
	{
		lastWriteAddress = addr;
		lastWriteValue = value;
		return addr == 0xBEEF;
	}
	bool ioAccessNeedsStretch( u16 addr, bool write ) const override
		{ return addr == 0x1111 && write; }
	bool ioAccessUsesWriteBuffer( u16 addr, bool write ) const override
		{ return addr == 0x2222 && write; }
	bool dosExtensionEnabled() const override { return dos; }
	const bool *dosExtensionStatePtr() const override { return &dos; }
	bool simmWindowWritesEnabled() const override { return false; }
	bool interruptRerouteRequested() const override { return true; }
};

} // namespace

TEST( reu_interceptor_chain_forwards_the_complete_primary_contract )
{
	PolicyPrimary primary;
	CIOInterceptorChain chain;
	chain.attach( &primary, 0 );

	u8 value = 0;
	CHECK( chain.ioRead( 0xDEAD, value ) );
	CHECK_EQ( value, (u8)0xA5 );
	CHECK( chain.ioWrite( 0xBEEF, 0x6C ) );
	CHECK_EQ( primary.lastWriteAddress, (u16)0xBEEF );
	CHECK_EQ( primary.lastWriteValue, (u8)0x6C );
	CHECK( chain.ioAccessNeedsStretch( 0x1111, true ) );
	CHECK( !chain.ioAccessNeedsStretch( 0x1111, false ) );
	CHECK( chain.ioAccessUsesWriteBuffer( 0x2222, true ) );
	CHECK( !chain.ioAccessUsesWriteBuffer( 0x2222, false ) );
	CHECK( !chain.dosExtensionEnabled() );
	CHECK_EQ( chain.dosExtensionStatePtr(), &primary.dos );
	CHECK( !chain.simmWindowWritesEnabled() );
	CHECK( chain.interruptRerouteRequested() );

	primary.dos = true;
	CHECK( chain.dosExtensionEnabled() );
	CHECK( *chain.dosExtensionStatePtr() );
}

TEST( reu_chain_preserves_the_cached_live_dos_extension_mapping )
{
	CC64Memory mem;
	PolicyPrimary primary;
	CIOInterceptorChain chain;
	u8 bank1[ 0x10000 ];
	std::memset( bank1, 0, sizeof bank1 );

	chain.attach( &primary, 0 );
	mem.setIOInterceptor( &chain );
	mem.setROMShadow( bank1 );
	mem.reset();
	mem.m_RAM[ 0x1234 ] = 0x11;
	bank1[ 0x1234 ] = 0xA1;

	CHECK_EQ( mem.readFast( 0x1234 ), (u8)0x11 );
	primary.dos = true;
	CHECK_EQ( mem.readFast( 0x1234 ), (u8)0xA1 );
	primary.dos = false;
	CHECK_EQ( mem.readFast( 0x1234 ), (u8)0x11 );
}

TEST( reu_is_reachable_through_the_memory_layer )
{
	CC64Memory mem;
	CREU reu;
	CREUInterceptor reuIO;
	CIOInterceptorChain chain;
	FakeHost host;

	reu.init( REUSIZE_512K );
	reu.attachHost( &host );
	reuIO.attach( &reu );
	// No primary here: this is specifically asking whether the chain delivers
	// to the secondary, which is the slot the REU occupies in the machine.
	chain.attach( 0, &reuIO );
	mem.setIOInterceptor( &chain );

	// Reading the status register through ordinary guest memory access must
	// reach the unit. The size bit is the tell: nothing else in the machine
	// would answer $DF00 with it set.
	const u8 status = mem.read8( 0xDF00 );
	CHECK( ( status & 0x10 ) != 0 );
}

TEST( reu_transfer_driven_entirely_through_guest_writes )
{
	CC64Memory mem;
	CREU reu;
	CREUInterceptor reuIO;
	CIOInterceptorChain chain;
	FakeHost host;

	reu.init( REUSIZE_512K );
	reu.attachHost( &host );
	reuIO.attach( &reu );
	chain.attach( 0, &reuIO );
	mem.setIOInterceptor( &chain );

	for ( u32 i = 0; i < 32; i++ ) host.mem[ 0x0C00 + i ] = (u8)( i + 0x40 );

	// Program and fire using nothing but guest-visible stores, exactly as a
	// program on the machine would.
	mem.write8( 0xDF02, 0x00 );
	mem.write8( 0xDF03, 0x0C );
	mem.write8( 0xDF04, 0x00 );
	mem.write8( 0xDF05, 0x08 );
	mem.write8( 0xDF06, 0x00 );
	mem.write8( 0xDF07, 32 );
	mem.write8( 0xDF08, 0 );
	mem.write8( 0xDF01, 0x90 );		// EXECUTE | no-$FF00 | stash

	CHECK_EQ( reu.transfers(), 1u );
	for ( u32 i = 0; i < 32; i++ )
		CHECK_EQ( reu.peek( 0x000800 + i ), (u8)( i + 0x40 ) );
}

TEST( reu_ff00_trigger_arrives_through_a_plain_ram_write )
{
	// $FF00 is ordinary RAM, so the trigger cannot come through the I/O
	// interceptor. It has to ride the RAM write path, and this proves the hook
	// is on it -- in the shared helper both write paths call, so writeFast and
	// write8 cannot drift apart over it the way they did over sprite pointers.
	CC64Memory mem;
	CREU reu;
	CREUInterceptor reuIO;
	CIOInterceptorChain chain;
	FakeHost host;

	reu.init( REUSIZE_512K );
	reu.attachHost( &host );
	reuIO.attach( &reu );
	chain.attach( 0, &reuIO );
	mem.setIOInterceptor( &chain );

	struct Trampoline
	{
		static void fire( void *ctx ) { ( (CREU *)ctx )->noteFF00Write(); }
	};
	mem.setFF00Hook( &Trampoline::fire, &reu );

	host.mem[ 0x0D00 ] = 0x99;
	mem.write8( 0xDF02, 0x00 );
	mem.write8( 0xDF03, 0x0D );
	mem.write8( 0xDF04, 0x00 );
	mem.write8( 0xDF05, 0x0C );
	mem.write8( 0xDF06, 0x00 );
	mem.write8( 0xDF07, 1 );
	mem.write8( 0xDF08, 0 );
	mem.write8( 0xDF01, 0x80 );		// EXECUTE, waiting for $FF00

	CHECK_EQ( reu.transfers(), 0u );
	mem.write8( 0xFF00, 0x00 );		// the trigger
	CHECK_EQ( reu.transfers(), 1u );
	CHECK_EQ( reu.peek( 0x000C00 ), (u8)0x99 );

	// And again with a value that changes nothing: the REU triggers on the bus
	// cycle, not on a value change, so same-value elimination must not swallow
	// it. This is the case a naive implementation gets wrong.
	mem.write8( 0xDF01, 0x80 );
	mem.write8( 0xFF00, 0x00 );		// identical byte, still a trigger
	CHECK_EQ( reu.transfers(), 2u );
}

TEST( reu_absent_leaves_the_io_window_exactly_as_it_was )
{
	// An unconfigured machine must behave as it did before the unit existed --
	// the chain still stands, but every REU access declines and falls through.
	CC64Memory mem;
	CREU reu;
	CREUInterceptor reuIO;
	CIOInterceptorChain chain;

	reu.init( REUSIZE_NONE );
	reuIO.attach( &reu );
	chain.attach( 0, &reuIO );
	mem.setIOInterceptor( &chain );

	u8 v = 0x5A;
	CHECK( !chain.ioRead( 0xDF00, v ) );
	CHECK_EQ( v, (u8)0x5A );
	CHECK( !chain.ioWrite( 0xDF01, 0x90 ) );
}

// The machine reset must reach the fitted controller, not just the CPU and
// C64 memory. Drive the public register path so the interceptor and FF00 hook
// remain part of the regression.
#include "../../Source/SuperCPU/supercpu.h"
#include "../../Source/Bus/Host/host_bus.h"

namespace {
struct REUResetMachine {
    CHostBus *bus;
    CSuperCPU *machine;
    bool initialized;
    explicit REUResetMachine(SCPUCoreType core)
        : bus(new CHostBus), machine(new CSuperCPU) {
        bus->m_Memory[0xFFFC] = 0;
        bus->m_Memory[0xFFFD] = 0xE0;
        initialized = machine->init(bus, core, SCPU_SIMM_16MB, REUSIZE_512K);
    }
    ~REUResetMachine() { delete machine; delete bus; }
    void program(u8 command) {
        CC64Memory &mem = machine->memory();
        mem.write8(0xDF02, 0); mem.write8(0xDF03, 0x20);
        mem.write8(0xDF04, 0x34); mem.write8(0xDF05, 0x12); mem.write8(0xDF06, 0);
        mem.write8(0xDF07, 1); mem.write8(0xDF08, 0);
        mem.write8(0xDF09, 0xE0); mem.write8(0xDF0A, 0);
        mem.write8(0xDF01, command);
    }
};
}

TEST( machine_reset_cancels_deferred_reu_transfer_and_preserves_expansion_ram )
{
    for (u32 core = SCPU_CORE_6502; core <= SCPU_CORE_65816; ++core) {
        REUResetMachine f(static_cast<SCPUCoreType>(core));
        CHECK(f.initialized);
        if (!f.initialized) continue;
        f.machine->reu().poke(0x1234, 0xC7);
        f.program(0x81); // defer a fetch until the next write to FF00
        const u64 before = f.machine->reu().transfers();
        f.machine->reset();
        CC64Memory &mem = f.machine->memory();
        CHECK_EQ(mem.read8(0xDF01) & 0x80, 0);
        CHECK_EQ(mem.read8(0xDF09) & 0xE0, 0);
        mem.write8(0x2000, 0xA5);
        mem.write8(0xFF00, 0);
        CHECK_EQ(f.machine->reu().transfers(), before);
        CHECK_EQ(mem.read8(0x2000), (u8)0xA5);
        CHECK_EQ(f.machine->reu().peek(0x1234), (u8)0xC7);
        // Reset must leave the adapter and host connection usable.
        f.program(0x81);
        mem.write8(0xFF00, 0);
        CHECK_EQ(f.machine->reu().transfers(), before + 1);
        CHECK_EQ(mem.read8(0x2000), (u8)0xC7);
    }
}

TEST( machine_reset_clears_reu_event_status_and_registers )
{
    for (u32 core = SCPU_CORE_6502; core <= SCPU_CORE_65816; ++core) {
        for (u32 fault = 0; fault < 2; ++fault) {
            REUResetMachine f(static_cast<SCPUCoreType>(core));
            CHECK(f.initialized);
            if (!f.initialized) continue;
            f.machine->reu().poke(0x1234, 0xC7);
            f.program(fault ? 0x93 : 0x91); // verify fault or completed fetch
            f.machine->reset();
            CC64Memory &mem = f.machine->memory();
            CHECK_EQ(mem.read8(0xDF00) & 0xE0, 0);
            CHECK_EQ(mem.read8(0xDF09) & 0xE0, 0);
            CHECK_EQ(mem.read8(0xDF02), (u8)0);
            CHECK_EQ(mem.read8(0xDF03), (u8)0);
            CHECK_EQ(f.machine->reu().peek(0x1234), (u8)0xC7);
        }
    }
}

// K550 (CODEX review): an enabled completion interrupt has to reach the CPU,
// not just the status register, and reading $DF00 has to release it.
TEST( machine_reu_completion_irq_reaches_the_cpu_and_status_read_releases_it )
{
    for (u32 core = SCPU_CORE_6502; core <= SCPU_CORE_65816; ++core) {
        REUResetMachine f(static_cast<SCPUCoreType>(core));
        CHECK(f.initialized);
        if (!f.initialized) continue;
        CC64Memory &mem = f.machine->memory();
        f.machine->reu().poke(0x1234, 0xC7);
        CHECK(!mem.irqFast());
        f.program(0x91); // immediate fetch, IRQ enabled on end of block
        CHECK_EQ(mem.read8(0x2000), (u8)0xC7);
        CHECK(mem.irqFast());
        CHECK(mem.irqAsserted());
        CHECK_EQ(mem.read8(0xDF00) & 0x80, 0x80);
        CHECK(!mem.irqFast());
        // A reset with the interrupt pending releases the line as well.
        f.program(0x91);
        CHECK(mem.irqFast());
        f.machine->reset();
        CHECK(!mem.irqFast());
    }
}

// K550 (CODEX review): REU DMA at $0000/$0001 is the RAM under the 6510 port.
TEST( machine_reu_dma_at_the_cpu_port_addresses_does_not_touch_the_port )
{
    for (u32 core = SCPU_CORE_6502; core <= SCPU_CORE_65816; ++core) {
        REUResetMachine f(static_cast<SCPUCoreType>(core));
        CHECK(f.initialized);
        if (!f.initialized) continue;
        CC64Memory &mem = f.machine->memory();
        mem.write8(0x0000, 0x2F); mem.write8(0x0001, 0x37);
        const u8 ddr = mem.read8(0x0000), port = mem.read8(0x0001);
        const u8 basic = mem.read8(0xA000);
        // Seed the cells under the port, then stash two bytes from $0000.
        mem.dmaWrite8(0x0000, 0xA1); mem.dmaWrite8(0x0001, 0xB2);
        CHECK_EQ(mem.read8(0x0000), ddr);
        CHECK_EQ(mem.read8(0x0001), port);
        mem.write8(0xDF02, 0); mem.write8(0xDF03, 0);
        mem.write8(0xDF04, 0x00); mem.write8(0xDF05, 0x30); mem.write8(0xDF06, 0);
        mem.write8(0xDF07, 2); mem.write8(0xDF08, 0);
        mem.write8(0xDF09, 0); mem.write8(0xDF0A, 0);
        mem.write8(0xDF01, 0x90); // immediate stash
        CHECK_EQ(f.machine->reu().peek(0x3000), (u8)0xA1);
        CHECK_EQ(f.machine->reu().peek(0x3001), (u8)0xB2);
        // Fetch $FF/$00 over $0000/$0001: the machine must not rebank.
        f.machine->reu().poke(0x3000, 0xFF); f.machine->reu().poke(0x3001, 0x00);
        mem.write8(0xDF02, 0); mem.write8(0xDF03, 0);
        mem.write8(0xDF04, 0x00); mem.write8(0xDF05, 0x30); mem.write8(0xDF06, 0);
        mem.write8(0xDF07, 2); mem.write8(0xDF08, 0);
        mem.write8(0xDF01, 0x91); // immediate fetch
        CHECK_EQ(mem.read8(0x0000), ddr);
        CHECK_EQ(mem.read8(0x0001), port);
        CHECK_EQ(mem.read8(0xA000), basic);
        CHECK_EQ(mem.dmaRead8(0x0000), (u8)0xFF);
        CHECK_EQ(mem.dmaRead8(0x0001), (u8)0x00);
    }
}

// K552 (CODEX K551 review): the controller is deselected during its own DMA.
TEST( machine_reu_dma_over_its_own_registers_does_not_touch_them )
{
    for (u32 core = SCPU_CORE_6502; core <= SCPU_CORE_65816; ++core) {
        REUResetMachine f(static_cast<SCPUCoreType>(core));
        CHECK(f.initialized);
        if (!f.initialized) continue;
        CC64Memory &mem = f.machine->memory();
        f.machine->reu().poke(0x1234, 0xC7);
        f.program(0x91);                 // leaves the completion IRQ pending
        CHECK(mem.irqFast());
        // Stash one byte whose C64 address is the status register.
        mem.write8(0xDF09, 0);
        mem.write8(0xDF02, 0x00); mem.write8(0xDF03, 0xDF);
        mem.write8(0xDF04, 0x00); mem.write8(0xDF05, 0x40); mem.write8(0xDF06, 0);
        mem.write8(0xDF07, 1); mem.write8(0xDF08, 0);
        mem.write8(0xDF01, 0x90);
        CHECK(mem.irqFast());
        CHECK_EQ(mem.read8(0xDF00) & 0x80, 0x80);
        CHECK(!mem.irqFast());
        // Fetch one byte onto the C64 address register, with autoload: the
        // shadow it reloads from must still be what the program wrote.
        f.machine->reu().poke(0x4100, 0x55);
        mem.write8(0xDF02, 0x02); mem.write8(0xDF03, 0xDF);
        mem.write8(0xDF04, 0x00); mem.write8(0xDF05, 0x41); mem.write8(0xDF06, 0);
        mem.write8(0xDF07, 1); mem.write8(0xDF08, 0);
        mem.write8(0xDF01, 0xB1);
        CHECK_EQ(mem.read8(0xDF02), (u8)0x02);
        CHECK_EQ(mem.read8(0xDF03), (u8)0xDF);
    }
}

// K552 (CODEX K551 review): a transfer holds the bus one C64 cycle per byte
// (two for a swap) and the machine's clock must show it.
TEST( machine_reu_transfer_time_reaches_the_c64_clock )
{
    for (u32 core = SCPU_CORE_6502; core <= SCPU_CORE_65816; ++core) {
        for (u32 swap = 0; swap < 2; ++swap) {
            REUResetMachine f(static_cast<SCPUCoreType>(core));
            CHECK(f.initialized);
            if (!f.initialized) continue;
            CC64Memory &mem = f.machine->memory();
            mem.write8(0xDF02, 0x00); mem.write8(0xDF03, 0x40);
            mem.write8(0xDF04, 0x00); mem.write8(0xDF05, 0x00); mem.write8(0xDF06, 0);
            mem.write8(0xDF07, 0x00); mem.write8(0xDF08, 0x10);   // 4096 bytes
            mem.write8(0xDF09, 0); mem.write8(0xDF0A, 0);
            const u64 before = mem.emuNow();
            mem.write8(0xDF01, swap ? 0x92 : 0x90);
            const u64 elapsed = mem.emuNow() - before;
            const u64 want = swap ? 8192u : 4096u;
            CHECK(elapsed >= want);
            CHECK(elapsed < want + 64);
            CHECK_EQ(f.machine->reu().lastTransferCycles(), (u32)want);
        }
    }
}
