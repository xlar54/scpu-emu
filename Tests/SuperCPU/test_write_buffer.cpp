/*
   SCPU-EMU - write buffer / VIC mirroring tests.

   Bus bandwidth is the scarce resource in this design, so these tests assert on
   the exact number of bus cycles a workload costs, not just on correctness.
*/
#include "../test_framework.h"
#include "../../Source/SuperCPU/write_buffer.h"
#include "../../Source/Bus/Host/host_bus.h"

struct WBFixture
{
	CHostBus     bus;
	CWriteBuffer wb;
	u8           ram[ 0x10000 ];

	WBFixture()
	{
		std::memset( ram, 0, sizeof( ram ) );
		wb.attach( &bus, ram );
		bus.resetStats();
	}

	void poke( u16 addr, u8 v ) { ram[ addr ] = v; wb.onRamWrite( addr, v ); }
};

TEST( writebuf_flush_pushes_current_values )
{
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );

	f.poke( 0x0400, 0x41 );
	f.poke( 0x0401, 0x42 );

	CHECK_EQ( f.wb.pending(), 2 );
	CHECK_EQ( f.bus.m_Cycles, 0 );		// nothing on the bus yet

	f.wb.flush();

	CHECK_EQ( f.bus.m_Memory[ 0x0400 ], 0x41 );
	CHECK_EQ( f.bus.m_Memory[ 0x0401 ], 0x42 );
	CHECK_EQ( f.bus.m_Cycles, 2 );
	CHECK_EQ( f.wb.pending(), 0 );
}

TEST( writebuf_coalesces_repeated_writes_to_one_address )
{
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );

	// A loop hammering one address -- the pathological case for a naive FIFO.
	for ( int i = 0; i < 1000; i++ )
		f.poke( 0x0400, (u8)i );

	CHECK_EQ( f.wb.pending(), 1 );
	f.wb.flush();

	CHECK_EQ( f.bus.m_Cycles, 1 );					// 1000 writes, one bus cycle
	CHECK_EQ( f.bus.m_Memory[ 0x0400 ], (u8)999 );	// and the final value wins
	CHECK_EQ( f.wb.m_WritesCoalesced, 999 );
}

TEST( writebuf_counts_pending_and_writes_in_one_passive_range )
{
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );
	f.wb.beginRangeWriteCount( 0x0400, 1024 );

	f.poke( 0x0400, 0x11 );
	f.poke( 0x0401, 0x22 );
	f.poke( 0x0400, 0x33 );	// accepted again, coalesced once
	f.poke( 0x0800, 0x44 );	// outside the diagnostic matrix

	u64 accepted = 0, coalesced = 0;
	f.wb.endRangeWriteCount( accepted, coalesced );
	CHECK_EQ( accepted, 3 );
	CHECK_EQ( coalesced, 1 );
	CHECK_EQ( f.wb.pending(), 3 );
	CHECK_EQ( f.wb.pendingInRange( 0x0400, 1024 ), 2 );
	CHECK( f.wb.hasPendingInRange( 0x0400, 1024 ) );

	f.wb.flushRangeUpTo( 0x0400, 1024, 1 );
	CHECK_EQ( f.wb.pendingInRange( 0x0400, 1024 ), 1 );
	f.wb.flushRangeUpTo( 0x0400, 1024, 8 );
	CHECK_EQ( f.wb.pendingInRange( 0x0400, 1024 ), 0 );
	CHECK_EQ( f.wb.pending(), 1 );
}

TEST( writebuf_ordinary_coalescing_keeps_its_fifo_position )
{
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );
	f.bus.m_Memory[ 0x0400 ] = 0xA0;
	f.bus.m_Memory[ 0x0401 ] = 0xA1;

	f.poke( 0x0400, 0x10 );
	f.poke( 0x0401, 0x20 );
	f.poke( 0x0400, 0x30 );	// ordinary data coalesces in place

	CHECK_EQ( f.wb.pending(), 2 );
	CHECK_EQ( f.wb.m_WritesCoalesced, 1 );
	f.wb.flushUpTo( 1 );

	CHECK_EQ( f.bus.m_Memory[ 0x0400 ], 0x30 );
	CHECK_EQ( f.bus.m_Memory[ 0x0401 ], 0xA1 );
	CHECK_EQ( f.wb.pending(), 1 );
}

TEST( writebuf_rewritten_sprite_pointer_moves_behind_queued_sprite_data )
{
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );
	static const u16 pointer = 0x07F8;	// final eight bytes of screen $0400
	static const u16 sprite  = 0x2000;

	// The pointer was dirtied before this update began and therefore starts at
	// the queue head. Its physical value represents the sprite currently shown.
	f.bus.m_Memory[ pointer ] = 0x44;
	f.poke( pointer, 0x80 );

	for ( u32 i = 0; i < 63; i++ )
		f.poke( (u16)( sprite + i ), (u8)( 0x40 + i ) );

	// Coalescing the commit byte in place would put $81 ahead of all 63 data
	// bytes. It must retain one dirty entry but move that entry to the tail.
	f.poke( pointer, 0x81 );
	CHECK_EQ( f.wb.pending(), 64 );
	CHECK_EQ( f.wb.m_WritesCoalesced, 1 );

	f.wb.flushUpTo( 63 );
	for ( u32 i = 0; i < 63; i++ )
		CHECK_EQ( f.bus.m_Memory[ sprite + i ], (u8)( 0x40 + i ) );
	CHECK_EQ( f.bus.m_Memory[ pointer ], 0x44 );	// commit has not landed yet
	CHECK_EQ( f.wb.pending(), 1 );

	f.wb.flushUpTo( 1 );
	CHECK_EQ( f.bus.m_Memory[ pointer ], 0x81 );
	CHECK_EQ( f.wb.pending(), 0 );
}

TEST( writebuf_screen_clear_costs_one_cycle_per_byte )
{
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );

	for ( u16 a = 0x0400; a < 0x07E8; a++ )
		f.poke( a, 0x20 );

	f.wb.flush();
	CHECK_EQ( f.bus.m_Cycles, 1000 );
}

TEST( writebuf_default_mode_skips_zero_page_and_stack )
{
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_DEFAULT );

	CHECK( !f.wb.shouldMirror( 0x0000 ) );
	CHECK( !f.wb.shouldMirror( 0x00FF ) );
	CHECK( !f.wb.shouldMirror( 0x01FF ) );	// stack
	CHECK(  f.wb.shouldMirror( 0x0200 ) );
	CHECK(  f.wb.shouldMirror( 0x0400 ) );

	f.poke( 0x00FE, 0xAA );		// heavy zero-page traffic, never mirrored
	f.poke( 0x0400, 0xBB );
	f.wb.flush();

	CHECK_EQ( f.bus.m_Cycles, 1 );
	CHECK_EQ( f.wb.m_WritesSkipped, 1 );
}

TEST( writebuf_basic_mode_mirrors_only_the_screen )
{
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_BASIC );

	CHECK(  f.wb.shouldMirror( 0x0400 ) );
	CHECK(  f.wb.shouldMirror( 0x07FF ) );
	CHECK( !f.wb.shouldMirror( 0x0800 ) );	// BASIC program text
	CHECK( !f.wb.shouldMirror( 0x2000 ) );	// a bitmap the VIC is not pointed at
}

TEST( writebuf_vic_bank_modes_cover_the_right_quarter )
{
	WBFixture f;

	f.wb.setOptMode( SCPU_OPT_VICBANK0 );
	CHECK(  f.wb.shouldMirror( 0x3FFF ) );
	CHECK( !f.wb.shouldMirror( 0x4000 ) );

	f.wb.setOptMode( SCPU_OPT_VICBANK1 );
	CHECK( !f.wb.shouldMirror( 0x3FFF ) );
	CHECK(  f.wb.shouldMirror( 0x4000 ) );
	CHECK(  f.wb.shouldMirror( 0x7FFF ) );

	// Bank 2 is the GEOS setting.
	f.wb.setOptMode( SCPU_OPT_VICBANK2 );
	CHECK(  f.wb.shouldMirror( 0x8000 ) );
	CHECK(  f.wb.shouldMirror( 0xBFFF ) );
	CHECK( !f.wb.shouldMirror( 0xC000 ) );

	f.wb.setOptMode( SCPU_OPT_VICBANK3 );
	CHECK(  f.wb.shouldMirror( 0xC000 ) );
	CHECK(  f.wb.shouldMirror( 0xFFFF ) );
}

TEST( writebuf_full_optimization_mirrors_nothing )
{
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_FULL );

	for ( u16 a = 0x0400; a < 0x0800; a++ )
		f.poke( a, 0x20 );

	f.wb.flush();
	CHECK_EQ( f.bus.m_Cycles, 0 );
	CHECK_EQ( f.wb.pending(), 0 );
}

TEST( writebuf_none_mode_includes_zero_page )
{
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );

	CHECK( f.wb.shouldMirror( 0x0000 ) );
	CHECK( f.wb.shouldMirror( 0x01FF ) );
}

TEST( writebuf_mode_change_defers_old_policy_writes_without_changing_their_value )
{
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );

	f.poke( 0x8000, 0x11 );
	CHECK_EQ( f.wb.pending(), 1 );

	// A policy change must not emit an arbitrary-raster burst. The old-policy
	// write stays queued for the scheduler instead.
	f.wb.setOptMode( SCPU_OPT_BASIC );
	CHECK_EQ( f.wb.pending(), 1 );
	CHECK_EQ( f.bus.m_Cycles, 0 );

	// This later write is excluded by BASIC mode. It must not replace the value
	// accepted while NONE was active merely because both share shadow RAM.
	f.poke( 0x8000, 0x22 );
	f.wb.flush();
	CHECK_EQ( f.bus.m_Memory[ 0x8000 ], 0x11 );
}

TEST( writebuf_discard_drops_pending_data_without_bus_traffic )
{
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );
	f.poke( 0x0400, 0x41 );
	f.poke( 0x0401, 0x42 );

	f.wb.discard();

	CHECK_EQ( f.wb.pending(), 0 );
	CHECK_EQ( f.bus.m_Cycles, 0 );
}

TEST( writebuf_holds_the_whole_address_space_without_auto_flushing )
{
	// The buffer used to auto-flush every 4096 distinct writes. The KERNAL's
	// RAM test alone touches ~38000 addresses, so that fired repeatedly at
	// arbitrary raster positions -- precisely the unscheduled bulk traffic that
	// corrupts VIC-II fetches. The dirty set now spans all 64K and nothing is
	// sent until someone asks.
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );

	for ( u32 a = 0x0200; a <= 0xFFFF; a++ )
		f.poke( (u16)a, (u8)a );

	// Everything from $0200 up, less the 4096 bytes of $D000-$DFFF, which are
	// chip registers on the real machine and are never mirrored.
	CHECK_EQ( f.wb.pending(), ( 0xFFFF - 0x0200 + 1 ) - 0x1000 );
	CHECK_EQ( f.bus.m_Cycles, 0 );		// nothing went out on its own
	CHECK_EQ( f.wb.m_Flushes, 0 );
}

TEST( writebuf_flush_up_to_bounds_the_transfer )
{
	// The raster-scheduled path only has the border and vertical blank to work
	// in, so it must be able to send part of the queue and stop.
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );

	for ( u32 i = 0; i < 3000; i++ )
		f.poke( (u16)( 0x0400 + i ), (u8)i );

	CHECK_EQ( f.wb.pending(), 3000 );

	u32 left = f.wb.flushUpTo( 1000 );
	CHECK_EQ( left, 2000 );
	CHECK_EQ( f.bus.m_Cycles, 1000 );

	left = f.wb.flushUpTo( 1000 );
	CHECK_EQ( left, 1000 );
	CHECK_EQ( f.bus.m_Cycles, 2000 );

	// Asking for more than remains drains it and reports empty.
	left = f.wb.flushUpTo( 99999 );
	CHECK_EQ( left, 0 );
	CHECK( f.wb.empty() );
	CHECK_EQ( f.bus.m_Cycles, 3000 );

	// Every byte arrived, and with the right value.
	for ( u32 i = 0; i < 3000; i++ )
		CHECK_EQ( f.bus.m_Memory[ 0x0400 + i ], (u8)i );
}

TEST( writebuf_flush_up_to_zero_sends_nothing )
{
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );
	f.poke( 0x0400, 0x41 );

	CHECK_EQ( f.wb.flushUpTo( 0 ), 1 );
	CHECK_EQ( f.bus.m_Cycles, 0 );
	CHECK_EQ( f.wb.pending(), 1 );
}

TEST( writebuf_none_then_default_restores_zp_exclusion )
{
	// Regression: NONE used to latch m_ExcludeZPStack = false, so switching
	// back to DEFAULT kept mirroring page 0 and 1 -- which is precisely what
	// DEFAULT is defined not to do.
	WBFixture f;

	f.wb.setOptMode( SCPU_OPT_DEFAULT );
	CHECK( !f.wb.shouldMirror( 0x00FE ) );

	f.wb.setOptMode( SCPU_OPT_NONE );
	CHECK( f.wb.shouldMirror( 0x00FE ) );

	f.wb.setOptMode( SCPU_OPT_DEFAULT );
	CHECK( !f.wb.shouldMirror( 0x00FE ) );		// must be excluded again
	CHECK( !f.wb.shouldMirror( 0x01FF ) );
	CHECK(  f.wb.shouldMirror( 0x0400 ) );
}

TEST( writebuf_mirrors_io_window_only_after_physical_map_is_prepared )
{
	// The fail-safe default rejects the window: on an ordinary $01=$37 host a
	// mirrored byte would land on an actual register. A stray $D011 clears DEN;
	// a stray $DD00 moves the VIC bank.
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );		// the most permissive policy

	CHECK( !f.wb.shouldMirror( 0xD000 ) );
	CHECK( !f.wb.shouldMirror( 0xD011 ) );	// display enable / raster compare
	CHECK( !f.wb.shouldMirror( 0xD018 ) );	// screen + charset pointers
	CHECK( !f.wb.shouldMirror( 0xD400 ) );	// SID
	CHECK( !f.wb.shouldMirror( 0xD800 ) );	// colour RAM
	CHECK( !f.wb.shouldMirror( 0xDD00 ) );	// CIA2 port A - the VIC bank select
	CHECK( !f.wb.shouldMirror( 0xDFFF ) );

	// Either side of the window is still mirrored.
	CHECK( f.wb.shouldMirror( 0xCFFF ) );
	CHECK( f.wb.shouldMirror( 0xE000 ) );

	// And nothing gets through even if written.
	f.poke( 0xD011, 0x00 );
	f.poke( 0xDD00, 0x00 );
	f.wb.flush();
	CHECK_EQ( f.bus.m_Cycles, 0 );
	CHECK( f.wb.m_IOWindowSuppressed >= 2 );

	// Once the physical bus proves its $01=$34 + per-access /GAME mapping, the
	// same addresses denote DRAM for mirror delivery. Genuine I/O never enters
	// this sink: CC64Memory routes it directly through IC64Bus::write().
	f.wb.setRAMUnderIOAccessible( true );
	CHECK( f.wb.ramUnderIOAccessible() );
	CHECK( f.wb.shouldMirror( 0xD000 ) );
	CHECK( f.wb.shouldMirror( 0xD011 ) );
	CHECK( f.wb.shouldMirror( 0xD400 ) );
	CHECK( f.wb.shouldMirror( 0xD800 ) );
	CHECK( f.wb.shouldMirror( 0xDD00 ) );
	CHECK( f.wb.shouldMirror( 0xDFFF ) );

	f.bus.resetStats();
	f.poke( 0xD011, 0x5A );
	f.poke( 0xDD00, 0xA5 );
	f.wb.flush();
	CHECK_EQ( f.bus.m_Memory[ 0xD011 ], 0x5A );
	CHECK_EQ( f.bus.m_Memory[ 0xDD00 ], 0xA5 );
	CHECK_EQ( f.bus.m_Cycles, 2 );
}

TEST( writebuf_partial_flush_cannot_starve_old_entries )
{
	// The regression that showed as a half-frozen screen on real hardware. A
	// scrolling PRINT loop re-dirties the whole screen faster than the border
	// windows drain it; with the queue flushed newest-first, the OLDEST entries
	// never went out at all, and their screen cells stayed at whatever the C64
	// held minutes earlier. Oldest-first delivery is the property under test:
	// every dirty byte must reach the machine in bounded time.
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );

	// Dirty $0400-$04FF once, then keep re-dirtying $0500-$05FF while draining
	// in small budgets -- the re-dirtied range plays the scrolling program.
	for ( u32 a = 0x0400; a < 0x0500; a++ ) f.poke( (u16)a, 0x11 );

	for ( int round = 0; round < 32; round++ )
	{
		for ( u32 a = 0x0500; a < 0x0600; a++ ) f.poke( (u16)a, (u8)round );
		f.wb.flushUpTo( 64 );	// far less than the dirty set per round
	}

	// The original block was queued first, so it must have drained long ago.
	for ( u32 a = 0x0400; a < 0x0500; a++ )
		CHECK_EQ( f.bus.m_Memory[ a ], 0x11 );
}

TEST( writebuf_same_value_writes_are_eliminated_only_once_synced )
{
	// Programs re-render unconditionally: 3D Pool rewrites ~44K bytes per
	// frame on a completely static screen, and echoing the identical bytes
	// onto the bus mid-display was pure collision exposure for sprite DMA.
	// A write whose value real DRAM already holds queues nothing -- but ONLY
	// once this buffer has delivered that address, because after attach or
	// discard the shadow and real DRAM diverge wholesale and an eliminated
	// write would leave stale DRAM on screen forever.
	CHostBus bus;
	u8 ram[ 0x10000 ] = { 0 };
	CWriteBuffer wb;
	wb.attach( &bus, ram );
	wb.setOptMode( SCPU_OPT_NONE );

	// Not yet delivered: even a same-value write must queue.
	CHECK_EQ( ram[ 0x2000 ], 0 );
	wb.onRamWrite( 0x2000, 0 );			// value == shadow, but unsynced
	ram[ 0x2000 ] = 0;
	CHECK_EQ( wb.pending(), 1u );
	wb.flush();
	CHECK_EQ( wb.pending(), 0u );

	// Delivered once: an identical rewrite now queues nothing...
	wb.onRamWrite( 0x2000, 0 );
	CHECK_EQ( wb.pending(), 0u );
	CHECK_EQ( wb.m_WritesEliminated, 1u );

	// ...while a changed value still queues normally.
	wb.onRamWrite( 0x2000, 7 );
	ram[ 0x2000 ] = 7;
	CHECK_EQ( wb.pending(), 1u );

	// Pending address: rewriting the OLD value must still coalesce into the
	// queue (DRAM will not match shadow until the flush).
	wb.onRamWrite( 0x2000, 7 );
	CHECK_EQ( wb.pending(), 1u );
	wb.flush();

	// discard() (reset) forgets sync: elimination is off again until the
	// address is delivered under the new program.
	wb.discard();
	wb.onRamWrite( 0x2000, 7 );			// same value as shadow AND real DRAM
	ram[ 0x2000 ] = 7;
	CHECK_EQ( wb.pending(), 1u );
	wb.flush();

	// A policy-skipped write diverges shadow from DRAM, so it must disarm
	// elimination for that address. 3D Pool: shapes staged at $0200-$03FF
	// under a restrictive optimisation mode, then rewritten with the same
	// values under a permissive one -- without the disarm those rewrites were
	// eliminated and the balls stayed garbage in real DRAM forever.
	wb.setOptMode( SCPU_OPT_VICBANK1 );	// $4000-$7FFF only: $2000 excluded
	wb.onRamWrite( 0x2000, 9 );			// skipped; shadow moves on without DRAM
	ram[ 0x2000 ] = 9;
	CHECK_EQ( wb.pending(), 0u );
	wb.setOptMode( SCPU_OPT_NONE );		// back to everything
	wb.onRamWrite( 0x2000, 9 );			// same value as shadow -- MUST queue
	CHECK_EQ( wb.pending(), 1u );
	wb.flush();
	CHECK_EQ( bus.m_Memory[ 0x2000 ], 9 );
}

TEST( writebuf_resync_sweep_converges_dram_to_shadow )
{
	// Real DRAM is write-only from the Pi, so shadow==DRAM can only be
	// re-established, never verified. The sweep walks the mirrored range
	// delivering clean shadow bytes; divergence from any source -- boot-era
	// policy skips, optimisation-mode switches, a glitched burst -- heals
	// within a bounded number of calls instead of persisting forever.
	CHostBus bus;
	u8 ram[ 0x10000 ];
	for ( u32 i = 0; i < 0x10000; i++ ) ram[ i ] = (u8)( i * 7 );
	CWriteBuffer wb;
	wb.attach( &bus, ram );
	wb.setOptMode( SCPU_OPT_NONE );		// full range, no exclusions

	// DRAM starts divergent everywhere. Sweep in chunks until one full lap.
	for ( u32 i = 0; i < 0x10000 / 512; i++ )
		wb.resyncSweep( 512 );

	u32 diffs = 0;
	for ( u32 a = 0; a < 0x10000; a++ )
	{
		if ( ( a & 0xF000 ) == 0xD000 ) continue;	// I/O window never swept
		if ( ram[ a ] != bus.m_Memory[ a ] ) diffs++;
	}
	CHECK_EQ( diffs, 0u );

	// A dirty address is owned by its pending value: the sweep must not
	// deliver the shadow byte underneath it.
	bus.resetStats();
	wb.onRamWrite( 0x8000, 0x11 );
	ram[ 0x8000 ] = 0x11;
	const u8 before = bus.m_Memory[ 0x8000 ];
	for ( u32 i = 0; i < 0x10000 / 512; i++ )
		wb.resyncSweep( 512 );
	CHECK_EQ( bus.m_Memory[ 0x8000 ], before );	// untouched by the sweep
	wb.flush();
	CHECK_EQ( bus.m_Memory[ 0x8000 ], 0x11 );	// delivered by the queue
}

TEST( writebuf_display_scrub_uses_measured_mask_and_matrix_bitmap_cadence )
{
	CHostBus bus;
	u8 ram[ 0x10000 ];
	for ( u32 i = 0; i < 0x10000; i++ ) ram[ i ] = (u8)( i ^ 0x5A );
	CWriteBuffer wb;
	wb.attach( &bus, ram );
	wb.setOptMode( SCPU_OPT_NONE );
	bus.resetStats();
	bus.m_LogEnabled = true;
	bus.clearLog();

	// One matrix installment followed by eight bitmap installments is one
	// cadence group. Every emitted address must satisfy A1=0/A3=1.
	for ( u32 i = 0; i < 9; i++ )
		CHECK_EQ( wb.resyncDisplayed( 0x0400, 0x2000, 64, true ), 64u );

	CHECK_EQ( bus.m_BurstWrites, 576u );
	CHECK_EQ( bus.m_LogCount, 576u );
	CHECK_EQ( wb.m_DisplayScrubBytes, 576u );
	CHECK_EQ( wb.m_DisplayScrubMatrixBytes, 64u );
	CHECK_EQ( wb.m_DisplayScrubBitmapBytes, 512u );
	for ( u32 i = 0; i < bus.m_LogCount; i++ )
	{
		CHECK_EQ( bus.m_Log[ i ].op, (u8)HOSTOP_BURST_WRITE );
		CHECK_EQ( bus.m_Log[ i ].addr & 0x000A, 0x0008 );
		CHECK_EQ( bus.m_Log[ i ].value, ram[ bus.m_Log[ i ].addr ] );
	}
}

TEST( writebuf_display_scrub_skips_dirty_and_supports_full_coverage )
{
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );
	for ( u32 i = 0; i < 0x10000; i++ ) f.ram[ i ] = (u8)( i * 3u );

	// $0408 is in the measured mask, but the pending queue owns it. Scrub must
	// leave physical memory alone until the queued value is flushed.
	f.bus.m_Memory[ 0x0408 ] = 0xA5;
	f.poke( 0x0408, 0x37 );
	CHECK_EQ( f.wb.resyncDisplayed( 0x0400, 0xFFFFFFFF, 64, true ), 64u );
	CHECK_EQ( f.bus.m_Memory[ 0x0408 ], 0xA5 );
	CHECK_EQ( f.wb.pending(), 1u );
	f.wb.flush();
	CHECK_EQ( f.bus.m_Memory[ 0x0408 ], 0x37 );

	// Full-coverage fallback is deliberately not restricted by the empirical
	// mask. A fresh buffer begins at the first byte of the matrix.
	CHostBus bus2;
	CWriteBuffer wb2;
	wb2.attach( &bus2, f.ram );
	wb2.setOptMode( SCPU_OPT_NONE );
	bus2.m_LogEnabled = true;
	bus2.clearLog();
	CHECK_EQ( wb2.resyncDisplayed( 0x0400, 0xFFFFFFFF, 64, false ), 64u );
	CHECK_EQ( bus2.m_Log[ 0 ].addr, 0x0400 );
	CHECK_EQ( bus2.m_Log[ 1 ].addr, 0x0401 );
}

TEST( writebuf_display_scrub_covers_charset_sprites_and_samples_controls )
{
	CHostBus bus;
	u8 ram[ 0x10000 ] = { 0 };
	u64 hot[ 1024 / 64 ] = { 0 };
	CWriteBuffer wb;
	wb.attach( &bus, ram );
	wb.setOptMode( SCPU_OPT_NONE );
	wb.attachHotShapeBlocks( hot );

	// Enabled sprite shape block $3000-$303F joins matrix + 2K charset.
	hot[ 0xC0 >> 6 ] |= 1ULL << ( 0xC0 & 63 );
	for ( u32 a = 0; a < 0x10000; a++ ) ram[ a ] = (u8)( a ^ 0xA5 );

	// One matrix slot, two charset slots and one sprite slot at 32 bytes each.
	for ( u32 i = 0; i < 3; i++ )
		CHECK_EQ( wb.resyncDisplayed( 0x0400, 0x2000, 2048,
		                                  32, true, true, false ), 32u );
	CHECK_EQ( wb.resyncDisplayed( 0x0400, 0x2000, 2048,
		                                32, true, true, false ), 16u );
	CHECK_EQ( wb.m_DisplayScrubMatrixBytes, 32u );
	CHECK_EQ( wb.m_DisplayScrubCharsetBytes, 64u );
	CHECK_EQ( wb.m_DisplayScrubSpriteBytes, 16u );

	// A control sample observes but does not repair physical divergence.
	CWriteBuffer sample;
	sample.attach( &bus, ram );
	sample.setOptMode( SCPU_OPT_NONE );
	for ( u32 a = 0x0400; a < 0x0800; a++ ) bus.m_Memory[ a ] = ram[ a ];
	bus.m_Memory[ 0x0408 ] = (u8)( ram[ 0x0408 ] ^ 1 );
	CHECK_EQ( sample.resyncDisplayed( 0x0400, 0xFFFFFFFF, 0,
		                                32, true, false, true ), 0u );
	CHECK_EQ( sample.m_DisplayScrubSampled[ 0 ], 32u );
	CHECK_EQ( sample.m_DisplayScrubMismatches[ 0 ], 1u );
	CHECK( bus.m_Memory[ 0x0408 ] != ram[ 0x0408 ] );

	// Reattach resets the cursor; sampled repair counts and restores the byte.
	sample.attach( &bus, ram );
	CHECK_EQ( sample.resyncDisplayed( 0x0400, 0xFFFFFFFF, 0,
		                                32, true, true, true ), 32u );
	CHECK_EQ( bus.m_Memory[ 0x0408 ], ram[ 0x0408 ] );
}

TEST( writebuf_hot_shape_blocks_wait_for_the_border )
{
	// A re-rendered sprite shape must reach real DRAM whole. The render
	// passes through a cleared/partial transient, and at queue latency that
	// transient would sit in DRAM for milliseconds -- the VIC fetches shapes
	// on the sprite's own display lines and shows it as a torn, flickering
	// sprite. So bytes in ACTIVE shape blocks are delivered only by border
	// drains (deferHot=false). It must skip the shape and continue with cold
	// traffic, or a hot byte at the head would starve the entire mirror queue.
	CHostBus bus;
	u8 ram[ 0x10000 ] = { 0 };
	u64 hot[ 1024 / 64 ] = { 0 };
	CWriteBuffer wb;
	wb.attach( &bus, ram );
	wb.setOptMode( SCPU_OPT_NONE );
	wb.attachHotShapeBlocks( hot );

	// Block 64 ($1000-$103F) is an active shape block.
	hot[ 64 >> 6 ] |= 1ULL << ( 64 & 63 );

	// Queue: two cold bytes, one hot byte, one more cold byte -- FIFO order.
	wb.onRamWrite( 0x2000, 0x11 ); ram[ 0x2000 ] = 0x11;
	wb.onRamWrite( 0x2001, 0x22 ); ram[ 0x2001 ] = 0x22;
	wb.onRamWrite( 0x1010, 0x33 ); ram[ 0x1010 ] = 0x33;	// hot
	wb.onRamWrite( 0x3000, 0x44 ); ram[ 0x3000 ] = 0x44;
	CHECK_EQ( wb.pending(), 4u );

	// Display drain: skips the hot byte but still delivers both cold regions.
	wb.flushUpToPolicy( 64, true );
	CHECK_EQ( bus.m_Memory[ 0x2000 ], 0x11 );
	CHECK_EQ( bus.m_Memory[ 0x2001 ], 0x22 );
	CHECK( bus.m_Memory[ 0x1010 ] != 0x33 );
	CHECK_EQ( bus.m_Memory[ 0x3000 ], 0x44 );
	CHECK_EQ( wb.pending(), 1u );

	// Border drain delivers the deferred hot block.
	wb.flushUpToPolicy( 64, false );
	CHECK_EQ( bus.m_Memory[ 0x1010 ], 0x33 );
	CHECK_EQ( wb.pending(), 0u );
}

TEST( writebuf_visible_drain_skips_screen_and_keeps_making_progress )
{
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );

	// The whole active matrix can remain dirty in a scroller. A matrix byte at
	// the FIFO head must not prevent later character/sprite/general RAM traffic
	// from using the display-time ration.
	for ( u32 i = 0; i < SCPU_VIC_MATRIX_BYTES; i++ )
		f.poke( (u16)( 0x7400 + i ), (u8)( i ^ 0x5A ) );
	f.poke( 0x2000, 0x11 );
	f.poke( 0x2001, 0x22 );

	f.wb.flushUpToPolicy( 64, false, 0x7400 );
	CHECK_EQ( f.bus.m_Memory[ 0x2000 ], 0x11 );
	CHECK_EQ( f.bus.m_Memory[ 0x2001 ], 0x22 );
	CHECK( f.bus.m_Memory[ 0x7400 ] != (u8)( 0 ^ 0x5A ) );
	// The normally unused tail must remain deferred too: VSP can fetch it.
	CHECK( f.bus.m_Memory[ 0x77FF ] != (u8)( 1023 ^ 0x5A ) );
	CHECK_EQ( f.wb.pending(), SCPU_VIC_MATRIX_BYTES );
	CHECK( f.wb.hasPendingInRange( 0x7400, SCPU_VIC_MATRIX_BYTES ) );
}

TEST( writebuf_repeated_zero_progress_display_scan_is_cached )
{
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );

	// With only the active matrix pending, a visible drain has no eligible
	// byte. The first call must prove that once; later scheduler opportunities
	// must not stream the same 1024-entry queue through cache again.
	for ( u32 i = 0; i < SCPU_VIC_MATRIX_BYTES; i++ )
		f.poke( (u16)( 0x7400 + i ), (u8)( i ^ 0x5A ) );
	f.wb.flushUpToPolicy( 64, false, 0x7400 );
	CHECK_EQ( f.wb.pending(), SCPU_VIC_MATRIX_BYTES );
	CHECK_EQ( f.wb.m_PolicyEntriesExamined, SCPU_VIC_MATRIX_BYTES );
	CHECK_EQ( f.wb.m_PolicyZeroProgressScans, 1u );

	for ( u32 i = 0; i < 32; i++ )
		f.wb.flushUpToPolicy( 64, false, 0x7400 );
	CHECK_EQ( f.wb.m_PolicyEntriesExamined, SCPU_VIC_MATRIX_BYTES );
	CHECK_EQ( f.wb.m_PolicyZeroProgressScans, 1u );
	CHECK_EQ( f.wb.m_PolicyNoProgressCacheHits, 32u );

	// A new cold byte invalidates the negative result and must make progress.
	f.poke( 0x2000, 0xA5 );
	f.wb.flushUpToPolicy( 64, false, 0x7400 );
	CHECK_EQ( f.bus.m_Memory[ 0x2000 ], 0xA5 );
	CHECK_EQ( f.wb.pending(), SCPU_VIC_MATRIX_BYTES );
	CHECK( f.wb.m_PolicyEntriesExamined > SCPU_VIC_MATRIX_BYTES );

	// So does a display-map change: the old matrix is now ordinary traffic.
	f.wb.flushUpToPolicy( 64, false, 0x8000 );
	CHECK_EQ( f.wb.pending(), SCPU_VIC_MATRIX_BYTES - 64u );
}

TEST( writebuf_zero_progress_cache_tracks_hot_sprite_generation )
{
	CHostBus bus;
	u8 ram[ 0x10000 ] = { 0 };
	u64 hot[ 1024 / 64 ] = { 0 };
	u32 hotGeneration = 1;
	CWriteBuffer wb;
	wb.attach( &bus, ram );
	wb.setOptMode( SCPU_OPT_NONE );
	wb.attachHotShapeBlocks( hot, &hotGeneration );

	const u32 block = 0x1000 >> 6;
	hot[ block >> 6 ] |= 1ULL << ( block & 63 );
	wb.onRamWrite( 0x1010, 0x37 ); ram[ 0x1010 ] = 0x37;
	wb.flushUpToPolicy( 64, true );
	CHECK_EQ( wb.pending(), 1u );
	const u64 examined = wb.m_PolicyEntriesExamined;
	wb.flushUpToPolicy( 64, true );
	CHECK_EQ( wb.m_PolicyEntriesExamined, examined );
	CHECK_EQ( wb.m_PolicyNoProgressCacheHits, 1u );

	// The sprite retired this block. Its generation change must invalidate the
	// cached negative result even though the queue itself did not change.
	hot[ block >> 6 ] &= ~( 1ULL << ( block & 63 ) );
	hotGeneration++;
	wb.flushUpToPolicy( 64, true );
	CHECK_EQ( wb.pending(), 0u );
	CHECK_EQ( bus.m_Memory[ 0x1010 ], 0x37 );
}

TEST( writebuf_visible_drain_skips_bitmap_and_keeps_making_progress )
{
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );

	for ( u32 i = 0; i < 80; i++ )
		f.poke( (u16)( 0x8000 + i ), (u8)( i ^ 0xA5 ) );
	f.poke( 0x2000, 0x11 );
	f.poke( 0x2001, 0x22 );

	f.wb.flushUpToPolicy( 64, false, 0x0400, 0x8000 );
	CHECK_EQ( f.bus.m_Memory[ 0x2000 ], 0x11 );
	CHECK_EQ( f.bus.m_Memory[ 0x2001 ], 0x22 );
	CHECK( f.bus.m_Memory[ 0x8000 ] != (u8)( 0 ^ 0xA5 ) );
	CHECK_EQ( f.wb.pending(), 80u );
	CHECK( f.wb.hasPendingInRange( 0x8000, 8000 ) );
}

TEST( writebuf_hidden_drain_prioritizes_screen_and_keeps_latest_values )
{
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );

	// General traffic is older and therefore ahead in the FIFO. The hidden
	// screen path must select the matrix anyway, in stable address order, and a
	// coalesced rewrite must still deliver its newest value.
	f.poke( 0x2000, 0x11 );
	f.poke( 0x2001, 0x22 );
	for ( u32 i = 0; i < 80; i++ )
		f.poke( (u16)( 0x7400 + i ), (u8)i );
	f.poke( 0x7400, 0xA5 );

	f.wb.flushRangeUpTo( 0x7400, SCPU_VIC_MATRIX_BYTES, 64 );
	CHECK_EQ( f.bus.m_Memory[ 0x7400 ], 0xA5 );
	for ( u32 i = 1; i < 64; i++ )
		CHECK_EQ( f.bus.m_Memory[ 0x7400 + i ], (u8)i );
	CHECK( f.bus.m_Memory[ 0x2000 ] != 0x11 );
	CHECK_EQ( f.wb.pending(), 18u );

	// Finish the matrix, then ordinary FIFO order resumes for the cold bytes.
	f.wb.flushRangeUpTo( 0x7400, SCPU_VIC_MATRIX_BYTES, 64 );
	CHECK( !f.wb.hasPendingInRange( 0x7400, SCPU_VIC_MATRIX_BYTES ) );
	CHECK_EQ( f.wb.pending(), 2u );
	f.wb.flush();
	CHECK_EQ( f.bus.m_Memory[ 0x2000 ], 0x11 );
	CHECK_EQ( f.bus.m_Memory[ 0x2001 ], 0x22 );
}

TEST( relocation_shape_tail_is_not_mistaken_for_a_pointer_row )
{
	CWriteBuffer wb;
	u8 ptrReloc[ 64 ];
	u8 inUse[ 48 ];
	for ( u32 i = 0; i < 64; i++ ) ptrReloc[ i ] = 0xFF;
	for ( u32 i = 0; i < 48; i++ ) inUse[ i ] = 0xFF;
	u8 count = 1;
	ptrReloc[ 1 ] = 7;
	inUse[ 15 ] = 0x40;	// block 15 is $C3C0-$C3FF
	wb.attachRelocation( ptrReloc, inUse, &count );

	CHECK_EQ( wb.deliverValue( 0xC3F8, 0x41 ), 0x41 );	// shape byte: identity
	CHECK_EQ( wb.deliverValue( 0xC7F8, 0x41 ), 0x07 );	// real pointer row
}

// ---------------------------------------------------------------------------
// Under-I/O sprite-shape relocation
//
// In VIC bank 3 a sprite pointer of $40-$7F selects DRAM at $D000-$DFFF --
// RAM to the VIC, chip registers to our bus writes, so the mirror can never
// put the shape there. 3D Pool /SCPU double-buffers across banks 1 and 3
// with its ball shapes under I/O; the fix delivers TRANSLATED pointers into
// relocated copies at $C000-$CBFF. These tests wire CC64Memory to the buffer
// exactly as CSuperCPU::init does and replay the game's configuration:
// bank 3 via $DD00, screen $CC00 / bitmap $E000 via $D018=$38, shapes staged
// under $01=$34 banking.
// ---------------------------------------------------------------------------

struct RelocFixture
{
	CHostBus     bus;
	CC64Memory   mem;
	CWriteBuffer wb;

	RelocFixture()
	{
		mem.attachBus( &bus );
		mem.setMirrorSink( &wb );
		wb.attach( &bus, mem.m_RAM );
		wb.attachDisplayTranslation( &mem );
		wb.setOptMode( SCPU_OPT_NONE );
		wb.attachRelocation( mem.m_PtrReloc, mem.m_RelocInUse,
		                     &mem.m_RelocCount );
		mem.reset();
		bus.resetStats();

		// The 3D Pool configuration: VIC bank 3, bitmap $E000, screen $CC00,
		// so the pointer row is $CFF8.
		mem.write8( 0xDD00, 0xC4 );
		mem.write8( 0xD011, 0x3B );
		mem.write8( 0xD018, 0x38 );
		mem.write8( 0xD015, 0xFF );
	}

	// Bank I/O out, store into RAM under it, bank I/O back in -- the game's
	// own staging pattern ($4521: SEI / LDA #$34 / STA $01).
	void pokeUnderIO( u16 addr, u8 v )
	{
		mem.write8( 0x0001, 0x34 );
		mem.writeFast( addr, v );
		mem.write8( 0x0001, 0x35 );
	}
};

TEST( relocation_shape_tail_identity_guard_covers_production_translation )
{
	RelocFixture f;

	// CSuperCPU attaches CC64Memory as the display-translation authority, so
	// deliverValue() takes vicPhysicalValue() rather than its legacy fallback.
	// Reproduce stolen block 15 ($C3C0-$C3FF): its last eight bytes are shape
	// data even when a value such as $41 resembles a sprite pointer.
	f.mem.m_RelocCount = 1;
	f.mem.m_RelocInUse[ 15 ] = 0x40;
	f.mem.m_PtrReloc[ 1 ] = 7;
	CHECK_EQ( f.wb.deliverValue( 0xC3F8, 0x41 ), (u8)0x41 );
	CHECK_EQ( f.wb.deliverValue( 0xC7F8, 0x41 ), (u8)0x07 );
}

TEST( display_map_change_records_refresh_without_synchronous_walk )
{
	RelocFixture f;
	f.wb.discard();
	f.wb.resetStats();

	// Test Drive's low bank-3 bitmap forces K402's conventional-map fallback.
	// The guest I/O instruction must only record the work: the old hook called
	// onRamWrite() 9216 times before issuing the physical $D018 write.
	f.mem.write8( 0xD018, 0x81 );
	CHECK( f.mem.m_DisplayRelocActive );
	CHECK_EQ( f.wb.m_WritesAccepted, 0u );
	CHECK_EQ( f.wb.pending(), 1024u + 8192u );

	// The scheduler-facing hidden drain stages and delivers one bounded chunk.
	f.bus.resetStats();
	f.wb.flushRangeUpTo( 0xE000, 1024, 64 );
	CHECK_EQ( f.bus.m_BurstWrites, 64u );
	CHECK_EQ( f.wb.pending(), 1024u + 8192u - 64u );
	CHECK_EQ( f.bus.m_Memory[ 0xCC00 ], f.mem.m_RAM[ 0xE000 ] );
}

TEST( iec_poll_pauses_only_deferred_map_staging_not_ordinary_writes )
{
	RelocFixture f;
	f.wb.discard();
	f.wb.resetStats();
	f.mem.m_RAM[ 0xE000 ] = 0x41;

	// Record Test Drive's complete matrix+bitmap relocation replay, then add
	// one unrelated ordinary dirty byte behind it.
	f.mem.write8( 0xD018, 0x81 );
	f.mem.writeFast( 0x0800, 0x5A );
	CHECK_EQ( f.wb.pending(), 1024u + 8192u + 1u );

	// A sustained IEC poll tells the scheduler not to INTRODUCE map-replay
	// bytes. It must still make progress on the already-ordinary queue.
	f.wb.flushUpToPolicy( 64, false, 0xFFFFFFFF, 0xFFFFFFFF, false );
	CHECK_EQ( f.bus.m_Memory[ 0x0800 ], (u8)0x5A );
	CHECK_EQ( f.bus.m_Memory[ 0xCC00 ], (u8)0x00 );
	CHECK_EQ( f.wb.pending(), 1024u + 8192u );

	// Once polling stops, the same pending description resumes exactly where
	// it was paused and the bounded hidden-window chunk reaches its translated
	// physical destination.
	f.wb.flushRangeUpTo( 0xE000, 1024, 64, true );
	CHECK_EQ( f.bus.m_Memory[ 0xCC00 ], (u8)0x41 );
	CHECK_EQ( f.wb.pending(), 1024u + 8192u - 64u );
}

TEST( reloc_pointer_into_under_io_block_delivers_translated_copy )
{
	RelocFixture f;

	// Shapes staged first, pointer after -- the common order. Block $43 is
	// $D0C0-$D0FF, the snapshot's actual cue-ball block.
	for ( u32 i = 0; i < 63; i++ )
		f.pokeUnderIO( (u16)( 0xD0C0 + i ), (u8)( 0x80 + i ) );

	// Sentinel: block 0 is also the value zero, which a zeroed bus array
	// would fake. Prove the delivery actually happened.
	f.bus.m_Memory[ 0xCFF8 ] = 0xEE;
	f.mem.writeFast( 0xCFF8, 0x43 );

	// K552: the shape is still queued, so the pointer waits for it rather
	// than going out at once; the relocation is decided all the same. When it
	// does go it carries the RELOCATED block -- the first free one,
	// $C000/64 = 0 -- not the raw $43 the shadow holds (checked after flush).
	CHECK_EQ( f.bus.m_Memory[ 0xCFF8 ], 0xEE );
	CHECK_EQ( f.wb.heldPointers(), 1u );
	CHECK_EQ( f.mem.m_RAM[ 0xCFF8 ], 0x43 );		// shadow stays faithful
	CHECK_EQ( f.mem.m_RelocAllocs, 1u );
	CHECK_EQ( f.mem.m_PtrReloc[ 0x43 - 0x40 ], 0x00 );
	CHECK_EQ( f.mem.m_RelocInUse[ 0 ], 0x43 );

	// The queue is keyed by guest address, so hot tracking follows the source
	// block even though delivery is redirected to physical block 0.
	const u32 raw = ( 3u << 8 ) + 0x43;
	CHECK( ( f.mem.m_HotShapeBlocks[ raw >> 6 ] >> ( raw & 63 ) ) & 1 );

	// Flushing delivers the shape bytes at the relocated address, and the
	// QUEUED copy of the pointer byte goes out translated too.
	f.wb.flush();
	for ( u32 i = 0; i < 63; i++ )
		CHECK_EQ( f.bus.m_Memory[ 0xC000 + i ], (u8)( 0x80 + i ) );
	CHECK_EQ( f.bus.m_Memory[ 0xCFF8 ], 0x00 );
	// Real DRAM under I/O was never touched ($D0C0 on the host bus).
	CHECK_EQ( f.bus.m_Memory[ 0xD0C0 ], 0x00 );
}

TEST( reloc_shapes_written_after_the_pointer_forward_per_write )
{
	RelocFixture f;

	// Pointer first: allocation replays the (still empty) block, then each
	// later shape write is forwarded as it happens.
	f.bus.m_Memory[ 0xCFF8 ] = 0xEE;
	f.mem.writeFast( 0xCFF8, 0x52 );			// block $52 = $D480
	// K552: the allocation's replay of the block is queued, and until it
	// lands physical block 0 holds whatever was there -- so the pointer
	// waits here too.
	CHECK_EQ( f.bus.m_Memory[ 0xCFF8 ], 0xEE );
	CHECK_EQ( f.wb.heldPointers(), 1u );

	f.pokeUnderIO( 0xD481, 0xAB );
	f.wb.flush();
	CHECK_EQ( f.bus.m_Memory[ 0xC001 ], 0xAB );
	CHECK( f.wb.m_RelocForwarded >= 1u );
}

TEST( reloc_sweep_heals_stolen_blocks_from_the_under_io_source )
{
	RelocFixture f;

	for ( u32 i = 0; i < 63; i++ )
		f.pokeUnderIO( (u16)( 0xD0C0 + i ), (u8)( 0x80 + i ) );
	f.mem.writeFast( 0xCFF8, 0x43 );
	f.wb.flush();
	CHECK_EQ( f.bus.m_Memory[ 0xC005 ], 0x85 );

	// A glitched burst corrupts the relocated copy in DRAM. The sweep must
	// heal it from the under-I/O SOURCE bytes -- the shadow underneath the
	// stolen block holds program data that must NOT be delivered.
	f.bus.m_Memory[ 0xC005 ] = 0x99;
	f.mem.m_RAM[ 0xC005 ] = 0x77;				// program data in the shadow
	for ( u32 i = 0; i < 0x10000 / 512; i++ )
		f.wb.resyncSweep( 512 );
	CHECK_EQ( f.bus.m_Memory[ 0xC005 ], 0x85 );	// healed, from $D0C5
}

TEST( reloc_program_writes_into_stolen_blocks_are_shielded )
{
	RelocFixture f;

	for ( u32 i = 0; i < 63; i++ )
		f.pokeUnderIO( (u16)( 0xD0C0 + i ), (u8)( 0x80 + i ) );
	f.mem.writeFast( 0xCFF8, 0x43 );
	f.wb.flush();

	// The program updates its own data at $C000 -- an address whose DRAM now
	// belongs to the relocated shape. The write reaches the shadow (programs
	// read it back) but never the bus.
	f.mem.writeFast( 0xC000, 0x77 );
	CHECK_EQ( f.mem.m_RAM[ 0xC000 ], 0x77 );
	CHECK_EQ( f.wb.m_RelocShielded, 1u );
	f.wb.flush();
	CHECK_EQ( f.bus.m_Memory[ 0xC000 ], 0x80 );	// still the shape byte
}

TEST( reloc_bank1_pointers_pass_through_untranslated )
{
	RelocFixture f;
	f.mem.write8( 0xDD00, 0xC6 );				// bank bits 10 -> bank 1
	// Pointer row is now $4FF8; the same value $43 selects plain RAM $50C0
	// and must go out untouched.
	f.mem.writeFast( 0x4FF8, 0x43 );
	CHECK_EQ( f.bus.m_Memory[ 0x4FF8 ], 0x43 );
	CHECK_EQ( f.mem.m_RelocCount, 0 );
}

TEST( reloc_disabled_delivers_raw_pointers )
{
	RelocFixture f;
	f.mem.m_RelocEnable = false;
	f.mem.writeFast( 0xCFF8, 0x43 );
	CHECK_EQ( f.bus.m_Memory[ 0xCFF8 ], 0x43 );
	CHECK_EQ( f.mem.m_RelocAllocs, 0u );
	CHECK_EQ( f.mem.m_RelocCount, 0 );
}

TEST( reloc_survives_the_double_buffer_bank_flip )
{
	// 3D Pool's raster IRQ flips $DD00 between banks 3 and 1 every frame. A
	// queued $CFF8 row byte regularly FLUSHES while bank 1 is active, and the
	// sweep re-delivers the inactive row wholesale. Translation is decided by
	// address shape, not by the currently active row -- otherwise both paths
	// put the raw under-I/O value back and the flicker returns at flip rate.
	RelocFixture f;

	for ( u32 i = 0; i < 63; i++ )
		f.pokeUnderIO( (u16)( 0xD0C0 + i ), (u8)( 0x80 + i ) );
	f.mem.writeFast( 0xCFF8, 0x43 );		// queues raw $43, delivers translated

	// The IRQ flips to bank 1 BEFORE the queue drains -- the raced order.
	f.mem.write8( 0xDD00, 0xC6 );
	f.wb.flush();
	CHECK_EQ( f.bus.m_Memory[ 0xCFF8 ], 0x00 );	// still the relocated block

	// And the sweep, crossing the now-INACTIVE bank-3 row, must not undo it.
	f.bus.m_Memory[ 0xCFF8 ] = 0xEE;
	for ( u32 i = 0; i < 0x10000 / 512; i++ )
		f.wb.resyncSweep( 512 );
	CHECK_EQ( f.bus.m_Memory[ 0xCFF8 ], 0x00 );
}

TEST( reloc_low_bitmap_uses_safe_graphics_matrix_and_sprite_backing )
{
	RelocFixture f;
	// Test Drive's real state: low bank-3 bitmap $C000-$DFFF and screen $E000.
	// The fallback packs graphics at $E000, matrix at $CC00 and shapes in the
	// existing $C000-$CBFF pool. The delivered D018 describes that physical
	// layout while the guest continues to read $81.
	f.mem.write8( 0xD018, 0x81 );
	CHECK( f.mem.m_DisplayRelocActive );
	CHECK_EQ( f.mem.activeBitmapBase(), 0xC000u );
	CHECK_EQ( f.mem.activeVICScreenBase(), 0xE000u );
	CHECK_EQ( f.bus.m_Memory[ 0xD018 ], (u8)0x39 );
	CHECK_EQ( f.mem.read8( 0xD018 ), (u8)0x81 );
	CHECK_EQ( f.mem.read8( 0xD058 ), (u8)0x81 );

	// Both halves of the bitmap and its separate matrix reach safe DRAM.
	f.pokeUnderIO( 0xD123, 0x5A );
	f.mem.writeFast( 0xC234, 0xA5 );
	f.mem.writeFast( 0xE010, 0x37 );
	f.wb.flush();
	CHECK_EQ( f.bus.m_Memory[ 0xF123 ], (u8)0x5A );
	CHECK_EQ( f.bus.m_Memory[ 0xE234 ], (u8)0xA5 );
	CHECK_EQ( f.bus.m_Memory[ 0xCC10 ], (u8)0x37 );

	// Sprite pointers in the relocated matrix compose with shape relocation.
	f.mem.writeFast( 0xE3F8, 0x43 );
	CHECK_EQ( f.bus.m_Memory[ 0xCFF8 ], (u8)0x00 );
	CHECK_EQ( f.mem.m_RelocExhausted, 0u );
	CHECK_EQ( f.mem.m_RelocCount, 1 );
}

TEST( reloc_under_io_charset_and_matrix_share_one_translation_authority )
{
	RelocFixture f;
	f.mem.write8( 0xD011, 0x1B );             // text mode
	f.mem.write8( 0xD018, 0x84 );             // screen $E000, charset $D000
	CHECK( f.mem.m_DisplayRelocActive );
	CHECK_EQ( f.mem.activeCharsetBase(), 0xD000u );
	CHECK_EQ( f.bus.m_Memory[ 0xD018 ], (u8)0x38 );

	f.pokeUnderIO( 0xD055, 0xA6 );
	f.mem.writeFast( 0xE123, 0x5C );
	f.wb.flush();
	CHECK_EQ( f.bus.m_Memory[ 0xE055 ], (u8)0xA6 );
	CHECK_EQ( f.bus.m_Memory[ 0xCD23 ], (u8)0x5C );

	// A guest byte which merely occupies the physical charset target must not
	// overwrite it. Guest reads still see the write in Pi shadow RAM.
	f.bus.m_Memory[ 0xE500 ] = 0x77;
	f.mem.writeFast( 0xE500, 0x11 );
	f.wb.flush();
	CHECK_EQ( f.mem.m_RAM[ 0xE500 ], (u8)0x11 );
	CHECK_EQ( f.bus.m_Memory[ 0xE500 ], (u8)0x77 );
}

TEST( reloc_resync_and_sample_use_the_translated_physical_address )
{
	RelocFixture f;
	f.mem.write8( 0xD018, 0x81 );             // Test Drive layout
	f.mem.writeFast( 0xC008, 0xA5 );
	f.wb.flush();
	CHECK_EQ( f.bus.m_Memory[ 0xE008 ], (u8)0xA5 );

	// The targeted compare must sample $E008, not guest/source $C008, and its
	// repair must return to the same translated address.
	f.bus.m_Memory[ 0xE008 ] = 0x5A;
	for ( u32 i = 0; i < 9; i++ )
		f.wb.resyncDisplayed( 0xE000, 0xC000, 8192,
		                       64, true, true, true );
	CHECK( f.wb.m_DisplayScrubMismatches[ 1 ] >= 1u );
	CHECK_EQ( f.bus.m_Memory[ 0xE008 ], (u8)0xA5 );

	// The unconditional sweep is translated by the same function.
	f.bus.m_Memory[ 0xE005 ] = 0x00;
	for ( u32 i = 0; i < 0x10000 / 512; i++ )
		f.wb.resyncSweep( 512 );
	CHECK_EQ( f.bus.m_Memory[ 0xE005 ], f.mem.m_RAM[ 0xC005 ] );
}

// THE GUARD FOR THE MIRROR FLOOR. CC64Memory skips the sink entirely for any
// address below IMirrorSink::m_MirrorFloor, so the floor must never exclude an
// address shouldMirror() would have ACCEPTED -- that would silently stop
// mirroring real display bytes. Checked exhaustively: every optimization mode,
// both Z-flag states, all 65536 addresses.
//
// Deleting recomputeMirrorFloor()'s call from setOptMode makes this fail in the
// thousands, which is what makes it a bisect and not decoration.
TEST( mirror_floor_never_excludes_an_address_the_policy_would_accept )
{
	WBFixture f;
	static const SCPUOptMode modes[] = {
		SCPU_OPT_NONE, SCPU_OPT_DEFAULT, SCPU_OPT_BASIC,
		SCPU_OPT_VICBANK0, SCPU_OPT_VICBANK1,
		SCPU_OPT_VICBANK2, SCPU_OPT_VICBANK3, SCPU_OPT_FULL };

	for ( u32 z = 0; z < 2; z++ )
	for ( u32 m = 0; m < sizeof( modes ) / sizeof( modes[ 0 ] ); m++ )
	{
		f.wb.setOptMode( modes[ m ] );
		f.wb.setExcludeZeroPageStack( z != 0 );
		// Aggregated into one check per configuration on purpose: asserting
		// 65536 times per mode would add ~370k checks to the suite total and
		// drown the number the whole suite is tracked by.
		u32 violations = 0;
		for ( u32 a = 0; a < 0x10000; a++ )
			if ( f.wb.shouldMirror( (u16)a )
			     && a - f.wb.m_MirrorFloor >= f.wb.m_MirrorSpan )
				violations++;
		CHECK_EQ( violations, 0u );
	}
}

// And the floor must be TIGHT where it matters, or the measured 96% win is not
// actually being taken. The shipped default is SCPU_OPT_DEFAULT with the Z flag
// set, which is what puts the TI benchmark's zero page and stack traffic below
// the floor.
TEST( mirror_floor_is_0200_in_the_shipped_default_mode )
{
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_DEFAULT );
	f.wb.setExcludeZeroPageStack( true );
	CHECK_EQ( f.wb.m_MirrorFloor, 0x0200u );

	// SCPU_OPT_NONE means "no optimization": nothing may be skipped.
	f.wb.setOptMode( SCPU_OPT_NONE );
	CHECK_EQ( f.wb.m_MirrorFloor, 0x0000u );

	// SCPU_OPT_FULL mirrors nothing, so every write skips the sink.
	f.wb.setOptMode( SCPU_OPT_FULL );
	CHECK_EQ( f.wb.m_MirrorFloor, 0x10000u );

	f.wb.setOptMode( SCPU_OPT_VICBANK2 );
	CHECK_EQ( f.wb.m_MirrorFloor, 0x8000u );
}

// Same-value elimination must survive the floor moving. onRamWrite() no longer
// sees the writes the floor rejects, so it cannot disarm their m_Synced bits;
// recomputeMirrorFloor() discharges that obligation at the mode change instead.
// This is the 3D Pool failure, staged through the floor: deliver a byte while
// the range is permissive, change the shadow while it is restrictive, then
// rewrite the SAME value permissively and require it to reach real DRAM.
TEST( mirror_floor_change_rearms_elimination_for_the_exposed_range )
{
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );		// page 1 mirrored: deliver it
	f.poke( 0x01C0, 0x5A );
	f.wb.flush();
	CHECK_EQ( f.bus.m_Memory[ 0x01C0 ], (u8)0x5A );

	// Restrictive: the shadow moves, real DRAM does not. With the floor this
	// write never reaches the sink at all.
	f.wb.setOptMode( SCPU_OPT_DEFAULT );
	f.wb.setExcludeZeroPageStack( true );
	f.ram[ 0x01C0 ] = 0x11;

	// Permissive again, rewriting the value real DRAM still holds. If the
	// m_Synced bit survived, this is eliminated and DRAM keeps $5A forever.
	f.wb.setOptMode( SCPU_OPT_NONE );
	f.poke( 0x01C0, 0x11 );
	f.wb.flush();
	CHECK_EQ( f.bus.m_Memory[ 0x01C0 ], (u8)0x11 );
}

// K554: the window has a top as well. In BASIC optimisation only $0400-$07FF
// is mirrored, so a store to $C000 must be rejected inline -- that is the
// SCPUBENCH2 buffer, and on K553 it cost a sink call per store.
TEST( mirror_span_is_tight_above_the_mirrored_range )
{
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_BASIC );
	CHECK_EQ( f.wb.m_MirrorFloor, 0x0400u );
	CHECK_EQ( f.wb.m_MirrorSpan, 0x0400u );

	f.wb.setOptMode( SCPU_OPT_VICBANK0 );
	f.wb.setExcludeZeroPageStack( true );
	CHECK_EQ( f.wb.m_MirrorFloor, 0x0200u );
	CHECK_EQ( f.wb.m_MirrorSpan, 0x3E00u );

	f.wb.setOptMode( SCPU_OPT_FULL );
	CHECK_EQ( f.wb.m_MirrorSpan, 0u );

	f.wb.setOptMode( SCPU_OPT_NONE );
	CHECK_EQ( f.wb.m_MirrorFloor, 0u );
	CHECK_EQ( f.wb.m_MirrorSpan, 0x10000u );
}

// The 3D Pool failure staged through the TOP of the window: deliver a byte,
// move the shadow while the address is above the range (so the sink never
// sees it), then rewrite the value real DRAM still holds once the range
// covers it again. It must be delivered, not eliminated.
TEST( mirror_span_change_rearms_elimination_above_the_old_ceiling )
{
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );
	f.poke( 0x9000, 0x5A );
	f.wb.flush();
	CHECK_EQ( f.bus.m_Memory[ 0x9000 ], (u8)0x5A );

	f.wb.setOptMode( SCPU_OPT_BASIC );		// $9000 is above the window
	f.ram[ 0x9000 ] = 0x11;

	f.wb.setOptMode( SCPU_OPT_NONE );
	f.poke( 0x9000, 0x11 );
	f.wb.flush();
	CHECK_EQ( f.bus.m_Memory[ 0x9000 ], (u8)0x11 );

	// And between two ranged modes, where neither bound is an extreme.
	f.wb.setOptMode( SCPU_OPT_VICBANK0 );
	f.ram[ 0x9000 ] = 0x33;
	f.wb.setOptMode( SCPU_OPT_VICBANK2 );
	f.poke( 0x9000, 0x33 );
	f.wb.flush();
	CHECK_EQ( f.bus.m_Memory[ 0x9000 ], (u8)0x33 );
}

// --- K510: beam-ahead delivery of active matrix/bitmap rows -----------------
//
// Inside the picture an active-region byte whose text row the beam has not yet
// reached is delivered (the VIC fetches the new value this frame, as it would
// after an immediate write on the real machine); a row the beam has passed
// stays deferred to the border. aheadRow is the first row still ahead.

TEST( writebuf_k510_active_rows_ahead_of_the_beam_are_delivered_in_the_picture )
{
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );

	// Matrix at $0400: row 2 (behind the beam), row 10 (ahead). Bitmap at
	// $2000: row 1 (behind), row 20 (ahead). One cold byte for contrast.
	f.poke( 0x0400 + 2 * 40, 0x11 );
	f.poke( 0x0400 + 10 * 40 + 5, 0x22 );
	f.poke( 0x2000 + 1 * 320 + 7, 0x33 );
	f.poke( 0x2000 + 20 * 320, 0x44 );
	f.poke( 0x5000, 0x55 );
	CHECK_EQ( f.wb.pending(), 5u );

	// The beam is in row 4: rows 5 and below are ahead.
	f.wb.flushUpToPolicy( 64, false, 0x0400, 0x2000, true, 5 );
	CHECK_EQ( f.bus.m_Memory[ 0x5000 ], 0x55 );				// cold, as before
	CHECK_EQ( f.bus.m_Memory[ 0x0400 + 10 * 40 + 5 ], 0x22 );	// ahead: delivered
	CHECK_EQ( f.bus.m_Memory[ 0x2000 + 20 * 320 ], 0x44 );		// ahead: delivered
	CHECK( f.bus.m_Memory[ 0x0400 + 2 * 40 ] != 0x11 );			// behind: held
	CHECK( f.bus.m_Memory[ 0x2000 + 1 * 320 + 7 ] != 0x33 );	// behind: held
	CHECK_EQ( f.wb.pending(), 2u );

	// The border drain (no display deferral at all) completes the rest.
	f.wb.flushUpToPolicy( 64, false );
	CHECK_EQ( f.bus.m_Memory[ 0x0400 + 2 * 40 ], 0x11 );
	CHECK_EQ( f.bus.m_Memory[ 0x2000 + 1 * 320 + 7 ], 0x33 );
	CHECK_EQ( f.wb.pending(), 0u );
}

TEST( writebuf_k510_default_ahead_row_keeps_every_active_byte_deferred )
{
	// The pre-K510 rule is the default argument, so every existing caller and
	// MIRROR_ACTIVE_AHEAD 0 behave exactly as before.
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );
	f.poke( 0x0400 + 24 * 40, 0x11 );
	f.poke( 0x2000 + 24 * 320, 0x22 );
	f.poke( 0x5000, 0x33 );
	f.wb.flushUpToPolicy( 64, false, 0x0400, 0x2000, true );
	CHECK_EQ( f.bus.m_Memory[ 0x5000 ], 0x33 );
	CHECK( f.bus.m_Memory[ 0x0400 + 24 * 40 ] != 0x11 );
	CHECK( f.bus.m_Memory[ 0x2000 + 24 * 320 ] != 0x22 );
	CHECK_EQ( f.wb.pending(), 2u );
}

TEST( writebuf_k510_matrix_ring_tail_is_never_ahead_of_the_beam )
{
	// Bytes 1000..1023 of the matrix ring are not a text row; VSP can expose
	// them, so they keep the border-only treatment even with aheadRow 0.
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );
	f.poke( 0x0400 + 1000, 0x11 );
	f.poke( 0x0400 + 1023, 0x22 );
	f.poke( 0x0400, 0x33 );
	f.wb.flushUpToPolicy( 64, false, 0x0400, 0xFFFFFFFF, true, 0 );
	CHECK_EQ( f.bus.m_Memory[ 0x0400 ], 0x33 );
	CHECK( f.bus.m_Memory[ 0x0400 + 1000 ] != 0x11 );
	CHECK( f.bus.m_Memory[ 0x0400 + 1023 ] != 0x22 );
	CHECK_EQ( f.wb.pending(), 2u );
}

TEST( writebuf_k510_no_progress_cache_is_keyed_on_the_ahead_row )
{
	// With only row 3 of the matrix pending and the beam past it, a scan makes
	// no progress and is cached. The next frame starts with the beam above
	// every row: aheadRow 0 is a different key, so the scan runs again and the
	// byte goes out. A cache that ignored the row would hold it for ever.
	WBFixture f;
	f.wb.setOptMode( SCPU_OPT_NONE );
	f.poke( 0x0400 + 3 * 40, 0x11 );
	f.wb.flushUpToPolicy( 64, false, 0x0400, 0xFFFFFFFF, true, 10 );
	CHECK_EQ( f.wb.pending(), 1u );
	CHECK_EQ( f.wb.m_PolicyZeroProgressScans, 1u );
	f.wb.flushUpToPolicy( 64, false, 0x0400, 0xFFFFFFFF, true, 10 );
	CHECK_EQ( f.wb.m_PolicyNoProgressCacheHits, 1u );
	f.wb.flushUpToPolicy( 64, false, 0x0400, 0xFFFFFFFF, true, 0 );
	CHECK_EQ( f.bus.m_Memory[ 0x0400 + 3 * 40 ], 0x11 );
	CHECK_EQ( f.wb.pending(), 0u );
}

// K552 (CODEX K551 review): a changed sprite pointer goes straight to the bus,
// ahead of the queue. The shape it selects must get there first.
namespace {
struct SpritePointerMachine
{
	CHostBus     *bus;
	CC64Memory   *mem;
	CWriteBuffer *wb;
	SpritePointerMachine()
		: bus( new CHostBus ), mem( new CC64Memory ), wb( new CWriteBuffer )
	{
		mem->attachBus( bus ); mem->reset();
		wb->attach( bus, mem->m_RAM );
		mem->setMirrorSink( wb );
		wb->attachDisplayTranslation( mem );
		mem->write8( 0xDD02, 0x3F ); mem->write8( 0xDD00, 3 );
		mem->write8( 0xD018, 0x14 ); mem->write8( 0xD015, 1 );
		mem->write8( 0x07F8, 0x80 );
		for ( u32 i = 0; i < 63; i++ )
		{
			mem->write8( (u16)( 0x2000 + i ), 0x3C );
			mem->write8( (u16)( 0x2040 + i ), 0x11 );
		}
		wb->flush();
	}
	~SpritePointerMachine() { delete wb; delete mem; delete bus; }
};
}

TEST( sprite_pointer_flip_waits_for_its_queued_shape )
{
	SpritePointerMachine f;
	CHECK_EQ( f.bus->m_Memory[ 0x07F8 ], 0x80 );
	for ( u32 i = 0; i < 63; i++ )
		f.mem->write8( (u16)( 0x2040 + i ), 0xA5 );
	f.mem->write8( 0x3000, 0x77 );

	// The write itself costs the bus nothing: no burst at the flip.
	f.bus->m_LogEnabled = true; f.bus->clearLog();
	f.mem->write8( 0x07F8, 0x81 );
	CHECK_EQ( f.bus->m_LogCount, 0u );
	CHECK_EQ( f.bus->m_Memory[ 0x07F8 ], 0x80 );
	CHECK_EQ( f.wb->heldPointers(), 1u );

	// Small installments, as the border drain makes them. At no point may the
	// physical pointer select the new block while any of it is still old.
	bool overtook = false;
	for ( u32 step = 0; step < 64 && f.bus->m_Memory[ 0x07F8 ] != 0x81; step++ )
	{
		f.wb->flushUpTo( 11 );
		u32 stale = 0;
		for ( u32 i = 0; i < 63; i++ )
			if ( f.bus->m_Memory[ 0x2040 + i ] != 0xA5 ) stale++;
		if ( f.bus->m_Memory[ 0x07F8 ] == 0x81 && stale ) overtook = true;
	}
	CHECK( !overtook );
	CHECK_EQ( f.bus->m_Memory[ 0x07F8 ], 0x81 );
	CHECK_EQ( f.bus->m_Memory[ 0x2040 ], 0xA5 );
	CHECK_EQ( f.wb->heldPointers(), 0u );

	f.wb->flush();
	CHECK_EQ( f.bus->m_Memory[ 0x07F8 ], 0x81 );
	CHECK_EQ( f.bus->m_Memory[ 0x3000 ], 0x77 );
	CHECK_EQ( f.wb->pending(), 0u );
}

// The screen-matrix priority path covers the pointer row; it must not carry
// the pointer out ahead of the shape either.
TEST( sprite_pointer_held_for_its_shape_survives_the_matrix_priority_path )
{
	SpritePointerMachine f;
	for ( u32 i = 0; i < 63; i++ )
		f.mem->write8( (u16)( 0x2040 + i ), 0xA5 );
	f.mem->write8( 0x07F8, 0x81 );
	bool overtook = false;
	for ( u32 step = 0; step < 64 && f.bus->m_Memory[ 0x07F8 ] != 0x81; step++ )
	{
		f.wb->flushRangeUpTo( 0x0400, 1024, 11 );
		u32 stale = 0;
		for ( u32 i = 0; i < 63; i++ )
			if ( f.bus->m_Memory[ 0x2040 + i ] != 0xA5 ) stale++;
		if ( f.bus->m_Memory[ 0x07F8 ] == 0x81 && stale ) overtook = true;
	}
	CHECK( !overtook );
	CHECK_EQ( f.bus->m_Memory[ 0x07F8 ], 0x81 );
}

// A pointer that moves on to a settled shape stops waiting and goes at once.
TEST( sprite_pointer_rewritten_to_a_settled_shape_is_released )
{
	SpritePointerMachine f;
	for ( u32 i = 0; i < 63; i++ )
		f.mem->write8( (u16)( 0x2040 + i ), 0xA5 );
	f.mem->write8( 0x07F8, 0x81 );
	CHECK_EQ( f.wb->heldPointers(), 1u );
	f.mem->write8( 0x07F8, 0x82 );
	CHECK_EQ( f.wb->heldPointers(), 0u );
	CHECK_EQ( f.bus->m_Memory[ 0x07F8 ], 0x82 );
	f.wb->flush();
	CHECK_EQ( f.bus->m_Memory[ 0x07F8 ], 0x82 );
}

TEST( sprite_pointer_flip_to_a_settled_shape_costs_one_bus_write )
{
	SpritePointerMachine f;
	f.bus->m_LogEnabled = true; f.bus->clearLog();
	f.mem->write8( 0x07F8, 0x81 );
	CHECK_EQ( f.bus->m_Memory[ 0x07F8 ], 0x81 );
	CHECK_EQ( f.bus->m_LogCount, 1u );
}
