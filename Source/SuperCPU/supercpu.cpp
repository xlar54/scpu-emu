/*
   SCPU-EMU - CMD SuperCPU emulation for the C64/C128 using a RAD Expansion Unit
   Copyright (c) 2026 SCPU-EMU contributors

   CSuperCPU - the accelerator itself.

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
#include "supercpu.h"

// Diagnostic state deliberately lives outside CSuperCPU. The 64U takeover is
// sensitive not only to the instruction path but also to where the live RAD
// bus state lands in cache. Growing CSuperCPU moved the subsequently allocated
// bus object and made the unchanged RAM-under-I/O probe fall back.
static SCPUIECEpochDiagnostic s_IECEpochDiagnostics[
	SCPU_IEC_EPOCH_DIAG_CAPACITY ];
static u32  s_IECEpochDiagnosticCount = 0;
static u32  s_IECEpochDiagnosticWrite = 0;
static u32  s_IECEpochDiagnosticSequence = 0;
static u32  s_IECEpochDiagnosticCurrent = 0;
static bool s_IECEpochDiagnosticActive = false;

static SCPUIECEpochDiagnostic s_FrozenIECEpochDiagnostics[
	SCPU_IEC_EPOCH_DIAG_CAPACITY ];
static u32 s_FrozenIECEpochDiagnosticCount = 0;
static u32 s_FrozenIECEpochHostHz = 0;

static SCPUVSPMatrixDiagnostic s_VSPMatrixDiagnostic = {};
static const CSuperCPU *s_VSPMatrixOwner = 0;
static u32 s_VSPMatrixLastTraceTotal = 0;
static u8 s_VSPMatrixLastPhase = 0;
static bool s_VSPMatrixHavePhase = false;
static u8 s_VSPMatrixExpected[ SCPU_VIC_MATRIX_BYTES ];
static u8 s_VSPMatrixPhysical[ SCPU_VIC_MATRIX_BYTES ];

#ifdef SCPU_HOST_BUILD
static const u32 s_VSPMatrixCaptureFrames[ SCPU_VSP_MATRIX_CLEAN_CAPTURES ] =
	{ 2, 4, 6 };
#else
// Three bounded observations catch both an immediate displacement and one that
// accumulates while Mario scrolls, while remaining inside the roughly 430
// active frames the failing hardware run survives.
static const u32 s_VSPMatrixCaptureFrames[ SCPU_VSP_MATRIX_CLEAN_CAPTURES ] =
	{ 60, 180, 360 };
#endif

static void resetVSPMatrixDiagnostic( const CSuperCPU *owner )
{
	s_VSPMatrixDiagnostic = SCPUVSPMatrixDiagnostic{};
	s_VSPMatrixOwner = owner;
	s_VSPMatrixLastTraceTotal = 0;
	s_VSPMatrixLastPhase = 0;
	s_VSPMatrixHavePhase = false;
	for ( u32 i = 0; i < SCPU_VSP_MATRIX_CAPTURE_SLOTS; i++ )
	{
		SCPUVSPMatrixCapture &capture = s_VSPMatrixDiagnostic.capture[ i ];
		capture.kind = i == SCPU_VSP_MATRIX_STALL_SLOT ? 1 : 0;
		capture.targetFrame = i < SCPU_VSP_MATRIX_CLEAN_CAPTURES
		                    ? s_VSPMatrixCaptureFrames[ i ] : 0;
	}
}

static u32 hiddenRasterLinesLeft( C64VideoStandard video, u16 line )
{
	const u32 lines = c64RasterLines( video );
	if ( line >= lines || !c64RasterIsSafeForBulkTransfer( video, line ) )
		return 0;
	return line > c64DisplayLastLine( video )
	     ? ( lines - line ) + c64DisplayFirstLine( video )
	     : c64DisplayFirstLine( video ) - line;
}

static bool waitForVSPMatrixWindow( IC64Bus &bus, C64VideoStandard video,
	                                u16 &line )
{
	line = bus.rasterLine();
	if ( hiddenRasterLinesLeft( video, line ) >= 24 ) return true;

	// The heartbeat calls this only after declaring the guest stalled. Keep the
	// guest and mirror queue frozen while the physical VIC advances to a hidden
	// interval. Poll the bus only every ~50us so this diagnostic wait does not
	// turn into thousands of back-to-back $D012 reads.
	const u32 hz = bus.hostCyclesPerSec();
	if ( !hz ) return false;
	const u64 started = bus.hostCycles();
	const u64 timeout = hz / 40u;       // 25ms: more than one NTSC/PAL frame
	const u64 interval = hz / 20000u ? hz / 20000u : 1u;
	u64 nextPoll = started + interval;
	while ( bus.hostCycles() - started < timeout )
	{
		const u64 now = bus.hostCycles();
		if ( now < nextPoll ) continue;
		nextPoll = now + interval;
		line = bus.rasterLine();
		if ( hiddenRasterLinesLeft( video, line ) >= 24 ) return true;
	}
	return false;
}

static bool captureVSPMatrix( CSuperCPU &scpu, const C64Signals &sig,
	                          SCPUVSPMatrixCapture &capture,
	                          bool requireClean, bool waitForWindow )
{
	CC64Memory &memory = scpu.memory();
	if ( memory.iecBusActive() ) return false;

	capture.state = 1;
	capture.captureAttempts++;
	capture.qualifyingFrame = s_VSPMatrixDiagnostic.qualifyingFrames;
	capture.traceTotal = memory.vspTraceTotal();
	capture.gamePhase = memory.m_RAM[ 0x9F88 ];
	const u32 logicalBase = memory.activeVICScreenBase();
	const u32 physicalBase = memory.activeScreenBase();
	if ( logicalBase >= 0x10000 || physicalBase >= 0x10000 ) return false;

	const u32 pending = scpu.writeBuffer().pendingInRange(
		logicalBase, SCPU_VIC_MATRIX_BYTES );
	if ( requireClean && pending )
	{
		capture.pendingWaits++;
		return false;
	}

	IC64Bus *bus = scpu.hostBus();
	if ( !bus ) return false;
	u16 before = 0xFFFF;
	const bool safe = waitForWindow
	                ? waitForVSPMatrixWindow( *bus, sig.video, before )
	                : ( ( before = bus->rasterLine() ),
	                    hiddenRasterLinesLeft( sig.video, before ) >= 24 );
	if ( !safe )
	{
		capture.unsafeWindowWaits++;
		return false;
	}

	// From here the observer does 1024 physical reads and a 17-shift compare
	// with the guest stopped. That is the only path in the normal runtime
	// configuration known to freeze the guest for more than a few raster
	// lines, so it must be able to name itself.
	memory.noteGuestStopCause( SCPU_GUEST_STOP_MATRIXDIAG );
	const u8 *ram = memory.ramShadow();
	for ( u32 i = 0; i < SCPU_VIC_MATRIX_BYTES; i++ )
	{
		const u16 logical = (u16)( logicalBase + i );
		s_VSPMatrixExpected[ i ] =
			scpu.writeBuffer().deliverValue( logical, ram[ logical ] );
	}
	for ( u32 i = 0; i < SCPU_VIC_MATRIX_BYTES; i++ )
		s_VSPMatrixPhysical[ i ] = bus->readRAM(
			(u16)( physicalBase + i ) );
	const u16 after = bus->rasterLine();

	capture.logicalBase = logicalBase;
	capture.physicalBase = physicalBase;
	capture.rasterBefore = before;
	capture.rasterAfter = after;
	capture.safeWindow = hiddenRasterLinesLeft( sig.video, after ) != 0;
	// Preserve the count as found BEFORE the comparison. In particular, the
	// stall slot deliberately does not drain an incomplete matrix first.
	capture.pendingAtCapture = pending;
	capture.directMatches = 0;
	capture.mismatchCount = 0;
	capture.firstMismatch = 0xFFFF;
	capture.lastMismatch = 0xFFFF;
	capture.mismatchSampleCount = 0;
	for ( u32 i = 0; i < SCPU_VIC_MATRIX_BYTES; i++ )
	{
		if ( s_VSPMatrixPhysical[ i ] == s_VSPMatrixExpected[ i ] )
		{
			capture.directMatches++;
			continue;
		}
		if ( capture.firstMismatch == 0xFFFF ) capture.firstMismatch = (u16)i;
		capture.lastMismatch = (u16)i;
		capture.mismatchCount++;
		if ( capture.mismatchSampleCount < SCPU_VSP_MATRIX_MISMATCH_SAMPLES )
		{
			SCPUVSPMatrixMismatch &m =
				capture.mismatch[ capture.mismatchSampleCount++ ];
			m.offset = (u16)i;
			m.expected = s_VSPMatrixExpected[ i ];
			m.physical = s_VSPMatrixPhysical[ i ];
		}
	}

	capture.bestShift = 0;
	capture.bestShiftMatches = capture.directMatches;
	capture.bestShiftCompared = SCPU_VIC_MATRIX_BYTES;
	for ( s32 shift = -8; shift <= 8; shift++ )
	{
		if ( shift == 0 ) continue;
		u32 matches = 0, compared = 0;
		for ( s32 physical = 0; physical < (s32)SCPU_VIC_MATRIX_BYTES;
		      physical++ )
		{
			const s32 expected = physical + shift;
			if ( expected < 0 || expected >= (s32)SCPU_VIC_MATRIX_BYTES )
				continue;
			compared++;
			if ( s_VSPMatrixPhysical[ physical ]
			     == s_VSPMatrixExpected[ expected ] )
				matches++;
		}
		if ( (u64)matches * capture.bestShiftCompared
		     > (u64)capture.bestShiftMatches * compared )
		{
			capture.bestShift = shift;
			capture.bestShiftMatches = matches;
			capture.bestShiftCompared = compared;
		}
	}
	capture.state = 2;
	s_VSPMatrixDiagnostic.capturedCount++;
	return true;
}

static void tryVSPMatrixDiagnostic( CSuperCPU &scpu,
	                                const C64Signals &sig )
{
	SCPUVSPMatrixDiagnostic &d = s_VSPMatrixDiagnostic;
	if ( s_VSPMatrixOwner != &scpu ) resetVSPMatrixDiagnostic( &scpu );
	if ( sig.machine != MACHINE_C64 ) return;

	CC64Memory &memory = scpu.memory();
	const u32 traceTotal = memory.vspTraceTotal();
	d.traceTotal = traceTotal;
	const u8 phase = memory.m_RAM[ 0x9F88 ];
	// D016 is the fine-scroll register and intentionally walks through several
	// values during Mario gameplay. D018=$CE plus a change in Mario's own $9F88
	// phase byte proves gameplay without requiring that phase to change at 60Hz.
	if ( memory.m_VICRegShadow[ 0x18 ] != 0xCE )
	{
		d.qualifyingFrames = 0;
		d.quietFrames = 0;
		s_VSPMatrixLastTraceTotal = traceTotal;
		s_VSPMatrixLastPhase = phase;
		s_VSPMatrixHavePhase = false;
		return;
	}

	if ( !s_VSPMatrixHavePhase )
	{
		s_VSPMatrixLastPhase = phase;
		s_VSPMatrixHavePhase = true;
	}
	else if ( phase != s_VSPMatrixLastPhase )
	{
		s_VSPMatrixLastPhase = phase;
		d.gameplaySeen = 1;
		if ( d.phaseChanges != 0xFF ) d.phaseChanges++;
	}

	const bool traceAdvanced = traceTotal != s_VSPMatrixLastTraceTotal;
	s_VSPMatrixLastTraceTotal = traceTotal;
	if ( !traceAdvanced )
	{
		if ( ++d.quietFrames > 1 ) d.qualifyingFrames = 0;
		return;
	}
	d.quietFrames = 0;
	if ( !d.gameplaySeen ) return;
	d.qualifyingFrames++;
	d.state = 1;

	for ( u32 i = 0; i < SCPU_VSP_MATRIX_CLEAN_CAPTURES; i++ )
	{
		SCPUVSPMatrixCapture &capture = d.capture[ i ];
		if ( capture.state == 2 ) continue;
		if ( d.qualifyingFrames < capture.targetFrame ) break;
		capture.state = 1;
		captureVSPMatrix( scpu, sig, capture, true, false );
		break; // At most one 1K observer per emulated frame.
	}
	if ( d.capture[ SCPU_VSP_MATRIX_CLEAN_CAPTURES - 1 ].state == 2 )
		d.state = 2;
}

void scpuVSPMatrixDiagnostic( SCPUVSPMatrixDiagnostic &out )
{
	out = s_VSPMatrixDiagnostic;
}

bool scpuCaptureVSPStallMatrixDiagnostic( CSuperCPU *scpu )
{
	if ( !scpu || s_VSPMatrixOwner != scpu
	     || !scpu->hostBus() || !s_VSPMatrixDiagnostic.gameplaySeen )
		return false;
	SCPUVSPMatrixCapture &capture =
		s_VSPMatrixDiagnostic.capture[ SCPU_VSP_MATRIX_STALL_SLOT ];
	if ( capture.state == 2 ) return true;
	return captureVSPMatrix( *scpu, scpu->hostBus()->signals(), capture,
	                         false, true );
}

// A K411 VIC-map change leaves as much as 9KB of matrix/graphics replay for
// the raster scheduler. A tight IEC poll is positive evidence that those
// chunks must not be introduced yet, even after the edge-only transaction
// window expires. Keep this policy outside CSuperCPU: growing the embedded
// object has already changed 64U takeover behaviour by moving CRADBus.
struct DeferredMapIECGuard
{
	const CWriteBuffer *owner;
	bool started;
	bool escaped;
	u64 startedAt;
};

static DeferredMapIECGuard s_DeferredMapIECGuard = { 0, false, false, 0 };

static bool mayStageDeferredMapRefresh( CWriteBuffer &buffer,
	                                    const CC64Memory &memory,
	                                    IC64Bus &bus )
{
	if ( s_DeferredMapIECGuard.owner != &buffer )
	{
		s_DeferredMapIECGuard.owner = &buffer;
		s_DeferredMapIECGuard.started = false;
		s_DeferredMapIECGuard.escaped = false;
		s_DeferredMapIECGuard.startedAt = 0;
	}

	if ( !buffer.hasDeferredMapRefresh() )
	{
		s_DeferredMapIECGuard.started = false;
		s_DeferredMapIECGuard.escaped = false;
		s_DeferredMapIECGuard.startedAt = 0;
		return true;
	}

	const bool edgeActive = memory.iecBusActive();
	const bool pollActive = memory.iecPollActive();
	if ( !edgeActive && !pollActive )
	{
		s_DeferredMapIECGuard.started = false;
		s_DeferredMapIECGuard.escaped = false;
		s_DeferredMapIECGuard.startedAt = 0;
		return true;
	}

	const u64 now = bus.hostCycles();
	if ( edgeActive )
	{
		// A fresh physical line event proves a healthy transfer is still making
		// progress. Restart the liveness interval; a long file transfer must not
		// age out merely because its many short handshakes add up to seconds.
		s_DeferredMapIECGuard.started = true;
		s_DeferredMapIECGuard.escaped = false;
		s_DeferredMapIECGuard.startedAt = now;
		return false;
	}

	if ( s_DeferredMapIECGuard.escaped )
		return true;
	if ( !s_DeferredMapIECGuard.started )
	{
		s_DeferredMapIECGuard.started = true;
		s_DeferredMapIECGuard.startedAt = now;
	}

	// This is a liveness escape, not a protocol-timing guess. A valid IEC
	// handshake cannot spend two wall-clock seconds in one unchanged poll;
	// after that the guest is already stuck and a stale physical display is
	// less useful than allowing it to converge for diagnosis.
	const u64 rate = bus.hostCyclesPerSec();
	if ( rate && now - s_DeferredMapIECGuard.startedAt >= rate * 2ULL )
	{
		s_DeferredMapIECGuard.escaped = true;
		return true;
	}
	return false;
}

CSuperCPU::CSuperCPU()
	: m_CPU( 0 ), m_Bus( 0 ), m_Running( false ), m_BootmapEnabled( false ),
	  m_C128Mode( SCPU_C128_MODE_AUTO ),
	  m_MirrorDisplayBudget( SCPU_MIRROR_DISPLAY_BYTES_DEFAULT ),
	  m_FrameHook( 0 ), m_FrameHookCtx( 0 )
{
}

// Lets CC64Memory read the 65816's PC and cycle count without including its
// header or knowing its type. Packed into one u64 so a forensics hook costs one
// call and not two; the cycle half is the LOW 32 bits of m_Cycles, the same
// field and the same clock domain the interrupt ring stamps, which is what
// makes the two rings comparable.
static u64 scpuCoreProbe( void *ctx )
{
	const CW65C816 *core = (const CW65C816 *)ctx;
	return ( (u64)(u32)core->cycles() << 32 )
	     | (u32)( ( (u32)core->m_PBR << 16 ) | core->m_PC );
}

void CSuperCPU::disablePhysicalMirror()
{
	// Core 1 presents directly from shadow RAM, so no later write may enter the
	// physical delivery queue. Keep the buffer attached as a timing-only policy
	// sink: the real SuperCPU still has a one-deep posted C64-RAM write slot even
	// when this implementation deliberately sends no corresponding VIC byte.
	m_WriteBuffer.discard();
	m_WriteBuffer.setDeliveryEnabled( false );
	m_Memory.setMirrorSink( &m_WriteBuffer );
	m_Memory.enablePostedWriteTiming( true );
	m_MirrorHalted = true;
}

void CSuperCPU::enablePhysicalMirror()
{
	// Forget any timing-only history, restore the ordinary delivery policy, and
	// rebuild just the VIC-visible working set. runFrame() performs the actual
	// writes in its established raster-safe installments; this call itself does
	// not touch the physical bus.
	// Collision bits accumulated by the physical VIC while it displayed stale
	// memory must not leak into the newly-selected mode's first guest read.
	m_Memory.clearPhysicalVICCollisionLatches();
	m_WriteBuffer.discard();
	m_WriteBuffer.setDeliveryEnabled( true );
	m_Memory.setMirrorSink( &m_WriteBuffer );
	m_Memory.enablePostedWriteTiming( false );
	m_MirrorHalted = false;

	const u32 screen = m_Memory.activeScreenBase();
	if ( screen < 0x10000 )
		m_WriteBuffer.invalidateRange( (u16)screen, 1024 );

	const u32 bitmap = m_Memory.activeBitmapBase();
	if ( bitmap < 0x10000 )
		m_WriteBuffer.invalidateRange( (u16)bitmap, 8192 );
	else
	{
		const u32 charset = m_Memory.activeCharsetBase();
		if ( charset < 0x10000 )
			m_WriteBuffer.invalidateRange( (u16)charset, 2048 );
	}

	// Sprite data is independent of text/bitmap mode. Read pointers from the
	// authoritative Pi shadow even when the matrix itself is under I/O; the
	// existing relocation policy handles any shape selected from $D000-$DFFF.
	const u8 enabled = m_Memory.vicRegister( 0x15 );
	const u32 logicalScreen = m_Memory.activeVICScreenBase();
	const u32 bank = m_Memory.activeVICBankBase();
	const u8 *ram = m_Memory.ramShadow();
	for ( u32 sprite = 0; sprite < 8; sprite++ )
	{
		if ( !( enabled & ( 1u << sprite ) ) ) continue;
		const u8 pointer = ram[ ( logicalScreen + 0x3F8 + sprite ) & 0xFFFF ];
		const u32 shape = bank + (u32)pointer * 64;
		if ( shape < 0x10000 )
			m_WriteBuffer.invalidateRange( (u16)shape, 64 );
	}
}

// $FF00 is ordinary RAM, so the trigger cannot arrive through the I/O
// interceptor. The memory layer calls this on every write to that address.
void CSuperCPU::reuIRQTrampoline( void *context, bool level )
{
	( (CSuperCPU *)context )->m_Memory.setExternalIRQ( level );
}

void CSuperCPU::reuFF00Trampoline( void *context )
{
	( (CSuperCPU *)context )->m_REU.noteFF00Write();
}

bool CSuperCPU::init( IC64Bus *bus, SCPUCoreType core, u32 simmMB,
                      u8 reuSize )
{
	m_Bus = bus;

	if ( !m_Bus->acquire() )
		return false;

	m_Memory.attachBus( m_Bus );
	m_Memory.enablePostedWriteTiming( false );
	m_WriteBuffer.setDeliveryEnabled( true );
	m_Memory.setMirrorSink( &m_WriteBuffer );
	// The REU shares the memory layer's single I/O interceptor with the
	// accelerator registers. Attach the primary BEFORE installing the chain:
	// setIOInterceptor() caches the primary's live DOS-extension state pointer.
	m_REU.init( reuSize );
	m_REUHost.attach( &m_Memory );
	m_REU.attachHost( &m_REUHost );
	m_REU.setIRQHook( &CSuperCPU::reuIRQTrampoline, this );	// K550
	m_REUInterceptor.attach( &m_REU );
	m_IOChain.attach( &m_Registers, &m_REUInterceptor );
	m_Memory.setIOInterceptor( &m_IOChain );
	if ( m_REU.present() )
		m_Memory.setFF00Hook( &CSuperCPU::reuFF00Trampoline, this );

	m_WriteBuffer.attach( m_Bus, m_Memory.m_RAM );
	m_WriteBuffer.attachDisplayTranslation( &m_Memory );
	m_WriteBuffer.attachHotShapeBlocks( m_Memory.m_HotShapeBlocks,
	                                    &m_Memory.m_HotShapeGeneration );
	m_WriteBuffer.attachRelocation( m_Memory.m_PtrReloc, m_Memory.m_RelocInUse,
	                                &m_Memory.m_RelocCount );

	// SuperRAM, and the 24-bit space it lives in. Bank 0 of that space is the
	// C64 itself; everything above is the accelerator's own memory and never
	// touches the expansion port, which is why it runs at full speed.
	m_FastRAM.init( simmMB );
	m_MemoryMap.attachBank0( &m_Memory );
	m_MemoryMap.attachFastRAM( &m_FastRAM );
	m_Registers.attach( &m_WriteBuffer );
	m_Registers.attachBank1( m_MemoryMap.m_Bank1 );
	m_Registers.attachFastRAM( &m_FastRAM );
	// $D0B0 on an SCPU64 reports only the hardware revision.  Native SCPU128
	// mode has its own identity below; C64 mode on a physical C128 deliberately
	// keeps using the proven SCPU64-compatible path for now.
	m_Registers.setHardwareVersion( SCPU_V2 );
	// A physical C128 remains MACHINE_C128 after the Commodore key has selected
	// C64 mode, so machine type alone is not a mode discriminator.  Nor can a
	// DMA master read the 8502's internal $0001 port -- that was the source of
	// nondeterministic C64/native selection in kernel117.  AUTO instead checks
	// the stable $FF01-$FF04 view after the Z80 handoff: native mode exposes the
	// 8722 presets captured on real hardware (3F 7F 01 41), while C64 mode
	// exposes ordinary KERNAL bytes.  Bring-up can override this explicitly.
	bool scpu128Mode = false;
	if ( m_Bus->signals().machine == MACHINE_C128
	     && m_MemoryMap.romLength() >= 0x20000 )
	{
		if ( m_C128Mode == SCPU_C128_MODE_NATIVE )
			scpu128Mode = true;
		else if ( m_C128Mode == SCPU_C128_MODE_AUTO )
		{
			const u8 p1 = m_Bus->read( 0xFF01 );
			const u8 p2 = m_Bus->read( 0xFF02 );
			const u8 p3 = m_Bus->read( 0xFF03 );
			const u8 p4 = m_Bus->read( 0xFF04 );
			scpu128Mode = p1 == 0x3F && p2 == 0x7F
			           && p3 == 0x01 && p4 == 0x41;
		}
	}
	m_Registers.setSCPU128Mode( scpu128Mode );
	m_Memory.setSCPU128Mode( scpu128Mode );

	// Fill in whichever ROM images the caller did not supply by reading them off
	// the live machine. This is the zero-configuration path: no files needed,
	// and the KERNAL you end up running is the one actually fitted to the
	// computer. Supplying one image and not the other is fine.
	if ( !m_Memory.snapshotROMsFromBus() )
	{
		// Never leave the machine halted under /DMA because we failed to start.
		// The 6510 is off the bus until somebody releases it, and if we simply
		// return the C64 sits frozen with no way back short of a power cycle.
		m_Bus->release();
		return false;
	}

	// Which core, and -- just as importantly -- what it is attached to.
	//
	// The 65816 goes on the 24-bit memory map, so bank 0 is the C64 and
	// everything above it is SuperRAM. The 6502 goes straight to CC64Memory
	// instead: it has no way to name an address above $FFFF, so the map would be
	// a dispatch on the hot path that could never take its second branch.
	switch ( core )
	{
	case SCPU_CORE_65816:
		m_CPU = &m_Core65816;
		m_Core65816.attachFastBus( &m_MemoryMap );
		m_Registers.trackEmulationMode( &m_Core65816.m_E );
		// So the memory layer's watched-write and $D012-read forensics can
		// stamp entries in the CORE's clock domain and name the writer. Called
		// only from those two rare hooks -- see CC64Memory::setCPUProbe.
		m_Memory.setCPUProbe( &scpuCoreProbe, &m_Core65816 );
		break;

	case SCPU_CORE_6502:
	default:
		m_CPU = &m_Core6502;
		m_CPU->attachBus( &m_Memory );
		m_Registers.trackEmulationMode( 0 );
		m_Registers.setEmulationMode( true );
		break;
	}

	// Leave m_RMWDummyWrite alone -- i.e. ON, the NMOS 6510 behaviour.
	//
	// It is tempting to switch it off on the grounds that a 65816 runs an
	// internal cycle where a 6510 emits a dummy write of the original byte. But
	// the 65816 does that only in NATIVE mode. In EMULATION mode -- the mode a
	// C64 boots in, and the mode CM6502 is standing in for -- it emits the dummy
	// write exactly like a 6510, deliberately, because that is what a drop-in
	// 6502 replacement has to do. Measured 10000/10000 on INC abs, and VICE
	// gates the same behaviour on reg_emul.
	//
	// It matters: INC $D019 and LSR $D019 are the two standard VIC-II interrupt
	// acknowledgements. INC $D019 reads $81 and writes $82, and bit 0 of $82 is
	// clear -- so without the dummy write of the ORIGINAL $81 the raster latch
	// is never cleared and the handler re-enters forever. That is a hang, worth
	// far more than the ~1us the extra bus cycle costs.
	//
	// The flag stays as a knob for one open hardware question: whether the
	// SuperCPU's gate array forwards a cycle with VDA and VPA both low. If
	// raster interrupts ever misbehave in a way that points here, this is the
	// first thing to flip. See Docs/SuperCPU64/65816-reference.md section 6 and U2.

	// Measure the interpreter before pacing is armed at a real rate --
	// reset() below re-seeds bank 1 over the top of the benchmark loop.
	if ( core == SCPU_CORE_65816 )
		benchmark65816();

	// Hold the emulated CPU to real time. Without this a cycle count is not a
	// duration, and everything that measures time by counting -- IEC transfers,
	// CIA-timed loops, raster-chasing code -- behaves wrongly.
	m_Memory.setPacing( m_Bus->hostCyclesPerSec(), currentClockHz() );

	// Re-arm the pacer the moment a speed register is written, not at the next
	// frame boundary. CMD's KERNAL drops to 1MHz via $D07A immediately before
	// an IEC transaction; a frame-boundary catch-up leaves that transaction's
	// first 20ms running at turbo pacing.
	m_Registers.setSpeedHook( []( void *ctx )
	{
		CSuperCPU *self = (CSuperCPU *)ctx;
		self->m_Memory.setPacing( self->m_Bus->hostCyclesPerSec(),
		                          self->currentClockHz() );
		if ( self->m_CPU ) self->m_CPU->requestRunBreak();
	}, this );
	m_Memory.setTimingHook( []( void *ctx )
	{
		CSuperCPU *self = (CSuperCPU *)ctx;
		if ( self->m_CPU ) self->m_CPU->requestRunBreak();
	}, this );

	// Opening or closing the register bank moves the KERNAL shadow between
	// bank 1 $E000 (KT) and $6000 (KS), and CSuperCPURegisters applies that
	// through a raw u32*, so the register write is the only thing that knows
	// the read map changed. Installed here, ahead of the reset() below,
	// because reset() calls trackKernalShadow() and
	// CSuperCPURegisters::reset(), both of which apply the shadow base and
	// must already be able to invalidate when they do.
	m_Registers.setMapHook( []( void *ctx )
	{
		CSuperCPU *self = (CSuperCPU *)ctx;
		self->m_Memory.rebuildReadDecode();
	}, this );

	reset();
	// reset() deliberately invalidates every CIA shadow, so establish the
	// deterministic C64 KERNAL direction state only afterwards. A physical C128
	// running the C64 personality belongs on this path too; future native C128
	// mode does not. acquire() still owns /DMA here, therefore no host CPU can
	// change the latch behind the shadow before guest execution begins.
	if ( !scpu128Mode )
		m_Memory.initializeC64CIA2();
	return true;
}

void CSuperCPU::reset()
{
	// A reset invalidates the old program's staged display writes. Sending them
	// now would be an unbounded burst at an arbitrary raster position, followed
	// immediately by clearing the shadow anyway.
	m_WriteBuffer.discard();
	// Cancel the previous program's armed DMA and event flags. Expansion RAM
	// itself survives this reset, as it does in CREU's standalone reset path.
	m_REU.reset();
	m_FrameTickDebt = 0;
	m_DisplayScrubPhaseStart = 0;
	m_DisplayScrubPhaseOn = m_DisplayScrubEnabled
	                      && m_DisplayScrubPeriodSeconds == 0;
	m_DisplayScrubBitmapSeen = false;
	m_ResyncDiagnosticAwaitingDrain = false;
	m_ResyncDiagnosticHolding = false;
	m_ResyncDiagnosticPhase = SCPU_RESYNC_DIAG_IDLE;
	m_ResyncDiagnosticFramesRemaining = 0;
	m_ResyncDiagnosticStartHash = 0;
	m_ResyncDiagnosticShadowChanged = false;
	m_ResyncDiagnosticRepairCallsRemaining = 0;
	s_IECEpochDiagnosticCount = 0;
	s_IECEpochDiagnosticWrite = 0;
	s_IECEpochDiagnosticSequence = 0;
	s_IECEpochDiagnosticCurrent = 0;
	s_IECEpochDiagnosticActive = false;
	resetVSPMatrixDiagnostic( this );
	for ( u32 i = 0; i < SCPU_IEC_EPOCH_DIAG_CAPACITY; i++ )
	{
		SCPUIECEpochDiagnostic empty = {};
		s_IECEpochDiagnostics[ i ] = empty;
	}
	m_WriteBuffer.beginRangeWriteCount( 0xFFFFFFFF, 0 );
	m_Memory.reset();

	// Bootmap, before the registers are reset -- CSuperCPURegisters::reset()
	// drives the live flag through trackBootmap(), so the ROM pointer has to be
	// in place first or the flag would come up set with nothing behind it.
	//
	// Requires at least 64K of image: bootmap indexes the EPROM 1:1 with the
	// 16-bit address, so anything smaller would read past the end. Without a
	// usable image the machine simply boots its own KERNAL, which is the
	// configuration everything up to now has been running in.
	const bool bootmapUsable = m_BootmapEnabled
	                        && m_MemoryMap.romImage() != 0
	                        && m_MemoryMap.romLength() >= 0x10000;

	m_Memory.setBootmapROM( bootmapUsable ? m_MemoryMap.romImage() : 0,
	                       bootmapUsable ? m_MemoryMap.romLength() : 0 );
	m_Registers.trackBootmap( bootmapUsable ? &m_Memory.m_BootmapActive : 0 );
	if ( !bootmapUsable )
		m_Memory.m_BootmapActive = false;

	// The BASIC and KERNAL windows are served from bank-1 SRAM, not from the
	// snapshotted ROMs -- see CC64Memory::setROMShadow(). Seed that SRAM with
	// the snapshots so a machine that never runs the accelerator's boot code
	// behaves exactly as it did before this existed: same ROMs, same banner.
	//
	// If the SuperCPU's own boot ROM does run, it overwrites these with its
	// patched copies, which is the entire point. Re-seeding on every reset is
	// deliberate: bootmap comes back on at reset too, so the boot code gets to
	// install its patches again, and anything left over from a previous run
	// cannot persist into a fresh boot.
	// Both KERNAL windows get seeded, because which one is live depends on
	// whether the register bank happens to be open: $E000 for KT, $6000 for KS.
	// Seeding only one leaves the machine reading uninitialised SRAM the moment
	// software opens the registers.
	for ( u32 i = 0; i < C64_BASIC_SIZE; i++ )
		m_MemoryMap.m_Bank1[ 0xA000 + i ] = m_Memory.m_Basic[ i ];
	for ( u32 i = 0; i < C64_KERNAL_SIZE; i++ )
	{
		m_MemoryMap.m_Bank1[ 0xE000 + i ] = m_Memory.m_Kernal[ i ];	// KT
		m_MemoryMap.m_Bank1[ 0x6000 + i ] = m_Memory.m_Kernal[ i ];	// KS
	}

	m_Memory.setROMShadow( m_MemoryMap.m_Bank1 );
	m_Registers.trackKernalShadow( &m_Memory.m_KernalShadowBase );

	m_Registers.reset();

	// CSuperCPURegisters::reset() applied the hardware's $C7 power-on mirror
	// policy. Do not override it out of band: the value reported at $D0B3/$D0B4
	// and the policy actually used by the buffer must remain the same state.
	m_WriteBuffer.resetStats();
	// K557 (CODEX): resetStats() has just zeroed the delivery counter the
	// pacer baselines were taken from in m_Memory.reset(); take them again.
	m_Memory.m_MirrorPaceSeenDelivered = m_WriteBuffer.m_BytesFlushed;
	m_Memory.m_TurboCreditSeenDelivered = m_WriteBuffer.m_BytesFlushed;

	// K542: the registers just returned to their power-on speed, but the
	// memory layer still held the previous program's rate (and the clock
	// factors CC64Memory::reset() latched from it). runFrame() repaired that
	// before the first instruction; a caller stepping the core directly ran
	// the C64 clock and CIA2 timers 20x fast after a 1 MHz program.
	if ( m_Bus )
		m_Memory.setPacing( m_Bus->hostCyclesPerSec(), currentClockHz() );

	m_Memory.resyncPacing();

	if ( m_CPU )
		m_CPU->reset();
}

u32 CSuperCPU::iecEpochDiagnosticCount() const
{
	return s_IECEpochDiagnosticCount;
}

bool CSuperCPU::iecEpochDiagnostic( u32 index,
	                                SCPUIECEpochDiagnostic &out ) const
{
	if ( index >= s_IECEpochDiagnosticCount )
		return false;
	const u32 oldest = s_IECEpochDiagnosticCount == SCPU_IEC_EPOCH_DIAG_CAPACITY
	                 ? s_IECEpochDiagnosticWrite : 0;
	out = s_IECEpochDiagnostics[
		( oldest + index ) % SCPU_IEC_EPOCH_DIAG_CAPACITY ];
	return true;
}

void scpuFreezeIECEpochDiagnostic( const CSuperCPU *scpu, u32 hostHz )
{
	s_FrozenIECEpochDiagnosticCount = 0;
	s_FrozenIECEpochHostHz = hostHz;
	if ( !scpu ) return;

	u32 count = scpu->iecEpochDiagnosticCount();
	if ( count > SCPU_IEC_EPOCH_DIAG_CAPACITY )
		count = SCPU_IEC_EPOCH_DIAG_CAPACITY;
	for ( u32 i = 0; i < count; i++ )
		if ( scpu->iecEpochDiagnostic( i,
		                               s_FrozenIECEpochDiagnostics[ i ] ) )
			s_FrozenIECEpochDiagnosticCount++;
}

u32 scpuFrozenIECEpochDiagnosticCount()
{
	return s_FrozenIECEpochDiagnosticCount;
}

u32 scpuFrozenIECEpochHostHz()
{
	return s_FrozenIECEpochHostHz;
}

bool scpuFrozenIECEpochDiagnostic( u32 index,
	                               SCPUIECEpochDiagnostic &out )
{
	if ( index >= s_FrozenIECEpochDiagnosticCount ) return false;
	out = s_FrozenIECEpochDiagnostics[ index ];
	return true;
}

void CSuperCPU::updateIECEpochDiagnostic()
{
	if ( !m_Bus ) return;
	const bool active = m_Memory.iecBusActive();
	if ( active == s_IECEpochDiagnosticActive ) return;

	const u64 now = m_Bus->hostCycles();
	if ( active )
	{
		const u32 slot = s_IECEpochDiagnosticWrite;
		s_IECEpochDiagnosticWrite =
			( s_IECEpochDiagnosticWrite + 1 ) % SCPU_IEC_EPOCH_DIAG_CAPACITY;
		if ( s_IECEpochDiagnosticCount < SCPU_IEC_EPOCH_DIAG_CAPACITY )
			s_IECEpochDiagnosticCount++;

		SCPUIECEpochDiagnostic empty = {};
		SCPUIECEpochDiagnostic &d = s_IECEpochDiagnostics[ slot ];
		d = empty;
		d.valid = 1;
		d.sequence = ++s_IECEpochDiagnosticSequence;
		d.d011 = m_Memory.vicRegister( 0x11 );
		d.d016 = m_Memory.vicRegister( 0x16 );
		d.d018 = m_Memory.vicRegister( 0x18 );
		u8 ddra = 0;
		d.dd00Valid = m_Memory.trackedCIA2Snapshot( d.dd00, ddra ) ? 1 : 0;
		d.bitmapMode = ( d.d011 & 0x20 ) ? 1 : 0;
		d.screenBase = m_Memory.activeVICScreenBase();
		d.graphicsBase = d.bitmapMode ? m_Memory.activeBitmapBase()
		                                : m_Memory.activeCharsetBase();
		d.pendingAtEntry = m_WriteBuffer.pending();
		d.matrixPendingAtEntry =
			m_WriteBuffer.pendingInRange( d.screenBase, 1024 );
		d.activeStartedAt = now;

		m_WriteBuffer.beginRangeWriteCount( d.screenBase, 1024 );
		s_IECEpochDiagnosticCurrent = slot;
		s_IECEpochDiagnosticActive = true;
		return;
	}

	SCPUIECEpochDiagnostic &d =
		s_IECEpochDiagnostics[ s_IECEpochDiagnosticCurrent ];
	m_WriteBuffer.endRangeWriteCount( d.matrixWritesAccepted,
	                                 d.matrixWritesCoalesced );
	d.quietSeen = 1;
	d.activeHostCycles = now - d.activeStartedAt;
	d.quietStartedAt = now;
	d.pendingAtQuiet = m_WriteBuffer.pending();
	d.matrixPendingAtQuiet =
		m_WriteBuffer.pendingInRange( d.screenBase, 1024 );
	if ( d.matrixPendingAtQuiet == 0 ) d.matrixDrained = 1;
	if ( d.pendingAtQuiet == 0 ) d.allDrained = 1;
	s_IECEpochDiagnosticActive = false;
}

void CSuperCPU::noteIECEpochDrainOpportunity()
{
	if ( !m_Bus || m_Memory.iecBusActive() ) return;
	for ( u32 i = 0; i < s_IECEpochDiagnosticCount; i++ )
	{
		const u32 oldest =
			s_IECEpochDiagnosticCount == SCPU_IEC_EPOCH_DIAG_CAPACITY
			? s_IECEpochDiagnosticWrite : 0;
		SCPUIECEpochDiagnostic &d = s_IECEpochDiagnostics[
			( oldest + i ) % SCPU_IEC_EPOCH_DIAG_CAPACITY ];
		if ( !d.valid || !d.quietSeen || d.allDrained ) continue;

		d.opportunitiesSinceQuiet++;
		if ( !d.matrixDrained
		     && m_WriteBuffer.pendingInRange( d.screenBase, 1024 ) == 0 )
		{
			d.matrixDrained = 1;
			d.matrixDrainOpportunities = d.opportunitiesSinceQuiet;
			d.matrixDrainHostCycles = m_Bus->hostCycles() - d.quietStartedAt;
		}
		if ( m_WriteBuffer.empty() )
		{
			d.allDrained = 1;
			d.allDrainOpportunities = d.opportunitiesSinceQuiet;
			d.allDrainHostCycles = m_Bus->hostCycles() - d.quietStartedAt;
		}
	}
}

u32 CSuperCPU::displayShadowHash() const
{
	// This is not guest-visible and never touches the physical bus. A change
	// during the hold means ordinary guest writes could have repaired the
	// physical picture and the visual A/B result is therefore confounded.
	const u8 *ram = m_Memory.ramShadow();
	u32 hash = 2166136261u;
	const u32 bases[ 2 ] = {
		m_Memory.activeScreenBase(), m_Memory.activeBitmapBase()
	};
	const u32 lengths[ 2 ] = { 1024, 8192 };
	for ( u32 region = 0; region < 2; region++ )
	{
		if ( bases[ region ] >= 0x10000 ) continue;
		for ( u32 i = 0; i < lengths[ region ]; i++ )
			hash = ( hash ^ ram[ ( bases[ region ] + i ) & 0xFFFF ] )
			     * 16777619u;
	}
	return hash;
}

void CSuperCPU::updateResyncDiagnostic( bool sawIEC, C64VideoStandard video )
{
	if ( sawIEC )
	{
		// A later serial burst restarts the observation window. Background resync
		// is already gated while IEC is live, so no transition log is needed yet.
		m_ResyncDiagnosticAwaitingDrain = true;
		m_ResyncDiagnosticHolding = false;
		m_ResyncDiagnosticPhase = SCPU_RESYNC_DIAG_IDLE;
		m_ResyncDiagnosticFramesRemaining = 0;
		m_ResyncDiagnosticShadowChanged = false;
		m_ResyncDiagnosticRepairCallsRemaining = 0;
		return;
	}

	if ( m_ResyncDiagnosticAwaitingDrain )
	{
		// Let ordinary dirty delivery finish first. The static picture under test
		// must be fully settled before withholding only the unconditional sweep.
		if ( !m_WriteBuffer.empty() ) return;
		m_ResyncDiagnosticAwaitingDrain = false;
		m_ResyncDiagnosticHolding = true;
		m_ResyncDiagnosticPhase = SCPU_RESYNC_DIAG_HOLD;
#ifdef SCPU_HOST_BUILD
		m_ResyncDiagnosticFramesRemaining = 2;
#else
		m_ResyncDiagnosticFramesRemaining = video == VIDEO_PAL ? 500 : 600;
#endif
		m_ResyncDiagnosticStartHash = displayShadowHash();
		m_ResyncDiagnosticShadowChanged = false;
		m_ResyncDiagnosticRepairCallsRemaining = 0;
		m_ResyncDiagnosticGeneration++;
		return;
	}

	if ( m_ResyncDiagnosticHolding )
	{
		if ( m_ResyncDiagnosticFramesRemaining )
			m_ResyncDiagnosticFramesRemaining--;
		if ( m_ResyncDiagnosticFramesRemaining ) return;

		m_ResyncDiagnosticHolding = false;
		m_ResyncDiagnosticShadowChanged =
			displayShadowHash() != m_ResyncDiagnosticStartHash;

		const u32 bitmap = m_Memory.activeBitmapBase();
		const bool bitmapActive = bitmap < 0x10000;
		const u32 graphics = bitmapActive
		                   ? bitmap : m_Memory.activeCharsetBase();
		const u32 graphicsLength = graphics < 0x10000
		                         ? ( bitmapActive ? 8192u : 2048u ) : 0u;
		// resyncDisplayed() round-robins one 1K matrix slot and one slot
		// per 1K of graphics. Sixteen 64-byte visits cover each slot.
		m_ResyncDiagnosticRepairCallsRemaining =
			16u * ( 1u + graphicsLength / 1024u );
		m_ResyncDiagnosticPhase = SCPU_RESYNC_DIAG_REPAIRING;
		m_ResyncDiagnosticGeneration++;
	}
}

void CSuperCPU::runResyncDiagnosticRepair( const C64Signals &sig )
{
	if ( m_ResyncDiagnosticPhase != SCPU_RESYNC_DIAG_REPAIRING
	     || !m_ResyncDiagnosticRepairCallsRemaining
	     || m_MirrorHalted || m_Memory.iecBusActive()
	     || !m_WriteBuffer.empty() )
		return;

	const u16 line = m_Bus->rasterLine();
	if ( !c64RasterIsSafeForBulkTransfer( sig.video, line ) ) return;

	const u32 bitmap = m_Memory.activeBitmapBase();
	const bool bitmapActive = bitmap < 0x10000;
	const u32 graphics = bitmapActive ? bitmap : m_Memory.activeCharsetBase();
	const u32 graphicsLength = graphics < 0x10000
	                         ? ( bitmapActive ? 8192u : 2048u ) : 0u;
	m_WriteBuffer.resyncDisplayed( m_Memory.activeScreenBase(), graphics,
	                               graphicsLength, 64, false, true, false );
	if ( --m_ResyncDiagnosticRepairCallsRemaining == 0 )
	{
		m_ResyncDiagnosticPhase = SCPU_RESYNC_DIAG_COMPLETE;
		m_ResyncDiagnosticGeneration++;
	}
}

void CSuperCPU::updateDisplayScrubPhase( bool bitmapActive )
{
	bool next = m_DisplayScrubEnabled;
	if ( m_DisplayScrubEnabled && m_DisplayScrubPeriodSeconds )
	{
		const u32 hz = m_Bus ? m_Bus->hostCyclesPerSec() : 0;
		const u64 now = m_Bus ? m_Bus->hostCycles() : 0;
		if ( bitmapActive && !m_DisplayScrubBitmapSeen )
		{
			m_DisplayScrubBitmapSeen = true;
			m_DisplayScrubPhaseStart = now;
		}
		if ( hz && m_DisplayScrubBitmapSeen )
		{
			const u64 interval = (u64)m_DisplayScrubPeriodSeconds * hz;
			next = interval && ( ( ( now - m_DisplayScrubPhaseStart ) / interval ) & 1 );
		}
		else
			next = false;
	}
	if ( next != m_DisplayScrubPhaseOn )
	{
		m_DisplayScrubPhaseOn = next;
		m_DisplayScrubPhaseGeneration++;
	}
}

void CSuperCPU::benchmark65816()
{
	// A representative emulation-mode loop, placed in bank 1 so neither the
	// fetches nor the data ever leave the Pi: immediate, ALU, absolute store
	// and load (DBR=1 keeps them in bank 1), index, taken branch.
	static const u8 loop[] = {
		0xA2, 0x00,				// LDX #$00
		0xA9, 0x55,				// LDA #$55
		0x49, 0xFF,				// EOR #$FF      <- loop
		0x8D, 0x00, 0xF1,		// STA $F100     (DBR=1 -> $01F100)
		0xAD, 0x00, 0xF1,		// LDA $F100
		0xE8,					// INX
		0xD0, 0xF5,				// BNE loop
		0x4C, 0x02, 0xF0		// JMP $F002
	};
	for ( u32 i = 0; i < sizeof( loop ); i++ )
		m_MemoryMap.m_Bank1[ 0xF000 + i ] = loop[ i ];

	// Pacing at an unreachable rate: the pacer never binds, and the interrupt
	// cache samples the GPIO only once per 200 emulated cycles, so neither
	// contaminates the measurement. reset() rearms the real rate afterwards.
	m_Memory.setPacing( m_Bus->hostCyclesPerSec(), 200000000u );

	m_Core65816.m_E   = true;
	m_Core65816.m_P   = (u8)( W65_M | W65_X | W65_I );	// I set: IRQs masked
	m_Core65816.m_PBR = 0x01;
	m_Core65816.m_DBR = 0x01;
	m_Core65816.m_PC  = 0xF000;
	m_Core65816.m_S   = 0x01FD;
	m_Core65816.applyE();		// the pokes above bypass the audited writers

#if !defined( SCPU_HOST_BUILD ) && defined( __aarch64__ )
	// Program four PMU event counters alongside the cycle counter the bus
	// timing already owns (PMCR is enabled in lowlevel_arm64). Event numbers
	// from the ARMv8 architectural set: 0x08 instructions retired, 0x01 L1I
	// refill, 0x03 L1D refill, 0x10 branch mispredicted.
	static const u32 events[ 4 ] = { 0x08, 0x01, 0x03, 0x10 };
	for ( u32 i = 0; i < 4; i++ )
	{
		asm volatile( "msr PMSELR_EL0, %0" : : "r"( (u64)i ) );
		asm volatile( "isb" );
		asm volatile( "msr PMXEVTYPER_EL0, %0" : : "r"( (u64)events[ i ] ) );
		asm volatile( "msr PMXEVCNTR_EL0, %0" : : "r"( (u64)0 ) );
	}
	u64 enset;
	asm volatile( "mrs %0, PMCNTENSET_EL0" : "=r"( enset ) );
	enset |= 0x0F;
	asm volatile( "msr PMCNTENSET_EL0, %0" : : "r"( enset ) );
	asm volatile( "isb" );
#endif

	const u64 c0 = m_Core65816.cycles();
	const u64 h0 = m_Bus->hostCycles();
	m_Core65816.run( 2000000 );
	const u64 dh = m_Bus->hostCycles() - h0;
	const u64 dc = m_Core65816.cycles() - c0;

	m_BenchArmPerEmuCycle = dc ? (u32)( dh / dc ) : 0;

#if !defined( SCPU_HOST_BUILD ) && defined( __aarch64__ )
	if ( dc )
	{
		u64 ev[ 4 ];
		for ( u32 i = 0; i < 4; i++ )
		{
			asm volatile( "msr PMSELR_EL0, %0" : : "r"( (u64)i ) );
			asm volatile( "isb" );
			asm volatile( "mrs %0, PMXEVCNTR_EL0" : "=r"( ev[ i ] ) );
		}
		m_BenchInstrPer1k      = (u32)( ev[ 0 ] * 1000 / dc );
		m_BenchL1IRefillPer1k  = (u32)( ev[ 1 ] * 1000 / dc );
		m_BenchL1DRefillPer1k  = (u32)( ev[ 2 ] * 1000 / dc );
		m_BenchBranchMissPer1k = (u32)( ev[ 3 ] * 1000 / dc );
	}
#endif

	// The pure loop above intentionally isolates the interpreter, which also
	// made it blind to the two paths that dominate real accelerated software:
	// bank-0 dispatch and SuperRAM. Measure representative loops before reset
	// discards their scratch state. Keeping these separate tells us whether a
	// change improved decoding, mirroring, physical I/O, or private-memory
	// execution instead of hiding all four behind one flattering number.
	static const u8 bank0Loop[] = {
		0xA9, 0x55,             // LDA #$55
		0x49, 0xFF,             // EOR #$FF
		0x8D, 0x00, 0x70,       // STA $7000
		0xAD, 0x00, 0x70,       // LDA $7000
		0x4C, 0x02, 0x20        // JMP $2002
	};
	static const u8 screenLoop[] = {
		0xA9, 0x00,             // LDA #$00
		0x49, 0x01,             // EOR #$01
		0x8D, 0x00, 0x04,       // STA $0400
		0x4C, 0x02, 0xF2        // JMP $F202
	};
	static const u8 ioLoop[] = {
		0xA9, 0x00,             // LDA #$00
		0x49, 0x01,             // EOR #$01
		0x8D, 0x20, 0xD0,       // STA $D020
		0x4C, 0x02, 0xF3        // JMP $F302
	};
	static const u8 superLoop[] = {
		0xA9, 0x55,             // LDA #$55
		0x49, 0xFF,             // EOR #$FF
		0x8D, 0x00, 0x10,       // STA $1000 in DBR $02
		0xAD, 0x00, 0x10,       // LDA $1000 in DBR $02
		0x4C, 0x02, 0x00        // JMP $0002 in PBR $02
	};
	for ( u32 i = 0; i < sizeof( bank0Loop ); i++ ) m_Memory.m_RAM[ 0x2000 + i ] = bank0Loop[ i ];
	for ( u32 i = 0; i < sizeof( screenLoop ); i++ ) m_MemoryMap.m_Bank1[ 0xF200 + i ] = screenLoop[ i ];
	for ( u32 i = 0; i < sizeof( ioLoop ); i++ ) m_MemoryMap.m_Bank1[ 0xF300 + i ] = ioLoop[ i ];
	for ( u32 i = 0; i < sizeof( superLoop ); i++ ) m_FastRAM.write( 0x020000 + i, superLoop[ i ] );

	auto prepare = [this]( u8 pbr, u8 dbr, u16 pc, bool emulation )
	{
		m_Core65816.m_E   = emulation;
		m_Core65816.m_P   = (u8)( W65_M | W65_X | W65_I );
		m_Core65816.m_PBR = pbr;
		m_Core65816.m_DBR = dbr;
		m_Core65816.m_PC  = pc;
		m_Core65816.m_S   = 0x01FD;
		m_Core65816.applyE();
		m_Memory.m_BusEventCount = 0;
		m_Memory.m_PendingFastHalfCycles = 0;
		m_Memory.m_FastHalfCarry = 0;
		m_Memory.resyncPacing();
	};
	auto measure = [this]() -> u32
	{
		const u64 c0 = m_Core65816.cycles();
		const u64 h0 = m_Bus->hostCycles();
		m_Core65816.run( 500000 );
		const u64 dc = m_Core65816.cycles() - c0;
		return dc ? (u32)( ( m_Bus->hostCycles() - h0 ) / dc ) : 0;
	};

	prepare( 0x00, 0x00, 0x2000, true );
	m_BenchBank0ArmPerCycle = measure();
	prepare( 0x01, 0x00, 0xF200, true );
	m_BenchScreenArmPerCycle = measure();
	prepare( 0x01, 0x00, 0xF300, true );
	m_BenchIOArmPerCycle = measure();
	prepare( 0x02, 0x02, 0x0000, false );
	{
		const u64 stretch0 = m_Memory.m_RegionStretchCycles;
		const u64 cycle0 = m_Core65816.cycles();
		m_BenchSuperRAMArmPerCycle = measure();
		const u64 dc = m_Core65816.cycles() - cycle0;
		m_BenchSuperRAMStretchPer1k = dc
			? (u32)( ( m_Memory.m_RegionStretchCycles - stretch0 ) * 1000 / dc ) : 0;
	}
}

u32 CSuperCPU::currentClockHz() const
{
	return m_Registers.turboEnabled() ? SCPU_TURBO_HZ : SCPU_NORMAL_HZ;
}

// Drain mirrored RAM in small, independently raster-guarded bursts. A single
// sample cannot safely authorize thousands of writes: sprite DMA, badlines and
// ordinary beam progress can consume the window while the burst is still
// running. Re-sampling before every chunk lets the physical VIC steer us.
//
// Border bytes are effectively free -- nothing else wants the bus -- so the
// border budget is the whole remaining border. Display bytes are RATIONED but
// not forbidden, and that distinction is the point of this function.
//
// Mirroring only in the border bounds delivery at roughly 3KB per frame, and
// only on frames where a raster sample happens to catch the border at all. A
// game that redraws moving objects every frame queues more than that, so the
// queue ages: the VIC then fetches a MIXTURE of several frames' bytes for the
// objects that changed, while static scenery -- written once, delivered long
// ago -- stays perfect. That is precisely the observed artifact, moving pool
// balls rendered as blocks of mixed-frame garbage on a clean table.
//
// Writing non-screen data inside the picture is what a real REU does, and is
// safe for the same reason: busWriteByteBurst_p1 re-samples BA at the configured
// in-cycle point and hands the bus back whenever the VIC claims it, so a VIC
// fetch is never disturbed -- only our own write is delayed. The active screen
// matrix is the exception: even individually safe writes expose a mixture of
// the old and one-character-shifted matrices. It is skipped here and completed
// in short installments outside the picture.
// True when the given raster line is inside any enabled sprite's fetch span.
// The VIC steals its s-accesses on every line a sprite is visible and fetches
// the pointer and first data on the line BEFORE, so the span starts early.
// Those BA windows are narrow and abrupt -- unlike a badline's long low --
// and they are where a mid-display burst write can still collide: 3D Pool's
// flicker was exactly its static balls being hit by bursts of its own
// unchanging re-render traffic.
static bool c64LineInSpriteFetchSpan( const u8 *vic, u16 line )
{
	const u8 enabled = vic[ 0x15 ];
	if ( !enabled )
		return false;
	for ( u32 n = 0; n < 8; n++ )
	{
		if ( !( ( enabled >> n ) & 1 ) )
			continue;
		const u16 y = vic[ 1 + 2 * n ];
		// [y-3, y+21): fetch lead-in plus the 21 visible lines.
		if ( line + 3 >= y && line < (u16)( y + 21 ) )
			return true;
	}
	return false;
}

// K510 additions, all confined to the in-picture branch (see supercpu.h at
// SCPU_MIRROR_DISPLAY_CHUNK_DEFAULT): displayChunk bounds the physical burst
// inside the picture; with yieldToIRQ, /IRQ is sampled before each in-picture
// burst and an asserted line ends the opportunity (bounded by yieldRun, counted
// in yields); with activeAhead, active matrix/bitmap bytes whose text row the
// beam has not yet reached are delivered inside the picture instead of waiting
// for the border.
static void flushMirrorsRasterAware( CWriteBuffer &buffer, IC64Bus &bus,
                                     const C64Signals &sig, u32 displayBudget,
                                     u32 transferBudget, u32 screenBudget,
	                                 const u8 *vicShadow, u32 screenBase,
	                                 u32 bitmapBase,
	                                 bool stageMapRefresh,
	                                 u32 displayChunk, bool yieldToIRQ,
	                                 bool irqTakeable, u32 deepTransferBudget,
	                                 u32 &yieldRun, u64 &yields,
	                                 u64 *yieldDetail,
	                                 bool activeAhead,
	                                 const CC64Memory &mem,
	                                 u32 &stopLeft )
{
	// K564 (CODEX review of K563): stopLeft is the allowance of this whole
	// guest stop, shared with the colour drain and the clean sweep. The screen
	// and transfer budgets were each capped at MIRROR_POLL_CAP separately, so
	// one stop could still deliver twice the cap in two bursts. 0xFFFFFFFF =
	// no cap active, and then none of the three tests below can fire.
	const u32 perLine  = c64CyclesPerLine( sig.video );
	const u32 lines    = c64RasterLines( sig.video );
	const u32 maxChunk = 64;
	const u32 firstDisplayLine = c64DisplayFirstLine( sig.video );
	u32 displayLeft = displayBudget;
	u32 transferLeft = transferBudget;
	u32 screenLeft = screenBudget;
	// K511 deep-queue border installment; inside the picture the display
	// ration still bounds every cold byte, so only the border sees it.
	if ( deepTransferBudget > transferLeft
	     && buffer.pending() > SCPU_MIRROR_DEEP_QUEUE_BYTES )
		transferLeft = deepTransferBudget;

	while ( !buffer.empty() && ( transferLeft != 0 || screenLeft != 0 )
	        && stopLeft != 0 )
	{
		// K520: BEFORE THE RASTER QUERY, which is itself three physical reads
		// (5 to 7 C64 cycles with the guest stopped). In turbo with a raster
		// chain running, stay off the bus entirely from just before a
		// predicted edge until its handler has acknowledged, and while the
		// line is asserted and takeable. The first is a transient window and
		// is not charged to the yield bound; the second uses the same bound
		// as the asserted-line rule below.
		if ( yieldToIRQ && mem.turboRasterChain() )
		{
			if ( mem.turboHandlerWindow( bus.hostCycles() ) )
			{
				yields++;
				if ( yieldDetail ) yieldDetail[ 1 ]++;
				break;
			}
			if ( irqTakeable && yieldRun < SCPU_MIRROR_IRQ_YIELD_LIMIT
			     && bus.irqAsserted() )
			{
				yieldRun++;
				yields++;
				if ( yieldDetail ) yieldDetail[ 0 ]++;
				break;
			}
		}
		const u16 line = bus.rasterLine();
		const_cast<CC64Memory &>( mem ).noteBeamSample( line, bus.hostCycles() );	// K524
		u32 budgetBytes;
		bool inDisplay = false;
		bool displayPriority = false;
		u32 priorityBase = 0xFFFFFFFF, priorityLen = 0;
		u32 aheadRow = 0xFFFFFFFF;
		// K522: the buffer the program flipped away from, if any.
		bool backBurst = false;
		const bool backPriority = mem.backPriorityActive();
		// K524: the graphics range is the bitmap, or in turbo text mode the
		// 2K character set. A character set cannot be delivered by rows, so
		// inside the picture it is held whole and the border completes it:
		// Metal Dust animates its stars by rewriting glyphs, and piecemeal
		// in-picture delivery showed a star at its new place before the old
		// one was erased.
		u32 gfxBase = bitmapBase, gfxLen = 8000;
		bool gfxRows = true;
		if ( gfxBase >= 0x10000 && mem.charsetHoldActive() )
		{
			u32 l = 0;
			gfxBase = mem.activeGraphicsBase( l );
			gfxLen = l;
			gfxRows = false;
		}
		// A back range is usable only while nothing the VIC is showing lies
		// inside it.
		u32 backBase[ 2 ], backLen[ 2 ];
		bool backPend[ 2 ];
		for ( u32 i = 0; i < 2; i++ )
		{
			backBase[ i ] = backPriority ? mem.m_BackBase[ i ] : 0xFFFFFFFF;
			backLen[ i ]  = mem.m_BackLen[ i ];
			// K525 (CODEX, CHT 02:41): full interval intersection with the
			// active matrix and the active graphics range, not a test of
			// their bases -- a back range INSIDE the active charset leaked
			// past the charset hold.
			const u32 b0 = backBase[ i ], b1 = backBase[ i ] + backLen[ i ];
			const bool shows =
			    ( screenBase < 0x10000 && screenBase < b1
			      && screenBase + SCPU_VIC_MATRIX_BYTES > b0 )
			 || ( gfxBase < 0x10000 && gfxBase < b1 && gfxBase + gfxLen > b0 );
			backPend[ i ] = backBase[ i ] < 0x10000 && backLen[ i ] && !shows
			    && buffer.hasPendingInRange( backBase[ i ], backLen[ i ], false );
		}
		const bool backScreenPending = backPend[ 0 ];
		const bool backBitmapPending = !backPend[ 0 ] && backPend[ 1 ];
		const u32 backScreen = backBase[ 0 ], backBitmap = backBase[ 1 ];
		const u32 backPriLen = backPend[ 0 ] ? backLen[ 0 ] : backLen[ 1 ];

		if ( c64RasterIsSafeForBulkTransfer( sig.video, line ) )
		{
			// Below the display the window includes bottom border, vertical
			// blank and top border; above it, only the remaining top border.
			const u32 linesLeft = ( line > c64DisplayLastLine( sig.video ) )
			                    ? ( lines - line ) + c64DisplayFirstLine( sig.video )
			                    : c64DisplayFirstLine( sig.video ) - line;
			budgetBytes = ( linesLeft * perLine * 3 ) / 4;
			const bool screenPending = screenBase < 0x10000
			                        && buffer.hasPendingInRange(
			                             screenBase, SCPU_VIC_MATRIX_BYTES,
			                             stageMapRefresh );
			const bool bitmapPending = gfxBase < 0x10000
			                        && buffer.hasPendingInRange(
			                             gfxBase, gfxLen, stageMapRefresh );
			if ( screenPending || bitmapPending )
			{
				// Do not spend this opportunity on general FIFO traffic while a
				// matrix transaction is still incomplete. Its dedicated allowance
				// is larger, but every physical burst below remains 64 bytes and
				// the raster is sampled again before the next one.
				if ( screenLeft == 0 ) break;
				displayPriority = true;
				// Matrix first: its full 1K ring includes the normally unused tail
				// that VSP can expose, as well as bitmap colour selection. The bitmap
				// consumes the remaining hidden opportunities
				// and converges over subsequent frames without visible-picture tears.
				priorityBase = screenPending ? screenBase : gfxBase;
				priorityLen = screenPending ? SCPU_VIC_MATRIX_BYTES : gfxLen;
				if ( budgetBytes > screenLeft ) budgetBytes = screenLeft;
			}
			else if ( backPriority && screenLeft != 0
			          && ( backScreenPending || backBitmapPending ) )
			{
				// K522: the hidden buffer next, ahead of general traffic.
				displayPriority = true;
				backBurst = true;
				priorityBase = backScreenPending ? backScreen : backBitmap;
				priorityLen = backPriLen;
				if ( budgetBytes > screenLeft ) budgetBytes = screenLeft;
			}
			else
			{
				if ( transferLeft == 0 ) break;
				if ( budgetBytes > transferLeft ) budgetBytes = transferLeft;
			}
		}
		else if ( line < lines && !c64LineInSpriteFetchSpan( vicShadow, line ) )
		{
			// A real line, inside the picture, and no sprite fetching nearby.
			// Sprite fetch lines defer to the next slice rather than risk the
			// burst/BA race; the border branch keeps delivering regardless,
			// because parked multiplexer sprites would otherwise starve it
			// permanently.
			inDisplay = true;
			// K510 beam-ahead row: the first text row the beam has not
			// reached, with two lines of margin for the burst itself. Row r
			// occupies lines first+8r..first+8r+7, so r is ahead when
			// first+8r > line+2.
			if ( activeAhead )
				aheadRow = ( (u32)line + 2 < firstDisplayLine )
				         ? 0 : ( ( (u32)line + 2 - firstDisplayLine ) / 8 ) + 1;
			// K511: active matrix/bitmap rows still ahead of the beam are THIS
			// frame's picture; a byte owed there shows the previous frame's
			// pixels in a cell the beam is about to draw. They take the same
			// dedicated allowance the border gives an incomplete matrix, not
			// the general in-picture ration, so a flush that was still owed at
			// the flip is caught up ahead of the beam instead of being shown
			// stale and finished in the next border. The installment is still
			// one short burst, re-sampled against the raster and the IRQ rules
			// before the next. Matrix rows first (colour selection), then the
			// bitmap.
			bool aheadPending = false;
			if ( aheadRow < 25 && screenLeft != 0 )
			{
				if ( screenBase < 0x10000
				     && buffer.hasPendingInRange( screenBase + aheadRow * 40,
				                                  ( 25 - aheadRow ) * 40,
				                                  stageMapRefresh ) )
				{
					priorityBase = screenBase + aheadRow * 40;
					priorityLen  = ( 25 - aheadRow ) * 40;
					aheadPending = true;
				}
				else if ( gfxRows && bitmapBase < 0x10000
				          && buffer.hasPendingInRange( bitmapBase + aheadRow * 320,
				                                       ( 25 - aheadRow ) * 320,
				                                       stageMapRefresh ) )
				{
					priorityBase = bitmapBase + aheadRow * 320;
					priorityLen  = ( 25 - aheadRow ) * 320;
					aheadPending = true;
				}
			}
			if ( aheadPending )
			{
				displayPriority = true;
				budgetBytes = screenLeft;
			}
			else if ( backPriority && screenLeft != 0
			          && ( backScreenPending || backBitmapPending ) )
			{
				// K522: hidden, so the whole range is fair game mid-picture.
				displayPriority = true;
				backBurst = true;
				priorityBase = backScreenPending ? backScreen : backBitmap;
				priorityLen = backPriLen;
				budgetBytes = screenLeft;
			}
			else if ( displayLeft != 0 && transferLeft != 0 )
				budgetBytes = displayLeft < transferLeft ? displayLeft : transferLeft;
			else
				break;		// the in-picture ration is spent
		}
		else
		{
			// Torn or unknown raster. An unusable sample must never authorize
			// a transfer.
			break;
		}

		if ( budgetBytes > stopLeft ) budgetBytes = stopLeft;		// K564
		const u32 chunkCap = inDisplay ? displayChunk : maxChunk;
		const u32 chunk0 = budgetBytes < chunkCap ? budgetBytes : chunkCap;
		if ( chunk0 == 0 )
			break;

		// K510/K511 IRQ yield. A burst here stops the guest for its whole
		// length while the real /IRQ waits; a raster handler that should have
		// run at the top of that burst runs a line or two low -- and when the
		// NEXT compare in a chain of raster interrupts is only a line further
		// on, the handler sets it after the beam has passed it and the whole
		// chain slips to the next frame. Super Galaxy Rescue 64's sky gradient
		// is such a chain, one step every two lines, and the K510 card round
		// showed its chain taking 44-50 ms a pass instead of 20. Two rules, both
		// only while the guest can take the interrupt (I clear) and the VIC
		// raster interrupt is enabled: an asserted line ends the opportunity
		// now; a compare that is imminent shrinks the burst so it ends before
		// the compare line, or ends the opportunity when there is no room. Both
		// are bounded by the same consecutive-yield limit, so a program whose
		// compare is always a line away still gets drained every ninth time.
		u32 chunk = chunk0;
		bool forcedBurst = false;	// K515: the bound expired; one burst, then out
		if ( yieldToIRQ )
		{
			// The asserted-line rule needs the guest ABLE to take the interrupt;
			// the imminent-compare rule does not. The guest sitting with I set
			// is very often the raster handler itself, about to set the next
			// compare of its chain -- a full burst there is exactly the slip.
			const bool asserted = irqTakeable && bus.irqAsserted();
			bool yieldNow = asserted;
			// K515: a yield the edge clock asked for. It is not a stall of
			// the flusher -- the clock will find room after the next handler
			// -- so it is counted but never charged against the bound.
			bool clockedYield = false;
			if ( !yieldNow && ( vicShadow[ 0x1A ] & 0x01 ) && line < lines )
			{
				const u32 compare = (u32)vicShadow[ 0x12 ]
				                  | ( ( vicShadow[ 0x11 ] & 0x80 ) ? 0x100u : 0u );
				if ( compare < lines )
				{
					// Lines until the compare line begins, less the one the
					// beam is already part-way through.
					const u32 toIRQ = ( compare + lines - line ) % lines;
					// K515: CYCLE-ACCURATE SIZING FROM THE RASTER EDGE. The
					// line-granular rule below cannot tell cycle 20 of the line
					// before a compare from cycle 60, so it yields for the whole
					// line, and a chain that steps every line (Galaxy Rescue's
					// flight: 177,178,179 ... 187-191) exhausted its bound and
					// then got a forced burst every iteration -- the K514 ring's
					// s84 stops straddling the edge. The newest raster edge is a
					// beam clock good to a cycle or two (CC64Memory::irqEdgeClock),
					// cross-checked here against the physical line just read.
					// With it: the room before the next compare line is known in
					// cycles, less a 12-cycle margin for the handler's start,
					// shrunk by a badline's steal when the burst would start
					// inside one, and converted at 1.5 cycles a byte.
					u32 sinceEdge = 0, edgeLine = 0;
					bool clocked = false;
					if ( mem.irqEdgeClock( bus.hostCycles(), sinceEdge, edgeLine )
					     && edgeLine < lines )
					{
						const u32 linesSince = sinceEdge / perLine;
						if ( ( edgeLine + linesSince ) % lines == (u32)line )
						{
							clocked = true;
							// The edge is sampled about a cycle after cycle 0.
							const u32 cycleInLine = sinceEdge - linesSince * perLine + 1;
							u32 toEdge = 0;
							if ( toIRQ != 0 && toIRQ * perLine > cycleInLine )
								toEdge = toIRQ * perLine - cycleInLine;
							// A burst that starts on a badline before its release
							// at cycle 55 is held for the steal: no room until then.
							const bool badline = ( vicShadow[ 0x11 ] & 0x10 )
							                  && line >= 0x30 && line <= 0xF7
							                  && ( ( line & 7 ) == ( vicShadow[ 0x11 ] & 7 ) );
							if ( badline && cycleInLine < 55 )
								toEdge = 0;
							const u32 margin = 12;
							const u32 room = toEdge > margin
							               ? ( ( toEdge - margin ) * 2 ) / 3 : 0;
							if ( room < 4 )
							{
								yieldNow = true;
								clockedYield = true;
							}
							else if ( chunk > room )
							{
								chunk = room;
								if ( yieldDetail ) yieldDetail[ 2 ]++;
							}
						}
					}
					if ( !clocked )
					{
						if ( toIRQ <= 1 )
							yieldNow = true;
						else
						{
							const u32 room = ( toIRQ - 1 ) * SCPU_MIRROR_BYTES_PER_LINE;
							if ( chunk > room )
							{
								chunk = room;
								if ( yieldDetail ) yieldDetail[ 2 ]++;
							}
						}
					}
				}
			}
			if ( yieldNow )
			{
				if ( clockedYield )
				{
					yields++;
					if ( yieldDetail ) yieldDetail[ 1 ]++;
					break;
				}
				if ( yieldRun < SCPU_MIRROR_IRQ_YIELD_LIMIT )
				{
					yieldRun++;
					yields++;
					if ( yieldDetail ) yieldDetail[ asserted ? 0 : 1 ]++;
					break;
				}
				// The bound expired: progress regardless, but a short burst --
				// a quarter of a line, about 11 cycles -- and then the
				// opportunity ENDS (K515). Through K514 this fell through to the
				// next iteration with the bound still expired, so the "short"
				// burst repeated until the ration was spent: 64 bytes and more
				// across a compare the rule had just judged imminent. The bound
				// stays expired until an iteration finds no reason to yield, so
				// a compare that is ALWAYS a line away (a torn raster, a stuck
				// program) still drains at one short burst per opportunity.
				chunk = SCPU_MIRROR_BYTES_PER_LINE / 4;
				if ( chunk > chunk0 ) chunk = chunk0;
				forcedBurst = true;
			}
			else
				yieldRun = 0;
		}

		const u32 before = buffer.pending();
		if ( displayPriority )
		{
			// A smooth character scroller rewrites the matrix at every
			// eight-pixel boundary. Deliver those bytes first, but still in
			// the same short installments: while the beam is outside the
			// picture a partially updated matrix is invisible, and completing
			// it before general traffic prevents an old/new one-character
			// composite from appearing on the next frame. Inside the picture
			// (K511) the range is the active rows ahead of the beam.
			buffer.flushRangeUpTo( priorityBase, priorityLen, chunk,
			                       stageMapRefresh );
		}
		else
		{
			// Inside the picture, skip both active sprite shapes and the active
			// screen matrix while continuing past them to cold traffic. Outside
			// it, any leftover installment is ordinary FIFO delivery.
			buffer.setGraphicsRange( gfxLen, gfxRows );
			buffer.flushUpToPolicy( chunk, inDisplay,
			                        inDisplay ? screenBase : 0xFFFFFFFF,
			                        inDisplay ? gfxBase : 0xFFFFFFFF,
			                        stageMapRefresh, aheadRow );
		}
		const u32 after = buffer.pending();

		// A detached or failing sink must not turn this loop into a spin.
		if ( after >= before )
			break;

		const u32 sent = before - after;
		if ( stopLeft != 0xFFFFFFFFu )								// K564
			stopLeft = stopLeft > sent ? stopLeft - sent : 0;
		if ( backBurst )
			const_cast<CC64Memory &>( mem ).m_BackPriorityBytes += sent;
		if ( displayPriority )
			screenLeft = ( screenLeft > sent ) ? ( screenLeft - sent ) : 0;
		else
		{
			transferLeft = ( transferLeft > sent ) ? ( transferLeft - sent ) : 0;
			if ( inDisplay )
				displayLeft = ( displayLeft > sent ) ? ( displayLeft - sent ) : 0;
		}
		if ( forcedBurst )
			break;
	}
}

// K561 (CODEX review of K560): the interrupt guard of flushMirrorsRasterAware,
// for the posted-colour drain. K560 applied only the helper's two pre-query
// turbo tests, which left a colour-only drain (empty write buffer) blind to a
// takeable interrupt from any source other than a turbo raster chain and to an
// imminent raster compare. This is that helper's whole decision -- the raster
// class, the pre-query tests, the asserted-line rule, the cycle-clocked and
// line-granular imminent-compare sizing, the bounded yield and the one forced
// short burst -- copied rule for rule so the helper itself stays untouched.
// Returns the cells this installment may write; 0 ends the opportunity.
// `last` is set when the installment is the forced burst (then out).
static u32 colourDrainAllowance( CC64Memory &mem, IC64Bus &bus,
                                 const C64Signals &sig, const u8 *vicShadow,
                                 u32 want, u32 displayChunk, bool yieldToIRQ,
                                 bool irqTakeable, u32 &yieldRun, u64 &yields,
                                 u64 *yieldDetail, bool &last )
{
	last = false;
	const u32 perLine = c64CyclesPerLine( sig.video );
	const u32 lines   = c64RasterLines( sig.video );
	if ( yieldToIRQ && mem.turboRasterChain() )
	{
		if ( mem.turboHandlerWindow( bus.hostCycles() ) )
		{
			yields++;
			if ( yieldDetail ) yieldDetail[ 1 ]++;
			return 0;
		}
		if ( irqTakeable && yieldRun < SCPU_MIRROR_IRQ_YIELD_LIMIT
		     && bus.irqAsserted() )
		{
			yieldRun++;
			yields++;
			if ( yieldDetail ) yieldDetail[ 0 ]++;
			return 0;
		}
	}
	const u16 line = bus.rasterLine();
	u32 cap;
	if ( c64RasterIsSafeForBulkTransfer( sig.video, line ) )
		cap = 64;
	else if ( line < lines && !c64LineInSpriteFetchSpan( vicShadow, line ) )
		cap = displayChunk;
	else
		return 0;		// torn raster or a sprite fetch span: never a transfer
	const u32 chunk0 = want < cap ? want : cap;
	if ( chunk0 == 0 ) return 0;
	u32 chunk = chunk0;
	if ( !yieldToIRQ ) return chunk;

	const bool asserted = irqTakeable && bus.irqAsserted();
	bool yieldNow = asserted;
	bool clockedYield = false;
	if ( !yieldNow && ( vicShadow[ 0x1A ] & 0x01 ) && line < lines )
	{
		const u32 compare = (u32)vicShadow[ 0x12 ]
		                  | ( ( vicShadow[ 0x11 ] & 0x80 ) ? 0x100u : 0u );
		if ( compare < lines )
		{
			const u32 toIRQ = ( compare + lines - line ) % lines;
			u32 sinceEdge = 0, edgeLine = 0;
			bool clocked = false;
			if ( mem.irqEdgeClock( bus.hostCycles(), sinceEdge, edgeLine )
			     && edgeLine < lines )
			{
				const u32 linesSince = sinceEdge / perLine;
				if ( ( edgeLine + linesSince ) % lines == (u32)line )
				{
					clocked = true;
					const u32 cycleInLine = sinceEdge - linesSince * perLine + 1;
					u32 toEdge = 0;
					if ( toIRQ != 0 && toIRQ * perLine > cycleInLine )
						toEdge = toIRQ * perLine - cycleInLine;
					const bool badline = ( vicShadow[ 0x11 ] & 0x10 )
					                  && line >= 0x30 && line <= 0xF7
					                  && ( ( line & 7 ) == ( vicShadow[ 0x11 ] & 7 ) );
					if ( badline && cycleInLine < 55 )
						toEdge = 0;
					const u32 margin = 12;
					const u32 room = toEdge > margin
					               ? ( ( toEdge - margin ) * 2 ) / 3 : 0;
					if ( room < 4 )
					{
						yieldNow = true;
						clockedYield = true;
					}
					else if ( chunk > room )
					{
						chunk = room;
						if ( yieldDetail ) yieldDetail[ 2 ]++;
					}
				}
			}
			if ( !clocked )
			{
				if ( toIRQ <= 1 )
					yieldNow = true;
				else
				{
					const u32 room = ( toIRQ - 1 ) * SCPU_MIRROR_BYTES_PER_LINE;
					if ( chunk > room )
					{
						chunk = room;
						if ( yieldDetail ) yieldDetail[ 2 ]++;
					}
				}
			}
		}
	}
	if ( yieldNow )
	{
		if ( clockedYield )
		{
			yields++;
			if ( yieldDetail ) yieldDetail[ 1 ]++;
			return 0;
		}
		if ( yieldRun < SCPU_MIRROR_IRQ_YIELD_LIMIT )
		{
			yieldRun++;
			yields++;
			if ( yieldDetail ) yieldDetail[ asserted ? 0 : 1 ]++;
			return 0;
		}
		chunk = SCPU_MIRROR_BYTES_PER_LINE / 4;
		if ( chunk > chunk0 ) chunk = chunk0;
		last = true;
	}
	else
		yieldRun = 0;
	return chunk;
}

u64 CSuperCPU::runFrame()
{
	if ( !m_CPU || !m_Bus )
		return 0;
	m_FramesRun++;
	m_Memory.noteFrameForFlips();		// K522

	// One frame of C64 time, scaled by the accelerator's current speed: in
	// turbo we execute twenty times as many instructions per frame as the host
	// CPU would have.
	const C64Signals &sig = m_Bus->signals();
	const u64 c64CyclesPerFrame =
		(u64)c64CyclesPerLine( sig.video ) * (u64)c64RasterLines( sig.video );

	// Account in 20MHz ticks: a turbo CPU cycle consumes one, while a 1MHz
	// cycle consumes twenty. A speed-register write breaks run() after its
	// current instruction, allowing the remainder to be recalculated instead
	// of finishing a turbo-sized frame budget at 1MHz.
	const u64 frameTicks = c64CyclesPerFrame * ( SCPU_TURBO_HZ / SCPU_NORMAL_HZ );
	// The previous call may have run ahead to meet the physical VIC's border.
	// Repay that work before granting this frame any new CPU time. Without this
	// accounting the amount of extra execution depended on the sampled raster,
	// making games randomly speed up and slow down as the two frame phases
	// drifted past one another.
	const u64 repaid = m_FrameTickDebt < frameTicks
	                 ? m_FrameTickDebt : frameTicks;
	u64 ticksUsed = repaid;
	m_FrameTickDebt -= repaid;
	u64 executed = 0;
	// One deferral decision per guest run. Every background operation before
	// the next run must share it, including work after the frame budget ends.
	// Rechecking the limit per helper would exhaust it without executing any
	// guest instructions and admit traffic into the very window we protected.
	auto deferRasterWork = [this]() -> bool
	{
		const bool defer = m_Memory.mirrorDeferWindowOpen()	// K507: also right after an /IRQ
		                && m_RasterDeferRun < SCPU_RASTER_DEFER_LIMIT;
		if ( defer )
		{
			++m_RasterDeferRun;
			++m_RasterDeferred;
		}
		else
			m_RasterDeferRun = 0;
		return defer;
	};
	bool rasterCritical = m_Memory.mirrorDeferWindowOpen();
	// K524: keep the beam reference alive when nothing else is reading the
	// raster (an idle mirror): one read every couple of frames, turbo with
	// the raster interrupt enabled only, never inside a deferral window.
	if ( !rasterCritical && m_Memory.turboRasterChain()
	     && m_Memory.beamRefStale( m_Bus->hostCycles() ) )
	{
		const u16 beamLine = m_Bus->rasterLine();
		m_Memory.noteBeamSample( beamLine, m_Bus->hostCycles() );
	}
	updateIECEpochDiagnostic();
	// Measurement-only K442 observer. It remains completely passive until
	// Mario's own phase byte proves gameplay, then takes three bounded, guarded
	// hidden-window physical-vs-shadow comparisons before this frame's drain or
	// background sweep can alter the evidence.
	if ( !rasterCritical )
		tryVSPMatrixDiagnostic( *this, sig );

	// The frame is run in slices rather than one call, for two reasons. A
	// speed change breaks run() so the remainder can be re-budgeted at the new
	// rate. And the mirror buffer gets a flush OPPORTUNITY between slices: when
	// the machine falls behind real time, frame boundaries drift out of phase
	// with the real raster, and a flush attempted only at the boundary lands in
	// the safe border window by luck -- roughly a third of the time. Screen
	// writes then reach the C64 in visible ~quarter-second bursts. Frequent,
	// short opportunities also matter on real hardware: a 1024-byte drain
	// stalls the emulated CPU for about 1ms while the physical raster continues,
	// followed by a catch-up sprint. That stop/go cadence jerks scrolling and
	// can make a raster split restore its display mode late. Spread the same
	// historical eight-drain allowance over 128 points instead: the default
	// 1024 setting becomes 64 bytes (~64us) per opportunity and still delivers
	// roughly 8KB/frame.
	static const u32 frameSlices = 128;
	const u64 sliceTicks = frameTicks / frameSlices;
	const u32 displayPerOpportunity = ( m_MirrorDisplayBudget + 15 ) / 16;
	// Border-only mode still needs a finite installment. Unlimited border
	// drains merely move the same millisecond pause outside the picture while
	// raster-timed CPU code remains stopped.
	const u32 transferPerOpportunity = displayPerOpportunity
	                                 ? displayPerOpportunity : 64;
	// K544: see CC64Memory::takeTurboRasterReads. Sampled once after every
	// guest run; the flush sites below clamp their budgets through capped().
	bool pollCap = false;
	auto notePoll = [&]()
	{
		const u32 reads = m_Memory.takeTurboRasterReads();
		// K549: the cap is for a program that POLLS the raster. Super Mario
		// Bros 64's interrupt handlers read $D011/$D012 two to seven times in a
		// run and are not polling, yet the two-read rule capped their HUD redraw
		// to 20 bytes an opportunity with ~200 queued and a handful of border
		// opportunities left. Metal Dust's poll loop makes 32 or more a run
		// (host histogram). So a run of eight or more marks the program a
		// poller for the next four frames, and only a poller is capped -- by
		// the original two-read rule, because simply raising the threshold put
		// one Metal Dust split a line late in 3430 frames.
		if ( reads >= 8 ) m_PollHeavyUntil = m_FramesRun + 4;
		pollCap = m_MirrorPollCap != 0 && reads >= 2 && m_FramesRun < m_PollHeavyUntil;
		if ( pollCap ) m_PollCapOpportunities++;
	};
	auto capped = [&]( u32 bytes ) -> u32
	{ return ( pollCap && bytes > m_MirrorPollCap ) ? m_MirrorPollCap : bytes; };
	while ( ticksUsed < frameTicks )
	{
		const u32 scrubBitmapBase = m_Memory.activeBitmapBase();
		updateDisplayScrubPhase( scrubBitmapBase < 0x10000 );
		const u32 selectedClockHz = currentClockHz();
		if ( m_Registers.consumeSpeedChanged() )
			m_Memory.setPacing( m_Bus->hostCyclesPerSec(), selectedClockHz );

		const u32 clockHz = m_Memory.iecThrottleActive()
		                  ? SCPU_NORMAL_HZ : selectedClockHz;
		const u32 ticksPerCycle = SCPU_TURBO_HZ / clockHz;
		const u64 ticksLeft = frameTicks - ticksUsed;
		u64 budget = ( ticksLeft + ticksPerCycle - 1 ) / ticksPerCycle;

		const u64 sliceBudget = ( sliceTicks + ticksPerCycle - 1 ) / ticksPerCycle;
		if ( budget > sliceBudget ) budget = sliceBudget;

		m_Memory.noteGuestResumed();
		const u64 ran = m_CPU->run( budget );
		const u64 irqYieldsBefore = m_IRQYields;	// K560, see the colour drain
		u32 stopLeft = 0xFFFFFFFFu;				// K564, set once pollCap is known
		m_Memory.noteGuestStopped();
		notePoll();
		if ( pollCap ) stopLeft = m_MirrorPollCap;
		executed += ran;
		ticksUsed += ran * ticksPerCycle;
		// The first serial edge requests a run break, so this observes the
		// quiet->active edge before later loader writes. Expiry is observed here
		// before the first newly-eligible mirror drain below.
		updateIECEpochDiagnostic();
		const bool stageMapRefresh = mayStageDeferredMapRefresh(
			m_WriteBuffer, m_Memory, *m_Bus );
		if ( stageMapRefresh && m_WriteBuffer.hasDeferredMapRefresh() )
			m_Memory.noteGuestStopCause( SCPU_GUEST_STOP_MAPREFRESH );

		// Opportunistic flush: one raster read. Cold traffic may use its small
		// display ration; the active screen matrix and hot sprite shapes wait
		// for the hidden window.
		//
		// And NEVER while the serial bus is active. A flush stalls the
		// emulated CPU for up to several hundred microseconds, and the slow
		// serial protocol assigns MEANING to pauses: a talker holding its
		// ready state longer than 200us is signalling EOI. A flush landing
		// between a host's ready and its first bit made the drive see EOI on
		// ordinary bytes, desyncing the transfer -- the drive then sat holding
		// CLK for an acknowledgment phase the host never entered, which is
		// precisely the $DD00=$87 deadlock captured on hardware. Mirroring can
		// always wait 100ms; the serial bus cannot.
		// AND NEVER INSIDE A CYCLE-COUNTED RASTER WINDOW, for the same class of
		// reason as the serial guard above: this helper's own raster queries are
		// physical bus reads and its installments stall the emulated CPU for up
		// to several hundred microseconds, and raster code assigns MEANING to
		// the cycle count between its $D012 read and its VIC write. The physical
		// raster keeps advancing throughout such a pause.
		//
		// The deferral is BOUNDED so a $D012-polling program cannot postpone
		// mirroring for ever: after SCPU_RASTER_DEFER_LIMIT consecutive
		// opportunities the flush proceeds regardless. Mirroring can always
		// wait 100ms, as the serial note above says; it cannot wait for ever.
		rasterCritical = deferRasterWork();
		if ( !m_MirrorHalted && !m_Memory.iecBusActive() && !rasterCritical
		     && !m_WriteBuffer.empty() && ticksUsed < frameTicks )
		{
			// One tag for the whole helper: its raster queries and its physical
			// installments are the same stop, and splitting them would need the
			// memory layer plumbed through a function that takes an IC64Bus.
			m_Memory.noteGuestStopCause( SCPU_GUEST_STOP_FLUSH );
			flushMirrorsRasterAware( m_WriteBuffer, *m_Bus, sig,
			                         capped( displayPerOpportunity ),
			                         capped( transferPerOpportunity ),
			                         capped( SCPU_MIRROR_SCREEN_BYTES_PER_OPPORTUNITY ),
			                         m_Memory.m_VICRegShadow,
			                         m_Memory.activeScreenBase(),
			                         m_Memory.activeBitmapBase(),
			                         stageMapRefresh,
			                         m_MirrorDisplayChunk,
			                         m_MirrorIRQYield, m_CPU->irqEnabled(),
			                         capped( ( m_MirrorDeepBorder
			                           && currentClockHz() == SCPU_TURBO_HZ
			                           && !m_Memory.iecThrottleActive() )
			                           ? SCPU_MIRROR_DEEP_BORDER_BYTES_PER_OPPORTUNITY
			                           : transferPerOpportunity ),
			                         m_IRQYieldRun, m_IRQYields, m_IRQYieldDetail,
			                         m_MirrorActiveAhead, m_Memory, stopLeft );
		}
		// K558 COLOUR_POST: colour cells posted in turbo go out at the same
		// opportunities and under the same gates as mirrored RAM. Not tied to
		// the write buffer being non-empty: a colour-only effect owes nothing
		// else.
		// K560 (CODEX review of K558): and under the mirror's interrupt rule.
		// The first form ran straight after flushMirrorsRasterAware had
		// yielded to an asserted /IRQ and still wrote 64 cells before the
		// guest ran another instruction. If the mirror yielded at this
		// opportunity the colour drain does not start; otherwise every
		// installment of at most 16 cells asks colourDrainAllowance (K561:
		// the helper's whole guard, not just its turbo pre-tests), with its
		// own bounded run so a held line cannot stop delivery for ever.
		if ( !m_MirrorHalted && !m_Memory.iecBusActive() && !rasterCritical
		     && m_Memory.postedColourPending()
		     && m_IRQYields == irqYieldsBefore )
		{
			m_Memory.noteGuestStopCause( SCPU_GUEST_STOP_FLUSH );
			// K564: ONE allowance query per installment of up to 64 cells.
			// K561 asked every 16, and the query reads the raster line --
			// three physical bus reads -- so PLASMA lost 3% (282 -> 274 FPS
			// on the card). The allowance already ends the installment before
			// an imminent compare. Drawn from the stop's shared allowance.
			u32 left = capped( transferPerOpportunity );
			if ( left > stopLeft ) left = stopLeft;
			while ( left && m_Memory.postedColourPending() )
			{
				bool last = false;
				const u32 n = colourDrainAllowance(
					m_Memory, *m_Bus, sig, m_Memory.m_VICRegShadow,
					left, m_MirrorDisplayChunk,
					m_MirrorIRQYield, m_CPU->irqEnabled(),
					m_ColourYieldRun, m_IRQYields, m_IRQYieldDetail, last );
				if ( n == 0 ) break;
				const u32 sent = m_Memory.drainPostedColour( n );
				left -= n;
				if ( stopLeft != 0xFFFFFFFFu )
					stopLeft = stopLeft > sent ? stopLeft - sent : 0;
				if ( last ) break;
			}
		}

		// Physical-C64 display DRAM can acquire sparse stored single-bit errors
		// while the VIC is actively fetching. Repair the measured vulnerable
		// address class from authoritative shadow, but only after ordinary dirty
		// traffic has drained and only in the hidden raster window. One 32-byte
		// chunk per scheduler opportunity keeps the measured worst pause below
		// 60us. A timed trial alternates repair off/on, making the visual result
		// self-controlled without adding physical reads on machines whose bus has
		// no calibrated stable read window.
		if ( m_DisplayScrubEnabled && !m_MirrorHalted && !rasterCritical
		     && sig.machine == MACHINE_C64
		     && scrubBitmapBase < 0x10000
		     && ( m_Memory.m_VICRegShadow[ 0x11 ] & 0x10 )
		     && !m_Memory.iecBusActive() && m_WriteBuffer.empty()
		     && ticksUsed < frameTicks
		     && !m_Memory.turboHandlerWindow( m_Bus->hostCycles() ) )	// K520
		{
			m_Memory.noteGuestStopCause( SCPU_GUEST_STOP_RASTER );
			const u16 scrubLine = m_Bus->rasterLine();
			if ( c64RasterIsSafeForBulkTransfer( sig.video, scrubLine ) )
			{
				m_Memory.noteGuestStopCause( SCPU_GUEST_STOP_SCRUB );
				m_WriteBuffer.resyncDisplayed(
					m_Memory.activeScreenBase(), scrubBitmapBase, 8192,
					32, m_DisplayScrubMasked, m_DisplayScrubPhaseOn, false );
			}
		}
		noteIECEpochDrainOpportunity();
	}

	// --- raster-scheduled mirroring ----------------------------------------
	// Land in the border ON PURPOSE, once per frame.
	//
	// Every drain above is opportunistic: sample the raster, and transfer only
	// if the beam happens to be outside the picture. The border is under a
	// quarter of the frame, so with nine samples about one frame in eleven
	// drains nothing at all -- and a frame that delivers nothing shows the
	// previous frame's objects. That is a flicker with no cure in the size of
	// the budget, because the problem is WHEN the budget is spent.
	//
	// Waiting for the border by polling was the old answer and it cost real
	// time (the CPU stopped dead for up to 800us a frame, which showed as
	// stutter). Instead, work out how far the beam is from the border and run
	// the emulated CPU for exactly that long. The wait becomes useful work, the
	// machine arrives at the border by construction, and the drain then has the
	// whole border window to itself.
	//
	// The cycles spent here belong to the next frame, which is precisely the
	// point: it re-phases the emulated frame against the real raster instead of
	// letting the two drift.
	if ( !m_MirrorHalted && !m_WriteBuffer.empty() && !m_Memory.iecBusActive()
	     && !rasterCritical )
	{
		m_Memory.noteGuestStopCause( SCPU_GUEST_STOP_BORDER
		                           | SCPU_GUEST_STOP_RASTER );
		const u16 line = m_Bus->rasterLine();
		const u32 lines = c64RasterLines( sig.video );

		if ( line < lines && !c64RasterIsSafeForBulkTransfer( sig.video, line ) )
		{
			const u32 linesToGo = ( c64DisplayLastLine( sig.video ) + 1 ) - line;
			const u64 approachTicks = (u64)linesToGo
			                        * (u64)c64CyclesPerLine( sig.video )
			                        * ( SCPU_TURBO_HZ / SCPU_NORMAL_HZ );

			const u32 clockHz = m_Memory.iecThrottleActive()
			                  ? SCPU_NORMAL_HZ : currentClockHz();
			const u32 ticksPerCycle = SCPU_TURBO_HZ / clockHz;
			// K545: THE APPROACH IS MEASURED IN C64 TIME, NOT IN CPU CYCLES.
			// approachTicks assumes every turbo cycle is a twentieth of a C64
			// cycle. An I/O access is a whole one, so a guest that spends the
			// approach polling a chip register covers about twice the distance:
			// Super Mario Bros 64 waits for its frame timer on $DD0D, and a run
			// that set off at line 113 for the border at 251 arrived at line 52
			// of the NEXT frame (host trace, 127362 cycles). The border was
			// skipped whole, so the HUD row the game rewrites at line 248 was
			// still queued when the beam drew it: one field with the HUD a
			// character out of place at a scroll step. Run in slice-sized
			// pieces and stop when the emulated C64 clock has covered the
			// distance. A piece that returns short is a speed change, which
			// ends the approach exactly as it ended the single run before.
			//
			// K548: AND IN REAL TIME, WHERE THE BUS HAS A CLOCK. On the card a
			// physical $DD0D read takes longer than the model charges, so the
			// emulated clock falls behind the beam through exactly this loop:
			// the K547 log shows approaches from lines 85/110/171 that had
			// covered only 1883-2582 emulated cycles when the VSP handler's
			// $D07A ended them at line 52 of the next frame -- every one of the
			// three remaining misses in 706 frames. The host clock is the beam.
			// Quarter-slice pieces keep the overshoot to a few lines there.
			const u64 approachC64 = (u64)linesToGo
			                      * (u64)c64CyclesPerLine( sig.video );
			const u64 approachFrom = m_Memory.emuNow();
			const u64 hostPerC64 = m_Bus->hostCyclesPerSec()
			                     ? m_Memory.hostPerC64Cycle() : 0;
			const u64 hostFrom = hostPerC64 ? m_Bus->hostCycles() : 0;
			const u64 hostSpan = approachC64 * hostPerC64;
			u64 pieceMax = ( sliceTicks / 4 + ticksPerCycle - 1 ) / ticksPerCycle;
			if ( pieceMax == 0 ) pieceMax = 1;
			u64 ran = 0;
			m_Memory.noteGuestResumed();
			for ( ;; )
			{
				const u64 covered = m_Memory.emuNow() - approachFrom;
				if ( covered >= approachC64 || ran * ticksPerCycle >= approachTicks )
					break;
				if ( hostPerC64 && m_Bus->hostCycles() - hostFrom >= hostSpan )
					break;
				u64 piece = ( ( approachC64 - covered )
				              * ( SCPU_TURBO_HZ / SCPU_NORMAL_HZ ) ) / ticksPerCycle;
				if ( piece > pieceMax ) piece = pieceMax;
				if ( piece == 0 ) piece = 1;
				const u64 did = m_CPU->run( piece );
				ran += did;
				if ( did < piece )
					break;
			}
			m_Memory.noteGuestStopped();
			notePoll();
			executed += ran;
			m_FrameTickDebt += ran * ticksPerCycle;
			updateIECEpochDiagnostic();
			// Approaching the border executes guest code and can start a new
			// raster-critical interval, just as an ordinary slice can.
			rasterCritical = deferRasterWork();
		}

		// K564: the end-of-frame stop's shared allowance (see stopLeft).
		u32 endLeft = pollCap ? m_MirrorPollCap : 0xFFFFFFFFu;
		// Re-check the serial bus: the approach run may have started one.
		if ( !m_MirrorHalted && !m_Memory.iecBusActive() && !rasterCritical )
		{
			const bool stageMapRefresh = mayStageDeferredMapRefresh(
				m_WriteBuffer, m_Memory, *m_Bus );
			m_Memory.noteGuestStopCause( SCPU_GUEST_STOP_FLUSH );
			flushMirrorsRasterAware( m_WriteBuffer, *m_Bus, sig,
			                         capped( displayPerOpportunity ),
			                         capped( transferPerOpportunity ),
			                         capped( SCPU_MIRROR_SCREEN_BYTES_PER_OPPORTUNITY ),
			                         m_Memory.m_VICRegShadow,
			                         m_Memory.activeScreenBase(),
			                         m_Memory.activeBitmapBase(),
			                         stageMapRefresh,
			                         m_MirrorDisplayChunk,
			                         m_MirrorIRQYield, m_CPU->irqEnabled(),
			                         capped( ( m_MirrorDeepBorder
			                           && currentClockHz() == SCPU_TURBO_HZ
			                           && !m_Memory.iecThrottleActive() )
			                           ? SCPU_MIRROR_DEEP_BORDER_BYTES_PER_OPPORTUNITY
			                           : transferPerOpportunity ),
			                         m_IRQYieldRun, m_IRQYields, m_IRQYieldDetail,
			                         m_MirrorActiveAhead, m_Memory, endLeft );

			// Spare border time goes to convergence: re-deliver a slice of
			// clean shadow so real DRAM provably approaches shadow no matter
			// what made them differ (boot-era policy skips, mode switches,
			// a glitched burst). Keep this to one normal installment too: the old
			// 512-byte sweep was an otherwise unexplained half-millisecond CPU
			// pause whenever the ordinary queue happened to empty.
			if ( m_WriteBuffer.empty()
			     && m_Bus->signals().machine != MACHINE_C128 )
			{
				// On a physical C128 the background sweep is not benign: once
				// the ordinary queue drains it adds otherwise unnecessary DRAM
				// writes. The K198 no-repair test left
				// the same static A-Z screen unchanged for ten minutes after
				// MIRROR_HALT stopped this traffic. Suppress only the sweep on a
				// C128; dirty writes still use the normal queue, while C64 sprite
				// relocation healing keeps its established behaviour.
				const u16 line = m_Bus->rasterLine();
				if ( c64RasterIsSafeForBulkTransfer( sig.video, line ) )
				{
					const u32 lines = c64RasterLines( sig.video );
					const u32 linesLeft = ( line > c64DisplayLastLine( sig.video ) )
					                    ? ( lines - line ) + c64DisplayFirstLine( sig.video )
					                    : c64DisplayFirstLine( sig.video ) - line;
					if ( linesLeft >= 12 )
					{
						// K564 (CODEX review of K563): the sweep ran straight
						// after the ordinary mirror had sized its last burst
						// to end before a raster compare, and spent another
						// 64 bytes across it -- the traced cause of the rare
						// Metal Dust split on line 244 in the host model
						// (18 ordinary bytes 241->242, then 64 sweep bytes
						// 242->243, compare 243). It now takes the same
						// interrupt/compare allowance, from the stop's shared
						// budget.
						u32 want = capped( transferPerOpportunity );
						if ( want > endLeft ) want = endLeft;
						bool last = false;
						const u32 n = want ? colourDrainAllowance(
							m_Memory, *m_Bus, sig, m_Memory.m_VICRegShadow,
							want, m_MirrorDisplayChunk,
							m_MirrorIRQYield, m_CPU->irqEnabled(),
							m_SweepYieldRun, m_IRQYields, m_IRQYieldDetail,
							last ) : 0;
						if ( n )
						{
							m_Memory.noteGuestStopCause( SCPU_GUEST_STOP_SWEEP );
							m_WriteBuffer.resyncSweep( n );
						}
					}
				}
			}
		}
	}
	noteIECEpochDrainOpportunity();

	// Pacing is no longer done here. It happens after every instruction in
	// CC64Memory::tick(), because frame granularity (~20ms) is far too coarse
	// for anything that measures time by counting cycles -- the KERNAL's IEC
	// routines bit-bang the serial lines to microsecond tolerances.

	// One coarse clock/raster pairing per frame gives non-IRQ programs a
	// reference without perturbing VIDEO_MODE 0. Precise anchors taken inside
	// raster handlers outrank this sample for roughly a frame.
	if ( m_Memory.vicLogEnabled() && !m_Memory.iecBusActive() && !rasterCritical )
	{
		const u16 line = m_Bus->rasterLine();
		if ( line != 0xFFFF ) m_Memory.noteRasterCoarse( line );
	}

	// The stop opened by the last run() above is still open, and the frame hook
	// runs inside it: scpuCheckButton()'s own note records that one logger write
	// costs MILLISECONDS, which is the right order of magnitude for the K478
	// displacement even though this card's config leaves every per-second print
	// off. Tagging here rather than in boot.cpp keeps the attribution in the
	// host-built unit and needs no frame-hook change.
	m_Memory.noteGuestStopCause( SCPU_GUEST_STOP_FRAMEEND );

	// The hypothesis-free backstop for the interrupt-control ring's latch. The
	// precise latch is the first impossible raster compare, which is the
	// measured signature of the Mario hang and nothing else; this one knows
	// only that forward progress stopped. Once per frame, one compare against
	// a counter the detector already maintains -- and it is here rather than in
	// rollProgressEpoch because this unit has both complete types.
	m_Memory.noteProgressSuspects( m_Core65816.m_ProgSuspects );

	return executed;
}

void CSuperCPU::run()
{
	m_Running = true;
	while ( m_Running )
	{
		runFrame();

		if ( m_FrameHook && m_FrameHook( m_FrameHookCtx ) )
			m_Running = false;
	}
}
