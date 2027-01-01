// Run a SuperCPU program on the host: boot the CMD ROM through CSuperCPU on
// CHostBus, inject a .prg the way LOAD would leave it, type RUN, and report
// where the 65816 goes -- per-frame PC with the nearest 64tass label, the
// accelerator register state, and the text screen. Built for the Super Galaxy
// Rescue 64 "will not run" report, generic enough for the next one.
//
//   gamerun <prg> [--lbl file.lbl] [--frames N] [--rom scpu.bin] [--trace]
//
// Build (repo root, after make build-tests):
//   g++ -O2 -std=c++14 -fno-rtti -fno-exceptions -DSCPU_HOST_BUILD -I. \
//       -o build/host/gamerun Tools/host_game/gamerun.cpp \
//       build/host/Source/CPU/M6502/*.o build/host/Source/CPU/W65C816/*.o \
//       build/host/Source/C64/*.o build/host/Source/SuperCPU/*.o \
//       build/host/Source/Bus/Host/*.o build/host/Source/Video/*.o \
//       build/host/Source/REU/*.o
#include "Source/Video/vic_renderer.h"
#include "Source/SuperCPU/supercpu.h"
#include "Source/CPU/W65C816/w65c816.h"
#include "Source/Bus/Host/host_bus.h"
#include <cstdio>
#include <ctime>
#include <cstring>
#include <cstdlib>
#include <vector>
#include <string>
#include <algorithm>
#include <map>

struct Label { u32 addr; std::string name; };
static std::vector<Label> g_Labels;

static void loadLabels( const char *path )
{
	FILE *f = fopen( path, "r" );
	if ( !f ) { fprintf( stderr, "no label file %s\n", path ); return; }
	char line[ 256 ];
	while ( fgets( line, sizeof line, f ) )
	{
		char name[ 128 ]; unsigned addr;
		if ( sscanf( line, "%127s = $%x", name, &addr ) == 2 )
			g_Labels.push_back( { addr, name } );
	}
	fclose( f );
	std::sort( g_Labels.begin(), g_Labels.end(),
	           []( const Label &a, const Label &b ) { return a.addr < b.addr; } );
}

static std::string nearest( u32 pc )
{
	// Labels for bank-0 code are 16-bit; a PC in a higher bank is reported raw.
	const Label *best = 0;
	for ( const Label &l : g_Labels )
		if ( l.addr <= pc && ( !best || l.addr > best->addr ) && pc - l.addr < 0x400 )
			best = &l;
	char buf[ 160 ];
	if ( !best ) { snprintf( buf, sizeof buf, "$%06X", pc ); return buf; }
	snprintf( buf, sizeof buf, "%s+%u ($%06X)", best->name.c_str(), pc - best->addr, pc );
	return buf;
}

static bool loadFile( const char *p, u8 *dst, u32 n )
{
	FILE *f = fopen( p, "rb" ); if ( !f ) return false;
	size_t g = fread( dst, 1, n, f ); fclose( f ); return g == n;
}

static char toAscii( u8 c )
{
	c &= 0x7F;
	if ( c == 0x20 || c == 0 ) return ' ';
	if ( c >= 0x01 && c <= 0x1A ) return (char)( 'A' + c - 1 );
	if ( c >= 0x30 && c <= 0x39 ) return (char)( '0' + c - 0x30 );
	if ( c == 0x2E ) return '.'; if ( c == 0x2C ) return ',';
	if ( c == 0x22 ) return '"'; if ( c == 0x24 ) return '$';
	if ( c == 0x2A ) return '*'; if ( c == 0x28 ) return '(';
	if ( c == 0x29 ) return ')'; if ( c == 0x3A ) return ':';
	if ( c == 0x3F ) return '?'; if ( c == 0x2D ) return '-';
	return '.';
}

static void dumpScreen( const u8 *ram )
{
	for ( u32 row = 0; row < 25; row++ )
	{
		char line[ 41 ]; bool blank = true;
		for ( u32 col = 0; col < 40; col++ )
		{
			line[ col ] = toAscii( ram[ 0x0400 + row * 40 + col ] );
			if ( line[ col ] != ' ' ) blank = false;
		}
		line[ 40 ] = 0;
		if ( !blank ) printf( "  |%s|\n", line );
	}
}

static bool screenHas( const u8 *ram, const char *needle )
{
	char screen[ 1001 ];
	for ( u32 i = 0; i < 1000; i++ ) screen[ i ] = toAscii( ram[ 0x0400 + i ] );
	screen[ 1000 ] = 0;
	return strstr( screen, needle ) != 0;
}

// The CMD splash and the KERNAL only need the raster clock the bus already
// has. CIA1 gets just enough for the KERNAL's IRQ mask writes to be harmless.
static CWriteBuffer *g_WB = 0;
static CW65C816 *g_CPU = 0;
static CC64Memory *g_Mem = 0;
static unsigned g_D011Line[ 2 ][ 320 ];
static unsigned g_D011Cyc[ 128 ];	// K562: cycle-in-line of text-mode $D011 writes
static CSuperCPU *g_SCPU;
class CGameBus;
static CGameBus *g_Bus = 0;

class CGameBus : public CHostBus
{
public:
	u8 cia1Mask = 0;
	bool joyAlways = false;
	u8 joy = 0xFF;				// port 2 lines, active low: up 1, down 2, left 4, right 8, fire 16
	u32 flips = 0;				// $D018 writes seen
	u32 pendingAtFlipMax = 0;	// undelivered mirror bytes when the program flipped
	u64 pendingAtFlipSum = 0;
	// Render cadence: Galaxy Rescue's irqtop writes showd18 ($70/$F8), which
	// alternates once per RENDERED frame; $76 is the HUD split. Cycles between
	// alternations is the game's own frame cost at a true 20 MHz.
	u8 lastShow = 0;
	u32 renders = 0;
	u64 renderCycleAt = 0, renderCycleSum = 0, renderCycleMax = 0;
	u32 renderGapHist[ 8 ] = { 0 };		// cycles between renders / 100000, capped at 7
	// Where the mirror traffic lands, by 4 KB region of bank 0.
	u64 regionBytes[ 16 ] = { 0 };
	// THE STOP-COST MODEL. On the card every mirrored byte stops the guest for
	// ~1.54us (K509: 2161 host cycles a byte at 1.4 GHz) while the real beam
	// keeps moving. The host bus has no such cost, so --stopcost T adds T/10
	// C64 cycles per burst byte (plus 3 per burst for the raster read) to the
	// raster clock. The beam then jumps forward during a drain exactly as the
	// guest experiences it, and a raster IRQ that fell inside the drain is
	// served late -- which is what the gradient histogram below measures.
	u32 stopTenths = 0;
	u64 stopCycles = 0;
	u32 bursts = 0;
	// Sky gradient placement: each $D021 write of the IRQ chain lands on some
	// line; the line the program ASKED for is the $D012 compare still in force
	// (irqgrad writes $D021 before it writes the next $D012). late = lines
	// between the two. On a real SuperCPU it is 0 (the handler is ~2us in).
	u32 gradWrites = 0;
	u32 gradLate[ 8 ] = { 0 };
	// STALE ROWS SHOWN: at the HUD split ($D018=$76, line 211) the picture is
	// over; whatever the mirror still owes the active bitmap/matrix at that
	// moment was displayed stale this frame. Bytes, and frames with any.
	u32 staleFrames = 0, staleMax = 0, splitWrites = 0;
	u64 staleSum = 0;
	// Stale bytes by class: bitmap rows 0-19, bitmap rows 20-24, matrix rows
	// 0-19, matrix rows 20-24 (the HUD lives in the last two of A's area).
	u64 staleClass[ 4 ] = { 0, 0, 0, 0 };
	u32 flipOwedFrames = 0, flipOwedTraced = 0;
	u64 flipOwedSum = 0;
	// Writes INTO the displayed buffer's rows 0-19 while the beam is inside
	// the picture (lines 51-210): double buffering says there should be none.
	u64 activeWrites = 0, activeWritesTraced = 0;
	std::map<u32, u32> activeWritersByPC;
	// IRQ CHAIN SLIPS: a raster handler sets the next compare; if the beam is
	// already past it (and it was meant for later in this frame, i.e. above
	// the previous compare) the interrupt fires next frame and the chain has
	// slipped. Each slip costs the game a whole frame.
	u32 chainSlips = 0, compareWrites = 0;
	// Slip forensics: the last burst before a slip -- where the beam was when
	// it started, how long it was, and where the beam was when it ended.
	u16 lastBurstLine = 0, lastBurstEndLine = 0;
	u32 lastBurstCount = 0;
	bool slipTrace = false;
	u32 slipHist[ 8 ] = { 0 };		// slips by last-burst size / 8 (0-7 = 0..63)
	bool hudTrace = false;
	u32 hudTraced = 0;
	void writeBurst( const C64BusWrite *writes, u32 count ) override
	{
		if ( staleBase != 0xFFFFFFFF ) staleAdvance();
		if ( staleTrace && ( ( staleFrame + 1 == staleTrace && rasterLine() >= 240 ) || ( staleFrame == staleTrace && rasterLine() < 60 ) ) )
			printf( "  burst f%u line %u: %u bytes $%04X..$%04X, pending after %u\n", staleFrame, rasterLine(), count, writes[ 0 ].addr, writes[ count - 1 ].addr, g_WB ? g_WB->pending() : 0 );
		for ( u32 i = 0; i < count; i++ ) regionBytes[ writes[ i ].addr >> 12 ]++;
		if ( hudTrace && hudTraced < 60 )
		{
			u32 hud = 0, spaces = 0; u16 first = 0;
			for ( u32 i = 0; i < count; i++ )
				if ( writes[ i ].addr >= 0x5F20 && writes[ i ].addr < 0x5FE8 )
				{ if ( !hud ) first = writes[ i ].addr; hud++; if ( writes[ i ].value == 0x20 ) spaces++; }
			if ( hud )
			{
				hudTraced++;
				const u16 line = rasterLine();
				printf( "HUD burst: %u bytes (%u HUD, %u spaces, first $%04X) at line %u %s, D018=$%02X D011=$%02X, pending %u\n",
				        count, hud, spaces, first, line, c64RasterIsSafeForBulkTransfer( m_Signals.video, line ) ? "border" : "PICTURE",
				        m_Memory[ 0xD018 ], m_Memory[ 0xD011 ], g_WB ? g_WB->pending() : 0 );
			}
		}
		lastBurstLine = rasterLine();
		if ( stopTenths ) stopCycles += ( (u64)count * stopTenths + 5 ) / 10 + 3;
		lastBurstEndLine = rasterLine();
		lastBurstCount = count;
		bursts++;
		CHostBus::writeBurst( writes, count );
	}
	void noteGradientWrite()
	{
		const u16 line = rasterLine();
		const u16 target = (u16)( m_Memory[ 0xD012 ] | ( ( m_Memory[ 0xD011 ] & 0x80 ) ? 0x100 : 0 ) );
		int late = (int)line - (int)target;
		if ( late < 0 ) late += 312;
		if ( late > 7 ) late = 7;
		gradLate[ late ]++;
		gradWrites++;
	}
	// Minimal CIA2 timer A so programs that pace themselves by polling $DD0D
	// (Super Mario Bros 64's frame clock) run on the host bus.
	u16 c2Latch = 0xFFFF; u64 c2Start = 0; bool c2Run = false, c2OneShot = false; u16 c2Stopped = 0xFFFF; u8 c2ICR = 0;
	u64 c2Now() const { return g_Mem ? g_Mem->emuNow() + stopCycles : 0; }
	void c2Update()
	{
		if ( !c2Run ) return;
		const u64 now = c2Now(), per = (u64)c2Latch + 1;
		if ( now < c2Start + c2Stopped + 1 ) return;		// first underflow after count+1 cycles
		c2ICR |= 1;
		const u64 first = c2Start + c2Stopped + 1;
		if ( c2OneShot ) { c2Run = false; c2Stopped = c2Latch; return; }
		c2Start = first + ( ( now - first ) / per ) * per; c2Stopped = c2Latch;
	}
	u16 c2Count() { c2Update(); if ( !c2Run ) return c2Stopped; const u64 e = c2Now() - c2Start; return (u16)( e > c2Stopped ? 0 : c2Stopped - e ); }
	u8 read( u16 addr ) override
	{
		if ( addr >= 0xD000 && addr < 0xD400 && ( addr & 0x3F ) >= 0x2F ) return 0xFF;	// unused VIC registers: a C64 is not a C128
		if ( addr == 0xDD0D ) { c2Update(); const u8 v = c2ICR; c2ICR = 0; return v; }
		if ( addr == 0xDD04 ) return (u8)c2Count();
		if ( addr == 0xDD05 ) return (u8)( c2Count() >> 8 );
		if ( addr == 0xDC0D ) return 0x00;
		// Port A with its DDR at zero is the joystick read; with the DDR
		// driving columns it is the keyboard scan and nothing is pressed.
		if ( addr == 0xDC00 && ( joyAlways || m_Memory[ 0xDC02 ] == 0 ) ) return joy;
		return CHostBus::read( addr );
	}
	// --beamdump: what the VIC actually shows. Each text row's bitmap, matrix
	// and colour bytes are captured from bus DRAM when the beam reaches that
	// row (lazily, at the next bus write, which is the only thing that can
	// change DRAM), and the frame is rendered when the raster wraps.
	u32 beamFrom = 0xFFFFFFFF, beamTo = 0, beamStep = 1, beamFrame = 0;
	int beamRow = 0; u16 beamLastLine = 0;
	u8 beamRAM[ 65536 ]; u8 beamCol[ 1024 ];
	void beamCapture( int r )
	{
		memcpy( beamRAM + 0x4000 + r * 320, m_Memory + 0x4000 + r * 320, 320 );
		memcpy( beamRAM + 0x6000 + r * 40, m_Memory + 0x6000 + r * 40, 40 );
		memcpy( beamCol + r * 40, m_Memory + 0xD800 + r * 40, 40 );
	}
	void beamEmit()
	{
		static const u8 pal[ 16 ][ 3 ] = { {0,0,0},{255,255,255},{136,0,0},{170,255,238},{204,68,204},{0,204,85},{0,0,170},{238,238,119},
			{221,136,85},{102,68,0},{255,119,119},{51,51,51},{119,119,119},{170,255,102},{0,136,255},{187,187,187} };
		static u8 px[ VIC_RENDER_WIDTH * VIC_RENDER_HEIGHT ];
		static u8 zero[ 4096 ];
		VICRenderState st; memset( &st, 0, sizeof st );
		st.ram = beamRAM; st.charROM = zero; st.colourRAM = beamCol;
		st.bankBase = 0x4000; st.screenBase = 0x6000; st.charsetBase = 0x4000; st.bitmapBase = 0x4000;
		st.vic[ 0x11 ] = 0x3B; st.vic[ 0x16 ] = 0x18; st.vic[ 0x18 ] = 0x80;
		st.vic[ 0x20 ] = m_Memory[ 0xD020 ]; st.vic[ 0x21 ] = m_Memory[ 0xD021 ];
		CVICRenderer r; r.render( st, px, VIC_RENDER_WIDTH );
		char name[ 96 ]; snprintf( name, sizeof name, ".tmp/md-boot-artifact/beam/f%05u.ppm", beamFrame );
		FILE *f = fopen( name, "wb" ); if ( !f ) return;
		fprintf( f, "P6\n%d %d\n255\n", VIC_RENDER_WIDTH, VIC_RENDER_HEIGHT );
		for ( u32 i = 0; i < VIC_RENDER_WIDTH * VIC_RENDER_HEIGHT; i++ ) fwrite( pal[ px[ i ] & 15 ], 1, 3, f );
		fclose( f );
	}
	// --stalerows BASE FIRSTLINE: when the beam reaches each text row, count the
	// matrix bytes of that row whose bus DRAM copy differs from the CPU's RAM.
	u32 staleFrom = 0; u32 staleBase = 0xFFFFFFFF, staleFirst = 51, staleFrame = 0, staleEvents = 0;
	int staleRow = 0; u16 staleLastLine = 0;
	u32 staleTrace = getenv( "STALE_TRACE_FRAME" ) ? (u32)atoi( getenv( "STALE_TRACE_FRAME" ) ) : 0;
	u32 hudDbg = 0; u32 hudWriteLine[ 320 ] = { 0 }, hudLastFrame = 0xFFFFFFFF, hudMoveFrames = 0, hudLatePrinted = 0;
	u32 staleRowBytes[ 25 ] = { 0 }, staleRowFrames[ 25 ] = { 0 };
	void staleCheck( int r )
	{
		if ( staleFrame < staleFrom ) return;
		u32 n = 0;
		const u32 base = 0xC000 + ( (u32)( m_Memory[ 0xD018 ] >> 4 ) << 10 );	// bank 3, live matrix
		for ( u32 i = 0; i < 40; i++ )
			if ( m_Memory[ ( base + r * 40 + i ) & 0xFFFF ] != g_Mem->m_RAM[ ( base + r * 40 + i ) & 0xFFFF ] ) n++;
		if ( !n ) return;
		staleRowBytes[ r ] += n; staleRowFrames[ r ]++;
		if ( r == 0 && staleEvents++ < 40 )
			printf( "stale row0: frame %u, %u bytes differ at line %u, pending %u, D018=$%02X\n", staleFrame, n, rasterLine(), g_WB ? g_WB->pending() : 0, m_Memory[ 0xD018 ] );
	}
	void staleAdvance()
	{
		const u16 line = rasterLine();
		if ( line < staleLastLine ) { while ( staleRow < 25 ) staleCheck( staleRow++ ); staleRow = 0; staleFrame++; }
		staleLastLine = line;
		while ( staleRow < 25 && line >= staleFirst + 8 * (u32)staleRow ) staleCheck( staleRow++ );
	}
	void beamAdvance()
	{
		const u16 line = rasterLine();
		if ( line < beamLastLine )
		{
			while ( beamRow < 25 ) beamCapture( beamRow++ );
			if ( beamFrame >= beamFrom && beamFrame < beamTo && ( beamFrame - beamFrom ) % beamStep == 0 ) beamEmit();
			beamRow = 0; beamFrame++;
		}
		beamLastLine = line;
		while ( beamRow < 25 && line >= 51 + 8 * beamRow ) beamCapture( beamRow++ );
	}
	void write( u16 addr, u8 v ) override
	{
		if ( beamFrom != 0xFFFFFFFF ) beamAdvance();
		if ( staleBase != 0xFFFFFFFF ) staleAdvance();
		if ( addr == 0xDD04 ) { c2Update(); c2Latch = (u16)( ( c2Latch & 0xFF00 ) | v ); }
		if ( addr == 0xDD05 ) { c2Update(); c2Latch = (u16)( ( c2Latch & 0x00FF ) | ( v << 8 ) ); if ( !c2Run ) c2Stopped = c2Latch; }
		if ( addr == 0xDD0E )
		{
			c2Update();
			const u16 cur = c2Count();
			c2OneShot = ( v & 8 ) != 0;
			c2Stopped = ( v & 0x10 ) ? c2Latch : cur;
			c2Run = ( v & 1 ) != 0; c2Start = c2Now();
		}
		if ( addr == 0xDC0D )
		{
			if ( v & 0x80 ) cia1Mask |= ( v & 0x7F ); else cia1Mask &= (u8)~( v & 0x7F );
			m_Memory[ addr ] = v; return;
		}
		if ( addr == 0xD018 && g_WB && g_Mem && v == 0x76 && m_Memory[ 0xD018 ] != 0x76 )
		{
			// The memory layer has already switched its active map to the HUD's
			// ($4000/$5C00) before this physical write; the picture that just
			// ended was the PREVIOUS $D018's buffer.
			const u8 prev = m_Memory[ 0xD018 ];
			const u32 bm = ( prev & 0x08 ) ? 0x6000 : 0x4000, sc = ( prev == 0x70 ) ? 0x5C00 : 0x7C00;
			u32 owed = 0;
			if ( bm < 0x10000 )
			{
				owed += g_WB->pendingInRange( bm, 8000 );
				staleClass[ 0 ] += g_WB->pendingInRange( bm, 6400 );
				staleClass[ 1 ] += g_WB->pendingInRange( bm + 6400, 1600 );
			}
			if ( sc < 0x10000 )
			{
				owed += g_WB->pendingInRange( sc, 1000 );
				staleClass[ 2 ] += g_WB->pendingInRange( sc, 800 );
				staleClass[ 3 ] += g_WB->pendingInRange( sc + 800, 200 );
			}
			splitWrites++;
			if ( owed ) { staleFrames++; staleSum += owed; if ( owed > staleMax ) staleMax = owed; }
		}
		if ( addr == 0xD018 && g_WB && ( v == 0x70 || v == 0xF8 ) && v != m_Memory[ 0xD018 ] )
		{
			// Owed to the buffer that is about to be shown: the flush that drew
			// it was not fully delivered between flipreq and the flip.
			const u32 bm = ( v & 0x08 ) ? 0x6000 : 0x4000, sc = ( v == 0x70 ) ? 0x5C00 : 0x7C00;
			const u32 owedBm = g_WB->pendingInRange( bm, 6400 ), owedSc = g_WB->pendingInRange( sc, 800 );
			if ( owedBm + owedSc ) { flipOwedFrames++; flipOwedSum += owedBm + owedSc; }
			if ( slipTrace && owedBm + owedSc > 300 && flipOwedTraced++ < 15 )
				printf( "flip to $%02X at line %u: owed bitmap %u matrix %u, pending total %u\n",
				        v, rasterLine(), owedBm, owedSc, g_WB->pending() );
		}
		// Raster line at which the bus sees each $D011 value: a split that
		// lands on the wrong line shows up as a spread here.
		if ( addr == 0xD011 ) { g_D011Line[ ( v & 0x20 ) ? 0 : 1 ][ rasterLine() % 320 ]++; if ( !( v & 0x20 ) && g_SCPU ) g_D011Cyc[ ( ( g_SCPU->memory().emuNow() + stopCycles ) % c64CyclesPerLine( m_Signals.video ) ) & 127 ]++; if ( getenv( "D011_ODD" ) && !( v & 0x20 ) && rasterLine() == (u16)atoi( getenv( "D011_ODD" ) ) ) printf( "D011 text write at line %u in frame %llu\n", rasterLine(), (unsigned long long)g_SCPU->m_FramesRun ); }
		if ( addr == 0xD018 && slipTrace && splitWrites >= 400 && splitWrites < 406 )
			printf( "  D018 <- $%02X at line %u (pending %u, flipreq %u, back %u)\n", v, rasterLine(), g_WB ? g_WB->pending() : 0,
			        g_Mem ? g_Mem->m_RAM[ 0x08 ] : 0, g_Mem ? g_Mem->m_RAM[ 0x0A ] : 0 );
		if ( addr == 0xD018 && g_WB && v != m_Memory[ 0xD018 ] )
		{
			const u32 p = g_WB->pending();
			flips++; pendingAtFlipSum += p;
			if ( p > pendingAtFlipMax ) pendingAtFlipMax = p;
			if ( v != 0x76 && v != lastShow && g_CPU )
			{
				const u64 now = g_CPU->cycles();
				if ( lastShow )
				{
					const u64 gap = now - renderCycleAt;
					renderCycleSum += gap; renders++;
					if ( gap > renderCycleMax ) renderCycleMax = gap;
					u32 bin = (u32)( gap / 100000 ); if ( bin > 7 ) bin = 7;
					renderGapHist[ bin ]++;
				}
				lastShow = v; renderCycleAt = now;
			}
		}
		if ( addr < 0xD000 || addr >= 0xE000 ) regionBytes[ addr >> 12 ]++;
		if ( addr == 0xD021 ) noteGradientWrite();
		if ( addr == 0xD012 )
		{
			const u16 line = rasterLine();
			const u8 prev = m_Memory[ 0xD012 ];
			compareWrites++;
			// The VIC raises the interrupt on entering the compare line, so a
			// compare written on that very line is missed as well.
			if ( v > prev && v <= line )
			{
				chainSlips++;
				u32 bin = lastBurstCount / 8; if ( bin > 7 ) bin = 7;
				slipHist[ bin ]++;
				if ( slipTrace && chainSlips <= 40 )
					printf( "slip: beam %u, compare %u (prev %u); last burst %u bytes, beam %u->%u, pending %u\n",
					        line, v, prev, lastBurstCount, lastBurstLine, lastBurstEndLine, g_WB ? g_WB->pending() : 0 );
			}
		}
		CHostBus::write( addr, v );
	}
};

static void acceptTap( void *ctx, u16 addr )
{
	CGameBus *b = (CGameBus *)ctx;
	if ( !g_Mem || !g_CPU ) return;
	if ( b->staleTrace && ( ( b->staleFrame + 1 == b->staleTrace && b->rasterLine() >= 240 ) || ( b->staleFrame == b->staleTrace && b->rasterLine() < 60 ) ) )
	{ static u16 la = 0; static u32 run = 0; if ( addr != (u16)( la + 1 ) && addr != (u16)( la - 1 ) ) { printf( "  accept f%u line %u: $%04X pc $%04X pending %u\n", b->staleFrame, b->rasterLine(), addr, (unsigned)g_CPU->pc(), g_WB->pending() ); } la = addr; (void)run; }
	if ( b->staleBase != 0xFFFFFFFF && b->staleFrame >= b->staleFrom && ( ( addr >= 0xF000 && addr < 0xF050 ) || ( addr >= 0xF400 && addr < 0xF450 ) ) )
	{
		const u16 l = b->rasterLine();
		if ( l < 320 ) b->hudWriteLine[ l ]++;
		if ( b->hudDbg++ < 12 || ( b->hudDbg > 4000 && b->hudDbg < 4012 ) ) printf( "hud write $%04X line %u pc $%04X clockHz=%u throttle=%d poll=%d fine=%d c64=%llu\n", addr, l, (unsigned)g_CPU->pc(), g_SCPU->currentClockHz(), (int)g_Mem->iecThrottleActive(), (int)g_Mem->iecPollActive(), (int)g_Mem->fineTicksFlag(), (unsigned long long)g_Mem->emuNow() );
		if ( b->hudLastFrame != b->staleFrame ) { b->hudLastFrame = b->staleFrame; b->hudMoveFrames++; if ( l >= 30 && l < 240 && b->hudLatePrinted++ < 30 ) printf( "late HUD move: frame %u line %u pc $%04X\n", b->staleFrame, l, (unsigned)g_CPU->pc() ); }
	}
	const u8 d18 = b->m_Memory[ 0xD018 ];
	if ( d18 != 0x70 && d18 != 0xF8 ) return;
	const u16 line = b->rasterLine();
	if ( line < 51 || line > 210 ) return;
	const u32 bm = ( d18 & 0x08 ) ? 0x6000 : 0x4000, sc = ( d18 == 0x70 ) ? 0x5C00 : 0x7C00;
	const bool inBm = addr >= bm && addr < bm + 6400, inSc = addr >= sc && addr < sc + 800;
	if ( !inBm && !inSc ) return;
	b->activeWrites++;
	b->activeWritersByPC[ (u32)g_CPU->pc() ]++;
	if ( b->slipTrace && b->splitWrites >= 400 && b->splitWrites < 406 && b->activeWritesTraced++ < 12 )
		printf( "active write: $%04X (%s) at line %u, D018=$%02X, pc %s\n", addr, inBm ? "bitmap" : "matrix",
		        line, d18, nearest( (u32)g_CPU->pc() ).c_str() );
}

int main( int argc, char **argv )
{
	if ( argc < 2 )
	{
		fprintf( stderr, "usage: gamerun <prg> [--lbl f] [--frames N] [--rom f] [--trace]\n" );
		return 2;
	}
	const char *prgPath = argv[ 1 ];
	const char *lblPath = 0;
	const char *romPath = "ROMs/scpu-dos-2.04.bin";
	u32 frames = 1500;
	u32 pressFrame = 0xFFFFFFFF; u8 pressValue = 0xFF;	// --press01 F HH: $DC01 reads HH for frames F..F+5
	u32 benchFrames = 0;		// --bench N: time N frames after RUN, no analysis
	bool trace = false, fly = false, stats = false;
	u32 watchFrom = 0xFFFFFFFF, budget = 0xFFFFFFFF, renderFrom = 0xFFFFFFFF, stopTenths = 0;
	u32 beamFrom = 0xFFFFFFFF, beamTo = 0, beamStep = 1, pollCapArg = 0xFFFFFFFF;
	u32 staleBaseArg = 0xFFFFFFFF, staleFirstArg = 51, staleFromArg = 0; const char *joyScript = 0;	// --joyscript "F:HH,F:HH": port-2 value from frame F on
	u32 chunk = 0xFFFFFFFF; bool yield = true, ahead = true, slipTrace = false, deep = true, hudTrace = false, ntsc = false;
	for ( int i = 2; i < argc; i++ )
	{
		if ( !strcmp( argv[ i ], "--watch01" ) && i + 1 < argc ) { watchFrom = (u32)atoi( argv[ ++i ] ); continue; }
		if ( !strcmp( argv[ i ], "--fly" ) ) { fly = true; continue; }
		if ( !strcmp( argv[ i ], "--press01" ) && i + 2 < argc ) { pressFrame = (u32)atoi( argv[ ++i ] ); pressValue = (u8)strtoul( argv[ ++i ], 0, 16 ); continue; }
		if ( !strcmp( argv[ i ], "--bench" ) && i + 1 < argc ) { benchFrames = (u32)atoi( argv[ ++i ] ); continue; }
		if ( !strcmp( argv[ i ], "--budget" ) && i + 1 < argc ) { budget = (u32)atoi( argv[ ++i ] ); continue; }
		if ( !strcmp( argv[ i ], "--stats" ) ) { stats = true; continue; }
		if ( !strcmp( argv[ i ], "--rendertime" ) && i + 1 < argc ) { renderFrom = (u32)atoi( argv[ ++i ] ); continue; }
		if ( !strcmp( argv[ i ], "--stopcost" ) && i + 1 < argc ) { stopTenths = (u32)atoi( argv[ ++i ] ); continue; }
		if ( !strcmp( argv[ i ], "--chunk" ) && i + 1 < argc ) { chunk = (u32)atoi( argv[ ++i ] ); continue; }
		if ( !strcmp( argv[ i ], "--noyield" ) ) { yield = false; continue; }
		if ( !strcmp( argv[ i ], "--sliptrace" ) ) { slipTrace = true; continue; }
		if ( !strcmp( argv[ i ], "--nodeep" ) ) { deep = false; continue; }
		if ( !strcmp( argv[ i ], "--stalerows" ) && i + 2 < argc ) { staleBaseArg = (u32)strtoul( argv[ ++i ], 0, 16 ); staleFirstArg = (u32)atoi( argv[ ++i ] ); if ( getenv( "STALE_FROM" ) ) staleFromArg = (u32)atoi( getenv( "STALE_FROM" ) ); continue; }
		if ( !strcmp( argv[ i ], "--joyscript" ) && i + 1 < argc ) { joyScript = argv[ ++i ]; continue; }
		if ( !strcmp( argv[ i ], "--hudtrace" ) ) { hudTrace = true; continue; }
		if ( !strcmp( argv[ i ], "--ntsc" ) ) { ntsc = true; continue; }
		if ( !strcmp( argv[ i ], "--noahead" ) ) { ahead = false; continue; }
		if ( !strcmp( argv[ i ], "--pollcap" ) && i + 1 < argc ) { pollCapArg = (u32)atoi( argv[ ++i ] ); continue; }
		if ( !strcmp( argv[ i ], "--beamdump" ) && i + 3 < argc ) { beamFrom = (u32)atoi( argv[ ++i ] ); beamTo = (u32)atoi( argv[ ++i ] ); beamStep = (u32)atoi( argv[ ++i ] ); continue; }
		if ( !strcmp( argv[ i ], "--lbl" ) && i + 1 < argc ) lblPath = argv[ ++i ];
		else if ( !strcmp( argv[ i ], "--frames" ) && i + 1 < argc ) frames = (u32)atoi( argv[ ++i ] );
		else if ( !strcmp( argv[ i ], "--rom" ) && i + 1 < argc ) romPath = argv[ ++i ];
		else if ( !strcmp( argv[ i ], "--trace" ) ) trace = true;
	}
	if ( lblPath ) loadLabels( lblPath );

	static u8 kernal[ 8192 ], basic[ 8192 ], chargen[ 4096 ], rom[ 131072 ];
	if ( !loadFile( "ROMs/kernal.rom", kernal, 8192 ) || !loadFile( "ROMs/basic.rom", basic, 8192 )
	  || !loadFile( romPath, rom, 131072 ) ) { printf( "rom load failed\n" ); return 1; }
	loadFile( "ROMs/chargen.rom", chargen, 4096 );

	static CGameBus bus;
	static CSuperCPU scpu;
	scpu.setKernalROM( kernal ); scpu.setBasicROM( basic ); scpu.setCharROM( chargen );
	for ( u32 a = 0xDC00; a <= 0xDDFF; a++ ) bus.m_Memory[ a ] = 0xFF;
	bus.m_Memory[ 0xDD00 ] = 0x3F; bus.m_Memory[ 0xDD02 ] = 0x3F;
	if ( ntsc ) bus.m_Signals.video = VIDEO_NTSC_R8;	// Scott's machine: 263 lines, 65 cycles
	scpu.memoryMap().setROM( rom, sizeof rom );
	scpu.setBootmapEnabled( true );
	if ( !scpu.init( &bus, SCPU_CORE_65816, SCPU_SIMM_16MB ) ) { printf( "init failed\n" ); return 1; }

	// The beam runs on emulated time PLUS the modelled stop time of every drain.
	struct Src { static u64 now( void *ctx ) { return ( (CC64Memory *)ctx )->emuNow() + g_Bus->stopCycles; } };
	g_Bus = &bus;
	bus.stopTenths = stopTenths;
	bus.slipTrace = slipTrace;
	bus.hudTrace = hudTrace;
	bus.staleBase = staleBaseArg; bus.staleFirst = staleFirstArg; bus.staleFrom = staleFromArg;
	atexit( []{ if ( g_Bus->staleBase == 0xFFFFFFFF ) return; printf( "HUD row CPU writes by bus raster line (%u frames with a move):", g_Bus->hudMoveFrames ); for ( int l = 0; l < 320; l++ ) if ( g_Bus->hudWriteLine[ l ] ) printf( " %d:%u", l, g_Bus->hudWriteLine[ l ] ); printf( "\n" ); printf( "stale rows over %u frames (row:frames/bytes):", g_Bus->staleFrame ); for ( int r = 0; r < 25; r++ ) if ( g_Bus->staleRowFrames[ r ] ) printf( " %d:%u/%u", r, g_Bus->staleRowFrames[ r ], g_Bus->staleRowBytes[ r ] ); printf( "\n" ); } );
	bus.beamFrom = beamFrom; bus.beamTo = beamTo; bus.beamStep = beamStep ? beamStep : 1;
	bus.setRasterClock( Src::now, &scpu.memory() );
	g_WB = &scpu.writeBuffer();
	g_WB->m_AcceptTap = acceptTap;
	g_WB->m_AcceptTapContext = &bus;
	if ( budget != 0xFFFFFFFF ) scpu.setMirrorDisplayBudget( budget );
	if ( chunk != 0xFFFFFFFF ) scpu.setMirrorDisplayChunk( chunk );
	scpu.setMirrorIRQYield( yield );
	if ( pollCapArg != 0xFFFFFFFF ) scpu.setMirrorPollCap( pollCapArg );
	g_SCPU = &scpu;
	scpu.setMirrorActiveAhead( ahead );
	scpu.setMirrorDeepBorder( deep );

	CW65C816 *cpu = scpu.core65816();
	g_CPU = cpu;
	g_Mem = &scpu.memory();
	atexit( []{ printf( "poller until frame %llu of %llu; ", (unsigned long long)g_SCPU->m_PollHeavyUntil, (unsigned long long)g_SCPU->m_FramesRun ); printf( "\n" ); } );
	atexit( []{ printf( "sprite pointers held for their shape: %llu (%llu shape bytes)\n", (unsigned long long)g_WB->m_PtrHeld, (unsigned long long)g_WB->m_PtrShapeBytes ); } );
	atexit( []{ printf( "pollcap: bytes=%u capped-opportunities=%llu\n", g_SCPU->m_MirrorPollCap, (unsigned long long)g_SCPU->m_PollCapOpportunities ); } );
	atexit( []{ printf( "$D011 text write cycle-in-line:" ); for ( int c = 0; c < 128; c++ ) if ( g_D011Cyc[ c ] ) printf( " %d:%u", c, g_D011Cyc[ c ] ); printf( "\n" ); } );
	atexit( []{ for ( int k = 0; k < 2; k++ ) { printf( "$D011 %s written at bus raster line:", k ? "text" : "bitmap" ); for ( int l = 0; l < 320; l++ ) if ( g_D011Line[ k ][ l ] ) printf( " %d:%u", l, g_D011Line[ k ][ l ] ); printf( "\n" ); } } );
	atexit( []{ printf( "cia2 counter resumes (K539 path): %llu, synth NMIs %llu\n", (unsigned long long)g_Mem->m_CIA2CountResumes, (unsigned long long)g_Mem->m_SynthNMIsDelivered ); } );
	CC64Memory &mem = scpu.memory();

	// ---- boot to READY -------------------------------------------------------
	u32 bootFrames = 0;
	for ( ; bootFrames < 1500; bootFrames++ )
	{
		scpu.runFrame();
		if ( screenHas( mem.m_RAM, "READY" ) ) break;
	}
	printf( "boot: %u frames, PC=$%06X E=%d hwregs=%d optim=$%02X simmcfg=%u\n",
	        bootFrames, (unsigned)cpu->pc(), (int)cpu->m_E,
	        (int)scpu.registers().hardwareRegsEnabled(),
	        scpu.registers().optimRegister(), scpu.registers().simmConfig() );
	if ( !screenHas( mem.m_RAM, "READY" ) ) { dumpScreen( mem.m_RAM ); printf( "never reached READY\n" ); return 1; }
	// A few more frames so BASIC is idle in its input loop.
	for ( u32 i = 0; i < 25; i++ ) scpu.runFrame();

	// ---- inject the program as LOAD would leave it ---------------------------
	FILE *pf = fopen( prgPath, "rb" );
	if ( !pf ) { printf( "cannot open %s\n", prgPath ); return 1; }
	u8 hdr[ 2 ]; if ( fread( hdr, 1, 2, pf ) != 2 ) return 1;
	const u32 loadAddr = hdr[ 0 ] | ( hdr[ 1 ] << 8 );
	u32 length = 0; int b;
	while ( ( b = fgetc( pf ) ) != EOF && loadAddr + length < 0x10000 )
		mem.write8( (u16)( loadAddr + length++ ), (u8)b );
	fclose( pf );
	const u32 end = loadAddr + length;
	mem.m_RAM[ 0x2D ] = mem.m_RAM[ 0x2F ] = mem.m_RAM[ 0x31 ] = (u8)end;
	mem.m_RAM[ 0x2E ] = mem.m_RAM[ 0x30 ] = mem.m_RAM[ 0x32 ] = (u8)( end >> 8 );
	mem.m_RAM[ 0xAE ] = (u8)end; mem.m_RAM[ 0xAF ] = (u8)( end >> 8 );
	printf( "loaded $%04X-$%04X (%u bytes)\n", loadAddr, end - 1, length );

	mem.m_RAM[ 0x0277 ] = 0x52; mem.m_RAM[ 0x0278 ] = 0x55;
	mem.m_RAM[ 0x0279 ] = 0x4E; mem.m_RAM[ 0x027A ] = 0x0D;
	mem.m_RAM[ 0x00C6 ] = 4;

	if ( benchFrames )
	{
		for ( u32 i = 0; i < 60; i++ ) scpu.runFrame();
		const u64 c0 = cpu->cycles(); const clock_t t0 = clock();
		for ( u32 i = 0; i < benchFrames; i++ ) scpu.runFrame();
		const double ms = 1000.0 * ( clock() - t0 ) / CLOCKS_PER_SEC;
		printf( "bench: %u frames %.0f ms, %.1f Mcycles, %.2f ns/cycle, PC=$%06X fine=%d\n", benchFrames, ms,
		        ( cpu->cycles() - c0 ) / 1e6, ms * 1e6 / (double)( cpu->cycles() - c0 ), (unsigned)cpu->pc(),
		        (int)mem.fineTicksRequired() );
		return 0;
	}
	// ---- optional: step from frame F and catch the first write to $00/$01 ----
	if ( watchFrom != 0xFFFFFFFF )
	{
		for ( u32 f = 0; f < watchFrom; f++ ) scpu.runFrame();
		struct Ent { u32 pc; u8 op[ 4 ]; u16 a, x, y, s, d; u8 p, dbr; u8 r0, r1; };
		static Ent ring[ 64 ]; u32 head = 0;
		u8 p0 = mem.m_RAM[ 0 ], p1 = mem.m_RAM[ 1 ];
		u32 events = 0;
		for ( u64 n = 0; n < 40000000ull && events < 3; n++ )
		{
			Ent &e = ring[ head++ & 63 ];
			e.pc = (u32)cpu->pc();
			for ( u32 k = 0; k < 4; k++ ) e.op[ k ] = scpu.memoryMap().read8( e.pc + k );
			e.a = cpu->m_C; e.x = cpu->m_X; e.y = cpu->m_Y; e.s = cpu->m_S; e.d = cpu->m_D;
			e.p = cpu->m_P; e.dbr = cpu->m_DBR; e.r0 = mem.m_RAM[ 0 ]; e.r1 = mem.m_RAM[ 1 ];
			cpu->run( 1 );
			if ( mem.m_RAM[ 0 ] != p0 || mem.m_RAM[ 1 ] != p1 )
			{
				events++;
				printf( "\n$00/$01 changed %02X%02X -> %02X%02X after %llu steps (c64 cycle %llu); last instructions:\n",
				        p0, p1, mem.m_RAM[ 0 ], mem.m_RAM[ 1 ], (unsigned long long)n,
				        (unsigned long long)mem.emuNow() );
				for ( u32 k = 40; k >= 1; k-- )
				{
					const Ent &q = ring[ ( head - k ) & 63 ];
					printf( "  %-34s %02X %02X %02X %02X  A=%04X X=%04X Y=%04X S=%04X D=%04X P=%02X DBR=%02X  $00/01=%02X%02X\n",
					        nearest( q.pc ).c_str(), q.op[ 0 ], q.op[ 1 ], q.op[ 2 ], q.op[ 3 ],
					        q.a, q.x, q.y, q.s, q.d, q.p, q.dbr, q.r0, q.r1 );
				}
				p0 = mem.m_RAM[ 0 ]; p1 = mem.m_RAM[ 1 ];
			}
		}
		return 0;
	}

	// ---- optional: how long does one render take, in the game's own cycles? --
	// Run the scripted flight to frame F, then single-step 40 frames' worth of
	// instructions watching zp flipreq ($08): the line-210 IRQ clears it (render
	// may start), flush sets it (render done). Cleared-to-set is the render.
	if ( renderFrom != 0xFFFFFFFF )
	{
		for ( u32 f = 0; f < renderFrom; f++ )
		{
			if ( fly )
			{
				u8 j = 0xFF;
				for ( u32 t = 150; t <= 450; t += 100 ) if ( f >= t && f < t + 5 ) j &= (u8)~0x10;
				if ( f >= 500 ) j &= (u8)~0x05;
				bus.joy = j;
			}
			scpu.runFrame();
		}
		const u8 flipreqAddr = 0x08;
		u8 prev = mem.m_RAM[ flipreqAddr ];
		u64 clearedAt = 0; bool haveClear = false;
		u32 n = 0; u64 sum = 0, mx = 0;
		// The detected standard's frame, not PAL's: NTSC-R8 is 263*65 = 17095.
		const u64 frameCycles = (u64)c64RasterLines( bus.signals().video )
		                      * c64CyclesPerLine( bus.signals().video ) * 20;
		printf( "render times from frame %u (flipreq at $%02X), one frame = %llu cycles:\n",
		        renderFrom, flipreqAddr, (unsigned long long)frameCycles );
		for ( u64 steps = 0; steps < 60000000ull && n < 40; steps++ )
		{
			cpu->run( 1 );
			const u8 cur = mem.m_RAM[ flipreqAddr ];
			if ( cur == prev ) continue;
			const u64 now = cpu->cycles();
			if ( prev != 0 && cur == 0 ) { clearedAt = now; haveClear = true; }
			else if ( prev == 0 && cur != 0 && haveClear )
			{
				const u64 d = now - clearedAt;
				n++; sum += d; if ( d > mx ) mx = d;
				printf( "  render %2u: %7llu cycles = %3llu%% of a frame\n", n,
				        (unsigned long long)d, (unsigned long long)( d * 100 / frameCycles ) );
			}
			prev = cur;
		}
		if ( n ) printf( "renders measured %u: avg %llu cycles (%llu%% of a frame), max %llu (%llu%%)\n", n,
		                 (unsigned long long)( sum / n ), (unsigned long long)( sum / n * 100 / frameCycles ),
		                 (unsigned long long)mx, (unsigned long long)( mx * 100 / frameCycles ) );
		return 0;
	}

	// ---- run and watch -------------------------------------------------------
	std::map<std::string, u32> hist;
	u32 lastPC = 0xFFFFFFFF, stuck = 0;
	bool sawNative = false, sawGame = false;
	u32 firstNativeFrame = 0, firstGameFrame = 0;
	u16 lastTcount = 0; u32 tcountChanges = 0;
	u32 irqsBefore = bus.rasterIRQsRaised();
	u32 irqsAtStuck = 0, tcountAtStuck = 0, irqsNowLast = 0;
	int verdict = 0;	// 0 ran to the frame limit, 1 refused, 2 no progress, 3 STP
	// Mirror delivery accounting, per frame and over the flying stretch.
	u64 accBefore = scpu.writeBuffer().m_WritesAccepted;
	u64 psBefore = 0;
	u64 delBefore = bus.m_Writes + bus.m_BurstWrites;
	u64 flyAcc = 0, flyDel = 0; u32 flyFrames = 0, flyPendMax = 0, flyFlipsBefore = 0; u64 flyFlipSumBefore = 0;
	u32 pendMaxFrame = 0;
	u32 flyRendersBefore = 0, flySplitsBefore = 0, flyStaleFramesBefore = 0; u64 flyStaleBefore = 0;
	u32 flySlipsBefore = 0; u64 flyBeamBefore = 0;
	for ( u32 f = 0; f < frames; f++ )
	{
		// Scripted input: fire pulses to leave the title, the map flight and
		// the landing intro, then hold up+left so the parallax has to move.
		if ( fly )
		{
			bool fire = false;
			for ( u32 t = 150; t <= 450; t += 100 ) if ( f >= t && f < t + 5 ) fire = true;
			u8 j = 0xFF;
			if ( fire ) j &= (u8)~0x10;
			if ( f >= 500 ) j &= (u8)~0x05;
			bus.joy = j;
		}
		if ( joyScript )
		{
			u8 j = 0xFF;
			for ( const char *q = joyScript; q && *q; )
			{
				const u32 at = (u32)strtoul( q, (char **)&q, 10 );
				if ( *q != ':' ) break;
				const u8 val = (u8)strtoul( q + 1, (char **)&q, 16 );
				if ( f >= at ) j = val;
				if ( *q == ',' ) q++;
			}
			bus.joy = j; bus.joyAlways = true;
		}
		if ( pressFrame != 0xFFFFFFFF )
			{
			const u32 per = getenv( "GAMERUN_PRESS_PERIOD" ) ? (u32)atoi( getenv( "GAMERUN_PRESS_PERIOD" ) ) : 0;
			const bool on = f >= pressFrame && ( per ? ( ( f - pressFrame ) % per ) < 6 : f < pressFrame + 6 );
			bus.m_Memory[ 0xDC01 ] = on ? pressValue : 0xFF;
		}
		const u32 flipsBefore = bus.flips; const u32 pendBefore = bus.pendingAtFlipMax;
		const u64 rdefBefore = scpu.m_RasterDeferred;
		scpu.runFrame();
		if ( getenv( "GATE_TRACE" ) && f >= 1005 && f < 1035 ) printf( "gate f%u: pending=%u iecBusActive=%d iecPoll=%d throttle=%d rdefer+=%llu busline=%u\n", f, scpu.writeBuffer().pending(), (int)mem.iecBusActive(), (int)mem.iecPollActive(), (int)mem.iecThrottleActive(), (unsigned long long)( scpu.m_RasterDeferred - rdefBefore ), bus.rasterLine() );
		if ( getenv( "GAMERUN_DUMP" ) && f == (u32)atoi( getenv( "GAMERUN_DUMP_FRAME" ) ? getenv( "GAMERUN_DUMP_FRAME" ) : "0" ) )
		{
			FILE *df = fopen( getenv( "GAMERUN_DUMP" ), "wb" );
			if ( df ) { fwrite( mem.m_RAM, 1, 0x10000, df ); fclose( df ); }
			printf( "dumped RAM at frame %u, nmis=%llu\n", f, (unsigned long long)cpu->m_NMIsTaken );
		}
		const u32 pc = (u32)cpu->pc();
		if ( stats )
		{
			const u64 acc = scpu.writeBuffer().m_WritesAccepted - accBefore;
			const u64 del = bus.m_Writes + bus.m_BurstWrites - delBefore;
			accBefore += acc; delBefore += del;
			const u32 pend = scpu.writeBuffer().pending();
			if ( pend > pendMaxFrame ) pendMaxFrame = pend;
			if ( fly && f >= 520 )
			{
				flyAcc += acc; flyDel += del; flyFrames++;
				if ( bus.pendingAtFlipMax > flyPendMax ) flyPendMax = bus.pendingAtFlipMax;
				if ( f == 520 )
				{
					flyFlipsBefore = bus.flips; flyFlipSumBefore = bus.pendingAtFlipSum;
					flyRendersBefore = bus.renders; flySplitsBefore = bus.splitWrites;
					flyStaleBefore = bus.staleSum; flyStaleFramesBefore = bus.staleFrames;
					flySlipsBefore = bus.chainSlips; flyBeamBefore = mem.emuNow() + bus.stopCycles;
				}
			}
			if ( f % 20 == 0 || ( f >= 500 && f % 5 == 0 ) )
				printf( "f%4u %-28s accepted=%-5llu delivered=%-5llu pending=%-5u flips=%u pendAtFlipMax=%u irqs/frame=%u\n",
				        f, nearest( pc ).c_str(), (unsigned long long)acc, (unsigned long long)del,
				        pend, bus.flips - flipsBefore, bus.pendingAtFlipMax,
				        bus.rasterIRQsRaised() - irqsBefore - irqsNowLast );
			(void)pendBefore;
		}
		irqsNowLast = bus.rasterIRQsRaised() - irqsBefore;
		if ( !cpu->m_E && !sawNative ) { sawNative = true; firstNativeFrame = f; }
		if ( pc >= 0x0800 && pc < 0xA000 && !sawGame ) { sawGame = true; firstGameFrame = f; }
		const u16 tcount = (u16)( mem.m_RAM[ 6 ] | ( mem.m_RAM[ 7 ] << 8 ) );
		if ( tcount != lastTcount ) { tcountChanges++; lastTcount = tcount; }
		if ( f >= 8 ) hist[ nearest( pc ) ]++;
		const u32 irqsNow = bus.rasterIRQsRaised() - irqsBefore;
		if ( trace )
			printf( "f%4u PC=%-40s E=%d P=%02X S=%04X raw00/01=%02X%02X port00/01=%02X%02X hw=%d opt=%02X D011=%02X D012=%02X D018=%02X DD00=%02X irqs=%u reroutes=%llu tcount=%u cyc=%llu c64=%llu iec=%d\n",
			        f, nearest( pc ).c_str(), (int)cpu->m_E, cpu->m_P, cpu->m_S,
			        mem.m_RAM[ 0 ], mem.m_RAM[ 1 ], mem.m_Port00, mem.m_Port01,
			        (int)scpu.registers().hardwareRegsEnabled(), scpu.registers().optimRegister(),
			        bus.m_Memory[ 0xD011 ], bus.m_Memory[ 0xD012 ], bus.m_Memory[ 0xD018 ], bus.m_Memory[ 0xDD00 ],
			        irqsNow, (unsigned long long)mem.m_VectorReroutes, tcount,
			        (unsigned long long)cpu->cycles(), (unsigned long long)mem.emuNow(),
			        (int)mem.iecThrottleActive() );
		if ( cpu->m_Stopped ) { printf( "STP at frame %u, %s\n", f, nearest( pc ).c_str() ); verdict = 3; break; }
		// A frame-synchronised program legitimately parks on the same wait
		// instruction at every frame boundary, so a repeated PC alone proves
		// nothing. Call it stuck only when the interrupt side has stopped too:
		// no new raster IRQ and no tcount change across the same 60 frames.
		if ( pc == lastPC && irqsNow == irqsAtStuck && tcountChanges == tcountAtStuck )
		{
			if ( ++stuck == 60 )
			{
				printf( "no progress for 60 frames: PC %s, no raster IRQ, tcount still %u\n",
				        nearest( pc ).c_str(), tcount );
				verdict = 2; break;
			}
		} else { stuck = 0; irqsAtStuck = irqsNow; tcountAtStuck = tcountChanges; }
		lastPC = pc;
		if ( screenHas( mem.m_RAM, "NEEDS" ) ) { printf( "program refused at frame %u\n", f ); verdict = 1; break; }
	}

	if ( stats && flyFrames )
	{
		const u32 flyFlips = bus.flips - flyFlipsBefore;
		printf( "\nflying stretch (%u frames): accepted %llu/frame, delivered %llu/frame, flips %u, "
		        "pending at flip avg %llu max %u, pending max seen %u, raster deferred %llu\n",
		        flyFrames, (unsigned long long)( flyAcc / flyFrames ), (unsigned long long)( flyDel / flyFrames ),
		        flyFlips, flyFlips ? (unsigned long long)( ( bus.pendingAtFlipSum - flyFlipSumBefore ) / flyFlips ) : 0ull,
		        flyPendMax, pendMaxFrame, (unsigned long long)scpu.m_RasterDeferred );
		const u32 fs = bus.splitWrites - flySplitsBefore, fr = bus.renders - flyRendersBefore;
		printf( "flying stretch: %u pictures, %u renders = %u%% frame rate; stale pictures %u (%u%%), stale bytes %llu\n",
		        fs, fr, fs ? fr * 100 / fs : 0, bus.staleFrames - flyStaleFramesBefore,
		        fs ? ( bus.staleFrames - flyStaleFramesBefore ) * 100 / fs : 0,
		        (unsigned long long)( bus.staleSum - flyStaleBefore ) );
		// Beam frames are real time: the picture count against them is the
		// IRQ chain's own rate, and the slips are why it is below one.
		const u64 beamFrames = ( mem.emuNow() + bus.stopCycles - flyBeamBefore )
		                     / ( (u64)c64RasterLines( bus.signals().video )
		                       * c64CyclesPerLine( bus.signals().video ) );
		printf( "flying stretch: %llu beam frames, %u pictures = %llu%% chain rate, %u chain slips, %llu irq yields\n",
		        (unsigned long long)beamFrames, fs,
		        beamFrames ? (unsigned long long)( fs * 100 / beamFrames ) : 0ull,
		        bus.chainSlips - flySlipsBefore, (unsigned long long)scpu.m_IRQYields );
	}
	if ( stats )
	{
		// The K509 ledger, as the card prints it on the button summary, so the
		// runner's own counters above and the firmware's can be read against
		// each other (the ledger counts $D018 changes in bits 1-7 only).
		const CC64Memory &m = scpu.memory();
		const CWriteBuffer &w = scpu.writeBuffer();
		static const char *const names[ 8 ] = { "flush", "border", "sweep", "scrub",
		                                        "raster", "matrixdiag", "frameend", "other" };
		printf( "\nK509 stops: frames=%llu n=%llu total=%llu", (unsigned long long)scpu.m_FramesRun,
		        (unsigned long long)m.m_GuestStops, (unsigned long long)m.m_GuestStopTotalHost );
		for ( int i = 0; i < 8; i++ )
			printf( " %s=%llu", names[ i ], (unsigned long long)m.m_GuestStopTotalByCause[ i ] );
		printf( "\nK509 delivered: flushed=%llu swept=%llu scrubbed=%llu accepted=%llu pending=%u rdefer=%llu\n",
		        (unsigned long long)w.m_BytesFlushed, (unsigned long long)w.m_BytesResynced,
		        (unsigned long long)w.m_DisplayScrubBytes, (unsigned long long)w.m_WritesAccepted,
		        w.pending(), (unsigned long long)scpu.m_RasterDeferred );
		printf( "K509 flips: n=%llu pending-sum=%llu pending-max=%u (runner saw %u flips, max %u)\n",
		        (unsigned long long)m.m_D018Flips, (unsigned long long)m.m_D018FlipPendingSum,
		        m.m_D018FlipPendingMax, bus.flips, bus.pendingAtFlipMax );
		// A 20 MHz PAL frame is 394,000 cycles; a render gap above that means the
		// game itself cannot hold 50 fps even before the interpreter deficit.
		printf( "renders: %u, cycles between showd18 flips avg %llu max %llu; gap histogram (x100k cycles): ",
		        bus.renders, bus.renders ? (unsigned long long)( bus.renderCycleSum / bus.renders ) : 0ull,
		        (unsigned long long)bus.renderCycleMax );
		for ( u32 i = 0; i < 8; i++ ) printf( "%u%s", bus.renderGapHist[ i ], i == 7 ? "+\n" : " " );
		printf( "policy scan: entries examined %llu = %llu per byte flushed, zero-progress scans %llu, cache hits %llu\n",
		        (unsigned long long)w.m_PolicyEntriesExamined,
		        w.m_BytesFlushed ? (unsigned long long)( w.m_PolicyEntriesExamined / w.m_BytesFlushed ) : 0ull,
		        (unsigned long long)w.m_PolicyZeroProgressScans, (unsigned long long)w.m_PolicyNoProgressCacheHits );
		printf( "stop model: %u tenths of a C64 cycle per byte, %u bursts, %llu C64 cycles of beam added (%llu per frame)\n",
		        bus.stopTenths, bus.bursts, (unsigned long long)bus.stopCycles,
		        (unsigned long long)( bus.stopCycles / ( frames ? frames : 1 ) ) );
		printf( "K510/K511: chunk=%u yield=%d ahead=%d irq-yields=%llu (asserted %llu, imminent %llu, bursts shrunk %llu)\n",
		        scpu.m_MirrorDisplayChunk, (int)scpu.m_MirrorIRQYield, (int)scpu.m_MirrorActiveAhead,
		        (unsigned long long)scpu.m_IRQYields, (unsigned long long)scpu.m_IRQYieldDetail[ 0 ],
		        (unsigned long long)scpu.m_IRQYieldDetail[ 1 ], (unsigned long long)scpu.m_IRQYieldDetail[ 2 ] );
		printf( "chain slips by last burst size (0-7,8-15,...,56+): %u %u %u %u %u %u %u %u\n",
		        bus.slipHist[ 0 ], bus.slipHist[ 1 ], bus.slipHist[ 2 ], bus.slipHist[ 3 ],
		        bus.slipHist[ 4 ], bus.slipHist[ 5 ], bus.slipHist[ 6 ], bus.slipHist[ 7 ] );
		printf( "stale by class: bitmap rows 0-19 %llu, bitmap rows 20-24 %llu, matrix rows 0-19 %llu, matrix rows 20-24 %llu\n",
		        (unsigned long long)bus.staleClass[ 0 ], (unsigned long long)bus.staleClass[ 1 ],
		        (unsigned long long)bus.staleClass[ 2 ], (unsigned long long)bus.staleClass[ 3 ] );
		printf( "owed at flip (new buffer rows 0-19): %u flips, %llu bytes\n", bus.flipOwedFrames, (unsigned long long)bus.flipOwedSum );
		printf( "writes into the displayed buffer mid-picture: %llu\n", (unsigned long long)bus.activeWrites );
		{
			std::vector<std::pair<u32,u32>> w;
			for ( auto &kv : bus.activeWritersByPC ) w.push_back( { kv.second, kv.first } );
			std::sort( w.begin(), w.end(), []( const std::pair<u32,u32> &a, const std::pair<u32,u32> &b ) { return a.first > b.first; } );
			for ( u32 i = 0; i < w.size() && i < 8; i++ ) printf( "  %7u  %s\n", w[ i ].first, nearest( w[ i ].second ).c_str() );
		}
		printf( "stale at HUD split: %u of %u pictures ended with active bytes owed, sum %llu max %u\n",
		        bus.staleFrames, bus.splitWrites, (unsigned long long)bus.staleSum, bus.staleMax );
		// Renders per PICTURE (HUD split) is the frame rate; renders per host
		// frame is not, because the stop model makes the beam run ahead of
		// guest time and more pictures then fit in the same guest cycles.
		printf( "frame rate: %u renders in %u pictures = %u%% of pictures rendered\n",
		        bus.renders, bus.splitWrites, bus.splitWrites ? bus.renders * 100 / bus.splitWrites : 0 );
		printf( "gradient: %u $D021 writes, lines late 0..7+:", bus.gradWrites );
		for ( u32 i = 0; i < 8; i++ ) printf( " %u", bus.gradLate[ i ] );
		printf( "\n" );
		printf( "mirror bytes by 4K region:" );
		for ( u32 i = 0; i < 16; i++ ) if ( bus.regionBytes[ i ] ) printf( " $%X000=%llu", i, (unsigned long long)bus.regionBytes[ i ] );
		printf( "\n" );
	}
	printf( "\nverdict: %s\n", verdict == 0 ? "RAN to the frame limit"
	                          : verdict == 1 ? "REFUSED (program printed NEEDS)"
	                          : verdict == 2 ? "NO PROGRESS (PC, IRQs and tcount all frozen)"
	                          : "STOPPED (STP executed)" );
	printf( "final: PC=%s E=%d raw00/01=%02X%02X port00/01=%02X%02X hwregs=%d optim=$%02X simmcfg=%u reroutes=%llu\n",
	        nearest( (u32)cpu->pc() ).c_str(), (int)cpu->m_E,
	        mem.m_RAM[ 0 ], mem.m_RAM[ 1 ], mem.m_Port00, mem.m_Port01,
	        (int)scpu.registers().hardwareRegsEnabled(), scpu.registers().optimRegister(),
	        scpu.registers().simmConfig(), (unsigned long long)mem.m_VectorReroutes );
	printf( "native first seen frame %u (%s); game code first seen frame %u (%s)\n",
	        firstNativeFrame, sawNative ? "yes" : "never", firstGameFrame, sawGame ? "yes" : "never" );
	printf( "tcount=%u changed %u times; raster IRQs since RUN: %u; D011=%02X D012=%02X D018=%02X D01A=%02X DD00=%02X D015=%02X\n",
	        lastTcount, tcountChanges, bus.rasterIRQsRaised() - irqsBefore,
	        bus.m_Memory[ 0xD011 ], bus.m_Memory[ 0xD012 ], bus.m_Memory[ 0xD018 ],
	        bus.m_Memory[ 0xD01A ], bus.m_Memory[ 0xDD00 ], bus.m_Memory[ 0xD015 ] );
	printf( "registers: A=%04X X=%04X Y=%04X S=%04X D=%04X DBR=%02X P=%02X waiting=%d\n",
	        cpu->m_C, cpu->m_X, cpu->m_Y, cpu->m_S, cpu->m_D, cpu->m_DBR, cpu->m_P, (int)cpu->m_Waiting );

	// Instruction-level view of where it ended up: single-step and print.
	printf( "\nsingle-step from here:\n" );
	for ( u32 i = 0; i < 48; i++ )
	{
		const u32 pc = (u32)cpu->pc();
		const u8 op0 = scpu.memoryMap().read8( pc ), op1 = scpu.memoryMap().read8( pc + 1 ), op2 = scpu.memoryMap().read8( pc + 2 );
		printf( "  %-36s %02X %02X %02X  A=%04X X=%04X Y=%04X S=%04X P=%02X E=%d\n",
		        nearest( pc ).c_str(), op0, op1, op2, cpu->m_C, cpu->m_X, cpu->m_Y, cpu->m_S, cpu->m_P, (int)cpu->m_E );
		cpu->step();
	}

	std::vector<std::pair<u32, std::string>> top;
	for ( auto &kv : hist ) top.push_back( { kv.second, kv.first } );
	std::sort( top.begin(), top.end(), []( const std::pair<u32, std::string> &a, const std::pair<u32, std::string> &b ) { return a.first > b.first; } );
	printf( "\nper-frame PC samples (top 20):\n" );
	for ( u32 i = 0; i < top.size() && i < 20; i++ ) printf( "  %5u  %s\n", top[ i ].first, top[ i ].second.c_str() );

	// Only meaningful while the program still writes text through the KERNAL;
	// a bitmap game's $0400 is stale after start-up and says nothing about its
	// display.
	printf( "\nscreen ($0400, text only, stale once the program draws its own):\n" );
	dumpScreen( mem.m_RAM );
	// Super Galaxy Rescue 64's HUD: text rows 20-24 of the $5C00 matrix.
	printf( "\nHUD matrix rows 20-24 at $5F20 (shadow), screen codes:\n" );
	for ( u32 row = 20; row < 25; row++ )
	{
		printf( "  row %u: ", row );
		for ( u32 col = 0; col < 40; col++ ) printf( "%02X ", mem.m_RAM[ 0x5C00 + row * 40 + col ] );
		printf( "\n");
	}
	printf( "D011=$%02X D016=$%02X D018=$%02X pending=%u\n", bus.m_Memory[ 0xD011 ], bus.m_Memory[ 0xD016 ], bus.m_Memory[ 0xD018 ], g_WB->pending() );
	{
		// What the bus (real DRAM stand-in) holds there, if different.
		u32 diff = 0;
		for ( u32 a = 0x5F20; a < 0x5FE8; a++ ) if ( bus.m_Memory[ a ] != mem.m_RAM[ a ] ) diff++;
		printf( "HUD matrix bytes where bus DRAM differs from shadow: %u\n", diff );
	}
	return verdict;
}
