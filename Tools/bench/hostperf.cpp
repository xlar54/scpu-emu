// Host interpreter cost per emulated instruction, one row per scpubench2 body.
// Not a timing model: it says which instruction forms the INTERPRETER is slow
// on, so they can be compared before and after a change on the same machine.
//
// Build (repo root, after make build-tests): same line as Tools/host_game/
// gamerun.cpp with this file in place of gamerun.cpp, output hostperf.exe.
#include "Source/SuperCPU/supercpu.h"
#include "Source/CPU/W65C816/w65c816.h"
#include "Source/Bus/Host/host_bus.h"
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <chrono>
#include <vector>

static bool loadFile( const char *p, u8 *d, u32 n )
{
	FILE *f = fopen( p, "rb" ); if ( !f ) return false;
	const size_t got = fread( d, 1, n, f ); fclose( f ); return got > 0;
}

struct Row { const char *name; bool native; std::vector<u8> body; u32 bodyInstr; };

int main( int argc, char **argv )
{
	static u8 kernal[ 8192 ], basic[ 8192 ], chargen[ 4096 ], rom[ 131072 ];
	if ( !loadFile( "ROMs/kernal.rom", kernal, 8192 ) || !loadFile( "ROMs/basic.rom", basic, 8192 )
	  || !loadFile( "ROMs/scpu-dos-2.04.bin", rom, 131072 ) ) { printf( "rom load failed\n" ); return 1; }
	loadFile( "ROMs/chargen.rom", chargen, 4096 );
	static CHostBus bus;
	static CSuperCPU scpu;
	scpu.setKernalROM( kernal ); scpu.setBasicROM( basic ); scpu.setCharROM( chargen );
	for ( u32 a = 0xDC00; a <= 0xDDFF; a++ ) bus.m_Memory[ a ] = 0xFF;
	bus.m_Memory[ 0xDD00 ] = 0x3F; bus.m_Memory[ 0xDD02 ] = 0x3F;
	bus.m_Signals.video = VIDEO_NTSC_R8;
	scpu.memoryMap().setROM( rom, sizeof rom );
	scpu.setBootmapEnabled( true );
	if ( !scpu.init( &bus, SCPU_CORE_65816, SCPU_SIMM_16MB ) ) { printf( "init failed\n" ); return 1; }
	for ( u32 i = 0; i < 400; i++ ) scpu.runFrame();
	CW65C816 *cpu = scpu.core65816();
	CC64Memory &mem = scpu.memory();

	const std::vector<Row> rows = {
		{ "NOP",          false, { 0xEA }, 1 },
		{ "LDA #",        false, { 0xA9, 0x55 }, 1 },
		{ "LDA ZP",       false, { 0xA5, 0x02 }, 1 },
		{ "STA ZP",       false, { 0x85, 0x02 }, 1 },
		{ "INC ZP",       false, { 0xE6, 0x02 }, 1 },
		{ "LDA ABS",      false, { 0xAD, 0x00, 0x20 }, 1 },
		{ "STA ABS",      false, { 0x8D, 0x00, 0x20 }, 1 },
		{ "STA 0400",     false, { 0x8D, 0x00, 0x04 }, 1 },
		{ "INC 0400",     false, { 0xEE, 0x00, 0x04 }, 1 },
		{ "LDA ABS,X",    false, { 0xBD, 0x00, 0x20 }, 1 },
		{ "LDA (ZP),Y",   false, { 0xB1, 0xFB }, 1 },
		{ "STA (ZP),Y",   false, { 0x91, 0xFB }, 1 },
		{ "PHA PLA",      false, { 0x48, 0x68 }, 2 },
		{ "JSR RTS",      false, { 0x20, 0xF0, 0xC0 }, 2 },
		{ "JMP",          false, { 0x4C, 0x00, 0x00 }, 1 },	// patched below
		{ "LDA LONG",     false, { 0xAF, 0x00, 0xE0, 0x01 }, 1 },
		{ "ADC #",        false, { 0x69, 0x01 }, 1 },
		{ "CMP # BNE",    false, { 0xC9, 0x00, 0xD0, 0x00 }, 2 },
		{ "16B LDA ABS",  true,  { 0xAD, 0x00, 0x20 }, 1 },
		{ "16B ADC #",    true,  { 0x69, 0x01, 0x00 }, 1 },
		{ "16B STA ABS",  true,  { 0x8D, 0x00, 0x20 }, 1 },
		{ "16B LDA ZP",   true,  { 0xA5, 0x02 }, 1 },
		{ "16B STA ZP",   true,  { 0x85, 0x02 }, 1 },
		{ "16B INC ZP",   true,  { 0xE6, 0x02 }, 1 },
		{ "16B INX",      true,  { 0xE8 }, 1 },
		{ "16B LDA A,X",  true,  { 0xBD, 0x00, 0x20 }, 1 },
		{ "16B STA A,X",  true,  { 0x9D, 0x00, 0x20 }, 1 },
		{ "16B TAX",      true,  { 0xAA }, 1 },
		{ "16B CLC",      true,  { 0x18 }, 1 },
	};
	const u64 runCycles = argc > 1 ? (u64)atoll( argv[ 1 ] ) : 40000000ull;
	printf( "%-14s %10s %10s\n", "row", "ns/instr", "ns/cycle" );
	for ( const Row &r : rows )
	{
		// $C000: [native prologue] loop: 8 x body; JMP loop.  $C0F0: RTS
		u16 a = 0xC000;
		auto put = [&]( u8 v ) { mem.m_RAM[ a++ ] = v; };
		put( 0x78 ); put( 0xD8 );
		if ( r.native ) { put( 0x18 ); put( 0xFB ); put( 0xC2 ); put( 0x30 ); }
		else            { put( 0x38 ); put( 0xFB ); }
		put( 0xA2 ); put( 0x00 ); if ( r.native ) put( 0x00 );
		put( 0xA0 ); put( 0x00 ); if ( r.native ) put( 0x00 );
		const u16 loop = a;
		for ( u32 i = 0; i < 8; i++ )
		{
			std::vector<u8> b = r.body;
			if ( !strcmp( r.name, "JMP" ) ) { b[ 1 ] = (u8)( a + 3 ); b[ 2 ] = (u8)( ( a + 3 ) >> 8 ); }
			for ( u8 v : b ) put( v );
		}
		put( 0x4C ); put( (u8)loop ); put( (u8)( loop >> 8 ) );
		mem.m_RAM[ 0xC0F0 ] = 0x60;
		mem.m_RAM[ 0xFB ] = 0x00; mem.m_RAM[ 0xFC ] = 0x20;
		cpu->m_PBR = 0; cpu->m_PC = 0xC000;
		cpu->run( 2000 );		// prologue and warm-up
		const u64 instrPerIter = 8 * r.bodyInstr + 1;
		u64 best = ~0ull, cyc = 0;
		u16 pc0 = 0;
		for ( u32 rep = 0; rep < 5; rep++ )
		{
			pc0 = cpu->m_PC;
			const auto t0 = std::chrono::steady_clock::now();
			cyc = cpu->run( runCycles );
			const auto t1 = std::chrono::steady_clock::now();
			const u64 ns = (u64)std::chrono::duration_cast<std::chrono::nanoseconds>( t1 - t0 ).count();
			if ( ns < best ) best = ns;
		}
		// cycles per iteration measured by single-stepping one loop
		cpu->m_PC = loop; u64 c1 = 0; u32 n = 0;
		do { c1 += cpu->step(); n++; } while ( cpu->m_PC != loop && n < 64 );
		const double iters = (double)cyc / (double)c1;
		printf( "%-14s %10.2f %10.3f   (%llu cyc/iter, %u instr)\n", r.name,
		        (double)best / ( iters * (double)instrPerIter ), (double)best / (double)cyc,
		        (unsigned long long)c1, n );
		(void)pc0;
		// back to emulation mode for the next row
		mem.m_RAM[ 0xC100 ] = 0x38; mem.m_RAM[ 0xC101 ] = 0xFB; mem.m_RAM[ 0xC102 ] = 0x4C;
		mem.m_RAM[ 0xC103 ] = 0x02; mem.m_RAM[ 0xC104 ] = 0xC1;
		cpu->m_PC = 0xC100; cpu->run( 100 );
	}
	return 0;
}
