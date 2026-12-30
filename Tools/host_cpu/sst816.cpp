/*
   SCPU-EMU - CW65C816 against the SingleStepTests 65816 vectors.

   Usage: sst816 <dir with XX.n.bin / XX.e.bin> [-v N] [-g] [opcode-hex ...]
   The .bin files are made from https://github.com/SingleStepTests/65816 (v1)
   by a converter that keeps registers, RAM and the cycle count of each test.
   Per test: load registers and RAM, step once, compare registers, every listed
   RAM cell, any write outside the listed cells, and the cycle count.

   Copyright (c) 2026 SCPU-EMU contributors, GPLv3 -- see w65c816.h.
*/
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vector>
#include "Source/CPU/W65C816/w65c816.h"

struct Regs { u16 pc, s; u8 p; u16 a, x, y; u8 dbr; u16 d; u8 pbr, e; };
struct Cell { u32 addr; u8 val; };

static u8 *g_Mem;
static std::vector<u32> g_Touched;
static std::vector<Cell> g_Writes;

class CBus : public ICpuBus
{
public:
	u8 read8( scpu_addr_t a ) override { return g_Mem[ a & 0xFFFFFF ]; }
	void write8( scpu_addr_t a, u8 v ) override
	{
		g_Mem[ a & 0xFFFFFF ] = v;
		g_Touched.push_back( a & 0xFFFFFF );
		g_Writes.push_back( Cell{ (u32)( a & 0xFFFFFF ), v } );
	}
	bool irqAsserted() override { return false; }
	bool nmiAsserted() override { return false; }
};

static const u8 *rdRegs( const u8 *p, Regs &r )
{
	r.pc = (u16)( p[0] | p[1] << 8 ); r.s = (u16)( p[2] | p[3] << 8 ); r.p = p[4];
	r.a = (u16)( p[5] | p[6] << 8 ); r.x = (u16)( p[7] | p[8] << 8 ); r.y = (u16)( p[9] | p[10] << 8 );
	r.dbr = p[11]; r.d = (u16)( p[12] | p[13] << 8 ); r.pbr = p[14]; r.e = p[15];
	return p + 16;
}
static const u8 *rdRam( const u8 *p, std::vector<Cell> &c )
{
	const u32 n = (u32)( p[0] | p[1] << 8 ); p += 2;
	c.resize( n );
	for ( u32 i = 0; i < n; i++, p += 5 )
	{
		c[ i ].addr = (u32)p[0] | (u32)p[1] << 8 | (u32)p[2] << 16 | (u32)p[3] << 24;
		c[ i ].val = p[4];
	}
	return p;
}

int main( int argc, char **argv )
{
	if ( argc < 2 ) { fprintf( stderr, "usage: sst816 <dir> [-v N] [opcode ...]\n" ); return 2; }
	g_Mem = (u8 *)calloc( 1, 1u << 24 );
	u32 verbose = 0;
	bool want[ 256 ]; bool any = false;
	memset( want, 0, sizeof want );
	for ( int i = 2; i < argc; i++ )
	{
		if ( !strcmp( argv[ i ], "-v" ) && i + 1 < argc ) { verbose = (u32)atoi( argv[ ++i ] ); continue; }
		if ( !strcmp( argv[ i ], "-g" ) ) { CW65C816::s_NoFastPath = true; continue; }	// generic switch only
		want[ strtoul( argv[ i ], 0, 16 ) & 0xFF ] = true; any = true;
	}
	CBus bus;
	CW65C816 cpu;
	cpu.attachBus( &bus );
	u64 total = 0, bad = 0;
	for ( u32 op = 0; op < 256; op++ )
	{
		if ( any && !want[ op ] ) continue;
		for ( u32 mode = 0; mode < 2; mode++ )
		{
			char path[ 512 ];
			snprintf( path, sizeof path, "%s/%02x.%c.bin", argv[ 1 ], op, mode ? 'e' : 'n' );
			FILE *f = fopen( path, "rb" );
			if ( !f ) continue;
			fseek( f, 0, SEEK_END ); const long sz = ftell( f ); fseek( f, 0, SEEK_SET );
			std::vector<u8> buf( (size_t)sz );
			if ( fread( buf.data(), 1, (size_t)sz, f ) != (size_t)sz ) { fclose( f ); continue; }
			fclose( f );
			const u8 *p = buf.data();
			const u32 n = (u32)p[0] | (u32)p[1] << 8 | (u32)p[2] << 16 | (u32)p[3] << 24; p += 4;
			u32 fReg = 0, fRam = 0, fStray = 0, fCyc = 0, fAny = 0, shown = 0;
			std::vector<Cell> ir, fr;
			for ( u32 t = 0; t < n; t++ )
			{
				Regs a, b;
				p = rdRegs( p, a ); p = rdRam( p, ir );
				p = rdRegs( p, b ); p = rdRam( p, fr );
				const u32 cycles = (u32)( p[0] | p[1] << 8 ); p += 2;

				for ( size_t i = 0; i < g_Touched.size(); i++ ) g_Mem[ g_Touched[ i ] ] = 0;
				g_Touched.clear();
				cpu.reset();
				for ( size_t i = 0; i < ir.size(); i++ ) { g_Mem[ ir[ i ].addr ] = ir[ i ].val; g_Touched.push_back( ir[ i ].addr ); }
				cpu.m_C = a.a; cpu.m_X = a.x; cpu.m_Y = a.y; cpu.m_S = a.s; cpu.m_D = a.d;
				cpu.m_PC = a.pc; cpu.m_PBR = a.pbr; cpu.m_DBR = a.dbr; cpu.m_P = a.p; cpu.m_E = a.e != 0;
				cpu.applyE();
				g_Writes.clear();
				u32 took = cpu.step();
				// MVN/MVP: the vectors run the whole move; the core does one
				// byte per step and re-executes the opcode.
				if ( op == 0x44 || op == 0x54 )
					for ( u32 guard = 0; guard < 70000 && cpu.m_PC == a.pc; guard++ ) took += cpu.step();

				// In emulation mode the vectors keep P's m/x bits as loaded; the
				// core holds them set. Compare with both forced.
				const u8 pm = b.e ? 0x30 : 0x00;
				const bool regOK = cpu.m_C == b.a && cpu.m_X == b.x && cpu.m_Y == b.y && cpu.m_S == b.s
				                && cpu.m_D == b.d && cpu.m_PC == b.pc && cpu.m_PBR == b.pbr && cpu.m_DBR == b.dbr
				                && ( cpu.m_P | pm ) == ( b.p | pm ) && ( cpu.m_E ? 1 : 0 ) == b.e;
				bool ramOK = true;
				for ( size_t i = 0; i < fr.size(); i++ ) if ( g_Mem[ fr[ i ].addr ] != fr[ i ].val ) ramOK = false;
				bool strayOK = true;
				for ( size_t i = 0; i < g_Writes.size(); i++ )
				{
					bool listed = false;
					for ( size_t k = 0; k < fr.size(); k++ ) if ( fr[ k ].addr == g_Writes[ i ].addr ) listed = true;
					if ( !listed ) strayOK = false;
				}
				const bool cycOK = took == cycles;
				total++;
				if ( !regOK ) fReg++;
				if ( !ramOK ) fRam++;
				if ( !strayOK ) fStray++;
				if ( !cycOK ) fCyc++;
				if ( regOK && ramOK && strayOK && cycOK ) continue;
				fAny++; bad++;
				if ( shown++ < verbose )
				{
					printf( "  %02x.%c #%u%s%s%s%s\n", op, mode ? 'e' : 'n', t + 1, regOK ? "" : " REG", ramOK ? "" : " RAM",
					        strayOK ? "" : " STRAY", cycOK ? "" : " CYC" );
					printf( "    init PC=%02X%04X S=%04X P=%02X A=%04X X=%04X Y=%04X DBR=%02X D=%04X E=%u ram:", a.pbr, a.pc, a.s, a.p, a.a, a.x, a.y, a.dbr, a.d, a.e );
					for ( size_t i = 0; i < ir.size(); i++ ) printf( " %06X=%02X", ir[ i ].addr, ir[ i ].val );
					printf( "\n    want PC=%02X%04X S=%04X P=%02X A=%04X X=%04X Y=%04X DBR=%02X D=%04X E=%u cyc=%u ram:", b.pbr, b.pc, b.s, b.p, b.a, b.x, b.y, b.dbr, b.d, b.e, cycles );
					for ( size_t i = 0; i < fr.size(); i++ ) printf( " %06X=%02X", fr[ i ].addr, fr[ i ].val );
					printf( "\n    got  PC=%02X%04X S=%04X P=%02X A=%04X X=%04X Y=%04X DBR=%02X D=%04X E=%u cyc=%u wr:", cpu.m_PBR, cpu.m_PC, cpu.m_S, cpu.m_P, cpu.m_C, cpu.m_X, cpu.m_Y, cpu.m_DBR, cpu.m_D, cpu.m_E ? 1 : 0, took );
					for ( size_t i = 0; i < g_Writes.size(); i++ ) printf( " %06X=%02X", g_Writes[ i ].addr, g_Writes[ i ].val );
					printf( "\n" );
				}
			}
			if ( fAny )
				printf( "%02x.%c  %u/%u fail  (reg %u ram %u stray %u cyc %u)\n", op, mode ? 'e' : 'n', fAny, n, fReg, fRam, fStray, fCyc );
		}
	}
	printf( "total %llu tests, %llu failed\n", (unsigned long long)total, (unsigned long long)bad );
	return bad ? 1 : 0;
}
