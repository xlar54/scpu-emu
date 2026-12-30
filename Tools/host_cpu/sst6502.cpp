/*
   SCPU-EMU - CM6502 against the SingleStepTests NMOS 6502 vectors.

   Usage: sst6502 <dir with XX.bin> [-v N] [opcode-hex ...]
   Vectors from https://github.com/SingleStepTests/65x02 (6502/v1), converted
   to registers + RAM + cycle count. Same comparison as sst816.cpp.

   Copyright (c) 2026 SCPU-EMU contributors, GPLv3 -- see m6502.h.
*/
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vector>
#include "Source/CPU/M6502/m6502.h"

struct Regs { u16 pc; u8 s, a, x, y, p; };
struct Cell { u16 addr; u8 val; };
static u8 g_Mem[ 65536 ];
static std::vector<Cell> g_Writes;

class CBus : public ICpuBus
{
public:
	u8 read8( scpu_addr_t a ) override { return g_Mem[ a & 0xFFFF ]; }
	void write8( scpu_addr_t a, u8 v ) override { g_Mem[ a & 0xFFFF ] = v; g_Writes.push_back( Cell{ (u16)a, v } ); }
	bool irqAsserted() override { return false; }
	bool nmiAsserted() override { return false; }
};
static const u8 *rdRegs( const u8 *p, Regs &r )
{ r.pc = (u16)( p[0] | p[1] << 8 ); r.s = p[2]; r.a = p[3]; r.x = p[4]; r.y = p[5]; r.p = p[6]; return p + 7; }
static const u8 *rdRam( const u8 *p, std::vector<Cell> &c )
{
	const u32 n = (u32)( p[0] | p[1] << 8 ); p += 2; c.resize( n );
	for ( u32 i = 0; i < n; i++, p += 3 ) { c[ i ].addr = (u16)( p[0] | p[1] << 8 ); c[ i ].val = p[2]; }
	return p;
}
int main( int argc, char **argv )
{
	if ( argc < 2 ) return 2;
	u32 verbose = 0; bool want[ 256 ] = {}; bool any = false;
	for ( int i = 2; i < argc; i++ )
	{
		if ( !strcmp( argv[ i ], "-v" ) && i + 1 < argc ) { verbose = (u32)atoi( argv[ ++i ] ); continue; }
		want[ strtoul( argv[ i ], 0, 16 ) & 0xFF ] = true; any = true;
	}
	CBus bus; CM6502 cpu; cpu.attachBus( &bus );
	u64 total = 0, bad = 0;
	for ( u32 op = 0; op < 256; op++ )
	{
		if ( any && !want[ op ] ) continue;
		char path[ 512 ]; snprintf( path, sizeof path, "%s/%02x.bin", argv[ 1 ], op );
		FILE *f = fopen( path, "rb" ); if ( !f ) continue;
		fseek( f, 0, SEEK_END ); const long sz = ftell( f ); fseek( f, 0, SEEK_SET );
		std::vector<u8> buf( (size_t)sz );
		if ( fread( buf.data(), 1, (size_t)sz, f ) != (size_t)sz ) { fclose( f ); continue; }
		fclose( f );
		const u8 *p = buf.data();
		const u32 n = (u32)p[0] | (u32)p[1] << 8 | (u32)p[2] << 16 | (u32)p[3] << 24; p += 4;
		u32 fReg = 0, fRam = 0, fCyc = 0, fAny = 0, shown = 0;
		std::vector<Cell> ir, fr;
		for ( u32 t = 0; t < n; t++ )
		{
			Regs a, b;
			p = rdRegs( p, a ); p = rdRam( p, ir ); p = rdRegs( p, b ); p = rdRam( p, fr );
			const u32 cycles = (u32)( p[0] | p[1] << 8 ); p += 2;
			memset( g_Mem, 0, sizeof g_Mem );
			cpu.reset();
			for ( size_t i = 0; i < ir.size(); i++ ) g_Mem[ ir[ i ].addr ] = ir[ i ].val;
			cpu.m_A = a.a; cpu.m_X = a.x; cpu.m_Y = a.y; cpu.m_S = a.s; cpu.m_P = a.p; cpu.m_PC = a.pc;
			g_Writes.clear();
			const u32 took = cpu.step();
			// P bits 4/5 are not live register bits on this core.
			const bool regOK = cpu.m_A == b.a && cpu.m_X == b.x && cpu.m_Y == b.y && cpu.m_S == b.s
			                && cpu.m_PC == b.pc && ( cpu.m_P | 0x30 ) == ( b.p | 0x30 );
			bool ramOK = true;
			for ( size_t i = 0; i < fr.size(); i++ ) if ( g_Mem[ fr[ i ].addr ] != fr[ i ].val ) ramOK = false;
			const bool cycOK = took == cycles;
			total++;
			if ( !regOK ) fReg++;
			if ( !ramOK ) fRam++;
			if ( !cycOK ) fCyc++;
			if ( regOK && ramOK && cycOK ) continue;
			fAny++; bad++;
			if ( shown++ < verbose )
			{
				printf( "  %02x #%u%s%s%s\n    init PC=%04X S=%02X A=%02X X=%02X Y=%02X P=%02X ram:", op, t + 1, regOK ? "" : " REG", ramOK ? "" : " RAM", cycOK ? "" : " CYC", a.pc, a.s, a.a, a.x, a.y, a.p );
				for ( size_t i = 0; i < ir.size(); i++ ) printf( " %04X=%02X", ir[ i ].addr, ir[ i ].val );
				printf( "\n    want PC=%04X S=%02X A=%02X X=%02X Y=%02X P=%02X cyc=%u ram:", b.pc, b.s, b.a, b.x, b.y, b.p, cycles );
				for ( size_t i = 0; i < fr.size(); i++ ) printf( " %04X=%02X", fr[ i ].addr, fr[ i ].val );
				printf( "\n    got  PC=%04X S=%02X A=%02X X=%02X Y=%02X P=%02X cyc=%u wr:", cpu.m_PC, cpu.m_S, cpu.m_A, cpu.m_X, cpu.m_Y, cpu.m_P, took );
				for ( size_t i = 0; i < g_Writes.size(); i++ ) printf( " %04X=%02X", g_Writes[ i ].addr, g_Writes[ i ].val );
				printf( "\n" );
			}
		}
		if ( fAny ) printf( "%02x  %u/%u fail  (reg %u ram %u cyc %u)\n", op, fAny, n, fReg, fRam, fCyc );
	}
	printf( "total %llu tests, %llu failed\n", (unsigned long long)total, (unsigned long long)bad );
	return bad ? 1 : 0;
}
