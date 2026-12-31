/*
   SCPU-EMU - CMD SuperCPU emulation for the C64/C128 using a RAD Expansion Unit
   Copyright (c) 2026 SCPU-EMU contributors

   The SuperCPU's 24-bit address space. Layout per VICE; see memory_map.h.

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
#include "memory_map.h"

CSuperCPUMemoryMap::CSuperCPUMemoryMap()
	: m_Bank0Accesses( 0 ), m_FastAccesses( 0 ),
	  m_Bank0( 0 ), m_SIMM( 0 ), m_ROM( 0 ), m_ROMLength( 0 )
{
	for ( u32 i = 0; i < SCPU_BANK1_SIZE; i++ )
		m_Bank1[ i ] = 0;
}

void CSuperCPUMemoryMap::setROM( const u8 *image, u32 length )
{
	m_ROM = image;
	m_ROMLength = ( length > SCPU_ROM_MAXSIZE ) ? SCPU_ROM_MAXSIZE : length;
}

void CSuperCPUMemoryMap::reset()
{
	m_Bank0Accesses = m_FastAccesses = 0;

	for ( u32 i = 0; i < SCPU_BANK1_SIZE; i++ )
		m_Bank1[ i ] = 0;
}

// $010000/$010001 on a v2 card are the two bank-0 SRAM bytes that sit UNDER
// the emulated 6510 port -- VICE's mem_store2/mem_read2 (scpu64mem.c) go to
// mem_sram[addr & 1] for both banks and never near pport_store. They are NOT
// the port: a bank-1 write here changes neither the latch nor the banking map,
// and a bank-1 read returns the raw byte even when the port reads back
// differently. K508: these used to forward to CC64Memory::read8/write8, i.e.
// the LIVE port, so a program keeping a buffer at the bottom of bank 1 (Super
// Galaxy Rescue 64's WORK frame at $010000) rewrote $00/$01 with its first two
// picture bytes every frame, pulled the DDR to zero, and died.
u8 CSuperCPUMemoryMap::readBank1Port( u16 offset )
{
	return m_Bank0 ? m_Bank0->m_RAM[ offset ] : 0xFF;
}

void CSuperCPUMemoryMap::writeBank1Port( u16 offset, u8 value )
{
	if ( m_Bank0 )
	{
		if ( m_Bank0->m_Mirror )
			m_Bank0->m_Mirror->onUnmirroredShadowWrite( offset );
		m_Bank0->m_RAM[ offset ] = value;
	}
}

// ---------------------------------------------------------------------------

// Everything ABOVE bank 0. Bank 0 itself is inlined in the header -- see the
// note there.
u8 CSuperCPUMemoryMap::readAbove( scpu_addr_t addr )
{
	// K518: gated like the bank-0 counters. "Cold out-of-line path" was the
	// assumption that left this unconditional; Galaxy Rescue runs its flush
	// program from banks 3-4 and reads high-bank data every frame (CODEX hot-
	// path review, 2026-12-29), so this was a dependent ldr/add/str on a
	// number the Pi never prints, on that game's hottest path.
	SCPU_COUNT_ACCESS( m_FastAccesses );

	if ( addr < 0x020000 )
		return m_Bank1[ addr - 0x010000 ];

	if ( addr >= SCPU_ROM_BASE )
	{
		if ( m_Bank0 ) m_Bank0->noteFastHalfCycles( 6 );
		if ( !m_ROMLength )
			return (u8)( addr >> 16 );			// no image fitted: open bus
		return m_ROM[ ( addr - SCPU_ROM_BASE ) % m_ROMLength ];
	}

	if ( addr >= SCPU_SIMM_WINDOW && addr < SCPU_SIMM_WINDOW + SCPU_SIMM_WINDOW_SZ )
	{
		if ( !m_SIMM || !m_SIMM->present() )
			return (u8)( addr >> 16 );
		const u32 offset = addr - SCPU_SIMM_WINDOW;
		if ( m_Bank0 ) m_Bank0->noteFastHalfCycles(
			m_SIMM->accessPenaltyHalfCycles( offset, false ) );
		return m_SIMM->read( offset );
	}

	// SuperRAM proper. Banks $02 upward map linearly onto the SIMM, and an
	// address beyond the fitted size aliases down -- which is how software
	// discovers how much is installed.
	if ( m_SIMM && m_SIMM->present() && m_SIMM->decodesMain( addr ) )
	{
		if ( m_Bank0 ) m_Bank0->noteFastHalfCycles(
			m_SIMM->accessPenaltyHalfCycles( addr, false ) );
		return m_SIMM->read( addr );
	}

	// K536: outside the configured aperture the real card returns its
	// read-ahead latch, not the bank byte (measured; see fast_ram.h).
	if ( m_SIMM && m_SIMM->present() && m_SIMM->measuredDecode() )
		return m_SIMM->openRead();

	// Nothing decodes here. A 65816 leaves the bank byte on the bus.
	return (u8)( addr >> 16 );
}

// Everything ABOVE bank 0; bank 0 is inlined in the header.
void CSuperCPUMemoryMap::writeAbove( scpu_addr_t addr, u8 value )
{
	SCPU_COUNT_ACCESS( m_FastAccesses );	// K518, see readAbove

	if ( addr < 0x020000 )
	{
		m_Bank1[ addr - 0x010000 ] = value;
		return;
	}

	if ( addr >= SCPU_ROM_BASE )
	{
		if ( m_Bank0 ) m_Bank0->noteFastHalfCycles( 6 );
		return;									// ROM: writes are discarded
	}

	if ( addr >= SCPU_SIMM_WINDOW && addr < SCPU_SIMM_WINDOW + SCPU_SIMM_WINDOW_SZ )
	{
		if ( m_Bank0 && !m_Bank0->simmWindowWritesEnabled() )
			return;
		if ( m_SIMM )
		{
			const u32 offset = addr - SCPU_SIMM_WINDOW;
			if ( m_Bank0 ) m_Bank0->noteFastHalfCycles(
				m_SIMM->accessPenaltyHalfCycles( offset, true ) );
			m_SIMM->write( offset, value );
		}
		return;
	}

	if ( m_SIMM && m_SIMM->present() && m_SIMM->decodesMain( addr ) )
	{
		if ( m_Bank0 ) m_Bank0->noteFastHalfCycles(
			m_SIMM->accessPenaltyHalfCycles( addr, true ) );
		m_SIMM->write( addr, value );
	}
	else if ( m_SIMM && m_SIMM->present() && m_SIMM->measuredDecode() )
		m_SIMM->openWrite( value );
}
