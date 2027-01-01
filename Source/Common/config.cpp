/*

  {_______            {_          {______
        {__          {_ __               {__
        {__         {_  {__               {__
     {__           {__   {__               {__
 {______          {__     {__              {__
       {__       {__       {__            {__   
         {_________         {______________		Expansion Unit
                
 RADExp - A framework for DMA interfacing with Commodore C64/C128 computers using a Raspberry Pi Zero 2 or 3A+/3B+
 Copyright (c) 2022 Carsten Dachsbacher <frenetic@dachsbacher.de>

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
#include <SDCard/emmc.h>
#include <fatfs/ff.h>
#include <circle/util.h>
#include "../Bus/RAD/lowlevel_arm64.h"
#include "config.h"
#include "../REU/reu.h"
#include "helpers.h"

int atoi( char* str )
{
	// The original accumulated digits found ANYWHERE in the string and ignored
	// '-' entirely, so "-3" parsed as 3: negative config values silently
	// became positive (CODEX review, 2026-08-18). Skip leading whitespace,
	// honour one sign, stop at the first non-digit. Well-formed positive
	// values parse identically. NOTE: the first attempt to land this fix died
	// on a string mismatch before writing anything, while its commit message
	// claimed success -- three subsequent builds were byte-identical before
	// the hash equality exposed it. Verify the diff, not the intention.
	int i = 0;
	while ( str[ i ] == ' ' || str[ i ] == '\t' ) i++;
	int sign = 1;
	if ( str[ i ] == '-' ) { sign = -1; i++; }
	else if ( str[ i ] == '+' ) i++;
	int res = 0;
	for ( ; str[ i ] >= '0' && str[ i ] <= '9'; i++ )
		res = res * 10 + str[ i ] - '0';
	return sign * res;
}

char *cfgPos;
char curLine[ 2048 ];

int getNextLine()
{
	memset( curLine, 0, 2048 );

	int sp = 0, ep = 0;
	while ( cfgPos[ ep ] != 0 && cfgPos[ ep ] != '\n' ) ep++;

	while ( sp < ep && ( cfgPos[ sp ] == ' ' || cfgPos[ sp ] == 9 ) ) sp++;

	// Strip a trailing CR explicitly rather than assuming one is present. The
	// original unconditionally dropped the last character, which is correct for
	// a CRLF file but silently truncates every line of an LF-only one -- an
	// awkward failure, because the file parses and the timings are just wrong.
	int len = ep - sp;
	if ( len > 0 && cfgPos[ sp + len - 1 ] == '\r' ) len--;

	// curLine is a fixed 2048-byte buffer, so a pathologically long line (or a
	// binary file handed to us by mistake, which has no newlines at all) must be
	// truncated rather than written past the end. One byte is reserved for the
	// terminator, which the memset above has already placed.
	if ( len > (int)sizeof( curLine ) - 1 )
		len = (int)sizeof( curLine ) - 1;

	strncpy( curLine, &cfgPos[ sp ], len );

	// Step over the newline only if we actually stopped on one. A file whose
	// last line runs right up to the terminating NUL would otherwise leave
	// cfgPos one byte past the end of the buffer, and the caller's
	// "while ( *cfgPos != 0 )" would read it.
	cfgPos = &cfgPos[ ep + ( cfgPos[ ep ] == '\n' ? 1 : 0 ) ];

	return ep - sp;
}

int timingValues[ TIMING_NAMES ] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };

int cfgCPUCore = SCPU_CFG_CORE_DEFAULT;
int cfgBootmap = SCPU_CFG_BOOTMAP_DEFAULT;
int cfgJiffyDOS = SCPU_CFG_JIFFYDOS_DEFAULT;
int cfgMirrorDisplayBytes = SCPU_CFG_MIRROR_DISPLAY_DEFAULT;
int cfgBootAnimation = 1;
int cfgMirrorHaltAfterS = 0;
int cfgMirrorD000Relocate = 1;
int cfgHeartbeat = 0;
int cfgNMIRetime = 1;
int cfgVectorReroute = 1;
int cfgIOStretch = 0;
int cfgNMINativeDefer = 1;
int cfgMirrorStretch = 0;
int cfgC128Mode = 0;
int cfgBusHaltAfterS = 0;
int cfgBusAccessSentinel = 0;
int cfgDisplayScrub = 0;
int cfgDisplayScrubMask = 1;
int cfgDisplayScrubPeriodS = 0;
int cfgVideoMode = SCPU_CFG_VIDEO_DEFAULT;
int cfgREUSize = REUSIZE_NONE;
int cfgRAMUnderIO = SCPU_CFG_RAM_UNDER_IO_DEFAULT;
int cfgVSPAimRead = 0;
int cfgVSPAimWrite = 0;
int cfgBAStall = SCPU_CFG_BA_STALL_DEFAULT;
int cfgBAStallMax = SCPU_CFG_BA_STALL_MAX_DEFAULT;
int cfgIECWindow = SCPU_CFG_IEC_WINDOW_DEFAULT;
int cfgHangWatch = SCPU_CFG_HANG_WATCH_DEFAULT;
int cfgRAMWatch = SCPU_CFG_RAM_WATCH_DEFAULT;
int cfgRAMWatch2 = SCPU_CFG_RAM_WATCH2_DEFAULT;
int cfgDiagMinimal = SCPU_CFG_DIAG_MINIMAL_DEFAULT;
int cfgVSPD011ShadowRead = 0;
int cfgVSPWriteLead = SCPU_CFG_VSP_WRITE_LEAD_DEFAULT;
int cfgVSPPlacementK501 = 1;
int cfgVSPTraceWindowOnly = 0;
int cfgMirrorDisplayChunk = 64;
int cfgMirrorIRQYield = 1;
int cfgMirrorActiveAhead = 1;
int cfgBAWriteGrace = 1;
int cfgIRQRingDetail = 0;
int cfgMirrorBackPriority = 1;
int cfgIECScreenThrough = 1;
int cfgCIA1ReadConfirm = 1;
int cfgRAMDump = 0;
int cfgIECTimedAlign = 1;
int cfgCIA2PollFine = 1;
int cfgMirrorPollCap = 20;
int cfgMirrorPace = 32;
int cfgTurboCredit = 4;
int cfgColourPost = 1;
int cfgTurboVICSettle = 0;

char cfg[ 65536 ];

int readConfig( CLogger *logger, const char *DRIVE, const char *FILENAME )
{
	u32 cfgBytes;
	memset( cfg, 0, 65536 );
	memset( timingValues, 0, sizeof timingValues );

	// A missing file or missing key means built-in defaults, even if this
	// function is called again after an earlier configuration. In particular,
	// JIFFYDOS 0 must not leak into a later parse with no JIFFYDOS line.
	cfgCPUCore = SCPU_CFG_CORE_DEFAULT;
	cfgBootmap = SCPU_CFG_BOOTMAP_DEFAULT;
	cfgJiffyDOS = SCPU_CFG_JIFFYDOS_DEFAULT;
	cfgMirrorDisplayBytes = SCPU_CFG_MIRROR_DISPLAY_DEFAULT;
	cfgBootAnimation = 1;
	cfgMirrorHaltAfterS = 0;
	cfgMirrorD000Relocate = 1;
	cfgHeartbeat = 0;
	cfgNMIRetime = 1;
	cfgVectorReroute = 1;
	cfgIOStretch = 0;
	cfgNMINativeDefer = 1;
	cfgMirrorStretch = 0;
	cfgC128Mode = 0;
	cfgBusHaltAfterS = 0;
	cfgBusAccessSentinel = 0;
	cfgDisplayScrub = 0;
	cfgREUSize = REUSIZE_NONE;
	cfgDisplayScrubMask = 1;
	cfgDisplayScrubPeriodS = 0;
	cfgVideoMode = SCPU_CFG_VIDEO_DEFAULT;
	cfgRAMUnderIO = SCPU_CFG_RAM_UNDER_IO_DEFAULT;
	cfgVSPAimRead = 0;
	cfgVSPAimWrite = 0;
	cfgBAStall = SCPU_CFG_BA_STALL_DEFAULT;
	cfgBAStallMax = SCPU_CFG_BA_STALL_MAX_DEFAULT;
	cfgIECWindow = SCPU_CFG_IEC_WINDOW_DEFAULT;
	cfgHangWatch = SCPU_CFG_HANG_WATCH_DEFAULT;
	cfgRAMWatch = SCPU_CFG_RAM_WATCH_DEFAULT;
	cfgRAMWatch2 = SCPU_CFG_RAM_WATCH2_DEFAULT;
	cfgDiagMinimal = SCPU_CFG_DIAG_MINIMAL_DEFAULT;
	cfgVSPD011ShadowRead = 0;
	cfgVSPWriteLead = SCPU_CFG_VSP_WRITE_LEAD_DEFAULT;
	cfgVSPPlacementK501 = 1;
	cfgVSPTraceWindowOnly = 0;
	cfgMirrorDisplayChunk = 64;
	cfgMirrorIRQYield = 1;
	cfgMirrorActiveAhead = 1;
	cfgBAWriteGrace = 1;
	cfgIRQRingDetail = 0;
	cfgMirrorBackPriority = 1;
	cfgIECScreenThrough = 1;
	cfgCIA1ReadConfirm = 1;
	cfgRAMDump = 0;
	cfgIECTimedAlign = 1;
	cfgCIA2PollFine = 1;
	cfgMirrorPollCap = 20;
	cfgMirrorPace = 32;
	cfgTurboCredit = 4;
	cfgColourPost = 1;
	cfgTurboVICSettle = 0;

	// Leave a byte spare so cfg is always NUL-terminated for the line scanner.
	if ( !readFile( logger, DRIVE, FILENAME, (u8*)cfg, &cfgBytes, sizeof( cfg ) - 1 ) )
		return 0;

	cfgPos = cfg;

	bool cpuCoreSeen = false;
	bool bootmapSeen = false;
	bool jiffyDOSSeen = false;
	bool mirrorDisplaySeen = false;
	bool bootAnimSeen = false;
	bool relocSeen = false;
	bool heartbeatSeen = false;
	bool nmiRetimeSeen = false;
	bool rerouteSeen = false;
	bool ioStretchSeen = false;
	bool nmiDeferSeen = false;
	bool mirrorStretchSeen = false;
	bool c128ModeSeen = false;
	bool busHaltSeen = false;
	bool busAccessSentinelSeen = false;
	bool displayScrubSeen = false;
	bool displayScrubMaskSeen = false;
	bool displayScrubPeriodSeen = false;
	bool videoModeSeen = false;
	bool reuSizeSeen = false;
	bool ramUnderIOSeen = false;
	bool vspAimReadSeen = false;
	bool vspAimWriteSeen = false;
	bool baStallSeen = false;
	bool baStallMaxSeen = false;
	bool iecWindowSeen = false;
	bool hangWatchSeen = false;
	bool ramWatchSeen = false;
	bool ramWatch2Seen = false;
	bool diagMinimalSeen = false;
	bool vspD011ShadowReadSeen = false;
	bool vspWriteLeadSeen = false;
	bool vspPlacementK501Seen = false;
	bool vspTraceWindowOnlySeen = false;
	bool mirrorChunkSeen = false, mirrorIRQYieldSeen = false, mirrorAheadSeen = false;
	bool baWriteGraceSeen = false;
	bool irqRingDetailSeen = false;
	bool backPrioritySeen = false;
	bool iecScreenSeen = false;
	bool cia1ConfirmSeen = false;
	bool iecAlignSeen = false;
	bool cia2PollSeen = false;
	bool pollCapSeen = false;
	bool mirrorPaceSeen = false, turboCreditSeen = false;
	bool colourPostSeen = false, turboVICSettleSeen = false;

	while ( *cfgPos != 0 )
	{
		if ( getNextLine() && curLine[ 0 ] )
		{
			char *rest = 0;
			char *ptr = strtok_r( curLine, " \t", &rest );

			if ( ptr )
			{
					// RAD also parsed a STARTUP key here to select an REU or GeoRAM
					// size. SCPU-EMU emulates neither, so that block is gone -- it also
					// used the result of strtok_r without a null check, which a
					// truncated STARTUP line would have crashed on.

				for ( int i = 0; i < TIMING_NAMES; i++ )
					if ( strcmp( ptr, timingNames[ i ] ) == 0 && ( ptr = strtok_r( 0, "\"", &rest ) ) )
					{
						timingValues[ i ] = atoi( ptr );
						if ( i == 21 ) cpuCoreSeen = true;
						if ( i == 22 ) bootmapSeen = true;
						if ( i == 23 ) jiffyDOSSeen = true;
						if ( i == 24 ) mirrorDisplaySeen = true;
						if ( i == 26 ) bootAnimSeen = true;
						if ( i == 28 ) relocSeen = true;
						if ( i == 29 ) heartbeatSeen = true;
						if ( i == 30 ) nmiRetimeSeen = true;
						if ( i == 31 ) rerouteSeen = true;
						if ( i == 32 ) ioStretchSeen = true;
						if ( i == 33 ) nmiDeferSeen = true;
						if ( i == 34 ) mirrorStretchSeen = true;
						if ( i == 35 ) c128ModeSeen = true;
						if ( i == 36 ) busHaltSeen = true;
						if ( i == 37 ) busAccessSentinelSeen = true;
						if ( i == 38 ) displayScrubSeen = true;
						if ( i == 39 ) displayScrubMaskSeen = true;
						if ( i == 40 ) displayScrubPeriodSeen = true;
						if ( i == 41 ) videoModeSeen = true;
						if ( i == 42 ) reuSizeSeen = true;
						if ( i == 43 ) ramUnderIOSeen = true;
						if ( i == 44 ) vspAimReadSeen = true;
						if ( i == 45 ) vspAimWriteSeen = true;
						if ( i == 46 ) baStallSeen = true;
						if ( i == 47 ) baStallMaxSeen = true;
						if ( i == 48 ) iecWindowSeen = true;
						if ( i == 49 ) hangWatchSeen = true;
						if ( i == 50 ) ramWatchSeen = true;
						if ( i == 51 ) ramWatch2Seen = true;
						if ( i == 52 ) diagMinimalSeen = true;
						if ( i == 53 ) vspD011ShadowReadSeen = true;
						if ( i == 54 ) vspWriteLeadSeen = true;
						if ( i == 55 ) vspPlacementK501Seen = true;
						if ( i == 56 ) vspTraceWindowOnlySeen = true;
						if ( i == 57 ) mirrorChunkSeen = true;
						if ( i == 58 ) mirrorIRQYieldSeen = true;
						if ( i == 59 ) mirrorAheadSeen = true;
						if ( i == 60 ) baWriteGraceSeen = true;
						if ( i == 61 ) irqRingDetailSeen = true;
						if ( i == 62 ) backPrioritySeen = true;
						if ( i == 63 ) iecScreenSeen = true;
						if ( i == 64 ) cia1ConfirmSeen = true;
						if ( i == 66 ) iecAlignSeen = true;
						if ( i == 67 ) cia2PollSeen = true;
						if ( i == 68 ) pollCapSeen = true;
						if ( i == 69 ) mirrorPaceSeen = true;
						if ( i == 70 ) turboCreditSeen = true;
						if ( i == 71 ) colourPostSeen = true;
						if ( i == 72 ) turboVICSettleSeen = true;
						while ( *ptr == '\t' || *ptr == ' ' ) ptr++;
					#ifdef DEBUG_OUT
						logger->Write( "RaspiMenu", LogNotice, "  %s >%d< (%s)", timingNames[ i ], timingValues[ i ], ptr );
					#endif
						break;
					}
			}
		}
	}

	if ( timingValues[ 0 ] ) WAIT_FOR_SIGNALS = timingValues[ 0 ];
	if ( timingValues[ 1 ] ) WAIT_CYCLE_READ = timingValues[ 1 ];
	if ( timingValues[ 2 ] ) WAIT_CYCLE_WRITEDATA = timingValues[ 2 ];
	if ( timingValues[ 3 ] ) WAIT_CYCLE_READ_BADLINE = timingValues[ 3 ];
	if ( timingValues[ 4 ] ) WAIT_CYCLE_READ_VIC2 = timingValues[ 4 ];
	if ( timingValues[ 5 ] ) WAIT_CYCLE_WRITEDATA_VIC2 = timingValues[ 5 ];
	if ( timingValues[ 6 ] ) WAIT_CYCLE_MULTIPLEXER = timingValues[ 6 ];
	if ( timingValues[ 7 ] ) WAIT_CYCLE_MULTIPLEXER_VIC2 = timingValues[ 7 ];
	if ( timingValues[ 8 ] ) WAIT_TRIGGER_DMA = timingValues[ 8 ];
	if ( timingValues[ 9 ] ) WAIT_RELEASE_DMA = timingValues[ 9 ];

	if ( timingValues[ 10 ] ) TIMING_OFFSET_CBTD = timingValues[ 10 ];
	if ( timingValues[ 11 ] ) TIMING_DATA_HOLD = timingValues[ 11 ];
	if ( timingValues[ 12 ] ) TIMING_TRIGGER_DMA = timingValues[ 12 ];
	if ( timingValues[ 13 ] ) TIMING_ENABLE_ADDRLATCH = timingValues[ 13 ];
	if ( timingValues[ 14 ] ) TIMING_READ_BA_WRITING = timingValues[ 14 ];
	if ( timingValues[ 15 ] ) TIMING_ENABLE_RWOUT_ADDR_LATCH_WRITING = timingValues[ 15 ];
	if ( timingValues[ 16 ] ) TIMING_ENABLE_DATA_WRITING = timingValues[ 16 ];
	if ( timingValues[ 17 ] ) TIMING_BA_SIGNAL_AVAIL = timingValues[ 17 ];

	if ( timingValues[ 18 ] ) CACHING_L1_WINDOW_KB = timingValues[ 18 ];
	if ( timingValues[ 19 ] ) CACHING_L2_OFFSET_KB = timingValues[ 19 ];
	if ( timingValues[ 20 ] ) CACHING_L2_PRELOADS_PER_CYCLE = timingValues[ 20 ];

	// CPU_CORE is the one key where 0 is a meaningful value rather than
	// "unset", so it cannot use the "if non-zero" idiom above. A line reading
	// CPU_CORE 0 has to be able to select the 6502.
	if ( cpuCoreSeen )
		cfgCPUCore = ( timingValues[ 21 ] != 0 ) ? SCPU_CFG_CORE_65816 : SCPU_CFG_CORE_6502;

	// Same reasoning: BOOTMAP 0 has to be able to turn it off.
	if ( bootmapSeen )
		cfgBootmap = ( timingValues[ 22 ] != 0 ) ? 1 : 0;

	// JIFFYDOS is a physical-switch replacement, so 0 and 1 are both explicit
	// values. It defaults on when the key is absent.
	if ( jiffyDOSSeen )
		cfgJiffyDOS = ( timingValues[ 23 ] != 0 ) ? 1 : 0;

	// A byte count, not a flag: 0 means border-only mirroring.
	if ( mirrorDisplaySeen && timingValues[ 24 ] >= 0 )
		cfgMirrorDisplayBytes = timingValues[ 24 ];

	if ( timingValues[ 25 ] ) WAIT_CYCLE_READ_SID = timingValues[ 25 ];

	// A flag, not a timing: explicit 0 disables, anything else enables.
	if ( bootAnimSeen )
		cfgBootAnimation = ( timingValues[ 26 ] != 0 ) ? 1 : 0;

	if ( timingValues[ 27 ] > 0 ) cfgMirrorHaltAfterS = timingValues[ 27 ];

	// A flag: MIRROR_D000_RELOCATE 0 must be able to switch relocation off.
	if ( relocSeen )
		cfgMirrorD000Relocate = ( timingValues[ 28 ] != 0 ) ? 1 : 0;

	// A flag, default off: HEARTBEAT 1 turns the per-second line on.
	if ( heartbeatSeen )
		cfgHeartbeat = ( timingValues[ 29 ] != 0 ) ? 1 : 0;

	// A flag, default on: NMI_RETIME 0 restores sampled-line delivery.
	if ( nmiRetimeSeen )
		cfgNMIRetime = ( timingValues[ 30 ] != 0 ) ? 1 : 0;

	// A flag, default on: VECTOR_REROUTE 0 fetches vectors from the C64 map.
	if ( rerouteSeen )
		cfgVectorReroute = ( timingValues[ 31 ] != 0 ) ? 1 : 0;

	// A flag, default off on RAD: the physical access already consumes its bus
	// time in wall-clock cycles, so charging the full delay again double-bills
	// I/O-heavy software. IO_STRETCH 1 remains available for model comparison.
	if ( ioStretchSeen )
		cfgIOStretch = ( timingValues[ 32 ] != 0 ) ? 1 : 0;

	if ( nmiDeferSeen )
		cfgNMINativeDefer = ( timingValues[ 33 ] != 0 ) ? 1 : 0;

	if ( mirrorStretchSeen )
		cfgMirrorStretch = ( timingValues[ 34 ] != 0 ) ? 1 : 0;

	if ( c128ModeSeen )
	{
		cfgC128Mode = timingValues[ 35 ];
		if ( cfgC128Mode < 0 || cfgC128Mode > 2 ) cfgC128Mode = 0;
	}

	if ( busHaltSeen && timingValues[ 36 ] > 0 )
		cfgBusHaltAfterS = timingValues[ 36 ];

	if ( busAccessSentinelSeen )
	{
		cfgBusAccessSentinel = timingValues[ 37 ];
		if ( cfgBusAccessSentinel < 0 || cfgBusAccessSentinel > 13 )
			cfgBusAccessSentinel = 0;
	}

	if ( displayScrubSeen )
		cfgDisplayScrub = timingValues[ 38 ] != 0 ? 1 : 0;
	if ( displayScrubMaskSeen )
		cfgDisplayScrubMask = timingValues[ 39 ] != 0 ? 1 : 0;
	if ( displayScrubPeriodSeen && timingValues[ 40 ] > 0 )
		cfgDisplayScrubPeriodS = timingValues[ 40 ];

	// Accept the two planned picture sources, but fall back to the existing
	// console path for malformed values. Nothing consumes this value in the
	// stage-1 baseline, so VIDEO_MODE 0 is behaviourally identical to master.
	if ( videoModeSeen )
	{
		cfgVideoMode = timingValues[ 41 ];
		if ( cfgVideoMode < SCPU_CFG_VIDEO_CONSOLE
		     || cfgVideoMode > SCPU_CFG_VIDEO_VDC )
			cfgVideoMode = SCPU_CFG_VIDEO_DEFAULT;
	}

	// An out-of-range REUSIZE selects no unit rather than the nearest valid
	// size. A machine that silently has a DIFFERENT REU from the one asked for
	// is harder to diagnose than one that plainly has none.
	if ( reuSizeSeen )
	{
		cfgREUSize = timingValues[ 42 ];
		if ( cfgREUSize < REUSIZE_NONE || cfgREUSize > REUSIZE_16MB )
			cfgREUSize = REUSIZE_NONE;
	}

	if ( ramUnderIOSeen )
	{
		cfgRAMUnderIO = timingValues[ 43 ];
		if ( cfgRAMUnderIO < SCPU_CFG_RAM_UNDER_IO_OFF
		     || cfgRAMUnderIO > SCPU_CFG_RAM_UNDER_IO_AUTO )
			cfgRAMUnderIO = SCPU_CFG_RAM_UNDER_IO_DEFAULT;
	}

	// Out-of-range aims clamp to ZERO rather than the nearest bound: a wild
	// value in a diagnostic knob should behave like the knob absent, not like
	// its extreme.
	if ( vspAimReadSeen )
	{
		cfgVSPAimRead = timingValues[ 44 ];
		if ( cfgVSPAimRead < -6 || cfgVSPAimRead > 6 ) cfgVSPAimRead = 0;
	}
	if ( vspAimWriteSeen )
	{
		cfgVSPAimWrite = timingValues[ 45 ];
		if ( cfgVSPAimWrite < -6 || cfgVSPAimWrite > 6 ) cfgVSPAimWrite = 0;
	}

	// A MODE, so 0 is meaningful and cannot use the "if non-zero" idiom. An
	// out-of-range value falls back to the default rather than to off: BA_STALL
	// 0 is a diagnostic state in which Mario hangs, and a typo must not select
	// it silently.
	if ( baStallSeen )
	{
		cfgBAStall = timingValues[ 46 ];
		if ( cfgBAStall < 0 || cfgBAStall > 2 )
			cfgBAStall = SCPU_CFG_BA_STALL_DEFAULT;
	}
	// A cycle count. 80 is the top because RAD_BA_STALL_CEILING clamps there;
	// the same range is enforced in CSuperCPU::setBAStall, which is the setter
	// every caller goes through, including the tests.
	if ( baStallMaxSeen )
	{
		cfgBAStallMax = timingValues[ 47 ];
		if ( cfgBAStallMax < 8 || cfgBAStallMax > 80 )
			cfgBAStallMax = SCPU_CFG_BA_STALL_MAX_DEFAULT;
	}
	// Also a MODE: 0 is the legacy predicate and a typo must not select it,
	// because mode 0 is the state in which a game that never touches the drive
	// holds the serial window armed 98% of the time.
	if ( iecWindowSeen )
	{
		cfgIECWindow = timingValues[ 48 ];
		if ( cfgIECWindow < 0 || cfgIECWindow > 2 )
			cfgIECWindow = SCPU_CFG_IEC_WINDOW_DEFAULT;
	}
	// A diagnostic switch, so an out-of-range value means OFF rather than the
	// default: unlike BA_STALL there is no emulated behaviour behind it, and a
	// typo must not silently re-arm an instrument the operator was disabling.
	if ( hangWatchSeen )
		cfgHangWatch = ( timingValues[ 49 ] == 1 ) ? 1 : 0;
	// A 16-bit address. Out of range DISARMS rather than clamping: a clamped
	// watch address would log a different byte than the one asked for, and a
	// post-mortem that names the wrong address is worse than an empty one.
	if ( ramWatchSeen )
	{
		cfgRAMWatch = timingValues[ 50 ];
		if ( cfgRAMWatch < 0 || cfgRAMWatch > 0xFFFF ) cfgRAMWatch = 0;
	}
	if ( ramWatch2Seen )
	{
		cfgRAMWatch2 = timingValues[ 51 ];
		if ( cfgRAMWatch2 < 0 || cfgRAMWatch2 > 0xFFFF ) cfgRAMWatch2 = 0;
	}
	// Only the exact value 1 selects minimal mode, and the SAFE direction here
	// is the opposite of HANG_WATCH's: a typo must not silently DISARM an
	// instrument while the hang is open, so anything that is not 1 keeps
	// everything on.
	if ( diagMinimalSeen )
		cfgDiagMinimal = ( timingValues[ 52 ] == 1 ) ? 1 : 0;
	// Exact value 1 only, like DIAG_MINIMAL: a typo must not switch a read path
	// on. The safe direction is the physical read.
	if ( vspD011ShadowReadSeen )
		cfgVSPD011ShadowRead = ( timingValues[ 53 ] == 1 ) ? 1 : 0;
	// A quantity with a measured default, like BA_STALL_MAX: out of range falls
	// back to the default, not to 0, because 0 is the placement that flickers.
	if ( vspWriteLeadSeen )
	{
		cfgVSPWriteLead = timingValues[ 54 ];
		if ( cfgVSPWriteLead < 0 || cfgVSPWriteLead > 3 )
			cfgVSPWriteLead = SCPU_CFG_VSP_WRITE_LEAD_DEFAULT;
	}
	// Exact 0 selects the old placement; anything else keeps the new one.
	if ( vspPlacementK501Seen )
		cfgVSPPlacementK501 = ( timingValues[ 55 ] == 0 ) ? 0 : 1;
	if ( vspTraceWindowOnlySeen )
		cfgVSPTraceWindowOnly = ( timingValues[ 56 ] == 1 ) ? 1 : 0;

	// K510. The chunk is a byte count clamped to the physical burst (1..64);
	// the two flags must be able to switch their feature off with an explicit 0.
	if ( mirrorChunkSeen && timingValues[ 57 ] >= 1 )
		cfgMirrorDisplayChunk = timingValues[ 57 ] > 64 ? 64 : timingValues[ 57 ];
	if ( mirrorIRQYieldSeen )
		cfgMirrorIRQYield = ( timingValues[ 58 ] != 0 ) ? 1 : 0;
	if ( mirrorAheadSeen )
		cfgMirrorActiveAhead = ( timingValues[ 59 ] != 0 ) ? 1 : 0;
	// K514. Exact 0 switches the window off; anything else keeps the fix, the
	// same direction as VSP_PLACEMENT_K501: a typo must not restore a stall.
	if ( baWriteGraceSeen )
		cfgBAWriteGrace = ( timingValues[ 60 ] == 0 ) ? 0 : 1;
	if ( irqRingDetailSeen )
		cfgIRQRingDetail = ( timingValues[ 61 ] == 1 ) ? 1 : 0;
	if ( backPrioritySeen )
		cfgMirrorBackPriority = ( timingValues[ 62 ] == 0 ) ? 0 : 1;
	if ( iecScreenSeen )
		cfgIECScreenThrough = ( timingValues[ 63 ] == 0 ) ? 0 : 1;
	if ( cia1ConfirmSeen )
		cfgCIA1ReadConfirm = ( timingValues[ 64 ] == 0 ) ? 0 : 1;
	cfgRAMDump = ( timingValues[ 65 ] == 1 ) ? 1 : 0;
	if ( iecAlignSeen )
		cfgIECTimedAlign = ( timingValues[ 66 ] == 0 ) ? 0 : 1;
	if ( cia2PollSeen )
		cfgCIA2PollFine = ( timingValues[ 67 ] == 0 ) ? 0 : 1;
	if ( pollCapSeen )
		cfgMirrorPollCap = timingValues[ 68 ] < 0 ? 0 : ( timingValues[ 68 ] > 64 ? 64 : timingValues[ 68 ] );
	if ( mirrorPaceSeen )
		cfgMirrorPace = timingValues[ 69 ] < 0 ? 0 : ( timingValues[ 69 ] > 1024 ? 1024 : timingValues[ 69 ] );
	if ( turboCreditSeen )
		cfgTurboCredit = timingValues[ 70 ] < 0 ? 0 : ( timingValues[ 70 ] > 64 ? 64 : timingValues[ 70 ] );
	if ( colourPostSeen )
		cfgColourPost = ( timingValues[ 71 ] == 0 ) ? 0 : 1;
	if ( turboVICSettleSeen )
		cfgTurboVICSettle = ( timingValues[ 72 ] == 1 ) ? 1 : 0;

	return 1;
}
