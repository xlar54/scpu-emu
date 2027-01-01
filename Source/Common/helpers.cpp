/*

  {_______            {_          {______
        {__          {_ __               {__
        {__         {_  {__               {__
     {__           {__   {__               {__
 {______          {__     {__              {__
       {__       {__       {__            {__   
         {_________         {______________		Expansion Unit
                
 RADExp - A framework for DMA interfacing with Commodore C64/C128 computers using a Raspberry Pi Zero 2 or 3A+/3B+
        - this file contains some code already used in Sidekick64
 Copyright (c) 2019-2022 Carsten Dachsbacher <frenetic@dachsbacher.de>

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

#include "helpers.h"

// file reading
int readFile( CLogger *logger, const char *DRIVE, const char *FILENAME, u8 *data, u32 *size, u32 maxSize )
{
	FATFS m_FileSystem;

	*size = 0;

	// mount file system
	if ( f_mount( &m_FileSystem, DRIVE, 1 ) != FR_OK )
		logger->Write( "RAD", LogPanic, "Cannot mount drive: %s", DRIVE );

	// get filesize. The result of f_stat has to be checked before info.fsize is
	// used: on failure it is uninitialised, and a garbage length here becomes a
	// wild read straight into the caller's buffer.
	FILINFO info;
	u32 result = f_stat( FILENAME, &info );
	if ( result != FR_OK )
	{
		logger->Write( "RAD", LogNotice, "Cannot stat file: %s", FILENAME );
		f_mount( 0, DRIVE, 0 );
		return 0;
	}

	u32 filesize = (u32)info.fsize;

	// Refuse anything that will not fit rather than overrunning the caller.
	// Without this a mis-named 128K SuperCPU ROM dropped in as kernal.rom would
	// scribble 120K past an 8K buffer and corrupt the firmware.
	if ( filesize > maxSize )
	{
		logger->Write( "RAD", LogError, "%s is %u bytes, buffer holds %u -- refused",
		               FILENAME, filesize, maxSize );
		f_mount( 0, DRIVE, 0 );
		return 0;
	}

	// open file
	FIL file;
	result = f_open( &file, FILENAME, FA_READ | FA_OPEN_EXISTING );
	if ( result != FR_OK )
	{
		logger->Write( "RAD", LogNotice, "Cannot open file: %s", FILENAME );

		if ( f_mount( 0, DRIVE, 0 ) != FR_OK )
			logger->Write( "RAD", LogPanic, "Cannot unmount drive: %s", DRIVE );

		return 0;
	}

	// read data in one big chunk
	u32 nBytesRead = 0;
	result = f_read( &file, data, filesize, &nBytesRead );

	int ok = 1;
	if ( result != FR_OK )
	{
		logger->Write( "RAD", LogError, "Read error on %s", FILENAME );
		ok = 0;
	} else
	if ( nBytesRead != filesize )
	{
		// A short read leaves the tail of the buffer holding whatever was there
		// before. Reporting success would hand the caller a half-filled ROM.
		logger->Write( "RAD", LogError, "Short read on %s: got %u of %u bytes",
		               FILENAME, nBytesRead, filesize );
		ok = 0;
	}

	if ( f_close( &file ) != FR_OK )
		logger->Write( "RAD", LogPanic, "Cannot close file" );

	// unmount file system
	if ( f_mount( 0, DRIVE, 0 ) != FR_OK )
		logger->Write( "RAD", LogPanic, "Cannot unmount drive: %s", DRIVE );

	if ( ok )
		*size = nBytesRead;

	return ok;
}

int getFileSize( CLogger *logger, const char *DRIVE, const char *FILENAME, u32 *size )
{
	FATFS m_FileSystem;

	// mount file system
	if ( f_mount( &m_FileSystem, DRIVE, 1 ) != FR_OK )
		logger->Write( "RAD", LogPanic, "Cannot mount drive: %s", DRIVE );

	// get filesize
	FILINFO info;
	u32 result = f_stat( FILENAME, &info );

	if ( result != FR_OK )
		return 0;

	*size = (u32)info.fsize;

	// unmount file system
	if ( f_mount( 0, DRIVE, 0 ) != FR_OK )
		logger->Write( "RAD", LogPanic, "Cannot unmount drive: %s", DRIVE );
	
	return 1;
}

// file writing
int writeFile( CLogger *logger, const char *DRIVE, const char *FILENAME, u8 *data, u32 size )
{
	FATFS m_FileSystem;

	// mount file system
	if ( f_mount( &m_FileSystem, DRIVE, 1 ) != FR_OK )
		logger->Write( "RAD", LogPanic, "Cannot mount drive: %s", DRIVE );

	// open file
	FIL file;
	u32 result = f_open( &file, FILENAME, FA_WRITE | FA_CREATE_ALWAYS );
	if ( result != FR_OK )
	{
		logger->Write( "RAD", LogNotice, "Cannot open file: %s", FILENAME );
		return 0;
	}

	// write data in one big chunk
	u32 nBytesWritten;
	result = f_write( &file, data, size, &nBytesWritten );

	if ( result != FR_OK )
		logger->Write( "RAD", LogError, "Write error" );

	if ( f_close( &file ) != FR_OK )
		logger->Write( "RAD", LogPanic, "Cannot close file" );

	// unmount file system
	if ( f_mount( 0, DRIVE, 0 ) != FR_OK )
		logger->Write( "RAD", LogPanic, "Cannot unmount drive: %s", DRIVE );

	// K573 (CODEX K572 review): a failed or SHORT write is a failure. A full
	// card returns FR_OK with fewer bytes written.
	return ( result == FR_OK && nBytesWritten == size ) ? 1 : 0;
}

