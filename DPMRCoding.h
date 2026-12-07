/*
 *   Copyright (C) 2026 by Jonathan Naylor G4KLX
 *   Copyright (C) 2026 by Andy Taylor MW0MWZ
 *
 *   This program is free software; you can redistribute it and/or modify
 *   it under the terms of the GNU General Public License as published by
 *   the Free Software Foundation; either version 2 of the License, or
 *   (at your option) any later version.
 *
 *   This program is distributed in the hope that it will be useful,
 *   but WITHOUT ANY WARRANTY; without even the implied warranty of
 *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *   GNU General Public License for more details.
 *
 *   You should have received a copy of the GNU General Public License
 *   along with this program; if not, write to the Free Software
 *   Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
 */

#if !defined(DPMRCoding_H)
#define	DPMRCoding_H

#include "Defines.h"

#if defined(USE_DPMR)

#include <string>

class CDPMRCoding {
public:
	static bool decodeMI(const unsigned char* frame, unsigned int offset, unsigned char* info);
	static void encodeMI(const unsigned char* info, unsigned char* frame, unsigned int offset);

	static bool decodeCCH(const unsigned char* frame, unsigned char* info);
	static void encodeCCH(const unsigned char* info, unsigned char* frame);

	static bool decodeEnd(const unsigned char* frame, unsigned char* info);
	static void encodeEnd(const unsigned char* info, unsigned char* frame);

	static std::string idToString(unsigned int id);
	static bool stringToId(const std::string& text, unsigned int& id);

	static unsigned int idToNumber(unsigned int id);

	static unsigned int getChannelCode(unsigned int number);
	static unsigned int getChannelCodeNumber(unsigned int frequency);

	static unsigned int compareChannelCode(const unsigned char* bytes, unsigned int code);

	static unsigned char crc7(const unsigned char* bits, unsigned int length);
	static unsigned char crc8(const unsigned char* bits, unsigned int length);

private:
	static void hammingEncode(const unsigned char* data, unsigned int bytes, unsigned char* bits);
	static bool hammingDecode(const unsigned char* bits, unsigned int bytes, unsigned char* data);
	static void scramble(unsigned char* bits, unsigned int length);
	static void interleave(const unsigned char* in, unsigned char* out, unsigned int columns);
	static void deinterleave(const unsigned char* in, unsigned char* out, unsigned int columns);
};

#endif

#endif
