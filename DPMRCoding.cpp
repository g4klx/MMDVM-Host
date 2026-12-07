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

#include "DPMRCoding.h"
#include "DPMRDefines.h"

#if defined(USE_DPMR)

#include <cstdio>
#include <cassert>
#include <cstring>

// Clause 6.1.5.1, table 6.1
const unsigned int CHANNEL_CODES[DPMR_CC_COUNT] = {
	0x575F77U, 0x577577U, 0x57DD75U, 0x57F775U, 0x55577DU, 0x557D7DU, 0x55D57FU, 0x55FF7FU,
	0x5F555FU, 0x5F7F5FU, 0x5FD75DU, 0x5FFD5DU, 0x5D5D55U, 0x5D7755U, 0x5DDF57U, 0x5DF557U,
	0x775DD7U, 0x7777D7U, 0x77DFD5U, 0x77F5D5U, 0x7555DDU, 0x757FDDU, 0x75D7DFU, 0x75FDDFU,
	0x7F57FFU, 0x7F7DFFU, 0x7FD5FDU, 0x7FFFFDU, 0x7D5FF5U, 0x7D75F5U, 0x7DDDF7U, 0x7DF7F7U,
	0xD755F7U, 0xD77FF7U, 0xD7D7F5U, 0xD7FDF5U, 0xD55DFDU, 0xD577FDU, 0xD5DFFFU, 0xD5F5FFU,
	0xDF5FDFU, 0xDF75DFU, 0xDFDDDDU, 0xDFF7DDU, 0xDD57D5U, 0xDD7DD5U, 0xDDD5D7U, 0xDDFFD7U,
	0xF75757U, 0xF77D57U, 0xF7D555U, 0xF7FF55U, 0xF55F5DU, 0xF5755DU, 0xF5DD5FU, 0xF5F75FU,
	0xFF5D7FU, 0xFF777FU, 0xFFDF7DU, 0xFFF57DU, 0xFD5575U, 0xFD7F75U, 0xFDD777U, 0xFDFD77U};

// Clause 7.2
const unsigned char HAMMING_PARITY[] = {0x0EU, 0x07U, 0x0AU, 0x05U, 0x0BU, 0x0CU, 0x06U, 0x03U};

// Annex A
const unsigned int ID_WEIGHTS[] = {1464100U, 146410U, 14641U, 1331U, 121U, 11U, 1U};

const unsigned int MI_BITS  = 120U;
const unsigned int CCH_BITS = 72U;
const unsigned int END_BITS = 72U;

static void readBits(const unsigned char* bytes, unsigned int offset, unsigned char* bits, unsigned int length)
{
	for (unsigned int i = 0U; i < length; i++) {
		unsigned int n = offset + i;
		bits[i] = (bytes[n >> 3] >> (7U - (n & 7U))) & 0x01U;
	}
}

static void writeBits(const unsigned char* bits, unsigned char* bytes, unsigned int offset, unsigned int length)
{
	for (unsigned int i = 0U; i < length; i++) {
		unsigned int n = offset + i;
		unsigned char mask = 0x80U >> (n & 7U);
		if (bits[i] != 0U)
			bytes[n >> 3] |= mask;
		else
			bytes[n >> 3] &= ~mask;
	}
}

static unsigned char crc(const unsigned char* bits, unsigned int length, unsigned int width, unsigned char poly)
{
	unsigned int top  = 1U << (width - 1U);
	unsigned int mask = (1U << width) - 1U;

	unsigned int reg = 0U;
	for (unsigned int i = 0U; i < length; i++) {
		bool feedback = ((reg & top) != 0U) != (bits[i] != 0U);
		reg = (reg << 1) & mask;
		if (feedback)
			reg ^= poly;
	}

	return (unsigned char)reg;
}
bool CDPMRCoding::decodeMI(const unsigned char* frame, unsigned int offset, unsigned char* info)
{
	assert(frame != nullptr);
	assert(info != nullptr);

	unsigned char raw[MI_BITS];
	readBits(frame, offset, raw, MI_BITS);

	scramble(raw, MI_BITS);

	unsigned char bits[MI_BITS];
	deinterleave(raw, bits, 10U);

	unsigned char data[10U];
	hammingDecode(bits, 10U, data);

	unsigned char infoBits[72U];
	readBits(data, 0U, infoBits, 72U);

	if (crc8(infoBits, 72U) != data[9U])
		return false;

	::memcpy(info, data, 9U);

	return true;
}

void CDPMRCoding::encodeMI(const unsigned char* info, unsigned char* frame, unsigned int offset)
{
	assert(info != nullptr);
	assert(frame != nullptr);

	unsigned char data[10U];
	::memcpy(data, info, 9U);

	unsigned char infoBits[72U];
	readBits(data, 0U, infoBits, 72U);
	data[9U] = crc8(infoBits, 72U);

	unsigned char bits[MI_BITS];
	hammingEncode(data, 10U, bits);

	unsigned char raw[MI_BITS];
	interleave(bits, raw, 10U);

	scramble(raw, MI_BITS);

	writeBits(raw, frame, offset, MI_BITS);
}

bool CDPMRCoding::decodeCCH(const unsigned char* frame, unsigned char* info)
{
	assert(frame != nullptr);
	assert(info != nullptr);

	unsigned char raw[CCH_BITS];
	readBits(frame, DPMR_CCH_OFFSET_BITS, raw, CCH_BITS);

	scramble(raw, CCH_BITS);

	unsigned char bits[CCH_BITS];
	deinterleave(raw, bits, 6U);

	unsigned char data[6U];
	hammingDecode(bits, 6U, data);

	unsigned char dataBits[48U];
	readBits(data, 0U, dataBits, 48U);

	if (crc7(dataBits, 41U) != (data[5U] & 0x7FU))
		return false;

	::memcpy(info, data, 6U);
	info[5U] &= 0x80U;

	return true;
}

void CDPMRCoding::encodeCCH(const unsigned char* info, unsigned char* frame)
{
	assert(info != nullptr);
	assert(frame != nullptr);

	unsigned char data[6U];
	::memcpy(data, info, 6U);

	unsigned char dataBits[48U];
	readBits(data, 0U, dataBits, 48U);
	data[5U] = (data[5U] & 0x80U) | crc7(dataBits, 41U);

	unsigned char bits[CCH_BITS];
	hammingEncode(data, 6U, bits);

	unsigned char raw[CCH_BITS];
	interleave(bits, raw, 6U);

	scramble(raw, CCH_BITS);

	writeBits(raw, frame, DPMR_CCH_OFFSET_BITS, CCH_BITS);
}

bool CDPMRCoding::decodeEnd(const unsigned char* frame, unsigned char* info)
{
	assert(frame != nullptr);
	assert(info != nullptr);

	unsigned char raw[END_BITS];
	readBits(frame, DPMR_END_OFFSET_BITS, raw, END_BITS);

	scramble(raw, END_BITS);

	for (unsigned int copy = 0U; copy < 2U; copy++) {
		unsigned char data[3U];
		hammingDecode(raw + copy * 36U, 3U, data);

		unsigned char dataBits[24U];
		readBits(data, 0U, dataBits, 24U);

		if (crc7(dataBits, 17U) == (data[2U] & 0x7FU)) {
			info[0U] = data[0U];
			info[1U] = data[1U];
			info[2U] = data[2U] & 0x80U;
			return true;
		}
	}

	return false;
}

void CDPMRCoding::encodeEnd(const unsigned char* info, unsigned char* frame)
{
	assert(info != nullptr);
	assert(frame != nullptr);

	unsigned char data[3U];
	data[0U] = info[0U];
	data[1U] = info[1U];
	data[2U] = info[2U] & 0x80U;

	unsigned char dataBits[24U];
	readBits(data, 0U, dataBits, 24U);
	data[2U] |= crc7(dataBits, 17U);

	unsigned char raw[END_BITS];
	hammingEncode(data, 3U, raw);
	::memcpy(raw + 36U, raw, 36U);

	scramble(raw, END_BITS);

	writeBits(raw, frame, DPMR_END_OFFSET_BITS, END_BITS);
}

std::string CDPMRCoding::idToString(unsigned int id)
{
	id &= 0xFFFFFFU;

	if (id == DPMR_ID_ALL)
		return "*******";

	if (id >= DPMR_ID_ALL_PREFIX && id < DPMR_ID_ALL) {
		std::string text = "0******";
		text[0U] = char('0' + (id - DPMR_ID_ALL_PREFIX));
		return text;
	}

	// Gateway and special addresses
	if (id >= (ID_WEIGHTS[0U] * 11U)) {
		char text[10U];
		::snprintf(text, 10U, "#%06X", id);
		return text;
	}

	std::string text;
	for (unsigned int i = 0U; i < 7U; i++) {
		unsigned int digit = id / ID_WEIGHTS[i];
		id %= ID_WEIGHTS[i];
		text += (digit == 10U) ? '*' : char('0' + digit);
	}

	return text;
}

bool CDPMRCoding::stringToId(const std::string& text, unsigned int& id)
{
	if (text.length() != 7U)
		return false;

	if (text == "*******") {
		id = DPMR_ID_ALL;
		return true;
	}

	if (text[0U] >= '0' && text[0U] <= '9' && text.compare(1U, 6U, "******") == 0) {
		id = DPMR_ID_ALL_PREFIX + (text[0U] - '0');
		return true;
	}

	unsigned int value = 0U;
	for (unsigned int i = 0U; i < 7U; i++) {
		unsigned int digit;
		if (text[i] >= '0' && text[i] <= '9')
			digit = text[i] - '0';
		else if (text[i] == '*')
			digit = 10U;
		else
			return false;

		value += digit * ID_WEIGHTS[i];
	}

	id = value;

	return true;
}

unsigned int CDPMRCoding::idToNumber(unsigned int id)
{
	std::string text = idToString(id);

	unsigned int number = 0U;
	for (char c : text) {
		if (c < '0' || c > '9')
			return 0U;
		number = number * 10U + (c - '0');
	}

	return number;
}

unsigned int CDPMRCoding::getChannelCode(unsigned int number)
{
	assert(number < DPMR_CC_COUNT);

	return CHANNEL_CODES[number];
}

// Clause 6.1.5.1, 12.5 and 6.25 kHz rasters
unsigned int CDPMRCoding::getChannelCodeNumber(unsigned int frequency)
{
	return (frequency % 400000U) / 6250U;
}

unsigned int CDPMRCoding::compareChannelCode(const unsigned char* bytes, unsigned int code)
{
	assert(bytes != nullptr);

	unsigned int value = (bytes[0U] << 16) | (bytes[1U] << 8) | bytes[2U];
	unsigned int diff  = value ^ code;

	unsigned int count = 0U;
	for (; diff != 0U; diff &= diff - 1U)
		count++;

	return count;
}

unsigned char CDPMRCoding::crc7(const unsigned char* bits, unsigned int length)
{
	assert(bits != nullptr);

	return crc(bits, length, 7U, 0x09U);		// x^7 + x^3 + 1
}

unsigned char CDPMRCoding::crc8(const unsigned char* bits, unsigned int length)
{
	assert(bits != nullptr);

	return crc(bits, length, 8U, 0x07U);		// x^8 + x^2 + x + 1
}

void CDPMRCoding::hammingEncode(const unsigned char* data, unsigned int bytes, unsigned char* bits)
{
	for (unsigned int n = 0U; n < bytes; n++) {
		unsigned char parity = 0x00U;
		for (unsigned int i = 0U; i < 8U; i++) {
			unsigned char bit = (data[n] >> (7U - i)) & 0x01U;
			bits[n * 12U + i] = bit;
			if (bit != 0U)
				parity ^= HAMMING_PARITY[i];
		}

		for (unsigned int i = 0U; i < 4U; i++)
			bits[n * 12U + 8U + i] = (parity >> (3U - i)) & 0x01U;
	}
}

bool CDPMRCoding::hammingDecode(const unsigned char* bits, unsigned int bytes, unsigned char* data)
{
	bool ok = true;

	for (unsigned int n = 0U; n < bytes; n++) {
		const unsigned char* word = bits + n * 12U;

		unsigned char byte = 0x00U;
		unsigned char parity = 0x00U;
		for (unsigned int i = 0U; i < 8U; i++) {
			byte = (byte << 1) | word[i];
			if (word[i] != 0U)
				parity ^= HAMMING_PARITY[i];
		}

		unsigned char received = 0x00U;
		for (unsigned int i = 0U; i < 4U; i++)
			received = (received << 1) | word[8U + i];

		unsigned char syndrome = parity ^ received;
		if (syndrome != 0x00U) {
			bool corrected = false;

			for (unsigned int i = 0U; i < 8U; i++) {
				if (syndrome == HAMMING_PARITY[i]) {
					byte ^= 0x80U >> i;
					corrected = true;
					break;
				}
			}

			if (syndrome == 0x01U || syndrome == 0x02U || syndrome == 0x04U || syndrome == 0x08U)
				corrected = true;

			if (!corrected)
				ok = false;
		}

		data[n] = byte;
	}

	return ok;
}

void CDPMRCoding::scramble(unsigned char* bits, unsigned int length)
{
	unsigned int reg = 0x1FFU;

	for (unsigned int i = 0U; i < length; i++) {
		bits[i] ^= (unsigned char)(reg & 0x01U);

		unsigned int feedback = (reg ^ (reg >> 4)) & 0x01U;
		reg = (reg >> 1) | (feedback << 8);
	}
}

void CDPMRCoding::interleave(const unsigned char* in, unsigned char* out, unsigned int columns)
{
	for (unsigned int row = 0U; row < 12U; row++) {
		for (unsigned int column = 0U; column < columns; column++)
			out[row * columns + column] = in[column * 12U + row];
	}
}

void CDPMRCoding::deinterleave(const unsigned char* in, unsigned char* out, unsigned int columns)
{
	for (unsigned int row = 0U; row < 12U; row++) {
		for (unsigned int column = 0U; column < columns; column++)
			out[column * 12U + row] = in[row * columns + column];
	}
}

#endif
