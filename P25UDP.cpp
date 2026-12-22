// SPDX-License-Identifier: GPL-2.0-or-later
#include "P25UDP.h"
#if defined(USE_P25)
#include <cstring>

namespace {
uint16_t get16(const unsigned char* p)
{
	return (p[0] << 8) | p[1];
}

uint32_t get32(const unsigned char* p)
{
	return (uint32_t(get16(p)) << 16) | get16(p + 2);
}

void set16(unsigned char* p, uint16_t x)
{
	p[0] = x >> 8;
	p[1] = x & 255U;
}

void set32(unsigned char* p, uint32_t x)
{
	set16(p, uint16_t(x >> 16));
	set16(p + 2, uint16_t(x));
}

uint16_t checksum(const unsigned char* p, unsigned int length, uint32_t sum = 0U)
{
	while (length >= 2U) {
		sum += get16(p);
		p += 2U;
		length -= 2U;
	}
	if (length != 0U)
		sum += uint32_t(*p) << 8;
	while (sum >> 16)
		sum = (sum & 0xFFFFU) + (sum >> 16);
	return uint16_t(~sum);
}

uint16_t udpChecksum(const unsigned char* packet, unsigned int length)
{
	// Source and destination are contiguous with the UDP datagram.
	return checksum(packet + 12U, length - 12U, 17U + length - 20U);
}
}

unsigned int CP25UDP::inspectHeader(const unsigned char* p, unsigned int available)
{
	*this = CP25UDP{};
	if (!p || available < 28U)
		return 0U;
	const unsigned int length = get16(p + 2);
	if (length < available || p[0] != 0x45U || (get16(p + 6) & 0xBFFFU) != 0U ||
		p[8] == 0U || p[9] != 17U || checksum(p, 20U) != 0U ||
		get16(p + 22) == 0U || get16(p + 24) != length - 20U)
		return 0U;
	src = get32(p + 12);
	dst = get32(p + 16);
	sport = get16(p + 20);
	dport = get16(p + 22);
	return length;
}

bool CP25UDP::decode(const unsigned char* p, unsigned int length)
{
	// RFC 768 allows an omitted checksum on IPv4 only.
	if (!length || inspectHeader(p, length) != length ||
		(get16(p + 26) != 0U && udpChecksum(p, length) != 0U)) {
		*this = CP25UDP{};
		return false;
	}
	payload = p + 28;
	size = length - 28U;
	return true;
}

unsigned int CP25UDP::encode(unsigned char* p, unsigned int capacity, uint16_t ident) const
{
	if (!p || size > 65507U || capacity < 28U + size || (!payload && size) || !dport)
		return 0U;
	const uint16_t length = uint16_t(28U + size);
	::memset(p, 0, 28U);
	p[0] = 0x45U;
	set16(p + 2, length);
	set16(p + 4, ident);
	p[8] = 64U;
	p[9] = 17U;
	set32(p + 12, src);
	set32(p + 16, dst);
	set16(p + 10, checksum(p, 20U));
	set16(p + 20, sport);
	set16(p + 22, dport);
	set16(p + 24, uint16_t(size + 8U));
	if (size)
		::memcpy(p + 28, payload, size);
	const uint16_t check = udpChecksum(p, length);
	set16(p + 26, check ? check : 0xFFFFU);
	return length;
}
#endif
