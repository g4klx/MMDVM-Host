// SPDX-License-Identifier: GPL-2.0-or-later
#ifndef P25UDP_H
#define P25UDP_H
#include "Defines.h"
#if defined(USE_P25)
#include <cstdint>

// IPv4/UDP inside an RF PDU. Addresses and ports are host-order integers.
// Decoding returns a view into the caller's buffer, never a socket.
struct CP25UDP {
	uint32_t src = 0U, dst = 0U;
	uint16_t sport = 0U, dport = 0U;
	const unsigned char* payload = nullptr;
	unsigned int size = 0U;
	// Validate the envelope of a partial datagram without exposing payload.
	unsigned int inspectHeader(const unsigned char* packet, unsigned int available);
	bool decode(const unsigned char* packet, unsigned int length);
	unsigned int encode(unsigned char* packet, unsigned int capacity, uint16_t ident) const;
};
#endif
#endif
