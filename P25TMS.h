// SPDX-License-Identifier: GPL-2.0-or-later
#ifndef P25TMS_H
#define P25TMS_H
#include "Defines.h"
#if defined(USE_P25)
#include <string>

namespace P25TMS {
constexpr unsigned int MAX_UNITS = 200U;
constexpr unsigned int MAX_BYTES = 6U + 16U + MAX_UNITS * 2U + 6U; // header, ID, text, optional CRLF and NUL
struct Message {
	std::u16string text;
	unsigned int address = 2U;
	unsigned int sequence = 0U;
	unsigned char operation = 0U;
};
bool valid(const std::u16string& text);
unsigned int encode(const std::u16string& text, unsigned int sequence, unsigned char* out,
	unsigned int capacity, unsigned int sender);
template<std::size_t N>
unsigned int encode(const std::u16string& text, unsigned int sequence, unsigned char (&out)[N], unsigned int sender = 2U)
{
	return encode(text, sequence, out, N, sender);
}
bool decode(const unsigned char* data, unsigned int size, Message& message);
bool isAck(const unsigned char* data, unsigned int size, unsigned int sequence);
}
#endif
#endif
