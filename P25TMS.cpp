// SPDX-License-Identifier: GPL-2.0-or-later
#include "P25TMS.h"
#if defined(USE_P25)
namespace P25TMS {
bool valid(const std::u16string& text)
{
	if (text.empty() || text.size() > MAX_UNITS)
		return false;
	bool high = false;
	for (const auto c : text) {
		if (!c || high != (c >= 0xDC00U && c <= 0xDFFFU))
			return false;
		high = c >= 0xD800U && c <= 0xDBFFU;
	}
	return !high;
}

unsigned int encode(const std::u16string& text, unsigned int sequence, unsigned char* out,
	unsigned int capacity, unsigned int sender)
{
	if (!out || !valid(text) || sequence > 31U || sender == 0U || sender >= 0xFFFFFFU)
		return 0U;
	const std::string address = std::to_string(sender);
	const unsigned int size = 6U + 2U * (address.size() + text.size());
	if (size > capacity)
		return 0U;
	out[0] = (size - 2U) >> 8;
	out[1] = (size - 2U) & 255U;
	out[2] = 0xE0U;
	out[3] = 2U * address.size();
	unsigned int pos = 4U;
	for (const auto digit : address) {
		out[pos++] = digit;
		out[pos++] = 0U;
	}
	out[pos++] = 0x80U | sequence;
	out[pos++] = 4U;
	for (const auto c : text) {
		out[pos++] = c & 255U;
		out[pos++] = c >> 8;
	}
	return pos;
}

bool decode(const unsigned char* p, unsigned int size, Message& message)
{
	message = Message{};
	if (!p || size < 8U || size > MAX_BYTES || ((unsigned(p[0]) << 8) | p[1]) != size - 2U ||
		(p[2] & 0x9FU) != 0x80U || p[3] > 16U || size < 8U + p[3])
		return false;
	// Missing address denotes the local service. Accept decimal ASCII or UTF-16LE.
	if (p[3]) {
		const unsigned int stride = p[3] >= 2U && !p[5] ? 2U : 1U;
		if (p[3] % stride || p[3] / stride > 8U || p[4] == '0')
			return false;
		unsigned int id = 0U;
		for (unsigned int i = 4U; i < 4U + p[3]; i += stride) {
			if (p[i] < '0' || p[i] > '9' || (stride == 2U && p[i+1U]))
				return false;
			id = id * 10U + (p[i] - '0');
		}
		if (id >= 0xFFFFFFU)
			return false;
		message.address = id;
	}
	unsigned int pos = 4U + p[3];
	if ((p[pos] & 0xE0U) != 0x80U || p[pos + 1U] != 4U)
		return false;
	const unsigned int sequence = p[pos] & 31U;
	pos += 2U;
	if ((size - pos) % 2U)
		return false;
	if (size - pos >= 4U && p[pos] == 13U && !p[pos+1] && p[pos+2] == 10U && !p[pos+3])
		pos += 4U;
	std::u16string text;
	for (; pos < size; pos += 2U)
		text.push_back(char16_t(p[pos] | (p[pos + 1U] << 8)));
	if (!text.empty() && text.back() == 0U)
		text.pop_back();
	if (!valid(text))
		return false;
	message.text.swap(text);
	message.sequence = sequence;
	message.operation = p[2];
	return true;
}

bool isAck(const unsigned char* p, unsigned int size, unsigned int sequence)
{
	return p && size == 5U && !p[0] && p[1] == 3U && (p[2] == 0x9FU || p[2] == 0xBFU) &&
		!p[3] && p[4] == sequence;
}
}
#endif
