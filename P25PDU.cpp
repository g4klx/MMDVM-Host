// SPDX-License-Identifier: GPL-2.0-or-later
#include "P25PDU.h"
#if defined(USE_P25)

#include "CRC.h"
#include "P25Trellis.h"
#include <cstdint>
#include <cstring>

namespace {
uint32_t read24(const unsigned char* p)
{
	return (uint32_t(p[0U]) << 16) | (uint32_t(p[1U]) << 8) | p[2U];
}

}

unsigned int CP25PDU::blockCRC(const unsigned char* block)
{
	// Seven bits of serial number, skip the nine check bits, then 128 data bits.
	unsigned int crc = 0U;
	for (unsigned int i = 0U; i < 144U; ++i) {
		if (i >= 7U && i < 16U)
			continue;
		unsigned int bit = (block[i / 8U] >> (7U - i % 8U)) & 1U;
		bool feedback = ((crc >> 8) ^ bit) & 1U;
		crc = (crc << 1) ^ (feedback ? 0x059U : 0U);
	}
	return (~crc) & 0x1FFU;
}

unsigned int CP25PDU::packetCRC(const unsigned char* data, unsigned int length)
{
	uint32_t crc = 0U;
	for (unsigned int i = 0U; i < length; ++i) {
		crc ^= uint32_t(data[i]) << 24;
		for (unsigned int j = 0U; j < 8U; ++j)
			crc = (crc << 1) ^ ((crc & 0x80000000U) ? 0x04C11DB7U : 0U);
	}
	return ~crc;
}

void CP25PDU::reset()
{
	m_bits = m_frames = m_index = m_size = 0U;
	m_collect = false;
	m_valid = 0U;
}

unsigned int CP25PDU::llid() const
{
	return read24(m_header + 3U);
}

uint32_t CP25PDU::retryMask(unsigned int originalBlocks) const
{
	if (format() != 3U || m_size != 8U || !originalBlocks || originalBlocks > 32U)
		return 0U;
	uint32_t missing = 0U;
	// f0 is the least significant bit of the first octet. All unused
	// flags must be set, including those in the second half of the map.
	for (unsigned int i = 0U; i < 64U; ++i) {
		if (m_payload[i / 8U] & (1U << (i % 8U)))
			continue;
		if (i >= originalBlocks)
			return 0U;
		missing |= uint32_t(1) << i;
	}
	return missing;
}

bool CP25PDU::isConnect() const
{
	return m_size == 12U && registration(0U);
}

bool CP25PDU::isDisconnect() const
{
	return (m_size == 8U || m_size == 12U) && registration(1U);
}

bool CP25PDU::registration(unsigned int type) const
{
	const bool confirmed = m_header[0U] == 0x56U && (m_header[8U] & 0x0FU) == 8U;
	const bool release = type == 1U && m_header[0U] == 0x15U && m_size == 8U;
	return (confirmed || release) && sap() == 0x20U &&
		m_header[6U] == 0x81U && (m_header[9U] & 0x3FU) == 0U &&
		(m_payload[0U] >> 4) == type && llid() != 0U && read24(m_payload + 1U) == llid();
}

CP25PDU::Result CP25PDU::append(const unsigned char* frame, unsigned int length, bool allowRepair)
{
	if (frame == nullptr || length == 0U || length > P25_LDU_FRAME_LENGTH_BYTES || m_frames >= P25_MAX_PDU_COUNT) {
		reset();
		return Result::BAD_LENGTH;
	}

	// Full LDUs contain 24 status dibits and end on a 72-bit boundary.
	// Continuations have neither another sync/NID nor a byte-aligned FEC boundary.
	if (!m_frames) {
		m_collect = allowRepair;
		m_valid = 0U;
	}
	const unsigned int start = m_frames++ == 0U ? P25_SYNC_LENGTH_BITS + P25_NID_LENGTH_BITS + 2U : 0U;
	for (unsigned int i = start; i < length * 8U; ++i) {
		if (i % P25_INCREMENT >= P25_SS0_START)
			continue;
		if (m_bits % 8U == 0U)
			m_fec[m_bits / 8U] = 0U;
		if ((frame[i / 8U] & (0x80U >> (i % 8U))) != 0U)
			m_fec[m_bits / 8U] |= 0x80U >> (m_bits % 8U);
		if (++m_bits == P25_PDU_FEC_LENGTH_BITS) {
			m_bits = 0U;
			Result result = decodeBlock();
			if (result == Result::MORE)
				continue;
			if (result == Result::COMPLETE || result == Result::PARTIAL)
				m_frames = m_index = 0U;
			else
				reset();
			return result;
		}
	}
	if (length != P25_LDU_FRAME_LENGTH_BYTES || m_frames == P25_MAX_PDU_COUNT) {
		reset();
		return Result::BAD_LENGTH;
	}
	return Result::MORE;
}

CP25PDU::Result CP25PDU::decodeBlock()
{
	CP25Trellis trellis;
	m_lastIndex = m_index;
	CP25Trellis::Candidates list = {};
	const bool confirmed = m_index != 0U && format() == 0x16U;
	m_candidates = trellis.decodePDU(m_fec, confirmed, list, m_distance);
	if (m_index == 0U) {
		m_recovered = 0U;
		m_size = 0U;
		unsigned int n = 0U;
		while (n < m_candidates && !CCRC::checkCCITT162(list[n], sizeof(m_header)))
			++n;
		if (n == m_candidates)
			return Result::BAD_HEADER;
		::memcpy(m_header, list[n], sizeof(m_header));
		if (format() == 0x03U) {
			if (blocks() == 0U)
				return Result::COMPLETE;
			// A single half-rate block covers all our outbound packets.
			// X=1: standard addressing, no additional source LLID.
			if (m_header[0] != 3U || (m_header[1] & 0xF8U) != 0x80U ||
				m_header[6] != 0x81U || read24(m_header + 7U) != 0U)
				return Result::UNSUPPORTED;
			++m_index;
			return Result::MORE;
		}
		if (format() != 0x16U && format() != 0x15U)
			return Result::UNSUPPORTED;
		if (blocks() == 0U || blocks() > MAX_BLOCKS)
			return Result::BAD_LENGTH;
		m_collect = m_collect && m_header[0] == 0x56U && sap() == 4U &&
			blocks() <= REPAIR_BLOCKS && !(m_header[9] & 0x3FU);
		if (m_collect && (m_header[6] & 0x80U) && (m_header[7] & 31U) >= 16U)
			return Result::BAD_LENGTH;
		++m_index;
		return Result::MORE;
	}

	if (format() == 3U) {
		for (unsigned int n = 0U; n < m_candidates; ++n) {
			const auto* b = list[n];
			if (packetCRC(b, 8U) != ((read24(b + 8U) << 8) | b[11]))
				continue;
			::memcpy(m_payload, b, 8U);
			m_size = 8U;
			return Result::COMPLETE;
		}
		return Result::BAD_CRC;
	}
	const unsigned int stride = confirmed ? 16U : 12U;
	unsigned char* dst = m_payload + (m_index - 1U) * stride;
	if (confirmed) {
		const bool retry = m_collect && !(m_header[6] & 0x80U);
		const auto serialMatches = [&](const unsigned char* block) {
			const unsigned int serial = block[0] >> 1;
			return retry ? serial < REPAIR_BLOCKS : serial == m_index - 1U;
		};
		unsigned int n = 0U;
		bool serialOK = false;
		for (; n < m_candidates; ++n) {
			if (!serialMatches(list[n]))
				continue;
			serialOK = true;
			if (blockCRC(list[n]) == (((list[n][0U] & 1U) << 8) | list[n][1U]))
				break;
		}
		CP25Trellis::Alternatives alternatives = {};
		const unsigned char* best = n < m_candidates ? list[n] : nullptr;
		if (!best) {
			const unsigned int count = trellis.alternatives34(m_fec, m_distance, alternatives);
			m_candidates += count;
			unsigned int k = 0U;
			for (; k < count; ++k) {
				const auto* block = alternatives[k];
				if (serialMatches(block) && blockCRC(block) == (((block[0] & 1U) << 8) | block[1]))
					break;
			}
			if (k < count) {
				best = alternatives[k];
				++m_recovered;
			} else if (!m_collect) {
				return serialOK ? Result::BAD_BLOCK : Result::BAD_SERIAL;
			}
		}
		if (best) {
			const unsigned int serial = best[0] >> 1;
			if (m_collect) {
				const uint32_t bit = uint32_t(1) << serial;
				if (m_valid & bit) return Result::BAD_SERIAL;
				m_valid |= bit;
			}
			::memcpy(m_payload + serial * stride, best + 2U, stride);
		}
	} else {
		::memcpy(dst, list[0U], stride);
	}
	if (m_index++ < blocks())
		return Result::MORE;
	if (m_collect && (!(m_header[6] & 0x80U) || m_valid != (UINT32_MAX >> (32U - blocks()))))
		return Result::PARTIAL;
	return checkPacket(stride);
}

CP25PDU::Result CP25PDU::checkPacket(unsigned int stride)
{
	const unsigned int bytes = blocks() * stride;
	const unsigned int pad = m_header[7U] & 0x1FU;
	if (pad > bytes - 4U || pad >= stride || (m_header[9U] & 0x3FU) > bytes - pad - 4U)
		return Result::BAD_LENGTH;
	if (packetCRC(m_payload, bytes - 4U) != ((read24(m_payload + bytes - 4U) << 8) | m_payload[bytes - 1U]))
		return Result::BAD_CRC;
	m_size = bytes - pad - 4U;
	return Result::COMPLETE;
}

CP25PDU::Result CP25PDU::combine(Repair& saved)
{
	if (!m_collect || m_size || active() || !blocks() || blocks() > REPAIR_BLOCKS ||
		m_header[0] != 0x56U || sap() != 4U)
		return Result::UNSUPPORTED;
	if (m_header[6] & 0x80U) {
		// A repeated full burst replaces the body but must not renew the
		// request budget or extend the original deadline.
		if (!saved.window || ::memcmp(saved.header,m_header,sizeof(m_header))) {
			saved = Repair{};
			::memcpy(saved.header,m_header,sizeof(m_header));
			saved.window = 12000U;
		} else {
			::memset(saved.body,0,sizeof(saved.body));
		}
		saved.missing = UINT32_MAX >> (32U - blocks());
	} else {
		// A partial retransmission carries original serials in compacted
		// positions. Pad count and total length come from the first PDU.
		if (!saved.window || !saved.missing || ::memcmp(saved.header,m_header,6U) ||
			((saved.header[8] ^ m_header[8]) & 0x7FU) || (m_valid & ~saved.missing))
			return Result::BAD_SERIAL;
		unsigned int count = 0U;
		for (uint32_t m = saved.missing; m; m >>= 1) count += m & 1U;
		if (blocks() > count) return Result::BAD_LENGTH;
	}
	for (unsigned int i = 0U; i < REPAIR_BLOCKS; ++i)
		if (m_valid & (uint32_t(1) << i))
			::memcpy(saved.body + 16U*i,m_payload + 16U*i,16U);
	saved.missing &= ~m_valid;
	if (saved.missing) return Result::PARTIAL;
	::memcpy(m_header,saved.header,sizeof(m_header));
	::memcpy(m_payload,saved.body,sizeof(saved.body));
	saved = Repair{};
	return checkPacket(16U);
}

#endif
