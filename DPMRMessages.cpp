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

#include "DPMRMessages.h"
#include "DPMRDefines.h"
#include "DPMRCoding.h"

#if defined(USE_DPMR)

#include <cassert>
#include <cstring>

CDPMRHeader::CDPMRHeader() :
m_mt(DPMR_MT_COMMS_START),
m_called(0U),
m_calling(0U),
m_mode(DPMR_M_VOICE),
m_version(0U),
m_format(DPMR_F_PEER),
m_emergency(false),
m_preservation(false),
m_miType(0U),
m_miDetail(0U)
{
}

bool CDPMRHeader::decode(const unsigned char* frame)
{
	assert(frame != nullptr);

	unsigned char info[9U];
	if (!CDPMRCoding::decodeMI(frame, DPMR_MI0_OFFSET_BITS, info)) {
		if (!CDPMRCoding::decodeMI(frame, DPMR_MI1_OFFSET_BITS, info))
			return false;
	}

	m_mt           = (info[0U] >> 4) & 0x0FU;
	m_called       = ((info[0U] & 0x0FU) << 20) | (info[1U] << 12) | (info[2U] << 4) | ((info[3U] >> 4) & 0x0FU);
	m_calling      = ((info[3U] & 0x0FU) << 20) | (info[4U] << 12) | (info[5U] << 4) | ((info[6U] >> 4) & 0x0FU);
	m_mode         = (info[6U] >> 1) & 0x07U;
	m_version      = ((info[6U] & 0x01U) << 1) | ((info[7U] >> 7) & 0x01U);
	m_format       = (info[7U] >> 5) & 0x03U;
	m_emergency    = (info[7U] & 0x10U) == 0x10U;
	m_preservation = (info[7U] & 0x08U) == 0x08U;
	m_miType       = info[7U] & 0x07U;
	m_miDetail     = info[8U];

	return true;
}

void CDPMRHeader::encode(unsigned char* frame, unsigned int channelCode) const
{
	assert(frame != nullptr);

	unsigned char info[9U];
	info[0U] = ((m_mt & 0x0FU) << 4) | ((m_called >> 20) & 0x0FU);
	info[1U] = (m_called >> 12) & 0xFFU;
	info[2U] = (m_called >> 4) & 0xFFU;
	info[3U] = ((m_called & 0x0FU) << 4) | ((m_calling >> 20) & 0x0FU);
	info[4U] = (m_calling >> 12) & 0xFFU;
	info[5U] = (m_calling >> 4) & 0xFFU;
	info[6U] = ((m_calling & 0x0FU) << 4) | ((m_mode & 0x07U) << 1) | ((m_version >> 1) & 0x01U);
	info[7U] = ((m_version & 0x01U) << 7) | ((m_format & 0x03U) << 5) | (m_emergency ? 0x10U : 0x00U) | (m_preservation ? 0x08U : 0x00U) | (m_miType & 0x07U);
	info[8U] = m_miDetail;

	::memcpy(frame, DPMR_FS1_BYTES, DPMR_FS1_BYTES_LENGTH);

	CDPMRCoding::encodeMI(info, frame, DPMR_MI0_OFFSET_BITS);

	unsigned char* cc = frame + DPMR_CC_OFFSET_BITS / 8U;
	cc[0U] = (channelCode >> 16) & 0xFFU;
	cc[1U] = (channelCode >> 8) & 0xFFU;
	cc[2U] = (channelCode >> 0) & 0xFFU;

	CDPMRCoding::encodeMI(info, frame, DPMR_MI1_OFFSET_BITS);
}

CDPMRCCH::CDPMRCCH() :
m_fn(0U),
m_idPart(0U),
m_mode(DPMR_M_VOICE),
m_version(0U),
m_format(DPMR_F_PEER),
m_emergency(false),
m_preservation(false),
m_sld(0U)
{
}

bool CDPMRCCH::decode(const unsigned char* frame)
{
	assert(frame != nullptr);

	unsigned char info[6U];
	if (!CDPMRCoding::decodeCCH(frame, info))
		return false;

	m_fn           = (info[0U] >> 6) & 0x03U;
	m_idPart       = ((info[0U] & 0x3FU) << 6) | ((info[1U] >> 2) & 0x3FU);
	m_mode         = ((info[1U] & 0x03U) << 1) | ((info[2U] >> 7) & 0x01U);
	m_version      = (info[2U] >> 5) & 0x03U;
	m_format       = (info[2U] >> 3) & 0x03U;
	m_emergency    = (info[2U] & 0x04U) == 0x04U;
	m_preservation = (info[2U] & 0x02U) == 0x02U;
	m_sld          = ((info[2U] & 0x01U) << 17) | (info[3U] << 9) | (info[4U] << 1) | ((info[5U] >> 7) & 0x01U);

	return true;
}

void CDPMRCCH::encode(unsigned char* frame, unsigned int channelCode) const
{
	assert(frame != nullptr);

	unsigned char info[6U];
	info[0U] = ((m_fn & 0x03U) << 6) | ((m_idPart >> 6) & 0x3FU);
	info[1U] = ((m_idPart & 0x3FU) << 2) | ((m_mode >> 1) & 0x03U);
	info[2U] = ((m_mode & 0x01U) << 7) | ((m_version & 0x03U) << 5) | ((m_format & 0x03U) << 3) | (m_emergency ? 0x04U : 0x00U) | (m_preservation ? 0x02U : 0x00U) | ((m_sld >> 17) & 0x01U);
	info[3U] = (m_sld >> 9) & 0xFFU;
	info[4U] = (m_sld >> 1) & 0xFFU;
	info[5U] = (m_sld & 0x01U) << 7;

	if ((m_fn & 0x01U) == 0x00U) {
		::memcpy(frame, DPMR_FS2_BYTES, DPMR_FS2_BYTES_LENGTH);
	} else {
		frame[0U] = (channelCode >> 16) & 0xFFU;
		frame[1U] = (channelCode >> 8) & 0xFFU;
		frame[2U] = (channelCode >> 0) & 0xFFU;
	}

	CDPMRCoding::encodeCCH(info, frame);
}

void CDPMRCCH::setIds(unsigned int calledId, unsigned int callingId)
{
	switch (m_fn) {
	case 0U:
		m_idPart = (calledId >> 12) & 0xFFFU;
		break;
	case 1U:
		m_idPart = calledId & 0xFFFU;
		break;
	case 2U:
		m_idPart = (callingId >> 12) & 0xFFFU;
		break;
	default:
		m_idPart = callingId & 0xFFFU;
		break;
	}
}

CDPMREnd::CDPMREnd() :
m_type(0U),
m_arq(0U),
m_txWait(0U),
m_status(0U)
{
}

bool CDPMREnd::decode(const unsigned char* frame)
{
	assert(frame != nullptr);

	unsigned char info[3U];
	if (!CDPMRCoding::decodeEnd(frame, info))
		return false;

	m_type   = (info[0U] >> 6) & 0x03U;
	m_arq    = (info[0U] >> 4) & 0x03U;
	m_txWait = info[0U] & 0x0FU;
	m_status = (info[1U] >> 3) & 0x1FU;

	return true;
}

void CDPMREnd::encode(unsigned char* frame) const
{
	assert(frame != nullptr);

	unsigned char info[3U];
	info[0U] = ((m_type & 0x03U) << 6) | ((m_arq & 0x03U) << 4) | (m_txWait & 0x0FU);
	info[1U] = (m_status & 0x1FU) << 3;
	info[2U] = 0x00U;

	::memcpy(frame, DPMR_FS3_BYTES, DPMR_FS3_BYTES_LENGTH);

	CDPMRCoding::encodeEnd(info, frame);
}

#endif
