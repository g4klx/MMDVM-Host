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

#include "DPMRControl.h"
#include "DPMRMessages.h"
#include "DPMRCoding.h"
#include "AMBEFEC.h"
#include "Utils.h"
#include "Log.h"

#if defined(USE_DPMR)

#include <cassert>
#include <cstring>
#include <random>

const unsigned int RSSI_COUNT = 13U;		// 13 * 80ms = 1040ms
const unsigned int BER_COUNT  = 13U;		// 13 * 80ms = 1040ms

const unsigned int DPMR_FRAME_TIME = 80U;

// Channel Codes are at least 3 bits apart
const unsigned int MAX_CC_ERRS = 1U;

const unsigned int HEADER_LENGTH = DPMR_HEADER_FRAME_LENGTH_BYTES + 2U;
const unsigned int DATA_LENGTH   = DPMR_DATA_FRAME_LENGTH_BYTES + 2U;
const unsigned int END_LENGTH    = DPMR_END_FRAME_LENGTH_BYTES + 2U;

const unsigned int TCH_LENGTH = DPMR_TCH_COUNT * DPMR_TCH_LENGTH_BYTES;

const unsigned int JITTER_ENTRY_LENGTH = 4U + TCH_LENGTH;
CDPMRControl::CDPMRControl(unsigned int id, bool selfOnly, unsigned int rxChannelCode, unsigned int txChannelCode, CDPMRNetwork* network, unsigned int timeout, bool duplex, unsigned int jitter, CDMRLookup* lookup, CRSSIInterpolator* rssiMapper) :
m_id(id),
m_selfOnly(selfOnly),
m_rxCC(rxChannelCode),
m_txCC(txChannelCode),
m_network(network),
m_duplex(duplex),
m_lookup(lookup),
m_queue(5000U, "dPMR Control"),
m_rfState(RPT_RF_STATE::LISTENING),
m_netState(RPT_NET_STATE::IDLE),
m_rfTimeoutTimer(1000U, timeout),
m_netTimeoutTimer(1000U, timeout),
m_networkWatchdog(1000U, 0U, 1500U),
m_elapsed(),
m_rfSrcId(0U),
m_rfDstId(0U),
m_rfFlags(0U),
m_rfFormat(DPMR_F_PEER),
m_rfStreamId(0U),
m_rfSeq(0U),
m_rfFN(0U),
m_rfWaitFN0(false),
m_rfIdParts(),
m_rfIdMask(0x00U),
m_rfFrames(0U),
m_rfErrs(0U),
m_rfBits(1U),
m_netSrcId(0U),
m_netDstId(0U),
m_netFlags(0U),
m_netStreamId(0U),
m_netFN(0U),
m_netFrames(0U),
m_rssiMapper(rssiMapper),
m_rssi(0),
m_maxRSSI(0),
m_minRSSI(0),
m_aveRSSI(0),
m_rssiCountTotal(0U),
m_rssiAccum(0),
m_rssiCount(0U),
m_bitsCount(0U),
m_bitErrsAccum(0U),
m_enabled(true),
m_netJitter(2000U, "dPMR Jitter"),
m_playoutAccum(0U),
m_jitterSlots(jitter / DPMR_FRAME_TIME),
m_netJitterCount(0U),
m_netBuffering(false),
m_netEndPending(false)
{
	assert(lookup != nullptr);
	assert(rssiMapper != nullptr);

	if (m_jitterSlots < 1U)
		m_jitterSlots = 1U;
}

CDPMRControl::~CDPMRControl()
{
}

bool CDPMRControl::writeModem(unsigned char* data, unsigned int len)
{
	assert(data != nullptr);

	if (!m_enabled)
		return false;

	unsigned char type = data[0U];

	if (type == TAG_LOST) {
		if (m_rfState == RPT_RF_STATE::AUDIO)
			writeEndRF(true);

		m_rfState  = RPT_RF_STATE::LISTENING;
		m_rfIdMask = 0x00U;
		return false;
	}

	unsigned int length;
	switch (type) {
	case TAG_HEADER:
		length = HEADER_LENGTH;
		break;
	case TAG_DATA:
		length = DATA_LENGTH;
		break;
	case TAG_EOT:
		length = END_LENGTH;
		break;
	default:
		return false;
	}

	if (len < length)
		return false;

	// Have we got RSSI bytes on the end?
	if (len >= (length + 2U))
		readRSSI(data + length);

	switch (type) {
	case TAG_HEADER:
		return processHeader(data);
	case TAG_DATA:
		return processData(data);
	default:
		return processEnd(data);
	}
}

unsigned int CDPMRControl::readModem(unsigned char* data)
{
	assert(data != nullptr);

	if (m_queue.isEmpty())
		return 0U;

	unsigned char len = 0U;
	m_queue.getData(&len, 1U);

	m_queue.getData(data, len);

	return len;
}

void CDPMRControl::clock(unsigned int ms)
{
	if (m_network != nullptr)
		writeNetwork();

	if (!m_enabled)
		return;

	m_rfTimeoutTimer.clock(ms);
	m_netTimeoutTimer.clock(ms);

	if (m_netState == RPT_NET_STATE::AUDIO) {
		if (m_netBuffering) {
			// Hold until primed, or until the stream ends while still filling
			if ((m_netJitterCount >= m_jitterSlots) || m_netEndPending) {
				m_netBuffering = false;
				m_playoutAccum = 0U;
				playoutNet();
			}
		} else {
			m_playoutAccum += ms;

			// A long scheduling stall should resync, not dump a burst
			if (m_playoutAccum > 10U * DPMR_FRAME_TIME)
				m_playoutAccum = DPMR_FRAME_TIME;

			while ((m_netState == RPT_NET_STATE::AUDIO) && (m_playoutAccum >= DPMR_FRAME_TIME)) {
				m_playoutAccum -= DPMR_FRAME_TIME;
				playoutNet();
			}
		}
	}

	if (m_netState == RPT_NET_STATE::AUDIO) {
		m_networkWatchdog.clock(ms);

		if (m_networkWatchdog.hasExpired()) {
			LogMessage("dPMR, network watchdog has expired, %.1f seconds", float(m_elapsed.elapsed()) / 1000.0F);
			writeJSONNet("lost", float(m_elapsed.elapsed()) / 1000.0F);
			finishNet();
		}
	}
}

bool CDPMRControl::isBusy() const
{
	return (m_rfState != RPT_RF_STATE::LISTENING) || (m_netState != RPT_NET_STATE::IDLE);
}

void CDPMRControl::enable(bool enabled)
{
	if (!enabled && m_enabled) {
		m_queue.clear();

		if (m_rfState == RPT_RF_STATE::AUDIO && m_rfTimeoutTimer.isRunning())
			LogMessage("dPMR, RF user has timed out");

		m_rfState   = RPT_RF_STATE::LISTENING;
		m_rfIdMask  = 0x00U;
		m_rfWaitFN0 = false;
		m_rfTimeoutTimer.stop();

		if (m_netState != RPT_NET_STATE::IDLE && m_netTimeoutTimer.isRunning())
			LogMessage("dPMR, network user has timed out");

		writeEndNet();
	}

	m_enabled = enabled;
}

bool CDPMRControl::processHeader(const unsigned char* data)
{
	const unsigned char* frame = data + 2U;

	CDPMRHeader header;
	if (!header.decode(frame))
		return false;

	unsigned int ccErrs = CDPMRCoding::compareChannelCode(frame + DPMR_CC_OFFSET_BITS / 8U, m_rxCC);
	if (ccErrs > MAX_CC_ERRS) {
		LogDebug("dPMR, header with another Channel Code (%u bits differ)", ccErrs);
		return false;
	}

	if (header.getMessageType() != DPMR_MT_COMMS_START) {
		LogDebug("dPMR, ignoring a header of message type %u", header.getMessageType());
		return false;
	}

	if (header.getCommsMode() != DPMR_M_VOICE && header.getCommsMode() != DPMR_M_VOICE_SLD) {
		LogDebug("dPMR, ignoring a call of communications mode %u", header.getCommsMode());
		return false;
	}

	unsigned char format;
	if (!txFormat(header.getCommsFormat(), format))
		return false;

	unsigned int srcId  = header.getCallingId();
	unsigned int dstId  = header.getCalledId();
	unsigned char flags = (header.getEmergency() ? DPMR_NET_FLAG_EMERGENCY : 0x00U) | header.getCommsMode();

	if (m_rfState == RPT_RF_STATE::AUDIO) {
		// Repeated headers
		if ((m_rfFrames == 0U) && (srcId == m_rfSrcId) && (dstId == m_rfDstId)) {
			if (m_duplex)
				queueHeader(header);
			return true;
		}

		writeEndRF(true);
	}

	if (m_selfOnly && (srcId != m_id)) {
		if (m_rfState != RPT_RF_STATE::REJECTED || srcId != m_rfSrcId)
			LogMessage("dPMR, rejected RF transmission from %s to %s", describe(srcId).c_str(), CDPMRCoding::idToString(dstId).c_str());
		m_rfState = RPT_RF_STATE::REJECTED;
		m_rfSrcId = srcId;
		return false;
	}

	startRF(srcId, dstId, flags, format, false);

	if (m_duplex)
		queueHeader(header);

	return true;
}

bool CDPMRControl::processData(unsigned char* data)
{
	const unsigned char* frame = data + 2U;

	CDPMRCCH cch;
	bool valid = cch.decode(frame);

	if (m_rfState == RPT_RF_STATE::LISTENING) {
		// Late entry
		if (!valid)
			return false;

		unsigned char fn = cch.getFrameNumber();
		if ((fn & 0x01U) == 0x01U && CDPMRCoding::compareChannelCode(frame, m_rxCC) > MAX_CC_ERRS) {
			m_rfIdMask = 0x00U;
			return false;
		}

		if (cch.getCommsMode() != DPMR_M_VOICE && cch.getCommsMode() != DPMR_M_VOICE_SLD)
			return false;

		unsigned char format;
		if (!txFormat(cch.getCommsFormat(), format)) {
			m_rfIdMask = 0x00U;
			return false;
		}

		if (fn == 0U)
			m_rfIdMask = 0x00U;

		m_rfIdParts[fn] = cch.getIdPart();
		m_rfIdMask |= 0x01U << fn;

		if (m_rfIdMask != 0x0FU)
			return false;

		m_rfIdMask = 0x00U;

		unsigned int dstId  = (m_rfIdParts[0U] << 12) | m_rfIdParts[1U];
		unsigned int srcId  = (m_rfIdParts[2U] << 12) | m_rfIdParts[3U];
		unsigned char flags = (cch.getEmergency() ? DPMR_NET_FLAG_EMERGENCY : 0x00U) | cch.getCommsMode();

		if (m_selfOnly && (srcId != m_id)) {
			LogMessage("dPMR, rejected RF transmission from %s to %s", describe(srcId).c_str(), CDPMRCoding::idToString(dstId).c_str());
			m_rfState = RPT_RF_STATE::REJECTED;
			m_rfSrcId = srcId;
			return false;
		}

		startRF(srcId, dstId, flags, format, true);

		m_rfFN      = (fn + 1U) & 0x03U;
		m_rfWaitFN0 = true;

		if (m_duplex)
			queueHeader(srcId, dstId, flags, format, true);

		return true;
	}

	if (m_rfState != RPT_RF_STATE::AUDIO)
		return false;

	unsigned char fn = valid ? cch.getFrameNumber() : m_rfFN;

	if (m_rfWaitFN0) {
		if (fn != 0U) {
			m_rfFN = (fn + 1U) & 0x03U;
			return true;
		}

		m_rfWaitFN0 = false;
	}

	// Fill lost frames with silence
	while (m_rfFN != fn) {
		if (m_duplex) {
			unsigned char silence[TCH_LENGTH];
			for (unsigned int i = 0U; i < DPMR_TCH_COUNT; i++)
				::memcpy(silence + i * DPMR_TCH_LENGTH_BYTES, DPMR_SILENCE_TCH, DPMR_TCH_LENGTH_BYTES);
			queuePayload(m_rfFN, m_rfSrcId, m_rfDstId, m_rfFlags, m_rfFormat, 0U, silence, true);
		}

		m_rfFN = (m_rfFN + 1U) & 0x03U;
	}

	unsigned char tch[TCH_LENGTH];
	::memcpy(tch, frame + DPMR_TCH_OFFSET_BYTES, TCH_LENGTH);

	CAMBEFEC ambe;
	unsigned int errors = 0U;
	for (unsigned int i = 0U; i < DPMR_TCH_COUNT; i++)
		errors += ambe.regenerateDPMR(tch + i * DPMR_TCH_LENGTH_BYTES);

	m_rfErrs += errors;
	m_rfBits += DPMR_FEC_BITS;
	writeJSONBER(DPMR_FEC_BITS, errors);

	unsigned int sld = (valid && ((m_rfFlags & DPMR_NET_MODE_MASK) == DPMR_M_VOICE_SLD)) ? cch.getSlowData() : 0U;

	if (m_duplex)
		queuePayload(fn, m_rfSrcId, m_rfDstId, m_rfFlags, m_rfFormat, sld, tch, true);

	if ((m_network != nullptr) && !(m_rfTimeoutTimer.isRunning() && m_rfTimeoutTimer.hasExpired()))
		m_network->writeVoice(m_rfStreamId, m_rfSrcId, m_rfDstId, m_rfFlags, ++m_rfSeq, fn, sld, tch);

	m_rfFN = (fn + 1U) & 0x03U;
	m_rfFrames++;

	writeJSONRSSI();

	return true;
}

bool CDPMRControl::processEnd(const unsigned char* data)
{
	if (m_rfState != RPT_RF_STATE::AUDIO) {
		m_rfState  = RPT_RF_STATE::LISTENING;
		m_rfIdMask = 0x00U;
		return false;
	}

	CDPMREnd end;
	bool valid = end.decode(data + 2U);
	if (valid && end.getEndType() != 0U)
		LogDebug("dPMR, end frame of type %u, status %u", end.getEndType(), end.getStatus());

	writeEndRF(false, valid ? &end : nullptr);

	return true;
}

void CDPMRControl::startRF(unsigned int srcId, unsigned int dstId, unsigned char flags, unsigned char format, bool lateEntry)
{
	std::random_device rd;
	std::mt19937 mt(rd());

	m_rfSrcId    = srcId;
	m_rfDstId    = dstId;
	m_rfFlags    = flags;
	m_rfFormat   = format;
	m_rfStreamId = (unsigned short)(mt() % 0xFFFFU) + 1U;
	m_rfSeq      = 0U;
	m_rfFN       = 0U;
	m_rfWaitFN0  = false;
	m_rfIdMask   = 0x00U;

	m_rfFrames = 0U;
	m_rfErrs   = 0U;
	m_rfBits   = 1U;

	m_rfTimeoutTimer.start();

	m_rfState = RPT_RF_STATE::AUDIO;

	m_minRSSI = m_rssi;
	m_maxRSSI = m_rssi;
	m_aveRSSI = m_rssi;
	m_rssiCountTotal = 1U;

	m_rssiAccum = m_rssi;
	m_rssiCount = 1U;

	m_bitErrsAccum = 0U;
	m_bitsCount    = 0U;

	LogMessage("dPMR, received RF %s from %s to %s%s", lateEntry ? "late entry" : "header", describe(srcId).c_str(), CDPMRCoding::idToString(dstId).c_str(), (flags & DPMR_NET_FLAG_EMERGENCY) ? " (emergency)" : "");
	writeJSONRF(lateEntry ? "late_entry" : "start", srcId, dstId);

	if (m_network != nullptr)
		m_network->writeHeader(m_rfStreamId, srcId, dstId, flags);
}

void CDPMRControl::writeEndRF(bool lost, const CDPMREnd* end)
{
	if (m_duplex) {
		while (m_rfFN != 0U) {
			unsigned char silence[TCH_LENGTH];
			for (unsigned int i = 0U; i < DPMR_TCH_COUNT; i++)
				::memcpy(silence + i * DPMR_TCH_LENGTH_BYTES, DPMR_SILENCE_TCH, DPMR_TCH_LENGTH_BYTES);
			queuePayload(m_rfFN, m_rfSrcId, m_rfDstId, m_rfFlags, m_rfFormat, 0U, silence, true);
			m_rfFN = (m_rfFN + 1U) & 0x03U;
		}

		queueEnd(true, end);
	}

	if (m_network != nullptr)
		m_network->writeEnd(m_rfStreamId, m_rfSrcId, m_rfDstId, m_rfFlags, ++m_rfSeq);

	const char* action = lost ? "lost" : "end";
	std::string source = describe(m_rfSrcId);
	std::string dest   = CDPMRCoding::idToString(m_rfDstId);
	float duration     = float(m_rfFrames) / 12.5F;
	float ber          = float(m_rfErrs * 100U) / float(m_rfBits);

	if (m_rssi != 0) {
		if (lost)
			LogMessage("dPMR, transmission lost from %s to %s, %.1f seconds, BER: %.1f%%, RSSI: %d/%d/%d dBm", source.c_str(), dest.c_str(), duration, ber, m_minRSSI, m_maxRSSI, m_aveRSSI / int(m_rssiCountTotal));
		else
			LogMessage("dPMR, received RF end of transmission from %s to %s, %.1f seconds, BER: %.1f%%, RSSI: %d/%d/%d dBm", source.c_str(), dest.c_str(), duration, ber, m_minRSSI, m_maxRSSI, m_aveRSSI / int(m_rssiCountTotal));
		writeJSONRF(action, duration, ber, m_minRSSI, m_maxRSSI, m_aveRSSI / int(m_rssiCountTotal));
	} else {
		if (lost)
			LogMessage("dPMR, transmission lost from %s to %s, %.1f seconds, BER: %.1f%%", source.c_str(), dest.c_str(), duration, ber);
		else
			LogMessage("dPMR, received RF end of transmission from %s to %s, %.1f seconds, BER: %.1f%%", source.c_str(), dest.c_str(), duration, ber);
		writeJSONRF(action, duration, ber);
	}

	m_rfState   = RPT_RF_STATE::LISTENING;
	m_rfIdMask  = 0x00U;
	m_rfWaitFN0 = false;

	m_rfTimeoutTimer.stop();
}

void CDPMRControl::startNet(unsigned int srcId, unsigned int dstId, unsigned char flags, unsigned short streamId, bool lateEntry)
{
	m_netSrcId    = srcId;
	m_netDstId    = dstId;
	m_netFlags    = flags;
	m_netStreamId = streamId;
	m_netFN       = 0U;
	m_netFrames   = 0U;

	m_netTimeoutTimer.start();
	m_networkWatchdog.start();
	m_elapsed.start();

	m_netState      = RPT_NET_STATE::AUDIO;
	m_netBuffering  = true;
	m_netEndPending = false;

	LogMessage("dPMR, received network %s from %s to %s%s", lateEntry ? "late entry" : "header", describe(srcId).c_str(), CDPMRCoding::idToString(dstId).c_str(), (flags & DPMR_NET_FLAG_EMERGENCY) ? " (emergency)" : "");
	writeJSONNet(lateEntry ? "late_entry" : "start", srcId, dstId);

	queueHeader(srcId, dstId, flags, netFormat(), false);
}

void CDPMRControl::playoutNet()
{
	if (m_netJitterCount > 0U) {
		unsigned char entry[JITTER_ENTRY_LENGTH];
		m_netJitter.getData(entry, JITTER_ENTRY_LENGTH);
		m_netJitterCount--;

		unsigned int sld = ((entry[1U] & 0x03U) << 16) | (entry[2U] << 8) | entry[3U];

		queuePayload(m_netFN, m_netSrcId, m_netDstId, entry[0U], netFormat(), sld, entry + 4U, false);
	} else if (m_netEndPending) {
		finishNet();
		return;
	} else {
		unsigned char silence[TCH_LENGTH];
		for (unsigned int i = 0U; i < DPMR_TCH_COUNT; i++)
			::memcpy(silence + i * DPMR_TCH_LENGTH_BYTES, DPMR_SILENCE_TCH, DPMR_TCH_LENGTH_BYTES);

		queuePayload(m_netFN, m_netSrcId, m_netDstId, m_netFlags, netFormat(), 0U, silence, false);
	}

	m_netFN = (m_netFN + 1U) & 0x03U;
	m_netFrames++;
}

void CDPMRControl::finishNet()
{
	unsigned char silence[TCH_LENGTH];
	for (unsigned int i = 0U; i < DPMR_TCH_COUNT; i++)
		::memcpy(silence + i * DPMR_TCH_LENGTH_BYTES, DPMR_SILENCE_TCH, DPMR_TCH_LENGTH_BYTES);

	while (m_netFN != 0U) {
		queuePayload(m_netFN, m_netSrcId, m_netDstId, m_netFlags, netFormat(), 0U, silence, false);
		m_netFN = (m_netFN + 1U) & 0x03U;
	}

	queueEnd(false);

	writeEndNet();
}

void CDPMRControl::writeEndNet()
{
	m_netState = RPT_NET_STATE::IDLE;

	m_netTimeoutTimer.stop();
	m_networkWatchdog.stop();

	m_playoutAccum   = 0U;
	m_netJitter.clear();
	m_netJitterCount = 0U;
	m_netBuffering   = false;
	m_netEndPending  = false;

	if (m_network != nullptr)
		m_network->reset();
}

void CDPMRControl::writeNetwork()
{
	unsigned char buffer[100U];
	unsigned int length = m_network->read(buffer);
	if (length == 0U)
		return;

	if (!m_enabled)
		return;

	if ((m_rfState != RPT_RF_STATE::LISTENING) && (m_netState == RPT_NET_STATE::IDLE))
		return;

	unsigned char type      = buffer[4U];
	unsigned short streamId = (buffer[5U] << 8) | buffer[6U];
	unsigned int srcId      = (buffer[7U] << 16) | (buffer[8U] << 8) | buffer[9U];
	unsigned int dstId      = (buffer[10U] << 16) | (buffer[11U] << 8) | buffer[12U];
	unsigned char flags     = buffer[13U];

	switch (type) {
	case DPMR_NET_TYPE_HEADER:
		if (m_netState == RPT_NET_STATE::IDLE)
			startNet(srcId, dstId, flags, streamId, false);
		break;

	case DPMR_NET_TYPE_VOICE: {
			if (m_netState == RPT_NET_STATE::IDLE)
				startNet(srcId, dstId, flags, streamId, true);

			if ((streamId != m_netStreamId) || m_netEndPending)
				return;

			m_networkWatchdog.start();

			if (m_netTimeoutTimer.isRunning() && m_netTimeoutTimer.hasExpired())
				return;

			if (m_netJitter.freeSpace() < JITTER_ENTRY_LENGTH) {
				LogError("dPMR, overflow in the dPMR jitter buffer");
				return;
			}

			unsigned char entry[JITTER_ENTRY_LENGTH];
			entry[0U] = flags;
			::memcpy(entry + 1U, buffer + 16U, 3U);
			::memcpy(entry + 4U, buffer + DPMR_NET_TCH_OFFSET, TCH_LENGTH);

			m_netJitter.addData(entry, JITTER_ENTRY_LENGTH);
			m_netJitterCount++;
		}
		break;

	case DPMR_NET_TYPE_END:
		if ((m_netState == RPT_NET_STATE::AUDIO) && (streamId == m_netStreamId) && !m_netEndPending) {
			LogMessage("dPMR, received network end of transmission from %s to %s, %.1f seconds", describe(m_netSrcId).c_str(), CDPMRCoding::idToString(m_netDstId).c_str(), float(m_elapsed.elapsed()) / 1000.0F);
			writeJSONNet("end", float(m_elapsed.elapsed()) / 1000.0F);

			m_netEndPending = true;
		}
		break;

	default:
		break;
	}
}

void CDPMRControl::writeQueueRF(const unsigned char* data, unsigned int length)
{
	assert(data != nullptr);

	if (m_netState != RPT_NET_STATE::IDLE)
		return;

	if (m_rfTimeoutTimer.isRunning() && m_rfTimeoutTimer.hasExpired())
		return;

	writeQueue(data, length);
}

void CDPMRControl::writeQueueNet(const unsigned char* data, unsigned int length)
{
	assert(data != nullptr);

	if (m_netTimeoutTimer.isRunning() && m_netTimeoutTimer.hasExpired())
		return;

	writeQueue(data, length);
}

void CDPMRControl::writeQueue(const unsigned char* data, unsigned int length)
{
	unsigned char len = (unsigned char)length;

	if (m_queue.freeSpace() < (length + 1U)) {
		LogError("dPMR, overflow in the dPMR RF queue");
		return;
	}

	m_queue.addData(&len, 1U);
	m_queue.addData(data, len);
}

void CDPMRControl::queueHeader(unsigned int srcId, unsigned int dstId, unsigned char flags, unsigned char format, bool rf)
{
	unsigned char data[HEADER_LENGTH];
	data[0U] = TAG_HEADER;
	data[1U] = 0x00U;

	CDPMRHeader header;
	header.setCalledId(dstId);
	header.setCallingId(srcId);
	header.setCommsMode(flags & DPMR_NET_MODE_MASK);
	header.setEmergency((flags & DPMR_NET_FLAG_EMERGENCY) == DPMR_NET_FLAG_EMERGENCY);
	header.setCommsFormat(format);
	header.encode(data + 2U, m_txCC);

	if (rf)
		writeQueueRF(data, HEADER_LENGTH);
	else
		writeQueueNet(data, HEADER_LENGTH);
}

void CDPMRControl::queueHeader(const CDPMRHeader& header)
{
	unsigned char data[HEADER_LENGTH];
	data[0U] = TAG_HEADER;
	data[1U] = 0x00U;

	CDPMRHeader repeat(header);
	repeat.setCommsFormat(m_rfFormat);
	repeat.encode(data + 2U, m_txCC);

	writeQueueRF(data, HEADER_LENGTH);
}

void CDPMRControl::queuePayload(unsigned char fn, unsigned int srcId, unsigned int dstId, unsigned char flags, unsigned char format, unsigned int sld, const unsigned char* tch, bool rf)
{
	unsigned char data[DATA_LENGTH];
	data[0U] = TAG_DATA;
	data[1U] = 0x00U;

	unsigned char mode = flags & DPMR_NET_MODE_MASK;

	CDPMRCCH cch;
	cch.setFrameNumber(fn);
	cch.setIds(dstId, srcId);
	cch.setCommsMode(mode);
	cch.setCommsFormat(format);
	cch.setEmergency((flags & DPMR_NET_FLAG_EMERGENCY) == DPMR_NET_FLAG_EMERGENCY);
	cch.setSlowData(mode == DPMR_M_VOICE_SLD ? sld : 0U);
	cch.encode(data + 2U, m_txCC);

	::memcpy(data + 2U + DPMR_TCH_OFFSET_BYTES, tch, TCH_LENGTH);

	if (rf)
		writeQueueRF(data, DATA_LENGTH);
	else
		writeQueueNet(data, DATA_LENGTH);
}

void CDPMRControl::queueEnd(bool rf, const CDPMREnd* end)
{
	unsigned char data[END_LENGTH];
	data[0U] = TAG_EOT;
	data[1U] = 0x00U;

	if (end != nullptr) {
		end->encode(data + 2U);
	} else {
		CDPMREnd blank;
		blank.encode(data + 2U);
	}

	if (rf)
		writeQueueRF(data, END_LENGTH);
	else
		writeQueueNet(data, END_LENGTH);
}

void CDPMRControl::readRSSI(const unsigned char* data)
{
	uint16_t raw = 0U;
	raw |= (data[0U] << 8) & 0xFF00U;
	raw |= (data[1U] << 0) & 0x00FFU;

	// Convert the raw RSSI to dBm
	m_rssi = m_rssiMapper->interpolate(raw);
	if (m_rssi != 0)
		LogDebug("dPMR, raw RSSI: %u, reported RSSI: %d dBm", raw, m_rssi);

	if (m_rssi < m_minRSSI)
		m_minRSSI = m_rssi;
	if (m_rssi > m_maxRSSI)
		m_maxRSSI = m_rssi;

	m_aveRSSI += m_rssi;
	m_rssiCountTotal++;

	m_rssiAccum += m_rssi;
	m_rssiCount++;
}

bool CDPMRControl::txFormat(unsigned char rxFormat, unsigned char& format) const
{
	if (m_duplex) {
		if (rxFormat == DPMR_F_UPLINK) {
			format = DPMR_F_DOWNLINK;
			return true;
		}

		LogDebug("dPMR, ignoring RF call with communications format %u, not a Mode 2 uplink", rxFormat);
		return false;
	} else {
		switch (rxFormat) {
		case DPMR_F_PEER:
		case DPMR_F_ALL:
			format = rxFormat;
			return true;
		default:
			LogDebug("dPMR, ignoring RF call with communications format %u, not Mode 1", rxFormat);
			return false;
		}
	}
}

unsigned char CDPMRControl::netFormat() const
{
	return m_duplex ? DPMR_F_DOWNLINK : DPMR_F_PEER;
}

std::string CDPMRControl::describe(unsigned int id) const
{
	std::string callsign = lookup(id);
	if (!callsign.empty())
		return callsign;

	return CDPMRCoding::idToString(id);
}

std::string CDPMRControl::lookup(unsigned int id) const
{
	unsigned int number = CDPMRCoding::idToNumber(id);
	if (number == 0U)
		return "";

	CUserDBentry entry;
	m_lookup->findWithName(number, &entry);

	std::string callsign = entry.get(keyCALLSIGN);
	if (callsign == std::to_string(number))
		return "";

	return callsign;
}

void CDPMRControl::writeJSONRSSI()
{
	if (m_rssi == 0)
		return;

	if (m_rssiCount >= RSSI_COUNT) {
		nlohmann::json json;

		json["timestamp"] = CUtils::createTimestamp();
		json["mode"]      = "dPMR";

		json["value"]     = m_rssiAccum / int(m_rssiCount);

		WriteJSON("RSSI", json);

		m_rssiAccum = 0;
		m_rssiCount = 0U;
	}
}

void CDPMRControl::writeJSONBER(unsigned int bits, unsigned int errs)
{
	m_bitErrsAccum += errs;
	m_bitsCount    += bits;

	if (m_bitsCount >= (BER_COUNT * bits)) {
		nlohmann::json json;

		json["timestamp"] = CUtils::createTimestamp();
		json["mode"]      = "dPMR";

		json["value"]     = float(m_bitErrsAccum * 100U) / float(m_bitsCount);

		WriteJSON("BER", json);

		m_bitErrsAccum = 0U;
		m_bitsCount    = 1U;
	}
}

void CDPMRControl::writeJSONRF(const char* action, unsigned int srcId, unsigned int dstId)
{
	assert(action != nullptr);

	nlohmann::json json;

	writeJSON(json, "rf", action, srcId, dstId);

	WriteJSON("dPMR", json);
}

void CDPMRControl::writeJSONRF(const char* action, float duration, float ber)
{
	assert(action != nullptr);

	nlohmann::json json;

	writeJSON(json, action);

	json["duration"] = duration;
	json["ber"]      = ber;

	WriteJSON("dPMR", json);
}

void CDPMRControl::writeJSONRF(const char* action, float duration, float ber, int minRSSI, int maxRSSI, int aveRSSI)
{
	assert(action != nullptr);

	nlohmann::json json;

	writeJSON(json, action);

	json["duration"] = duration;
	json["ber"]      = ber;

	nlohmann::json rssi;
	rssi["min"] = minRSSI;
	rssi["max"] = maxRSSI;
	rssi["ave"] = aveRSSI;

	json["rssi"] = rssi;

	WriteJSON("dPMR", json);
}

void CDPMRControl::writeJSONNet(const char* action, unsigned int srcId, unsigned int dstId)
{
	assert(action != nullptr);

	nlohmann::json json;

	writeJSON(json, "network", action, srcId, dstId);

	WriteJSON("dPMR", json);
}

void CDPMRControl::writeJSONNet(const char* action, float duration)
{
	assert(action != nullptr);

	nlohmann::json json;

	writeJSON(json, action);

	json["duration"] = duration;

	WriteJSON("dPMR", json);
}

void CDPMRControl::writeJSON(nlohmann::json& json, const char* action)
{
	assert(action != nullptr);

	json["timestamp"] = CUtils::createTimestamp();
	json["action"]    = action;
}

void CDPMRControl::writeJSON(nlohmann::json& json, const char* source, const char* action, unsigned int srcId, unsigned int dstId)
{
	assert(source != nullptr);
	assert(action != nullptr);

	json["timestamp"]   = CUtils::createTimestamp();
	json["source"]      = source;
	json["action"]      = action;
	json["src_id"]      = int(srcId);
	json["src_dialled"] = CDPMRCoding::idToString(srcId);
	json["dst_id"]      = int(dstId);
	json["dst_dialled"] = CDPMRCoding::idToString(dstId);

	json["src_info"]    = lookup(srcId);
}

#endif
