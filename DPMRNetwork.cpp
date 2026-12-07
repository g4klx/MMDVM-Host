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

#include "DPMRNetwork.h"
#include "DPMRDefines.h"
#include "ListenOnly.h"
#include "Utils.h"
#include "Log.h"

#if defined(USE_DPMR)

#include <cassert>
#include <cstring>

const unsigned int BUFFER_LENGTH = 200U;
CDPMRNetwork::CDPMRNetwork(const std::string& localAddress, unsigned short localPort, const std::string& gatewayAddress, unsigned short gatewayPort, bool debug) :
m_socket(localAddress, localPort),
m_addr(),
m_addrLen(0U),
m_debug(debug),
m_enabled(false),
m_buffer(1000U, "dPMR Network")
{
	assert(gatewayPort > 0U);
	assert(!gatewayAddress.empty());

	if (CUDPSocket::lookup(gatewayAddress, gatewayPort, m_addr, m_addrLen) != 0)
		m_addrLen = 0U;
}

CDPMRNetwork::~CDPMRNetwork()
{
}

bool CDPMRNetwork::open()
{
	if (m_addrLen == 0U) {
		LogError("Unable to resolve the address of the dPMR Gateway");
		return false;
	}

	LogMessage("Opening dPMR network connection");

	return m_socket.open(m_addr);
}

void CDPMRNetwork::enable(bool enabled)
{
	if (!enabled && m_enabled)
		m_buffer.clear();

	m_enabled = enabled;
}

bool CDPMRNetwork::writeHeader(unsigned short streamId, unsigned int srcId, unsigned int dstId, unsigned char flags)
{
	return write(DPMR_NET_TYPE_HEADER, streamId, srcId, dstId, flags, 0U, 0U, 0U, nullptr);
}

bool CDPMRNetwork::writeVoice(unsigned short streamId, unsigned int srcId, unsigned int dstId, unsigned char flags, unsigned char seq, unsigned char fn, unsigned int sld, const unsigned char* tch)
{
	assert(tch != nullptr);

	return write(DPMR_NET_TYPE_VOICE, streamId, srcId, dstId, flags, seq, fn, sld, tch);
}

bool CDPMRNetwork::writeEnd(unsigned short streamId, unsigned int srcId, unsigned int dstId, unsigned char flags, unsigned char seq)
{
	return write(DPMR_NET_TYPE_END, streamId, srcId, dstId, flags, seq, 0U, 0U, nullptr);
}

unsigned int CDPMRNetwork::read(unsigned char* data)
{
	assert(data != nullptr);

	if (m_buffer.isEmpty())
		return 0U;

	unsigned char len = 0U;
	m_buffer.getData(&len, 1U);
	m_buffer.getData(data, len);

	return len;
}

void CDPMRNetwork::reset()
{
}

bool CDPMRNetwork::isConnected() const
{
	return m_addrLen != 0U;
}

void CDPMRNetwork::close()
{
	m_socket.close();

	LogMessage("Closing dPMR network connection");
}

void CDPMRNetwork::clock(unsigned int ms)
{
	unsigned char buffer[BUFFER_LENGTH];

	sockaddr_storage address;
	unsigned int addrLen;
	int length = m_socket.read(buffer, BUFFER_LENGTH, address, addrLen);
	if (length <= 0)
		return;

	if (!CUDPSocket::match(m_addr, address)) {
		LogMessage("dPMR, packet received from an invalid source");
		return;
	}

	if (m_debug)
		CUtils::dump(1U, "dPMR Network Data Received", buffer, length);

	if (length < int(DPMR_NET_HEADER_LENGTH) || ::memcmp(buffer, "DPMR", 4U) != 0)
		return;

	switch (buffer[4U]) {
	case DPMR_NET_TYPE_HEADER:
	case DPMR_NET_TYPE_END:
		length = DPMR_NET_HEADER_LENGTH;
		break;
	case DPMR_NET_TYPE_VOICE:
		if (length < int(DPMR_NET_VOICE_LENGTH))
			return;
		length = DPMR_NET_VOICE_LENGTH;
		break;
	default:
		return;
	}

	if (!m_enabled)
		return;

	if (m_buffer.freeSpace() < (unsigned int)(length + 1)) {
		LogWarning("dPMR, network buffer overflow");
		return;
	}

	unsigned char len = (unsigned char)length;
	m_buffer.addData(&len, 1U);
	m_buffer.addData(buffer, len);
}

bool CDPMRNetwork::write(unsigned char type, unsigned short streamId, unsigned int srcId, unsigned int dstId, unsigned char flags, unsigned char seq, unsigned char fn, unsigned int sld, const unsigned char* tch)
{
	// Listen-only: nothing heard on RF goes to the network.
	if (g_listenOnly)
		return true;

	unsigned char buffer[DPMR_NET_VOICE_LENGTH];
	::memset(buffer, 0x00U, DPMR_NET_VOICE_LENGTH);

	buffer[0U] = 'D';
	buffer[1U] = 'P';
	buffer[2U] = 'M';
	buffer[3U] = 'R';

	buffer[4U] = type;

	buffer[5U] = (streamId >> 8) & 0xFFU;
	buffer[6U] = (streamId >> 0) & 0xFFU;

	buffer[7U] = (srcId >> 16) & 0xFFU;
	buffer[8U] = (srcId >> 8) & 0xFFU;
	buffer[9U] = (srcId >> 0) & 0xFFU;

	buffer[10U] = (dstId >> 16) & 0xFFU;
	buffer[11U] = (dstId >> 8) & 0xFFU;
	buffer[12U] = (dstId >> 0) & 0xFFU;

	buffer[13U] = flags;
	buffer[14U] = seq;

	unsigned int length = DPMR_NET_HEADER_LENGTH;

	if (type == DPMR_NET_TYPE_VOICE) {
		buffer[15U] = fn & 0x03U;

		buffer[16U] = (sld >> 16) & 0x03U;
		buffer[17U] = (sld >> 8) & 0xFFU;
		buffer[18U] = (sld >> 0) & 0xFFU;

		::memcpy(buffer + DPMR_NET_TCH_OFFSET, tch, DPMR_TCH_COUNT * DPMR_TCH_LENGTH_BYTES);

		length = DPMR_NET_VOICE_LENGTH;
	}

	if (m_debug)
		CUtils::dump(1U, "dPMR Network Data Sent", buffer, length);

	return m_socket.write(buffer, length, m_addr, m_addrLen);
}

#endif
