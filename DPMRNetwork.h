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

#if !defined(DPMRNetwork_H)
#define	DPMRNetwork_H

#include "RingBuffer.h"
#include "UDPSocket.h"
#include "Defines.h"

#if defined(USE_DPMR)

#include <string>

const unsigned char DPMR_NET_TYPE_HEADER = 0x00U;
const unsigned char DPMR_NET_TYPE_VOICE  = 0x01U;
const unsigned char DPMR_NET_TYPE_END    = 0x02U;

const unsigned char DPMR_NET_FLAG_EMERGENCY = 0x80U;
const unsigned char DPMR_NET_MODE_MASK      = 0x07U;

const unsigned int DPMR_NET_HEADER_LENGTH = 19U;
const unsigned int DPMR_NET_VOICE_LENGTH  = 55U;
const unsigned int DPMR_NET_TCH_OFFSET    = 19U;

class CDPMRNetwork {
public:
	CDPMRNetwork(const std::string& localAddress, unsigned short localPort, const std::string& gatewayAddress, unsigned short gatewayPort, bool debug);
	~CDPMRNetwork();

	bool open();

	void enable(bool enabled);

	bool writeHeader(unsigned short streamId, unsigned int srcId, unsigned int dstId, unsigned char flags);
	bool writeVoice(unsigned short streamId, unsigned int srcId, unsigned int dstId, unsigned char flags, unsigned char seq, unsigned char fn, unsigned int sld, const unsigned char* tch);
	bool writeEnd(unsigned short streamId, unsigned int srcId, unsigned int dstId, unsigned char flags, unsigned char seq);

	unsigned int read(unsigned char* data);

	void reset();

	bool isConnected() const;

	void close();

	void clock(unsigned int ms);

private:
	CUDPSocket                 m_socket;
	sockaddr_storage           m_addr;
	unsigned int               m_addrLen;
	bool                       m_debug;
	bool                       m_enabled;
	CRingBuffer<unsigned char> m_buffer;

	bool write(unsigned char type, unsigned short streamId, unsigned int srcId, unsigned int dstId, unsigned char flags, unsigned char seq, unsigned char fn, unsigned int sld, const unsigned char* tch);
};

#endif

#endif
