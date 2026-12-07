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

#if !defined(DPMRControl_H)
#define	DPMRControl_H

#include "RSSIInterpolator.h"
#include "DPMRNetwork.h"
#include "DPMRDefines.h"
#include "DPMRMessages.h"
#include "DMRLookup.h"
#include "UserDBentry.h"
#include "RingBuffer.h"
#include "StopWatch.h"
#include "Defines.h"
#include "Timer.h"

#if defined(USE_DPMR)

#include <string>

#include <nlohmann/json.hpp>

class CDPMRControl {
public:
	CDPMRControl(unsigned int id, bool selfOnly, unsigned int rxChannelCode, unsigned int txChannelCode, CDPMRNetwork* network, unsigned int timeout, bool duplex, unsigned int jitter, CDMRLookup* lookup, CRSSIInterpolator* rssiMapper);
	~CDPMRControl();

	bool writeModem(unsigned char* data, unsigned int len);

	unsigned int readModem(unsigned char* data);

	void clock(unsigned int ms);

	bool isBusy() const;

	void enable(bool enabled);

private:
	unsigned int               m_id;
	bool                       m_selfOnly;
	unsigned int               m_rxCC;
	unsigned int               m_txCC;
	CDPMRNetwork*              m_network;
	bool                       m_duplex;
	CDMRLookup*                m_lookup;
	CRingBuffer<unsigned char> m_queue;
	RPT_RF_STATE               m_rfState;
	RPT_NET_STATE              m_netState;
	CTimer                     m_rfTimeoutTimer;
	CTimer                     m_netTimeoutTimer;
	CTimer                     m_networkWatchdog;
	CStopWatch                 m_elapsed;
	unsigned int               m_rfSrcId;
	unsigned int               m_rfDstId;
	unsigned char              m_rfFlags;
	unsigned char              m_rfFormat;
	unsigned short             m_rfStreamId;
	unsigned char              m_rfSeq;
	unsigned char              m_rfFN;
	bool                       m_rfWaitFN0;
	unsigned int               m_rfIdParts[4U];
	unsigned char              m_rfIdMask;
	unsigned int               m_rfFrames;
	unsigned int               m_rfErrs;
	unsigned int               m_rfBits;
	unsigned int               m_netSrcId;
	unsigned int               m_netDstId;
	unsigned char              m_netFlags;
	unsigned short             m_netStreamId;
	unsigned char              m_netFN;
	unsigned int               m_netFrames;
	CRSSIInterpolator*         m_rssiMapper;
	int                        m_rssi;
	int                        m_maxRSSI;
	int                        m_minRSSI;
	int                        m_aveRSSI;
	unsigned int               m_rssiCountTotal;
	int                        m_rssiAccum;
	unsigned int               m_rssiCount;
	unsigned int               m_bitsCount;
	unsigned int               m_bitErrsAccum;
	bool                       m_enabled;
	// Network jitter buffer
	CRingBuffer<unsigned char> m_netJitter;
	unsigned int               m_playoutAccum;
	unsigned int               m_jitterSlots;
	unsigned int               m_netJitterCount;
	bool                       m_netBuffering;
	bool                       m_netEndPending;

	bool processHeader(const unsigned char* data);
	bool processData(unsigned char* data);
	bool processEnd(const unsigned char* data);

	void startRF(unsigned int srcId, unsigned int dstId, unsigned char flags, unsigned char format, bool lateEntry);
	void writeEndRF(bool lost, const CDPMREnd* end = nullptr);

	void startNet(unsigned int srcId, unsigned int dstId, unsigned char flags, unsigned short streamId, bool lateEntry);
	void playoutNet();
	void finishNet();
	void writeEndNet();
	void writeNetwork();

	void writeQueueRF(const unsigned char* data, unsigned int length);
	void writeQueueNet(const unsigned char* data, unsigned int length);
	void writeQueue(const unsigned char* data, unsigned int length);

	void queueHeader(unsigned int srcId, unsigned int dstId, unsigned char flags, unsigned char format, bool rf);
	void queueHeader(const CDPMRHeader& header);
	void queuePayload(unsigned char fn, unsigned int srcId, unsigned int dstId, unsigned char flags, unsigned char format, unsigned int sld, const unsigned char* tch, bool rf);
	void queueEnd(bool rf, const CDPMREnd* end = nullptr);

	void readRSSI(const unsigned char* data);

	bool txFormat(unsigned char rxFormat, unsigned char& format) const;
	unsigned char netFormat() const;

	std::string describe(unsigned int id) const;
	std::string lookup(unsigned int id) const;

	void writeJSONRSSI();
	void writeJSONBER(unsigned int bits, unsigned int errs);

	void writeJSONRF(const char* action, unsigned int srcId, unsigned int dstId);
	void writeJSONRF(const char* action, float duration, float ber);
	void writeJSONRF(const char* action, float duration, float ber, int minRSSI, int maxRSSI, int aveRSSI);

	void writeJSONNet(const char* action, unsigned int srcId, unsigned int dstId);
	void writeJSONNet(const char* action, float duration);

	void writeJSON(nlohmann::json& json, const char* action);
	void writeJSON(nlohmann::json& json, const char* source, const char* action, unsigned int srcId, unsigned int dstId);
};

#endif

#endif
