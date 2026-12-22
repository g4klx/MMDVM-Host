/*
*   Copyright (C) 2016-2019,2023 by Jonathan Naylor G4KLX
*   Copyright (C) 2018 by Bryan Biedenkapp <gatekeep@gmail.com> N2PLL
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

#if !defined(P25Control_H)
#define	P25Control_H

#include "RSSIInterpolator.h"
#include "P25LowSpeedData.h"
#include "RingBuffer.h"
#include "P25Network.h"
#include "DMRLookup.h"
#include "P25Audio.h"
#include "Defines.h"
#include "P25Data.h"
#include "P25APRSWriter.h"
#include "P25NID.h"
#include "P25PDU.h"
#include "P25FNE.h"
#include "Modem.h"
#include "Timer.h"

#if defined(USE_P25)

#include <cstdio>
#include <vector>

#include <nlohmann/json.hpp>

class CP25Control {
public:
	CP25Control(unsigned int nac, unsigned int id, bool selfOly, bool uidOverride, CP25Network* network, unsigned int timeout, bool duplex, CDMRLookup* lookup, bool remoteGateway, bool softId, CP25APRSWriter* aprs, CRSSIInterpolator* rssiMapper);
	~CP25Control();

	// IDs let in as well as the station's own while Self Only is on.
	void setWhiteList(const std::vector<unsigned int>& whiteList);

	bool writeModem(unsigned char* data, unsigned int len);

	unsigned int readModem(unsigned char* data);

	void clock(unsigned int ms);
	void enableDataGateway(unsigned int port);

	bool isBusy() const;

	void enable(bool enabled);
	void configureFNE(const std::string& ids, bool tmsProbe = false, bool ars = false, bool echo = false,
		bool route = false, bool singlePDU = false, const std::string& pool = "", bool motorola = false);

private:
	unsigned int               m_nac;
	unsigned int               m_id;
	bool                       m_selfOnly;
	std::vector<unsigned int>  m_whiteList;

	bool isAllowed(unsigned int srcId) const;
	bool                       m_uidOverride;
	bool                       m_remoteGateway;
	CP25Network*               m_network;
	bool                       m_duplex;
	CDMRLookup*                m_lookup;
	CRingBuffer<unsigned char> m_queue;
	RPT_RF_STATE               m_rfState;
	RPT_NET_STATE              m_netState;
	CTimer                     m_rfTimeout;
	CTimer                     m_netTimeout;
	CTimer                     m_networkWatchdog;
	unsigned int               m_rfFrames;
	unsigned int               m_rfBits;
	unsigned int               m_rfErrs;
	// unsigned int            m_rfUndecodableLC;
	unsigned int               m_netFrames;
	unsigned int               m_netLost;
	CP25NID                    m_nid;
	unsigned char              m_lastDUID;
	CP25Audio                  m_audio;
	CP25Data                   m_rfData;
	// CP25Data                m_rfLastLDU1;
	// CP25Data                m_rfLastLDU2;
	CP25Data                   m_netData;
	CP25LowSpeedData           m_rfLSD;
	CP25LowSpeedData           m_netLSD;
	bool                       m_softIdEnabled;
	unsigned char              m_softId[12U];
	unsigned int               m_softIdPtr;
	CP25APRSWriter*            m_aprs;
	unsigned char*             m_netLDU1;
	unsigned char*             m_netLDU2;
	unsigned char*             m_lastIMBE;
	unsigned char*             m_rfLDU;
	CP25PDU                    m_rfPDU;
	CTimer                     m_pduTimer;
	CP25FNE                    m_fne;
	CP25DataNetwork            m_dataLink;
	void handleFNE();
	bool allowFNE(unsigned int id) const;
	void reportFNE(unsigned int id, CP25FNE::Event event, const CP25FNE::Reply& reply);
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

	void writeQueueRF(const unsigned char* data, unsigned int length);
	void writeQueueNet(const unsigned char* data, unsigned int length);
	void writeNetwork(const unsigned char *data, unsigned char type, bool end);
	void writeNetwork();

	void setBusyBits(unsigned char* data, unsigned int ssOffset, bool b1, bool b2);
	void addBusyBits(unsigned char* data, unsigned int length, bool b1, bool b2);

	void checkNetLDU1();
	void checkNetLDU2();

	void insertMissingAudio(unsigned char* data);

	void setSoftId(const std::string& text);
	void addSoftId();

	void checkEmbeddedGPS(const unsigned char* frame);

	bool receivePDU(const unsigned char* data, unsigned int length);
	void resetPDU();
	void createRFHeader();

	void createNetHeader();
	void createNetLDU1();
	void createNetLDU2();
	void createNetTerminator();

	void writeJSONRSSI();
	void writeJSONBER();

	void writeJSONRF(const char* action, unsigned int srcId, const std::string& srcInfo, bool grp, unsigned int dstId);
	void writeJSONRF(const char* action, float duration, float ber);
	void writeJSONRF(const char* action, float duration, float ber, int minRSSI, int maxRSSI, int aveRSSI);

	void writeJSONNet(const char* action, unsigned int srcId, const std::string& srcInfo, bool grp, unsigned int dstId);
	void writeJSONNet(const char* action, float duration, float loss);

	void writeJSON(nlohmann::json& json, const char* action);
	void writeJSON(nlohmann::json& json, const char* source, const char* action, unsigned int srcId, const std::string& srcInfo, bool grp, unsigned int dstId);
};

#endif

#endif

