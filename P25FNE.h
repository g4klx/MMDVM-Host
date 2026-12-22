// SPDX-License-Identifier: GPL-2.0-or-later
#ifndef P25FNE_H
#define P25FNE_H
#include "P25PDU.h"
#if defined(USE_P25)
#include "P25NID.h"
#include "P25UDP.h"
#include "P25DataNetwork.h"
#include <map>
#include <string>
#include <vector>

// Conventional CAI registration and optional local RF packet services.
class CP25FNE {
public:
	enum class Event { NONE, OFFER, REGISTERED, REJECTED, DISCONNECT, CONFLICT,
		UDP_SENT, UDP_ACK, UDP_NACK, UDP_RX, UDP_BAD, UDP_WRONG_ADDRESS, TMS_ACK, TMS_REPEAT,
		ARS_SENT, ARS_ACK, ARS_NACK, ARS_INVALID, TEXT_SENT, TEXT_ACK, TEXT_RX, TEXT_REPEAT, TEXT_INVALID,
		TEXT_ROUTED, FRAGMENT_ACK, GATEWAY_TX, GATEWAY_RX, SELECTIVE_RETRY, REQUEST_RETRY, REPAIRED };
	static constexpr uint32_t SERVER = 0x0A000002U;
	struct Reply {
		unsigned char air[4U * P25_LDU_FRAME_LENGTH_BYTES] = {};
		unsigned int length = 0U;
		unsigned int ns = 0U;
		CP25UDP udp;
		uint32_t expectedIP = 0U;
		const char* arsStatus = nullptr;
		unsigned int messageID = 0U;
		unsigned int units = 0U;
		unsigned int target = 0U;
		unsigned int fragment = 0U;
		bool last = true;
		bool retry = false;
		uint32_t retryMask = 0U;
		unsigned int attempt = 0U;
	};
	bool configure(const std::string& ids, bool tmsProbe = false, bool ars = false, bool echo = false, bool route = false,
		const std::string& pool = "", bool motorola = false);
	void setEchoGreeting(const std::u16string& text) { m_greeting = text; }
	void setSinglePDU(bool enabled) { m_singlePDU = enabled; }
	void attach(CP25DataNetwork* link) { m_link=link; }
	bool external() const { return m_link!=nullptr; }
	void snapshot();
	bool restore(const CP25DataNetwork::Frame& packet);
	bool finish(const CP25DataNetwork::Frame& packet);
	Event transmit(const CP25DataNetwork::Frame& packet, CP25NID& nid, bool idle, Reply& reply);
	void reset();
	void clock(unsigned int ms);
	Event repair(CP25PDU& pdu, CP25NID& nid, bool canSend, Reply& reply);
	Event process(const CP25PDU& pdu, CP25NID& nid, bool canSend, Reply& reply);
	unsigned int registeredIP(unsigned int id) const;
	unsigned int reservedIP(unsigned int id) const;
	unsigned int dueProbe() const;
	Event probe(unsigned int id, CP25NID& nid, Reply& reply);
	bool sendUDP(unsigned int id, CP25NID& nid, const CP25UDP& udp, Reply& reply);
	bool queueText(unsigned int id, const std::u16string& text);
private:
	struct Assembly {
		std::vector<unsigned char> data;
		unsigned int window = 0U, total = 0U, offset = 0U;
		unsigned int header = 0U, mfid = 0U;
	};
	struct TextState {
		std::u16string queued;
		std::u16string lastRx;
		Assembly rx;
		std::vector<unsigned char> packet;
		unsigned int part = 0U, sender = 2U, rxTarget = 0U;
		unsigned int delay = 0U, expiry = 0U;
		unsigned int ackWindow = 0U, txID = 0U;
		unsigned int rxWindow = 0U, rxID = 0U;
		bool retry = false, retried = false;
		bool delivered = false;
	};
	struct RetryState {
		std::vector<unsigned char> payload;
		unsigned int sequenceField = 0U, attempts = 0U, cooldown = 0U;
	};
	struct Peer {
		RetryState arq;
		CP25PDU::Repair inbound;
		unsigned int session = 0U, requestID = 0U;
		bool arsReady = false;
		bool recovering = false;
		bool restoreBlocked = false;
		unsigned int recoveryWindow = 0U;
		unsigned int ip = 0U;
		unsigned int pending = 0U;
		unsigned int lease = 0U;
		unsigned int cooldown = 0U;
		unsigned int ns = 0U;
		unsigned int next = 0U;
		unsigned int request = 0U;
		unsigned int mfid = 0U;
		unsigned int probeDelay = 0U;
		unsigned int probeWindow = 0U;
		unsigned int udpPending = 0U;
		unsigned int udpNS = 0U;
		bool arsPending = false;
		bool assignedIP = false;
		unsigned int arsDelay = 0U;
		unsigned int tmsWindow = 0U;
		bool tmsReady = false;
		unsigned int tmsNS = 0U;
		TextState text;
	};
	Event receiveFragment(Peer& peer, const CP25PDU& pdu, CP25NID& nid, Reply& reply);
	Event forward(Peer& peer, const CP25PDU& pdu, CP25NID& nid, Reply& reply, const unsigned char* ip, unsigned int size);
	void status(unsigned int id, Peer& peer, unsigned int result);
	bool appendUDP(Peer& peer, Reply& reply, CP25NID& nid, unsigned char* header, const unsigned char* payload, unsigned int size);
	Event retryBlocks(Peer& peer, const CP25PDU& pdu, CP25NID& nid, Reply& reply);
	void release(unsigned int id, Peer& peer);
	CP25DataNetwork* m_link = nullptr;
	unsigned int m_session = 0U;
	bool m_firstSnapshot = true;
	unsigned int m_restoreWindow = 0U;
	bool sendText(unsigned int id, Peer& peer, CP25NID& nid, Reply& reply);
	bool localDestination(unsigned int ip) const;
	Event receiveText(Peer& peer, const CP25PDU& pdu, CP25NID& nid, Reply& reply);
	bool m_tmsProbe = false;
	bool m_ars = false;
	bool m_echo = false;
	bool m_route = false;
	bool m_singlePDU = false;
	std::u16string m_greeting = u"P25 TEST";
	unsigned int m_nextTextID = 1U;
	uint16_t m_ident = 0x5177U;
	std::map<unsigned int, Peer> m_peers;
	// Reservations survive disconnects and reset. Peer::ip is the observed RF address.
	std::vector<unsigned int> m_order;
	uint32_t m_firstIP = 0U, m_lastIP = 0U;
	bool m_motorola = false;
	uint32_t logicalIP(unsigned int id, const Peer& peer) const;
	bool reportAddress(unsigned int id, const Peer& peer, bool changed);
};
#endif
#endif
