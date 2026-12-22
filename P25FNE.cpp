// SPDX-License-Identifier: GPL-2.0-or-later
#include "P25FNE.h"
#if defined(USE_P25)
#include "P25Trellis.h"
#include "P25TMS.h"
#include "P25Utils.h"
#include "CRC.h"
#include "Sync.h"
#include <cstring>
#include <cstdint>
#include <algorithm>

namespace {
// Finish on 70 information bits + 2 status bits. The two PDUs each
// have their own sync, NID, CRC and terminator, even in one modem write.
constexpr unsigned int ACK_BYTES = 5U * 9U;
constexpr unsigned int ACCEPT_BYTES = 8U * 9U;
static_assert(ACK_BYTES + ACCEPT_BYTES + 2U * P25_TERM_FRAME_LENGTH_BYTES <= P25_LDU_FRAME_LENGTH_BYTES,
	"FNE response exceeds one modem frame");

void preamble(unsigned char* out, CP25NID& nid, unsigned char duid, unsigned int length)
{
	CSync::addP25Sync(out);
	nid.encode(out, duid);
	for (unsigned int i = 8U; i < length; i += 9U)
		out[i] |= (i / 9U) % 2U == 0U ? 3U : 2U; // idle / unknown
}

void put32(unsigned char* dst, unsigned int x)
{
	for (unsigned int i = 0U; i < 4U; ++i)
		dst[i] = static_cast<unsigned char>(x >> (24U - 8U*i));
}

constexpr unsigned int MAX_BLOCKS = 6U;
constexpr unsigned int MAX_PACKET = MAX_BLOCKS * 16U - 4U;
constexpr unsigned int FRAGMENT = 4U * 16U - 4U; // leave room for two leading TDUs
constexpr unsigned int MAX_TEXT_PACKET = 28U + P25TMS::MAX_BYTES;
constexpr unsigned int MAX_TEXT_BLOCKS = (MAX_TEXT_PACKET + 4U + 15U) / 16U;
static_assert(MAX_TEXT_BLOCKS <= 32U, "selective retry mask too small");
static_assert(((112U + (MAX_TEXT_BLOCKS + 1U) * P25_PDU_FEC_LENGTH_BITS + 69U) / 70U) * 9U +
	3U * P25_TERM_FRAME_LENGTH_BYTES <= sizeof(CP25FNE::Reply::air), "TMS burst exceeds modem queue");
static_assert(MAX_TEXT_PACKET <= FRAGMENT * 8U, "FSN would wrap");
constexpr uint16_t TMS_PORT = 4007U;
constexpr uint16_t ARS_PORT = 4005U;
constexpr uint16_t LRRP_PORT = 4001U;

// Only device registration, never user login. Skip the two optional
// length-prefixed fields without copying or exposing their contents.
const char* arsError(const CP25UDP& udp, unsigned int id)
{
	const auto* p = udp.payload;
	if (udp.size < 7U || ((unsigned(p[0]) << 8) | p[1]) != udp.size - 2U)
		return "length";
	if (p[2] != 0xF0U || (p[3] != 0x20U && p[3] != 0x40U))
		return "header";
	const std::string rid = std::to_string(id);
	if (p[4] > udp.size - 7U || p[4] != rid.size() || ::memcmp(p + 5U, rid.data(), rid.size()) != 0)
		return "device_id";
	unsigned int pos = 5U + p[4];
	for (unsigned int i = 0U; i < 2U; ++i) {
		if (pos >= udp.size)
			return "fields";
		const unsigned int length = p[pos++];
		if (length > udp.size - pos)
			return "fields";
		pos += length;
	}
	return pos == udp.size ? nullptr : "trailing";
}

unsigned int airBit(unsigned int bit)
{
	return bit + 2U * (bit / 70U);
}

// Build one independently terminated RF PDU. Both header and body are
// interleaved at bit offsets, since a coded block spans 196 bits.
bool appendPDU(CP25FNE::Reply& reply, CP25NID& nid, unsigned char* header,
	const unsigned char* payload, unsigned int size, uint32_t selected = 0U)
{
	if (size > MAX_TEXT_PACKET || (size && !payload))
		return false;
	const unsigned int blocks = size ? (size + 4U + 15U) / 16U : 0U;
	unsigned int count = 0U;
	for (unsigned int i = 0U; i < blocks; ++i)
		if (!selected || (selected & (1U << i))) ++count;
	if (selected && !count) return false;
	const unsigned int bits = 112U + (count + 1U) * P25_PDU_FEC_LENGTH_BITS;
	const unsigned int length = ((bits + 69U) / 70U) * 9U;
	if (reply.length + length + P25_TERM_FRAME_LENGTH_BYTES > sizeof(reply.air))
		return false;
	header[6U] = (selected ? 0U : 0x80U) | count;
	header[7U] = blocks && !selected ? blocks * 16U - size - 4U : 0U;
	CCRC::addCCITT162(header, 12U);
	unsigned char* out = reply.air + reply.length;
	unsigned char fec[P25_PDU_FEC_LENGTH_BYTES] = {};
	CP25Trellis trellis;
	trellis.encode12(header, fec);
	CP25Utils::encode(fec, out, airBit(112U), airBit(308U));
	if (blocks) {
		unsigned char body[MAX_TEXT_BLOCKS * 16U] = {};
		::memcpy(body, payload, size);
		const unsigned int end = blocks * 16U - 4U;
		put32(body + end, CP25PDU::packetCRC(body, end));
		// Keep original serial numbers and packet CRC, compact only the
		// transmitted positions. The receiver already has the other blocks.
		unsigned int pos = 308U;
		for (unsigned int i = 0U; i < blocks; ++i) {
			if (selected && !(selected & (1U << i))) continue;
			unsigned char block[18U] = {};
			block[0U] = i << 1;
			::memcpy(block + 2U, body + i * 16U, 16U);
			const unsigned int crc = CP25PDU::blockCRC(block);
			block[0U] |= crc >> 8;
			block[1U] = crc & 0xFFU;
			trellis.encode34(block, fec);
			CP25Utils::encode(fec, out, airBit(pos), airBit(pos + P25_PDU_FEC_LENGTH_BITS));
			pos += P25_PDU_FEC_LENGTH_BITS;
		}
	}
	preamble(out, nid, P25_DUID_PDU, length);
	preamble(out + length, nid, P25_DUID_TERM, P25_TERM_FRAME_LENGTH_BYTES);
	reply.length += length + P25_TERM_FRAME_LENGTH_BYTES;
	return true;
}

void encode(CP25FNE::Reply& reply, CP25NID& nid, const CP25PDU& req, bool accept, unsigned int ip)
{
	unsigned char header[12U] = {};
	header[0U] = accept ? 0x76U : 0x23U;
	header[1U] = accept ? 0xE0U : (0x08U | req.sequence());
	::memcpy(header + 2U, req.header() + 2U, 4U);
	unsigned char body[12U] = {};
	if (accept) {
		header[8U] = 0x88U | (reply.ns << 4);
		body[0U] = 0x40U;
		::memcpy(body + 1U, header + 3U, 3U);
		put32(body + 8U, ip);
	}
	appendPDU(reply, nid, header, body, accept ? 12U : 0U);
}

void tick(unsigned int& remaining, unsigned int ms)
{
	remaining = remaining > ms ? remaining - ms : 0U;
}

bool privateAddress(const std::string& value, uint32_t& result)
{
	uint32_t ip = 0U;
	unsigned int parts = 0U, digits = 0U, octet = 0U;
	for (char ch : value + ".") {
		if (ch == '.') {
			if (!digits || ++parts > 4U) return false;
			ip = (ip << 8) | octet;
			digits = octet = 0U;
		} else {
			if (ch < '0' || ch > '9' || (digits && !octet) || ++digits > 3U) return false;
			octet = octet * 10U + (ch - '0');
			if (octet > 255U) return false;
		}
	}
	if (parts != 4U || !(ip & 255U) || (ip & 255U) == 255U) return false;
	result = ip;
	return (ip >> 24) == 10U || (ip >> 20) == 0xAC1U || (ip >> 16) == 0xC0A8U;
}
}

bool CP25FNE::configure(const std::string& ids, bool tmsProbe, bool ars, bool echo, bool route,
	const std::string& pool, bool motorola)
{
	m_peers.clear();
	m_order.clear();
	m_firstIP = m_lastIP = 0U;
	m_motorola = false;
	m_tmsProbe = tmsProbe;
	m_ars = ars;
	m_echo = echo && ars && tmsProbe;
	m_route = route && ars && tmsProbe;
	uint32_t first = 0U, last = 0U;
	if (!pool.empty()) {
		const auto dash = pool.find('-');
		if (dash == std::string::npos || !privateAddress(pool.substr(0,dash),first) ||
			!privateAddress(pool.substr(dash+1U),last) || first > last || (first >> 8) != (last >> 8) ||
			(first <= SERVER && SERVER <= last))
			return false;
	} else if (motorola) return false;
	if (ids.empty()) return true;
	std::map<unsigned int, Peer> peers;
	std::vector<unsigned int> order;
	unsigned int id = 0U;
	for (char ch : ids + ",") {
		if (ch == ',') {
			if (id == 0U || id >= 0xFFFFFFU || peers.size() >= 32U || !peers.emplace(id, Peer{}).second)
				return false;
			if (first && (id == 2U || order.size() > last - first)) return false;
			order.push_back(id);
			id = 0U;
		} else if (ch >= '0' && ch <= '9' && id <= 0xFFFFFFU / 10U) {
			id = id * 10U + (ch - '0');
		} else {
			return false;
		}
	}
	m_peers.swap(peers);
	if (first) {
		m_order.swap(order);
		m_firstIP = first;
		m_lastIP = last;
		m_motorola = motorola;
	}
	return true;
}

unsigned int CP25FNE::reservedIP(unsigned int id) const
{
	const auto it = std::find(m_order.begin(),m_order.end(),id);
	return it == m_order.end() ? 0U : m_firstIP + static_cast<unsigned int>(it - m_order.begin());
}

uint32_t CP25FNE::logicalIP(unsigned int id, const Peer& peer) const
{
	return m_firstIP ? reservedIP(id) : peer.ip;
}

void CP25FNE::reset()
{
	for (auto& pair : m_peers)
		release(pair.first, pair.second);
}

using Link = CP25DataNetwork;

void CP25FNE::release(unsigned int id, Peer& p)
{
	if (m_link && p.session)
		m_link->write(Link::DOWN,id,p.session);
	p=Peer{};
	p.restoreBlocked = true;
}

bool CP25FNE::reportAddress(unsigned int id, const Peer& p, bool changed)
{
	const uint32_t ip = logicalIP(id,p);
	unsigned int flags = changed ? 0U : (p.recovering ? 3U : unsigned(p.arsReady));
	if (ip != p.ip) flags |= Link::RF_ALIAS;
	return m_link->write(changed ? Link::IP : Link::UP,id,p.session,p.lease,ip,flags);
}

void CP25FNE::snapshot()
{
	m_restoreWindow = m_firstSnapshot ? 10000U : 0U;
	if (m_firstIP) {
		// Publish the full assignment before UP/RESTORE, including offline IDs.
		unsigned char ids[32U * 4U] = {};
		for (unsigned int i = 0U; i < m_order.size(); ++i)
			put32(ids + 4U*i,m_order[i]);
		if (!m_link->write(Link::IP_POOL,0U,0U,m_lastIP,m_firstIP,m_motorola,ids,4U*m_order.size()))
			return;
	}
	for (auto& item : m_peers) {
		Peer& p=item.second;
		p.requestID=0U;
		p.arq = RetryState{};
		p.inbound = CP25PDU::Repair{};
		if (p.lease)
			reportAddress(item.first,p,false);
	}
	m_link->write(Link::SNAPSHOT,0U,0U,0U,0U,m_firstSnapshot);
	m_firstSnapshot = false;
}

// Only the first snapshot of a new host may request recovery. A reconnect
// to a running host must never resurrect a peer that has left the channel.
bool CP25FNE::restore(const Link::Frame& f)
{
	auto it = m_peers.find(f.id);
	if (!m_link || !m_restoreWindow || f.op != Link::RESTORE || it == m_peers.end() ||
		f.id == 2U || f.session || !f.data.empty() || !f.request || f.request > 3600000U ||
		(f.flags && (!m_motorola || f.flags != Link::RF_ALIAS)))
		return false;
	const uint32_t automatic = 0xD0000001U | (f.id << 4);
	if (f.ip != (m_firstIP ? reservedIP(f.id) : automatic)) return false;
	const uint32_t rfIP = f.flags ? automatic : f.ip;
	Peer& p = it->second;
	if (p.lease || p.pending || p.cooldown || p.restoreBlocked)
		return false;
	for (const auto& pair : m_peers)
		if ((pair.second.lease || pair.second.pending) && pair.second.ip == rfIP)
			return false;
	p = Peer{};
	p.session = ++m_session;
	p.ip = rfIP;
	p.mfid = 0x90U; // Motorola auto-address profile, standard MFID 0 also accepted
	p.lease = f.request;
	p.recovering = true;
	p.recoveryWindow = 50000U;
	p.next = 1U;
	if (reportAddress(f.id,p,false))
		return true;
	p = Peer{};
	return false;
}

// An application receipt can arrive before (or instead of) the RF ACK.
// Retire only that transaction. Never manufacture a link-layer ACK.
bool CP25FNE::finish(const Link::Frame& f)
{
	auto it = m_peers.find(f.id);
	if (!m_link || f.op != Link::FINISH || !f.request || f.flags || !f.data.empty() || it == m_peers.end())
		return false;
	Peer& p = it->second;
	if (!p.lease || !p.udpPending || p.arsPending || f.session != p.session || f.ip != logicalIP(f.id,p) || f.request != p.requestID)
		return false;
	p.udpPending = p.requestID = 0U;
	p.arq = RetryState{};
	return true;
}

void CP25FNE::status(unsigned int id, Peer& p, unsigned int result)
{
	p.arq = RetryState{};
	if (m_link && p.requestID)
		m_link->write(Link::STATUS,id,p.session,p.requestID,logicalIP(id,p),result);
	p.requestID=0U;
}

CP25FNE::Event CP25FNE::forward(Peer& p,const CP25PDU& pdu,CP25NID& nid,Reply& reply,
	const unsigned char* ip,unsigned int size)
{
	// A fresh service response in the final minute renews an active
	// registration. A host reconnect or an RF ACK alone never does.
	const auto& udp = reply.udp;
	const bool service = p.tmsWindow && udp.src == p.ip && udp.dst == SERVER &&
		udp.sport == TMS_PORT && udp.dport == TMS_PORT && udp.size == 4U &&
		!udp.payload[0] && udp.payload[1] == 2U && (udp.payload[2] & 31U) == 31U && !udp.payload[3];
	const unsigned int renewal = service && p.lease <= 60000U ? 3600000U : 0U;
	const uint32_t src = logicalIP(pdu.llid(),p);
	uint32_t dst = udp.dst;
	if (m_firstIP && dst != SERVER && dst != 0xD0000021U) {
		for (const auto& pair : m_peers)
			if (pair.second.lease && !pair.second.recovering && pair.second.ip == dst) {
				dst = logicalIP(pair.first,pair.second);
				break;
			}
	}
	unsigned char translated[1024U];
	if (src != udp.src || dst != udp.dst) {
		CP25UDP packet = udp;
		packet.src = src;
		packet.dst = dst;
		if (packet.encode(translated,sizeof(translated),uint16_t(ip[4] << 8 | ip[5])) != size)
			return Event::UDP_BAD;
		ip = translated;
	}
	if (!m_link->write(Link::RX,pdu.llid(),p.session,renewal,src,0,ip,size))
		return Event::NONE;
	if (service) p.tmsWindow = 0U;
	if (renewal) p.lease = renewal;
	encode(reply,nid,pdu,false,0U);
	return Event::GATEWAY_RX;
}

CP25FNE::Event CP25FNE::transmit(const Link::Frame& f,CP25NID& nid,bool idle,Reply& reply)
{
	reply=Reply{};
	if (!m_link || f.op!=Link::TX) return Event::NONE;
	auto reject=[&](unsigned int reason) {
		m_link->write(Link::STATUS,f.id,f.session,f.request,f.ip,reason);
		return Event::NONE;
	};
	CP25UDP udp;
	auto it=m_peers.find(f.id);
	if (!f.request || it==m_peers.end() || !it->second.lease || f.session!=it->second.session ||
		f.ip!=logicalIP(f.id,it->second) || f.data.size()>MAX_TEXT_PACKET || !udp.decode(f.data.data(),f.data.size()) ||
		udp.src!=SERVER || udp.dst!=f.ip || udp.src==udp.dst || udp.sport!=udp.dport ||
		(udp.dport!=ARS_PORT && udp.dport!=TMS_PORT && udp.dport!=LRRP_PORT))
		return reject(Link::INVALID);
	// Only the one-shot immediate request with a four-byte transaction ID.
	static const unsigned char immediate[] = {0x05U,0x06U,0x22U,0x04U};
	if (udp.dport==LRRP_PORT && (udp.size!=8U || ::memcmp(udp.payload,immediate,sizeof(immediate))))
		return reject(Link::INVALID);
	Peer& p=it->second;
	if (!idle || p.udpPending) return reject(Link::BUSY);
	const bool ars=udp.dport==ARS_PORT;
	static const unsigned char probe[] = {0U,3U,0xF0U,0U,3U};
	const bool check = udp.dport==TMS_PORT && udp.size == sizeof(probe) && !::memcmp(udp.payload,probe,sizeof(probe));
	if (p.recovering ? !check : (!ars && !p.arsReady))
		return reject(Link::INVALID);
	const unsigned int ns=ars ? 0U : p.next;
	unsigned char header[12U]={0x76U,0xC4U};
	put32(header+2U,f.id);
	header[8U]=0x88U | (ns<<4);
	constexpr unsigned int term=P25_TERM_FRAME_LENGTH_BYTES;
	for (unsigned int i=0U;i<2U;++i) {
		preamble(reply.air+reply.length,nid,P25_DUID_TERM,term);
		reply.length+=term;
	}
	const unsigned char* payload = f.data.data();
	unsigned char translated[MAX_TEXT_PACKET];
	if (p.ip != f.ip) {
		udp.dst = p.ip;
		if (udp.encode(translated,sizeof(translated),uint16_t(payload[4] << 8 | payload[5])) != f.data.size())
			return reject(Link::INVALID);
		payload = translated;
	}
	if (!appendUDP(p,reply,nid,header,payload,f.data.size())) {
		reply.length=0U;
		return reject(Link::INVALID);
	}
	p.requestID=f.request;
	if (check) p.tmsWindow = 16000U;
	p.arsPending=ars;
	p.udpPending=12000U;
	p.udpNS=reply.ns=ns;
	p.next=(ns+1U)&7U;
	m_link->write(Link::STATUS,f.id,f.session,f.request,f.ip,Link::QUEUED);
	return Event::GATEWAY_TX;
}

bool CP25FNE::appendUDP(Peer& p, Reply& reply, CP25NID& nid, unsigned char* header,
	const unsigned char* payload, unsigned int size)
{
	if (!appendPDU(reply,nid,header,payload,size))
		return false;
	p.arq.payload.assign(payload,payload+size);
	p.arq.sequenceField = header[8];
	p.arq.attempts = p.arq.cooldown = 0U;
	return true;
}

CP25FNE::Event CP25FNE::retryBlocks(Peer& p, const CP25PDU& pdu, CP25NID& nid, Reply& reply)
{
	auto& a = p.arq;
	if (!p.lease || !p.udpPending || a.payload.empty() || a.attempts >= 2U || a.cooldown ||
		(m_link && (!m_link->connected() || !p.requestID)) ||
		(pdu.header()[1] & 7U) != p.udpNS || (pdu.mfid() && pdu.mfid() != p.mfid))
		return Event::NONE;
	const uint32_t mask = pdu.retryMask((a.payload.size() + 4U + 15U) / 16U);
	if (!mask) return Event::NONE;
	unsigned char header[12U] = {0x76U,0xC4U};
	put32(header + 2U,pdu.llid());
	header[8] = a.sequenceField & 0x7FU; // SYN clear, same N(S) and FSNF
	for (unsigned int i = 0; i < 2; ++i) {
		preamble(reply.air + reply.length,nid,P25_DUID_TERM,P25_TERM_FRAME_LENGTH_BYTES);
		reply.length += P25_TERM_FRAME_LENGTH_BYTES;
	}
	if (!appendPDU(reply,nid,header,a.payload.data(),a.payload.size(),mask)) {
		reply = Reply{};
		return Event::NONE;
	}
	reply.retryMask = mask;
	reply.ns = p.udpNS;
	reply.attempt = ++a.attempts;
	a.cooldown = 250U;
	// Keep the original request, ACK deadline and gateway transaction.
	return Event::SELECTIVE_RETRY;
}

CP25FNE::Event CP25FNE::repair(CP25PDU& pdu, CP25NID& nid, bool canSend, Reply& reply)
{
	reply = Reply{};
	auto it = m_peers.find(pdu.llid());
	if (!canSend || it == m_peers.end() || !it->second.lease ||
		(m_link && !m_link->connected()) || (!m_link && !m_ars && !m_tmsProbe && !m_echo && !m_route))
		return Event::NONE;
	auto& saved = it->second.inbound;
	const auto result = pdu.combine(saved);
	reply.ns = pdu.sequence();
	if (result == CP25PDU::Result::COMPLETE)
		return Event::REPAIRED;
	if (result != CP25PDU::Result::PARTIAL || saved.attempts >= 2U)
		return Event::NONE;

	// TIA-102.BAAA-A 6.5: outbound, class 2, type 0, N(R) = N(S).
	// One half-rate block. Set all unused flags, including bits 32..63.
	unsigned char h[12] = {0x23U};
	h[1] = 0x80U | reply.ns;
	::memcpy(h + 2U,pdu.header() + 2U,4U);
	h[6] = 0x81U;
	CCRC::addCCITT162(h,12U);
	unsigned char flags[12] = {};
	const uint64_t received = ~uint64_t(saved.missing);
	for (unsigned int i = 0; i < 8; ++i)
		flags[i] = static_cast<unsigned char>(received >> (8*i));
	put32(flags + 8U,CP25PDU::packetCRC(flags,8U));
	unsigned char fec[P25_PDU_FEC_LENGTH_BYTES] = {};
	CP25Trellis trellis;
	trellis.encode12(h,fec);
	CP25Utils::encode(fec,reply.air,airBit(112U),airBit(308U));
	trellis.encode12(flags,fec);
	CP25Utils::encode(fec,reply.air,airBit(308U),airBit(504U));
	preamble(reply.air,nid,P25_DUID_PDU,ACCEPT_BYTES);
	preamble(reply.air + ACCEPT_BYTES,nid,P25_DUID_TERM,P25_TERM_FRAME_LENGTH_BYTES);
	reply.length = ACCEPT_BYTES + P25_TERM_FRAME_LENGTH_BYTES;
	reply.retryMask = saved.missing;
	reply.attempt = ++saved.attempts;
	return Event::REQUEST_RETRY;
}

void CP25FNE::clock(unsigned int ms)
{
	tick(m_restoreWindow, ms);
	for (auto& pair : m_peers) {
		Peer& peer = pair.second;
		tick(peer.recoveryWindow, ms);
		if (peer.recovering && !peer.recoveryWindow) {
			release(pair.first,peer);
			continue;
		}
		if (peer.pending && ms >= peer.pending)
			peer.ip = 0U;
		tick(peer.pending, ms);
		if (peer.lease && ms >= peer.lease) {
			release(pair.first,peer);
			continue;
		}
		tick(peer.lease, ms);
		tick(peer.cooldown, ms);
		tick(peer.arq.cooldown, ms);
		if (peer.inbound.window && ms >= peer.inbound.window)
			peer.inbound = CP25PDU::Repair{};
		tick(peer.inbound.window, ms);
		tick(peer.probeDelay, ms);
		tick(peer.probeWindow, ms);
		const bool timeout = peer.udpPending && ms >= peer.udpPending;
		if (timeout) {
			status(pair.first,peer,Link::TIMEOUT);
			peer.arsPending=false;
		}
		tick(peer.udpPending, ms);
		tick(peer.arsDelay, ms);
		tick(peer.tmsWindow, ms);
		auto& t = peer.text;
		tick(t.delay, ms);
		tick(t.expiry, ms);
		tick(t.ackWindow, ms);
		tick(t.rxWindow, ms);
		tick(t.rx.window, ms);
		if (!t.rx.window)
			t.rx.data.clear();
		if (timeout && !t.packet.empty()) {
			if (t.retried)
				t.expiry = 0U;
			else
				t.retry = true;
		}
		if (!t.expiry) {
			t.retry = false;
			t.queued.clear();
			t.packet.clear();
		}
		if (!t.rxWindow)
			t.lastRx.clear();
	}
}

unsigned int CP25FNE::registeredIP(unsigned int id) const
{
	auto it = m_peers.find(id);
	return it != m_peers.end() && it->second.lease && !it->second.recovering ? logicalIP(id,it->second) : 0U;
}

unsigned int CP25FNE::dueProbe() const
{
	if (m_tmsProbe) {
		for (const auto& pair : m_peers) {
			const Peer& p = pair.second;
			const bool textDue = p.tmsReady && p.text.expiry && !p.text.delay &&
				(!p.text.ackWindow || p.text.delivered);
			if (p.lease && !p.udpPending && ((p.probeWindow && !p.probeDelay) || textDue))
				return pair.first;
		}
	}
	return 0U;
}

bool CP25FNE::sendUDP(unsigned int id, CP25NID& nid, const CP25UDP& udp, Reply& reply)
{
	reply = Reply{};
	auto it = m_peers.find(id);
	if (it == m_peers.end() || !it->second.lease || it->second.udpPending ||
		!it->second.text.packet.empty() || udp.dst != it->second.ip || udp.src != SERVER || udp.src == udp.dst)
		return false;
	Peer& peer = it->second;
	unsigned char ip[MAX_PACKET];
	const unsigned int size = udp.encode(ip, sizeof(ip), m_ident);
	if (size == 0U)
		return false;
	unsigned char header[12U] = { 0x76U, 0xC4U, 0U };
	put32(header + 2U, id); // leading octet is the standard MFID
	header[8U] = 0x88U | (peer.next << 4);
	if (!appendUDP(peer, reply, nid, header, ip, size))
		return false;
	++m_ident;
	reply.ns = peer.udpNS = peer.next;
	peer.next = (peer.next + 1U) & 7U;
	peer.udpPending = 12000U;
	peer.arsPending = false;
	return true;
}

bool CP25FNE::queueText(unsigned int id, const std::u16string& text)
{
	if (!m_echo || !registeredIP(id) || !P25TMS::valid(text))
		return false;
	auto& peer = m_peers.at(id);
	if (!peer.tmsReady || peer.text.expiry)
		return false;
	peer.text.queued = text;
	peer.text.sender = 2U;
	peer.text.delay = 2800U;
	peer.text.expiry = 35000U;
	return true;
}

bool CP25FNE::sendText(unsigned int id, Peer& peer, CP25NID& nid, Reply& reply)
{
	auto& t = peer.text;
	if (t.packet.empty()) {
		unsigned char body[P25TMS::MAX_BYTES];
		const unsigned int size = P25TMS::encode(t.queued, m_nextTextID, body, t.sender);
		if (!size || peer.ip == SERVER)
			return false;
		const CP25UDP udp{SERVER, peer.ip, TMS_PORT, TMS_PORT, body, size};
		t.packet.resize(28U + size);
		if (!udp.encode(t.packet.data(), t.packet.size(), m_ident)) {
			t.packet.clear();
			return false;
		}
		++m_ident;
		t.part = 0U;
		t.retry = t.retried = false;
		t.txID = m_nextTextID;
		m_nextTextID = (m_nextTextID + 1U) & 31U;
		t.ackWindow = 0U;
		t.delivered = false;
	}
	const unsigned int total = t.packet.size();
	const unsigned int offset = t.part * FRAGMENT;
	const unsigned int size = total <= MAX_PACKET || (m_singlePDU && !offset) ? total : std::min(FRAGMENT, total - offset);
	const bool last = offset + size == total;
	unsigned char header[12U] = {0x76U, 0xC4U};
	put32(header + 2U, id);
	const unsigned int ns = t.retry ? peer.udpNS : peer.next;
	header[8U] = (t.part ? 0U : 0x80U) | (ns << 4) | (last ? 8U : 0U) | t.part;
	if (!appendUDP(peer, reply, nid, header, t.packet.data() + offset, size))
		return false;
	reply.ns = peer.udpNS = ns;
	peer.next = (ns + 1U) & 7U;
	reply.retry = t.retried = t.retry;
	t.retry = false;
	peer.udpPending = last ? 12000U : 5000U;
	peer.arsPending = false;
	reply.messageID = t.txID;
	reply.units = t.queued.size();
	reply.fragment = t.part;
	reply.last = last;
	if (last) {
		t.packet.clear();
		t.queued.clear();
		t.expiry = 0U;
		t.ackWindow = 20000U;
	}
	return true;
}

CP25FNE::Event CP25FNE::probe(unsigned int id, CP25NID& nid, Reply& reply)
{
	reply = Reply{};
	if (!id || id != dueProbe())
		return Event::NONE;
	Peer& peer = m_peers.at(id);
	peer.probeWindow = 0U;
	static const unsigned char available[] = {0U, 3U, 0xF0U, 0U, 3U};
	CP25UDP udp{SERVER, peer.ip, TMS_PORT, TMS_PORT, available, sizeof(available)};
	const bool sendingText = peer.tmsReady && peer.text.expiry;
	if (!(sendingText ? sendText(id, peer, nid, reply) : sendUDP(id, nid, udp, reply)))
		return Event::NONE;
	// This datagram starts a new transmission after the registration burst.
	// Give the receiver two complete sync/NID opportunities before the PDU.
	constexpr unsigned int term = P25_TERM_FRAME_LENGTH_BYTES;
	const unsigned int capacity = reply.length <= P25_LDU_FRAME_LENGTH_BYTES ? P25_LDU_FRAME_LENGTH_BYTES : sizeof(reply.air);
	for (unsigned int i = 0U; i < 2U && reply.length + term <= capacity; ++i) {
		::memmove(reply.air + term, reply.air, reply.length);
		::memset(reply.air, 0, term);
		preamble(reply.air, nid, P25_DUID_TERM, term);
		reply.length += term;
	}
	if (sendingText)
		return Event::TEXT_SENT;
	reply.udp = udp;
	peer.tmsWindow = 15000U;
	return Event::UDP_SENT;
}

bool CP25FNE::localDestination(unsigned int ip) const
{
	if (m_link && ip==0xD0000021U) return true;
	if (ip == SERVER || (m_echo && ip == 0xD0000021U))
		return true;
	if (m_route || m_link) {
		for (const auto& pair : m_peers) {
			const auto& p = pair.second;
			if (pair.first != 2U && p.lease && !p.recovering && (p.tmsReady || m_link) && p.ip == ip)
				return true;
		}
	}
	return false;
}

CP25FNE::Event CP25FNE::receiveFragment(Peer& peer, const CP25PDU& pdu, CP25NID& nid, Reply& reply)
{
	auto& rx = peer.text.rx;
	const unsigned int h = pdu.header()[8U];
	const unsigned int fsn = h & 7U;
	const bool last = (h & 8U) != 0U;
	reply.fragment = fsn;
	reply.last = last;
	const unsigned int n = pdu.size();
	if (!n || (!last && fsn == 7U))
		return Event::UDP_BAD;
	const bool duplicate = rx.window && h == rx.header && rx.mfid == pdu.mfid() &&
		rx.data.size() - rx.offset == n && !::memcmp(rx.data.data() + rx.offset, pdu.data(), n);
	if (!duplicate) {
		if (!fsn) {
			CP25UDP envelope;
			const unsigned int total = envelope.inspectHeader(pdu.data(), n);
			if (total <= n || total > MAX_TEXT_PACKET || envelope.sport != TMS_PORT || envelope.dport != TMS_PORT)
				return Event::UDP_BAD;
			if (envelope.src != peer.ip || envelope.src == envelope.dst || !localDestination(envelope.dst))
				return Event::UDP_WRONG_ADDRESS;
			rx = Assembly{};
			rx.total = total;
			rx.mfid = pdu.mfid();
			rx.data.reserve(total);
		} else if (!rx.window || rx.mfid != pdu.mfid() || (h & 0x80U) || (rx.header & 8U) ||
			fsn != (rx.header & 7U) + 1U || pdu.sequence() != (((rx.header >> 4) + 1U) & 7U)) {
			return Event::UDP_BAD;
		}
		const unsigned int end = rx.data.size() + n;
		if (end > rx.total || last != (end == rx.total))
			return Event::UDP_BAD;
		rx.header = h;
		rx.offset = rx.data.size();
		rx.data.insert(rx.data.end(), pdu.data(), pdu.data() + n);
		rx.window = 10000U;
	}
	if (!last) {
		encode(reply, nid, pdu, false, 0U);
		return Event::FRAGMENT_ACK;
	}
	if (!reply.udp.decode(rx.data.data(), rx.total))
		return Event::UDP_BAD;
	if (m_link) return forward(peer,pdu,nid,reply,rx.data.data(),rx.total);
	return receiveText(peer, pdu, nid, reply);
}

CP25FNE::Event CP25FNE::receiveText(Peer& peer, const CP25PDU& pdu, CP25NID& nid, Reply& reply)
{
	auto& t = peer.text;
	const auto& udp = reply.udp;
	if (udp.dst == SERVER && t.ackWindow && P25TMS::isAck(udp.payload, udp.size, t.txID)) {
		encode(reply, nid, pdu, false, 0U);
		reply.messageID = t.txID;
		if (t.delivered)
			return Event::TEXT_REPEAT;
		t.delivered = true;
		return Event::TEXT_ACK;
	}
	P25TMS::Message msg;
	if (!P25TMS::decode(udp.payload, udp.size, msg))
		return Event::TEXT_INVALID;
	reply.messageID = msg.sequence;
	reply.units = static_cast<unsigned int>(msg.text.size());
	const bool echo = msg.address == 2U;
	const unsigned int target = echo ? pdu.llid() : msg.address;
	const unsigned int dst = registeredIP(target) ? m_peers.at(target).ip : 0U;
	if (echo ? (!m_echo || (udp.dst != SERVER && udp.dst != 0xD0000021U)) :
		(!m_route || target == pdu.llid() || pdu.llid() == 2U || !dst || dst == SERVER ||
		 dst == 0xD0000021U || (udp.dst != SERVER && udp.dst != dst)))
		return Event::TEXT_INVALID;
	auto& recipient = m_peers.at(target);
	if (!recipient.tmsReady)
		return Event::TEXT_INVALID;
	const bool repeat = t.rxWindow && t.rxID == msg.sequence && t.rxTarget == target && t.lastRx == msg.text;
	const bool wantsAck = (msg.operation & 0x40U) != 0U;
	if ((!repeat && recipient.text.expiry) || (wantsAck && (peer.udpPending || !t.packet.empty())))
		return Event::UDP_RX;
	encode(reply, nid, pdu, false, 0U);
	if (wantsAck) {
		// 63 bytes of link ACK followed by 135 bytes of confirmed TMS ACK.
		const unsigned char body[] = {0U, 3U, static_cast<unsigned char>(0x9FU | (msg.operation & 0x20U)),
			0U, static_cast<unsigned char>(msg.sequence)};
		const CP25UDP ack{SERVER, peer.ip, TMS_PORT, TMS_PORT, body, sizeof(body)};
		Reply tail;
		if (!sendUDP(pdu.llid(), nid, ack, tail) || reply.length + tail.length > sizeof(reply.air)) {
			reply.length = 0U;
			return Event::NONE;
		}
		::memcpy(reply.air + reply.length, tail.air, tail.length);
		reply.length += tail.length;
	}
	if (repeat)
		return Event::TEXT_REPEAT;
	t.lastRx = msg.text;
	t.rxID = msg.sequence;
	t.rxTarget = target;
	t.rxWindow = 30000U;
	recipient.text.queued.swap(msg.text);
	recipient.text.sender = echo ? 2U : pdu.llid();
	recipient.text.delay = 2800U;
	recipient.text.expiry = 35000U;
	reply.target = target;
	return echo ? Event::TEXT_RX : Event::TEXT_ROUTED;
}

CP25FNE::Event CP25FNE::process(const CP25PDU& pdu, CP25NID& nid, bool canSend, Reply& reply)
{
	reply = Reply{};
	const unsigned int id = pdu.llid();
	auto it = m_peers.find(id);
	if (it == m_peers.end())
		return Event::NONE;
	Peer& peer = it->second;
	const unsigned char* h = pdu.header();
	if (pdu.isDisconnect() || pdu.isConnect())
		peer.restoreBlocked = true;
	if (pdu.format() == 3U) {
		if (pdu.blocks())
			return canSend ? retryBlocks(peer,pdu,nid,reply) : Event::NONE;
		if (peer.lease && (peer.udpPending || peer.text.retry) && h[0U] == 3U && h[6U] == 0x80U &&
			(h[1U] & 7U) == peer.udpNS && (pdu.mfid() == 0U || pdu.mfid() == peer.mfid)) {
			reply.ns = peer.udpNS;
			if ((h[1U] & 0xF8U) == 0x08U) {
				peer.udpPending = 0U;
				status(id,peer,Link::ACK);
				if (!peer.text.packet.empty()) {
					++peer.text.part;
					peer.text.retry = peer.text.retried = false;
					peer.text.delay = 300U;
				}
				if (peer.arsPending) {
					peer.arsPending = false;
					peer.arsReady=true;
					if (m_tmsProbe && !m_link) {
						peer.probeDelay = 2800U;
						peer.probeWindow = 15000U;
					}
					return Event::ARS_ACK;
				}
				return Event::UDP_ACK;
			}
			if ((h[1U] >> 6) == 1U) {
				peer.udpPending = peer.tmsWindow = 0U;
				status(id,peer,Link::NACK);
				if (!peer.text.packet.empty()) {
					peer.text.retry = false;
					peer.text.packet.clear();
					peer.text.queued.clear();
					peer.text.expiry = 0U;
				}
				if (peer.arsPending) {
					peer.arsPending = false;
					return Event::ARS_NACK;
				}
				return Event::UDP_NACK;
			}
			return Event::NONE;
		}
		// Inbound, non-extended response for our outstanding ACCEPT only.
		if (!peer.pending || h[0U] != 3U || h[6U] != 0x80U || (h[1U] & 7U) != peer.ns ||
			(pdu.mfid() != peer.mfid && pdu.mfid() != 0U))
			return Event::NONE;
		reply.ns = peer.ns;
		if ((h[1U] & 0xF8U) == 0x08U) {
			peer.pending = 0U;
			peer.lease = 3600000U;
			peer.session=++m_session;
			if (m_link) reportAddress(id,peer,false);
			if (!m_link && m_tmsProbe && !m_ars) {
				peer.probeDelay = 2800U;
				peer.probeWindow = 15000U;
			}
			return Event::REGISTERED;
		}
		if ((h[1U] >> 6) == 1U) {
			peer.pending = peer.ip = 0U;
			return Event::REJECTED;
		}
		return Event::NONE;
	}
	if (peer.lease && pdu.sap() == 4U && (h[6U] & 0x80U) && (h[9U] & 0x3FU) == 0U &&
		(h[0U] == 0x15U || h[0U] == 0x56U)) {
		if (h[0U] == 0x56U)
			peer.inbound = CP25PDU::Repair{};
		reply.ns = pdu.sequence();
		reply.expectedIP = peer.ip;
		if (h[0U] == 0x56U && (h[8U] & 0x0FU) != 8U) {
			if (!canSend || (m_link ? (!peer.arsReady || !m_link->connected()) : (!(m_echo || m_route) || !peer.tmsReady)))
				return Event::NONE;
			return receiveFragment(peer, pdu, nid, reply);
		}
		CP25UDP& udp = reply.udp;
		if (!udp.decode(pdu.data(), pdu.size()))
			return Event::UDP_BAD;
		const bool ars = (m_ars || m_link) && h[0U] == 0x56U && udp.sport == ARS_PORT && udp.dport == ARS_PORT;
		const char* error = ars ? arsError(udp, id) : nullptr;
		if (ars)
			reply.arsStatus = error ? error : "device";
		// Only a zero-address CONNECT may switch from the local fallback
		// to the exact Motorola auto-address derived from this same LLID.
		const bool autoIP = ars && !error && peer.assignedIP && (!m_firstIP || m_motorola) &&
			udp.src == (0xD0000001U | (id << 4));
		const bool text = (m_echo || m_route) && peer.tmsReady && h[0U] == 0x56U && udp.sport == TMS_PORT &&
			udp.dport == TMS_PORT && udp.size != 4U;
		const bool local = udp.dst == SERVER || ((text || (m_link && !ars)) && localDestination(udp.dst));
		if ((udp.src != peer.ip && !autoIP) || !local || udp.src == udp.dst)
			return Event::UDP_WRONG_ADDRESS;
		if (peer.recovering) {
			if (!canSend || !peer.tmsWindow || h[0U] != 0x56U || udp.dst != SERVER ||
				udp.sport != TMS_PORT || udp.dport != TMS_PORT || udp.size != 4U ||
				udp.payload[0] || udp.payload[1] != 2U || (udp.payload[2] & 31U) != 31U || udp.payload[3])
				return Event::NONE;
			const auto result = forward(peer,pdu,nid,reply,pdu.data(),pdu.size());
			if (result == Event::GATEWAY_RX) {
				peer.recovering = false;
				peer.arsReady = true;
			}
			return result;
		}
		if (m_link && !ars) {
			const bool report = udp.sport==LRRP_PORT && udp.dport==LRRP_PORT && udp.dst==SERVER &&
				udp.size>=2U && udp.payload[0]==0x07U && udp.payload[1]+2U==udp.size;
			if (!canSend || h[0U]!=0x56U || !peer.arsReady || (!report && (udp.sport!=TMS_PORT || udp.dport!=TMS_PORT)))
				return Event::NONE;
			return forward(peer,pdu,nid,reply,pdu.data(),pdu.size());
		}
		if (text && canSend)
			return receiveText(peer, pdu, nid, reply);
		if (ars) {
			if (error)
				return Event::ARS_INVALID;
			if (!canSend || peer.arsDelay || (peer.udpPending && !peer.arsPending))
				return Event::UDP_RX;
			for (const auto& pair : m_peers) {
				const Peer& other = pair.second;
				if (pair.first != id && (other.lease || other.pending) && other.ip == udp.src)
					return Event::CONFLICT;
			}
			if (m_link) {
				if (!m_link->connected()) return Event::NONE;
				if (peer.ip!=udp.src) {
					peer.ip=udp.src;
					if (!reportAddress(id,peer,true)) return Event::NONE;
				}
				peer.assignedIP=false;
				peer.arsDelay=1000U;
				peer.arsReady=false;
				peer.text=TextState{};
				return forward(peer,pdu,nid,reply,pdu.data(),pdu.size());
			}
			// Link ACK and service reply in a single modem write. The
			// synchronized service PDU has its own N(S), independent of RX.
			static const unsigned char success[] = {0U, 2U, 0xBFU, 1U};
			const CP25UDP response{SERVER, udp.src, ARS_PORT, ARS_PORT, success, sizeof(success)};
			unsigned char packet[32U];
			const auto* ip = pdu.data();
			const uint16_t ident = uint16_t(((ip[4] << 8) | ip[5]) + 1U);
			const unsigned int size = response.encode(packet, sizeof(packet), ident);
			unsigned char header[12U] = {0x76U, 0xC4U};
			put32(header + 2U, id);
			header[8U] = 0x88U;
			encode(reply, nid, pdu, false, 0U);
			if (!size || !appendUDP(peer, reply, nid, header, packet, size)) {
				reply.length = 0U;
				return Event::NONE;
			}
			peer.ip = udp.src;
			peer.assignedIP = false;
			peer.arsDelay = 1000U;
			peer.arsPending = true;
			peer.udpNS = 0U;
			peer.next = 1U;
			peer.udpPending = 12000U;
			peer.probeWindow = peer.tmsWindow = 0U;
			peer.tmsReady = false;
			peer.text = TextState{};
			return Event::ARS_SENT;
		}
		if (!peer.tmsWindow || h[0U] != 0x56U || udp.sport != TMS_PORT || udp.dport != TMS_PORT ||
			udp.size != 4U || udp.payload[0] != 0U || udp.payload[1] != 2U ||
			(udp.payload[2] & 0x1FU) != 0x1FU || udp.payload[3] != 0U || !canSend)
			return Event::UDP_RX;
		if (peer.tmsReady && peer.tmsNS != reply.ns)
			return Event::UDP_RX;
		encode(reply, nid, pdu, false, 0U);
		if (peer.tmsReady)
			return Event::TMS_REPEAT;
		peer.tmsReady = true;
		peer.tmsNS = reply.ns;
		if (m_echo)
			queueText(id, m_greeting);
		return Event::TMS_ACK;
	}
	// A conventional unconfirmed DISCONNECT releases the session locally.
	// It needs no TX slot and must never trigger an ACK.
	if (pdu.format() == 0x15U && pdu.isDisconnect()) {
		if (!peer.lease && !peer.pending)
			return Event::NONE;
		release(id,peer);
		return Event::DISCONNECT;
	}
	if (!canSend || (!pdu.isConnect() && !pdu.isDisconnect()))
		return Event::NONE;
	if (pdu.isDisconnect()) {
		if (peer.cooldown && !peer.lease && !peer.pending)
			return Event::NONE;
		release(id,peer);
		peer.cooldown = 1000U;
		encode(reply, nid, pdu, false, 0U);
		return Event::DISCONNECT;
	}
	if (peer.cooldown)
		return Event::NONE;
	const unsigned char* addr = pdu.data() + 8U;
	uint32_t ip = (uint32_t(addr[0U]) << 24) | (addr[1U] << 16) | (addr[2U] << 8) | addr[3U];
	const bool assigned = ip == 0U || (m_motorola && ip == (0xD0000001U | (id << 4)));
	if (m_firstIP) {
		const uint32_t reserved = reservedIP(id);
		if (!reserved || (!assigned && ip != reserved)) return Event::CONFLICT;
		ip = reserved;
	} else if (assigned)
		ip = 0x0A000000U | id; // local RF namespace only
	if (m_link && (id==2U || ip==SERVER || ip==0xD0000021U)) return Event::CONFLICT;
	for (const auto& pair : m_peers) {
		const Peer& other = pair.second;
		if (pair.first != id && (other.lease || other.pending) && other.ip == ip)
			return Event::CONFLICT;
	}
	if (peer.lease) release(id,peer);
	// A repeated CONNECT while awaiting the mobile's ACK reuses the same N(S).
	if (!peer.pending || peer.request != pdu.sequence() || peer.ip != ip || peer.mfid != pdu.mfid()) {
		peer.ns = peer.next;
		peer.next = (peer.next + 1U) & 7U;
	}
	peer.mfid = pdu.mfid();
	peer.assignedIP = assigned;
	peer.arsPending = false;
	peer.arsDelay = 0U;
	peer.probeDelay = peer.probeWindow = peer.udpPending = peer.tmsWindow = 0U;
	peer.tmsReady = false;
	peer.text = TextState{};
	peer.request = pdu.sequence();
	peer.ip = ip;
	peer.pending = 12000U;
	peer.cooldown = 1000U;
	peer.lease = 0U;
	reply.ns = peer.ns;
	reply.expectedIP = ip;
	encode(reply, nid, pdu, false, 0U);
	encode(reply, nid, pdu, true, ip);
	return Event::OFFER;
}
#endif
