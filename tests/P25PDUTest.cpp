// SPDX-License-Identifier: GPL-2.0-or-later
// Link with the host objects except MMDVM-Host.o. No radio or broker is used.
#include "P25Control.h"
#include "ListenOnly.h"
#include "P25PDU.h"
#include "P25TMS.h"
#include "CRC.h"
#include "P25Trellis.h"
#include "P25Utils.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>
#if !defined(_WIN32)
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#endif

// The standalone test executable does not link the host's main translation unit.
bool g_listenOnly = false;

namespace {
using Frame = std::vector<unsigned char>;
using Result = CP25PDU::Result;

unsigned int withStatus(unsigned int i) { return i + 2U * (i / 70U); }

// Half-rate selective ACK from radio 1000001. The mask is indexed by
// original block serial, with a set bit meaning a missing block here.
Frame selective(unsigned int ns, uint64_t missing, bool badCRC = false,
	unsigned int id = 1000001U, unsigned int direction = 3U, unsigned int mfid = 0U)
{
	Frame frame(P25_LDU_FRAME_LENGTH_BYTES);
	unsigned char h[12] = {};
	h[0] = direction;
	h[1] = 0x80U | ns;
	h[2] = mfid;
	h[3] = id >> 16;
	h[4] = id >> 8;
	h[5] = id;
	h[6] = 0x81U;
	CCRC::addCCITT162(h,12U);
	unsigned char data[12] = {};
	for (unsigned int i = 0U; i < 8U; ++i)
		data[i] = static_cast<unsigned char>((~missing) >> (8*i));
	const unsigned int crc = CP25PDU::packetCRC(data,8U) ^ unsigned(badCRC);
	for (unsigned int i = 0U; i < 4U; ++i)
		data[8+i] = crc >> (24-8*i);
	CP25Trellis t;
	unsigned char fec[25] = {};
	t.encode12(h,fec);
	CP25Utils::encode(fec,frame.data(),withStatus(112U),withStatus(308U));
	t.encode12(data,fec);
	CP25Utils::encode(fec,frame.data(),withStatus(308U),withStatus(504U));
	return frame;
}

Frame readCodedBlock(const CP25FNE::Reply& reply, unsigned int index)
{
	Frame b(25U);
	const unsigned int start = 112U + index * 196U;
	assert(reply.length*8U >= 36U*8U + withStatus(start+196U));
	assert(CP25Utils::decode(reply.air+36U,b.data(),withStatus(start),withStatus(start+196U)) == 196U);
	return b;
}

Frame readFrame()
{
	Frame out(P25_LDU_FRAME_LENGTH_BYTES);
	assert(std::fread(out.data(), 1U, out.size(), stdin) == out.size());
	return out;
}

// Repack a known-good inbound frame as a damaged first transmission or
// a compact retry. Keep the original packet CRC, including on the last block.
Frame inboundTest(const Frame& input, unsigned int subset, unsigned int damaged,
	unsigned int headerXor = 0, bool wrongBody = false)
{
	Frame out(input);
	CP25Trellis t;
	unsigned char h[12] = {}, fec[25] = {};
	CP25Utils::decode(input.data(),fec,withStatus(112U),withStatus(308U));
	assert(t.decode12(fec,h));
	const unsigned int total = h[6] & 127U;
	assert(total <= 32 && total >= 3);
	assert(withStatus(308U + total*196U) <= input.size()*8U);
	unsigned int count = 0U;
	for (unsigned int i = 0; i < total; ++i) {
		if (subset && !(subset & (1U<<i))) continue;
		unsigned char b[18] = {};
		const unsigned int pos = 308U + i*196U;
		CP25Utils::decode(input.data(),fec,withStatus(pos),withStatus(pos+196U));
		assert(t.decode34(fec,b));
		if (wrongBody) {
			b[2] ^= 1U;
			const unsigned int crc = CP25PDU::blockCRC(b);
			b[0] = (i<<1) | (crc>>8);
			b[1] = crc;
		}
		if (damaged & (1U<<i)) b[2] ^= 0x15U;
		t.encode34(b,fec);
		const unsigned int dest = 308U + count++*196U;
		CP25Utils::encode(fec,out.data(),withStatus(dest),withStatus(dest+196U));
	}
	if (subset) {
		h[6] = count;
		h[7] = 0U;
		h[8] &= 0x7FU;
		out.resize(((308U + count*196U + 1679U) / 1680U)*216U);
	}
	h[8] ^= headerXor;
	CCRC::addCCITT162(h,12U);
	t.encode12(h,fec);
	CP25Utils::encode(fec,out.data(),withStatus(112U),withStatus(308U));
	return out;
}

void checkRequest(const CP25FNE::Reply& reply, unsigned int mask)
{
	assert(reply.length == 90 && reply.retryMask == mask);
	unsigned char h[12] = {}, flags[12] = {}, fec[25] = {};
	CP25Trellis t;
	CP25Utils::decode(reply.air,fec,withStatus(112U),withStatus(308U));
	assert(t.decode12(fec,h) && CCRC::checkCCITT162(h,12U));
	assert(h[0]==0x23U && h[1]==(0x80U|reply.ns) && h[6]==0x81U && !h[7] && !h[8] && !h[9]);
	assert(h[3]==0x0FU && h[4]==0x42U && h[5]==0x41U);
	CP25Utils::decode(reply.air,fec,withStatus(308U),withStatus(504U));
	assert(t.decode12(fec,flags));
	for (unsigned int i=0; i<8; ++i)
		assert(flags[i] == static_cast<unsigned char>((~uint64_t(mask)) >> (8*i)));
	const uint32_t crc = CP25PDU::packetCRC(flags,8U);
	for (unsigned int i=0; i<4; ++i) assert(flags[8+i] == ((crc >> (24-8*i)) & 255U));
}

bool feed(CP25Control& control, const Frame& frame, bool sync)
{
	unsigned char input[P25_LDU_FRAME_LENGTH_BYTES + 4U] = { TAG_DATA, static_cast<unsigned char>(sync) };
	std::memcpy(input + 2U, frame.data(), frame.size());
	return control.writeModem(input, sizeof(input));
}

void checkAir(const unsigned char* air, const Frame& reference, unsigned int length, CP25NID& nid)
{
	assert(std::memcmp(air, P25_SYNC_BYTES, P25_SYNC_LENGTH_BYTES) == 0);
	assert(nid.decode(air) && nid.getDUID() == P25_DUID_PDU);
	assert(nid.decode(air + length) && nid.getDUID() == P25_DUID_TERM);
	for (unsigned int i = 114U; i < length * 8U; ++i) {
		if (i % 72U < 70U)
			assert(((air[i / 8U] ^ reference[i / 8U]) & (0x80U >> (i % 8U))) == 0U);
	}
	for (unsigned int i = 8U; i < length; i += 9U)
		assert((air[i] & 3U) == ((i / 9U) % 2U == 0U ? 3U : 2U));
}
}

int main()
{
	CP25PDU pdu;
	auto invalid = selective(3U,1U,true);
	assert(pdu.append(invalid.data(),invalid.size()) == Result::BAD_CRC);
	invalid = selective(3U,1U,false,1000001U,0x23U);
	assert(pdu.append(invalid.data(),invalid.size()) == Result::UNSUPPORTED);
	auto map = selective(3U,0x10001U);
	assert(pdu.append(map.data(),map.size()) == Result::COMPLETE);
	assert(pdu.header()[1] == 0x83U && pdu.data()[0] == 0xFEU && pdu.data()[2] == 0xFEU);
	assert(!pdu.retryMask(16U) && pdu.retryMask(17U) == 0x10001U);
	Frame connect = readFrame();
	Frame udp = readFrame();
	assert(pdu.append(connect.data(), connect.size()) == Result::COMPLETE);
	assert(pdu.isConnect() && pdu.llid() == 0x010203U && pdu.size() == 12U);
	// Move each of the 196 C4FM symbols in the two FEC blocks one level
	// in turn. Skip the status dibits inserted every 70 information bits.
	for (unsigned int bit = 113U; bit < 504U; bit += 2U) {
		Frame noisy = connect;
		const unsigned int air = bit + 2U * (bit / 70U);
		noisy[air / 8U] ^= 0x80U >> (air % 8U);
		assert(pdu.append(noisy.data(), noisy.size()) == Result::COMPLETE);
		assert(pdu.isConnect() && pdu.llid() == 0x010203U);
		assert(pdu.distance() == (bit >= 308U ? 1U : 0U));
	}
	assert(pdu.append(udp.data(), udp.size()) == Result::COMPLETE);
	assert(!pdu.isConnect() && pdu.sap() == 4U && pdu.size() == 36U);
	assert(pdu.data()[20U] == 0x0FU && pdu.data()[21U] == 0xA1U);
	for (unsigned int n = 0U; n < 65U; ++n) {
		pdu.reset();
		Frame shortFrame(connect.begin(), connect.begin() + n);
		assert(pdu.append(shortFrame.data(), n) != Result::COMPLETE);
		assert(!pdu.active());
	}
	assert(pdu.append(connect.data(), 217U) == Result::BAD_LENGTH);
	assert(pdu.append(connect.data(), 65U) == Result::COMPLETE);
	for (unsigned int count : {7U, 8U, 15U, 16U, 24U, 84U}) {
		const unsigned int chunks = (308U + 196U * count + 1679U) / 1680U;
		for (unsigned int i = 0U; i < chunks; ++i) {
			Frame f = readFrame();
			assert(pdu.append(f.data(), f.size()) == (i + 1U == chunks ? Result::COMPLETE : Result::MORE));
		}
		assert(!pdu.active() && pdu.blocks() == count && pdu.size() == count * 16U - 4U);
		for (unsigned int i = 0U; i < pdu.size(); ++i)
			assert(pdu.data()[i] == (i & 255U));
	}
	for (Result expected : {Result::BAD_LENGTH, Result::BAD_HEADER, Result::BAD_BLOCK, Result::BAD_CRC}) {
		Frame f = readFrame();
		assert(pdu.append(f.data(), f.size()) == expected);
		assert(!pdu.active() && !pdu.isConnect());
	}

	CDMRLookup lookup("", 0U);
	CRSSIInterpolator rssi;
	CP25Control ctl(0x293U, 0x010203U, true, true, nullptr, 120U, true, &lookup, false, false, nullptr, &rssi);
	assert(feed(ctl, connect, true));
	assert(!ctl.isBusy());
	Frame first = readFrame(), last = readFrame();
	CP25NID nid(0x293U);
	nid.encode(first.data(), P25_DUID_PDU);
	assert(feed(ctl, first, true) && ctl.isBusy());
	assert(feed(ctl, last, false) && !ctl.isBusy());
	assert(feed(ctl, first, true) && ctl.isBusy());
	ctl.clock(750U);
	assert(!ctl.isBusy() && !feed(ctl, last, false));
	assert(feed(ctl, first, true));
	unsigned char lost = TAG_LOST;
	assert(!ctl.writeModem(&lost, 1U) && !ctl.isBusy());
	assert(feed(ctl, first, true));
	assert(feed(ctl, connect, true) && !ctl.isBusy());
	assert(feed(ctl, first, true));
	ctl.enable(false);
	ctl.enable(true);
	assert(!ctl.isBusy() && !feed(ctl, last, false));
	unsigned char output[256U] = {};
	assert(ctl.readModem(output) == 0U);
	Frame unconfirmed = readFrame(), response = readFrame(), serial = readFrame();
	assert(pdu.append(unconfirmed.data(), unconfirmed.size()) == Result::COMPLETE);
	assert(pdu.format() == 0x15U && pdu.size() == 8U && std::memcmp(pdu.data(), "ABCDEFGH", 8U) == 0);
	assert(pdu.append(response.data(), response.size()) == Result::COMPLETE);
	assert(pdu.format() == 3U && pdu.blocks() == 0U && pdu.size() == 0U && !pdu.isConnect());
	assert(pdu.append(serial.data(), serial.size()) == Result::BAD_SERIAL);
	Frame second = readFrame(), ackA = readFrame(), ackB = readFrame(), wrong = readFrame();
	Frame nack = readFrame(), conflict = readFrame(), bye = readFrame(), mismatch = readFrame();
	Frame expectedAck = readFrame(), expectedAccept = readFrame(), newRequest = readFrame();
	CP25FNE fne;
	CP25FNE::Reply reply;
	using Event = CP25FNE::Event;
	const unsigned int a = 66051U, b = 66052U;
	auto process = [&](const Frame& f, bool idle = true) {
		assert(pdu.append(f.data(), f.size()) == Result::COMPLETE);
		return fne.process(pdu, nid, idle, reply);
	};
	for (const char* ids : {"0", "16777215", "1,", "-1", "1,1", "1, 2", "66051,xyz", "999999999999"}) {
		assert(!fne.configure(ids));
		assert(process(connect) == Event::NONE && reply.length == 0U);
	}
	assert(fne.configure("66051,66052"));
	assert(process(ackA) == Event::NONE);
	assert(process(mismatch) == Event::NONE && process(udp) == Event::NONE);
	assert(process(connect, false) == Event::NONE);
	assert(process(connect) == Event::OFFER && reply.ns == 0U);
	assert(process(connect) == Event::NONE && reply.length == 0U);
	assert(process(conflict) == Event::CONFLICT);
	assert(process(second) == Event::OFFER && reply.length == 153U);
	checkAir(reply.air, expectedAck, 45U, nid);
	checkAir(reply.air + 63U, expectedAccept, 72U, nid);
	assert(pdu.append(reply.air, 45U) == Result::COMPLETE && pdu.header()[1U] == 13U);
	assert(pdu.append(reply.air + 63U, 72U) == Result::COMPLETE);
	assert(!pdu.isConnect() && pdu.data()[0U] == 0x40U && pdu.llid() == b && pdu.mfid() == 0x90U);
	assert(process(wrong) == Event::NONE && process(response) == Event::NONE);
	assert(!fne.registeredIP(a) && !fne.registeredIP(b));
	assert(process(ackB) == Event::REGISTERED && fne.registeredIP(b) == 0x0A010204U);
	assert(process(ackB) == Event::NONE && reply.length == 0U);
	fne.clock(4000U);
	assert(process(connect) == Event::OFFER && reply.ns == 0U);
	assert(process(ackA) == Event::REGISTERED && fne.registeredIP(a) == 0x0A010203U);
	assert(process(bye) == Event::DISCONNECT && reply.length == 63U && !fne.registeredIP(a));
	assert(fne.registeredIP(b) == 0x0A010204U);
	fne.clock(1000U);
	assert(process(connect) == Event::OFFER);
	assert(process(nack) == Event::REJECTED && process(ackA) == Event::NONE);
	fne.clock(1000U);
	assert(process(newRequest) == Event::OFFER && reply.ns == 1U);
	assert(process(ackA) == Event::NONE);
	fne.clock(12000U);
	assert(process(wrong) == Event::NONE && !fne.registeredIP(a));
	fne.clock(3600000U);
	assert(!fne.registeredIP(b));

	Frame standardAck = readFrame(), release = readFrame(), wrongId = readFrame();
	Frame wrongType = readFrame(), outbound = readFrame();
	fne.reset();
	assert(process(connect) == Event::OFFER && process(standardAck) == Event::REGISTERED);
	assert(process(second) == Event::OFFER && process(ackB) == Event::REGISTERED);
	assert(process(wrongId) == Event::NONE && process(wrongType) == Event::NONE);
	assert(process(outbound) == Event::NONE && fne.registeredIP(a) != 0U);
	assert(process(release, false) == Event::DISCONNECT && reply.length == 0U);
	assert(!fne.registeredIP(a) && fne.registeredIP(b) == 0x0A010204U);
	assert(process(release) == Event::NONE && reply.length == 0U);

	nid.encode(second.data(), P25_DUID_PDU);
	ctl.configureFNE("66051,66052");
	assert(feed(ctl, second, true) && ctl.readModem(output) == 0U); // SelfOnly
	ctl.setWhiteList({b});
	ctl.configureFNE("66051");
	assert(feed(ctl, second, true) && ctl.readModem(output) == 0U); // absent from FNEIds
	ctl.configureFNE("66051,66052");
	g_listenOnly = true;
	assert(feed(ctl, second, true) && ctl.readModem(output) == 0U);
	g_listenOnly = false;
	assert(feed(ctl, second, true) && ctl.readModem(output) == 155U);
	ctl.setWhiteList({});
	assert(feed(ctl, connect, true) && ctl.readModem(output) == 155U);
	assert(output[0U] == TAG_DATA && output[1U] == 0U && ctl.readModem(output) == 0U);
	CP25Control simplex(0x293U, a, false, true, nullptr, 120U, false, &lookup, false, false, nullptr, &rssi);
	simplex.configureFNE("66051");
	assert(feed(simplex, connect, true) && simplex.readModem(output) == 0U);
	Frame probe = readFrame(), app = readFrame(), otherSrc = readFrame(), otherDst = readFrame();
	Frame badUDP = readFrame(), badIP = readFrame(), fragment = readFrame(), noChecksum = readFrame();
	Frame unrelated = readFrame(), appAck = readFrame(), six = readFrame();
	assert(fne.dueProbe() == 0U);
	assert(fne.configure("66051,66052", true));
	assert(process(app) == Event::NONE);
	assert(process(connect) == Event::OFFER && process(standardAck) == Event::REGISTERED);
	assert(process(app) == Event::UDP_RX && reply.length == 0U);
	fne.clock(2799U);
	assert(fne.dueProbe() == 0U);
	fne.clock(1U);
	assert(fne.dueProbe() == a && fne.probe(a, nid, reply) == Event::UDP_SENT);
	assert(reply.ns == 1U && reply.length == 171U);
	for (unsigned int i : {0U, 18U})
		assert(nid.decode(reply.air + i) && nid.getDUID() == P25_DUID_TERM);
	checkAir(reply.air + 36U, probe, 117U, nid);
	assert(pdu.append(reply.air + 36U, 117U) == Result::COMPLETE && pdu.size() == 33U);
	CP25UDP parsed;
	assert(parsed.decode(pdu.data(), pdu.size()) && parsed.sport == 4007U && parsed.size == 5U);
	assert(parsed.src == CP25FNE::SERVER && parsed.dst == 0x0A010203U);
	for (unsigned int n = 0U; n < pdu.size(); ++n)
		assert(!parsed.decode(pdu.data(), n) && parsed.payload == nullptr);
	assert(fne.probe(a, nid, reply) == Event::NONE && reply.length == 0U);
	assert(process(ackA) == Event::NONE && process(wrong) == Event::UDP_ACK);
	assert(process(wrong) == Event::NONE && fne.registeredIP(a) != 0U);
	for (const Frame* invalid : {&badUDP, &badIP, &fragment})
		assert(process(*invalid) == Event::UDP_BAD && reply.length == 0U);
	for (const Frame* invalid : {&otherDst, &otherSrc})
		assert(process(*invalid) == Event::UDP_WRONG_ADDRESS && reply.length == 0U);
	assert(process(unrelated) == Event::UDP_RX && reply.length == 0U);
	assert(process(app, false) == Event::UDP_RX && reply.length == 0U);
	assert(process(app) == Event::TMS_ACK && reply.length == 63U);
	checkAir(reply.air, appAck, 45U, nid);
	assert(process(noChecksum) == Event::TMS_REPEAT && reply.length == 63U);
	fne.clock(15000U);
	assert(process(app) == Event::UDP_RX && reply.length == 0U);
	unsigned char payload[65U];
	for (unsigned int i = 0U; i < sizeof(payload); ++i)
		payload[i] = i;
	CP25UDP large{CP25FNE::SERVER, 0x0A010203U, 4007U, 4007U, payload, 65U};
	assert(!fne.sendUDP(a, nid, large, reply) && reply.length == 0U);
	large.size = 64U;
	assert(!fne.sendUDP(b, nid, large, reply));
	assert(fne.sendUDP(a, nid, large, reply) && reply.length == 216U);
	checkAir(reply.air, six, 198U, nid);
	assert(pdu.append(reply.air, 198U) == Result::COMPLETE && pdu.size() == 92U);
	assert(!fne.sendUDP(a, nid, large, reply));
	assert(process(release) == Event::DISCONNECT && !fne.sendUDP(a, nid, large, reply));

	// Exercise the real control timer, queue and the mode-disable path.
	for (Frame* frame : {&standardAck, &app, &release})
		nid.encode(frame->data(), P25_DUID_PDU);
	ctl.configureFNE("66051", true);
	assert(feed(ctl, connect, true) && ctl.readModem(output) == 155U);
	assert(feed(ctl, standardAck, true));
	ctl.clock(2799U);
	assert(ctl.readModem(output) == 0U);
	ctl.clock(1U);
	assert(ctl.readModem(output) == 173U);
	checkAir(output + 38U, probe, 117U, nid);
	assert(feed(ctl, app, true) && ctl.readModem(output) == 65U);
	assert(feed(ctl, release, true) && ctl.readModem(output) == 0U);
	assert(feed(ctl, connect, true) && ctl.readModem(output) == 155U);
	assert(feed(ctl, standardAck, true));
	ctl.enable(false);
	ctl.enable(true);
	ctl.clock(3000U);
	assert(ctl.readModem(output) == 0U);

	// Channel 4 baseline. A valid ARS request is observable without
	// enabling the TMS probe or transmitting an application response.
	Frame arsConnect = readFrame(), arsAck = readFrame(), ars = readFrame();
	Frame arsWrongIP = readFrame(), arsBadChecksum = readFrame();
	assert(fne.configure("1000001"));
	assert(process(ars) == Event::NONE && reply.length == 0U);
	assert(process(arsConnect) == Event::OFFER);
	assert(process(arsAck) == Event::REGISTERED);
	assert(fne.registeredIP(1000001U) == 0xD0F42411U);
	assert(process(arsWrongIP) == Event::UDP_WRONG_ADDRESS && reply.length == 0U);
	assert(process(arsBadChecksum) == Event::UDP_BAD && reply.length == 0U);
	assert(process(ars) == Event::UDP_RX && reply.length == 0U);
	assert(reply.udp.sport == 4005U && reply.udp.dport == 4005U && reply.udp.size == 14U);
	assert(reply.udp.dst == CP25FNE::SERVER && reply.udp.src == fne.registeredIP(1000001U));
	fne.clock(3000U);
	assert(fne.dueProbe() == 0U);
	Frame request = readFrame(), linkAck = readFrame(), success = readFrame();
	assert(pdu.append(request.data(), request.size()) == Result::COMPLETE && pdu.size() == 47U);
	const std::vector<unsigned char> original(pdu.data(), pdu.data() + pdu.size());
	unsigned int recovered = 0U;
	for (unsigned int bit = 308U; bit < 504U; bit += 2U) {
		Frame noisy = request;
		const unsigned int air = bit + 2U * (bit / 70U);
		noisy[air / 8U] ^= 0x80U >> (air % 8U);
		const auto result = pdu.append(noisy.data(), noisy.size());
		if (result == Result::COMPLETE) {
			assert(pdu.size() == original.size() && !std::memcmp(pdu.data(), original.data(), pdu.size()));
			recovered += pdu.recovered();
		} else {
			assert(pdu.blockIndex() == 1U || result == Result::BAD_CRC);
		}
	}
	std::printf("P25 additional corrected blocks: %u\n", recovered);
	assert(recovered > 0U);
	Frame otherID = readFrame(), truncated = readFrame(), loop = readFrame();
	Frame fallback = readFrame(), explicitIP = readFrame(), occupied = readFrame(), wrongServer = readFrame();
	const std::string pool = "10.25.0.10-10.25.0.41";
	constexpr uint32_t poolFirst = 0x0A19000AU;
	for (const char* bad : {"10.25.0.1", "10.25.0.1-10.25.0.1", "10.25.0.10-10.25.0.9",
		"10.25.0.0-10.25.0.10", "10.25.0.1-10.25.0.255", "10.25.0.1-10.25.1.1",
		"10.25.0.1-10.25.0.256", "10.25.0.10-10.25.0.41x", "10.0.0.1-10.0.0.3",
		"203.0.113.1-203.0.113.2", "10.25.0.01-10.25.0.41"}) {
		assert(!fne.configure("1000001,66052",true,true,false,false,bad));
		assert(process(fallback) == Event::NONE);
	}
	assert(!fne.configure("2",true,true,false,false,pool));
	assert(!fne.configure("1000001",true,true,false,false,"",true));
	assert(fne.configure("1000001,66052",true,true,false,false,pool));
	assert(fne.reservedIP(1000001U)==poolFirst && fne.reservedIP(b)==poolFirst+1 && !fne.reservedIP(a));
	assert(process(arsConnect)==Event::CONFLICT && !reply.length);
	assert(process(fallback)==Event::OFFER && reply.expectedIP==poolFirst);
	assert(pdu.append(reply.air+63U,72U)==Result::COMPLETE);
	assert(pdu.size()==12U && !std::memcmp(pdu.data()+8U,"\x0A\x19\x00\x0A",4U));
	assert(!fne.registeredIP(1000001U));
	assert(process(arsAck)==Event::REGISTERED && fne.registeredIP(1000001U)==poolFirst);
	assert(process(request)==Event::UDP_WRONG_ADDRESS && !reply.length);
	fne.clock(3600000U);
	assert(!fne.registeredIP(1000001U) && fne.reservedIP(1000001U)==poolFirst);
	assert(fne.configure("66051,66052",false,false,false,false,"10.1.2.3-10.1.2.4"));
	assert(process(second)==Event::OFFER && process(ackB)==Event::REGISTERED);
	assert(process(connect)==Event::OFFER && process(ackA)==Event::REGISTERED);
	assert(fne.registeredIP(a)==0x0A010203U && fne.registeredIP(b)==0x0A010204U);
	fne.clock(1000U); // wait for the registration response cooldown
	assert(process(conflict)==Event::CONFLICT);
	assert(process(app)==Event::UDP_RX && reply.udp.src==fne.registeredIP(a));
	assert(fne.configure("1000001",true,true,false,false,pool,true));
	assert(process(fallback)==Event::OFFER && process(arsAck)==Event::REGISTERED);
	assert(process(arsWrongIP)==Event::UDP_WRONG_ADDRESS);
	assert(process(request)==Event::ARS_SENT && fne.registeredIP(1000001U)==poolFirst);
	checkAir(reply.air + 63U, success, 117U, nid);
	assert(fne.configure("1000001,66052", true, true));
	assert(process(request) == Event::NONE);
	assert(process(arsConnect) == Event::OFFER && process(arsAck) == Event::REGISTERED);
	fne.clock(3000U);
	assert(fne.dueProbe() == 0U);
	assert(process(request, false) == Event::UDP_RX && reply.length == 0U);
	assert(process(arsBadChecksum) == Event::UDP_BAD && reply.length == 0U);
	assert(process(otherID) == Event::ARS_INVALID && reply.length == 0U);
	assert(process(truncated) == Event::ARS_INVALID && reply.length == 0U);
	assert(process(loop) == Event::UDP_WRONG_ADDRESS && reply.udp.src == reply.udp.dst);
	assert(process(wrongServer) == Event::UDP_WRONG_ADDRESS && reply.udp.src == reply.expectedIP);
	assert(process(arsWrongIP) == Event::UDP_WRONG_ADDRESS && reply.udp.src != reply.expectedIP);
	assert(process(request) == Event::ARS_SENT && reply.length == 198U && reply.ns == 1U);
	checkAir(reply.air, linkAck, 45U, nid);
	checkAir(reply.air + 63U, success, 117U, nid);
	assert(process(request) == Event::UDP_RX && reply.length == 0U);
	fne.clock(4200U);
	assert(process(request) == Event::ARS_SENT);
	checkAir(reply.air + 63U, success, 117U, nid);
	assert(process(ackB) == Event::NONE);
	assert(process(arsAck) == Event::ARS_ACK);
	fne.clock(2799U);
	assert(fne.dueProbe() == 0U);
	fne.clock(1U);
	assert(fne.dueProbe() == 1000001U);
	fne.reset();
	assert(process(explicitIP) == Event::OFFER && process(arsAck) == Event::REGISTERED);
	assert(process(request) == Event::UDP_WRONG_ADDRESS && reply.length == 0U);
	fne.reset();
	assert(process(fallback) == Event::OFFER && process(arsAck) == Event::REGISTERED);
	assert(process(occupied) == Event::OFFER && process(request) == Event::CONFLICT);
	assert(fne.registeredIP(1000001U) == 0x0A0F4241U && reply.length == 0U);
	fne.reset();
	assert(process(fallback) == Event::OFFER && process(arsAck) == Event::REGISTERED);
	assert(process(otherID) == Event::UDP_WRONG_ADDRESS && reply.length == 0U);
	assert(process(ars) == Event::ARS_SENT && fne.registeredIP(1000001U) == 0xD0F42411U);
	fne.clock(12000U);
	assert(process(arsAck) == Event::NONE && fne.dueProbe() == 0U);
	for (Frame* frame : {&arsConnect, &arsAck, &request})
		nid.encode(frame->data(), P25_DUID_PDU);
	CP25Control lab(0x293U, 1000001U, true, true, nullptr, 120U, true, &lookup, false, false, nullptr, &rssi);
	lab.configureFNE("1000001", false, true);
	assert(feed(lab, arsConnect, true) && lab.readModem(output) == 155U);
	assert(feed(lab, arsAck, true) && lab.readModem(output) == 0U);
	assert(feed(lab, request, true) && lab.readModem(output) == 200U);
	checkAir(output + 2U, linkAck, 45U, nid);
	checkAir(output + 65U, success, 117U, nid);
	assert(feed(lab, arsAck, true) && lab.readModem(output) == 0U);
	unsigned char textData[64] = {};
	P25TMS::Message decoded;
	assert(P25TMS::encode(std::u16string(28, u'X'), 31, textData) == 64U);
	assert(P25TMS::decode(textData, 64U, decoded) && decoded.sequence == 31U);
	for (unsigned int n = 0; n < 64U; ++n)
		assert(!P25TMS::decode(textData, n, decoded));
	assert(!P25TMS::encode(std::u16string(29, u'X'), 0U, textData));
	assert(!P25TMS::encode(u"", 0U, textData) && !P25TMS::encode(u"X", 32U, textData));
	assert(!P25TMS::valid(std::u16string(1, char16_t(0xD800U))));
	assert(!P25TMS::valid(std::u16string(1, char16_t(0xDC00U))));
	assert(P25TMS::valid(u"\U0001F4FB"));
	const Frame probeAck = readFrame(), ready = readFrame(), hello = readFrame(), helloAck = readFrame();
	const Frame stale = readFrame(), delivered = readFrame(), inbound = readFrame(), inboundAck = readFrame();
	const Frame receipt = readFrame(), receiptAck = readFrame(), echo = readFrame();
	const Frame nonlocal = readFrame(), badDst = readFrame(), badSrc = readFrame(), autoDst = readFrame();
	CP25FNE service;
	constexpr unsigned int radio = 1000001U;
	auto submit = [&](const Frame& f, bool idle = true) {
		assert(pdu.append(f.data(), f.size()) == Result::COMPLETE);
		return service.process(pdu, nid, idle, reply);
	};
#if !defined(_WIN32)
	{
		using Link = CP25DataNetwork;
		int listener = ::socket(AF_INET, SOCK_STREAM, 0);
		sockaddr_in addr = {};
		addr.sin_family = AF_INET;
		addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
		socklen_t len = sizeof(addr);
		assert(listener >= 0 && !::bind(listener,reinterpret_cast<sockaddr*>(&addr),len));
		assert(!::listen(listener,1) && !::getsockname(listener,reinterpret_cast<sockaddr*>(&addr),&len));
		Link link;
		link.configure(ntohs(addr.sin_port),radio);
		link.clock(1U);
		for (unsigned int i = 0; i < 100 && !link.connected(); ++i) {
			::usleep(1000);
			link.clock(1U);
		}
		assert(link.connected());
		int client = ::accept(listener,nullptr,nullptr);
		assert(client >= 0);
		assert(service.configure("1000001"));
		service.attach(&link);
		Link::Frame f;
		f.op = Link::RESTORE;
		f.id = radio;
		f.ip = 0xD0F42411U;
		f.request = 90000U;
		assert(!service.restore(f));
		service.snapshot();
		++f.ip;
		assert(!service.restore(f));
		--f.ip;
		assert(service.restore(f) && !service.restore(f));
		assert(!service.registeredIP(radio) && submit(ready) == Event::NONE);
		assert(submit(inbound) == Event::NONE && !reply.length);
		f.op = Link::TX;
		f.session = 1U;
		const unsigned char probeData[] = {0,3,240,0,3};
		CP25UDP packet{CP25FNE::SERVER, f.ip, 4007U, 4007U, probeData, sizeof(probeData)};
		f.data.resize(33U);
		assert(packet.encode(f.data.data(),33U,1U) == 33U);
		assert(service.transmit(f,nid,true,reply) == Event::GATEWAY_TX);
		const auto full = reply;
		assert(submit(selective(0,1)) == Event::NONE); // stale N(R)
		assert(submit(selective(1,1,false,1000002U)) == Event::NONE);
		assert(submit(selective(1,1,false,radio,3U,0x42U)) == Event::NONE);
		assert(submit(selective(1,0)) == Event::NONE);
		assert(submit(selective(1,8)) == Event::NONE);
		assert(submit(selective(1,uint64_t(1)<<63)) == Event::NONE);
		assert(submit(selective(1,5),false) == Event::NONE && !reply.length);
		assert(submit(selective(1,5)) == Event::SELECTIVE_RETRY);
		assert(reply.ns == 1U && reply.attempt == 1U && reply.retryMask == 5U);
		unsigned char hdr[12] = {};
		CP25Trellis decoder;
		assert(decoder.decode12(readCodedBlock(reply,0U).data(),hdr));
		assert(CCRC::checkCCITT162(hdr,12U) && hdr[6] == 2U && hdr[7] == 0U && hdr[8] == 0x18U);
		assert(readCodedBlock(reply,1U) == readCodedBlock(full,1U));
		assert(readCodedBlock(reply,2U) == readCodedBlock(full,3U));
		assert(submit(selective(1,5)) == Event::NONE && !reply.length);
		service.clock(300U);
		assert(submit(selective(1,4)) == Event::SELECTIVE_RETRY && reply.attempt == 2U);
		assert(readCodedBlock(reply,1U) == readCodedBlock(full,3U));
		service.clock(300U);
		assert(submit(selective(1,4)) == Event::NONE && !reply.length);
		assert(submit(probeAck) == Event::UDP_ACK && !service.registeredIP(radio));
		assert(submit(selective(1,4)) == Event::NONE);
		assert(submit(ready) == Event::GATEWAY_RX && service.registeredIP(radio) == f.ip);
		service.clock(40000U);
		assert(service.transmit(f,nid,true,reply) == Event::GATEWAY_TX);
		assert(reply.ns == 2U);
		assert(submit(ready) == Event::GATEWAY_RX);
		auto receiptFrame = f;
		receiptFrame.op = Link::FINISH;
		receiptFrame.data.clear();
		++receiptFrame.request;
		assert(!service.finish(receiptFrame));
		--receiptFrame.request;
		++receiptFrame.session;
		assert(!service.finish(receiptFrame));
		--receiptFrame.session;
		assert(service.finish(receiptFrame) && !service.finish(receiptFrame));
		assert(submit(selective(2,1)) == Event::NONE);
		++f.request;
		// The external gateway always uses two leading TDUs. A 13-unit
		// text spans five data blocks and ends just past the LDU boundary.
		const unsigned char payload[34] = {};
		CP25UDP five{CP25FNE::SERVER, f.ip, 4007U, 4007U, payload, sizeof(payload)};
		f.data.resize(62U);
		assert(five.encode(f.data.data(),62U,2U) == 62U);
		assert(service.transmit(f,nid,true,reply) == Event::GATEWAY_TX && reply.ns == 3U);
		assert(reply.length == 225U && nid.decode(reply.air+207U) && nid.getDUID() == P25_DUID_TERM);
		assert(!service.finish(receiptFrame));
		service.clock(51000U);
		assert(service.registeredIP(radio) == f.ip);
		service.clock(3500000U);
		assert(service.transmit(f,nid,true,reply) == Event::GATEWAY_TX);
		assert(reply.ns == 4U);
		service.clock(11000U);
		assert(submit(selective(4,2)) == Event::SELECTIVE_RETRY);
		service.clock(1000U);
		assert(submit(selective(4,2)) == Event::NONE);
		service.clock(37000U);
		assert(!service.registeredIP(radio));
		service.snapshot();
		f.op = Link::RESTORE;
		f.session = 0U;
		f.data.clear();
		assert(!service.restore(f));
		service = CP25FNE{};
		// On the TCP side all datagrams use the reservation. On RF the
		// APX keeps its automatic address and both checksums must validate.
		Link pooled;
		pooled.configure(ntohs(addr.sin_port),radio);
		pooled.clock(1U);
		for (unsigned int i=0; i<100 && !pooled.connected(); ++i) {
			::usleep(1000);
			pooled.clock(1U);
		}
		assert(pooled.connected());
		int conn=::accept(listener,nullptr,nullptr);
		timeval timeout{2,0};
		assert(conn>=0 && !::setsockopt(conn,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout)));
		auto next = [&](unsigned int op) {
			pooled.clock(1U);
			uint32_t n=0U;
			assert(::recv(conn,&n,4,MSG_WAITALL)==4);
			n=ntohl(n);
			assert(n>=24 && n<=1048);
			Frame buf(n);
			assert(::recv(conn,buf.data(),n,MSG_WAITALL)==int(n));
			assert(buf[5]==op);
			return buf;
		};
		assert(service.configure("1000001",false,false,false,false,pool,true));
		service.attach(&pooled);
		service.snapshot();
		next(Link::HELLO);
		Frame ranges=next(Link::IP_POOL);
		assert(ranges[6]==1 && ranges.size()==28 && ranges[19]==41 && ranges[23]==10 && ranges[27]==65);
		next(Link::SNAPSHOT);
		assert(submit(fallback)==Event::OFFER && submit(arsAck)==Event::REGISTERED);
		assert(next(Link::UP)[23]==10U);
		assert(submit(request)==Event::GATEWAY_RX);
		Frame change=next(Link::IP);
		assert(change[6]==Link::RF_ALIAS && change[23]==10U);
		Frame incoming=next(Link::RX);
		CP25UDP datagram;
		assert(datagram.decode(incoming.data()+24,incoming.size()-24));
		assert(datagram.src==poolFirst && datagram.dst==CP25FNE::SERVER && datagram.dport==4005);
		assert(incoming[23]==10 && datagram.size==19);
		service=CP25FNE{};
		assert(service.configure("1000001",false,false,false,false,pool,true));
		service.attach(&pooled);
		service.snapshot();
		next(Link::IP_POOL);
		next(Link::SNAPSHOT);
		f.flags=Link::RF_ALIAS;
		f.ip=poolFirst+1;
		assert(!service.restore(f));
		f.ip=poolFirst;
		assert(service.restore(f));
		assert(next(Link::UP)[6]==(Link::RF_ALIAS|3U));
		f.op=Link::TX;
		f.session=1;
		f.data.resize(33);
		packet.dst=poolFirst;
		assert(packet.encode(f.data.data(),33,1)==33);
		assert(service.transmit(f,nid,true,reply)==Event::GATEWAY_TX);
		assert(next(Link::STATUS)[23]==10);
		assert(pdu.append(reply.air+36,117)==Result::COMPLETE);
		assert(datagram.decode(pdu.data(),pdu.size()) && datagram.dst==0xD0F42411U);
		assert(submit(ready)==Event::GATEWAY_RX && service.registeredIP(radio)==poolFirst);
		incoming=next(Link::RX);
		assert(datagram.decode(incoming.data()+24,incoming.size()-24) && datagram.src==poolFirst);
		// A gateway may query a registered radio once. Do not pass through
		// arbitrary data, triggered tracking or TMS probes on the location port.
		f.op=Link::FINISH;
		f.flags=0U;
		f.data.clear();
		assert(service.finish(f));
		f.op=Link::TX;
		++f.request;
		unsigned char location[] = {0x09,6,0x22,4,0,0,0,1};
		CP25UDP query{CP25FNE::SERVER,poolFirst,4001U,4001U,location,sizeof(location)};
		f.data.resize(36U);
		assert(query.encode(f.data.data(),36,2)==36);
		assert(service.transmit(f,nid,true,reply)==Event::NONE);
		assert(next(Link::STATUS)[6]==Link::INVALID);
		location[0]=0x05U;
		assert(query.encode(f.data.data(),36,2)==36);
		assert(service.transmit(f,nid,false,reply)==Event::NONE);
		assert(next(Link::STATUS)[6]==Link::BUSY);
		assert(service.transmit(f,nid,true,reply)==Event::GATEWAY_TX);
		assert(next(Link::STATUS)[6]==Link::QUEUED);
		assert(pdu.append(reply.air+36,117)==Result::COMPLETE);
		assert(datagram.decode(pdu.data(),pdu.size()) && datagram.dst==0xD0F42411U &&
			datagram.dport==4001U && datagram.size==8U && !::memcmp(datagram.payload,location,8));
		service=CP25FNE{};
		::close(conn);
		::close(client);
		::close(listener);
	}
#endif
	auto readyRadio = [&](bool enabled) {
		assert(service.configure("1000001", true, true, enabled));
		assert(submit(arsConnect) == Event::OFFER && submit(arsAck) == Event::REGISTERED);
		assert(submit(request) == Event::ARS_SENT && submit(arsAck) == Event::ARS_ACK);
		service.clock(2800U);
		assert(service.probe(radio, nid, reply) == Event::UDP_SENT);
		assert(submit(probeAck) == Event::UDP_ACK && submit(ready) == Event::TMS_ACK);
	};
	auto repair = [&](const Frame& data,bool idle=true) {
		assert(pdu.append(data.data(),data.size(),true) == Result::PARTIAL);
		assert(!pdu.size() && !pdu.active());
		return service.repair(pdu,nid,idle,reply);
	};
	const Frame gaps = inboundTest(inbound,0,5);
	const Frame retry0 = inboundTest(inbound,1,0);
	const Frame retry2 = inboundTest(inbound,4,0);
	assert(repair(gaps) == Event::NONE);
	readyRadio(true);
	assert(repair(gaps,false) == Event::NONE && !reply.length);
	assert(repair(retry0) == Event::NONE);
	assert(repair(gaps) == Event::REQUEST_RETRY);
	checkRequest(reply,5);
	assert(repair(inboundTest(inbound,5,0,16)) == Event::NONE); // another N(S)
	assert(repair(inboundTest(inbound,5,0,1)) == Event::NONE); // another FSN
	assert(repair(inboundTest(inbound,2,0)) == Event::NONE); // already present
	assert(repair(inboundTest(inbound,5,4)) == Event::REQUEST_RETRY);
	checkRequest(reply,4);
	assert(reply.attempt == 2U && repair(retry0) == Event::NONE);
	assert(repair(inboundTest(inbound,4,4)) == Event::NONE && !reply.length);
	assert(repair(retry2) == Event::REPAIRED);
	CP25PDU expected;
	assert(expected.append(inbound.data(),inbound.size()) == Result::COMPLETE);
	assert(pdu.size() == expected.size() && !std::memcmp(pdu.data(),expected.data(),pdu.size()));
	assert(!std::memcmp(pdu.header(),expected.header(),12U));
	assert(repair(retry2) == Event::NONE);
	assert(repair(gaps) == Event::REQUEST_RETRY);
	assert(repair(inboundTest(inbound,5,0,0,true)) == Event::NONE && !pdu.size());
	assert(repair(gaps) == Event::REQUEST_RETRY);
	service.clock(11000U);
	assert(repair(gaps) == Event::REQUEST_RETRY && reply.attempt == 2U);
	assert(repair(gaps) == Event::NONE && !reply.length);
	service.clock(1000U);
	assert(repair(retry0) == Event::NONE);
	assert(repair(gaps) == Event::REQUEST_RETRY && reply.attempt == 1U);
	service.reset();
	readyRadio(true);
	assert(repair(retry0) == Event::NONE);
	service.clock(36000U); // let the unsolicited greeting expire
	assert(repair(inboundTest(inbound,0,2)) == Event::REQUEST_RETRY);
	checkRequest(reply,2);
	assert(repair(inboundTest(inbound,2,0)) == Event::REPAIRED);
	assert(service.process(pdu,nid,true,reply)==Event::TEXT_RX);
	service = CP25FNE{};
	readyRadio(true);
	assert(submit(ready) == Event::TMS_REPEAT && !service.queueText(radio, u"busy"));
	service.clock(2799U);
	assert(!service.dueProbe());
	service.clock(1U);
	assert(service.probe(radio, nid, reply) == Event::TEXT_SENT && reply.length == 198U);
	assert(reply.messageID == 1U && reply.units == 8U);
	checkAir(reply.air + 36U, hello, 144U, nid);
	assert(submit(helloAck) == Event::UDP_ACK);
	assert(submit(stale) == Event::TEXT_INVALID && !reply.length);
	assert(submit(delivered) == Event::TEXT_ACK && reply.length == 63U);
	assert(submit(delivered) == Event::TEXT_REPEAT && reply.length == 63U);
	assert(submit(nonlocal) == Event::TEXT_INVALID && !reply.length);
	assert(submit(badDst) == Event::UDP_WRONG_ADDRESS && !reply.length);
	assert(submit(badSrc) == Event::UDP_WRONG_ADDRESS && !reply.length);
	assert(submit(inbound, false) == Event::UDP_RX && !reply.length);
	assert(submit(inbound) == Event::TEXT_RX && reply.messageID == 7U && reply.units == 4U);
	assert(reply.length == 198U);
	checkAir(reply.air, inboundAck, 45U, nid);
	checkAir(reply.air + 63U, receipt, 117U, nid);
	assert(submit(receiptAck) == Event::UDP_ACK);
	service.clock(2800U);
	assert(service.probe(radio, nid, reply) == Event::TEXT_SENT && reply.length == 171U);
	checkAir(reply.air + 36U, echo, 117U, nid);
	service.clock(12000U);
	assert(submit(inbound) == Event::TEXT_REPEAT);
	service.clock(12000U);
	assert(!service.dueProbe() && submit(autoDst) == Event::TEXT_RX);
	service.reset();
	service.clock(3000U);
	assert(!service.dueProbe() && !service.queueText(radio, u"offline"));
	readyRadio(false);
	service.clock(3000U);
	assert(!service.dueProbe() && submit(inbound) == Event::UDP_RX && !reply.length);
	unsigned char big[P25TMS::MAX_BYTES] = {};
	const std::u16string limit(200, u'L');
	assert(P25TMS::encode(limit, 31U, big, 16777214U) == 422U);
	assert(big[0] == 1U && P25TMS::decode(big, 422U, decoded) && decoded.text == limit && decoded.address == 16777214U);
	for (unsigned int i = 0U; i < 422U; ++i)
		assert(!P25TMS::decode(big, i, decoded));
	assert(!P25TMS::encode(limit + u"L", 0U, big) && !P25TMS::encode(limit, 0U, big, 16777215U));
	big[4] = '0';
	assert(!P25TMS::decode(big, 422U, decoded));
	big[4] = '1';
	big[18] = '5';
	assert(!P25TMS::decode(big, 422U, decoded));
	const Frame reg2 = readFrame(), ack2 = readFrame(), ars2 = readFrame(), link2 = readFrame(), ready2 = readFrame();
	const Frame fragFirst = readFrame(), fragLast = readFrame(), wrongNS = readFrame(), wrongFSN = readFrame();
	const Frame wrongRadio = readFrame(), corruptTail = readFrame(), self = readFrame(), offline = readFrame(), fragMismatch = readFrame();
	const Frame sentFirst = readFrame(), sentLast = readFrame(), okFirst = readFrame(), okLast = readFrame();
	const Frame delivered2 = readFrame(), nackFirst = readFrame(), direct = readFrame(), directIP = readFrame();
	const Frame start3 = readFrame(), mid3 = readFrame(), end3 = readFrame();
	constexpr unsigned int other = 1000002U;
	auto twoPeers = [&](bool routing) {
		service = CP25FNE{};
		assert(service.configure("1000001,1000002", true, true, false, routing));
		assert(submit(arsConnect) == Event::OFFER && submit(arsAck) == Event::REGISTERED);
		assert(submit(request) == Event::ARS_SENT && submit(arsAck) == Event::ARS_ACK);
		service.clock(2800U);
		assert(service.probe(radio, nid, reply) == Event::UDP_SENT);
		assert(submit(probeAck) == Event::UDP_ACK && submit(ready) == Event::TMS_ACK);
		if (routing)
			assert(submit(offline) == Event::TEXT_INVALID && !reply.length);
		assert(submit(reg2) == Event::OFFER && submit(ack2) == Event::REGISTERED);
		assert(submit(ars2) == Event::ARS_SENT && submit(ack2) == Event::ARS_ACK);
		service.clock(2800U);
		assert(service.probe(other, nid, reply) == Event::UDP_SENT);
		assert(submit(link2) == Event::UDP_ACK && submit(ready2) == Event::TMS_ACK);
	};
	twoPeers(false);
	assert(submit(fragFirst) == Event::NONE && submit(direct) == Event::UDP_RX && !reply.length);
	twoPeers(true);
	assert(submit(self) == Event::TEXT_INVALID && submit(fragMismatch) == Event::TEXT_INVALID && !reply.length);
	assert(submit(fragFirst, false) == Event::NONE && submit(fragLast) == Event::UDP_BAD);
	assert(submit(fragFirst) == Event::FRAGMENT_ACK && reply.length == 63U && !reply.last);
	service.clock(10000U);
	assert(submit(fragLast) == Event::UDP_BAD && !reply.length);
	assert(submit(fragFirst) == Event::FRAGMENT_ACK && submit(corruptTail) == Event::UDP_BAD && !reply.length);
	assert(submit(fragFirst) == Event::FRAGMENT_ACK && submit(fragFirst) == Event::FRAGMENT_ACK);
	assert(submit(wrongNS) == Event::UDP_BAD && submit(wrongFSN) == Event::UDP_BAD && submit(wrongRadio) == Event::UDP_BAD);
	assert(submit(fragLast) == Event::TEXT_ROUTED && reply.target == other && reply.units == 36U && reply.length == 198U);
	assert(submit(helloAck) == Event::UDP_ACK && submit(directIP) == Event::UDP_RX && !reply.length);
	service.clock(2800U);
	assert(service.dueProbe() == other && service.probe(other, nid, reply) == Event::TEXT_SENT);
	assert(reply.length == 198U && !reply.fragment && !reply.last && reply.messageID == 1U);
	checkAir(reply.air + 36U, sentFirst, 144U, nid);
	service.clock(5000U);
	assert(service.probe(other, nid, reply) == Event::TEXT_SENT && reply.retry && reply.ns == 2U);
	checkAir(reply.air + 36U, sentFirst, 144U, nid);
	assert(submit(okLast) == Event::NONE && submit(helloAck) == Event::NONE && !service.dueProbe());
	assert(submit(okFirst) == Event::UDP_ACK);
	service.clock(299U);
	assert(!service.dueProbe());
	service.clock(1U);
	assert(service.probe(other, nid, reply) == Event::TEXT_SENT && reply.last && reply.fragment == 1U);
	checkAir(reply.air + 36U, sentLast, 144U, nid);
	assert(submit(okLast) == Event::UDP_ACK && submit(delivered2) == Event::TEXT_ACK);
	assert(submit(fragLast) == Event::TEXT_REPEAT && reply.length == 198U);
	service.clock(3000U);
	assert(!service.dueProbe());
	for (bool timeout : {false, true}) {
		twoPeers(true);
		assert(submit(start3) == Event::FRAGMENT_ACK && submit(mid3) == Event::FRAGMENT_ACK);
		assert(submit(end3) == Event::TEXT_ROUTED && submit(helloAck) == Event::UDP_ACK);
		service.clock(2800U);
		assert(service.probe(other, nid, reply) == Event::TEXT_SENT && !reply.last);
		if (!timeout)
			assert(submit(nackFirst) == Event::UDP_NACK);
		else {
			service.clock(5000U);
			assert(service.probe(other, nid, reply) == Event::TEXT_SENT && reply.retry);
		}
		service.clock(5000U);
		assert(!service.dueProbe() && submit(okFirst) == Event::NONE);
		assert(submit(directIP) == Event::TEXT_ROUTED);
	}
	service = CP25FNE{};
	service.setEchoGreeting(limit);
	readyRadio(true);
	for (unsigned int part = 0U; part < 8U; ++part) {
		const Frame reference = readFrame(), positive = readFrame();
		service.clock(part ? 300U : 2800U);
		assert(service.probe(radio, nid, reply) == Event::TEXT_SENT);
		assert(reply.messageID == 1U && reply.units == 200U && reply.fragment == part && reply.last == (part == 7U));
		checkAir(reply.air + 36U, reference, reply.last ? 90U : 144U, nid);
		assert(!service.dueProbe() && submit(positive) == Event::UDP_ACK);
	}
	assert(submit(delivered) == Event::TEXT_ACK && !service.dueProbe());
	// A radio can transmit one long confirmed PDU spanning several modem frames.
	twoPeers(true);
	Frame longRadio;
	for (unsigned int i = 0U; i < 4U; ++i) {
		const Frame chunk = readFrame();
		longRadio.insert(longRadio.end(),chunk.begin(),chunk.end());
		assert(pdu.append(chunk.data(), chunk.size()) == (i == 3U ? Result::COMPLETE : Result::MORE));
	}
	assert(pdu.blocks() == 29U && pdu.size() == 448U);
	assert(service.process(pdu, nid, true, reply) == Event::TEXT_ROUTED);
	assert(reply.target == other && reply.units == 200U);
	// Lose a block crossing the first LDU boundary, plus the final CRC block.
	const Frame originalLong(pdu.data(),pdu.data() + pdu.size());
	const unsigned int losses = (1U<<7) | (1U<<28);
	const Frame damagedLong = inboundTest(longRadio,0U,losses);
	twoPeers(true);
	for (unsigned int i = 0U; i < 4U; ++i)
		assert(pdu.append(damagedLong.data()+216U*i,216U,true) == (i == 3U ? Result::PARTIAL : Result::MORE));
	assert(service.repair(pdu,nid,true,reply) == Event::REQUEST_RETRY);
	checkRequest(reply,losses);
	assert(repair(inboundTest(longRadio,losses,0U)) == Event::REPAIRED);
	assert(pdu.size() == originalLong.size() && !std::memcmp(pdu.data(),originalLong.data(),originalLong.size()));
	assert(service.process(pdu,nid,true,reply) == Event::TEXT_ROUTED);
	assert(reply.target == other && reply.units == 200U);
	// Match the 81-unit field case. Advance the second synthetic session
	// with acknowledged datagrams so the last fragment wraps from 7 to 0.
	for (unsigned int start : {2U, 5U}) {
		service = CP25FNE{};
		service.setEchoGreeting(u"P25 TEST 81 01 02 03 04 05 06 07 08 09 10 11 12 13 14 15 16 17 18 19 20 21 22 END");
		readyRadio(true);
		for (unsigned int ns = 2U; ns < start; ++ns) {
			const unsigned char bytes[] = {0U, 2U, 0xBFU, 0U};
			CP25UDP gap{CP25FNE::SERVER, service.registeredIP(radio), 4007U, 4007U, bytes, sizeof(bytes)};
			assert(service.sendUDP(radio, nid, gap, reply) && reply.ns == ns);
			assert(submit(readFrame()) == Event::UDP_ACK);
		}
		for (unsigned int part = 0U; part < 4U; ++part) {
			service.clock(part ? 300U : 2800U);
			assert(service.probe(radio, nid, reply) == Event::TEXT_SENT);
			assert(reply.units == 81U && reply.messageID == 1U && reply.fragment == part);
			assert(reply.ns == ((start + part) & 7U) && reply.last == (part == 3U));
			checkAir(reply.air + 36U, readFrame(), reply.last ? 90U : 144U, nid);
			assert(submit(readFrame()) == Event::UDP_ACK);
		}
		assert(submit(delivered) == Event::TEXT_ACK && !service.dueProbe());
	}
	auto readBurst = [](unsigned int count) {
		Frame result;
		while (count--) {
			const Frame chunk = readFrame();
			result.insert(result.end(), chunk.begin(), chunk.end());
		}
		return result;
	};
	const std::u16string trial = u"P25 TEST 81 01 02 03 04 05 06 07 08 09 10 11 12 13 14 15 16 17 18 19 20 21 22 END";
	for (const auto& text : {trial, limit}) {
		service = CP25FNE{};
		service.setSinglePDU(true);
		service.setEchoGreeting(text);
		readyRadio(true);
		service.clock(2800U);
		assert(service.probe(radio, nid, reply) == Event::TEXT_SENT);
		assert(reply.last && !reply.fragment && reply.ns == 2U && reply.units == text.size());
		const unsigned int bytes = text == trial ? 369U : 747U;
		assert(reply.length == bytes + 54U);
		checkAir(reply.air + 36U, readBurst(text == trial ? 2U : 4U), bytes, nid);
		assert(submit(helloAck) == Event::UDP_ACK && submit(delivered) == Event::TEXT_ACK);
	}
	// Sweep all short and long text lengths. Check the last coded block,
	// trailing nulls, last status symbol and following TDU independently.
	for (unsigned int units = 1U; units <= 200U; ++units) {
		service = CP25FNE{};
		service.setSinglePDU(true);
		service.setEchoGreeting(std::u16string(units, u'X'));
		readyRadio(true);
		service.clock(2800U);
		assert(service.probe(radio,nid,reply) == Event::TEXT_SENT);
		const unsigned int blocks = (36U + 2U*units + 4U + 15U) / 16U;
		const unsigned int bits = 112U + (1U + blocks)*196U;
		const unsigned int groups = (bits + 69U) / 70U;
		// Embedded probes fit a short burst in one LDU when possible.
		const unsigned int base = groups*9U + 18U;
		const unsigned int capacity = base <= 216U ? 216U : sizeof(reply.air);
		const unsigned int lead = capacity-base >= 36U ? 36U : capacity-base >= 18U ? 18U : 0U;
		const auto* air = reply.air + lead;
		assert(reply.length == base + lead);
		if (blocks == 4U) assert(reply.length == 198U);
		if (blocks == 5U) assert(reply.length == 207U);
		for (unsigned int i = bits; i < groups*70U; ++i) {
			const unsigned int pos = withStatus(i);
			assert(!(air[pos/8U] & (0x80U >> (pos%8U))));
		}
		assert((air[groups*9U-1U] & 3U) == (groups % 2U ? 3U : 2U));
		assert(nid.decode(air + groups*9U) && nid.getDUID() == P25_DUID_TERM);
		CP25PDU roundTrip;
		for (unsigned int offset = 0; offset < groups*9U; offset += 216U) {
			const unsigned int left = groups*9U - offset;
			assert(roundTrip.append(air + offset, left > 216U ? 216U : left) ==
				(left > 216U ? Result::MORE : Result::COMPLETE));
		}
		assert(roundTrip.blocks() == blocks && roundTrip.size() == 36U + 2U*units);
	}
	// Drive the actual control queue, including both writes of an 81-unit echo.
	CP25Control stream(0x293U, radio, true, true, nullptr, 120U, true, &lookup, false, false, nullptr, &rssi);
	stream.configureFNE("1000001", true, true, true, false, true);
	auto inject = [&](Frame frame, unsigned int expect) {
		nid.encode(frame.data(), P25_DUID_PDU);
		assert(feed(stream, frame, true) && stream.readModem(output) == expect);
	};
	inject(arsConnect, 155U);
	inject(arsAck, 0U);
	inject(request, 200U);
	inject(arsAck, 0U);
	stream.clock(2800U);
	assert(stream.readModem(output) == 173U);
	inject(probeAck, 0U);
	inject(inboundTest(ready,0,2), 92U);
	inject(inboundTest(ready,2,0), 65U);
	stream.clock(2800U);
	assert(stream.readModem(output) == 200U);
	inject(helloAck, 0U);
	inject(delivered, 65U);
	inject(readFrame(), 0U);
	assert(feed(stream, readFrame(), false) && stream.readModem(output) == 200U);
	inject(receiptAck, 0U);
	stream.clock(2800U);
	Frame burst;
	for (unsigned int bytes : {216U, 207U}) {
		assert(stream.readModem(output) == bytes + 2U && output[0] == TAG_DATA && output[1] == 0U);
		burst.insert(burst.end(), output + 2U, output + 2U + bytes);
	}
	assert(!stream.readModem(output));
	checkAir(burst.data() + 36U, readBurst(2U), 369U, nid);
	// Complete the echo, then drive a 200-unit text through the same session.
	inject(readFrame(), 0U);
	inject(stale, 65U); // application ACK for message 2
	inject(readFrame(), 0U);
	for (unsigned int i = 1U; i < 4U; ++i) {
		assert(feed(stream, readFrame(), false));
		assert(stream.readModem(output) == (i == 3U ? 200U : 0U));
	}
	inject(readFrame(), 0U);
	stream.clock(2800U);
	burst.clear();
	for (unsigned int bytes : {216U, 216U, 216U, 153U}) {
		assert(stream.readModem(output) == bytes + 2U && output[0] == TAG_DATA && output[1] == 0U);
		burst.insert(burst.end(), output + 2U, output + 2U + bytes);
	}
	assert(!stream.readModem(output) && burst.size() == 801U);
	checkAir(burst.data() + 36U, readBurst(4U), 747U, nid);
	inject(readFrame(), 0U);
	inject(readFrame(), 65U);
	// Field sequence. Only the matching application ACK releases the next text.
	service = CP25FNE{};
	service.setSinglePDU(true);
	service.setEchoGreeting(u"P25 ECHO 81 01 02 03 04 05 06 07 08 09 10 11 12 13 14 15 16 17 18 19 20 21 22 END");
	readyRadio(true);
	service.clock(2800U);
	assert(service.probe(radio, nid, reply) == Event::TEXT_SENT && reply.units == 81U);
	checkAir(reply.air + 36U, readBurst(2U), 369U, nid);
	assert(submit(helloAck) == Event::UDP_ACK && submit(delivered) == Event::TEXT_ACK);
	assert(service.queueText(radio, u"P25 TEST 200 01 02 03 04 05 06 07 08 09 10 11 12 13 14 15 16 17 18 19 20 21 22 23 24 25 26 27 28 29 30 31 32 33 34 35 36 37 38 39 40 41 42 43 44 45 46 47 48 49 50 51 52 53 54 55 56 57 58 59 60 END 200"));
	service.clock(2800U);
	assert(service.probe(radio, nid, reply) == Event::TEXT_SENT && reply.units == 200U && reply.ns == 3U);
	checkAir(reply.air + 36U, readBurst(4U), 747U, nid);
	assert(submit(receiptAck) == Event::UDP_ACK && submit(stale) == Event::TEXT_ACK);
	assert(!service.dueProbe());
	assert(std::fgetc(stdin) == EOF);
	std::puts("P25 PDU and RF control tests passed");
}
