// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once
#include "Defines.h"
#if defined(USE_P25)
#include <cstdint>
#include <vector>

// Single non-blocking loopback connection. No radio payload logging.
class CP25DataNetwork {
public:
	enum Op { HELLO=1, UP, IP, DOWN, RX, TX, STATUS, PING, PONG, POSITION, SNAPSHOT, RESTORE, FINISH, IP_POOL };
	static constexpr unsigned int RF_ALIAS = 4U;
	enum Result { QUEUED=1, ACK, NACK, BUSY, INVALID, TIMEOUT };
	struct Frame {
		unsigned int op=0, flags=0, id=0, session=0, request=0, ip=0;
		std::vector<unsigned char> data;
	};
	CP25DataNetwork() = default;
	CP25DataNetwork(const CP25DataNetwork&) = delete;
	CP25DataNetwork& operator=(const CP25DataNetwork&) = delete;
	~CP25DataNetwork();
	void configure(unsigned int port, unsigned int node);
	bool clock(unsigned int ms);
	bool read(Frame& frame);
	bool write(unsigned int op, unsigned int id=0, unsigned int session=0, unsigned int request=0,
		unsigned int ip=0, unsigned int flags=0, const unsigned char* payload=nullptr, unsigned int size=0);
	bool connected() const { return m_connected; }
private:
	void closeLink();
	intptr_t m_fd = -1;
	bool m_connected = false;
	unsigned int m_port=0, m_node=0, m_delay=0, m_idle=0;
	std::vector<unsigned char> m_in, m_out;
};
#endif
