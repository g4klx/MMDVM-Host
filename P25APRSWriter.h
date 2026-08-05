/*
*   Copyright (C) 2026 by Andrei Shcherbakov R2BMP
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

#if !defined(P25APRSWriter_H)
#define P25APRSWriter_H

#include "Defines.h"

#if defined(USE_P25)

#include <string>
#include <ctime>
#include <map>

// Gates positions received in the Motorola embedded GPS link control to
// APRS-IS, by publishing ready made APRS frames to APRSGateway over MQTT the
// same way the other gateways do.
class CP25APRSWriter {
public:
	CP25APRSWriter(const std::string& gateCallsign, unsigned int suffix, const std::string& symbol, const std::string& comment, unsigned int minInterval, bool sendExpired);
	~CP25APRSWriter();

	// latitude/longitude in signed degrees; callsign without an SSID
	void write(unsigned int id, const std::string& callsign, float latitude, float longitude, bool expired);

private:
	std::string  m_gateCallsign;
	unsigned int m_suffix;
	std::string  m_symbol;
	std::string  m_comment;
	unsigned int m_minInterval;
	bool         m_sendExpired;
	std::map<unsigned int, time_t> m_lastSent;
};

#endif

#endif
