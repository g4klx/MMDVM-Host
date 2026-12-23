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

#include "P25APRSWriter.h"

#if defined(USE_P25)

#include "MQTTConnection.h"
#include "Log.h"

#include <cstdio>
#include <cstring>

extern CMQTTConnection* m_mqtt;

CP25APRSWriter::CP25APRSWriter(const std::string& gateCallsign, unsigned int suffix, const std::string& symbol, const std::string& comment, unsigned int minInterval, bool sendExpired) :
m_gateCallsign(gateCallsign),
m_suffix(suffix),
m_symbol(symbol),
m_comment(comment),
m_minInterval(minInterval),
m_sendExpired(sendExpired),
m_lastSent()
{
}

CP25APRSWriter::~CP25APRSWriter()
{
}

void CP25APRSWriter::write(unsigned int id, const std::string& callsign, float latitude, float longitude, bool expired)
{
	if (m_mqtt == nullptr)
		return;

	if (callsign.empty())
		return;

	// Ids with no callsign in the lookup resolve to their decimal digits;
	// APRS wants callsigns, so skip those.
	if (callsign.find_first_not_of("0123456789") == std::string::npos)
		return;

	// A radio without a fix repeats its last saved position with the expired
	// bit set; a stale position is usually not worth mapping.
	if (expired && !m_sendExpired)
		return;

	// Rate limit per radio id rather than per callsign: the id is always
	// present in the link control, while the callsign lookup can fail, and on
	// a shared repeater one station must not hold back the others.
	time_t now = ::time(nullptr);
	std::map<unsigned int, time_t>::const_iterator it = m_lastSent.find(id);
	if (it != m_lastSent.end() && (now - it->second) < (time_t)m_minInterval)
		return;

	float lat = latitude  < 0.0F ? -latitude  : latitude;
	float lon = longitude < 0.0F ? -longitude : longitude;

	unsigned int latDeg = (unsigned int)lat;
	unsigned int lonDeg = (unsigned int)lon;
	float latMin = (lat - float(latDeg)) * 60.0F;
	float lonMin = (lon - float(lonDeg)) * 60.0F;

	char output[300U];
	int n = ::snprintf(output, sizeof(output), "%s-%u>APDPRS,P25*,qAR,%s:!%02u%05.2f%c%c%03u%05.2f%c%c%s%s\r\n",
		callsign.c_str(), m_suffix, m_gateCallsign.c_str(),
		latDeg, latMin, latitude  < 0.0F ? 'S' : 'N', m_symbol.at(0U),
		lonDeg, lonMin, longitude < 0.0F ? 'W' : 'E', m_symbol.at(1U),
		m_comment.c_str(), expired ? " (last known)" : "");

	// Out-of-range values do not fit: report nothing rather than a truncated line
	if ((n < 0) || (n >= int(sizeof(output))))
		return;

	m_mqtt->publish("aprs-gateway/aprs", output);

	m_lastSent[id] = now;

	LogMessage("P25, APRS position sent for %s-%u", callsign.c_str(), m_suffix);
}

#endif
