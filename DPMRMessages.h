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

#if !defined(DPMRMessages_H)
#define	DPMRMessages_H

#include "Defines.h"

#if defined(USE_DPMR)

class CDPMRHeader {
public:
	CDPMRHeader();

	bool decode(const unsigned char* frame);

	void encode(unsigned char* frame, unsigned int channelCode) const;

	unsigned char getMessageType() const    { return m_mt; }
	unsigned int  getCalledId() const       { return m_called; }
	unsigned int  getCallingId() const      { return m_calling; }
	unsigned char getCommsMode() const      { return m_mode; }
	unsigned char getVersion() const        { return m_version; }
	unsigned char getCommsFormat() const    { return m_format; }
	bool          getEmergency() const      { return m_emergency; }
	unsigned char getMIType() const         { return m_miType; }
	unsigned char getMIDetail() const       { return m_miDetail; }

	void setMessageType(unsigned char mt)   { m_mt = mt & 0x0FU; }
	void setCalledId(unsigned int id)       { m_called = id & 0xFFFFFFU; }
	void setCallingId(unsigned int id)      { m_calling = id & 0xFFFFFFU; }
	void setCommsMode(unsigned char mode)   { m_mode = mode & 0x07U; }
	void setVersion(unsigned char version)  { m_version = version & 0x03U; }
	void setCommsFormat(unsigned char f)    { m_format = f & 0x03U; }
	void setEmergency(bool emergency)       { m_emergency = emergency; }
	void setMIType(unsigned char type)      { m_miType = type & 0x07U; }
	void setMIDetail(unsigned char detail)  { m_miDetail = detail; }

private:
	unsigned char m_mt;
	unsigned int  m_called;
	unsigned int  m_calling;
	unsigned char m_mode;
	unsigned char m_version;
	unsigned char m_format;
	bool          m_emergency;
	bool          m_preservation;
	unsigned char m_miType;
	unsigned char m_miDetail;
};

class CDPMRCCH {
public:
	CDPMRCCH();

	bool decode(const unsigned char* frame);

	void encode(unsigned char* frame, unsigned int channelCode) const;

	unsigned char getFrameNumber() const    { return m_fn; }
	unsigned int  getIdPart() const         { return m_idPart; }
	unsigned char getCommsMode() const      { return m_mode; }
	unsigned char getVersion() const        { return m_version; }
	unsigned char getCommsFormat() const    { return m_format; }
	bool          getEmergency() const      { return m_emergency; }
	unsigned int  getSlowData() const       { return m_sld; }

	void setFrameNumber(unsigned char fn)   { m_fn = fn & 0x03U; }
	void setIdPart(unsigned int part)       { m_idPart = part & 0xFFFU; }
	void setCommsMode(unsigned char mode)   { m_mode = mode & 0x07U; }
	void setVersion(unsigned char version)  { m_version = version & 0x03U; }
	void setCommsFormat(unsigned char f)    { m_format = f & 0x03U; }
	void setEmergency(bool emergency)       { m_emergency = emergency; }
	void setSlowData(unsigned int sld)      { m_sld = sld & 0x3FFFFU; }

	void setIds(unsigned int calledId, unsigned int callingId);

private:
	unsigned char m_fn;
	unsigned int  m_idPart;
	unsigned char m_mode;
	unsigned char m_version;
	unsigned char m_format;
	bool          m_emergency;
	bool          m_preservation;
	unsigned int  m_sld;
};

class CDPMREnd {
public:
	CDPMREnd();

	bool decode(const unsigned char* frame);

	void encode(unsigned char* frame) const;

	unsigned char getEndType() const        { return m_type; }
	unsigned char getStatus() const         { return m_status; }

	void setEndType(unsigned char type)     { m_type = type & 0x03U; }
	void setStatus(unsigned char status)    { m_status = status & 0x1FU; }

private:
	unsigned char m_type;
	unsigned char m_arq;
	unsigned char m_txWait;
	unsigned char m_status;
};

#endif

#endif
