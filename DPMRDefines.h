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

#if !defined(DPMRDEFINES_H)
#define  DPMRDEFINES_H

const unsigned int DPMR_HEADER_FRAME_LENGTH_BITS  = 312U;
const unsigned int DPMR_HEADER_FRAME_LENGTH_BYTES = DPMR_HEADER_FRAME_LENGTH_BITS / 8U;

const unsigned int DPMR_DATA_FRAME_LENGTH_BITS  = 384U;
const unsigned int DPMR_DATA_FRAME_LENGTH_BYTES = DPMR_DATA_FRAME_LENGTH_BITS / 8U;

const unsigned int DPMR_END_FRAME_LENGTH_BITS  = 96U;
const unsigned int DPMR_END_FRAME_LENGTH_BYTES = DPMR_END_FRAME_LENGTH_BITS / 8U;

const unsigned char DPMR_FS1_BYTES[]      = {0x57U, 0xFFU, 0x5FU, 0x75U, 0xD5U, 0x77U};
const unsigned int  DPMR_FS1_BYTES_LENGTH = 6U;

const unsigned char DPMR_FS2_BYTES[]      = {0x5FU, 0xF7U, 0x7DU};
const unsigned int  DPMR_FS2_BYTES_LENGTH = 3U;

const unsigned char DPMR_FS3_BYTES[]      = {0x7DU, 0xDFU, 0xF5U};
const unsigned int  DPMR_FS3_BYTES_LENGTH = 3U;

const unsigned int DPMR_MI0_OFFSET_BITS = 48U;
const unsigned int DPMR_CC_OFFSET_BITS  = 168U;
const unsigned int DPMR_MI1_OFFSET_BITS = 192U;
const unsigned int DPMR_CCH_OFFSET_BITS = 24U;
const unsigned int DPMR_END_OFFSET_BITS = 24U;

const unsigned int DPMR_TCH_OFFSET_BYTES = 12U;
const unsigned int DPMR_TCH_LENGTH_BYTES = 9U;
const unsigned int DPMR_TCH_COUNT        = 4U;

const unsigned int DPMR_CC_COUNT = 64U;

const unsigned char DPMR_SILENCE_TCH[] = {0xB9U, 0xE8U, 0x81U, 0x52U, 0x61U, 0x73U, 0x00U, 0x2AU, 0x6BU};

const unsigned int DPMR_FEC_BITS = 188U;

const unsigned char DPMR_MT_COMMS_START = 0x00U;
const unsigned char DPMR_MT_CONNECT_REQ = 0x01U;
const unsigned char DPMR_MT_DISCONNECT  = 0x02U;
const unsigned char DPMR_MT_ACK         = 0x03U;

const unsigned char DPMR_M_VOICE     = 0x00U;
const unsigned char DPMR_M_VOICE_SLD = 0x01U;

const unsigned char DPMR_F_ALL      = 0x00U;
const unsigned char DPMR_F_PEER     = 0x01U;
const unsigned char DPMR_F_UPLINK   = 0x02U;
const unsigned char DPMR_F_DOWNLINK = 0x03U;

const unsigned char DPMR_MI_TYPE_POWERSAVE = 0x07U;

const unsigned int DPMR_ID_ALL_PREFIX = 0xF8339CU;
const unsigned int DPMR_ID_ALL        = 0xF833A6U;

#endif
