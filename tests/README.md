# P25 packet reception and conventional registration

Run `make test-p25-pdu` from the host source directory with P25 enabled and the usual build dependencies installed. The test runs offline with no modem or broker. POSIX builds also open an ephemeral TCP listener on loopback to exercise session recovery and confirmed delivery. It verifies silent reception by default and checks the modem queue with registration replies enabled.

The test constructs selective retry responses in memory (TIA-102.BAAA-A §§ 6.4–6.5). It compares the coded retransmitted blocks against the originals, including their serial numbers and packet CRC, and checks the retry header separately. It exercises disjoint losses, delayed and duplicate responses, invalid block maps, bad CRC, channel occupancy, timeout and the retry limit. These cases do not modify the vector file.

For the reverse direction, the test damages selected inbound blocks, decodes the host's half-rate response and sends back only the requested serials. It checks refusal of stale and unrelated retries, the two-request limit, the original 12-second deadline and the final packet CRC. A 200-unit text spans four modem frames. The test removes blocks 7 and 28, then compares all 448 restored bytes before routing the text. A separate modem queue case covers the request and final ACK.

The single-PDU length sweep checks 1 through 200 UTF-16 units. Each RF burst is decoded again. The test checks the fill bits, last status symbol and terminator NID. Embedded probes reduce the number of leading TDUs to fit one short LDU. The external gateway retains both leading TDUs even when a five-block burst spans 225 bytes.

With SelfOnly enabled, a second station needs both WhiteList and FNEIds for registration replies. The modem queue test checks each filter independently and verifies that listen-only mode suppresses replies even when both allow the station.

Pool tests decode the actual ACCEPT, exercise malformed ranges, capacity, explicit IP conflicts, expiry and strict registration. The loopback test checks IP_POOL ordering, the RF alias flag, checksums of translated ARS and TMS datagrams and RESTORE after a new host snapshot. Legacy registration vectors must keep passing when the pool is omitted.

`P25PDUVectors.bin` contains 181 synthetic 216-byte modem frames without serial framing or RSSI. The test passes sync flags separately. Physical sync and NID are placeholders in the generated boundary cases. The control test sets the NID before injecting such a frame.

| Frames (1-based) | Input |
|---|---|
| 1–2 | Conventional CONNECT for LLID 0x010203, IPv4/UDP for port 4001 |
| 3–23 | Confirmed packets of 7, 8, 15, 16, 24 and 84 blocks with increasing byte values modulo 256 |
| 24–27 | Header declaring 85 blocks, invalid header CRC, invalid block CRC, invalid packet CRC |
| 28–29 | Eight-block packet split across two LDUs for the RF state machine |
| 30–32 | Unconfirmed data, a zero-block response and a block with the wrong serial number but a valid CRC-9 |
| 33–37 | Second station, ACKs from both stations, wrong N(S), negative response |
| 38–40 | Duplicate IP, DISCONNECT, inconsistent embedded radio ID |
| 41–43 | Independently encoded outbound ACK and ACCEPT, next inbound CONNECT with N(S) 6 |
| 44–48 | Standard MFID ACK, unconfirmed DISCONNECT, inconsistent ID, wrong opcode and outbound release |
| 49–50 | Outbound service availability on UDP 4007 and the subscriber's application ACK |
| 51–55 | Unexpected source and destination IPs, damaged UDP and IPv4 checksums, fragmented IPv4 |
| 56–59 | Omitted UDP checksum, unrelated data, ACK for inbound N(S) 2 and a six-block downlink |
| 60–64 | CONNECT and ACK for synthetic LLID 1000001, compact ARS request on UDP 4005, mismatched source IP and invalid UDP checksum |
| 65–67 | Synthetic 19-byte device registration, reference link ACK and ARS response |
| 68–70 | Wrong device ID, truncated length-prefixed field and identical source/destination |
| 71–74 | Zero-address CONNECT, explicit IP, conflicting allocation and incorrect server IP |
| 75–80 | TMS availability ACKs, outbound P25 TEST, RF ACK, wrong and matching application message IDs |
| 81–85 | Incoming Cyrillic text with CRLF, link ACK, application receipt, RF ACK and echo |
| 86–89 | Wrong TMS addressee, wrong IP destination, mismatched source and auto-generated address for local ID 2 |
| 90–94 | Second subscriber 1000002 accepting CAI, ARS and TMS |
| 95–100 | Two fragments with N(S) 7 and 0, wrong sequence, wrong fragment, wrong radio and broken UDP checksum |
| 101–103 | Self-address, unavailable recipient and inconsistent RF-IP destination |
| 104–109 | Both reference downlink PDUs, RF and application acknowledgements and a negative RF response |
| 110–114 | Single-PDU requests to server and peer IPs and a three-part uplink |
| 115–130 | Eight reference PDUs and their ACKs for a 200-unit text, including N(S) rollover |
| 131–134 | One 29-block uplink PDU spanning four modem frames with a 200-unit text for the second station |
| 135–142 | Four downlink fragments carrying 81 UTF-16 units and their ACKs for N(S) 2, 3, 4, 5 |
| 143–153 | Three synthetic ACKs to advance N(S), then the same text and four ACKs for N(S) 5, 6, 7, 0 |
| 154–159 | Single-PDU downlinks of 81 and 200 UTF-16 units across two and four modem frames |
| 160–163 | Two-frame uplink and the reference single-PDU echo, split across two writes to the actual RF queue |
| 164–175 | ACK for the 81-unit echo, 200-unit uplink, receipt ACK, four reference frames for the 200-unit echo and both return ACKs |
| 176–181 | Reference downlinks for the field sequence, 81 units followed by 200 units in one session |

With `FNETMSRoute=1`, both synthetic subscribers complete registration and service discovery. The 36-unit text is addressed to 1000002. Its outbound copy must identify 1000001 as sender and match two independent air frames. The suite also checks the disabled mode, duplicate fragments, timeout and queue occupancy. A missing intermediate ACK permits one bit-identical retry. An explicit NACK stops the transfer. The 200-unit bound is a local codec limit.

The local echo test checks the encoded RF bursts against independent fixtures, with a separate five-bit TMS message ID and three-bit radio sequence. It covers duplicate responses, invalid UTF-16, message size limits, queue cancellation and the default disabled mode.

With `FNEARS=1` the responder checks the device ID against the active CAI session. The test checks a 198-byte burst containing two independent PDUs and their terminators. It also checks duplicate requests, address ownership, response timeout and the delay before an optional TMS probe. The generated request uses a fictional five-byte user field. No captured subscriber data is included.

The test also perturbs each C4FM symbol of the CONNECT header and data block in isolation. It moves the received level by one step, leaving status symbols untouched. Each variant must pass all three CRC checks and yield the original radio ID.

For the ARS request the test flips the high bit of each of the 98 dibits in its first coded block, one at a time. Every accepted packet must match the original 47 bytes exactly. The test requires the bounded alternate-path decoder to recover at least one packet and retains the invalid CRC and invalid serial number fixtures.

The outbound reference frames use LLID 0x010204, MFID 0x90, ACK status 5 and ACCEPT sequence 0. The comparison covers every encoded bit after the NID, including fill. Status symbols, sync and the PDU and TDU NIDs are checked separately. Both stations use synthetic IDs. A matching inbound ACK is required before a peer has a registered IP.

The UDP cases use LLID 0x010203, RF addresses 10.1.2.3 and 10.0.0.2, and the standard MFID. They exercise an odd-length UDP payload, a delayed one-shot probe, separate radio and application acknowledgements, duplicate handling, and cancellation on mode changes. A single outbound PDU carries up to 64 bytes of UDP payload. All six confirmed blocks and the terminator fit into one 216-byte modem frame. By default longer TMS packets use 60-byte slices of the encoded IP datagram. With `FNETMSSinglePDU=1`, one PDU spans consecutive modem writes. The test joins these writes and verifies the encoded bits, status symbols and terminator.
