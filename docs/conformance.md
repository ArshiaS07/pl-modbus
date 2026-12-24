# Conformance

Implemented parts of the Modbus specifications, and deviations from them.

- AP: Modbus Application Protocol Specification V1.1b3
- SL: Modbus over Serial Line Specification and Implementation Guide V1.02
- TCP: Modbus Messaging on TCP/IP Implementation Guide V1.0b

No certification or test by the Modbus Organization has been performed.

## Function codes

Hexadecimal, sections of AP:

| Code | Name | Section | Server | Client |
|---|---|---|---|---|
| 01 | Read Coils | 6.1 | yes | yes |
| 02 | Read Discrete Inputs | 6.2 | yes | yes |
| 03 | Read Holding Registers | 6.3 | yes | yes |
| 04 | Read Input Registers | 6.4 | yes | yes |
| 05 | Write Single Coil | 6.5 | yes | yes |
| 06 | Write Single Register | 6.6 | yes | yes |
| 07 | Read Exception Status | 6.7 | no | no |
| 08 | Diagnostics | 6.8 | no | no |
| 0B | Get Comm Event Counter | 6.9 | no | no |
| 0C | Get Comm Event Log | 6.10 | no | no |
| 0F | Write Multiple Coils | 6.11 | yes | yes |
| 10 | Write Multiple Registers | 6.12 | yes | yes |
| 11 | Report Server ID | 6.13 | no | no |
| 14, 15 | Read, Write File Record | 6.14, 6.15 | no | no |
| 16 | Mask Write Register | 6.16 | yes | yes |
| 17 | Read/Write Multiple Registers | 6.17 | no | no |
| 18 | Read FIFO Queue | 6.18 | no | no |
| 2B | Encapsulated Interface Transport | 6.19 to 6.21 | no | no |

A server answers all other function codes with exception 01. The exceptions 01,
02 and 03 are returned in the order of the state diagrams in AP 6. All exception
codes of AP 7 can be returned by the functions of the application.

## Serial line

| Requirement | Section | Status |
|---|---|---|
| Unit addresses 1 to 247, configurable | SL 2.2, 5 | yes |
| Broadcast, address 0: executed, no response | SL 2.1, 2.2 | yes |
| No response to a damaged frame | SL 2.4.2 | yes |
| One request at a time, response time, turnaround delay | SL 2.4.1 | yes, configurable |
| RTU frames of at most 256 bytes, CRC | SL 2.5.1 | yes |
| Silence of 3.5 characters before a transmission | SL 2.5.1.1 | yes, `interframe_delay_us` |
| ASCII frames of at most 513 characters, LRC | SL 2.5.2 | yes |
| 1 s between the characters of an ASCII frame | SL 2.5.2.1 | yes, `byte_timeout_us` |
| Diagnostic counters | SL 2.4.2, 6.1 | 0B to 0F as `stats`, not with function code 08 |
| Baud rate, parity, electrical interface | SL 2.5, 3, 5 | outside the library |

The application is responsible for the rest of an implementation class (SL 5):
9600 baud and even parity for the basic class, additionally 19200 baud,
configurable parity and ASCII for the regular class.

### Deviations

- **RTU, silence of 1.5 characters.** A frame with a pause of more than 1.5
  characters should be discarded (SL 2.5.1.1). The pause is not checked: it
  cannot be measured behind a receive buffer. The CRC detects missing
  characters.
- **RTU, end of a frame.** A frame with a known function code ends when it is
  complete, without a silence of 3.5 characters after it. See
  [design.md](design.md#end-of-an-rtu-frame).
- **RTU, start.** The initial silence of the state diagram (SL 2.5.1.1) is not
  required. A frame that is received completely after the initialization is
  accepted.
- **ASCII, delimiter.** The end of a frame is always CR LF. It cannot be
  changed, since this requires function code 08.
- **Counters.** Characters outside an ASCII frame are counted as an error.
  Frames that are lost because of an overrun of the receiver are counted as
  damaged; the counters 10 to 12 (hexadecimal) do not exist.

## TCP

| Requirement | Section | Status |
|---|---|---|
| Transaction identifier returned by the server | TCP 3.1.3 | yes |
| Transaction identifier checked by the client | TCP 4.4.1.3 | yes |
| Unit identifier returned by the server | TCP 4.4.2.5 | yes, any value is accepted |
| Number of client transactions | TCP 4.4.1.2 | 1 per client |
| Number of server transactions | TCP 4.4.2.1 | 1 per server |
| Port 502, connections, access control, `TCP_NODELAY` | TCP 4.2, 4.3 | outside the library |

If a client sends several requests without waiting, the server processes them
one after the other. They remain in the socket until then; exception 06 is not
returned.

### Deviations

- **Unit identifier of a response.** The client requires the unit identifier of
  the request. If a server is addressed directly, a client should ignore this
  field (TCP 4.4.1.3). The response of a server that returns another value leads
  to a timeout and is counted as `unexpected`.
- **Protocol identifier.** A frame with a protocol identifier other than 0
  should be discarded (TCP 4.4.2.2). Here it is a fault, and the connection has
  to be closed: such a header usually indicates that the start of the frame was
  lost.
- **Broadcast.** Unit identifier 0 is not a broadcast. It is accepted and
  answered like any other value (TCP 4.4.1.2).

Modbus/TCP Security is not implemented. The frames are the same; TLS can be used
between the library and the socket.

## Tests

| Reference | Extent |
|---|---|
| Examples in AP 6 and 7 | `vectors/exchanges.txt`, all implemented function codes in the three frame formats |
| Damaged, incomplete and adjacent frames | `vectors/streams.txt` |
| pymodbus 3.16.3 | `tests/`, 600 random requests as server and as client in each frame format |
