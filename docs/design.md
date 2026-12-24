# Design

Abbreviations: AP is the Modbus Application Protocol Specification V1.1b3, SL is
Modbus over Serial Line V1.02, TCP is the Modbus Messaging on TCP/IP
Implementation Guide V1.0b. Function codes are hexadecimal.

## Structure

```
application      data of the device, serial port or socket, time
    |  pl_modbus_server.h, pl_modbus_client.h
server, client   function codes, exceptions, response time
    |  unit identifier and protocol data unit
channel          one frame: receive, silence, transmit
    |
framing          RTU | ASCII | TCP: end of a frame, CRC, LRC, header
```

| Directory | Contents |
|---|---|
| `core/` | Library, target `pl::modbus` |
| `vectors/` | Frames and byte sequences as text, for tests in any language |
| `tests/` | Tests against pymodbus |

- The protocol data unit is the same in all frame formats (AP 4.1). Server and
  client do not depend on the format; it is a constant in the configuration. A
  format that is not used is not linked.
- The library performs no input or output and has no clock. The application
  transfers the bytes and passes the time. RTU through a TCP connection or TLS
  therefore requires no support by the library.
- No function waits.

## Execution contexts

There are no global variables. Instances are independent of each other: a device
may contain several servers and clients.

All functions of one instance are called from the same context, for example the
main loop or one thread. The functions of `pl_modbus_server_ops_t` are called
within `pl_modbus_server_poll()`. The library is not intended for interrupt
handlers: a driver with a receive buffer, such as `pl-serial`, separates them
from the main loop.

## Buffer

One frame is stored at a time, because Modbus on a serial line transmits
alternately (SL 2.4.1). The request is replaced by the response in the same
buffer.

The frame starts at the second byte of an array of `uint16_t`. In all requests
and responses with registers, the first register is then aligned:

| Frame format | Header before the registers of a read response | Position in the buffer |
|---|---|---|
| RTU, ASCII | unit, function code, byte count: 3 bytes | 4 |
| TCP | MBAP header, function code, byte count: 9 bytes | 10 |

The registers are converted to the byte order of the host in place and passed to
the application as an array. No second buffer is required.

A ring buffer is not suitable at this level: a frame that wraps around would
have to be copied for the CRC and for the access to the registers.

## Transfer of bytes

`reserve` returns at most the number of bytes that is missing in the current
frame. A following frame therefore remains in the receive buffer of the port or
socket until the current one is processed, and the application never has to
store a remainder. The price is several calls per frame: about 3 for RTU and
TCP. With ASCII it is one call per character, since only the last character
determines the end.

## End of an RTU frame

SL 2.5.1.1 separates frames by a silence of 3.5 characters. This silence can
only be measured directly at the receiver. Behind a receive buffer, in an
operating system or after a USB adapter, the time of a character is not known:
if the application reads later than the silence lasts, two frames are adjacent
in the buffer.

The library therefore uses the content first, and the silence only where the
content is not sufficient:

1. The size of a frame follows from its function code and byte count. The frame
   ends when this size is reached and the CRC is correct.
2. If the function code is unknown, the frame ends after `byte_timeout_us`
   without a received byte. The same applies to function code 08 with more than
   2 bytes of data, because its size is not contained in the frame.
3. If the CRC is wrong, everything up to the next silence is discarded. The
   library does not search for a frame within the received bytes: each position
   has a probability of 1 in 65536 for a CRC that matches by chance, and the
   result might be a write request.
4. The silence is counted from the last call of `poll` that was preceded by
   received bytes. A late call can make a silence appear shorter, but not
   longer.

### Responses of other servers

A server on a shared line also receives the responses of the other servers. They
have the same function codes as the requests, but other sizes. After a request
to another server, the library expects a response of this server with the byte
count that belongs to the request.

Trying both sizes instead is not sufficient. The CRC has no final XOR: if the
last byte of a frame is 00, the frame without this byte has a valid CRC as well.
A response with 2 registers has 9 bytes and a request 8, so that 1 in 256 of
these responses would be taken for a request.

If the other server does not respond and the client repeats the request, the CRC
shows that the frame is not the expected response. For the function codes 07,
0B, 0C, 11 and 2B, the request is shorter than the response. A repeated request
then requires a silence after it.

### Measurement

Simulation of a line with 115200 baud: a client polls three servers in turn,
reading 1 to 60 registers. The table contains the share of the 6667 requests to
the server under test that were answered, depending on how often the application
reads the receive buffer:

| Interval of reading | End of a frame by silence only | This library |
|---|---|---|
| 0.2 ms | 88.0 % | 100 % |
| 1 ms | 21.5 % | 100 % |
| 2.5 ms | 3.1 % | 100 % |
| 10 ms | 0 % | 100 % |

A timer that is restarted by the receive interrupt measures the silence exactly
and has no such losses. It requires a receiver without a buffer.

## End of an ASCII frame

A frame starts with ':' and ends with CR LF. A ':' within a frame starts a new
one. Characters outside a frame are ignored as specified (SL 2.5.2.1), but
counted: they may be a frame whose ':' was damaged.

## End of a TCP frame

The size is part of the header. If the header is not valid, or if a frame
remains incomplete for `byte_timeout_us`, the start of the next frame is
unknown. The library reports a fault, and the application closes the connection.

## Times

| Setting | RTU | ASCII | TCP |
|---|---|---|---|
| `byte_timeout_us` on a microcontroller | 3.5 characters | 1 s | chosen by the application |
| `byte_timeout_us` on a PC | 500 ms | 1 s | chosen by the application |
| `interframe_delay_us` | 3.5 characters | 0 | 0 |

- `pl_modbus_rtu_interframe_delay_us()` returns the time for 3.5 characters.
  Above 19200 baud it is 1750 us (SL 2.5.1.1).
- A long `byte_timeout_us` does not delay complete frames. It only delays the
  reception after a damaged frame.
- The time is a counter in microseconds that may wrap around. The interval
  between two calls of `poll` must be shorter than 2^32 us, approx. 71 minutes.
- A response starts at the earliest `interframe_delay_us` after the last
  received byte, as seen by `poll`. The application calls `poll` more often than
  the shortest response time that the client expects.

## Access to data

- A function of the server receives the complete block. A value of 32 bits in
  two registers can therefore be read and written in one piece.
- A function either accesses the complete block or returns an exception and
  changes nothing. The library cannot verify this.
- Function code 16 calls the read function and then the write function. Both
  calls belong to the same `poll`. If an interrupt handler or another thread
  changes the register in between, its change is lost.
- Function code 17 has a function of its own, because both blocks have to be
  valid before anything is written. With the read and the write function, an
  invalid read address would be detected after the write access. The function
  uses one array for both directions: request and response together do not fit
  into the buffer.
- `custom_function` receives the data in the buffer and replaces it by the data
  of the response. It is called only for function codes and sub-functions that
  the library does not support. It therefore cannot change the meaning of the
  others.
- The library checks the count, the byte count and the end of the address space.
  Which addresses exist is known to the application only.

## Requests of the client

- One request is active at a time. Several requests at the same time on TCP
  require several clients, each with its own connection.
- Requests are not repeated automatically. After a timeout, the application does
  not know whether a write request was executed.
- A response is accepted if the function code and the unit identifier match the
  request, with TCP the transaction identifier instead of the unit identifier
  (TCP 4.4.1.3). Other responses are counted as `unexpected`, and the response
  time continues.
- The device identification is read one object at a time, so that one array for
  one string is sufficient. The request uses the stream access, which every
  server supports; the access to a single object is optional (AP 6.21).
- RTU and ASCII have no transaction identifier. If a response arrives after its
  timeout, during the next request, it is accepted if unit identifier, function
  code and size match. The data then belongs to the previous request. The
  response time has to be longer than the longest delay of a server.

## Errors and losses

No frame is discarded without being counted:

| Event | Server | Client |
|---|---|---|
| Damaged or incomplete frame, characters outside a frame | `bus_errors` | `bus_errors` |
| Bytes received before a response or request is transmitted (serial line) | `bus_errors` | `bus_errors` |
| Valid frame for another server | `bus_messages` | |
| Valid frame that does not belong to the active request | | `unexpected` |
| Response with a wrong size or content | | `PL_MODBUS_ERR_RESPONSE` |

Consecutive bytes without a silence count as one error. Characters that the
serial port has lost are counted by its driver; the frame is then damaged and
appears here as well.

A frame in progress is discarded without an error by `reset`.

## RS-485

- The driver of the transceiver is controlled by the application or by the
  serial port, see `pl-serial`.
- The receiver has to be disabled during the transmission. Otherwise, a client
  receives its own request. For the function codes 05, 06 and 16, the request is
  identical to the response, and the client would accept it.
- After power-up, a server waits for no silence. If it starts during a frame,
  the rest of this frame is a damaged frame, which is discarded and counted.

## Size

Compiled for size (`-Os`), all frame formats, server and client:

| | Cortex-M4 | ATmega128A |
|---|---|---|
| Code | 5.5 KB | 9.2 KB |
| Server without buffer | 76 bytes | 62 bytes |
| Client without buffer | 96 bytes | 84 bytes |

The buffer has 258 bytes for RTU, 262 for TCP and 514 for ASCII.
