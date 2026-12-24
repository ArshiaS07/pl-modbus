# pl-modbus

Modbus server and client in C for microcontrollers and PCs.

- RTU and ASCII on a serial line, and TCP
- Function codes 01 to 06, 08, 0F, 10, 16, 17 and 2B/0E (hexadecimal), others by
  a function of the application
- No input or output: the application transfers the bytes from and to a serial
  port or a socket
- No blocking calls, one buffer for one frame
- C11 without dynamic memory allocation, headers compatible with C++20

Tested against pymodbus (RTU, ASCII, TCP), libmodbus and mbpoll (RTU, TCP), and
as server and client on an STM32F407 with `pl-serial`, on a serial line without
RS-485 transceivers: RTU from 9600 to 921600 baud, ASCII at 19200 and 115200
baud.

Add the repository as a submodule and link the library:

```cmake
add_subdirectory(external/pl-modbus)
target_link_libraries(app PRIVATE pl::modbus)
```

## Calls

Server and client are used in the same way:

| Call | Purpose |
|---|---|
| `init(x, config)` | set the frame format, the buffer and the times |
| `reserve(x, &dst)`, `commit(x, len)` | store received bytes |
| `poll(x, now_us)` | process received frames and expired times |
| `peek(x, &src)`, `consume(x, len)` | transmit bytes |
| `fault(x)`, `reset(x)` | broken TCP connection, new connection |
| `stats(x, &stats)` | counters |

`reserve`, `commit`, `peek` and `consume` have the parameters and the meaning
that they have in `pl_ringbuf`. Only `poll` requires the time.

The transfer is therefore the same for both, here with `pl-serial`:

```c
do {
    len = pl_modbus_server_reserve(&server, &dst);
    len = pl_serial_read(&port, dst, len);
    pl_modbus_server_commit(&server, len);
} while (len != 0u);

pl_modbus_server_poll(&server, now_us());

len = pl_modbus_server_peek(&server, &src);
pl_modbus_server_consume(&server, pl_serial_write(&port, src, len));
```

## Data

The server calls one function per table and direction, and the client has
functions with the same names and parameters:

```c
/* server: provides the registers */
pl_modbus_exception_t read_holding_registers(
    void *ctx, uint8_t unit_id, uint16_t address, uint16_t count,
    uint16_t *values);

/* client: requests the registers */
bool pl_modbus_client_read_holding_registers(
    pl_modbus_client_t *client, uint8_t unit_id, uint16_t address,
    uint16_t count, uint16_t *values);
```

| Table | Read | Write |
|---|---|---|
| Coils | `read_coils` (01) | `write_multiple_coils` (0F, server also 05) |
| Discrete inputs | `read_discrete_inputs` (02) | |
| Holding registers | `read_holding_registers` (03) | `write_multiple_registers` (10, server also 06 and 16) |
| Input registers | `read_input_registers` (04) | |

The client also has `write_single_coil` (05), `write_single_register` (06) and
`mask_write_register` (16). `read_write_multiple_registers` (17) exists on both
sides.

Function codes without a table:

| Function code | Server | Client |
|---|---|---|
| 08, Diagnostics, serial line only | answered from `stats` | `diagnostics` |
| 2B/0E, Read Device Identification | `objects` in the configuration | `read_device_identification` |
| others | `custom_function` | `custom_function` |

A client can set the counters of `stats` to 0 with function code 08.

`pl_modbus_client_poll()` returns the status of a request once:

| Status | Meaning |
|---|---|
| `PL_MODBUS_PENDING` | no request completed |
| `PL_MODBUS_OK` | completed, data to be read is in the array |
| `PL_MODBUS_ERR_EXCEPTION` | the server returned an exception code |
| `PL_MODBUS_ERR_TIMEOUT` | no response |
| `PL_MODBUS_ERR_RESPONSE` | the response does not match the request |
| `PL_MODBUS_ERR_FAULT` | the connection has to be closed |

## Behaviour

- One buffer per server or client, which holds one frame. It is an array of
  `uint16_t`: the registers of a request or response are accessed in place.
- RTU: the end of a frame is determined from its content and CRC. The
  application may read the bytes late, for example from the receive buffer of a
  serial port. A silence only ends damaged frames, frames with an unknown
  function code, and those of function code 08 with more than 2 bytes of data.
  The pause of 1.5 characters within a frame is not checked.
- RTU on a PC: a USB adapter may deliver a frame with pauses of several 100 ms.
  `byte_timeout_us` has to be longer, otherwise the frame is discarded.
- RTU: after a damaged frame, everything up to the next silence is discarded.
- A server ignores requests to other servers and their responses.
- On RS-485, the receiver has to be disabled during transmission. The client
  would take its own request for the response to a write request with function
  code 05, 06 or 16.
- RTU and ASCII have no transaction identifier. A late response is accepted if
  it has the unit, function code and size of the response to the next request.
  The response time has to be longer than the longest delay of a server.
- Discarded frames are counted, see `stats`.

The design is described in [docs/design.md](docs/design.md), the implemented
parts of the specifications and the deviations in
[docs/conformance.md](docs/conformance.md).

## Building and testing

Requirements: CMake 3.25, Ninja and the toolchain of the selected preset.
Dependencies are included as submodules; clone with `--recurse-submodules`.

| Preset | Toolchain | Action |
|---|---|---|
| `host` | GCC, AddressSanitizer, UBSan | Build and test |
| `host-clang` | Clang, AddressSanitizer, UBSan | Build and test |
| `host-tsan` | GCC, ThreadSanitizer | Build and test |
| `tidy` | clang-tidy | Static analysis |
| `interop` | GCC, uv | As `host`, and tests against pymodbus |
| `cortex-m4` | arm-none-eabi-gcc, STM32F4 | Build |
| `stm32f407` | arm-none-eabi-gcc, probe-rs | Test on an STM32F407 board |
| `avr` | avr-gcc, ATmega128A | Build |
| `avr-sim` | avr-gcc, simavr (ATmega1284P) | Test in simulation |

```sh
cmake --workflow --preset host
```

Formatting and file checks are configured for
[pre-commit](https://pre-commit.com).

## License

MIT, see `LICENSE`.
