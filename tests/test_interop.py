# /// script
# requires-python = ">=3.12"
# dependencies = ["pymodbus==3.16.3", "pyserial==3.5"]
# ///
"""Exchanges random requests between pl-modbus and pymodbus.

    test_interop.py <peer> server|client rtu|ascii|tcp

The role is that of pl-modbus, see peer.c. A model of the tables predicts every result, including
exceptions. The sequence is the same in every run.
"""

import asyncio
import os
import random
import socket
import sys
import tty
from dataclasses import dataclass, field

from pymodbus import FramerType, ModbusDeviceIdentification
from pymodbus.client import AsyncModbusSerialClient, AsyncModbusTcpClient
from pymodbus.server import ModbusSerialServer, ModbusTcpServer
from pymodbus.simulator import DataType, SimData, SimDevice

UNIT = 17
BROADCAST = 0
REGISTERS = 1000
BITS = 2000
BAUD = 115200
REQUESTS = 800
FRAMERS = {"rtu": FramerType.RTU, "ascii": FramerType.ASCII, "tcp": FramerType.SOCKET}

ILLEGAL_FUNCTION = 1
ILLEGAL_DATA_ADDRESS = 2

# The same as in peer.c
OBJECTS = {0: "Vendor", 1: "Product", 2: "1.0", 5: 200 * "x", 128: "Private"}

# Largest number of elements for each function code. Codes 5, 6 and 22 write one element. Code 23
# writes up to 121 registers and reads up to 125.
LIMITS = {1: 2000, 2: 2000, 3: 125, 4: 125, 5: 1, 6: 1, 15: 1968, 16: 123, 22: 1, 23: 125}
OTHER_CODES = (8, 43)  # without a table
BIT_CODES = (1, 2, 5, 15)
READ_CODES = (1, 2, 3, 4)


@dataclass
class Request:
    code: int
    unit: int
    address: int
    count: int
    values: list[int] = field(default_factory=list)  # for code 22, the two masks
    write_address: int = 0  # for code 23


@dataclass(frozen=True)
class Failure:
    """An exception response."""

    code: int


class Model:
    """Contents of the server. The initial ones are the same as in peer.c."""

    def __init__(self):
        self.coils = [0] * BITS
        self.discrete_inputs = [int(i % 3 == 0) for i in range(BITS)]
        self.holding_registers = [0] * REGISTERS
        self.input_registers = [i * 257 % 65536 for i in range(REGISTERS)]

    def execute(self, r):
        """Returns the values read, or a failure."""
        if r.code == 8:
            return r.values
        if r.code == 43:
            return list(OBJECTS[r.address].encode())
        table = {
            1: self.coils,
            2: self.discrete_inputs,
            4: self.input_registers,
            5: self.coils,
            15: self.coils,
        }.get(r.code, self.holding_registers)
        values = []
        written_end = r.write_address + len(r.values) if r.code == 23 else 0
        if max(r.address + r.count, written_end) > len(table):
            # The client does not receive a response to a broadcast.
            return [] if r.unit == BROADCAST else Failure(ILLEGAL_DATA_ADDRESS)
        if r.code in READ_CODES:
            values = table[r.address : r.address + r.count]
        elif r.code == 23:
            table[r.write_address : written_end] = r.values
            values = table[r.address : r.address + r.count]
        elif r.code == 22:
            and_mask, or_mask = r.values
            table[r.address] = (table[r.address] & and_mask) | (or_mask & ~and_mask)
        else:
            table[r.address : r.address + r.count] = r.values
        return values


def random_request(rng, serial):
    # Diagnostics are defined for a serial line only.
    code = rng.choice([c for c in (*LIMITS, *OTHER_CODES) if c != 8 or serial])
    if code == 8:
        return Request(code, UNIT, 0, 1, [rng.randint(0, 65535)])
    if code == 43:
        return Request(code, UNIT, rng.choice(list(OBJECTS)), 245)
    limit = LIMITS[code]
    # The largest number is frequent, because it leads to the longest frames.
    count = limit if rng.random() < 0.1 else rng.randint(1, limit)
    size = BITS if code in BIT_CODES else REGISTERS
    beyond = rng.random() < 0.05
    # The server of pymodbus writes before it checks the registers to be read, which is not modelled.
    read_beyond = beyond and code != 23
    address = rng.randint(size - count + 1, size) if read_beyond else rng.randint(0, size - count)
    can_broadcast = serial and code not in READ_CODES and code != 23
    unit = BROADCAST if can_broadcast and rng.random() < 0.05 else UNIT
    values = []
    if code not in READ_CODES:
        number = {22: 2, 23: min(count, 121)}.get(code, count)
        values = [rng.randint(0, 1 if code in BIT_CODES else 65535) for _ in range(number)]
    write_address = 0
    if code == 23:
        last = REGISTERS - len(values)
        write_address = rng.randint(last + 1, REGISTERS) if beyond else rng.randint(0, last)
    return Request(code, unit, address, count, values, write_address)


class PymodbusClient:
    def __init__(self, client):
        self.client = client

    async def execute(self, r):
        c = self.client
        unit = {"device_id": r.unit}
        written = unit | {"no_response_expected": r.unit == BROADCAST}
        match r.code:
            case 1:
                response = await c.read_coils(r.address, count=r.count, **unit)
            case 2:
                response = await c.read_discrete_inputs(r.address, count=r.count, **unit)
            case 3:
                response = await c.read_holding_registers(r.address, count=r.count, **unit)
            case 4:
                response = await c.read_input_registers(r.address, count=r.count, **unit)
            case 5:
                response = await c.write_coil(r.address, bool(r.values[0]), **written)
            case 6:
                response = await c.write_register(r.address, r.values[0], **written)
            case 15:
                response = await c.write_coils(r.address, [v != 0 for v in r.values], **written)
            case 16:
                response = await c.write_registers(r.address, r.values, **written)
            case 22:
                response = await c.mask_write_register(
                    address=r.address, and_mask=r.values[0], or_mask=r.values[1], **written
                )
            case 23:
                response = await c.readwrite_registers(
                    read_address=r.address,
                    read_count=r.count,
                    write_address=r.write_address,
                    values=r.values,
                    **unit,
                )
            case 8:
                response = await c.diag_query_data(r.values[0].to_bytes(2, "big"), **unit)
            case 43:
                category = 1 if r.address < 3 else 2 if r.address < 128 else 3
                response = await c.read_device_information(
                    read_code=category, object_id=r.address, **unit
                )
        if r.unit == BROADCAST:
            return []
        if response.isError():
            return Failure(response.exception_code)
        if r.code in (1, 2):
            return [int(bit) for bit in response.bits[: r.count]]
        if r.code == 8:
            return [int.from_bytes(response.message, "big")]
        if r.code == 43:
            return list(response.information[r.address])
        return response.registers if r.code in (3, 4, 23) else []


class PeerClient:
    def __init__(self, process):
        self.process = process

    async def execute(self, r):
        values = r.values
        if r.code in (*READ_CODES, 43):
            values = [r.count]
        elif r.code == 23:
            values = [r.count, r.write_address, *r.values]
        line = " ".join(map(str, [r.code, r.unit, r.address, *values]))
        self.process.stdin.write(line.encode() + b"\n")
        status, *numbers = (await self.process.stdout.readline()).split()
        if status == b"exception":
            return Failure(int(numbers[0]))
        return [int(n) for n in numbers] if status == b"ok" else (status, numbers)


async def start_peer(path, role, kind, fd):
    pipe = asyncio.subprocess.PIPE
    os.set_inheritable(fd, True)
    return await asyncio.create_subprocess_exec(
        path, role, kind, str(fd), stdin=pipe, stdout=pipe, pass_fds=[fd], limit=1 << 20
    )


def open_line():
    """Returns a descriptor for the peer and the path of the port for pymodbus."""
    line, port = os.openpty()  # port remains open, otherwise the line reports an error
    tty.setraw(port)
    return line, os.ttyname(port)


async def connect_client(path, kind):
    """pl-modbus is the server."""
    if kind == "tcp":
        with socket.create_server(("127.0.0.1", 0)) as listener:
            port = listener.getsockname()[1]
            client = AsyncModbusTcpClient("127.0.0.1", port=port, timeout=2, retries=0)
            assert await client.connect()
            connection, _ = listener.accept()
        connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        peer = await start_peer(path, "server", kind, connection.detach())
    else:
        line, port = open_line()
        peer = await start_peer(path, "server", kind, line)
        client = AsyncModbusSerialClient(
            port, framer=FRAMERS[kind], baudrate=BAUD, timeout=2, retries=0
        )
        assert await client.connect()
    return peer, PymodbusClient(client)


async def connect_server(path, kind, model):
    """pl-modbus is the client."""
    device = SimDevice(
        UNIT,
        (
            [SimData(0, values=[v != 0 for v in model.coils], datatype=DataType.BITS)],
            [SimData(0, values=[v != 0 for v in model.discrete_inputs], datatype=DataType.BITS)],
            [SimData(0, values=model.holding_registers, datatype=DataType.REGISTERS)],
            [SimData(0, values=model.input_registers, datatype=DataType.REGISTERS)],
        ),
    )
    identity = ModbusDeviceIdentification(info=OBJECTS)
    if kind == "tcp":
        server = ModbusTcpServer(device, identity=identity, address=("127.0.0.1", 0))
        await server.serve_forever(background=True)
        port = server.transport.sockets[0].getsockname()[1]
        connection = socket.create_connection(("127.0.0.1", port))
        connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        peer = await start_peer(path, "client", kind, connection.detach())
    else:
        line, port = open_line()
        server = ModbusSerialServer(
            device,
            framer=FRAMERS[kind],
            identity=identity,
            port=port,
            baudrate=BAUD,
            broadcast_enable=True,
        )
        await server.serve_forever(background=True)
        peer = await start_peer(path, "client", kind, line)
    return peer, PeerClient(peer)


async def main(path, role, kind):
    model = Model()
    if role == "server":
        peer, client = await connect_client(path, kind)
    else:
        peer, client = await connect_server(path, kind, model)
    rng = random.Random(1)
    counts = {}
    for i in range(REQUESTS):
        request = random_request(rng, serial=kind != "tcp")
        expected = model.execute(request)
        result = await client.execute(request)
        if result != expected:
            sys.exit(f"request {i}: {request}\nexpected {expected}\nreceived {result}")
        name = "broadcast" if request.unit == BROADCAST else type(expected).__name__
        counts[name] = counts.get(name, 0) + 1
    if role == "server":
        # Function code 7 is not supported.
        response = await client.client.read_exception_status(device_id=UNIT)
        assert response.exception_code == ILLEGAL_FUNCTION
    peer.kill()
    print(counts)
    sys.stdout.flush()
    os._exit(0)  # without the messages of pymodbus about the closed connection


asyncio.run(main(*sys.argv[1:]))
