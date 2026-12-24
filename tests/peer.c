/**
 * @file
 * @brief Server or client for test_interop.py.
 *
 *   peer server|client rtu|ascii|tcp <fd>
 *
 * <fd> is an open pseudo-terminal or a connected socket. The tables of the server have 1000
 * registers and 2000 bits. The client executes the requests read from stdin, one per line, and
 * writes the result of each to stdout. All numbers are decimal:
 *
 *   <function code> <unit> <address> <count>             codes 1 to 4
 *   <function code> <unit> <address> <value>...          codes 5, 6, 15 and 16
 *   8 <unit> <sub-function> <data>
 *   22 <unit> <address> <and mask> <or mask>
 *   23 <unit> <address> <count> <address> <value>...     read, then written registers
 *   43 <unit> <object> <size>                            at most size - 1 characters
 *
 *   ok <value>... | exception <code> | error <status>
 *
 * The values of code 43 are the codes of the characters.
 */
#include "pl_modbus_client.h"
#include "pl_modbus_server.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

enum { UNIT = 17, REGISTERS = 1000, BITS = 2000, BAUD = 115200, VALUES_MAX = 2000 };

static uint32_t now_us(void)
{
    struct timespec t;

    (void)clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint32_t)((uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u);
}

/** Ends the program, with an error message unless the other side has closed the connection. */
static void end(const char *message)
{
    if (message != NULL) {
        perror(message);
    }
    _Exit(message != NULL ? EXIT_FAILURE : EXIT_SUCCESS);
}

/** Returns the number of bytes read, 0 if none are available. */
static size_t receive(int fd, uint8_t *dst, size_t len)
{
    if (len == 0u) {
        return 0u;
    }
    const ssize_t n = read(fd, dst, len);

    if (n == 0 || (n < 0 && errno != EAGAIN)) {
        end(n == 0 ? NULL : "read");
    }
    return n > 0 ? (size_t)n : 0u;
}

static size_t transmit(int fd, const uint8_t *src, size_t len)
{
    const ssize_t n = len == 0u ? 0 : write(fd, src, len);

    if (n < 0 && errno != EAGAIN) {
        end("write");
    }
    return n > 0 ? (size_t)n : 0u;
}

/** Waits for received bytes, but not longer than the resolution of the times that is needed. */
static void wait_for_input(int fd)
{
    struct pollfd p = {.fd = fd, .events = POLLIN};

    (void)poll(&p, 1u, 1);
}

/* Server */

static uint8_t  coils[BITS / 8];
static uint8_t  discrete_inputs[BITS / 8];
static uint16_t holding_registers[REGISTERS];
static uint16_t input_registers[REGISTERS];

static pl_modbus_exception_t read_bits(const uint8_t *table, uint16_t address, uint16_t count,
                                       uint8_t *bits)
{
    if ((uint32_t)address + count > BITS) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS;
    }
    for (size_t i = 0; i < count; ++i) {
        pl_modbus_bit_set(bits, i, pl_modbus_bit_get(table, address + i));
    }
    return PL_MODBUS_EXCEPTION_NONE;
}

static pl_modbus_exception_t read_registers(const uint16_t *table, uint16_t address, uint16_t count,
                                            uint16_t *values)
{
    if ((uint32_t)address + count > REGISTERS) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS;
    }
    memcpy(values, &table[address], count * sizeof *values);
    return PL_MODBUS_EXCEPTION_NONE;
}

static pl_modbus_exception_t read_coils(void *ctx, uint8_t unit_id, uint16_t address,
                                        uint16_t count, uint8_t *bits)
{
    (void)ctx;
    (void)unit_id;
    return read_bits(coils, address, count, bits);
}

static pl_modbus_exception_t read_discrete_inputs(void *ctx, uint8_t unit_id, uint16_t address,
                                                  uint16_t count, uint8_t *bits)
{
    (void)ctx;
    (void)unit_id;
    return read_bits(discrete_inputs, address, count, bits);
}

static pl_modbus_exception_t read_holding_registers(void *ctx, uint8_t unit_id, uint16_t address,
                                                    uint16_t count, uint16_t *values)
{
    (void)ctx;
    (void)unit_id;
    return read_registers(holding_registers, address, count, values);
}

static pl_modbus_exception_t read_input_registers(void *ctx, uint8_t unit_id, uint16_t address,
                                                  uint16_t count, uint16_t *values)
{
    (void)ctx;
    (void)unit_id;
    return read_registers(input_registers, address, count, values);
}

static pl_modbus_exception_t write_multiple_coils(void *ctx, uint8_t unit_id, uint16_t address,
                                                  uint16_t count, const uint8_t *bits)
{
    (void)ctx;
    (void)unit_id;
    if ((uint32_t)address + count > BITS) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS;
    }
    for (size_t i = 0; i < count; ++i) {
        pl_modbus_bit_set(coils, address + i, pl_modbus_bit_get(bits, i));
    }
    return PL_MODBUS_EXCEPTION_NONE;
}

static pl_modbus_exception_t write_multiple_registers(void *ctx, uint8_t unit_id, uint16_t address,
                                                      uint16_t count, const uint16_t *values)
{
    (void)ctx;
    (void)unit_id;
    if ((uint32_t)address + count > REGISTERS) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS;
    }
    memcpy(&holding_registers[address], values, count * sizeof *values);
    return PL_MODBUS_EXCEPTION_NONE;
}

static pl_modbus_exception_t read_write_multiple_registers(void *ctx, uint8_t unit_id,
                                                           uint16_t read_address,
                                                           uint16_t read_count,
                                                           uint16_t write_address,
                                                           uint16_t write_count, uint16_t *values)
{
    if ((uint32_t)read_address + read_count > REGISTERS ||
        write_multiple_registers(ctx, unit_id, write_address, write_count, values) !=
            PL_MODBUS_EXCEPTION_NONE) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS;
    }
    return read_registers(holding_registers, read_address, read_count, values);
}

static const pl_modbus_server_ops_t ops = {
    .read_coils = read_coils,
    .read_discrete_inputs = read_discrete_inputs,
    .read_holding_registers = read_holding_registers,
    .read_input_registers = read_input_registers,
    .write_multiple_coils = write_multiple_coils,
    .write_multiple_registers = write_multiple_registers,
    .read_write_multiple_registers = read_write_multiple_registers,
};

static char                     long_text[201];
static const pl_modbus_object_t objects[] = {
    {0x00, "Vendor"}, {0x01, "Product"}, {0x02, "1.0"}, {0x05, long_text}, {0x80, "Private"},
};

static void run_server(pl_modbus_server_config_t config, int fd)
{
    pl_modbus_server_t server;
    uint8_t           *dst;
    const uint8_t     *src;
    size_t             len;

    /* The same contents as in test_interop.py. */
    for (size_t i = 0; i < BITS; ++i) {
        pl_modbus_bit_set(discrete_inputs, i, i % 3u == 0u);
    }
    for (size_t i = 0; i < REGISTERS; ++i) {
        input_registers[i] = (uint16_t)(i * 257u);
    }
    memset(long_text, 'x', sizeof long_text - 1u);
    config.objects = objects;
    config.object_count = sizeof objects / sizeof objects[0];
    config.unit_id = UNIT;
    config.ops = &ops;
    pl_modbus_server_init(&server, &config);
    while (!pl_modbus_server_fault(&server)) {
        wait_for_input(fd);
        do {
            len = pl_modbus_server_reserve(&server, &dst);
            len = receive(fd, dst, len);
            pl_modbus_server_commit(&server, len);
        } while (len != 0u);
        pl_modbus_server_poll(&server, now_us());
        len = pl_modbus_server_peek(&server, &src);
        pl_modbus_server_consume(&server, transmit(fd, src, len));
    }
    (void)fputs("server: fault\n", stderr);
    _Exit(EXIT_FAILURE);
}

/* Client */

static char text[PL_MODBUS_OBJECT_LENGTH_MAX + 1u];

/** Starts the request of a line. Returns the number of bits or registers to be read. */
static size_t start(pl_modbus_client_t *client, const char *line, uint8_t *bits, uint16_t *values)
{
    unsigned long n[3 + VALUES_MAX] = {0};
    size_t        len = 0;
    char         *rest = NULL;
    bool          started = false;

    for (; len < sizeof n / sizeof n[0]; ++len) {
        n[len] = strtoul(line, &rest, 10);
        if (rest == line) {
            break;
        }
        line = rest;
    }

    const uint8_t   unit = (uint8_t)n[1];
    const uint16_t  address = (uint16_t)n[2];
    const uint16_t  first = (uint16_t)n[3];
    const uint16_t  count = (uint16_t)(len - 3u);
    static uint8_t  written_bits[VALUES_MAX / 8];
    static uint16_t written[VALUES_MAX];

    for (size_t i = 0; i < count; ++i) {
        pl_modbus_bit_set(written_bits, i, n[3u + i] != 0u);
        written[i] = (uint16_t)n[3u + i];
    }
    switch (n[0]) {
    case 1:
        started = pl_modbus_client_read_coils(client, unit, address, first, bits);
        break;
    case 2:
        started = pl_modbus_client_read_discrete_inputs(client, unit, address, first, bits);
        break;
    case 3:
        started = pl_modbus_client_read_holding_registers(client, unit, address, first, values);
        break;
    case 4:
        started = pl_modbus_client_read_input_registers(client, unit, address, first, values);
        break;
    case 5:
        started = pl_modbus_client_write_single_coil(client, unit, address, first != 0u);
        break;
    case 6:
        started = pl_modbus_client_write_single_register(client, unit, address, first);
        break;
    case 8:
        started = pl_modbus_client_diagnostics(client, unit, address, first, values);
        break;
    case 15:
        started = pl_modbus_client_write_multiple_coils(client, unit, address, count, written_bits);
        break;
    case 16:
        started = pl_modbus_client_write_multiple_registers(client, unit, address, count, written);
        break;
    case 22:
        started = pl_modbus_client_mask_write_register(client, unit, address, first, written[1]);
        break;
    case 23:
        started = pl_modbus_client_read_write_multiple_registers(
            client, unit, address, first, values, written[1], (uint16_t)(count - 2u), &written[2]);
        break;
    case 43:
        started = pl_modbus_client_read_device_identification(client, unit, (uint8_t)address, text,
                                                              first);
        break;
    default:
        break;
    }
    if (!started) {
        (void)fprintf(stderr, "client: request %lu not started\n", n[0]);
        _Exit(EXIT_FAILURE);
    }
    if (n[0] == 8u) {
        return 1u;
    }
    return n[0] <= 4u || n[0] == 23u ? first : 0u;
}

static void run_client(pl_modbus_client_config_t config, int fd)
{
    static char        line[8 * VALUES_MAX];
    uint8_t            bits[VALUES_MAX / 8] = {0};
    uint16_t           values[PL_MODBUS_READ_REGISTERS_MAX] = {0};
    pl_modbus_client_t client;

    config.response_timeout_us = 2000000u;
    config.turnaround_delay_us = 20000u;
    pl_modbus_client_init(&client, &config);
    while (fgets(line, sizeof line, stdin) != NULL) {
        const size_t       count = start(&client, line, bits, values);
        const bool         is_bits = line[1] == ' ' && line[0] <= '2';
        pl_modbus_status_t status;

        for (;;) {
            uint8_t       *dst;
            const uint8_t *src;
            size_t         len;

            do {
                len = pl_modbus_client_reserve(&client, &dst);
                len = receive(fd, dst, len);
                pl_modbus_client_commit(&client, len);
            } while (len != 0u);
            status = pl_modbus_client_poll(&client, now_us());
            if (status != PL_MODBUS_PENDING) {
                break;
            }
            len = pl_modbus_client_peek(&client, &src);
            pl_modbus_client_consume(&client, transmit(fd, src, len));
            wait_for_input(fd);
        }
        if (status == PL_MODBUS_OK) {
            (void)printf("ok");
            for (size_t i = 0; i < count; ++i) {
                (void)printf(" %u", is_bits ? (unsigned)pl_modbus_bit_get(bits, i) : values[i]);
            }
            for (size_t i = 0; strncmp(line, "43 ", 3) == 0 && text[i] != '\0'; ++i) {
                (void)printf(" %u", (unsigned)(uint8_t)text[i]);
            }
            (void)printf("\n");
        } else if (status == PL_MODBUS_ERR_EXCEPTION) {
            (void)printf("exception %d\n", (int)pl_modbus_client_exception(&client));
        } else {
            (void)printf("error %d\n", (int)status);
        }
        (void)fflush(stdout);
    }
}

int main(int argc, char **argv)
{
    static uint16_t buffer[PL_MODBUS_ASCII_BUFFER_WORDS]; /* the largest one */

    if (argc != 4) {
        (void)fputs("usage: peer server|client rtu|ascii|tcp <fd>\n", stderr);
        return 2;
    }
    const bool                 rtu = strcmp(argv[2], "rtu") == 0;
    const pl_modbus_framing_t *framing = rtu                             ? &pl_modbus_rtu
                                         : strcmp(argv[2], "ascii") == 0 ? &pl_modbus_ascii
                                                                         : &pl_modbus_tcp;
    const uint32_t             delay_us = rtu ? pl_modbus_rtu_interframe_delay_us(BAUD) : 0u;
    const uint32_t             byte_timeout_us = 500000u;
    const int                  fd = (int)strtol(argv[3], NULL, 10);

    if (fcntl(fd, F_SETFL, O_NONBLOCK) != 0) {
        end("fcntl");
    }
    if (strcmp(argv[1], "server") == 0) {
        run_server((pl_modbus_server_config_t){.framing = framing,
                                               .buffer = buffer,
                                               .buffer_size = sizeof buffer,
                                               .byte_timeout_us = byte_timeout_us,
                                               .interframe_delay_us = delay_us},
                   fd);
    } else {
        run_client((pl_modbus_client_config_t){.framing = framing,
                                               .buffer = buffer,
                                               .buffer_size = sizeof buffer,
                                               .byte_timeout_us = byte_timeout_us,
                                               .interframe_delay_us = delay_us},
                   fd);
    }
    return EXIT_SUCCESS;
}
