/**
 * @file  test_pl_modbus_loopback.c
 * @brief Client and server connected to each other, for all frame formats and function codes.
 */
#include "pl_check.h"
#include "test_support.h"

static uint16_t           client_buffer[PL_MODBUS_ASCII_BUFFER_WORDS];
static uint16_t           server_buffer[PL_MODBUS_ASCII_BUFFER_WORDS];
static pl_modbus_client_t client;
static pl_modbus_server_t server;
static tables_t           tables;
static uint32_t           now_us;
static size_t             step; /* largest number of bytes per transfer */

/* Transfers bytes until the request has a result. */
static pl_modbus_status_t run(void)
{
    pl_modbus_status_t result = PL_MODBUS_PENDING;

    for (unsigned i = 0; result == PL_MODBUS_PENDING && i < 5000u; ++i) {
        uint8_t bytes[600];
        size_t  len = drain_client(&client, bytes, step);

        PL_CHECK_EQ(feed_server(&server, bytes, len, step), len);
        pl_modbus_server_poll(&server, now_us);
        len = drain_server(&server, bytes, step);
        PL_CHECK_EQ(feed_client(&client, bytes, len, step), len);
        result = pl_modbus_client_poll(&client, now_us);
        now_us += 100u;
    }
    return result;
}

static void test_registers(uint8_t unit_id, uint16_t address, uint16_t count)
{
    uint16_t values[REGISTERS_SIZE] = {0};
    uint16_t read[REGISTERS_SIZE + 1u];

    for (uint16_t i = 0; i < count; ++i) {
        values[i] = (uint16_t)(0x1234u + 251u * i);
    }
    PL_CHECK(pl_modbus_client_write_multiple_registers(&client, unit_id, address, count, values));
    PL_CHECK_EQ(run(), PL_MODBUS_OK);
    PL_CHECK_MEM_EQ(tables.holding + address, values, 2u * (size_t)count);

    memset(read, 0xA5, sizeof read);
    PL_CHECK(pl_modbus_client_read_holding_registers(&client, unit_id, address, count, read));
    PL_CHECK_EQ(run(), PL_MODBUS_OK);
    PL_CHECK_MEM_EQ(read, values, 2u * (size_t)count);
    PL_CHECK_EQ(read[count], 0xA5A5u);

    memcpy(tables.input_registers + address, values, 2u * (size_t)count);
    memset(read, 0xA5, sizeof read);
    PL_CHECK(pl_modbus_client_read_input_registers(&client, unit_id, address, count, read));
    PL_CHECK_EQ(run(), PL_MODBUS_OK);
    PL_CHECK_MEM_EQ(read, values, 2u * (size_t)count);
}

static void test_bits(uint8_t unit_id, uint16_t address, uint16_t count)
{
    const size_t bytes = (count + 7u) / 8u;
    uint8_t      bits[BITS_SIZE / 8u];
    uint8_t      read[BITS_SIZE / 8u + 1u];

    memset(tables.coils, 0, sizeof tables.coils);
    memset(bits, 0xFF, sizeof bits);
    PL_CHECK(pl_modbus_client_write_multiple_coils(&client, unit_id, address, count, bits));
    PL_CHECK_EQ(run(), PL_MODBUS_OK);
    for (size_t i = 0; i < BITS_SIZE; ++i) {
        PL_CHECK_EQ(pl_modbus_bit_get(tables.coils, i), i >= address && i - address < count);
    }

    memset(read, 0xA5, sizeof read);
    PL_CHECK(pl_modbus_client_read_coils(&client, unit_id, address, count, read));
    PL_CHECK_EQ(run(), PL_MODBUS_OK);
    PL_CHECK_EQ(read[bytes - 1u], 0xFFu >> (7u - (count - 1u) % 8u));
    PL_CHECK_EQ(read[bytes], 0xA5u);

    memcpy(tables.inputs, tables.coils, sizeof tables.inputs);
    PL_CHECK(pl_modbus_client_read_discrete_inputs(&client, unit_id, address, count, read));
    PL_CHECK_EQ(run(), PL_MODBUS_OK);
    PL_CHECK_EQ(read[bytes - 1u], 0xFFu >> (7u - (count - 1u) % 8u));
}

static void test_read_max(uint8_t unit_id)
{
    uint16_t values[PL_MODBUS_READ_REGISTERS_MAX];
    uint8_t  bits[PL_MODBUS_READ_BITS_MAX / 8u];

    PL_CHECK(pl_modbus_client_read_holding_registers(&client, unit_id, 1u,
                                                     PL_MODBUS_READ_REGISTERS_MAX, values));
    PL_CHECK_EQ(run(), PL_MODBUS_OK);
    PL_CHECK_MEM_EQ(values, tables.holding + 1u, sizeof values);
    PL_CHECK(pl_modbus_client_read_coils(&client, unit_id, 0u, PL_MODBUS_READ_BITS_MAX, bits));
    PL_CHECK_EQ(run(), PL_MODBUS_OK);
    PL_CHECK_MEM_EQ(bits, tables.coils, sizeof bits);
}

static char                     longest[PL_MODBUS_OBJECT_LENGTH_MAX + 1u];
static const pl_modbus_object_t objects[] = {{0, "V"}, {1, "P"}, {2, "1"}, {0x80, longest}};

static void test_read_write_max(uint8_t unit_id)
{
    uint16_t values[PL_MODBUS_READ_REGISTERS_MAX];
    uint16_t written[PL_MODBUS_READ_WRITE_REGISTERS_MAX];

    for (size_t i = 0; i < PL_MODBUS_READ_WRITE_REGISTERS_MAX; ++i) {
        written[i] = (uint16_t)(0xA55Au + 259u * i);
    }
    /* More read than written, then the opposite. The blocks overlap. */
    PL_CHECK(pl_modbus_client_read_write_multiple_registers(
        &client, unit_id, 10u, PL_MODBUS_READ_REGISTERS_MAX, values, 12u,
        PL_MODBUS_READ_WRITE_REGISTERS_MAX, written));
    PL_CHECK_EQ(run(), PL_MODBUS_OK);
    PL_CHECK_MEM_EQ(tables.holding + 12u, written, sizeof written);
    PL_CHECK_MEM_EQ(values, tables.holding + 10u, sizeof values);
    PL_CHECK(pl_modbus_client_read_write_multiple_registers(
        &client, unit_id, 5u, 1u, values, 4u, PL_MODBUS_READ_WRITE_REGISTERS_MAX, written));
    PL_CHECK_EQ(run(), PL_MODBUS_OK);
    PL_CHECK_EQ(values[0], written[1]);
}

/* Inverts the data. */
static pl_modbus_exception_t invert(void *ctx, uint8_t unit_id, uint8_t function, uint8_t *data,
                                    size_t *len)
{
    (void)ctx;
    (void)unit_id;
    (void)function;
    for (size_t i = 0; i < *len; ++i) {
        data[i] = (uint8_t)~data[i];
    }
    return PL_MODBUS_EXCEPTION_NONE;
}

static void test_custom_max(uint8_t unit_id)
{
    uint8_t data[PL_MODBUS_DATA_MAX];
    uint8_t response[PL_MODBUS_DATA_MAX];
    size_t  len = 0u;

    for (size_t i = 0; i < sizeof data; ++i) {
        data[i] = (uint8_t)i;
    }
    PL_CHECK(pl_modbus_client_custom_function(&client, unit_id, 0x41u, data, sizeof data, response,
                                              sizeof response, &len));
    PL_CHECK_EQ(run(), PL_MODBUS_OK);
    PL_CHECK_EQ(len, sizeof response);
    for (size_t i = 0; i < sizeof data; ++i) {
        PL_CHECK_EQ(response[i] ^ data[i], 0xFFu);
    }
}

static void test_longest_object(uint8_t unit_id)
{
    char text[PL_MODBUS_OBJECT_LENGTH_MAX + 2u] = {0};

    PL_CHECK(pl_modbus_client_read_device_identification(&client, unit_id, 0x80u, text,
                                                         PL_MODBUS_OBJECT_LENGTH_MAX));
    PL_CHECK_EQ(run(), PL_MODBUS_ERR_RESPONSE);
    for (size_t size = PL_MODBUS_OBJECT_LENGTH_MAX + 1u; size <= sizeof text; ++size) {
        memset(text, 0, sizeof text);
        PL_CHECK(pl_modbus_client_read_device_identification(&client, unit_id, 0x80u, text, size));
        PL_CHECK_EQ(run(), PL_MODBUS_OK);
        PL_CHECK(strcmp(text, longest) == 0);
    }
}

static void test_others(uint8_t unit_id)
{
    uint16_t value = 0u;

    PL_CHECK(pl_modbus_client_write_single_coil(&client, unit_id, 0u, true));
    PL_CHECK_EQ(run(), PL_MODBUS_OK);
    PL_CHECK(pl_modbus_bit_get(tables.coils, 0u));
    PL_CHECK(pl_modbus_client_write_single_coil(&client, unit_id, 0u, false));
    PL_CHECK_EQ(run(), PL_MODBUS_OK);
    PL_CHECK(!pl_modbus_bit_get(tables.coils, 0u));

    /* The last register: the access does not exceed the table. */
    PL_CHECK(pl_modbus_client_write_single_register(&client, unit_id, 199u, 0x0012u));
    PL_CHECK_EQ(run(), PL_MODBUS_OK);
    PL_CHECK_EQ(tables.holding[199], 0x0012u);
    PL_CHECK(pl_modbus_client_mask_write_register(&client, unit_id, 199u, 0x00F2u, 0x0025u));
    PL_CHECK_EQ(run(), PL_MODBUS_OK);
    PL_CHECK_EQ(tables.holding[199], 0x0017u);
    PL_CHECK(pl_modbus_client_write_single_coil(&client, unit_id, BITS_SIZE - 1u, true));
    PL_CHECK_EQ(run(), PL_MODBUS_OK);

    PL_CHECK(pl_modbus_client_read_holding_registers(&client, unit_id, REGISTERS_SIZE, 1u, &value));
    PL_CHECK_EQ(run(), PL_MODBUS_ERR_EXCEPTION);
    PL_CHECK_EQ(pl_modbus_client_exception(&client), PL_MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS);
}

static void test_format(const pl_modbus_framing_t *framing, size_t buffer_words, uint8_t unit_id)
{
    const uint32_t         interframe_delay_us = framing == &pl_modbus_rtu ? 1750u : 0u;
    pl_modbus_server_ops_t ops = table_ops;

    ops.custom_function = invert;
    memset(longest, 'x', sizeof longest - 1u);
    memset(&tables, 0, sizeof tables);
    now_us = 0u;
    pl_modbus_server_init(&server, &(pl_modbus_server_config_t){
                                       .framing = framing,
                                       .buffer = server_buffer,
                                       .buffer_size = buffer_words * sizeof(uint16_t),
                                       .byte_timeout_us = 1750u,
                                       .interframe_delay_us = interframe_delay_us,
                                       .unit_id = unit_id,
                                       .ops = &ops,
                                       .objects = objects,
                                       .object_count = 4u,
                                       .ctx = &tables,
                                   });
    pl_modbus_client_init(&client, &(pl_modbus_client_config_t){
                                       .framing = framing,
                                       .buffer = client_buffer,
                                       .buffer_size = buffer_words * sizeof(uint16_t),
                                       .byte_timeout_us = 1750u,
                                       .interframe_delay_us = interframe_delay_us,
                                       .response_timeout_us = 100000u,
                                       .turnaround_delay_us = 10000u,
                                   });

    for (uint16_t count = 1; count <= PL_MODBUS_WRITE_REGISTERS_MAX; count += 61u) {
        test_registers(unit_id, 3u, count);
    }
    for (uint16_t count = 1; count <= 33u; ++count) {
        test_bits(unit_id, 5u, count);
    }
    test_bits(unit_id, BITS_SIZE - PL_MODBUS_WRITE_BITS_MAX, PL_MODBUS_WRITE_BITS_MAX);
    test_read_max(unit_id);
    test_read_write_max(unit_id);
    test_custom_max(unit_id);
    test_longest_object(unit_id);
    test_others(unit_id);

    pl_modbus_server_stats_t stats;

    pl_modbus_server_stats(&server, &stats);
    PL_CHECK_EQ(stats.bus_errors, 0u);
    PL_CHECK_EQ(stats.exceptions, 1u);
    PL_CHECK_EQ(stats.messages, client.requests);
    PL_CHECK_EQ(client.channel.errors, 0u);
    PL_CHECK_EQ(client.unexpected, 0u);
}

int main(void)
{
    for (step = 1u; step <= 600u; step = 5u * step + 1u) {
        test_format(&pl_modbus_rtu, PL_MODBUS_RTU_BUFFER_WORDS, 17u);
        test_format(&pl_modbus_ascii, PL_MODBUS_ASCII_BUFFER_WORDS, 17u);
        test_format(&pl_modbus_tcp, PL_MODBUS_TCP_BUFFER_WORDS, PL_MODBUS_TCP_UNIT_ID);
    }
    return PL_CHECK_RESULT();
}
