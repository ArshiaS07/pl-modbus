/**
 * @file  test_pl_modbus_server.c
 * @brief Server: exceptions of the application protocol, broadcast, unit_id, counters.
 *
 * TCP frames are used where only the protocol data unit matters.
 */
#include "pl_check.h"
#include "test_support.h"

static uint16_t           buffer[PL_MODBUS_ASCII_BUFFER_WORDS];
static pl_modbus_server_t server;
static tables_t           tables;

static const pl_modbus_object_t *objects;
static size_t                    object_count;

static void init(const pl_modbus_framing_t *framing, const pl_modbus_server_ops_t *ops)
{
    memset(&tables, 0, sizeof tables);
    pl_modbus_server_init(&server, &(pl_modbus_server_config_t){
                                       .framing = framing,
                                       .buffer = buffer,
                                       .buffer_size = sizeof buffer,
                                       .byte_timeout_us = 1000u,
                                       .unit_id = 17u,
                                       .ops = ops,
                                       .ctx = &tables,
                                       .objects = objects,
                                       .object_count = object_count,
                                   });
}

/* Sends a protocol data unit in a TCP frame and checks the response. */
static void exchange(const uint8_t *request, size_t request_len, const uint8_t *response,
                     size_t response_len)
{
    uint8_t frame[260] = {0x12u, 0x34u, 0u, 0u, 0u, (uint8_t)(request_len + 1u), 0xFFu};
    uint8_t reply[260] = {0};

    memcpy(frame + 7u, request, request_len);
    PL_CHECK_EQ(feed_server(&server, frame, 7u + request_len, sizeof frame), 7u + request_len);
    pl_modbus_server_poll(&server, 0u);
    PL_CHECK_EQ(drain_server(&server, reply, sizeof reply), 7u + response_len);
    frame[5] = (uint8_t)(response_len + 1u);
    PL_CHECK_MEM_EQ(reply, frame, 7u);
    PL_CHECK_MEM_EQ(reply + 7u, response, response_len);
}

#define BYTES(...) (const uint8_t[]){__VA_ARGS__}, sizeof((const uint8_t[]){__VA_ARGS__})

static void test_exceptions(void)
{
    init(&pl_modbus_tcp, &table_ops);

    /* 01: function code */
    exchange(BYTES(0x07), BYTES(0x87, 0x01));
    exchange(BYTES(0x2B, 0x0E, 0x01, 0x00), BYTES(0xAB, 0x01));
    /* 03: number of elements */
    exchange(BYTES(0x01, 0, 0, 0x00, 0x00), BYTES(0x81, 0x03));
    exchange(BYTES(0x01, 0, 0, 0x07, 0xD1), BYTES(0x81, 0x03));
    exchange(BYTES(0x03, 0, 0, 0x00, 0x00), BYTES(0x83, 0x03));
    exchange(BYTES(0x03, 0, 0, 0x00, 0x7E), BYTES(0x83, 0x03));
    exchange(BYTES(0x0F, 0, 0, 0x00, 0x00, 0x00), BYTES(0x8F, 0x03));
    exchange(BYTES(0x10, 0, 0, 0x00, 0x00, 0x00), BYTES(0x90, 0x03));
    /* 03: size, byte count, value of a coil */
    exchange(BYTES(0x02, 0, 0, 0), BYTES(0x82, 0x03));
    exchange(BYTES(0x04, 0, 0, 0, 1, 0), BYTES(0x84, 0x03));
    exchange(BYTES(0x05, 0, 0, 0xFF, 0x01), BYTES(0x85, 0x03));
    exchange(BYTES(0x06, 0, 0, 0), BYTES(0x86, 0x03));
    exchange(BYTES(0x0F, 0, 0, 0, 9, 1, 0), BYTES(0x8F, 0x03));
    exchange(BYTES(0x10, 0, 0, 0, 1, 2, 0), BYTES(0x90, 0x03));
    exchange(BYTES(0x10, 0, 0, 0, 1, 4, 0, 0), BYTES(0x90, 0x03));
    exchange(BYTES(0x16, 0, 0, 0, 0, 0), BYTES(0x96, 0x03));
    /* 02: end of the address space, then of the table */
    exchange(BYTES(0x03, 0xFF, 0xFF, 0x00, 0x02), BYTES(0x83, 0x02));
    exchange(BYTES(0x03, 0x00, 0xC7, 0x00, 0x02), BYTES(0x83, 0x02));
    exchange(BYTES(0x16, 0x00, 0xC8, 0, 0, 0, 0), BYTES(0x96, 0x02));
    PL_CHECK_EQ(tables.unit_id, PL_MODBUS_TCP_UNIT_ID);

    pl_modbus_server_stats_t stats;

    pl_modbus_server_stats(&server, &stats);
    PL_CHECK_EQ(stats.bus_messages, 19u);
    PL_CHECK_EQ(stats.bus_errors, 0u);
    PL_CHECK_EQ(stats.messages, 19u);
    PL_CHECK_EQ(stats.no_responses, 0u);
    PL_CHECK_EQ(stats.exceptions, 19u);
}

static pl_modbus_server_stats_t stats_during_write;

static pl_modbus_exception_t write_and_read_stats(void *ctx, uint8_t unit_id, uint16_t address,
                                                  uint16_t count, const uint16_t *values)
{
    (void)ctx;
    (void)unit_id;
    (void)address;
    (void)count;
    (void)values;
    pl_modbus_server_stats(&server, &stats_during_write);
    return PL_MODBUS_EXCEPTION_SERVER_DEVICE_FAILURE;
}

/* SL 6.1.2: a request is counted before it is executed, an exception when it occurs. */
static void test_counters_during_request(void)
{
    static const pl_modbus_server_ops_t ops = {.write_multiple_registers = write_and_read_stats};
    const uint8_t            broadcast[] = {0x00, 0x06, 0x00, 0x01, 0x00, 0x03, 0x99, 0xDA};
    pl_modbus_server_stats_t stats;

    init(&pl_modbus_rtu, &ops);
    PL_CHECK_EQ(feed_server(&server, broadcast, sizeof broadcast, sizeof broadcast),
                sizeof broadcast);
    pl_modbus_server_poll(&server, 0u);
    PL_CHECK_EQ(stats_during_write.bus_messages, 1u);
    PL_CHECK_EQ(stats_during_write.messages, 1u);
    PL_CHECK_EQ(stats_during_write.no_responses, 1u);
    PL_CHECK_EQ(stats_during_write.exceptions, 0u);
    pl_modbus_server_stats(&server, &stats);
    PL_CHECK_EQ(stats.messages, 1u);
    PL_CHECK_EQ(stats.no_responses, 1u);
    PL_CHECK_EQ(stats.exceptions, 1u);
}

static void test_missing_functions(void)
{
    init(&pl_modbus_tcp, &(const pl_modbus_server_ops_t){.read_coils = NULL});

    exchange(BYTES(0x01, 0, 0, 0, 1), BYTES(0x81, 0x01));
    exchange(BYTES(0x02, 0, 0, 0, 1), BYTES(0x82, 0x01));
    exchange(BYTES(0x03, 0, 0, 0, 1), BYTES(0x83, 0x01));
    exchange(BYTES(0x04, 0, 0, 0, 1), BYTES(0x84, 0x01));
    exchange(BYTES(0x05, 0, 0, 0, 0), BYTES(0x85, 0x01));
    exchange(BYTES(0x06, 0, 0, 0, 0), BYTES(0x86, 0x01));
    exchange(BYTES(0x0F, 0, 0, 0, 1, 1, 0), BYTES(0x8F, 0x01));
    exchange(BYTES(0x10, 0, 0, 0, 1, 2, 0, 0), BYTES(0x90, 0x01));
    exchange(BYTES(0x16, 0, 0, 0, 0, 0, 0), BYTES(0x96, 0x01));

    /* Function code 16 requires both functions. */
    init(&pl_modbus_tcp,
         &(const pl_modbus_server_ops_t){.read_holding_registers = read_holding_registers});
    exchange(BYTES(0x16, 0, 0, 0, 0, 0, 0), BYTES(0x96, 0x01));
    init(&pl_modbus_tcp,
         &(const pl_modbus_server_ops_t){.write_multiple_registers = write_multiple_registers});
    exchange(BYTES(0x16, 0, 0, 0, 0, 0, 0), BYTES(0x96, 0x01));
}

static pl_modbus_exception_t accept(void *ctx, uint8_t unit_id, uint16_t read_address,
                                    uint16_t read_count, uint16_t write_address,
                                    uint16_t write_count, uint16_t *values)
{
    (void)ctx;
    (void)unit_id;
    (void)read_address;
    (void)read_count;
    (void)write_address;
    (void)write_count;
    (void)values;
    return PL_MODBUS_EXCEPTION_NONE;
}

static void test_read_write_registers(void)
{
    init(&pl_modbus_tcp, &table_ops);
    /* 03: size, counts, byte count */
    exchange(BYTES(0x17, 0, 0, 0, 1, 0, 0, 0, 0), BYTES(0x97, 0x03));
    exchange(BYTES(0x17, 0, 0, 0, 0, 0, 0, 0, 1, 2, 0, 9), BYTES(0x97, 0x03));
    exchange(BYTES(0x17, 0, 0, 0, 126, 0, 0, 0, 1, 2, 0, 9), BYTES(0x97, 0x03));
    exchange(BYTES(0x17, 0, 0, 0, 1, 0, 0, 0, 0, 0), BYTES(0x97, 0x03));
    exchange(BYTES(0x17, 0, 0, 0, 1, 0, 0, 0, 122, 244), BYTES(0x97, 0x03));
    exchange(BYTES(0x17, 0, 0, 0, 1, 0, 0, 0, 1, 1, 0, 9), BYTES(0x97, 0x03));
    exchange(BYTES(0x17, 0, 0, 0, 1, 0, 0, 0, 1, 2, 0), BYTES(0x97, 0x03));
    /* 03 has precedence over 02 */
    exchange(BYTES(0x17, 0xFF, 0xFF, 0, 2, 0, 0, 0, 0, 0), BYTES(0x97, 0x03));
    /* 02: end of the address space, then of the table. Nothing is written. */
    exchange(BYTES(0x17, 0xFF, 0xFF, 0, 2, 0, 0, 0, 1, 2, 0, 9), BYTES(0x97, 0x02));
    exchange(BYTES(0x17, 0, 0, 0, 1, 0xFF, 0xFF, 0, 2, 4, 0, 9, 0, 9), BYTES(0x97, 0x02));
    exchange(BYTES(0x17, 0, 200, 0, 1, 0, 0, 0, 1, 2, 0, 9), BYTES(0x97, 0x02));
    PL_CHECK_EQ(tables.holding[0], 0u);
    /* Written before read, and more registers read than written */
    exchange(BYTES(0x17, 0, 0, 0, 3, 0, 1, 0, 1, 2, 0x12, 0x34),
             BYTES(0x17, 6, 0, 0, 0x12, 0x34, 0, 0));

    init(&pl_modbus_tcp, &(const pl_modbus_server_ops_t){.read_coils = NULL});
    exchange(BYTES(0x17, 0, 0, 0, 1, 0, 0, 0, 1, 2, 0, 9), BYTES(0x97, 0x01));

    /* Beyond the address space: not passed to the function */
    init(&pl_modbus_tcp, &(const pl_modbus_server_ops_t){.read_write_multiple_registers = accept});
    exchange(BYTES(0x17, 0, 0, 0, 1, 0, 0, 0, 1, 2, 0, 9), BYTES(0x17, 2, 0, 9));
    exchange(BYTES(0x17, 0xFF, 0xFF, 0, 2, 0, 0, 0, 1, 2, 0, 9), BYTES(0x97, 0x02));
    exchange(BYTES(0x17, 0, 0, 0, 1, 0xFF, 0xFF, 0, 2, 4, 0, 9, 0, 9), BYTES(0x97, 0x02));
}

/* Reverses the data and adds the function code. FF is refused. */
static pl_modbus_exception_t reverse(void *ctx, uint8_t unit_id, uint8_t function, uint8_t *data,
                                     size_t *len)
{
    tables_t *custom = ctx;

    custom->unit_id = unit_id;
    ++custom->holding[0];
    if (*len != 0u && data[0] == 0xFFu) {
        return PL_MODBUS_EXCEPTION_SERVER_DEVICE_BUSY;
    }
    for (size_t i = 0; i < *len / 2u; ++i) {
        const uint8_t last = data[*len - 1u - i];

        data[*len - 1u - i] = data[i];
        data[i] = last;
    }
    if (*len < PL_MODBUS_DATA_MAX) {
        data[(*len)++] = function;
    }
    return PL_MODBUS_EXCEPTION_NONE;
}

static const pl_modbus_server_ops_t reverse_ops = {.custom_function = reverse};

static void test_custom_function(void)
{
    init(&pl_modbus_tcp, &reverse_ops);
    exchange(BYTES(0x41, 1, 2, 3), BYTES(0x41, 3, 2, 1, 0x41));
    exchange(BYTES(0x07), BYTES(0x07, 0x07));
    exchange(BYTES(0x41, 0xFF), BYTES(0xC1, 0x06));
    /* 08 on TCP, 2B without a device identification */
    exchange(BYTES(0x08, 0, 0, 1, 2), BYTES(0x08, 2, 1, 0, 0, 0x08));
    exchange(BYTES(0x2B, 0x0E, 1, 0), BYTES(0x2B, 0, 1, 0x0E, 0x2B));
    exchange(BYTES(0x2B), BYTES(0x2B, 0x2B));
    /* Standard function codes are not passed to the function. */
    PL_CHECK_EQ(tables.holding[0], 6u);
    exchange(BYTES(0x03, 0, 0, 0, 1), BYTES(0x83, 0x01));
    exchange(BYTES(0x17, 0, 0, 0, 1, 0, 0, 0, 1, 2, 0, 9), BYTES(0x97, 0x01));
    PL_CHECK_EQ(tables.holding[0], 6u);
}

/* Requests the basic objects. Returns the size of the response. */
static size_t identify(uint8_t *pdu)
{
    static const uint8_t request[] = {0, 0, 0, 0, 0, 5, 0xFF, 0x2B, 0x0E, 1, 0};
    uint8_t              frame[260] = {0};

    PL_CHECK_EQ(feed_server(&server, request, sizeof request, 100u), sizeof request);
    pl_modbus_server_poll(&server, 0u);

    const size_t len = drain_server(&server, frame, sizeof frame);

    memcpy(pdu, frame + 7u, 253u);
    return len - 7u;
}

static void test_device_identification(void)
{
    static char                     longest[PL_MODBUS_OBJECT_LENGTH_MAX + 1u];
    static const pl_modbus_object_t all[] = {
        {0x00, "V"}, {0x01, longest}, {0x02, "1"}, {0x05, "M"}, {0x80, "P"},
    };
    uint8_t second[7u + 2u + PL_MODBUS_OBJECT_LENGTH_MAX] = {
        0x2B, 0x0E, 1, 0x83, 0xFF, 2, 1, 1, PL_MODBUS_OBJECT_LENGTH_MAX};

    memset(longest, 'x', sizeof longest - 1u);
    memset(second + 9u, 'x', PL_MODBUS_OBJECT_LENGTH_MAX);

    /* Conformity levels */
    objects = all;
    object_count = 3u;
    init(&pl_modbus_tcp, &reverse_ops);
    exchange(BYTES(0x2B, 0x0E, 4, 2), BYTES(0x2B, 0x0E, 4, 0x81, 0, 0, 1, 2, 1, '1'));
    object_count = 4u;
    init(&pl_modbus_tcp, &reverse_ops);
    exchange(BYTES(0x2B, 0x0E, 4, 2), BYTES(0x2B, 0x0E, 4, 0x82, 0, 0, 1, 2, 1, '1'));
    object_count = 5u;
    init(&pl_modbus_tcp, &reverse_ops);
    exchange(BYTES(0x2B, 0x0E, 4, 0x80), BYTES(0x2B, 0x0E, 4, 0x83, 0, 0, 1, 0x80, 1, 'P'));

    /* The longest object fills a response. */
    exchange(BYTES(0x2B, 0x0E, 1, 0), BYTES(0x2B, 0x0E, 1, 0x83, 0xFF, 1, 1, 0, 1, 'V'));
    exchange(BYTES(0x2B, 0x0E, 1, 1), second, sizeof second);
    exchange(BYTES(0x2B, 0x0E, 1, 2), BYTES(0x2B, 0x0E, 1, 0x83, 0, 0, 1, 2, 1, '1'));
    /* Categories: up to their last object, which may be above the requested one */
    exchange(BYTES(0x2B, 0x0E, 2, 2), BYTES(0x2B, 0x0E, 2, 0x83, 0, 0, 2, 2, 1, '1', 5, 1, 'M'));
    exchange(BYTES(0x2B, 0x0E, 3, 5), BYTES(0x2B, 0x0E, 3, 0x83, 0, 0, 2, 5, 1, 'M', 0x80, 1, 'P'));
    /* Unknown object, or one of another category: from the start */
    exchange(BYTES(0x2B, 0x0E, 3, 3), BYTES(0x2B, 0x0E, 3, 0x83, 0xFF, 1, 1, 0, 1, 'V'));
    exchange(BYTES(0x2B, 0x0E, 1, 5), BYTES(0x2B, 0x0E, 1, 0x83, 0xFF, 1, 1, 0, 1, 'V'));
    exchange(BYTES(0x2B, 0x0E, 2, 0x80), BYTES(0x2B, 0x0E, 2, 0x83, 0xFF, 1, 1, 0, 1, 'V'));
    /* Exceptions */
    exchange(BYTES(0x2B, 0x0E, 4, 3), BYTES(0xAB, 0x02));
    exchange(BYTES(0x2B, 0x0E, 0, 0), BYTES(0xAB, 0x03));
    exchange(BYTES(0x2B, 0x0E, 5, 0), BYTES(0xAB, 0x03));
    exchange(BYTES(0x2B, 0x0E, 1), BYTES(0xAB, 0x03));
    exchange(BYTES(0x2B, 0x0E, 1, 0, 0), BYTES(0xAB, 0x03));
    /* Another type is passed to the application. */
    exchange(BYTES(0x2B, 0x0D, 1), BYTES(0x2B, 1, 0x0D, 0x2B));

    /* Two objects fill a response exactly, or exceed it by one byte. */
    longest[241] = '\0';
    PL_CHECK_EQ(identify(second), 253u);
    PL_CHECK_EQ(second[6], 2u);
    longest[241] = 'x';
    longest[242] = '\0';
    PL_CHECK_EQ(identify(second), 10u);
    PL_CHECK_EQ(second[6], 1u);
    objects = NULL;
    object_count = 0u;
}

/* Stores the bits as they are passed. */
static pl_modbus_exception_t record_coils(void *ctx, uint8_t unit_id, uint16_t address,
                                          uint16_t count, const uint8_t *bits)
{
    (void)unit_id;
    (void)address;
    memcpy(ctx, bits, (count + 7u) / 8u);
    return PL_MODBUS_EXCEPTION_NONE;
}

/* Sets all bits, also the unused ones. */
static pl_modbus_exception_t set_coils(void *ctx, uint8_t unit_id, uint16_t address, uint16_t count,
                                       uint8_t *bits)
{
    (void)ctx;
    (void)unit_id;
    (void)address;
    memset(bits, 0xFF, (count + 7u) / 8u);
    return PL_MODBUS_EXCEPTION_NONE;
}

/* Unused bits are 0 in both directions. The last address is 65535. */
static void test_unused_bits(void)
{
    init(&pl_modbus_tcp, &(const pl_modbus_server_ops_t){.read_coils = set_coils,
                                                         .write_multiple_coils = record_coils});

    exchange(BYTES(0x0F, 0xFF, 0xF5, 0, 11, 2, 0xFF, 0xFF), BYTES(0x0F, 0xFF, 0xF5, 0, 11));
    PL_CHECK_EQ(tables.coils[0], 0xFFu);
    PL_CHECK_EQ(tables.coils[1], 0x07u);
    exchange(BYTES(0x01, 0xFF, 0xF5, 0, 11), BYTES(0x01, 2, 0xFF, 0x07));
    exchange(BYTES(0x01, 0xFF, 0xF5, 0, 9), BYTES(0x01, 2, 0xFF, 0x01));
    exchange(BYTES(0x01, 0xFF, 0xF0, 0, 16), BYTES(0x01, 2, 0xFF, 0xFF));
    exchange(BYTES(0x01, 0xFF, 0xF1, 0, 16), BYTES(0x81, 0x02));
}

/* Sends an ASCII frame and checks the response. */
static void exchange_ascii(const char *request, const char *response)
{
    uint8_t reply[600] = {0};

    PL_CHECK_EQ(feed_server(&server, (const uint8_t *)request, strlen(request), 1000u),
                strlen(request));
    pl_modbus_server_poll(&server, 0u);
    PL_CHECK_EQ(drain_server(&server, reply, sizeof reply), strlen(response));
    PL_CHECK_MEM_EQ(reply, response, strlen(response));
}

static void test_ascii(void)
{
    pl_modbus_server_stats_t stats;

    init(&pl_modbus_ascii, &table_ops);
    tables.holding[1] = 0xABCDu;

    exchange_ascii(":110300010001EA\r\n", ":110302ABCD72\r\n");
    /* Other server, broadcast */
    exchange_ascii(":120300010001E9\r\n", "");
    exchange_ascii(":000600020007F1\r\n", "");
    PL_CHECK_EQ(tables.holding[2], 7u);
    PL_CHECK_EQ(tables.unit_id, PL_MODBUS_BROADCAST);
    /* Broadcast of a read request */
    exchange_ascii(":000300010001FB\r\n", "");
    pl_modbus_server_stats(&server, &stats);
    PL_CHECK_EQ(stats.bus_errors, 0u);
    /* Characters between frames are ignored and counted once, a colon starts a new frame. */
    exchange_ascii("\r\nxyz:1103:110300010001EA\r\n", ":110302ABCD72\r\n");
    pl_modbus_server_stats(&server, &stats);
    PL_CHECK_EQ(stats.bus_errors, 2u);
    /* LRC, lower case, odd number of characters, missing CR */
    exchange_ascii(":110300010001EB\r\n", "");
    exchange_ascii(":110300010001ea\r\n", "");
    exchange_ascii(":11030001001EA\r\n", "");
    exchange_ascii(":110300010001EA\n", "");
    /* Complete frame and one more character, a character that is not hexadecimal, two colons */
    exchange_ascii(":110300010001EA0\r\n", "");
    exchange_ascii(":11030001000GDB\r\n", "");
    exchange_ascii(":11030001000GEC\r\n", "");
    exchange_ascii("::110300010001EA\r\n", ":110302ABCD72\r\n");
    /* Shorter than a frame, and the shortest frame */
    exchange_ascii(":\r\n:00\r\n:1100EF", "");
    exchange_ascii("\r\n", ":1180016E\r\n");
    exchange_ascii(":1107E8\r\n", ":11870167\r\n");
    pl_modbus_server_stats(&server, &stats);
    PL_CHECK_EQ(stats.bus_errors, 12u);

    pl_modbus_server_stats(&server, &stats);
    PL_CHECK_EQ(stats.bus_messages, 8u);
    PL_CHECK_EQ(stats.messages, 7u);
    PL_CHECK_EQ(stats.no_responses, 2u);
    PL_CHECK_EQ(stats.exceptions, 3u);
}

static void test_diagnostics(void)
{
    init(&pl_modbus_ascii, &reverse_ops);
    /* 2 messages with an exception, a broadcast, a frame for another server, 1 damaged */
    exchange_ascii(":1141FFAF\r\n", ":11C10628\r\n");
    exchange_ascii(":110300010001EA\r\n", ":1183016B\r\n");
    exchange_ascii(":0041BF\r\n", "");
    PL_CHECK_EQ(tables.unit_id, PL_MODBUS_BROADCAST);
    exchange_ascii(":120300010001E9\r\n", "");
    exchange_ascii(":110300010001EB\r\n", "");
    exchange_ascii(":1108000B0000DC\r\n", ":1108000B0005D7\r\n");
    exchange_ascii(":1108000C0000DB\r\n", ":1108000C0001DA\r\n");
    exchange_ascii(":1108000D0000DA\r\n", ":1108000D0002D8\r\n");
    exchange_ascii(":1108000E0000D9\r\n", ":1108000E0007D2\r\n");
    exchange_ascii(":1108000F0000D8\r\n", ":1108000F0001D7\r\n");

    server.messages = 0x1FFFFu; /* counted modulo 2^16 */
    exchange_ascii(":1108000E0000D9\r\n", ":1108000E0000D9\r\n");
    /* Clear counters: the request itself is not counted either. */
    exchange_ascii(":1108000A0000DD\r\n", ":1108000A0000DD\r\n");

    pl_modbus_server_stats_t stats;

    pl_modbus_server_stats(&server, &stats);
    PL_CHECK_EQ(stats.bus_messages, 0u);
    PL_CHECK_EQ(stats.bus_errors, 0u);
    PL_CHECK_EQ(stats.messages, 0u);
    PL_CHECK_EQ(stats.no_responses, 0u);
    PL_CHECK_EQ(stats.exceptions, 0u);

    /* 03: no sub-function, no data, half a field, data other than 0 */
    exchange_ascii(":110800E7\r\n", ":11880364\r\n");
    exchange_ascii(":11080000E7\r\n", ":11880364\r\n");
    exchange_ascii(":1108000001E6\r\n", ":11880364\r\n");
    exchange_ascii(":11080000010203E1\r\n", ":11880364\r\n");
    exchange_ascii(":1108000A0001DC\r\n", ":11880364\r\n");
    exchange_ascii(":1108000B000000DC\r\n", ":11880364\r\n");
    /* Other sub-functions */
    exchange_ascii(":110800090000DE\r\n", ":11080000090008D6\r\n");
    exchange_ascii(":110800100000D7\r\n", ":11080000100008CF\r\n");
}

/* The largest frame has 513 characters. A longer one is discarded within the buffer. */
static void test_ascii_size(void)
{
    char request[520];

    init(&pl_modbus_ascii, &table_ops);
    memset(request, '0', sizeof request);
    request[0] = ':';
    request[1] = '1'; /* unit 17, function code 07 */
    request[2] = '1';
    request[4] = '7';
    memcpy(request + 509u, "E8\r\n", 5u);
    exchange_ascii(request, ":11870167\r\n");
    request[511] = '0';
    request[512] = '0';
    PL_CHECK_EQ(feed_server(&server, (const uint8_t *)request, sizeof request, 1000u),
                sizeof request);
    PL_CHECK_EQ(server.channel.errors, 1u);
    /* The characters after the largest frame are outside a frame, counted when the line is silent. */
    pl_modbus_server_poll(&server, 0u);
    pl_modbus_server_poll(&server, 999u);
    PL_CHECK_EQ(server.channel.errors, 1u);
    pl_modbus_server_poll(&server, 1000u);
    PL_CHECK_EQ(server.channel.errors, 2u);
    pl_modbus_server_poll(&server, 5000u);
    PL_CHECK_EQ(server.channel.errors, 2u);
}

static void test_tcp_fault(void)
{
    static const uint8_t request[] = {0, 1, 0, 0, 0, 6, 0xFF, 0x03, 0, 1, 0, 1};
    static const uint8_t largest[253] = {0x07};
    uint8_t              bad[sizeof request];

    /* Protocol identifier, length below 2 and above 254 */
    for (size_t i = 0; i < 4u; ++i) {
        init(&pl_modbus_tcp, &table_ops);
        memcpy(bad, request, sizeof bad);
        bad[(const size_t[]){3, 5, 4, 5}[i]] = (const uint8_t[]){1, 1, 1, 255}[i];
        PL_CHECK_EQ(feed_server(&server, bad, sizeof bad, 5u), 7u);
        PL_CHECK(pl_modbus_server_fault(&server));
        PL_CHECK_EQ(server.channel.errors, 1u);
        pl_modbus_server_poll(&server, 5000u);
        PL_CHECK(pl_modbus_server_fault(&server));
        pl_modbus_server_reset(&server);
        PL_CHECK(!pl_modbus_server_fault(&server));
        PL_CHECK_EQ(feed_server(&server, request, sizeof request, 5u), sizeof request);
        PL_CHECK(!pl_modbus_server_fault(&server));
    }

    /* Smallest and largest length */
    init(&pl_modbus_tcp, &table_ops);
    exchange(BYTES(0x07), BYTES(0x87, 0x01));
    exchange(largest, sizeof largest, BYTES(0x87, 0x01));

    /* Incomplete frame */
    init(&pl_modbus_tcp, &table_ops);
    PL_CHECK_EQ(feed_server(&server, request, 11u, 100u), 11u);
    pl_modbus_server_poll(&server, 100u);
    pl_modbus_server_poll(&server, 1099u);
    PL_CHECK(!pl_modbus_server_fault(&server));
    pl_modbus_server_poll(&server, 1100u);
    PL_CHECK(pl_modbus_server_fault(&server));
}

/* Requests that arrive together are processed one after another. */
static void test_tcp_pipeline(void)
{
    static const uint8_t requests[] = {0, 1, 0, 0, 0, 6, 0xFF, 0x03, 0, 1, 0, 1,
                                       0, 2, 0, 0, 0, 6, 0xFF, 0x03, 0, 1, 0, 1};
    uint8_t              reply[32] = {0};

    init(&pl_modbus_tcp, &table_ops);
    for (size_t i = 0; i < 2u; ++i) {
        PL_CHECK_EQ(feed_server(&server, requests + 12u * i, 24u - 12u * i, 100u), 12u);
        pl_modbus_server_poll(&server, 0u);
        PL_CHECK_EQ(feed_server(&server, requests, 12u, 100u), 0u);
        PL_CHECK_EQ(drain_server(&server, reply, 3u), 3u);
        PL_CHECK_EQ(reply[1], i + 1u);
        PL_CHECK_EQ(drain_server(&server, reply, sizeof reply), 8u);
    }
}

int main(void)
{
    test_exceptions();
    test_counters_during_request();
    test_missing_functions();
    test_read_write_registers();
    test_custom_function();
    test_device_identification();
    test_diagnostics();
    test_unused_bits();
    test_ascii();
    test_ascii_size();
    test_tcp_fault();
    test_tcp_pipeline();
    return PL_CHECK_RESULT();
}
