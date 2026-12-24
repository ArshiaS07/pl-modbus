/**
 * @file  test_pl_modbus_client.c
 * @brief Client: results, times, unexpected frames and faults. The loopback test covers the data.
 */
#include "pl_check.h"
#include "test_support.h"

#define SILENCE_US    1000u
#define TIMEOUT_US    5000u
#define TURNAROUND_US 2000u

static uint16_t           buffer[PL_MODBUS_ASCII_BUFFER_WORDS];
static pl_modbus_client_t client;
static uint16_t           values[2];
static uint32_t           now_us;

static void init(const pl_modbus_framing_t *framing)
{
    pl_modbus_client_init(&client, &(pl_modbus_client_config_t){
                                       .framing = framing,
                                       .buffer = buffer,
                                       .buffer_size = sizeof buffer,
                                       .byte_timeout_us = SILENCE_US,
                                       .response_timeout_us = TIMEOUT_US,
                                       .turnaround_delay_us = TURNAROUND_US,
                                   });
    memset(values, 0, sizeof values);
    now_us = UINT32_MAX - 3000u; /* the time overflows during each test */
}

static pl_modbus_status_t poll_after(uint32_t us)
{
    now_us += us;
    return pl_modbus_client_poll(&client, now_us);
}

/* Transmits the request, which has the given number of bytes. */
static void send(size_t len)
{
    uint8_t frame[600];

    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_PENDING);
    PL_CHECK_EQ(drain_client(&client, frame, sizeof frame), len);
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_PENDING);
}

static void receive(const char *frame)
{
    PL_CHECK_EQ(feed_client(&client, (const uint8_t *)frame, strlen(frame), 100u), strlen(frame));
}

/* Reads 2 registers from address 1 of unit 17. */
static void start_read(void)
{
    PL_CHECK(pl_modbus_client_read_holding_registers(&client, 17u, 1u, 2u, values));
    PL_CHECK(!pl_modbus_client_read_holding_registers(&client, 17u, 1u, 2u, values));
    send(17u);
}

static void test_results(void)
{
    init(&pl_modbus_ascii);

    start_read();
    receive(":11030412345678D4\r\n");
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_OK);
    PL_CHECK_EQ(values[0], 0x1234u);
    PL_CHECK_EQ(values[1], 0x5678u);
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_PENDING);

    start_read();
    receive(":1183026A\r\n");
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_ERR_EXCEPTION);
    PL_CHECK_EQ(pl_modbus_client_exception(&client), PL_MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS);

    /* 1 register instead of 2, then a wrong byte count */
    start_read();
    receive(":110302AAAA96\r\n");
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_ERR_RESPONSE);
    start_read();
    receive(":1103021234567800\r\n");
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_PENDING);
    receive(":11030212345678D6\r\n");
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_ERR_RESPONSE);
    PL_CHECK_EQ(values[0], 0x1234u);

    /* Response to a write request with a different value */
    PL_CHECK(pl_modbus_client_write_single_register(&client, 17u, 1u, 3u));
    send(17u);
    receive(":110600010004E4\r\n");
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_ERR_RESPONSE);

    PL_CHECK_EQ(client.requests, 5u);
    PL_CHECK_EQ(client.channel.errors, 1u);
    PL_CHECK_EQ(client.unexpected, 0u);
}

/* Unused bits are 0 in both directions. */
static void test_unused_bits(void)
{
    const uint8_t ones[2] = {0xFFu, 0xFFu};
    uint8_t       bits[2] = {0};
    uint8_t       frame[32];

    init(&pl_modbus_ascii);
    PL_CHECK(pl_modbus_client_write_multiple_coils(&client, 17u, 1u, 11u, ones));
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_PENDING);
    PL_CHECK_EQ(drain_client(&client, frame, sizeof frame), 23u);
    PL_CHECK_MEM_EQ(frame, ":110F0001000B02FF07CC\r\n", 23u);
    receive(":110F0001000BD4\r\n");
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_OK);

    PL_CHECK(pl_modbus_client_read_coils(&client, 17u, 1u, 11u, bits));
    send(17u);
    receive(":110102FFFFEE\r\n");
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_OK);
    PL_CHECK_EQ(bits[0], 0xFFu);
    PL_CHECK_EQ(bits[1], 0x07u);
}

/* The silence before a request also follows the previous transmission. */
static void test_gap(void)
{
    uint8_t frame[32];

    init(&pl_modbus_ascii);
    client.channel.interframe_delay_us = SILENCE_US;
    client.turnaround_delay_us = 0u;
    poll_after(SILENCE_US);
    PL_CHECK(pl_modbus_client_write_single_register(&client, PL_MODBUS_BROADCAST, 1u, 3u));
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_PENDING);
    PL_CHECK_EQ(drain_client(&client, frame, sizeof frame), 17u);
    PL_CHECK_EQ(poll_after(100u), PL_MODBUS_OK);
    PL_CHECK(pl_modbus_client_write_single_register(&client, PL_MODBUS_BROADCAST, 1u, 3u));
    PL_CHECK_EQ(poll_after(SILENCE_US - 1u), PL_MODBUS_PENDING);
    PL_CHECK_EQ(drain_client(&client, frame, sizeof frame), 0u);
    PL_CHECK_EQ(poll_after(1u), PL_MODBUS_PENDING);
    PL_CHECK_EQ(drain_client(&client, frame, sizeof frame), 17u);
}

static void test_timeout(void)
{
    uint8_t frame[32];

    init(&pl_modbus_ascii);

    start_read();
    PL_CHECK_EQ(poll_after(TIMEOUT_US - 1u), PL_MODBUS_PENDING);
    PL_CHECK_EQ(poll_after(1u), PL_MODBUS_ERR_TIMEOUT);
    PL_CHECK_EQ(poll_after(TIMEOUT_US), PL_MODBUS_PENDING);

    /* Responses to other requests: without a request, from another unit, to another function */
    receive(":11030412345678D4\r\n");
    start_read();
    receive(":12030412345678D3\r\n");
    receive(":11040412345678D3\r\n");
    PL_CHECK_EQ(poll_after(TIMEOUT_US), PL_MODBUS_ERR_TIMEOUT);
    PL_CHECK_EQ(client.unexpected, 3u);
    PL_CHECK_EQ(values[0], 0u);

    /* The next request can be started during a late response. */
    receive(":110304");
    PL_CHECK(pl_modbus_client_read_holding_registers(&client, 17u, 1u, 2u, values));
    receive("12345678D4\r\n");
    send(17u);
    PL_CHECK_EQ(client.channel.errors, 1u);
    receive(":11030400010002E5\r\n");
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_OK);
    PL_CHECK_EQ(values[1], 2u);

    /* The time starts again with each transmitted byte. */
    PL_CHECK(pl_modbus_client_read_holding_registers(&client, 17u, 1u, 2u, values));
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_PENDING);
    for (size_t i = 0; i < 17u; ++i) {
        PL_CHECK_EQ(poll_after(TIMEOUT_US - 1u), PL_MODBUS_PENDING);
        PL_CHECK_EQ(drain_client(&client, frame, 1u), 1u);
        PL_CHECK_EQ(poll_after(1u), PL_MODBUS_PENDING);
    }
    PL_CHECK_EQ(poll_after(TIMEOUT_US), PL_MODBUS_ERR_TIMEOUT);

    /* Nothing can be transmitted. */
    PL_CHECK(pl_modbus_client_read_holding_registers(&client, 17u, 1u, 2u, values));
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_PENDING);
    PL_CHECK_EQ(poll_after(TIMEOUT_US), PL_MODBUS_ERR_TIMEOUT);
    PL_CHECK_EQ(drain_client(&client, frame, 1u), 0u);
}

static void test_broadcast(void)
{
    init(&pl_modbus_ascii);

    PL_CHECK(pl_modbus_client_write_single_register(&client, PL_MODBUS_BROADCAST, 1u, 3u));
    send(17u);
    receive(":110600010003E5\r\n");
    PL_CHECK_EQ(poll_after(TURNAROUND_US - 1u), PL_MODBUS_PENDING);
    PL_CHECK_EQ(poll_after(1u), PL_MODBUS_OK);
    PL_CHECK_EQ(client.unexpected, 1u);
}

/* Starts a request for 1 register and transmits it. Returns its transaction identifier. */
static uint8_t start_tcp(void)
{
    uint8_t frame[32] = {0};

    PL_CHECK(
        pl_modbus_client_read_holding_registers(&client, PL_MODBUS_TCP_UNIT_ID, 1u, 1u, values));
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_PENDING);
    PL_CHECK_EQ(drain_client(&client, frame, sizeof frame), 12u);
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_PENDING);
    return frame[1];
}

static void test_tcp(void)
{
    uint8_t response[11] = {0, 0, 0, 0, 0, 5, 0xFF, 0x03, 0x02, 0x12, 0x34};
    uint8_t frame[32];

    init(&pl_modbus_tcp);

    /* A late response is recognized by its transaction identifier. */
    response[1] = start_tcp();
    PL_CHECK_EQ(poll_after(TIMEOUT_US), PL_MODBUS_ERR_TIMEOUT);

    const uint8_t second = start_tcp();

    PL_CHECK_EQ(feed_client(&client, response, sizeof response, 100u), sizeof response);
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_PENDING);
    PL_CHECK_EQ(client.unexpected, 1u);
    response[1] = second;
    PL_CHECK_EQ(feed_client(&client, response, sizeof response, 100u), sizeof response);
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_OK);
    PL_CHECK_EQ(values[0], 0x1234u);

    /* The unit identifier of a response is not significant. */
    response[1] = start_tcp();
    response[6] = 1u;
    response[10] = 0x35u;
    PL_CHECK_EQ(feed_client(&client, response, sizeof response, 100u), sizeof response);
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_OK);
    PL_CHECK_EQ(values[0], 0x1235u);

    /* No request can be started before the end of a late response. */
    PL_CHECK_EQ(feed_client(&client, response, 9u, 100u), 9u);
    PL_CHECK(!pl_modbus_client_write_single_coil(&client, PL_MODBUS_TCP_UNIT_ID, 1u, true));
    PL_CHECK_EQ(feed_client(&client, response + 9u, 2u, 100u), 2u);
    (void)start_tcp();

    /* Fault during a request and without one */
    response[2] = 1u;
    PL_CHECK_EQ(feed_client(&client, response, sizeof response, 100u), 7u);
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_ERR_FAULT);
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_PENDING);
    PL_CHECK(pl_modbus_client_fault(&client));
    PL_CHECK(!pl_modbus_client_write_single_coil(&client, PL_MODBUS_TCP_UNIT_ID, 1u, true));
    pl_modbus_client_reset(&client);
    PL_CHECK(!pl_modbus_client_fault(&client));

    /* A partly transmitted request cannot be withdrawn. */
    PL_CHECK(pl_modbus_client_write_single_coil(&client, PL_MODBUS_TCP_UNIT_ID, 1u, true));
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_PENDING);
    PL_CHECK_EQ(poll_after(TIMEOUT_US), PL_MODBUS_ERR_TIMEOUT);
    PL_CHECK(!pl_modbus_client_fault(&client));
    PL_CHECK(pl_modbus_client_write_single_coil(&client, PL_MODBUS_TCP_UNIT_ID, 1u, true));
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_PENDING);
    PL_CHECK_EQ(drain_client(&client, frame, 5u), 5u);
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_PENDING);
    PL_CHECK_EQ(poll_after(TIMEOUT_US), PL_MODBUS_ERR_TIMEOUT);
    PL_CHECK(pl_modbus_client_fault(&client));
}

/* A reset ends the active request without a status. */
static void test_additional_functions(void)
{
    uint16_t result = 0u;
    char     text[4] = "???";
    uint8_t  response[3] = {0};
    size_t   len = 9u;

    init(&pl_modbus_ascii);

    /* Diagnostics: the counter, another sub-function, data that is not repeated */
    PL_CHECK(pl_modbus_client_diagnostics(&client, 17u, 0x0Bu, 0u, &result));
    send(17u);
    receive(":1108000B123496\r\n");
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_OK);
    PL_CHECK_EQ(result, 0x1234u);
    PL_CHECK(pl_modbus_client_diagnostics(&client, 17u, 0x0Bu, 0u, &result));
    send(17u);
    receive(":1108000C0000DB\r\n");
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_ERR_RESPONSE);
    PL_CHECK(pl_modbus_client_diagnostics(&client, 17u, 0u, 0x0100u, &result));
    send(17u);
    receive(":110800000200E5\r\n");
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_ERR_RESPONSE);
    PL_CHECK_EQ(result, 0x1234u);
    PL_CHECK(pl_modbus_client_diagnostics(&client, 17u, 0x0Au, 0u, NULL));
    send(17u);
    receive(":1108000A0000DD\r\n");
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_OK);

    /* Category of the requested object */
    static const uint8_t categories[][2] = {{0x02, '1'}, {0x03, '2'}, {0x7F, '2'}, {0x80, '3'}};

    for (size_t i = 0; i < sizeof categories / sizeof categories[0]; ++i) {
        uint8_t frame[20];

        pl_modbus_client_reset(&client);
        PL_CHECK(pl_modbus_client_read_device_identification(&client, 17u, categories[i][0], text,
                                                             sizeof text));
        PL_CHECK_EQ(poll_after(0u), PL_MODBUS_PENDING);
        PL_CHECK_EQ(drain_client(&client, frame, sizeof frame), 15u);
        PL_CHECK_EQ(frame[8], categories[i][1]);
    }
    pl_modbus_client_reset(&client);

    /* An empty object */
    PL_CHECK(pl_modbus_client_read_device_identification(&client, 17u, 0u, text, 1u));
    send(15u);
    receive(":112B0E0181000001000033\r\n");
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_OK);
    PL_CHECK_EQ(text[0], '\0');
    memcpy(text, "???", sizeof text);

    /* Device identification: 3 characters fit, 4 do not; another object; length beyond the frame */
    static const struct {
        const char        *response;
        pl_modbus_status_t status;
    } objects[] = {
        {":112B0E018100000100034142436A\r\n", PL_MODBUS_OK},
        {":112B0E018100000100044142434425\r\n", PL_MODBUS_ERR_RESPONSE},
        {":112B0E0181000001010141F0\r\n", PL_MODBUS_ERR_RESPONSE},
        {":112B0E0181000001000241F0\r\n", PL_MODBUS_ERR_RESPONSE},
        {":112B0E018100000034\r\n", PL_MODBUS_ERR_RESPONSE},
        {":112B0E0281000001000141F0\r\n", PL_MODBUS_ERR_RESPONSE},
    };

    for (size_t i = 0; i < sizeof objects / sizeof objects[0]; ++i) {
        PL_CHECK(pl_modbus_client_read_device_identification(&client, 17u, 0u, text, sizeof text));
        send(15u);
        receive(objects[i].response);
        PL_CHECK_EQ(poll_after(0u), objects[i].status);
        PL_CHECK(strcmp(text, "ABC") == 0);
    }

    /* Custom function: 3 bytes fit, 4 do not; none in either direction; broadcast */
    PL_CHECK(pl_modbus_client_custom_function(&client, 17u, 0x41u, (const uint8_t *)"\x09", 1u,
                                              response, sizeof response, &len));
    PL_CHECK_EQ(len, 0u);
    send(11u);
    receive(":1141010203A8\r\n");
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_OK);
    PL_CHECK_EQ(len, 3u);
    PL_CHECK_MEM_EQ(response, "\x01\x02\x03", 3u);
    PL_CHECK(pl_modbus_client_custom_function(&client, 17u, 0x41u, NULL, 0u, response,
                                              sizeof response, &len));
    send(9u);
    receive(":114101020304A4\r\n");
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_ERR_RESPONSE);
    PL_CHECK_EQ(len, 0u);
    PL_CHECK(pl_modbus_client_custom_function(&client, 17u, 0x03u, NULL, 0u, NULL, 0u, &len));
    send(9u);
    receive(":1103EC\r\n");
    PL_CHECK_EQ(poll_after(0u), PL_MODBUS_OK);
    PL_CHECK(pl_modbus_client_custom_function(&client, PL_MODBUS_BROADCAST, 0x41u, NULL, 0u, NULL,
                                              0u, &len));
    send(9u);
    PL_CHECK_EQ(poll_after(TURNAROUND_US), PL_MODBUS_OK);
}

static void test_reset(void)
{
    init(&pl_modbus_ascii);

    start_read();
    pl_modbus_client_reset(&client);
    PL_CHECK_EQ(poll_after(TIMEOUT_US), PL_MODBUS_PENDING);
    start_read();
}

int main(void)
{
    test_results();
    test_unused_bits();
    test_gap();
    test_timeout();
    test_broadcast();
    test_tcp();
    test_additional_functions();
    test_reset();
    return PL_CHECK_RESULT();
}
