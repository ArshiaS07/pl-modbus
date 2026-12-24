/**
 * @file  test_pl_modbus_rtu.c
 * @brief RTU: end of a frame, silence, damaged frames, and frames of other servers.
 */
#include "pl_check.h"
#include "pl_crc.h"
#include "test_support.h"

#define SILENCE_US 1750u
#define OWN_UNIT   17u
#define OTHER_UNIT 18u

static uint16_t                 buffer[PL_MODBUS_RTU_BUFFER_WORDS];
static pl_modbus_server_t       server;
static pl_modbus_server_stats_t stats;
static tables_t                 tables;
static uint32_t                 now_us;

static void init(void)
{
    memset(&tables, 0, sizeof tables);
    pl_modbus_server_init(&server, &(pl_modbus_server_config_t){
                                       .framing = &pl_modbus_rtu,
                                       .buffer = buffer,
                                       .buffer_size = sizeof buffer,
                                       .byte_timeout_us = SILENCE_US,
                                       .interframe_delay_us = SILENCE_US,
                                       .unit_id = OWN_UNIT,
                                       .ops = &table_ops,
                                       .ctx = &tables,
                                   });
    now_us = UINT32_MAX - 3000u; /* the time overflows during each test */
}

/* Appends a frame with its CRC to dst and returns the new length. */
static size_t append(uint8_t *dst, size_t len, const uint8_t *src, size_t src_len)
{
    memcpy(dst + len, src, src_len);

    const uint16_t crc = (uint16_t)pl_crc_compute(&pl_crc_16_modbus, src, src_len);

    dst[len + src_len] = (uint8_t)crc;
    dst[len + src_len + 1u] = (uint8_t)(crc >> 8);
    return len + src_len + 2u;
}

#define APPEND(dst, len, ...)                                                                      \
    append(dst, len, (const uint8_t[]){__VA_ARGS__}, sizeof((const uint8_t[]){__VA_ARGS__}))

static void poll_after(uint32_t us)
{
    now_us += us;
    pl_modbus_server_poll(&server, now_us);
}

/* Returns the number of bytes of the response. */
static size_t take_response(void)
{
    uint8_t reply[256];
    size_t  len = drain_server(&server, reply, sizeof reply);

    if (len == 0u) {
        poll_after(SILENCE_US);
        len = drain_server(&server, reply, sizeof reply);
    }
    poll_after(0u);
    return len;
}

static void test_gap(void)
{
    PL_CHECK_EQ(pl_modbus_rtu_interframe_delay_us(5119u), 7522u); /* 7521.0002 */
    PL_CHECK_EQ(pl_modbus_rtu_interframe_delay_us(9600u), 4011u);
    PL_CHECK_EQ(pl_modbus_rtu_interframe_delay_us(10000u), 3850u);
    PL_CHECK_EQ(pl_modbus_rtu_interframe_delay_us(19200u), 2006u);
    PL_CHECK_EQ(pl_modbus_rtu_interframe_delay_us(19201u), 1750u);
    PL_CHECK_EQ(pl_modbus_rtu_interframe_delay_us(115200u), 1750u);
}

/* The request is processed without a silence, for every division into parts. The response starts
 * after the silence. */
static void test_request(void)
{
    uint8_t        frame[8];
    uint8_t        reply[16] = {0};
    const uint8_t *src = NULL;
    uint8_t       *dst = NULL;
    const size_t   len = APPEND(frame, 0u, OWN_UNIT, 0x03, 0x00, 0x05, 0x00, 0x01);

    for (size_t step = 1; step <= sizeof frame; ++step) {
        init();
        tables.holding[5] = 0x1234u;
        PL_CHECK_EQ(feed_server(&server, frame, len, step), len);
        poll_after(0u);
        PL_CHECK_EQ(tables.unit_id, OWN_UNIT);
        poll_after(SILENCE_US - 1u);
        PL_CHECK_EQ(pl_modbus_server_peek(&server, &src), 0u);
        poll_after(1u);
        PL_CHECK_EQ(pl_modbus_server_reserve(&server, &dst), 0u);
        PL_CHECK_EQ(drain_server(&server, reply, 3u), 3u);
        PL_CHECK_EQ(drain_server(&server, reply + 3u, 100u), 4u);
        PL_CHECK_MEM_EQ(reply, ((const uint8_t[]){OWN_UNIT, 0x03, 0x02, 0x12, 0x34}), 5u);
        PL_CHECK_EQ(append((uint8_t[16]){0}, 0u, reply, 5u), 7u);
        PL_CHECK_EQ(pl_crc_compute(&pl_crc_16_modbus, reply, 7u), 0u);
    }
}

/* A frame may be read in parts with pauses of any length, if bytes were added before each poll. */
static void test_silence(void)
{
    uint8_t      frame[8];
    const size_t len = APPEND(frame, 0u, OWN_UNIT, 0x06, 0x00, 0x05, 0x00, 0x01);

    init();
    PL_CHECK_EQ(feed_server(&server, frame, 5u, 100u), 5u);
    poll_after(0u);
    PL_CHECK_EQ(feed_server(&server, frame + 5u, 1u, 100u), 1u);
    poll_after(100u * SILENCE_US);
    PL_CHECK_EQ(feed_server(&server, frame + 6u, 2u, 100u), 2u);
    poll_after(100u * SILENCE_US);
    PL_CHECK_EQ(take_response(), 8u);

    /* A silence discards an incomplete frame. */
    PL_CHECK_EQ(feed_server(&server, frame, 5u, 100u), 5u);
    poll_after(0u);
    poll_after(SILENCE_US);
    PL_CHECK_EQ(feed_server(&server, frame, len, 100u), len);
    poll_after(0u);
    PL_CHECK_EQ(take_response(), 8u);
    pl_modbus_server_stats(&server, &stats);
    PL_CHECK_EQ(stats.messages, 2u);
    PL_CHECK_EQ(stats.bus_errors, 1u);
}

/* After a damaged frame, everything up to the next silence is discarded and counted once. */
static void test_damaged(void)
{
    uint8_t      frame[8];
    const size_t len = APPEND(frame, 0u, OWN_UNIT, 0x06, 0x00, 0x05, 0x00, 0x01);

    for (size_t bit = 0; bit < 8u * len; ++bit) {
        init();
        frame[bit / 8u] ^= (uint8_t)(1u << (bit % 8u));
        (void)feed_server(&server, frame, len, 100u);
        poll_after(0u);
        PL_CHECK_EQ(take_response(), 0u);
        frame[bit / 8u] ^= (uint8_t)(1u << (bit % 8u));
        PL_CHECK_EQ(tables.holding[5], 0u);
        poll_after(SILENCE_US);
        PL_CHECK_EQ(feed_server(&server, frame, len, 100u), len);
        poll_after(0u);
        PL_CHECK_EQ(take_response(), 8u);
        pl_modbus_server_stats(&server, &stats);
        PL_CHECK_EQ(stats.bus_errors, 1u);
        PL_CHECK_EQ(stats.messages, 1u);
    }
}

/* Unknown function codes end with a silence. */
static void test_unknown_function(void)
{
    uint8_t      frame[16];
    const size_t len = APPEND(frame, 0u, OWN_UNIT, 0x41, 1, 2, 3, 4, 5);

    init();
    PL_CHECK_EQ(feed_server(&server, frame, len, 100u), len);
    poll_after(0u);
    PL_CHECK_EQ(server.messages, 0u);
    poll_after(SILENCE_US);
    PL_CHECK_EQ(server.messages, 1u);
    PL_CHECK_EQ(take_response(), 5u);
}

/* A request to this server directly follows traffic of another server, without a silence between
 * the reads. */
static void check_after(const uint8_t *traffic, size_t traffic_len, uint32_t frames)
{
    uint8_t stream[600];

    memcpy(stream, traffic, traffic_len);

    const size_t len = APPEND(stream, traffic_len, OWN_UNIT, 0x06, 0x00, 0x05, 0x00, 0x01);

    for (size_t step = 1; step <= 256u; step = 2u * step) {
        init();
        PL_CHECK_EQ(feed_server(&server, stream, len, step), len);
        poll_after(0u);
        PL_CHECK_EQ(take_response(), 8u);
        pl_modbus_server_stats(&server, &stats);
        PL_CHECK_EQ(stats.bus_errors, 0u);
        PL_CHECK_EQ(stats.bus_messages, frames + 1u);
        PL_CHECK_EQ(stats.messages, 1u);
    }
}

/* Request and response of each function code whose size is known, from the examples in AP 6. */
static void test_other_functions(void)
{
    static const struct {
        uint8_t request_len;
        uint8_t response_len;
        uint8_t request[17];
        uint8_t response[17];
    } pairs[] = {
        {5, 5, {0x01, 0x00, 0x13, 0x00, 0x13}, {0x01, 0x03, 0xCD, 0x6B, 0x05}},
        {5, 5, {0x02, 0x00, 0xC4, 0x00, 0x16}, {0x02, 0x03, 0xAC, 0xDB, 0x35}},
        {5, 4, {0x02, 0x00, 0xC4, 0x00, 0x10}, {0x02, 0x02, 0xAC, 0xDB}},
        {5, 8, {0x03, 0x00, 0x6B, 0x00, 0x03}, {0x03, 0x06, 0x02, 0x2B, 0x00, 0x00, 0x00, 0x64}},
        {5, 4, {0x04, 0x00, 0x08, 0x00, 0x01}, {0x04, 0x02, 0x00, 0x0A}},
        {5, 5, {0x05, 0x00, 0xAC, 0xFF, 0x00}, {0x05, 0x00, 0xAC, 0xFF, 0x00}},
        {5, 5, {0x06, 0x00, 0x01, 0x00, 0x03}, {0x06, 0x00, 0x01, 0x00, 0x03}},
        {1, 2, {0x07}, {0x07, 0x6D}},
        {1, 5, {0x0B}, {0x0B, 0xFF, 0xFF, 0x01, 0x08}},
        {1, 10, {0x0C}, {0x0C, 0x08, 0x00, 0x00, 0x01, 0x08, 0x01, 0x21, 0x20, 0x00}},
        {8, 5, {0x0F, 0x00, 0x13, 0x00, 0x0A, 0x02, 0xCD, 0x01}, {0x0F, 0x00, 0x13, 0x00, 0x0A}},
        {10,
         5,
         {0x10, 0x00, 0x01, 0x00, 0x02, 0x04, 0x00, 0x0A, 0x01, 0x02},
         {0x10, 0x00, 0x01, 0x00, 0x02}},
        {1, 5, {0x11}, {0x11, 0x03, 0x07, 0xFF, 0x01}},
        {9,
         8,
         {0x14, 0x07, 0x06, 0x00, 0x04, 0x00, 0x01, 0x00, 0x02},
         {0x14, 0x06, 0x05, 0x06, 0x0D, 0xFE, 0x00, 0x20}},
        {11,
         11,
         {0x15, 0x09, 0x06, 0x00, 0x04, 0x00, 0x07, 0x00, 0x01, 0x06, 0xAF},
         {0x15, 0x09, 0x06, 0x00, 0x04, 0x00, 0x07, 0x00, 0x01, 0x06, 0xAF}},
        {7,
         7,
         {0x16, 0x00, 0x04, 0x00, 0xF2, 0x00, 0x25},
         {0x16, 0x00, 0x04, 0x00, 0xF2, 0x00, 0x25}},
        {12,
         6,
         {0x17, 0x00, 0x03, 0x00, 0x02, 0x00, 0x0E, 0x00, 0x01, 0x02, 0x00, 0xFF},
         {0x17, 0x04, 0x00, 0xFE, 0x0A, 0xCD}},
        {3, 0, {0x18, 0x04, 0xDE}, {0}},
        {5, 5, {0x08, 0x00, 0x0B, 0x00, 0x00}, {0x08, 0x00, 0x0B, 0x00, 0x02}},
        {4,
         14,
         {0x2B, 0x0E, 0x01, 0x00},
         {0x2B, 0x0E, 0x01, 0x01, 0x00, 0x00, 0x03, 0x00, 0x01, 'V', 0x01, 0x00, 0x02, 0x00}},
        {4, 7, {0x2B, 0x0E, 0x01, 0x00}, {0x2B, 0x0E, 0x01, 0x01, 0x00, 0x00, 0x00}},
    };

    for (size_t i = 0; i < sizeof pairs / sizeof pairs[0]; ++i) {
        uint8_t frame[18] = {OTHER_UNIT};
        uint8_t s[80];

        memcpy(frame + 1u, pairs[i].request, sizeof pairs[i].request);

        const size_t once = append(s, 0u, frame, 1u + pairs[i].request_len);

        check_after(s, once, 1u);
        if (pairs[i].response_len == 0u) {
            continue;
        }

        /* Repeated request. If it is shorter than the response, a silence has to follow. */
        if (frame[1] <= 0x04u || pairs[i].request_len >= pairs[i].response_len) {
            check_after(s, append(s, once, frame, 1u + pairs[i].request_len), 2u);
        }
        init();
        for (uint32_t frames = 1; frames <= 3u; ++frames) {
            PL_CHECK_EQ(feed_server(&server, s, once, 100u), once);
            poll_after(0u);
            poll_after(SILENCE_US);
            PL_CHECK_EQ(server.channel.frames, frames);
        }

        memcpy(frame + 1u, pairs[i].response, sizeof pairs[i].response);

        const size_t len = append(s, once, frame, 1u + pairs[i].response_len);

        check_after(s, len, 2u);
        PL_CHECK_EQ(server.channel.errors, 0u);
        init();
        PL_CHECK_EQ(feed_server(&server, s, once, 100u), once);
        poll_after(0u);
        poll_after(SILENCE_US);
        PL_CHECK_EQ(feed_server(&server, s, once, 100u), once);
        poll_after(0u);
        poll_after(SILENCE_US);
        PL_CHECK_EQ(feed_server(&server, s + once, len - once, 100u), len - once);
        PL_CHECK_EQ(server.channel.frames, 3u);
        PL_CHECK_EQ(server.channel.errors, 0u);
    }
}

/* The address of a read request has the value of the byte count in the response to it. */
static void test_ambiguous_address(void)
{
    uint8_t      s[64];
    const size_t request = APPEND(s, 0u, OTHER_UNIT, 0x03, 0x04, 0x05, 0x00, 0x02);
    const size_t len = APPEND(s, request, OTHER_UNIT, 0x03, 0x04, 0x11, 0x22, 0x33, 0x44);

    init();
    /* Request, the same request after a silence, response */
    PL_CHECK_EQ(feed_server(&server, s, request, 100u), request);
    poll_after(0u);
    poll_after(SILENCE_US);
    PL_CHECK_EQ(feed_server(&server, s, request, 100u), request);
    poll_after(0u);
    poll_after(SILENCE_US);
    PL_CHECK_EQ(server.channel.frames, 2u);
    PL_CHECK_EQ(feed_server(&server, s + request, len - request, 100u), len - request);
    PL_CHECK_EQ(server.channel.frames, 3u);

    /* Requests to this server, after a request to the other server and after each other */
    PL_CHECK_EQ(feed_server(&server, s, request, 100u), request);
    (void)APPEND(s, 0u, OWN_UNIT, 0x03, 0x04, 0x05, 0x00, 0x02);
    for (uint32_t i = 0; i < 3u; ++i) {
        PL_CHECK_EQ(feed_server(&server, s, request, 100u), request);
        poll_after(0u);
        PL_CHECK_EQ(server.messages, i + 1u);
        PL_CHECK_EQ(take_response(), 5u);
    }
    PL_CHECK_EQ(server.channel.errors, 0u);
}

/* Shortest and longest frames, and a size that exceeds the longest one. */
static void test_size(void)
{
    uint8_t frame[256] = {OWN_UNIT, 0x07};
    uint8_t s[300] = {0};

    /* The next byte is not accepted, for every division of the frame into parts. */
    PL_CHECK_EQ(append(s, 0u, frame, 2u), 4u);
    for (size_t part = 0; part <= 4u; ++part) {
        init();
        PL_CHECK_EQ(feed_server(&server, s, part, 100u), part);
        PL_CHECK_EQ(feed_server(&server, s + part, 5u - part, 100u), 4u - part);
        poll_after(0u);
        PL_CHECK_EQ(server.messages, 1u);
        PL_CHECK_EQ(take_response(), 5u);
    }

    /* Size from the content, then unknown function code */
    frame[1] = 0x15u;
    frame[2] = 251u;
    PL_CHECK_EQ(append(s, 0u, frame, 254u), 256u);
    PL_CHECK_EQ(feed_server(&server, s, 256u, 300u), 256u);
    poll_after(0u);
    PL_CHECK_EQ(take_response(), 5u);
    frame[1] = 0x41u;
    PL_CHECK_EQ(append(s, 0u, frame, 254u), 256u);
    PL_CHECK_EQ(feed_server(&server, s, 256u, 300u), 256u);
    poll_after(0u);
    PL_CHECK_EQ(server.messages, 3u);
    PL_CHECK_EQ(take_response(), 5u);
    PL_CHECK_EQ(server.channel.errors, 0u);

    /* Unknown function code with 257 bytes, byte count 255 */
    PL_CHECK_EQ(append(s, 0u, frame, 255u), 257u);
    PL_CHECK_EQ(feed_server(&server, s, 257u, 300u), 257u);
    PL_CHECK_EQ(server.channel.errors, 1u);
    poll_after(0u);
    poll_after(SILENCE_US);
    s[1] = 0x15u;
    s[2] = 255u;
    PL_CHECK_EQ(feed_server(&server, s, sizeof s, 300u), sizeof s);
    PL_CHECK_EQ(server.channel.errors, 2u);
    PL_CHECK_EQ(server.messages, 3u);
}

static void test_other_server(void)
{
    uint8_t s[300];
    size_t  n = 0u;

    /* Read, for each number of registers and each first byte of the data */
    for (unsigned count = 1; count <= 125u; count += 4u) {
        for (unsigned value = 0; value < 256u; value += 5u) {
            uint8_t response[3u + 250u] = {OTHER_UNIT, 0x03, (uint8_t)(2u * count), (uint8_t)value};

            n = APPEND(s, 0u, OTHER_UNIT, 0x03, 0x00, 0x05, 0x00, (uint8_t)count);
            n = append(s, n, response, 3u + 2u * count);
            check_after(s, n, 2u);
        }
    }
    /* Bits */
    n = APPEND(s, 0u, OTHER_UNIT, 0x01, 0x00, 0x05, 0x00, 0x09);
    check_after(s, APPEND(s, n, OTHER_UNIT, 0x01, 0x02, 0xFF, 0x01), 2u);
    /* Exception */
    n = APPEND(s, 0u, OTHER_UNIT, 0x03, 0x00, 0x05, 0x00, 0x01);
    check_after(s, APPEND(s, n, OTHER_UNIT, 0x83, 0x02), 2u);
    /* No response, repeated request */
    n = APPEND(s, 0u, OTHER_UNIT, 0x03, 0x00, 0x05, 0x00, 0x01);
    check_after(s, n, 1u);
    check_after(s, APPEND(s, n, OTHER_UNIT, 0x03, 0x00, 0x05, 0x00, 0x01), 2u);
    n = APPEND(s, 0u, OTHER_UNIT, 0x04, 0x0B, 0x05, 0x00, 0x01);
    check_after(s, APPEND(s, n, OTHER_UNIT, 0x04, 0x0B, 0x05, 0x00, 0x01), 2u);
    /* Write single and multiple, repeated, with response */
    n = APPEND(s, 0u, OTHER_UNIT, 0x06, 0x00, 0x05, 0x00, 0x01);
    check_after(s, APPEND(s, n, OTHER_UNIT, 0x06, 0x00, 0x05, 0x00, 0x01), 2u);
    n = APPEND(s, 0u, OTHER_UNIT, 0x10, 0x00, 0x05, 0x00, 0x01, 0x02, 0x00, 0x01);
    check_after(s, n, 1u);
    n = APPEND(s, n, OTHER_UNIT, 0x10, 0x00, 0x05, 0x00, 0x01, 0x02, 0x00, 0x01);
    check_after(s, n, 2u);
    check_after(s, APPEND(s, n, OTHER_UNIT, 0x10, 0x00, 0x05, 0x00, 0x01), 3u);
}

/* The objects of a device identification exceed a frame. */
static void test_long_identification(void)
{
    uint8_t s[300] = {0};
    size_t  len = APPEND(s, 0u, OTHER_UNIT, 0x2B, 0x0E, 0x01, 0x00);

    memcpy(s + len, (const uint8_t[]){OTHER_UNIT, 0x2B, 0x0E, 1, 1, 0, 0, 2, 0, 244}, 10u);
    s[len + 254u] = 1u;
    s[len + 255u] = 1u;
    init();
    PL_CHECK_EQ(feed_server(&server, s, len + 256u, 100u), len + 256u);
    poll_after(0u);
    poll_after(SILENCE_US);
    PL_CHECK_EQ(server.channel.frames, 1u);
    PL_CHECK_EQ(server.channel.errors, 1u);
    len = APPEND(s, 0u, OWN_UNIT, 0x06, 0x00, 0x05, 0x00, 0x01);
    PL_CHECK_EQ(feed_server(&server, s, len, 100u), len);
    poll_after(0u);
    PL_CHECK_EQ(take_response(), 8u);
}

/* A byte that arrives while a response is due delays the response. */
static void test_byte_before_response(void)
{
    uint8_t      frame[9] = {0};
    const size_t len = APPEND(frame, 0u, OWN_UNIT, 0x06, 0x00, 0x05, 0x00, 0x01);

    init();
    PL_CHECK_EQ(feed_server(&server, frame, len, 100u), len);
    poll_after(0u);
    PL_CHECK_EQ(feed_server(&server, frame + 7u, 2u, 100u), 2u);
    poll_after(SILENCE_US);
    PL_CHECK_EQ(drain_server(&server, frame, 9u), 0u);
    PL_CHECK_EQ(take_response(), 8u);
    pl_modbus_server_stats(&server, &stats);
    PL_CHECK_EQ(stats.bus_errors, 1u);
}

int main(void)
{
    test_gap();
    test_request();
    test_silence();
    test_damaged();
    test_unknown_function();
    test_other_server();
    test_other_functions();
    test_ambiguous_address();
    test_size();
    test_long_identification();
    test_byte_before_response();
    return PL_CHECK_RESULT();
}
