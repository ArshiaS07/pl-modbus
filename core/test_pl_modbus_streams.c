/**
 * @file  test_pl_modbus_streams.c
 * @brief Server with the received bytes in vectors/streams.txt, as a whole and byte by byte.
 */
#include "pl_check.h"
#include "test_support.h"
#include "test_vectors.h"

#include <stdio.h>

#define SILENCE_US 1750u
#define PART_SIZE  128u

static const uint8_t text[] = {
#include "streams.inc"
};

static uint16_t           buffer[PL_MODBUS_ASCII_BUFFER_WORDS];
static pl_modbus_server_t server;
static tables_t           tables;
static uint32_t           now_us;

/* Everything the server has transmitted. */
static uint8_t replies[2u * PART_SIZE];
static size_t  replies_len;

static void poll_after(uint32_t us)
{
    now_us += us;
    pl_modbus_server_poll(&server, now_us);
    replies_len += drain_server(&server, replies + replies_len, sizeof replies - replies_len);
}

/* Passes bytes to the server. A response is transmitted before more bytes are accepted. */
static void receive(const uint8_t *src, size_t len, size_t step)
{
    size_t used = 0u;
    size_t n = 0u;

    do {
        n = feed_server(&server, src + used, len - used, step);
        used += n;
        poll_after(0u);
    } while (n != 0u);
    PL_CHECK(used == len || pl_modbus_server_fault(&server));
}

static size_t next_part(reader_t *r, const pl_modbus_framing_t *framing, uint8_t *dst, size_t size)
{
    return framing == &pl_modbus_ascii ? next_text(r, dst, size) : next_bytes(r, dst, size);
}

/* Runs the stream at the position of the reader, which is after its name. */
static void check_stream(reader_t *r, size_t step)
{
    const pl_modbus_framing_t *framing = next_framing(r);
    pl_modbus_server_stats_t   stats;
    uint8_t                    part[PART_SIZE];
    uint8_t                    expected[2u * PART_SIZE];
    size_t                     expected_len = 0u;

    pl_modbus_server_init(&server, &(pl_modbus_server_config_t){
                                       .framing = framing,
                                       .buffer = buffer,
                                       .buffer_size = sizeof buffer,
                                       .byte_timeout_us = SILENCE_US,
                                       .unit_id = 17u,
                                       .ops = &table_ops,
                                       .ctx = &tables,
                                   });
    memset(&tables, 0, sizeof tables);
    tables.holding[1] = 0xABCDu;
    replies_len = 0u;

    const uint32_t messages = next_number(r);
    const uint32_t bus_messages = next_number(r);
    const uint32_t bus_errors = next_number(r);
    const bool     fault = accept_word(r, "fault");

    if (!fault && !accept_word(r, "-")) {
        expected_len = next_part(r, framing, expected, sizeof expected);
    }
    while (r->pos < r->end && *r->pos != '\n') {
        if (accept_word(r, "-")) {
            poll_after(SILENCE_US);
        } else {
            const size_t len = next_part(r, framing, part, sizeof part);

            receive(part, len, step);
        }
    }
    poll_after(SILENCE_US);

    pl_modbus_server_stats(&server, &stats);
    PL_CHECK_EQ(stats.messages, messages);
    PL_CHECK_EQ(stats.bus_messages, bus_messages);
    PL_CHECK_EQ(stats.bus_errors, bus_errors);
    PL_CHECK_EQ(pl_modbus_server_fault(&server), fault);
    PL_CHECK_EQ(replies_len, expected_len);
    PL_CHECK_MEM_EQ(replies, expected, expected_len);
}

int main(void)
{
    static const size_t steps[] = {1u, PART_SIZE};
    reader_t            r = {text, text + sizeof text};
    size_t              streams = 0u;

    while (next_line(&r)) {
        const int      failures = pl_check_failures;
        const uint8_t *name = NULL;
        const size_t   name_len = next_word(&r, &name);

        for (size_t i = 0; i < sizeof steps / sizeof steps[0]; ++i) {
            reader_t stream = r;

            check_stream(&stream, steps[i]);
        }
        skip_line(&r);
        if (pl_check_failures != failures) {
            (void)fprintf(stderr, "  (stream %.*s)\n", (int)name_len, (const char *)name);
        }
        ++streams;
    }
    PL_CHECK_EQ(streams, 48u);
    return PL_CHECK_RESULT();
}
