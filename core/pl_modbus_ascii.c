/**
 * @file  pl_modbus_ascii.c
 * @brief ASCII frames: ':', hexadecimal characters, LRC, CR LF (SL 2.5.2).
 *
 * The characters are received into the buffer and converted in place when the frame is complete.
 * Characters outside a frame are ignored, as specified. They may be a frame whose ':' is damaged:
 * consecutive ones are counted as one error when the next frame starts or the line is silent.
 */
#include "pl_modbus_channel.h"

#define FRAME_MIN 9u /* ':', unit_id, function code, LRC, CR LF */
#define FRAME_MAX 513u

/* Returns the value of a hexadecimal character, or -1. */
static int digit_value(uint8_t c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    return c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
}

static uint8_t digit(unsigned value)
{
    return (uint8_t)(value < 10u ? '0' + value : 'A' + value - 10u);
}

/* Two's complement of the sum (SL 2.5.2.2). Including a valid LRC, the result is 0. */
static uint8_t lrc(const uint8_t *data, size_t len)
{
    unsigned sum = 0u;

    for (size_t i = 0; i < len; ++i) {
        sum += data[i];
    }
    return (uint8_t)(0u - sum);
}

/* Converts the characters after ':' to bytes at the start of the frame. */
static bool decode(uint8_t *frame, size_t bytes)
{
    for (size_t i = 0; i < bytes; ++i) {
        const int high = digit_value(frame[1u + 2u * i]);
        const int low = digit_value(frame[2u + 2u * i]);

        if (high < 0 || low < 0) {
            return false;
        }
        frame[i] = (uint8_t)(high * 16 + low);
    }
    return true;
}

static size_t ascii_missing(const pl_modbus_channel_t *ch)
{
    (void)ch;
    return 1u;
}

static pl_modbus_parse_t ascii_parse(pl_modbus_channel_t *ch, bool silent)
{
    uint8_t      *frame = ch->frame;
    const uint8_t last = frame[ch->len - 1u];

    if (silent) {
        return PL_MODBUS_PARSE_ERROR;
    }
    if (last == ':' && ch->len > 1u) {
        /* A new frame starts. The previous one is incomplete, or its ':' is missing. */
        ++ch->errors;
        frame[0] = last;
        ch->len = 1u;
    }
    if (frame[0] != ':') {
        ch->len = 1u;
        return PL_MODBUS_PARSE_INCOMPLETE;
    }
    if (last != '\n') {
        return ch->len < FRAME_MAX ? PL_MODBUS_PARSE_INCOMPLETE : PL_MODBUS_PARSE_ERROR;
    }

    /* ':', two characters per byte, CR LF */
    const size_t bytes = (ch->len - 3u) / 2u;

    if (ch->len < FRAME_MIN || ch->len % 2u == 0u || frame[ch->len - 2u] != '\r' ||
        !decode(frame, bytes) || lrc(frame, bytes) != 0u) {
        return PL_MODBUS_PARSE_ERROR;
    }
    ch->unit_id = frame[0];
    ch->pdu_len = (uint16_t)(bytes - 2u);
    return PL_MODBUS_PARSE_FRAME;
}

static void ascii_build(pl_modbus_channel_t *ch)
{
    uint8_t     *frame = ch->frame;
    const size_t bytes = (size_t)ch->pdu_len + 2u;

    frame[0] = ch->unit_id;
    frame[bytes - 1u] = lrc(frame, bytes - 1u);
    /* From the end, since the characters occupy the location of the following bytes. */
    for (size_t i = bytes; i-- > 0u;) {
        const uint8_t value = frame[i];

        frame[2u + 2u * i] = digit(value % 16u);
        frame[1u + 2u * i] = digit(value / 16u);
    }
    frame[0] = ':';
    frame[1u + 2u * bytes] = '\r';
    frame[2u + 2u * bytes] = '\n';
    ch->len = (uint16_t)(2u * bytes + 3u);
}

const pl_modbus_framing_t pl_modbus_ascii = {
    .frame_max = FRAME_MAX,
    .pdu_offset = 1u,
    .serial = true,
    .missing = ascii_missing,
    .parse = ascii_parse,
    .build = ascii_build,
};
