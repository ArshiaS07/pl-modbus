/**
 * @file  pl_modbus_rtu.c
 * @brief RTU frames: unit, protocol data unit, CRC-16 (SL 2.5.1).
 *
 * The end of a frame follows from its content if the function code is known, regardless of the time
 * at which the bytes are read from a receive buffer. All other frames, and damaged ones, end with a
 * silence on the line. The pause of 1.5 characters within a frame is not checked.
 *
 * A server also receives the responses of other servers. A response with 2 registers is one byte
 * longer than a request, and the CRC has no final XOR: if its last byte is 0x00, the first 8 bytes
 * are a valid frame as well. Therefore, both forms are not tried in parallel: the response is
 * expected after a request to another server, otherwise a request. If the other server does not
 * respond and the client repeats the request, both are distinguished by the CRC. This requires a
 * silence after the repeated request if it is shorter than the response (07, 0B, 0C, 11 and 2B).
 */
#include "pl_byteorder.h"
#include "pl_crc.h"
#include "pl_modbus_channel.h"

#define CRC_SIZE  2u
#define FRAME_MIN 4u /* unit, function code, CRC */
#define FRAME_MAX 256u

#define EXCEPTION_FLAG 0x80u

/* Bits of a character on the line: start bit, 8 data bits, parity or stop bit, stop bit. */
#define CHARACTER_BITS 11u

uint32_t pl_modbus_rtu_interframe_delay_us(uint32_t baud)
{
    const uint32_t us_per_half_character = 1000000u * CHARACTER_BITS / 2u;

    /* 3.5 characters are 7 halves; rounded up. */
    return baud > 19200u ? 1750u : (7u * us_per_half_character + baud - 1u) / baud;
}

static bool crc_valid(const uint8_t *frame, size_t len)
{
    return len >= FRAME_MIN && pl_crc_compute(&pl_crc_16_modbus, frame, len - CRC_SIZE) ==
                                   pl_byteorder_get_u16le(frame + len - CRC_SIZE);
}

/* Size of a frame according to its content. */
typedef struct {
    size_t known_at; /* number of received bytes that determine the size */
    size_t size;     /* 0 if not known */
} extent_t;

/* The size is count_at + 1 + byte count + CRC if the byte count is at position count_at. */
static extent_t with_byte_count(const uint8_t *frame, size_t len, size_t count_at)
{
    extent_t e = {.known_at = count_at + 1u};

    if (len > count_at) {
        e.size = count_at + 1u + frame[count_at] + CRC_SIZE;
    }
    return e;
}

static extent_t with_size(size_t size)
{
    return (extent_t){.known_at = FRAME_MIN, .size = size};
}

/* 08: the data has 2 bytes, except for the echo of longer data, which ends with a silence. */
static extent_t diagnostics_extent(const uint8_t *frame, size_t len)
{
    return with_size(len < 8u || (len == 8u && crc_valid(frame, len)) ? 8u : 0u);
}

/* 2B/0E: the response contains a list of objects, each with its length. */
static extent_t identification_extent(const uint8_t *frame, size_t len)
{
    extent_t e = {.known_at = 8u};

    for (size_t i = 0; len >= e.known_at && e.known_at <= FRAME_MAX; ++i) {
        if (i == frame[7]) {
            e.size = e.known_at + CRC_SIZE;
            break;
        }
        /* The identifier and length of an object, then its value */
        if (len < e.known_at + 2u) {
            e.known_at += 2u;
            break;
        }
        e.known_at += 2u + (size_t)frame[e.known_at + 1u];
    }
    if (e.known_at > FRAME_MAX) {
        e.size = e.known_at;
    }
    return e;
}

/* The formats are listed in AP 6. */
static extent_t request_extent(const uint8_t *frame, size_t len)
{
    switch (frame[1]) {
    case 0x01u:
    case 0x02u:
    case 0x03u:
    case 0x04u:
    case 0x05u:
    case 0x06u:
        return with_size(8u);
    case 0x07u:
    case 0x0Bu:
    case 0x0Cu:
    case 0x11u:
        return with_size(4u);
    case 0x0Fu:
    case 0x10u:
        return with_byte_count(frame, len, 6u);
    case 0x14u:
    case 0x15u:
        return with_byte_count(frame, len, 2u);
    case 0x16u:
        return with_size(10u);
    case 0x17u:
        return with_byte_count(frame, len, 10u);
    case 0x18u:
        return with_size(6u);
    case 0x08u:
        return diagnostics_extent(frame, len);
    case 0x2Bu:
        return with_size(frame[2] == 0x0Eu ? 7u : 0u);
    default:
        return with_size(0u);
    }
}

static extent_t response_extent(const uint8_t *frame, size_t len)
{
    if ((frame[1] & EXCEPTION_FLAG) != 0u) {
        return with_size(5u);
    }
    switch (frame[1]) {
    case 0x01u:
    case 0x02u:
    case 0x03u:
    case 0x04u:
    case 0x0Cu:
    case 0x11u:
    case 0x14u:
    case 0x15u:
    case 0x17u:
        return with_byte_count(frame, len, 2u);
    case 0x05u:
    case 0x06u:
    case 0x0Bu:
    case 0x0Fu:
    case 0x10u:
        return with_size(8u);
    case 0x07u:
        return with_size(5u);
    case 0x16u:
        return with_size(10u);
    case 0x08u:
        return diagnostics_extent(frame, len);
    case 0x2Bu:
        return frame[2] == 0x0Eu ? identification_extent(frame, len) : with_size(0u);
    default:
        return with_size(0u);
    }
}

/* Returns true if the frame may be the response to the request that another server has received. If
 * that server does not respond, the client may send the request again. */
static bool is_response_of_other(const pl_modbus_channel_t *ch)
{
    const uint8_t function = ch->frame[1];

    if (ch->other_function == 0u || ch->frame[0] != ch->other_unit_id ||
        (function & (uint8_t)~EXCEPTION_FLAG) != ch->other_function) {
        return false;
    }
    /* In a request, the third byte is the high byte of the address. */
    return function > 0x04u || ch->frame[2] == ch->other_bytes;
}

/* Requires FRAME_MIN bytes. */
static extent_t extent(const pl_modbus_channel_t *ch)
{
    const bool response = !ch->server || is_response_of_other(ch);

    return response ? response_extent(ch->frame, ch->len) : request_extent(ch->frame, ch->len);
}

/* Stores the request if the response of another server follows. */
static void expect_response_of_other(pl_modbus_channel_t *ch)
{
    const uint8_t *frame = ch->frame;
    const bool     response =
        is_response_of_other(ch) && ch->len == response_extent(frame, ch->len).size;

    ch->other_function = 0u;
    if (ch->server && !response && frame[0] != ch->own_unit_id && frame[0] != PL_MODBUS_BROADCAST) {
        ch->other_unit_id = frame[0];
        ch->other_function = frame[1];
        if (frame[1] <= 0x04u && ch->len == 8u) {
            const uint16_t count = pl_byteorder_get_u16be(frame + 4u);

            ch->other_bytes = (uint8_t)(frame[1] <= 0x02u ? (count + 7u) / 8u : 2u * count);
        }
    }
}

static size_t rtu_missing(const pl_modbus_channel_t *ch)
{
    if (ch->len < FRAME_MIN) {
        return FRAME_MIN - ch->len;
    }

    const extent_t e = extent(ch);

    if (ch->len < e.known_at) {
        return e.known_at - ch->len;
    }
    return (e.size != 0u ? e.size : FRAME_MAX) - ch->len;
}

static pl_modbus_parse_t rtu_parse(pl_modbus_channel_t *ch, bool silent)
{
    if (!silent) {
        if (ch->len < FRAME_MIN) {
            return PL_MODBUS_PARSE_INCOMPLETE;
        }

        const extent_t e = extent(ch);

        if (e.size > FRAME_MAX || (e.size != 0u && e.size < ch->len)) {
            return PL_MODBUS_PARSE_DISCARD;
        }
        if (ch->len < e.known_at || ch->len < (e.size != 0u ? e.size : FRAME_MAX)) {
            return PL_MODBUS_PARSE_INCOMPLETE;
        }
    }
    if (!crc_valid(ch->frame, ch->len)) {
        if (!silent && is_response_of_other(ch)) {
            /* Not a response: the request may have been repeated. */
            ch->other_function = 0u;
            return rtu_parse(ch, false);
        }
        return silent ? PL_MODBUS_PARSE_ERROR : PL_MODBUS_PARSE_DISCARD;
    }
    expect_response_of_other(ch);
    ch->unit_id = ch->frame[0];
    ch->pdu_len = (uint16_t)(ch->len - 1u - CRC_SIZE);
    return PL_MODBUS_PARSE_FRAME;
}

static void rtu_build(pl_modbus_channel_t *ch)
{
    const size_t len = 1u + (size_t)ch->pdu_len;

    ch->frame[0] = ch->unit_id;
    pl_byteorder_put_u16le(ch->frame + len,
                           (uint16_t)pl_crc_compute(&pl_crc_16_modbus, ch->frame, len));
    ch->len = (uint16_t)(len + CRC_SIZE);
}

const pl_modbus_framing_t pl_modbus_rtu = {
    .frame_max = FRAME_MAX,
    .pdu_offset = 1u,
    .serial = true,
    .missing = rtu_missing,
    .parse = rtu_parse,
    .build = rtu_build,
};
