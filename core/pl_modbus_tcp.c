/**
 * @file  pl_modbus_tcp.c
 * @brief Frames on a TCP connection: MBAP header, protocol data unit (TCP 3.1.3).
 *
 *   transaction u16 | protocol u16 = 0 | length u16 | unit u8 | protocol data unit
 *
 * The length includes the unit. All fields are big-endian.
 */
#include "pl_byteorder.h"
#include "pl_modbus_channel.h"

#define LENGTH_AT   4u
#define UNIT_AT     6u
#define HEADER_SIZE 7u
#define LENGTH_MIN  2u   /* unit, function code */
#define LENGTH_MAX  254u /* unit, protocol data unit of 253 bytes */

static size_t tcp_missing(const pl_modbus_channel_t *ch)
{
    const size_t size = ch->len < HEADER_SIZE
                            ? HEADER_SIZE
                            : UNIT_AT + (size_t)pl_byteorder_get_u16be(ch->frame + LENGTH_AT);

    return size - ch->len;
}

static pl_modbus_parse_t tcp_parse(pl_modbus_channel_t *ch, bool silent)
{
    if (silent) {
        /* If the rest of the frame arrives later, it cannot be distinguished from a new frame. */
        return PL_MODBUS_PARSE_FAULT;
    }
    if (ch->len < HEADER_SIZE) {
        return PL_MODBUS_PARSE_INCOMPLETE;
    }

    const uint16_t protocol = pl_byteorder_get_u16be(ch->frame + 2u);
    const uint16_t length = pl_byteorder_get_u16be(ch->frame + LENGTH_AT);

    if (protocol != 0u || length < LENGTH_MIN || length > LENGTH_MAX) {
        return PL_MODBUS_PARSE_FAULT;
    }
    if (ch->len < UNIT_AT + length) {
        return PL_MODBUS_PARSE_INCOMPLETE;
    }
    ch->transaction = pl_byteorder_get_u16be(ch->frame);
    ch->unit_id = ch->frame[UNIT_AT];
    ch->pdu_len = (uint16_t)(length - 1u);
    return PL_MODBUS_PARSE_FRAME;
}

static void tcp_build(pl_modbus_channel_t *ch)
{
    pl_byteorder_put_u16be(ch->frame, ch->transaction);
    pl_byteorder_put_u16be(ch->frame + 2u, 0u);
    pl_byteorder_put_u16be(ch->frame + LENGTH_AT, (uint16_t)(ch->pdu_len + 1u));
    ch->frame[UNIT_AT] = ch->unit_id;
    ch->len = (uint16_t)(HEADER_SIZE + ch->pdu_len);
}

const pl_modbus_framing_t pl_modbus_tcp = {
    .frame_max = UNIT_AT + LENGTH_MAX,
    .pdu_offset = HEADER_SIZE,
    .serial = false,
    .missing = tcp_missing,
    .parse = tcp_parse,
    .build = tcp_build,
};
