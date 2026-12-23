/**
 * @file  pl_modbus_channel.c
 * @brief Transfer of frames, common to server and client.
 */
#include "pl_modbus_channel.h"
#include "pl_byteorder.h"

#include <assert.h>

/* The frame starts at an odd address, see pl_modbus_channel.h. */
#define FRAME_OFFSET 1u

void pl_modbus_channel_init(pl_modbus_channel_t *ch, const pl_modbus_framing_t *framing,
                            uint16_t *buffer, size_t buffer_size)
{
    assert(framing != NULL);
    assert(buffer != NULL);
    assert(buffer_size >= FRAME_OFFSET + (size_t)framing->frame_max);

    (void)buffer_size;
    *ch = (pl_modbus_channel_t){.framing = framing, .frame = (uint8_t *)buffer + FRAME_OFFSET};
}

void pl_modbus_channel_reset(pl_modbus_channel_t *ch)
{
    ch->other_function = 0u;
    pl_modbus_channel_receive(ch);
}

void pl_modbus_channel_receive(pl_modbus_channel_t *ch)
{
    ch->state = PL_MODBUS_CHANNEL_RECEIVE;
    ch->discarding = false;
    ch->len = 0u;
}

void pl_modbus_channel_transmit(pl_modbus_channel_t *ch, size_t pdu_len)
{
    assert(ch->state == PL_MODBUS_CHANNEL_RECEIVE || ch->state == PL_MODBUS_CHANNEL_FRAME);

    if (ch->state == PL_MODBUS_CHANNEL_RECEIVE && ch->len != 0u) {
        /* The rest of the damaged frame is discarded in state WAIT. */
        ++ch->errors;
        ch->discarding = true;
    }
    ch->pdu_len = (uint16_t)pdu_len;
    ch->framing->build(ch);
    ch->sent = 0u;
    ch->state = PL_MODBUS_CHANNEL_WAIT;
}

void pl_modbus_channel_abort(pl_modbus_channel_t *ch)
{
    const bool fault = !ch->framing->serial && ch->sent != 0u;

    pl_modbus_channel_receive(ch);
    if (fault) {
        ch->state = PL_MODBUS_CHANNEL_FAULT;
    }
}

uint8_t *pl_modbus_channel_pdu(const pl_modbus_channel_t *ch)
{
    return ch->frame + ch->framing->pdu_offset;
}

size_t pl_modbus_channel_reserve(pl_modbus_channel_t *ch, uint8_t **dst)
{
    if (ch->state == PL_MODBUS_CHANNEL_WAIT && ch->framing->serial) {
        *dst = &ch->discarded;
        return sizeof(ch->discarded);
    }
    *dst = ch->frame + ch->len;
    if (ch->state != PL_MODBUS_CHANNEL_RECEIVE) {
        return 0u;
    }
    return ch->discarding ? ch->framing->frame_max : ch->framing->missing(ch);
}

static void examine(pl_modbus_channel_t *ch, bool silent)
{
    switch (ch->framing->parse(ch, silent)) {
    case PL_MODBUS_PARSE_INCOMPLETE:
        break;
    case PL_MODBUS_PARSE_FRAME:
        ++ch->frames;
        ch->state = PL_MODBUS_CHANNEL_FRAME;
        break;
    case PL_MODBUS_PARSE_SKIP:
        pl_modbus_channel_receive(ch);
        break;
    case PL_MODBUS_PARSE_ERROR:
        ++ch->errors;
        pl_modbus_channel_receive(ch);
        break;
    case PL_MODBUS_PARSE_DISCARD:
        ++ch->errors;
        ch->discarding = true;
        ch->len = 0u;
        break;
    case PL_MODBUS_PARSE_FAULT:
        ++ch->errors;
        ch->state = PL_MODBUS_CHANNEL_FAULT;
        break;
    }
}

void pl_modbus_channel_commit(pl_modbus_channel_t *ch, size_t len)
{
    if (len == 0u) {
        return;
    }
    ch->active = true;
    if (ch->discarding) {
        return;
    }
    if (ch->state == PL_MODBUS_CHANNEL_WAIT) {
        ++ch->errors;
        ch->discarding = true;
        return;
    }
    assert(ch->state == PL_MODBUS_CHANNEL_RECEIVE);
    assert(len <= ch->framing->missing(ch));
    ch->len = (uint16_t)(ch->len + len);
    examine(ch, false);
}

void pl_modbus_channel_poll(pl_modbus_channel_t *ch, uint32_t now_us)
{
    if (ch->active) {
        ch->active = false;
        ch->last_us = now_us;
    }

    const uint32_t byte_timeout_us = now_us - ch->last_us;

    if (ch->state == PL_MODBUS_CHANNEL_RECEIVE && byte_timeout_us >= ch->byte_timeout_us) {
        if (ch->discarding) {
            pl_modbus_channel_receive(ch);
        } else if (ch->len != 0u) {
            examine(ch, true);
        }
    } else if (ch->state == PL_MODBUS_CHANNEL_WAIT && byte_timeout_us >= ch->interframe_delay_us) {
        ch->state = PL_MODBUS_CHANNEL_TRANSMIT;
    }
}

size_t pl_modbus_channel_peek(const pl_modbus_channel_t *ch, const uint8_t **src)
{
    *src = ch->frame + ch->sent;
    return ch->state == PL_MODBUS_CHANNEL_TRANSMIT ? (size_t)(ch->len - ch->sent) : 0u;
}

void pl_modbus_channel_consume(pl_modbus_channel_t *ch, size_t len)
{
    if (len == 0u) {
        return;
    }
    assert(ch->state == PL_MODBUS_CHANNEL_TRANSMIT);
    assert(len <= (size_t)(ch->len - ch->sent));
    ch->active = true;
    ch->sent = (uint16_t)(ch->sent + len);
    if (ch->sent == ch->len) {
        pl_modbus_channel_receive(ch);
    }
}

uint16_t *pl_modbus_registers_to_host(uint8_t *data, size_t count)
{
    uint16_t *values = (uint16_t *)data;

    for (size_t i = 0; i < count; ++i) {
        values[i] = pl_byteorder_get_u16be(data + 2u * i);
    }
    return values;
}

void pl_modbus_registers_to_wire(uint8_t *data, size_t count)
{
    const uint16_t *values = (const uint16_t *)data;

    for (size_t i = 0; i < count; ++i) {
        pl_byteorder_put_u16be(data + 2u * i, values[i]);
    }
}
