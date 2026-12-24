/**
 * @file  pl_modbus_server.c
 * @brief Modbus server.
 *
 * A request is replaced by its response in the buffer of the channel. The order of the checks and
 * the exception codes are those of the state diagrams in AP 6: 01 function code, 03 count and size,
 * 02 address, then the access itself.
 */
#include "pl_modbus_server.h"
#include "pl_byteorder.h"

#include <assert.h>
#include <string.h>

#define EXCEPTION_FLAG 0x80u

#define COIL_OFF 0x0000u
#define COIL_ON  0xFF00u

typedef pl_modbus_exception_t (*read_bits_t)(void *ctx, uint8_t unit_id, uint16_t address,
                                             uint16_t count, uint8_t *bits);
typedef pl_modbus_exception_t (*read_registers_t)(void *ctx, uint8_t unit_id, uint16_t address,
                                                  uint16_t count, uint16_t *values);

/* Request, and after execute() the response without an exception. */
typedef struct {
    uint8_t *data; /* function code and data */
    size_t   len;
    uint8_t  unit_id;
    bool     broadcast;
} pdu_t;

static size_t bytes_of_bits(size_t count)
{
    return (count + 7u) / 8u;
}

static void clear_unused_bits(uint8_t *bits, size_t count)
{
    if (count % 8u != 0u) {
        bits[count / 8u] &= (uint8_t)((1u << (count % 8u)) - 1u);
    }
}

static pl_modbus_exception_t check_block(uint16_t address, uint16_t count, uint16_t count_max)
{
    if (count == 0u || count > count_max) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE;
    }
    return (uint32_t)address + count > 0x10000u ? PL_MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS
                                                : PL_MODBUS_EXCEPTION_NONE;
}

/* 01, 02: address u16, count u16 -> byte count u8, bits */
static pl_modbus_exception_t read_bits(const pl_modbus_server_t *server, read_bits_t read,
                                       pdu_t *pdu)
{
    if (read == NULL || pdu->broadcast) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_FUNCTION;
    }
    if (pdu->len != 5u) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE;
    }

    const uint16_t        address = pl_byteorder_get_u16be(pdu->data + 1u);
    const uint16_t        count = pl_byteorder_get_u16be(pdu->data + 3u);
    const size_t          bytes = bytes_of_bits(count);
    uint8_t              *bits = pdu->data + 2u;
    pl_modbus_exception_t exception = check_block(address, count, PL_MODBUS_READ_BITS_MAX);

    if (exception == PL_MODBUS_EXCEPTION_NONE) {
        memset(bits, 0, bytes);
        exception = read(server->ctx, pdu->unit_id, address, count, bits);
        clear_unused_bits(bits, count);
        pdu->data[1] = (uint8_t)bytes;
        pdu->len = 2u + bytes;
    }
    return exception;
}

/* 03, 04: address u16, count u16 -> byte count u8, registers */
static pl_modbus_exception_t read_registers(const pl_modbus_server_t *server, read_registers_t read,
                                            pdu_t *pdu)
{
    if (read == NULL || pdu->broadcast) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_FUNCTION;
    }
    if (pdu->len != 5u) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE;
    }

    const uint16_t        address = pl_byteorder_get_u16be(pdu->data + 1u);
    const uint16_t        count = pl_byteorder_get_u16be(pdu->data + 3u);
    const size_t          bytes = 2u * (size_t)count;
    uint8_t              *data = pdu->data + 2u;
    pl_modbus_exception_t exception = check_block(address, count, PL_MODBUS_READ_REGISTERS_MAX);

    if (exception == PL_MODBUS_EXCEPTION_NONE) {
        memset(data, 0, bytes);
        exception = read(server->ctx, pdu->unit_id, address, count, (uint16_t *)data);
        pl_modbus_registers_to_wire(data, count);
        pdu->data[1] = (uint8_t)bytes;
        pdu->len = 2u + bytes;
    }
    return exception;
}

/* 05: address u16, value u16 -> the same */
static pl_modbus_exception_t write_single_coil(const pl_modbus_server_t *server, const pdu_t *pdu)
{
    if (server->ops->write_multiple_coils == NULL) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_FUNCTION;
    }
    if (pdu->len != 5u) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE;
    }

    const uint16_t address = pl_byteorder_get_u16be(pdu->data + 1u);
    const uint16_t value = pl_byteorder_get_u16be(pdu->data + 3u);
    const uint8_t  bits = value == COIL_ON ? 1u : 0u;

    if (value != COIL_ON && value != COIL_OFF) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE;
    }
    return server->ops->write_multiple_coils(server->ctx, pdu->unit_id, address, 1u, &bits);
}

/* 06: address u16, value u16 -> the same */
static pl_modbus_exception_t write_single_register(const pl_modbus_server_t *server,
                                                   const pdu_t              *pdu)
{
    if (server->ops->write_multiple_registers == NULL) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_FUNCTION;
    }
    if (pdu->len != 5u) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE;
    }

    const uint16_t address = pl_byteorder_get_u16be(pdu->data + 1u);
    const uint16_t value = pl_byteorder_get_u16be(pdu->data + 3u);

    return server->ops->write_multiple_registers(server->ctx, pdu->unit_id, address, 1u, &value);
}

/* 0F, 10: address u16, count u16, byte count u8, data -> address u16, count u16 */
static pl_modbus_exception_t write_multiple(const pl_modbus_server_t *server, pdu_t *pdu,
                                            bool registers)
{
    if (registers ? server->ops->write_multiple_registers == NULL
                  : server->ops->write_multiple_coils == NULL) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_FUNCTION;
    }
    if (pdu->len < 6u) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE;
    }

    const uint16_t address = pl_byteorder_get_u16be(pdu->data + 1u);
    const uint16_t count = pl_byteorder_get_u16be(pdu->data + 3u);
    const size_t   bytes = registers ? 2u * (size_t)count : bytes_of_bits(count);
    const uint16_t count_max = registers ? PL_MODBUS_WRITE_REGISTERS_MAX : PL_MODBUS_WRITE_BITS_MAX;
    uint8_t       *data = pdu->data + 6u;

    if (pdu->data[5] != bytes || pdu->len != 6u + bytes) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE;
    }

    const pl_modbus_exception_t exception = check_block(address, count, count_max);

    if (exception != PL_MODBUS_EXCEPTION_NONE) {
        return exception;
    }
    pdu->len = 5u;
    if (registers) {
        return server->ops->write_multiple_registers(server->ctx, pdu->unit_id, address, count,
                                                     pl_modbus_registers_to_host(data, count));
    }
    clear_unused_bits(data, count);
    return server->ops->write_multiple_coils(server->ctx, pdu->unit_id, address, count, data);
}

/* 16: address u16, and mask u16, or mask u16 -> the same */
static pl_modbus_exception_t mask_write_register(const pl_modbus_server_t *server, const pdu_t *pdu)
{
    const pl_modbus_server_ops_t *ops = server->ops;

    if (ops->read_holding_registers == NULL || ops->write_multiple_registers == NULL) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_FUNCTION;
    }
    if (pdu->len != 7u) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE;
    }

    const uint16_t address = pl_byteorder_get_u16be(pdu->data + 1u);
    const uint16_t and_mask = pl_byteorder_get_u16be(pdu->data + 3u);
    const uint16_t or_mask = pl_byteorder_get_u16be(pdu->data + 5u);
    uint16_t       value = 0u;

    const pl_modbus_exception_t exception =
        ops->read_holding_registers(server->ctx, pdu->unit_id, address, 1u, &value);

    if (exception != PL_MODBUS_EXCEPTION_NONE) {
        return exception;
    }
    value = (uint16_t)((value & and_mask) | (or_mask & ~and_mask));
    return ops->write_multiple_registers(server->ctx, pdu->unit_id, address, 1u, &value);
}

/* 17: read address u16, read count u16, write address u16, write count u16, byte count u8, registers
 * -> byte count u8, registers */
static pl_modbus_exception_t read_write_multiple_registers(const pl_modbus_server_t *server,
                                                           pdu_t                    *pdu)
{
    if (server->ops->read_write_multiple_registers == NULL || pdu->broadcast) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_FUNCTION;
    }
    if (pdu->len < 10u) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE;
    }

    const uint16_t read_address = pl_byteorder_get_u16be(pdu->data + 1u);
    const uint16_t read_count = pl_byteorder_get_u16be(pdu->data + 3u);
    const uint16_t write_address = pl_byteorder_get_u16be(pdu->data + 5u);
    const uint16_t write_count = pl_byteorder_get_u16be(pdu->data + 7u);
    const size_t   read_bytes = 2u * (size_t)read_count;
    const size_t   write_bytes = 2u * (size_t)write_count;
    uint8_t       *written = pdu->data + 10u;
    uint8_t       *values = pdu->data + 2u;

    const pl_modbus_exception_t read_exception =
        check_block(read_address, read_count, PL_MODBUS_READ_REGISTERS_MAX);
    const pl_modbus_exception_t write_exception =
        check_block(write_address, write_count, PL_MODBUS_READ_WRITE_REGISTERS_MAX);

    if (read_exception == PL_MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE ||
        write_exception == PL_MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE || pdu->data[9] != write_bytes ||
        pdu->len != 10u + write_bytes) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE;
    }
    if (read_exception != PL_MODBUS_EXCEPTION_NONE || write_exception != PL_MODBUS_EXCEPTION_NONE) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS;
    }
    /* The response is shorter than the request up to its registers: they are moved to the location
     * of the registers in the response, which has space for the largest number of both. */
    (void)pl_modbus_registers_to_host(written, write_count);
    memmove(values, written, write_bytes);
    if (read_bytes > write_bytes) {
        memset(values + write_bytes, 0, read_bytes - write_bytes);
    }

    const pl_modbus_exception_t exception = server->ops->read_write_multiple_registers(
        server->ctx, pdu->unit_id, read_address, read_count, write_address, write_count,
        (uint16_t *)values);

    pl_modbus_registers_to_wire(values, read_count);
    pdu->data[1] = (uint8_t)read_bytes;
    pdu->len = 2u + read_bytes;
    return exception;
}

/* All function codes and sub-functions that are not implemented here */
static pl_modbus_exception_t custom_function(const pl_modbus_server_t *server, pdu_t *pdu)
{
    if (server->ops->custom_function == NULL) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_FUNCTION;
    }

    size_t                      len = pdu->len - 1u;
    const pl_modbus_exception_t exception =
        server->ops->custom_function(server->ctx, pdu->unit_id, pdu->data[0], pdu->data + 1u, &len);

    assert(len <= PL_MODBUS_DATA_MAX);
    pdu->len = 1u + len;
    return exception;
}

/* 08: sub-function u16, data -> the same, or sub-function u16, counter u16. Serial line only. */
static pl_modbus_exception_t diagnostics(pl_modbus_server_t *server, pdu_t *pdu)
{
    pl_modbus_channel_t *ch = &server->channel;

    if (!ch->framing->serial) {
        return custom_function(server, pdu);
    }
    if (pdu->len < 3u) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE;
    }

    const uint16_t sub_function = pl_byteorder_get_u16be(pdu->data + 1u);
    uint32_t       counter = 0u;

    if (sub_function == PL_MODBUS_DIAGNOSTIC_QUERY_DATA) {
        /* Any number of 16-bit fields */
        return pdu->len >= 5u && pdu->len % 2u == 1u ? PL_MODBUS_EXCEPTION_NONE
                                                     : PL_MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE;
    }
    if (sub_function < PL_MODBUS_DIAGNOSTIC_CLEAR_COUNTERS ||
        sub_function > PL_MODBUS_DIAGNOSTIC_NO_RESPONSES) {
        return custom_function(server, pdu);
    }
    if (pdu->len != 5u || pl_byteorder_get_u16be(pdu->data + 3u) != 0u) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE;
    }
    switch (sub_function) {
    case PL_MODBUS_DIAGNOSTIC_BUS_MESSAGES:
        counter = ch->frames;
        break;
    case PL_MODBUS_DIAGNOSTIC_BUS_ERRORS:
        counter = ch->errors;
        break;
    case PL_MODBUS_DIAGNOSTIC_EXCEPTIONS:
        counter = server->exceptions;
        break;
    case PL_MODBUS_DIAGNOSTIC_MESSAGES:
        counter = server->messages;
        break;
    case PL_MODBUS_DIAGNOSTIC_NO_RESPONSES:
        counter = server->no_responses;
        break;
    default: /* PL_MODBUS_DIAGNOSTIC_CLEAR_COUNTERS */
        ch->frames = 0u;
        ch->errors = 0u;
        server->messages = 0u;
        server->no_responses = 0u;
        server->exceptions = 0u;
        break;
    }
    pl_byteorder_put_u16be(pdu->data + 3u, (uint16_t)counter);
    return PL_MODBUS_EXCEPTION_NONE;
}

/* Returns the last object of a category (AP 6.21), 1: basic, 2: regular, 3: extended. */
static uint8_t last_object(uint8_t category)
{
    if (category == 1u) {
        return 0x02u;
    }
    return category == 2u ? 0x7Fu : 0xFFu;
}

/* 2B/0E: type u8 = 0E, code u8, object u8
 * -> type u8, code u8, conformity u8, more follows u8, next object u8, count u8,
 *    then for each object: object u8, length u8, value */
static pl_modbus_exception_t read_device_identification(const pl_modbus_server_t *server,
                                                        pdu_t                    *pdu)
{
    const pl_modbus_object_t *objects = server->objects;
    const size_t              count = server->object_count;

    if (pdu->broadcast) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_FUNCTION;
    }

    uint8_t      *data = pdu->data;
    const uint8_t code = data[2];

    if (pdu->len != 4u || code < 1u || code > 4u) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE;
    }

    const bool    individual = code == 4u;
    const uint8_t last = last_object(code);
    const uint8_t highest = objects[count - 1u].id;
    size_t        i = 0u;

    while (i < count && objects[i].id != data[3]) {
        ++i;
    }
    if (individual && i == count) {
        return PL_MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS;
    }
    if (i == count || objects[i].id > last) {
        i = 0u; /* AP 6.21: an unknown object restarts the sequence */
    }
    data[3] = (uint8_t)(0x80u | (highest <= 0x02u ? 1u : highest <= 0x7Fu ? 2u : 3u));
    data[4] = 0u;
    data[5] = 0u;
    data[6] = 0u;
    pdu->len = 7u;
    for (; i < count && objects[i].id <= last && !(individual && data[6] == 1u); ++i) {
        const size_t len = strlen(objects[i].value);

        if (pdu->len + 2u + len > 1u + PL_MODBUS_DATA_MAX) {
            data[4] = 0xFFu;
            data[5] = objects[i].id;
            break;
        }
        data[pdu->len] = objects[i].id;
        data[pdu->len + 1u] = (uint8_t)len;
        memcpy(data + pdu->len + 2u, objects[i].value, len);
        pdu->len += 2u + len;
        ++data[6];
    }
    return PL_MODBUS_EXCEPTION_NONE;
}

static pl_modbus_exception_t execute(pl_modbus_server_t *server, pdu_t *pdu)
{
    switch (pdu->data[0]) {
    case 0x01u:
        return read_bits(server, server->ops->read_coils, pdu);
    case 0x02u:
        return read_bits(server, server->ops->read_discrete_inputs, pdu);
    case 0x03u:
        return read_registers(server, server->ops->read_holding_registers, pdu);
    case 0x04u:
        return read_registers(server, server->ops->read_input_registers, pdu);
    case 0x05u:
        return write_single_coil(server, pdu);
    case 0x06u:
        return write_single_register(server, pdu);
    case 0x0Fu:
        return write_multiple(server, pdu, false);
    case 0x10u:
        return write_multiple(server, pdu, true);
    case 0x16u:
        return mask_write_register(server, pdu);
    case 0x17u:
        return read_write_multiple_registers(server, pdu);
    case 0x08u:
        return diagnostics(server, pdu);
    case 0x2Bu:
        if (server->objects != NULL && pdu->len >= 2u && pdu->data[1] == 0x0Eu) {
            return read_device_identification(server, pdu);
        }
        return custom_function(server, pdu);
    default:
        return custom_function(server, pdu);
    }
}

static void process(pl_modbus_server_t *server)
{
    pl_modbus_channel_t *ch = &server->channel;
    pdu_t                pdu = {
        .data = pl_modbus_channel_pdu(ch),
        .len = ch->pdu_len,
        .unit_id = ch->unit_id,
        .broadcast = ch->framing->serial && ch->unit_id == PL_MODBUS_BROADCAST,
    };
    pl_modbus_exception_t exception;

    /* Counted before the execution (SL 6.1.2): the application may read the counters in it. */
    ++server->messages;
    if (pdu.broadcast) {
        ++server->no_responses;
    }
    exception = execute(server, &pdu);
    if (exception != PL_MODBUS_EXCEPTION_NONE) {
        ++server->exceptions;
        pdu.data[0] |= EXCEPTION_FLAG;
        pdu.data[1] = (uint8_t)exception;
        pdu.len = 2u;
    }
    if (pdu.broadcast) {
        pl_modbus_channel_receive(ch);
    } else {
        pl_modbus_channel_transmit(ch, pdu.len);
    }
}

/* Releases a frame that is not a request to this server. */
static void skip_other(pl_modbus_channel_t *ch)
{
    if (ch->state == PL_MODBUS_CHANNEL_FRAME && ch->framing->serial &&
        ch->unit_id != ch->own_unit_id && ch->unit_id != PL_MODBUS_BROADCAST) {
        pl_modbus_channel_receive(ch);
    }
}

static bool objects_valid(const pl_modbus_object_t *objects, size_t count)
{
    for (size_t i = 0; i < count; ++i) {
        const bool order = i < 3u ? objects[i].id == i : objects[i].id > objects[i - 1u].id;

        if (!order || objects[i].value == NULL ||
            strlen(objects[i].value) > PL_MODBUS_OBJECT_LENGTH_MAX) {
            return false;
        }
    }
    return count >= 3u;
}

void pl_modbus_server_init(pl_modbus_server_t *server, const pl_modbus_server_config_t *config)
{
    assert(server != NULL);
    assert(config != NULL);
    assert(config->framing != NULL);
    assert(config->ops != NULL);
    assert(!config->framing->serial || (config->unit_id >= 1u && config->unit_id <= 247u));
    assert(config->objects == NULL || objects_valid(config->objects, config->object_count));

    (void)objects_valid;
    *server = (pl_modbus_server_t){
        .ops = config->ops,
        .ctx = config->ctx,
        .objects = config->objects,
        .object_count = config->object_count,
    };
    pl_modbus_channel_init(&server->channel, config->framing, config->buffer, config->buffer_size);
    server->channel.byte_timeout_us = config->byte_timeout_us;
    server->channel.interframe_delay_us = config->interframe_delay_us;
    server->channel.own_unit_id = config->unit_id;
    server->channel.server = true;
}

size_t pl_modbus_server_reserve(pl_modbus_server_t *server, uint8_t **dst)
{
    assert(server != NULL);
    assert(dst != NULL);
    return pl_modbus_channel_reserve(&server->channel, dst);
}

void pl_modbus_server_commit(pl_modbus_server_t *server, size_t len)
{
    assert(server != NULL);
    pl_modbus_channel_commit(&server->channel, len);
    skip_other(&server->channel);
}

void pl_modbus_server_poll(pl_modbus_server_t *server, uint32_t now_us)
{
    assert(server != NULL);
    pl_modbus_channel_poll(&server->channel, now_us);
    skip_other(&server->channel);
    if (server->channel.state == PL_MODBUS_CHANNEL_FRAME) {
        process(server);
        /* The silence before the response may already be over. */
        pl_modbus_channel_poll(&server->channel, now_us);
    }
}

size_t pl_modbus_server_peek(const pl_modbus_server_t *server, const uint8_t **src)
{
    assert(server != NULL);
    assert(src != NULL);
    return pl_modbus_channel_peek(&server->channel, src);
}

void pl_modbus_server_consume(pl_modbus_server_t *server, size_t len)
{
    assert(server != NULL);
    pl_modbus_channel_consume(&server->channel, len);
}

bool pl_modbus_server_fault(const pl_modbus_server_t *server)
{
    assert(server != NULL);
    return server->channel.state == PL_MODBUS_CHANNEL_FAULT;
}

void pl_modbus_server_reset(pl_modbus_server_t *server)
{
    assert(server != NULL);
    pl_modbus_channel_reset(&server->channel);
}

void pl_modbus_server_stats(const pl_modbus_server_t *server, pl_modbus_server_stats_t *stats)
{
    assert(server != NULL);
    assert(stats != NULL);
    *stats = (pl_modbus_server_stats_t){
        .bus_messages = server->channel.frames,
        .bus_errors = server->channel.errors,
        .messages = server->messages,
        .no_responses = server->no_responses,
        .exceptions = server->exceptions,
    };
}
