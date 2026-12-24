/**
 * @file  pl_modbus_client.c
 * @brief Modbus client.
 */
#include "pl_modbus_client.h"
#include "pl_byteorder.h"

#include <assert.h>
#include <string.h>

#define EXCEPTION_FLAG 0x80u

#define COIL_OFF 0x0000u
#define COIL_ON  0xFF00u

/* Kind of a response, and what it contains after the function code */
enum {
    RESPONSE_DATA,           /* bits or registers */
    RESPONSE_ECHO,           /* the start of the request */
    RESPONSE_DIAGNOSTICS,    /* sub-function, data */
    RESPONSE_IDENTIFICATION, /* a list of objects */
    RESPONSE_CUSTOM,         /* any bytes */
};

static bool is_broadcast(const pl_modbus_client_t *client)
{
    return client->channel.framing->serial && client->unit_id == PL_MODBUS_BROADCAST;
}

/* On a serial line, received bytes are only of interest during a request. On a connection, the rest
 * of a late response cannot be discarded. */
static bool is_ready(const pl_modbus_client_t *client)
{
    const pl_modbus_channel_t *ch = &client->channel;

    return !client->active && ch->state == PL_MODBUS_CHANNEL_RECEIVE &&
           (ch->framing->serial || ch->len == 0u);
}

/* Function code, address and a second field of 16 bits are common to all requests. */
static uint8_t *begin(pl_modbus_client_t *client, uint8_t function, uint16_t address,
                      uint16_t field)
{
    uint8_t *pdu = pl_modbus_channel_pdu(&client->channel);

    pdu[0] = function;
    pl_byteorder_put_u16be(pdu + 1u, address);
    pl_byteorder_put_u16be(pdu + 3u, field);
    return pdu;
}

/* echo_len: number of bytes of the request that are repeated in the response. */
static void start(pl_modbus_client_t *client, uint8_t unit_id, uint8_t response, size_t pdu_len,
                  size_t echo_len)
{
    pl_modbus_channel_t *ch = &client->channel;

    assert(echo_len <= sizeof(client->echo));
    memcpy(client->echo, pl_modbus_channel_pdu(ch), echo_len);
    client->echo_len = (uint8_t)echo_len;
    client->response = response;
    client->unit_id = unit_id;
    client->active = true;
    client->restart = true;
    ++client->requests;
    ch->unit_id = unit_id;
    ch->transaction = ++client->transaction;
    pl_modbus_channel_transmit(ch, pdu_len);
}

static bool start_read(pl_modbus_client_t *client, uint8_t unit_id, uint8_t function,
                       uint16_t address, uint16_t count, uint16_t count_max, void *dst)
{
    assert(client != NULL);
    assert(dst != NULL);
    assert(count >= 1u && count <= count_max);
    assert(!client->channel.framing->serial || unit_id != PL_MODBUS_BROADCAST);

    (void)count_max;
    if (!is_ready(client)) {
        return false;
    }
    (void)begin(client, function, address, count);
    client->dst = dst;
    client->count = count;
    start(client, unit_id, RESPONSE_DATA, 5u, 1u);
    return true;
}

static bool start_write(pl_modbus_client_t *client, uint8_t unit_id, uint8_t function,
                        uint16_t address, uint16_t value)
{
    assert(client != NULL);

    if (!is_ready(client)) {
        return false;
    }
    (void)begin(client, function, address, value);
    start(client, unit_id, RESPONSE_ECHO, 5u, 5u);
    return true;
}

bool pl_modbus_client_read_coils(pl_modbus_client_t *client, uint8_t unit_id, uint16_t address,
                                 uint16_t count, uint8_t *bits)
{
    return start_read(client, unit_id, 0x01u, address, count, PL_MODBUS_READ_BITS_MAX, bits);
}

bool pl_modbus_client_read_discrete_inputs(pl_modbus_client_t *client, uint8_t unit_id,
                                           uint16_t address, uint16_t count, uint8_t *bits)
{
    return start_read(client, unit_id, 0x02u, address, count, PL_MODBUS_READ_BITS_MAX, bits);
}

bool pl_modbus_client_read_holding_registers(pl_modbus_client_t *client, uint8_t unit_id,
                                             uint16_t address, uint16_t count, uint16_t *values)
{
    return start_read(client, unit_id, 0x03u, address, count, PL_MODBUS_READ_REGISTERS_MAX, values);
}

bool pl_modbus_client_read_input_registers(pl_modbus_client_t *client, uint8_t unit_id,
                                           uint16_t address, uint16_t count, uint16_t *values)
{
    return start_read(client, unit_id, 0x04u, address, count, PL_MODBUS_READ_REGISTERS_MAX, values);
}

bool pl_modbus_client_write_multiple_coils(pl_modbus_client_t *client, uint8_t unit_id,
                                           uint16_t address, uint16_t count, const uint8_t *bits)
{
    assert(client != NULL);
    assert(bits != NULL);
    assert(count >= 1u && count <= PL_MODBUS_WRITE_BITS_MAX);

    if (!is_ready(client)) {
        return false;
    }

    const size_t bytes = (count + 7u) / 8u;
    uint8_t     *pdu = begin(client, 0x0Fu, address, count);

    pdu[5] = (uint8_t)bytes;
    memcpy(pdu + 6u, bits, bytes);
    if (count % 8u != 0u) {
        pdu[5u + bytes] &= (uint8_t)((1u << (count % 8u)) - 1u);
    }
    start(client, unit_id, RESPONSE_ECHO, 6u + bytes, 5u);
    return true;
}

bool pl_modbus_client_write_multiple_registers(pl_modbus_client_t *client, uint8_t unit_id,
                                               uint16_t address, uint16_t count,
                                               const uint16_t *values)
{
    assert(client != NULL);
    assert(values != NULL);
    assert(count >= 1u && count <= PL_MODBUS_WRITE_REGISTERS_MAX);

    if (!is_ready(client)) {
        return false;
    }

    const size_t bytes = 2u * (size_t)count;
    uint8_t     *pdu = begin(client, 0x10u, address, count);

    pdu[5] = (uint8_t)bytes;
    memcpy(pdu + 6u, values, bytes);
    pl_modbus_registers_to_wire(pdu + 6u, count);
    start(client, unit_id, RESPONSE_ECHO, 6u + bytes, 5u);
    return true;
}

bool pl_modbus_client_write_single_coil(pl_modbus_client_t *client, uint8_t unit_id,
                                        uint16_t address, bool value)
{
    return start_write(client, unit_id, 0x05u, address, value ? COIL_ON : COIL_OFF);
}

bool pl_modbus_client_write_single_register(pl_modbus_client_t *client, uint8_t unit_id,
                                            uint16_t address, uint16_t value)
{
    return start_write(client, unit_id, 0x06u, address, value);
}

bool pl_modbus_client_mask_write_register(pl_modbus_client_t *client, uint8_t unit_id,
                                          uint16_t address, uint16_t and_mask, uint16_t or_mask)
{
    assert(client != NULL);

    if (!is_ready(client)) {
        return false;
    }
    pl_byteorder_put_u16be(begin(client, 0x16u, address, and_mask) + 5u, or_mask);
    start(client, unit_id, RESPONSE_ECHO, 7u, 7u);
    return true;
}

bool pl_modbus_client_read_write_multiple_registers(pl_modbus_client_t *client, uint8_t unit_id,
                                                    uint16_t read_address, uint16_t read_count,
                                                    uint16_t *read_values, uint16_t write_address,
                                                    uint16_t        write_count,
                                                    const uint16_t *write_values)
{
    assert(client != NULL);
    assert(read_values != NULL);
    assert(write_values != NULL);
    assert(read_count >= 1u && read_count <= PL_MODBUS_READ_REGISTERS_MAX);
    assert(write_count >= 1u && write_count <= PL_MODBUS_READ_WRITE_REGISTERS_MAX);
    assert(!client->channel.framing->serial || unit_id != PL_MODBUS_BROADCAST);

    if (!is_ready(client)) {
        return false;
    }

    const size_t bytes = 2u * (size_t)write_count;
    uint8_t     *pdu = begin(client, 0x17u, read_address, read_count);

    pl_byteorder_put_u16be(pdu + 5u, write_address);
    pl_byteorder_put_u16be(pdu + 7u, write_count);
    pdu[9] = (uint8_t)bytes;
    memcpy(pdu + 10u, write_values, bytes);
    pl_modbus_registers_to_wire(pdu + 10u, write_count);
    client->dst = read_values;
    client->count = read_count;
    start(client, unit_id, RESPONSE_DATA, 10u + bytes, 1u);
    return true;
}

bool pl_modbus_client_diagnostics(pl_modbus_client_t *client, uint8_t unit_id,
                                  uint16_t sub_function, uint16_t data, uint16_t *result)
{
    assert(client != NULL);
    assert(!client->channel.framing->serial || unit_id != PL_MODBUS_BROADCAST);

    if (!is_ready(client)) {
        return false;
    }
    (void)begin(client, 0x08u, sub_function, data);
    client->dst = result;
    start(client, unit_id, RESPONSE_DIAGNOSTICS, 5u, 5u);
    return true;
}

bool pl_modbus_client_read_device_identification(pl_modbus_client_t *client, uint8_t unit_id,
                                                 uint8_t object_id, char *text, size_t size)
{
    assert(client != NULL);
    assert(text != NULL);
    assert(size >= 1u);
    assert(!client->channel.framing->serial || unit_id != PL_MODBUS_BROADCAST);

    if (!is_ready(client)) {
        return false;
    }

    uint8_t *pdu = pl_modbus_channel_pdu(&client->channel);

    /* Stream access to the category of the object, starting with it. Individual access is optional
     * for a server (AP 6.21). */
    pdu[0] = 0x2Bu;
    pdu[1] = 0x0Eu;
    pdu[2] = object_id <= 0x02u ? 1u : object_id <= 0x7Fu ? 2u : 3u;
    pdu[3] = object_id;
    client->dst = text;
    client->count =
        (uint16_t)(size <= PL_MODBUS_OBJECT_LENGTH_MAX ? size : PL_MODBUS_OBJECT_LENGTH_MAX + 1u);
    start(client, unit_id, RESPONSE_IDENTIFICATION, 4u, 4u);
    return true;
}

bool pl_modbus_client_custom_function(pl_modbus_client_t *client, uint8_t unit_id, uint8_t function,
                                      const uint8_t *data, size_t len, uint8_t *response,
                                      size_t size, size_t *response_len)
{
    assert(client != NULL);
    assert(function >= 1u && function < EXCEPTION_FLAG);
    assert(data != NULL || len == 0u);
    assert(len <= PL_MODBUS_DATA_MAX);
    assert(response != NULL || size == 0u);
    assert(response_len != NULL);

    if (!is_ready(client)) {
        return false;
    }

    uint8_t *pdu = pl_modbus_channel_pdu(&client->channel);

    pdu[0] = function;
    if (len != 0u) {
        memcpy(pdu + 1u, data, len);
    }
    client->dst = response;
    client->count = (uint16_t)(size <= PL_MODBUS_DATA_MAX ? size : PL_MODBUS_DATA_MAX);
    client->response_len = response_len;
    *response_len = 0u;
    start(client, unit_id, RESPONSE_CUSTOM, 1u + len, 1u);
    return true;
}

/* Releases a frame that is not the response to the active request, such as a late response. */
static void skip_other(pl_modbus_client_t *client)
{
    pl_modbus_channel_t *ch = &client->channel;

    if (ch->state != PL_MODBUS_CHANNEL_FRAME) {
        return;
    }

    const uint8_t function = pl_modbus_channel_pdu(ch)[0] & (uint8_t)~EXCEPTION_FLAG;

    /* On a connection, the transaction identifier is sufficient, and the unit of a server that is
     * addressed by its IP address is not significant (TCP 4.4.1.3). */
    const bool matches = ch->framing->serial ? ch->unit_id == client->unit_id
                                             : ch->transaction == client->transaction;

    if (!client->active || is_broadcast(client) || !matches || function != client->echo[0]) {
        ++client->unexpected;
        pl_modbus_channel_receive(ch);
    }
}

/* Stores the data of a read response. Returns false if its size is wrong. */
static bool store(const pl_modbus_client_t *client, uint8_t *pdu, size_t len)
{
    const bool   registers = client->echo[0] >= 0x03u;
    const size_t bytes = registers ? 2u * (size_t)client->count : (client->count + 7u) / 8u;

    if (len != 2u + bytes || pdu[1] != bytes) {
        return false;
    }
    if (registers) {
        (void)pl_modbus_registers_to_host(pdu + 2u, client->count);
    } else if (client->count % 8u != 0u) {
        pdu[1u + bytes] &= (uint8_t)((1u << (client->count % 8u)) - 1u);
    }
    memcpy(client->dst, pdu + 2u, bytes);
    return true;
}

static bool store_diagnostics(const pl_modbus_client_t *client, const uint8_t *pdu, size_t len)
{
    /* Function code and sub-function, for the echo of data also the data */
    const uint16_t sub_function = pl_byteorder_get_u16be(client->echo + 1u);
    const size_t   repeated = sub_function == PL_MODBUS_DIAGNOSTIC_QUERY_DATA ? 5u : 3u;

    if (len != 5u || memcmp(pdu, client->echo, repeated) != 0) {
        return false;
    }
    if (client->dst != NULL) {
        *(uint16_t *)client->dst = pl_byteorder_get_u16be(pdu + 3u);
    }
    return true;
}

/* The requested object is the first one of the response. */
static bool store_object(const pl_modbus_client_t *client, const uint8_t *pdu, size_t len)
{
    char *text = client->dst;

    if (len < 9u || memcmp(pdu, client->echo, 3u) != 0 || pdu[6] == 0u ||
        pdu[7] != client->echo[3] || len < 9u + (size_t)pdu[8] || pdu[8] >= client->count) {
        return false;
    }
    memcpy(text, pdu + 9u, pdu[8]);
    text[pdu[8]] = '\0';
    return true;
}

static bool store_custom(const pl_modbus_client_t *client, const uint8_t *pdu, size_t len)
{
    const size_t data_len = len - 1u;

    if (data_len > client->count) {
        return false;
    }
    if (data_len != 0u) {
        memcpy(client->dst, pdu + 1u, data_len);
    }
    *client->response_len = data_len;
    return true;
}

/* Checks a response and stores its data. Returns false if it does not match the request. */
static bool accept(const pl_modbus_client_t *client, uint8_t *pdu, size_t len)
{
    switch (client->response) {
    case RESPONSE_DATA:
        return store(client, pdu, len);
    case RESPONSE_DIAGNOSTICS:
        return store_diagnostics(client, pdu, len);
    case RESPONSE_IDENTIFICATION:
        return store_object(client, pdu, len);
    case RESPONSE_CUSTOM:
        return store_custom(client, pdu, len);
    default: /* RESPONSE_ECHO */
        return len == client->echo_len && memcmp(pdu, client->echo, len) == 0;
    }
}

static pl_modbus_status_t process(pl_modbus_client_t *client)
{
    uint8_t     *pdu = pl_modbus_channel_pdu(&client->channel);
    const size_t len = client->channel.pdu_len;

    if ((pdu[0] & EXCEPTION_FLAG) != 0u) {
        if (len != 2u) {
            return PL_MODBUS_ERR_RESPONSE;
        }
        client->exception = (pl_modbus_exception_t)pdu[1];
        return PL_MODBUS_ERR_EXCEPTION;
    }
    return accept(client, pdu, len) ? PL_MODBUS_OK : PL_MODBUS_ERR_RESPONSE;
}

/* Result of an active request without a response. */
static pl_modbus_status_t check_time(pl_modbus_client_t *client, uint32_t now_us)
{
    pl_modbus_channel_t *ch = &client->channel;
    const uint32_t       elapsed_us = now_us - client->since_us;
    const bool           sending =
        ch->state == PL_MODBUS_CHANNEL_WAIT || ch->state == PL_MODBUS_CHANNEL_TRANSMIT;

    if (ch->state == PL_MODBUS_CHANNEL_FAULT) {
        return PL_MODBUS_ERR_FAULT;
    }
    if (is_broadcast(client) && !sending) {
        return elapsed_us >= client->turnaround_delay_us ? PL_MODBUS_OK : PL_MODBUS_PENDING;
    }
    if (elapsed_us < client->response_timeout_us) {
        return PL_MODBUS_PENDING;
    }
    if (sending) {
        pl_modbus_channel_abort(ch);
    }
    return PL_MODBUS_ERR_TIMEOUT;
}

void pl_modbus_client_init(pl_modbus_client_t *client, const pl_modbus_client_config_t *config)
{
    assert(client != NULL);
    assert(config != NULL);

    *client = (pl_modbus_client_t){
        .response_timeout_us = config->response_timeout_us,
        .turnaround_delay_us = config->turnaround_delay_us,
    };
    pl_modbus_channel_init(&client->channel, config->framing, config->buffer, config->buffer_size);
    client->channel.byte_timeout_us = config->byte_timeout_us;
    client->channel.interframe_delay_us = config->interframe_delay_us;
}

size_t pl_modbus_client_reserve(pl_modbus_client_t *client, uint8_t **dst)
{
    assert(client != NULL);
    assert(dst != NULL);
    return pl_modbus_channel_reserve(&client->channel, dst);
}

void pl_modbus_client_commit(pl_modbus_client_t *client, size_t len)
{
    assert(client != NULL);
    pl_modbus_channel_commit(&client->channel, len);
    skip_other(client);
}

pl_modbus_status_t pl_modbus_client_poll(pl_modbus_client_t *client, uint32_t now_us)
{
    assert(client != NULL);

    pl_modbus_channel_t *ch = &client->channel;
    pl_modbus_status_t   status = PL_MODBUS_PENDING;

    if (client->restart) {
        client->restart = false;
        client->since_us = now_us;
    }
    pl_modbus_channel_poll(ch, now_us);
    skip_other(client);
    if (ch->state == PL_MODBUS_CHANNEL_FRAME) {
        status = process(client);
        pl_modbus_channel_receive(ch);
    } else if (client->active) {
        status = check_time(client, now_us);
    }
    if (status != PL_MODBUS_PENDING) {
        client->active = false;
    }
    return status;
}

pl_modbus_exception_t pl_modbus_client_exception(const pl_modbus_client_t *client)
{
    assert(client != NULL);
    return client->exception;
}

size_t pl_modbus_client_peek(const pl_modbus_client_t *client, const uint8_t **src)
{
    assert(client != NULL);
    assert(src != NULL);
    return pl_modbus_channel_peek(&client->channel, src);
}

void pl_modbus_client_consume(pl_modbus_client_t *client, size_t len)
{
    assert(client != NULL);
    pl_modbus_channel_consume(&client->channel, len);
    client->restart = client->restart || len != 0u;
}

bool pl_modbus_client_fault(const pl_modbus_client_t *client)
{
    assert(client != NULL);
    return client->channel.state == PL_MODBUS_CHANNEL_FAULT;
}

void pl_modbus_client_reset(pl_modbus_client_t *client)
{
    assert(client != NULL);
    client->active = false;
    pl_modbus_channel_reset(&client->channel);
}

void pl_modbus_client_stats(const pl_modbus_client_t *client, pl_modbus_client_stats_t *stats)
{
    assert(client != NULL);
    assert(stats != NULL);
    *stats = (pl_modbus_client_stats_t){
        .requests = client->requests,
        .bus_errors = client->channel.errors,
        .unexpected = client->unexpected,
    };
}
