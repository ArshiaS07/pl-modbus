/**
 * @file  test_pl_modbus_exchanges.c
 * @brief Server and client with the requests and responses in vectors/exchanges.txt.
 */
#include "pl_byteorder.h"
#include "pl_check.h"
#include "test_support.h"
#include "test_vectors.h"

#include <stdio.h>

#define UNIT       17u
#define PDU_SIZE   64u
#define FRAME_SIZE 128u

static const uint8_t text[] = {
#include "exchanges.inc"
};

static uint16_t           buffer[PL_MODBUS_ASCII_BUFFER_WORDS];
static pl_modbus_server_t server;
static pl_modbus_client_t client;
static tables_t           tables;
static char               object_texts[3][32];
static pl_modbus_object_t objects[3];

typedef struct {
    uint8_t data[FRAME_SIZE];
    size_t  len;
} bytes_t;

/* The contents of the current exchange. */
static bytes_t request_pdu;
static bytes_t response_pdu;
static bytes_t request;
static bytes_t response;

static void set_table(reader_t *r)
{
    uint8_t data[PDU_SIZE] = {0};
    uint8_t address_bytes[2] = {0};

    const bool coils = accept_word(r, "coils");
    const bool inputs = accept_word(r, "discrete_inputs");
    const bool holding = accept_word(r, "holding_registers");

    if (!coils && !inputs && !holding) {
        PL_CHECK(accept_word(r, "input_registers"));
    }
    PL_CHECK_EQ(next_bytes(r, address_bytes, sizeof address_bytes), 2u);

    const uint16_t address = pl_byteorder_get_u16be(address_bytes);
    const size_t   len = next_bytes(r, data, sizeof data);

    if (coils || inputs) {
        (void)copy_bits(coils ? tables.coils : tables.inputs, address, data, 0u, address,
                        (uint16_t)(8u * len));
        return;
    }
    for (size_t i = 0; i < len / 2u; ++i) {
        (holding ? tables.holding : tables.input_registers)[address + i] =
            pl_byteorder_get_u16be(data + 2u * i);
    }
}

static void set_object(reader_t *r)
{
    uint8_t id = 0u;

    PL_CHECK_EQ(next_bytes(r, &id, 1u), 1u);
    PL_CHECK(id < 3u);
    id %= 3u;

    const size_t len = next_bytes(r, (uint8_t *)object_texts[id], sizeof object_texts[id] - 1u);

    object_texts[id][len] = '\0';
    objects[id] = (pl_modbus_object_t){.id = id, .value = object_texts[id]};
}

static void next_frame(reader_t *r, const pl_modbus_framing_t *framing, bytes_t *frame)
{
    if (framing != &pl_modbus_ascii) {
        frame->len = next_bytes(r, frame->data, sizeof frame->data);
        return;
    }
    frame->len = next_text(r, frame->data, sizeof frame->data - 2u);
    frame->data[frame->len] = '\r';
    frame->data[frame->len + 1u] = '\n';
    frame->len += 2u;
}

static void check_server(const pl_modbus_framing_t *framing)
{
    uint8_t reply[2u * FRAME_SIZE] = {0};

    pl_modbus_server_init(&server, &(pl_modbus_server_config_t){
                                       .framing = framing,
                                       .buffer = buffer,
                                       .buffer_size = sizeof buffer,
                                       .byte_timeout_us = 1000u,
                                       .unit_id = UNIT,
                                       .ops = &table_ops,
                                       .ctx = &tables,
                                       .objects = objects[2].value != NULL ? objects : NULL,
                                       .object_count = 3u,
                                   });
    PL_CHECK_EQ(feed_server(&server, request.data, request.len, FRAME_SIZE), request.len);
    pl_modbus_server_poll(&server, 0u);
    PL_CHECK_EQ(drain_server(&server, reply, sizeof reply), response.len);
    PL_CHECK_MEM_EQ(reply, response.data, response.len);
}

/* Calls the function of the client for the request. */
static bool start(uint8_t *bits, uint16_t *values, char *object)
{
    const uint8_t *pdu = request_pdu.data;
    const uint16_t address = pl_byteorder_get_u16be(pdu + 1u);
    const uint16_t field = pl_byteorder_get_u16be(pdu + 3u);

    switch (pdu[0]) {
    case 0x01u:
        return pl_modbus_client_read_coils(&client, UNIT, address, field, bits);
    case 0x02u:
        return pl_modbus_client_read_discrete_inputs(&client, UNIT, address, field, bits);
    case 0x03u:
        return pl_modbus_client_read_holding_registers(&client, UNIT, address, field, values);
    case 0x04u:
        return pl_modbus_client_read_input_registers(&client, UNIT, address, field, values);
    case 0x05u:
        return pl_modbus_client_write_single_coil(&client, UNIT, address, field != 0u);
    case 0x06u:
        return pl_modbus_client_write_single_register(&client, UNIT, address, field);
    case 0x0Fu:
        return pl_modbus_client_write_multiple_coils(&client, UNIT, address, field, pdu + 6u);
    case 0x10u:
        values[0] = pl_byteorder_get_u16be(pdu + 6u);
        values[1] = pl_byteorder_get_u16be(pdu + 8u);
        return pl_modbus_client_write_multiple_registers(&client, UNIT, address, field, values);
    case 0x16u:
        return pl_modbus_client_mask_write_register(&client, UNIT, address, field,
                                                    pl_byteorder_get_u16be(pdu + 5u));
    case 0x08u:
        return pl_modbus_client_diagnostics(&client, UNIT, address, field, values);
    case 0x17u:
        for (size_t i = 0; i < 3u; ++i) {
            values[i] = pl_byteorder_get_u16be(pdu + 10u + 2u * i);
        }
        return pl_modbus_client_read_write_multiple_registers(
            &client, UNIT, address, field, values, pl_byteorder_get_u16be(pdu + 5u),
            pl_byteorder_get_u16be(pdu + 7u), values);
    case 0x2Bu:
        return pl_modbus_client_read_device_identification(&client, UNIT, pdu[3], object,
                                                           sizeof object_texts[0]);
    default:
        return false;
    }
}

static void check_client(const pl_modbus_framing_t *framing)
{
    const uint8_t function = response_pdu.data[0];
    uint8_t       frame[2u * FRAME_SIZE] = {0};
    uint8_t       bits[PDU_SIZE] = {0};
    uint16_t      values[PDU_SIZE] = {0};
    char          object[sizeof object_texts[0]] = {0};

    pl_modbus_client_init(&client, &(pl_modbus_client_config_t){
                                       .framing = framing,
                                       .buffer = buffer,
                                       .buffer_size = sizeof buffer,
                                       .byte_timeout_us = 1000u,
                                       .response_timeout_us = 1000u,
                                   });
    PL_CHECK(start(bits, values, object));
    PL_CHECK_EQ(pl_modbus_client_poll(&client, 0u), PL_MODBUS_PENDING);
    PL_CHECK_EQ(drain_client(&client, frame, sizeof frame), request.len);
    PL_CHECK_MEM_EQ(frame, request.data, request.len);
    PL_CHECK_EQ(feed_client(&client, response.data, response.len, FRAME_SIZE), response.len);

    if (function >= 0x80u) {
        PL_CHECK_EQ(pl_modbus_client_poll(&client, 0u), PL_MODBUS_ERR_EXCEPTION);
        PL_CHECK_EQ(pl_modbus_client_exception(&client), response_pdu.data[1]);
        return;
    }
    PL_CHECK_EQ(pl_modbus_client_poll(&client, 0u), PL_MODBUS_OK);
    if (function <= 0x02u) {
        PL_CHECK_MEM_EQ(bits, response_pdu.data + 2u, response_pdu.data[1]);
    } else if (function == 0x08u) {
        PL_CHECK_EQ(values[0], pl_byteorder_get_u16be(response_pdu.data + 3u));
    } else if (function == 0x2Bu) {
        PL_CHECK(strcmp(object, object_texts[0]) == 0);
    } else if (function <= 0x04u || function == 0x17u) {
        for (size_t i = 0; i < response_pdu.data[1] / 2u; ++i) {
            PL_CHECK_EQ(values[i], pl_byteorder_get_u16be(response_pdu.data + 2u + 2u * i));
        }
    }
}

/* Runs all exchanges in one frame format. Returns their number. */
static size_t check_format(const pl_modbus_framing_t *framing)
{
    reader_t       r = {text, text + sizeof text};
    const uint8_t *name = NULL;
    size_t         name_len = 0u;
    size_t         exchanges = 0u;

    memset(&tables, 0, sizeof tables);
    while (next_line(&r)) {
        if (accept_word(&r, "set")) {
            if (accept_word(&r, "object")) {
                set_object(&r);
            } else {
                set_table(&r);
            }
        } else if (accept_word(&r, "exchange")) {
            name_len = next_word(&r, &name);
            request_pdu.len = next_bytes(&r, request_pdu.data, sizeof request_pdu.data);
            response_pdu.len = next_bytes(&r, response_pdu.data, sizeof response_pdu.data);
        } else if (next_framing(&r) != framing) {
            skip_line(&r);
        } else {
            const int failures = pl_check_failures;

            next_frame(&r, framing, &request);
            next_frame(&r, framing, &response);
            check_server(framing);
            check_client(framing);
            if (pl_check_failures != failures) {
                (void)fprintf(stderr, "  (exchange %.*s)\n", (int)name_len, (const char *)name);
            }
            ++exchanges;
        }
    }
    return exchanges;
}

int main(void)
{
    PL_CHECK_EQ(check_format(&pl_modbus_rtu), 19u);
    PL_CHECK_EQ(check_format(&pl_modbus_ascii), 19u);
    PL_CHECK_EQ(check_format(&pl_modbus_tcp), 18u);
    return PL_CHECK_RESULT();
}
