/**
 * @file  test_pl_modbus_asserts.c
 * @brief Assertions. The argument selects the case.
 */
#include "pl_check.h"
#include "test_support.h"

#include <stdio.h>

static uint16_t           buffer[PL_MODBUS_RTU_BUFFER_WORDS];
static uint16_t           values[200];
static pl_modbus_server_t server;
static pl_modbus_client_t client;

static void init_server(uint8_t unit_id, size_t buffer_size)
{
    pl_modbus_server_init(&server, &(pl_modbus_server_config_t){
                                       .framing = &pl_modbus_rtu,
                                       .buffer = buffer,
                                       .buffer_size = buffer_size,
                                       .unit_id = unit_id,
                                       .ops = &table_ops,
                                   });
}

static void init_client(void)
{
    pl_modbus_client_init(&client, &(pl_modbus_client_config_t){
                                       .framing = &pl_modbus_rtu,
                                       .buffer = buffer,
                                       .buffer_size = sizeof buffer,
                                   });
}

static void read_registers(uint8_t unit_id, uint16_t count)
{
    init_client();
    (void)pl_modbus_client_read_holding_registers(&client, unit_id, 0u, count, values);
}

int main(int argc, char **argv)
{
    const char *name = argc > 1 ? argv[1] : "";
    uint8_t    *dst = NULL;

    pl_check_expect_assert();
    if (strcmp(name, "buffer_too_small") == 0) {
        init_server(1u, sizeof buffer - 2u);
    } else if (strcmp(name, "server_unit_0") == 0) {
        init_server(0u, sizeof buffer);
    } else if (strcmp(name, "server_unit_248") == 0) {
        init_server(248u, sizeof buffer);
    } else if (strcmp(name, "commit_too_long") == 0) {
        init_server(1u, sizeof buffer);
        pl_modbus_server_commit(&server, pl_modbus_server_reserve(&server, &dst) + 1u);
    } else if (strcmp(name, "consume_too_long") == 0) {
        init_server(1u, sizeof buffer);
        pl_modbus_server_consume(&server, 1u);
    } else if (strcmp(name, "read_count_0") == 0) {
        read_registers(1u, 0u);
    } else if (strcmp(name, "read_count_126") == 0) {
        read_registers(1u, 126u);
    } else if (strcmp(name, "read_broadcast") == 0) {
        read_registers(PL_MODBUS_BROADCAST, 1u);
    } else if (strcmp(name, "write_count_124") == 0) {
        init_client();
        (void)pl_modbus_client_write_multiple_registers(&client, 1u, 0u, 124u, values);
    } else {
        (void)fprintf(stderr, "unknown case\n");
    }
    return PL_CHECK_RESULT();
}
