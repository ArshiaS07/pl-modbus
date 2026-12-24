/**
 * @file  test_support.h
 * @brief Data tables and byte transfer for the tests.
 */
#ifndef TEST_SUPPORT_H
#define TEST_SUPPORT_H

#include "pl_modbus_client.h"
#include "pl_modbus_server.h"

#include <string.h>

#define BITS_SIZE      2000u
#define REGISTERS_SIZE 200u

/* The addresses of all tables start at 0. */
typedef struct {
    uint8_t  coils[BITS_SIZE / 8u];
    uint8_t  inputs[BITS_SIZE / 8u];
    uint16_t holding[REGISTERS_SIZE];
    uint16_t input_registers[REGISTERS_SIZE];
    uint8_t  unit_id; /* of the last access */
} tables_t;

static inline pl_modbus_exception_t check_range(uint16_t address, uint16_t count, uint32_t size)
{
    return (uint32_t)address + count <= size ? PL_MODBUS_EXCEPTION_NONE
                                             : PL_MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS;
}

static inline pl_modbus_exception_t copy_bits(uint8_t *dst, size_t dst_at, const uint8_t *src,
                                              size_t src_at, uint16_t address, uint16_t count)
{
    const pl_modbus_exception_t exception = check_range(address, count, BITS_SIZE);

    for (size_t i = 0; exception == PL_MODBUS_EXCEPTION_NONE && i < count; ++i) {
        pl_modbus_bit_set(dst, dst_at + i, pl_modbus_bit_get(src, src_at + i));
    }
    return exception;
}

static inline pl_modbus_exception_t read_coils(void *ctx, uint8_t unit_id, uint16_t address,
                                               uint16_t count, uint8_t *bits)
{
    tables_t *tables = ctx;

    tables->unit_id = unit_id;
    return copy_bits(bits, 0u, tables->coils, address, address, count);
}

static inline pl_modbus_exception_t
read_discrete_inputs(void *ctx, uint8_t unit_id, uint16_t address, uint16_t count, uint8_t *bits)
{
    tables_t *tables = ctx;

    tables->unit_id = unit_id;
    return copy_bits(bits, 0u, tables->inputs, address, address, count);
}

static inline pl_modbus_exception_t write_multiple_coils(void *ctx, uint8_t unit_id,
                                                         uint16_t address, uint16_t count,
                                                         const uint8_t *bits)
{
    tables_t *tables = ctx;

    tables->unit_id = unit_id;
    return copy_bits(tables->coils, address, bits, 0u, address, count);
}

static inline pl_modbus_exception_t read_table(const uint16_t *table, uint16_t address,
                                               uint16_t count, uint16_t *values)
{
    const pl_modbus_exception_t exception = check_range(address, count, REGISTERS_SIZE);

    if (exception == PL_MODBUS_EXCEPTION_NONE) {
        memcpy(values, table + address, 2u * (size_t)count);
    }
    return exception;
}

static inline pl_modbus_exception_t read_holding_registers(void *ctx, uint8_t unit_id,
                                                           uint16_t address, uint16_t count,
                                                           uint16_t *values)
{
    tables_t *tables = ctx;

    tables->unit_id = unit_id;
    return read_table(tables->holding, address, count, values);
}

static inline pl_modbus_exception_t
read_input_registers(void *ctx, uint8_t unit_id, uint16_t address, uint16_t count, uint16_t *values)
{
    tables_t *tables = ctx;

    tables->unit_id = unit_id;
    return read_table(tables->input_registers, address, count, values);
}

static inline pl_modbus_exception_t write_multiple_registers(void *ctx, uint8_t unit_id,
                                                             uint16_t address, uint16_t count,
                                                             const uint16_t *values)
{
    tables_t                   *tables = ctx;
    const pl_modbus_exception_t exception = check_range(address, count, REGISTERS_SIZE);

    tables->unit_id = unit_id;
    if (exception == PL_MODBUS_EXCEPTION_NONE) {
        memcpy(tables->holding + address, values, 2u * (size_t)count);
    }
    return exception;
}

static inline pl_modbus_exception_t
read_write_multiple_registers(void *ctx, uint8_t unit_id, uint16_t read_address,
                              uint16_t read_count, uint16_t write_address, uint16_t write_count,
                              uint16_t *values)
{
    tables_t             *tables = ctx;
    pl_modbus_exception_t exception = check_range(read_address, read_count, REGISTERS_SIZE);

    if (exception == PL_MODBUS_EXCEPTION_NONE) {
        exception = write_multiple_registers(ctx, unit_id, write_address, write_count, values);
    }
    if (exception == PL_MODBUS_EXCEPTION_NONE) {
        exception = read_table(tables->holding, read_address, read_count, values);
    }
    return exception;
}

static const pl_modbus_server_ops_t table_ops = {
    .read_coils = read_coils,
    .read_discrete_inputs = read_discrete_inputs,
    .read_holding_registers = read_holding_registers,
    .read_input_registers = read_input_registers,
    .write_multiple_coils = write_multiple_coils,
    .write_multiple_registers = write_multiple_registers,
    .read_write_multiple_registers = read_write_multiple_registers,
};

/* Passes bytes to a server or client as a serial port would, at most `step` per read. Returns the
 * number of accepted bytes. */
#define DEFINE_FEED(kind)                                                                          \
    static inline size_t feed_##kind(pl_modbus_##kind##_t *x, const uint8_t *src, size_t len,      \
                                     size_t step)                                                  \
    {                                                                                              \
        size_t   used = 0u;                                                                        \
        size_t   n = 0u;                                                                           \
        uint8_t *dst = NULL;                                                                       \
                                                                                                   \
        do {                                                                                       \
            n = pl_modbus_##kind##_reserve(x, &dst);                                               \
            n = n < step ? n : step;                                                               \
            n = n < len - used ? n : len - used;                                                   \
            memcpy(dst, src + used, n);                                                            \
            pl_modbus_##kind##_commit(x, n);                                                       \
            used += n;                                                                             \
        } while (n != 0u);                                                                         \
        return used;                                                                               \
    }                                                                                              \
                                                                                                   \
    static inline size_t drain_##kind(pl_modbus_##kind##_t *x, uint8_t *dst, size_t step)          \
    {                                                                                              \
        const uint8_t *src = NULL;                                                                 \
        size_t         n = pl_modbus_##kind##_peek(x, &src);                                       \
                                                                                                   \
        n = n < step ? n : step;                                                                   \
        memcpy(dst, src, n);                                                                       \
        pl_modbus_##kind##_consume(x, n);                                                          \
        return n;                                                                                  \
    }

DEFINE_FEED(server)
DEFINE_FEED(client)

#endif /* TEST_SUPPORT_H */
