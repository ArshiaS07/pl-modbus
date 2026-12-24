/**
 * @file  pl_modbus.h
 * @brief Definitions shared by the Modbus server and the Modbus client.
 *
 * References: AP is the Modbus Application Protocol Specification V1.1b3, SL is Modbus over Serial
 * Line V1.02, TCP is the Modbus Messaging on TCP/IP Implementation Guide V1.0b.
 *
 * Server and client are used in the same way:
 *
 *   init      sets the frame format, the buffer and the times
 *   reserve   returns the location for received bytes, commit adds them
 *   poll      processes received frames and expired times
 *   peek      returns the bytes to transmit, consume removes them
 *   reset     discards the frame in progress, for example after a connection was closed
 *   stats     returns the counters
 *
 * reserve, commit, peek and consume have the same parameters and the same meaning as the functions
 * of pl_ringbuf with these names. Only poll requires the current time. No function waits.
 *
 * Addresses of coils, inputs and registers start at 0, as in the protocol data unit (AP 4.4).
 * Registers are passed in host byte order. Coils and discrete inputs are packed, the first one in
 * bit 0 of the first byte.
 */
#ifndef PL_MODBUS_H
#define PL_MODBUS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @name Frame format */
/** @{ */

/** @brief Frame format, one of the constants below. */
typedef struct pl_modbus_framing pl_modbus_framing_t;

extern const pl_modbus_framing_t pl_modbus_rtu;   /**< RTU, SL 2.5.1. */
extern const pl_modbus_framing_t pl_modbus_ascii; /**< ASCII, SL 2.5.2. */
extern const pl_modbus_framing_t pl_modbus_tcp;   /**< MBAP header, TCP 3.1.3. */

/**
 * @name Number of elements of the buffer for one frame
 *
 * @code
 * static uint16_t buffer[PL_MODBUS_RTU_BUFFER_WORDS];
 * @endcode
 *
 * A frame consists of bytes, and their number may be odd. The type is uint16_t because the
 * registers of a frame are passed to the application in place, as an array of uint16_t: the buffer
 * needs the alignment and the type of this array (C11 6.3.2.3p7, 6.5p7).
 */
/** @{ */
#define PL_MODBUS_RTU_BUFFER_WORDS   129u
#define PL_MODBUS_ASCII_BUFFER_WORDS 257u
#define PL_MODBUS_TCP_BUFFER_WORDS   131u
/** @} */

/**
 * @brief Returns the inter-frame delay of RTU, t3.5 (SL 2.5.1.1).
 *
 * @param baud  Bits per second, greater than 0.
 * @return 3.5 characters of 11 bits, or 1750 above 19200 bit/s, in microseconds.
 */
uint32_t pl_modbus_rtu_interframe_delay_us(uint32_t baud);

/** @} */

/** @name Limits of a request (AP 6) */
/** @{ */
#define PL_MODBUS_READ_BITS_MAX       2000u
#define PL_MODBUS_WRITE_BITS_MAX      1968u
#define PL_MODBUS_READ_REGISTERS_MAX  125u
#define PL_MODBUS_WRITE_REGISTERS_MAX 123u
/** Registers written by function code 17, which reads up to PL_MODBUS_READ_REGISTERS_MAX. */
#define PL_MODBUS_READ_WRITE_REGISTERS_MAX 121u
/** Bytes after the function code (AP 4.1). */
#define PL_MODBUS_DATA_MAX 252u
/** @} */

/** @brief Sub-functions of the diagnostics, function code 08, that a server supports (AP 6.8.1). */
typedef enum {
    PL_MODBUS_DIAGNOSTIC_QUERY_DATA = 0x00,     /**< The data is returned. */
    PL_MODBUS_DIAGNOSTIC_CLEAR_COUNTERS = 0x0A, /**< Sets all counters to 0. */
    PL_MODBUS_DIAGNOSTIC_BUS_MESSAGES = 0x0B,   /**< Counters: see pl_modbus_server_stats_t. */
    PL_MODBUS_DIAGNOSTIC_BUS_ERRORS = 0x0C,
    PL_MODBUS_DIAGNOSTIC_EXCEPTIONS = 0x0D,
    PL_MODBUS_DIAGNOSTIC_MESSAGES = 0x0E,
    PL_MODBUS_DIAGNOSTIC_NO_RESPONSES = 0x0F,
} pl_modbus_diagnostic_t;

/** @brief Objects of the device identification (AP 6.21). The first three are mandatory, 80 to FF
 *         are defined by the device. */
typedef enum {
    PL_MODBUS_OBJECT_VENDOR_NAME = 0x00,
    PL_MODBUS_OBJECT_PRODUCT_CODE = 0x01,
    PL_MODBUS_OBJECT_MAJOR_MINOR_REVISION = 0x02,
    PL_MODBUS_OBJECT_VENDOR_URL = 0x03,
    PL_MODBUS_OBJECT_PRODUCT_NAME = 0x04,
    PL_MODBUS_OBJECT_MODEL_NAME = 0x05,
    PL_MODBUS_OBJECT_USER_APPLICATION_NAME = 0x06,
} pl_modbus_object_id_t;

/** @brief Largest length of an object: it has to fit into one response. */
#define PL_MODBUS_OBJECT_LENGTH_MAX 244u

/** @brief Broadcast address on a serial line (SL 2.2). */
#define PL_MODBUS_BROADCAST 0u

/** @brief Unit for a server that is addressed by its IP address (TCP 4.4.1.2). */
#define PL_MODBUS_TCP_UNIT_ID 0xFFu

/** @brief Exception codes (AP 7). */
typedef enum {
    PL_MODBUS_EXCEPTION_NONE = 0, /**< No exception. */
    PL_MODBUS_EXCEPTION_ILLEGAL_FUNCTION = 1,
    PL_MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS = 2,
    PL_MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE = 3,
    PL_MODBUS_EXCEPTION_SERVER_DEVICE_FAILURE = 4,
    PL_MODBUS_EXCEPTION_ACKNOWLEDGE = 5,
    PL_MODBUS_EXCEPTION_SERVER_DEVICE_BUSY = 6,
    PL_MODBUS_EXCEPTION_MEMORY_PARITY_ERROR = 8,
    PL_MODBUS_EXCEPTION_GATEWAY_PATH_UNAVAILABLE = 10,
    PL_MODBUS_EXCEPTION_GATEWAY_TARGET_FAILED = 11,
} pl_modbus_exception_t;

/** @name Packed coils and discrete inputs */
/** @{ */

/** @brief Returns one bit. */
static inline bool pl_modbus_bit_get(const uint8_t *bits, size_t index)
{
    return (((unsigned)bits[index / 8u] >> (index % 8u)) & 1u) != 0u;
}

/** @brief Sets one bit. */
static inline void pl_modbus_bit_set(uint8_t *bits, size_t index, bool value)
{
    const uint8_t mask = (uint8_t)(1u << (index % 8u));

    bits[index / 8u] = (uint8_t)(value ? bits[index / 8u] | mask : bits[index / 8u] & ~mask);
}

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* PL_MODBUS_H */
