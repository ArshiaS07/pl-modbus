/**
 * @file  pl_modbus_server.h
 * @brief Modbus server.
 *
 * Initialization for RTU:
 *
 * @code
 * static uint16_t           buffer[PL_MODBUS_RTU_BUFFER_WORDS];
 * static pl_modbus_server_t server;
 *
 * const uint32_t delay_us = pl_modbus_rtu_interframe_delay_us(19200);
 *
 * pl_modbus_server_init(&server, &(pl_modbus_server_config_t){
 *                                    .framing = &pl_modbus_rtu,
 *                                    .buffer = buffer,
 *                                    .buffer_size = sizeof buffer,
 *                                    .byte_timeout_us = delay_us,
 *                                    .interframe_delay_us = delay_us,
 *                                    .unit_id = 17,
 *                                    .ops = &ops,
 *                                });
 * @endcode
 *
 * The application transfers the bytes and calls poll:
 *
 * @code
 * for (;;) {
 *     uint8_t       *dst;
 *     const uint8_t *src;
 *     size_t         len;
 *
 *     do {
 *         len = pl_modbus_server_reserve(&server, &dst);
 *         len = pl_serial_read(&port, dst, len);
 *         pl_modbus_server_commit(&server, len);
 *     } while (len != 0u);
 *
 *     pl_modbus_server_poll(&server, now_us());
 *
 *     len = pl_modbus_server_peek(&server, &src);
 *     pl_modbus_server_consume(&server, pl_serial_write(&port, src, len));
 * }
 * @endcode
 *
 * Function codes: 01 to 06, 0F, 10, 16 and 17 (hexadecimal), on a serial line 08 with the
 * sub-functions of @ref pl_modbus_diagnostic_t, and 2B/0E if the configuration contains objects. All
 * others are passed to pl_modbus_server_ops_t::custom_function.
 */
#ifndef PL_MODBUS_SERVER_H
#define PL_MODBUS_SERVER_H

#include "pl_modbus.h"
#include "pl_modbus_channel.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Access to the data of the server, one function per table and direction (AP 4.3).
 *
 * The functions are called by pl_modbus_server_poll(). They access the complete block or return an
 * exception and change nothing. The number of elements is within the limits of the protocol and
 * the block does not exceed address 65535; all other limits are checked by the function. A function
 * that is NULL leads to exception 01.
 *
 * The functions have the names of the function codes in AP 6. Function codes that write a single
 * element call the function for multiple elements with a count of 1.
 *
 * @p unit_id is the address in the request, which is PL_MODBUS_BROADCAST for a broadcast. The
 * arrays are valid during the call. All elements to be read are preset to 0.
 */
typedef struct {
    /** Function code 01. */
    pl_modbus_exception_t (*read_coils)(void *ctx, uint8_t unit_id, uint16_t address,
                                        uint16_t count, uint8_t *bits);
    /** Function code 02. */
    pl_modbus_exception_t (*read_discrete_inputs)(void *ctx, uint8_t unit_id, uint16_t address,
                                                  uint16_t count, uint8_t *bits);
    /** Function codes 03 and 16. */
    pl_modbus_exception_t (*read_holding_registers)(void *ctx, uint8_t unit_id, uint16_t address,
                                                    uint16_t count, uint16_t *values);
    /** Function code 04. */
    pl_modbus_exception_t (*read_input_registers)(void *ctx, uint8_t unit_id, uint16_t address,
                                                  uint16_t count, uint16_t *values);
    /** Function codes 05 and 0F. */
    pl_modbus_exception_t (*write_multiple_coils)(void *ctx, uint8_t unit_id, uint16_t address,
                                                  uint16_t count, const uint8_t *bits);
    /** Function codes 06, 10 and 16. */
    pl_modbus_exception_t (*write_multiple_registers)(void *ctx, uint8_t unit_id, uint16_t address,
                                                      uint16_t count, const uint16_t *values);
    /**
     * Function code 17. Writes first, then reads. Both blocks have to be valid before anything is
     * written.
     *
     * @p values contains the registers to write when the function is called, and the registers read
     * when it returns.
     */
    pl_modbus_exception_t (*read_write_multiple_registers)(void *ctx, uint8_t unit_id,
                                                           uint16_t read_address,
                                                           uint16_t read_count,
                                                           uint16_t write_address,
                                                           uint16_t write_count, uint16_t *values);
    /**
     * All function codes, and sub-functions of 08 and 2B, that the server does not support.
     *
     * @p data contains the *len bytes after the function code, and those of the response when the
     * function returns, at most PL_MODBUS_DATA_MAX. With RTU, a request ends with a silence if its
     * size is not known: function codes that are not defined in AP 6, 2B/0D, and 08 with more than 2
     * bytes of data.
     */
    pl_modbus_exception_t (*custom_function)(void *ctx, uint8_t unit_id, uint8_t function,
                                             uint8_t *data, size_t *len);
} pl_modbus_server_ops_t;

/** @brief Object of the device identification. */
typedef struct {
    uint8_t     id;    /**< See @ref pl_modbus_object_id_t. */
    const char *value; /**< At most PL_MODBUS_OBJECT_LENGTH_MAX characters. */
} pl_modbus_object_t;

/** @brief Configuration of a server. */
typedef struct {
    const pl_modbus_framing_t *framing;
    uint16_t                  *buffer;      /**< One frame. Used while the server is in use. */
    size_t                     buffer_size; /**< In bytes: sizeof buffer. */
    /** Time without a received byte that ends an incomplete frame. RTU:
     * pl_modbus_rtu_interframe_delay_us(). ASCII: 1 s (SL 2.5.2.1). TCP: chosen by the application;
     * leads to a fault.
     *
     * An operating system or a USB adapter may deliver the bytes of a frame with pauses of several
     * 100 ms. The time has to be longer than these pauses, for example 500 ms. Complete frames are
     * not delayed by it. */
    uint32_t byte_timeout_us;
    /** Silence before a response. RTU: pl_modbus_rtu_interframe_delay_us(). Otherwise 0. */
    uint32_t                      interframe_delay_us;
    uint8_t                       unit_id; /**< Own address, 1 to 247. Not used with TCP. */
    const pl_modbus_server_ops_t *ops;
    void                         *ctx; /**< Passed to the functions of @ref ops. */
    /** Device identification in ascending order of the identifiers, starting with 00, 01 and 02.
     * Used while the server is in use. NULL: function code 2B/0E is not supported. */
    const pl_modbus_object_t *objects;
    size_t                    object_count;
} pl_modbus_server_config_t;

/**
 * @brief Counters since the initialization, modulo 2^32 (SL 6.1).
 *
 * A client on a serial line can read them, modulo 2^16, and set them to 0 with function code 08.
 *
 * If they are read by a function of pl_modbus_server_ops_t, they include the current request, but
 * not its exception.
 */
typedef struct {
    uint32_t bus_messages; /**< Valid frames, also those for other servers. */
    uint32_t bus_errors;   /**< Discarded frames and fragments. */
    uint32_t messages;     /**< Requests to this server, including broadcasts. */
    uint32_t no_responses; /**< Requests without a response (broadcasts). */
    uint32_t exceptions;   /**< Exceptions, also those of broadcasts. */
} pl_modbus_server_stats_t;

/** @brief Server instance. All fields are private. */
typedef struct {
    pl_modbus_channel_t           channel;
    const pl_modbus_server_ops_t *ops;
    void                         *ctx;
    const pl_modbus_object_t     *objects;
    size_t                        object_count;
    uint32_t                      messages;
    uint32_t                      no_responses;
    uint32_t                      exceptions;
} pl_modbus_server_t;

/**
 * @brief Initializes a server.
 *
 * @param server  Server instance.
 * @param config  Configuration. Not used after the call.
 */
void pl_modbus_server_init(pl_modbus_server_t *server, const pl_modbus_server_config_t *config);

/** @name Received bytes */
/** @{ */

/**
 * @brief Returns the location for received bytes.
 *
 * The number of bytes does not exceed the end of the current frame. The call is therefore repeated
 * after pl_modbus_server_commit(), until no more bytes are available or 0 is returned.
 *
 * @param server  Server instance.
 * @param dst     Set to the location.
 * @return Number of bytes that may be stored. 0 while a request waits for pl_modbus_server_poll(),
 *         while a response is transmitted and after a fault. On a serial line, bytes received
 *         during the silence before a response are accepted, discarded and counted as an error.
 */
size_t pl_modbus_server_reserve(pl_modbus_server_t *server, uint8_t **dst);

/**
 * @brief Adds received bytes that were stored at the reserved location.
 *
 * @param server  Server instance.
 * @param len     Number of bytes, at most the reserved number. May be 0.
 */
void pl_modbus_server_commit(pl_modbus_server_t *server, size_t len);

/** @} */

/**
 * @brief Processes a received request and expired times.
 *
 * Called after all available bytes were added: silence on the line is detected if no bytes were
 * added since the previous call.
 *
 * @param server  Server instance.
 * @param now_us  Current time in microseconds, modulo 2^32.
 */
void pl_modbus_server_poll(pl_modbus_server_t *server, uint32_t now_us);

/** @name Bytes to transmit */
/** @{ */

/**
 * @brief Returns the bytes to transmit.
 *
 * @param server  Server instance.
 * @param src     Set to the first byte.
 * @return Number of bytes, 0 if there are none or if the silence before the response is not over.
 */
size_t pl_modbus_server_peek(const pl_modbus_server_t *server, const uint8_t **src);

/**
 * @brief Removes transmitted bytes.
 *
 * @param server  Server instance.
 * @param len     Number of bytes, at most the number returned by pl_modbus_server_peek(). May be 0.
 */
void pl_modbus_server_consume(pl_modbus_server_t *server, size_t len);

/** @} */

/**
 * @brief Returns true if the start of the next frame is unknown. TCP only.
 *
 * The received data is not a sequence of frames, or a frame is incomplete. The connection has to be
 * closed, followed by pl_modbus_server_reset().
 */
bool pl_modbus_server_fault(const pl_modbus_server_t *server);

/** @brief Discards received and unsent bytes and a fault. Does not change the counters. */
void pl_modbus_server_reset(pl_modbus_server_t *server);

/** @brief Returns the counters. */
void pl_modbus_server_stats(const pl_modbus_server_t *server, pl_modbus_server_stats_t *stats);

#ifdef __cplusplus
}
#endif

#endif /* PL_MODBUS_SERVER_H */
