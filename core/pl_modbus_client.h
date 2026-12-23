/**
 * @file  pl_modbus_client.h
 * @brief Modbus client.
 *
 * A function such as pl_modbus_client_read_holding_registers() starts a request. The application
 * transfers the bytes in the same way as for a server, and pl_modbus_client_poll() returns the
 * status:
 *
 * @code
 * static uint16_t values[2];
 *
 * pl_modbus_client_read_holding_registers(&client, 17, 0x006B, 2, values);
 *
 * for (;;) {
 *     transfer(&client, &port); // reserve, commit, peek and consume
 *
 *     switch (pl_modbus_client_poll(&client, now_us())) {
 *     case PL_MODBUS_PENDING:
 *         break;
 *     case PL_MODBUS_OK:
 *         use(values);
 *         break;
 *     default:
 *         handle_error();
 *         break;
 *     }
 * }
 * @endcode
 *
 * The functions for requests have the names of the function codes in AP 6, and the parameters of
 * the functions in pl_modbus_server_ops_t. Requests are not repeated automatically.
 */
#ifndef PL_MODBUS_CLIENT_H
#define PL_MODBUS_CLIENT_H

#include "pl_modbus.h"
#include "pl_modbus_channel.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Status codes of a request. Errors are negative. */
typedef enum {
    PL_MODBUS_OK = 0,             /**< Request completed. */
    PL_MODBUS_PENDING = 1,        /**< No request completed since the previous call. */
    PL_MODBUS_ERR_EXCEPTION = -1, /**< Exception response, see pl_modbus_client_exception(). */
    PL_MODBUS_ERR_TIMEOUT = -2,   /**< No valid response within response_timeout_us. */
    PL_MODBUS_ERR_RESPONSE = -3,  /**< The response does not match the request. */
    PL_MODBUS_ERR_FAULT = -4,     /**< See pl_modbus_client_fault(). */
} pl_modbus_status_t;

/** @brief Configuration of a client. */
typedef struct {
    const pl_modbus_framing_t *framing;
    uint16_t                  *buffer;      /**< One frame. Used while the client is in use. */
    size_t                     buffer_size; /**< In bytes: sizeof buffer. */
    /** Same as in pl_modbus_server_config_t. */
    uint32_t byte_timeout_us;
    /** Silence before a request. RTU: pl_modbus_rtu_interframe_delay_us(). Otherwise 0. */
    uint32_t interframe_delay_us;
    /** From the last consumed byte of a request to the end of its response, for example 1 s
     * (SL 2.4.1). Includes the bytes that are still in a transmit buffer at that time. */
    uint32_t response_timeout_us;
    /** Delay after a broadcast, for example 100 ms (SL 2.4.1). */
    uint32_t turnaround_delay_us;
} pl_modbus_client_config_t;

/** @brief Counters since the initialization, modulo 2^32. */
typedef struct {
    uint32_t requests;   /**< Started requests. */
    uint32_t bus_errors; /**< Discarded frames and fragments. */
    uint32_t unexpected; /**< Valid frames that are not the response to the active request. */
} pl_modbus_client_stats_t;

/** @brief Client instance. All fields are private. */
typedef struct {
    pl_modbus_channel_t   channel;
    void                 *dst; /**< Destination of the data to be read. */
    uint32_t              response_timeout_us;
    uint32_t              turnaround_delay_us;
    uint32_t              since_us; /**< Start of the request, or last transmitted byte. */
    uint32_t              requests;
    uint32_t              unexpected;
    pl_modbus_exception_t exception;
    uint16_t              transaction;
    uint16_t              count;   /**< Number of elements to be read. */
    uint8_t               echo[7]; /**< Part of the request that is repeated in the response. */
    uint8_t               echo_len;
    uint8_t               unit_id;
    bool                  active;  /**< A request is not completed yet. */
    bool                  restart; /**< since_us is set by the next poll. */
} pl_modbus_client_t;

/**
 * @brief Initializes a client.
 *
 * @param client  Client instance.
 * @param config  Configuration. Not used after the call.
 */
void pl_modbus_client_init(pl_modbus_client_t *client, const pl_modbus_client_config_t *config);

/**
 * @name Requests
 *
 * @p unit_id is 1 to 247 on a serial line, PL_MODBUS_BROADCAST for a write request to all servers,
 * or PL_MODBUS_TCP_UNIT_ID. @p count is within the limits of the protocol.
 *
 * Data to be read is stored when pl_modbus_client_poll() returns PL_MODBUS_OK; the array has to
 * remain valid until the request is completed. Data to be written is copied during the call.
 *
 * All functions return false, and do nothing, while a request is active and after a fault, with TCP
 * also while a late response to a previous request is being received.
 */
/** @{ */
bool pl_modbus_client_read_coils(pl_modbus_client_t *client, uint8_t unit_id, uint16_t address,
                                 uint16_t count, uint8_t *bits);
bool pl_modbus_client_read_discrete_inputs(pl_modbus_client_t *client, uint8_t unit_id,
                                           uint16_t address, uint16_t count, uint8_t *bits);
bool pl_modbus_client_read_holding_registers(pl_modbus_client_t *client, uint8_t unit_id,
                                             uint16_t address, uint16_t count, uint16_t *values);
bool pl_modbus_client_read_input_registers(pl_modbus_client_t *client, uint8_t unit_id,
                                           uint16_t address, uint16_t count, uint16_t *values);
bool pl_modbus_client_write_multiple_coils(pl_modbus_client_t *client, uint8_t unit_id,
                                           uint16_t address, uint16_t count, const uint8_t *bits);
bool pl_modbus_client_write_multiple_registers(pl_modbus_client_t *client, uint8_t unit_id,
                                               uint16_t address, uint16_t count,
                                               const uint16_t *values);
/** Function code 05, for servers without function code 0F. */
bool pl_modbus_client_write_single_coil(pl_modbus_client_t *client, uint8_t unit_id,
                                        uint16_t address, bool value);
/** Function code 06, for servers without function code 10. */
bool pl_modbus_client_write_single_register(pl_modbus_client_t *client, uint8_t unit_id,
                                            uint16_t address, uint16_t value);
/** Function code 16: (register AND @p and_mask) OR (@p or_mask AND NOT @p and_mask). */
bool pl_modbus_client_mask_write_register(pl_modbus_client_t *client, uint8_t unit_id,
                                          uint16_t address, uint16_t and_mask, uint16_t or_mask);
/** @} */

/** @name Received bytes, see pl_modbus_server_reserve() and pl_modbus_server_commit(). */
/** @{ */
size_t pl_modbus_client_reserve(pl_modbus_client_t *client, uint8_t **dst);
void   pl_modbus_client_commit(pl_modbus_client_t *client, size_t len);
/** @} */

/**
 * @brief Processes a received response and expired times.
 *
 * Called after all available bytes were added, see pl_modbus_server_poll(). A completed request is
 * reported once.
 *
 * @param client  Client instance.
 * @param now_us  Current time in microseconds, modulo 2^32.
 * @return Status of the request, see @ref pl_modbus_status_t. After a broadcast, PL_MODBUS_OK is
 *         returned at the end of the turnaround delay.
 */
pl_modbus_status_t pl_modbus_client_poll(pl_modbus_client_t *client, uint32_t now_us);

/** @brief Returns the exception code of the last PL_MODBUS_ERR_EXCEPTION. */
pl_modbus_exception_t pl_modbus_client_exception(const pl_modbus_client_t *client);

/** @name Bytes to transmit, see pl_modbus_server_peek() and pl_modbus_server_consume(). */
/** @{ */
size_t pl_modbus_client_peek(const pl_modbus_client_t *client, const uint8_t **src);
void   pl_modbus_client_consume(pl_modbus_client_t *client, size_t len);
/** @} */

/** @brief Returns true if the received data is not a sequence of frames, see
 *         pl_modbus_server_fault(). */
bool pl_modbus_client_fault(const pl_modbus_client_t *client);

/** @brief Discards received and unsent bytes, the active request and a fault. */
void pl_modbus_client_reset(pl_modbus_client_t *client);

/** @brief Returns the counters. */
void pl_modbus_client_stats(const pl_modbus_client_t *client, pl_modbus_client_stats_t *stats);

#ifdef __cplusplus
}
#endif

#endif /* PL_MODBUS_CLIENT_H */
