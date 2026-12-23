/**
 * @file  pl_modbus_channel.h
 * @brief Internal: transfer of frames, common to server and client. Not for use by applications.
 *
 * The buffer holds one frame, which is received, processed and replaced by the frame to transmit.
 * It is an array of uint16_t and the frame starts at its second byte. The register data of every
 * function code is then aligned, and is converted and passed to the application in place.
 *
 *   PL_MODBUS_CHANNEL_RECEIVE   bytes of a frame are received
 *   PL_MODBUS_CHANNEL_FRAME     a valid frame is waiting for the server or client
 *   PL_MODBUS_CHANNEL_WAIT      a frame is waiting for the silence before its transmission; on a
 *                               serial line, received bytes are discarded
 *   PL_MODBUS_CHANNEL_TRANSMIT  bytes of a frame are transmitted
 *   PL_MODBUS_CHANNEL_FAULT     the start of the next frame is unknown (TCP)
 */
#ifndef PL_MODBUS_CHANNEL_H
#define PL_MODBUS_CHANNEL_H

#include "pl_modbus.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    PL_MODBUS_CHANNEL_RECEIVE,
    PL_MODBUS_CHANNEL_FRAME,
    PL_MODBUS_CHANNEL_WAIT,
    PL_MODBUS_CHANNEL_TRANSMIT,
    PL_MODBUS_CHANNEL_FAULT,
} pl_modbus_channel_state_t;

typedef struct {
    const pl_modbus_framing_t *framing;
    uint8_t                   *frame; /**< Second byte of the buffer. */
    uint32_t                   byte_timeout_us;
    uint32_t                   interframe_delay_us;
    uint32_t                   last_us; /**< Time of the last transfer in either direction. */
    uint32_t                   frames;
    uint32_t                   errors;
    uint16_t                   len;         /**< Size of the frame in bytes. */
    uint16_t                   sent;        /**< Transmitted bytes of the frame. */
    uint16_t                   pdu_len;     /**< Function code and data. */
    uint16_t                   transaction; /**< Transaction identifier. TCP only. */
    uint8_t                    state;       /**< pl_modbus_channel_state_t */
    uint8_t                    unit_id;     /**< Address in the frame. */
    uint8_t                    own_unit_id; /**< Server: own address. */
    bool                       server;      /**< Requests are received, otherwise responses. */
    bool                       active;      /**< Bytes were transferred since the last poll. */
    bool                       discarding;  /**< Bytes are discarded until the line is silent. */
    uint8_t                    discarded;   /**< Location for bytes received in state WAIT. */
    /** RTU server: request to another server whose response is expected. Function 0: none. */
    uint8_t other_unit_id;
    uint8_t other_function;
    uint8_t other_bytes; /**< Byte count of the response to a read request. */
} pl_modbus_channel_t;

/** @brief Result of pl_modbus_framing::parse. */
typedef enum {
    PL_MODBUS_PARSE_INCOMPLETE, /**< More bytes are required. */
    PL_MODBUS_PARSE_FRAME,      /**< Valid frame; unit_id, pdu_len and transaction are set. */
    PL_MODBUS_PARSE_SKIP,       /**< The bytes are not part of a frame. */
    PL_MODBUS_PARSE_ERROR,      /**< Damaged frame. The next byte may start a frame. */
    PL_MODBUS_PARSE_DISCARD,    /**< Damaged frame. The next frame follows a silence. */
    PL_MODBUS_PARSE_FAULT,      /**< The start of the next frame is unknown. */
} pl_modbus_parse_t;

struct pl_modbus_framing {
    uint16_t frame_max;  /**< Size of the largest frame in bytes. */
    uint8_t  pdu_offset; /**< Position of the function code in a frame, after parse(). */
    bool     serial;     /**< Frames are addressed by unit, 0 is the broadcast address. */
    /** Number of bytes that can be received without exceeding the end of the frame. */
    size_t (*missing)(const pl_modbus_channel_t *ch);
    /** Examines the received bytes. @p silent: the line was silent for byte_timeout_us. */
    pl_modbus_parse_t (*parse)(pl_modbus_channel_t *ch, bool silent);
    /** Completes the frame around the protocol data unit and sets its length. */
    void (*build)(pl_modbus_channel_t *ch);
};

void pl_modbus_channel_init(pl_modbus_channel_t *ch, const pl_modbus_framing_t *framing,
                            uint16_t *buffer, size_t buffer_size);
void pl_modbus_channel_reset(pl_modbus_channel_t *ch);

size_t pl_modbus_channel_reserve(pl_modbus_channel_t *ch, uint8_t **dst);
void   pl_modbus_channel_commit(pl_modbus_channel_t *ch, size_t len);
void   pl_modbus_channel_poll(pl_modbus_channel_t *ch, uint32_t now_us);
size_t pl_modbus_channel_peek(const pl_modbus_channel_t *ch, const uint8_t **src);
void   pl_modbus_channel_consume(pl_modbus_channel_t *ch, size_t len);

/** Returns the location of the function code. */
uint8_t *pl_modbus_channel_pdu(const pl_modbus_channel_t *ch);
/** Releases the received frame. */
void pl_modbus_channel_receive(pl_modbus_channel_t *ch);
/** Transmits the protocol data unit at pl_modbus_channel_pdu() with ch->unit_id. */
void pl_modbus_channel_transmit(pl_modbus_channel_t *ch, size_t pdu_len);
/** Ends an incomplete transmission. On a connection, this is a fault if bytes were transmitted. */
void pl_modbus_channel_abort(pl_modbus_channel_t *ch);

/** Converts registers between the byte order of the protocol and the host, in place. */
uint16_t *pl_modbus_registers_to_host(uint8_t *data, size_t count);
void      pl_modbus_registers_to_wire(uint8_t *data, size_t count);

#ifdef __cplusplus
}
#endif

#endif /* PL_MODBUS_CHANNEL_H */
