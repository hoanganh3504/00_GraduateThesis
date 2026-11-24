/*
 * lin_frame.h - LIN 2.x frame primitives (pure C, no HAL, no hardware access).
 *
 * Scope: protected identifier (PID) with parity, checksum (classic / enhanced),
 * header and response building, response validation.
 * The break field (>= 13 dominant bits) is NOT handled here: it is produced and
 * detected by the UART layer. A LIN header on the wire is: break, sync, PID.
 *
 * Portable: C99, fixed-width types, no dynamic allocation, no global state.
 * The same file is meant to be used on the STM32 firmware and in a PC build
 * (unit tests, virtual ECU).
 */
#ifndef LIN_FRAME_H
#define LIN_FRAME_H

#include <stdint.h>
#include <stddef.h>

#define LIN_SYNC_BYTE         (0x55U)
#define LIN_ID_MAX            (0x3FU)   /* identifiers are 6 bit: 0x00..0x3F */
#define LIN_DATA_MAX          (8U)      /* a LIN response carries 1..8 data bytes */
#define LIN_ID_DIAG_REQUEST   (0x3CU)   /* master request frame (diagnostic) */
#define LIN_ID_DIAG_RESPONSE  (0x3DU)   /* slave response frame (diagnostic) */

typedef enum
{
    LIN_CHECKSUM_CLASSIC  = 0,   /* data bytes only (LIN 1.x, and diagnostic frames) */
    LIN_CHECKSUM_ENHANCED = 1    /* PID + data bytes (LIN 2.x) */
} lin_checksum_model_t;

typedef enum
{
    LIN_OK             =  0,
    LIN_ERR_ARG        = -1,     /* null pointer, id or length out of range, buffer too small */
    LIN_ERR_PARITY     = -2,     /* PID parity bits do not match the identifier */
    LIN_ERR_CHECKSUM   = -3,     /* received checksum does not match */
    LIN_ERR_LENGTH     = -4      /* received length is not data_len + 1 */
} lin_status_t;

/* PID = 6 bit id + parity bits P0 (bit 6) and P1 (bit 7). id is masked to 6 bits. */
uint8_t lin_protected_id(uint8_t id);

/* Checks the parity of a received PID and returns the 6 bit id. */
lin_status_t lin_id_from_pid(uint8_t pid, uint8_t *id);

/* LIN 2.x: enhanced checksum for ids 0x00..0x3B, classic for 0x3C..0x3F. */
lin_checksum_model_t lin_checksum_model_for_id(uint8_t id);

/* Inverted 8 bit sum with carry wrap-around. The PID is part of the sum only in
 * the enhanced model. */
uint8_t lin_checksum(uint8_t pid, const uint8_t *data, uint8_t len, lin_checksum_model_t model);

/* out[0] = sync byte 0x55, out[1] = PID. */
lin_status_t lin_build_header(uint8_t id, uint8_t out[2]);

/* out = data[0..len-1] followed by the checksum. out_len = len + 1. */
lin_status_t lin_build_response(uint8_t pid, const uint8_t *data, uint8_t len,
                                lin_checksum_model_t model,
                                uint8_t *out, uint8_t out_size, uint8_t *out_len);

/* rx = data bytes followed by the checksum (rx_len = data_len + 1).
 * On success the data bytes are copied to data and data_len is set. */
lin_status_t lin_parse_response(uint8_t pid, const uint8_t *rx, uint8_t rx_len,
                                lin_checksum_model_t model,
                                uint8_t *data, uint8_t data_size, uint8_t *data_len);

#endif /* LIN_FRAME_H */
