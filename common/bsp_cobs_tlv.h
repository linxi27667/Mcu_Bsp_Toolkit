/**
 * @file    bsp_cobs_tlv.h
 * @brief   Zero-heap COBS + CRC16 (CCITT / Modbus) streaming TLV frame engine
 * @note    Pure C11, zero heap allocation, eliminates 0x00 false frame headers on wire.
 *
 * Raw unencoded TLV frame layout (little-endian multi-byte fields):
 *   [type: uint16_t LE][len: uint16_t LE][value: len bytes][crc16: uint16_t LE]
 *
 * Wire frame layout:
 *   [0x00 sync delimiter][COBS(raw_frame)][0x00 end delimiter]
 *   The streaming decoder accepts both [0x00][COBS][0x00] and trailing-only [COBS][0x00]
 *   streams seamlessly while ignoring consecutive 0x00 idle delimiters.
 */

#ifndef BSP_COBS_TLV_H
#define BSP_COBS_TLV_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ================= 1. Constants & Capacity Macros ================= */

#define BSP_COBS_DELIMITER             (0x00U)
#define BSP_COBS_TLV_HEADER_SIZE       (4U) /**< type(2) + len(2) */
#define BSP_COBS_TLV_CRC_SIZE          (2U) /**< crc16(2) */
#define BSP_COBS_TLV_OVERHEAD          (BSP_COBS_TLV_HEADER_SIZE + BSP_COBS_TLV_CRC_SIZE)

/** @brief Worst-case COBS encoded byte count (without 0x00 frame delimiters) */
#define BSP_COBS_MAX_ENCODED_LEN(raw_len) \
    ((size_t)(raw_len) + ((size_t)(raw_len) / 254U) + 1U)

/** @brief Worst-case wire byte count for a framed TLV packet including leading & trailing 0x00 */
#define BSP_COBS_TLV_MAX_WIRE_LEN(val_len) \
    (BSP_COBS_MAX_ENCODED_LEN((size_t)(val_len) + BSP_COBS_TLV_OVERHEAD) + 2U)

/* ================= 2. Enums & Data Structures ================= */

/** @brief Selectable CRC-16 algorithm */
typedef enum {
    BSP_CRC16_CCITT = 0,   /**< CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, non-reflected) */
    BSP_CRC16_MODBUS = 1   /**< CRC-16/MODBUS (poly 0xA001 reflected, init 0xFFFF) */
} bsp_crc16_mode_t;

/** @brief Streaming RX parser status code */
typedef enum {
    BSP_COBS_TLV_INCOMPLETE = 0,        /**< Need more bytes; frame not yet complete */
    BSP_COBS_TLV_FRAME_OK = 1,          /**< Complete valid TLV frame decoded */
    BSP_COBS_TLV_ERR_COBS = -1,         /**< Malformed COBS code block */
    BSP_COBS_TLV_ERR_CRC = -2,          /**< CRC-16 verification mismatch */
    BSP_COBS_TLV_ERR_LENGTH = -3,       /**< Frame shorter than overhead or TLV length mismatch */
    BSP_COBS_TLV_ERR_OVERFLOW = -4,     /**< Incoming frame exceeded buffer capacity */
    BSP_COBS_TLV_ERR_INVALID_ARG = -5   /**< NULL or uninitialized handle */
} bsp_cobs_tlv_status_t;

/** @brief Decoded zero-copy TLV frame view pointing into rx->decoded_buf */
typedef struct {
    uint16_t type;           /**< TLV Type identifier */
    uint16_t length;         /**< Payload length in bytes */
    const uint8_t *value;    /**< Pointer to payload bytes inside decoded buffer */
    uint16_t crc16;          /**< Verified CRC-16 value */
} bsp_cobs_tlv_frame_t;

/** @brief Callback invoked by chunk feeder on each valid frame */
typedef void (*bsp_cobs_tlv_on_frame_fn)(const bsp_cobs_tlv_frame_t *frame, void *user_ctx);

/** @brief Streaming COBS + CRC16 TLV receiver state machine (zero-heap, caller-backed buffers) */
typedef struct {
    bsp_crc16_mode_t crc_mode;
    uint8_t *encoded_buf;
    size_t encoded_cap;
    size_t encoded_len;
    uint8_t *decoded_buf;
    size_t decoded_cap;
    bool overflowed;
    bool initialized;

    /* Diagnostic counters */
    uint32_t frames_ok;
    uint32_t err_cobs;
    uint32_t err_crc;
    uint32_t err_length;
    uint32_t err_overflow;
} bsp_cobs_tlv_rx_t;

/* ================= 3. CRC-16 Primitives ================= */

uint16_t bsp_crc16_ccitt(const uint8_t *data, size_t len);
uint16_t bsp_crc16_modbus(const uint8_t *data, size_t len);
uint16_t bsp_crc16_calc(bsp_crc16_mode_t mode, const uint8_t *data, size_t len);

/* ================= 4. Pure COBS Primitives ================= */

/**
 * @brief  Encode raw bytes using COBS (guaranteed zero 0x00 bytes in output).
 * @return Encoded length (> 0) on success, or 0 on invalid arguments / insufficient dst_cap.
 */
size_t bsp_cobs_encode(const uint8_t *src, size_t src_len, uint8_t *dst, size_t dst_cap);

/**
 * @brief  Decode COBS payload (excluding 0x00 delimiters).
 * @return true on valid decode, false on embedded 0x00, truncated block, or dst overflow.
 */
bool bsp_cobs_decode(const uint8_t *src,
                     size_t src_len,
                     uint8_t *dst,
                     size_t dst_cap,
                     size_t *out_len);

/* ================= 5. TLV Frame Encoder & Streaming Receiver ================= */

/**
 * @brief  Encode a TLV record + CRC16 into a single-pass zero-heap COBS wire frame
 *         framed with leading and trailing 0x00 delimiters: [0x00][COBS(raw)][0x00].
 * @return Total wire bytes written (> 0) on success, or 0 on error / insufficient out_cap.
 */
size_t bsp_cobs_tlv_encode_frame(uint16_t type,
                                 const uint8_t *value,
                                 uint16_t value_len,
                                 bsp_crc16_mode_t crc_mode,
                                 uint8_t *out_wire,
                                 size_t out_cap);

/**
 * @brief  Initialize streaming receiver with caller-owned static scratch buffers.
 */
bool bsp_cobs_tlv_rx_init(bsp_cobs_tlv_rx_t *rx,
                          bsp_crc16_mode_t crc_mode,
                          uint8_t *encoded_buf,
                          size_t encoded_cap,
                          uint8_t *decoded_buf,
                          size_t decoded_cap);

/**
 * @brief  Reset parser buffers and clear overflow state (preserves statistics unless re-inited).
 */
void bsp_cobs_tlv_rx_reset(bsp_cobs_tlv_rx_t *rx);

/**
 * @brief  Feed a single received byte into the COBS + CRC16 TLV state machine.
 * @return BSP_COBS_TLV_FRAME_OK when out_frame is populated, BSP_COBS_TLV_INCOMPLETE while
 *         accumulating, or negative error code when a corrupted/overflowed chunk closes.
 */
bsp_cobs_tlv_status_t bsp_cobs_tlv_rx_feed_byte(bsp_cobs_tlv_rx_t *rx,
                                                uint8_t byte,
                                                bsp_cobs_tlv_frame_t *out_frame);

/**
 * @brief  Feed an arbitrary byte chunk (handles half packets, sticky frames, and noise).
 * @return Number of valid frames delivered to on_frame callback.
 */
size_t bsp_cobs_tlv_rx_feed_chunk(bsp_cobs_tlv_rx_t *rx,
                                  const uint8_t *data,
                                  size_t len,
                                  bsp_cobs_tlv_on_frame_fn on_frame,
                                  void *user_ctx);

#ifdef __cplusplus
}
#endif

#endif /* BSP_COBS_TLV_H */
