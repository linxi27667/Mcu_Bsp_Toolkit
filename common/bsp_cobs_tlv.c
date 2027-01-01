/**
 * @file    bsp_cobs_tlv.c
 * @brief   Zero-heap COBS + CRC16 (CCITT / Modbus) streaming TLV frame engine
 */

#include "bsp_cobs_tlv.h"

#include <string.h>

/* ================= 1. CRC-16 Primitives ================= */

static uint16_t crc16_ccitt_update(uint16_t crc, const uint8_t *data, size_t len)
{
    for (size_t i = 0U; i < len; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8U);
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)((crc << 1U) ^ 0x1021U);
            } else {
                crc = (uint16_t)(crc << 1U);
            }
        }
    }
    return crc;
}

static uint16_t crc16_modbus_update(uint16_t crc, const uint8_t *data, size_t len)
{
    for (size_t i = 0U; i < len; ++i) {
        crc ^= (uint16_t)data[i];
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            if ((crc & 0x0001U) != 0U) {
                crc = (uint16_t)((crc >> 1U) ^ 0xA001U);
            } else {
                crc = (uint16_t)(crc >> 1U);
            }
        }
    }
    return crc;
}

static uint16_t crc16_update(bsp_crc16_mode_t mode, uint16_t crc, const uint8_t *data, size_t len)
{
    if (mode == BSP_CRC16_MODBUS) {
        return crc16_modbus_update(crc, data, len);
    }
    return crc16_ccitt_update(crc, data, len);
}

uint16_t bsp_crc16_ccitt(const uint8_t *data, size_t len)
{
    if ((data == NULL) && (len > 0U)) {
        return 0U;
    }
    return crc16_ccitt_update(0xFFFFU, data, len);
}

uint16_t bsp_crc16_modbus(const uint8_t *data, size_t len)
{
    if ((data == NULL) && (len > 0U)) {
        return 0U;
    }
    return crc16_modbus_update(0xFFFFU, data, len);
}

uint16_t bsp_crc16_calc(bsp_crc16_mode_t mode, const uint8_t *data, size_t len)
{
    if ((data == NULL) && (len > 0U)) {
        return 0U;
    }
    return crc16_update(mode, 0xFFFFU, data, len);
}

/* ================= 2. Streaming Single-Pass COBS Encoder Helper ================= */

typedef struct {
    uint8_t *dst;
    size_t cap;
    size_t write_idx;
    size_t code_idx;
    uint8_t code;
    bool error;
} cobs_enc_ctx_t;

static void cobs_enc_begin(cobs_enc_ctx_t *ctx, uint8_t *dst, size_t cap)
{
    ctx->dst = dst;
    ctx->cap = cap;
    ctx->write_idx = 1U;
    ctx->code_idx = 0U;
    ctx->code = 1U;
    ctx->error = (dst == NULL) || (cap < 1U);
}

static void cobs_enc_put_byte(cobs_enc_ctx_t *ctx, uint8_t byte)
{
    if (ctx->error) {
        return;
    }
    if (byte == BSP_COBS_DELIMITER) {
        ctx->dst[ctx->code_idx] = ctx->code;
        if (ctx->write_idx >= ctx->cap) {
            ctx->error = true;
            return;
        }
        ctx->code_idx = ctx->write_idx;
        ctx->write_idx += 1U;
        ctx->code = 1U;
    } else {
        if (ctx->write_idx >= ctx->cap) {
            ctx->error = true;
            return;
        }
        ctx->dst[ctx->write_idx] = byte;
        ctx->write_idx += 1U;
        ctx->code += 1U;
        if (ctx->code == 0xFFU) {
            ctx->dst[ctx->code_idx] = ctx->code;
            if (ctx->write_idx >= ctx->cap) {
                /* Wait: if this is the exact final byte of the input, no trailing block needed
                 * ONLY if we defer allocating next code slot until another byte arrives?
                 * Standard COBS emits a trailing 0x01 after a 254-byte non-zero block, OR omits it.
                 * Emitting a fresh code slot keeps encoder/decoder 100% canonical & unambiguous! */
                ctx->error = true;
                return;
            }
            ctx->code_idx = ctx->write_idx;
            ctx->write_idx += 1U;
            ctx->code = 1U;
        }
    }
}

static void cobs_enc_put_bytes(cobs_enc_ctx_t *ctx, const uint8_t *data, size_t len)
{
    for (size_t i = 0U; i < len; ++i) {
        cobs_enc_put_byte(ctx, data[i]);
    }
}

static size_t cobs_enc_finish(cobs_enc_ctx_t *ctx)
{
    if (ctx->error) {
        return 0U;
    }
    ctx->dst[ctx->code_idx] = ctx->code;
    return ctx->write_idx;
}

/* ================= 3. Pure COBS Primitives ================= */

size_t bsp_cobs_encode(const uint8_t *src, size_t src_len, uint8_t *dst, size_t dst_cap)
{
    if ((dst == NULL) || ((src == NULL) && (src_len > 0U))) {
        return 0U;
    }
    cobs_enc_ctx_t ctx;
    cobs_enc_begin(&ctx, dst, dst_cap);
    cobs_enc_put_bytes(&ctx, src, src_len);
    return cobs_enc_finish(&ctx);
}

bool bsp_cobs_decode(const uint8_t *src,
                     size_t src_len,
                     uint8_t *dst,
                     size_t dst_cap,
                     size_t *out_len)
{
    if ((src == NULL) || (out_len == NULL) || (src_len == 0U) ||
        ((dst == NULL) && (dst_cap > 0U))) {
        return false;
    }

    size_t read_idx = 0U;
    size_t write_idx = 0U;

    while (read_idx < src_len) {
        const uint8_t code = src[read_idx];
        if (code == BSP_COBS_DELIMITER) {
            return false;
        }
        read_idx += 1U;

        const size_t copy_len = (size_t)(code - 1U);
        if ((read_idx + copy_len) > src_len) {
            return false;
        }
        if ((write_idx + copy_len) > dst_cap) {
            return false;
        }

        for (size_t i = 0U; i < copy_len; ++i) {
            const uint8_t b = src[read_idx + i];
            if (b == BSP_COBS_DELIMITER) {
                return false;
            }
            dst[write_idx + i] = b;
        }
        read_idx += copy_len;
        write_idx += copy_len;

        /* Append implicit zero delimiter when code < 0xFF and more blocks remain */
        if ((code < 0xFFU) && (read_idx < src_len)) {
            if (write_idx >= dst_cap) {
                return false;
            }
            dst[write_idx] = BSP_COBS_DELIMITER;
            write_idx += 1U;
        }
    }

    *out_len = write_idx;
    return true;
}

/* ================= 4. TLV Frame Encoder & Streaming Receiver ================= */

size_t bsp_cobs_tlv_encode_frame(uint16_t type,
                                 const uint8_t *value,
                                 uint16_t value_len,
                                 bsp_crc16_mode_t crc_mode,
                                 uint8_t *out_wire,
                                 size_t out_cap)
{
    if ((out_wire == NULL) || ((value == NULL) && (value_len > 0U)) || (out_cap < 3U)) {
        return 0U;
    }

    uint8_t hdr[BSP_COBS_TLV_HEADER_SIZE];
    hdr[0] = (uint8_t)(type & 0xFFU);
    hdr[1] = (uint8_t)((type >> 8U) & 0xFFU);
    hdr[2] = (uint8_t)(value_len & 0xFFU);
    hdr[3] = (uint8_t)((value_len >> 8U) & 0xFFU);

    uint16_t crc = 0xFFFFU;
    crc = crc16_update(crc_mode, crc, hdr, sizeof(hdr));
    if (value_len > 0U) {
        crc = crc16_update(crc_mode, crc, value, value_len);
    }

    uint8_t crc_le[BSP_COBS_TLV_CRC_SIZE];
    crc_le[0] = (uint8_t)(crc & 0xFFU);
    crc_le[1] = (uint8_t)((crc >> 8U) & 0xFFU);

    /* Leading 0x00 flushes any prior line noise before this frame */
    out_wire[0] = BSP_COBS_DELIMITER;

    cobs_enc_ctx_t ctx;
    cobs_enc_begin(&ctx, out_wire + 1U, out_cap - 2U);
    cobs_enc_put_bytes(&ctx, hdr, sizeof(hdr));
    if (value_len > 0U) {
        cobs_enc_put_bytes(&ctx, value, value_len);
    }
    cobs_enc_put_bytes(&ctx, crc_le, sizeof(crc_le));

    const size_t enc_len = cobs_enc_finish(&ctx);
    if (enc_len == 0U) {
        return 0U;
    }

    /* Trailing 0x00 terminates the COBS frame */
    out_wire[1U + enc_len] = BSP_COBS_DELIMITER;
    return enc_len + 2U;
}

bool bsp_cobs_tlv_rx_init(bsp_cobs_tlv_rx_t *rx,
                          bsp_crc16_mode_t crc_mode,
                          uint8_t *encoded_buf,
                          size_t encoded_cap,
                          uint8_t *decoded_buf,
                          size_t decoded_cap)
{
    if ((rx == NULL) || (encoded_buf == NULL) || (decoded_buf == NULL) ||
        (encoded_cap < BSP_COBS_MAX_ENCODED_LEN(BSP_COBS_TLV_OVERHEAD)) ||
        (decoded_cap < BSP_COBS_TLV_OVERHEAD)) {
        return false;
    }
    memset(rx, 0, sizeof(*rx));
    rx->crc_mode = crc_mode;
    rx->encoded_buf = encoded_buf;
    rx->encoded_cap = encoded_cap;
    rx->decoded_buf = decoded_buf;
    rx->decoded_cap = decoded_cap;
    rx->initialized = true;
    return true;
}

void bsp_cobs_tlv_rx_reset(bsp_cobs_tlv_rx_t *rx)
{
    if ((rx == NULL) || !rx->initialized) {
        return;
    }
    rx->encoded_len = 0U;
    rx->overflowed = false;
}

bsp_cobs_tlv_status_t bsp_cobs_tlv_rx_feed_byte(bsp_cobs_tlv_rx_t *rx,
                                                uint8_t byte,
                                                bsp_cobs_tlv_frame_t *out_frame)
{
    if ((rx == NULL) || !rx->initialized) {
        return BSP_COBS_TLV_ERR_INVALID_ARG;
    }

    if (byte != BSP_COBS_DELIMITER) {
        if (!rx->overflowed) {
            if (rx->encoded_len < rx->encoded_cap) {
                rx->encoded_buf[rx->encoded_len] = byte;
                rx->encoded_len += 1U;
            } else {
                rx->overflowed = true;
            }
        }
        return BSP_COBS_TLV_INCOMPLETE;
    }

    /* Delimiter 0x00 received: finalize accumulated chunk */
    if (rx->overflowed) {
        rx->encoded_len = 0U;
        rx->overflowed = false;
        rx->err_overflow += 1U;
        return BSP_COBS_TLV_ERR_OVERFLOW;
    }

    if (rx->encoded_len == 0U) {
        /* Consecutive/leading 0x00 idle delimiters are silently ignored */
        return BSP_COBS_TLV_INCOMPLETE;
    }

    const size_t chunk_len = rx->encoded_len;
    rx->encoded_len = 0U;

    size_t dec_len = 0U;
    if (!bsp_cobs_decode(rx->encoded_buf, chunk_len, rx->decoded_buf, rx->decoded_cap, &dec_len)) {
        rx->err_cobs += 1U;
        return BSP_COBS_TLV_ERR_COBS;
    }

    if (dec_len < BSP_COBS_TLV_OVERHEAD) {
        rx->err_length += 1U;
        return BSP_COBS_TLV_ERR_LENGTH;
    }

    const uint16_t type = (uint16_t)((uint16_t)rx->decoded_buf[0] |
                                     ((uint16_t)rx->decoded_buf[1] << 8U));
    const uint16_t val_len = (uint16_t)((uint16_t)rx->decoded_buf[2] |
                                        ((uint16_t)rx->decoded_buf[3] << 8U));

    if (dec_len != ((size_t)val_len + BSP_COBS_TLV_OVERHEAD)) {
        rx->err_length += 1U;
        return BSP_COBS_TLV_ERR_LENGTH;
    }

    const size_t crc_offset = BSP_COBS_TLV_HEADER_SIZE + (size_t)val_len;
    const uint16_t rx_crc = (uint16_t)((uint16_t)rx->decoded_buf[crc_offset] |
                                       ((uint16_t)rx->decoded_buf[crc_offset + 1U] << 8U));
    const uint16_t calc_crc = bsp_crc16_calc(rx->crc_mode, rx->decoded_buf, crc_offset);

    if (rx_crc != calc_crc) {
        rx->err_crc += 1U;
        return BSP_COBS_TLV_ERR_CRC;
    }

    rx->frames_ok += 1U;
    if (out_frame != NULL) {
        out_frame->type = type;
        out_frame->length = val_len;
        out_frame->value = (val_len > 0U) ? (rx->decoded_buf + BSP_COBS_TLV_HEADER_SIZE) : NULL;
        out_frame->crc16 = rx_crc;
    }
    return BSP_COBS_TLV_FRAME_OK;
}

size_t bsp_cobs_tlv_rx_feed_chunk(bsp_cobs_tlv_rx_t *rx,
                                  const uint8_t *data,
                                  size_t len,
                                  bsp_cobs_tlv_on_frame_fn on_frame,
                                  void *user_ctx)
{
    if ((rx == NULL) || !rx->initialized || ((data == NULL) && (len > 0U))) {
        return 0U;
    }
    size_t ok_count = 0U;
    for (size_t i = 0U; i < len; ++i) {
        bsp_cobs_tlv_frame_t frame;
        if (bsp_cobs_tlv_rx_feed_byte(rx, data[i], &frame) == BSP_COBS_TLV_FRAME_OK) {
            ok_count += 1U;
            if (on_frame != NULL) {
                on_frame(&frame, user_ctx);
            }
        }
    }
    return ok_count;
}
