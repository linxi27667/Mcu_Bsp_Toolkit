/**
 * @file    test_bsp_cobs_tlv.c
 * @brief   Host C11 behavioral unit tests for common/bsp_cobs_tlv
 *          (zero-heap COBS, CRC16-CCITT/Modbus, 0x00/0xFF payloads, half/sticky packets, noise & bit-flips)
 */
#include "unity_lite.h"

#include "bsp_cobs_tlv.h"

#include <string.h>

typedef struct {
    uint16_t types[8];
    uint16_t lengths[8];
    uint8_t payloads[8][320];
    size_t count;
} capture_ctx_t;

static void on_frame_capture(const bsp_cobs_tlv_frame_t *frame, void *user_ctx)
{
    capture_ctx_t *ctx = (capture_ctx_t *)user_ctx;
    if (ctx->count < 8U) {
        const size_t idx = ctx->count;
        ctx->types[idx] = frame->type;
        ctx->lengths[idx] = frame->length;
        if ((frame->length > 0U) && (frame->length <= sizeof(ctx->payloads[idx]))) {
            memcpy(ctx->payloads[idx], frame->value, frame->length);
        }
        ctx->count += 1U;
    }
}

static void assert_no_interior_zero(const uint8_t *buf, size_t len)
{
    for (size_t i = 0U; i < len; ++i) {
        ASSERT_TRUE(buf[i] != BSP_COBS_DELIMITER);
    }
}

static void test_crc16_ccitt_and_modbus_standard_vectors(void)
{
    const uint8_t check_vec[9] = { '1', '2', '3', '4', '5', '6', '7', '8', '9' };
    ASSERT_EQ_U32(0x29B1U, bsp_crc16_ccitt(check_vec, sizeof(check_vec)));
    ASSERT_EQ_U32(0x4B37U, bsp_crc16_modbus(check_vec, sizeof(check_vec)));
    ASSERT_EQ_U32(0x29B1U, bsp_crc16_calc(BSP_CRC16_CCITT, check_vec, sizeof(check_vec)));
    ASSERT_EQ_U32(0x4B37U, bsp_crc16_calc(BSP_CRC16_MODBUS, check_vec, sizeof(check_vec)));
    ASSERT_EQ_U32(0xFFFFU, bsp_crc16_ccitt(check_vec, 0U));
    ASSERT_EQ_U32(0xFFFFU, bsp_crc16_modbus(check_vec, 0U));
}

static void test_cobs_roundtrip_edge_payloads(void)
{
    static const size_t test_lens[] = { 0U, 1U, 2U, 16U, 253U, 254U, 255U, 300U, 508U, 512U };
    uint8_t raw[520];
    uint8_t enc[BSP_COBS_MAX_ENCODED_LEN(520U)];
    uint8_t dec[520];

    for (int pattern = 0; pattern < 3; ++pattern) {
        for (size_t k = 0U; k < (sizeof(test_lens) / sizeof(test_lens[0])); ++k) {
            const size_t n = test_lens[k];
            for (size_t i = 0U; i < n; ++i) {
                if (pattern == 0) {
                    raw[i] = 0x00U;
                } else if (pattern == 1) {
                    raw[i] = 0xFFU;
                } else {
                    raw[i] = (i == 254U) ? 0x00U : (uint8_t)((i * 37U + 13U) & 0xFFU);
                }
            }

            const size_t enc_len = bsp_cobs_encode(raw, n, enc, sizeof(enc));
            ASSERT_TRUE(enc_len > 0U);
            ASSERT_TRUE(enc_len <= BSP_COBS_MAX_ENCODED_LEN(n));
            assert_no_interior_zero(enc, enc_len);

            size_t dec_len = 9999U;
            ASSERT_TRUE(bsp_cobs_decode(enc, enc_len, dec, sizeof(dec), &dec_len));
            ASSERT_EQ_U32(n, dec_len);
            if (n > 0U) {
                ASSERT_MEM_EQ(raw, dec, n);
            }
        }
    }

    /* Decode rejects embedded 0x00 and truncated code block */
    uint8_t bad_zero[3] = { 0x03U, 0x00U, 0x01U };
    uint8_t bad_trunc[3] = { 0x05U, 0x11U, 0x22U };
    size_t out_n = 0U;
    ASSERT_FALSE(bsp_cobs_decode(bad_zero, sizeof(bad_zero), dec, sizeof(dec), &out_n));
    ASSERT_FALSE(bsp_cobs_decode(bad_trunc, sizeof(bad_trunc), dec, sizeof(dec), &out_n));
}

static void test_cobs_tlv_all_zero_and_all_ff_payloads(void)
{
    uint8_t enc_buf[400];
    uint8_t dec_buf[400];
    uint8_t wire[BSP_COBS_TLV_MAX_WIRE_LEN(300U)];
    uint8_t payload[270];

    const bsp_crc16_mode_t modes[2] = { BSP_CRC16_CCITT, BSP_CRC16_MODBUS };
    for (int m = 0; m < 2; ++m) {
        bsp_cobs_tlv_rx_t rx;
        ASSERT_TRUE(bsp_cobs_tlv_rx_init(&rx, modes[m], enc_buf, sizeof(enc_buf), dec_buf, sizeof(dec_buf)));

        /* 1. Empty payload (0 bytes) */
        size_t wlen = bsp_cobs_tlv_encode_frame(0x0101U, NULL, 0U, modes[m], wire, sizeof(wire));
        ASSERT_TRUE(wlen >= 3U);
        ASSERT_EQ_U32(BSP_COBS_DELIMITER, wire[0]);
        ASSERT_EQ_U32(BSP_COBS_DELIMITER, wire[wlen - 1U]);
        assert_no_interior_zero(wire + 1U, wlen - 2U);

        capture_ctx_t cap;
        memset(&cap, 0, sizeof(cap));
        ASSERT_EQ_U32(1U, bsp_cobs_tlv_rx_feed_chunk(&rx, wire, wlen, on_frame_capture, &cap));
        ASSERT_EQ_U32(0x0101U, cap.types[0]);
        ASSERT_EQ_U32(0U, cap.lengths[0]);

        /* 2. All-0x00 payload (260 bytes > 254 COBS block boundary) */
        memset(payload, 0x00, 260U);
        wlen = bsp_cobs_tlv_encode_frame(0x0202U, payload, 260U, modes[m], wire, sizeof(wire));
        ASSERT_TRUE(wlen > 0U);
        assert_no_interior_zero(wire + 1U, wlen - 2U);
        ASSERT_EQ_U32(1U, bsp_cobs_tlv_rx_feed_chunk(&rx, wire, wlen, on_frame_capture, &cap));
        ASSERT_EQ_U32(0x0202U, cap.types[1]);
        ASSERT_EQ_U32(260U, cap.lengths[1]);
        ASSERT_MEM_EQ(payload, cap.payloads[1], 260U);

        /* 3. All-0xFF payload (260 bytes > 254 COBS block boundary) */
        memset(payload, 0xFF, 260U);
        wlen = bsp_cobs_tlv_encode_frame(0xFFFFU, payload, 260U, modes[m], wire, sizeof(wire));
        ASSERT_TRUE(wlen > 0U);
        assert_no_interior_zero(wire + 1U, wlen - 2U);
        ASSERT_EQ_U32(1U, bsp_cobs_tlv_rx_feed_chunk(&rx, wire, wlen, on_frame_capture, &cap));
        ASSERT_EQ_U32(0xFFFFU, cap.types[2]);
        ASSERT_EQ_U32(260U, cap.lengths[2]);
        ASSERT_MEM_EQ(payload, cap.payloads[2], 260U);
        ASSERT_EQ_U32(3U, rx.frames_ok);
    }
}

static void test_cobs_tlv_half_packets_and_sticky_multi_frames(void)
{
    uint8_t enc_buf[256];
    uint8_t dec_buf[256];
    bsp_cobs_tlv_rx_t rx;
    ASSERT_TRUE(bsp_cobs_tlv_rx_init(&rx, BSP_CRC16_CCITT, enc_buf, sizeof(enc_buf), dec_buf, sizeof(dec_buf)));

    const uint8_t p1[5] = { 0x00U, 0x11U, 0x00U, 0x22U, 0x00U };
    const uint8_t p2[8] = { 0xAAU, 0xBBU, 0xCCU, 0xDDU, 0xEEU, 0xFFU, 0x01U, 0x02U };
    const uint8_t p3[3] = { 0x7FU, 0x80U, 0x00U };

    uint8_t stream[256];
    size_t pos = 0U;
    size_t f1_len = bsp_cobs_tlv_encode_frame(0x10U, p1, sizeof(p1), BSP_CRC16_CCITT, stream + pos, sizeof(stream) - pos);
    ASSERT_TRUE(f1_len > 0U);
    pos += f1_len;
    /* Also test back-to-back sticky frame WITHOUT redundant leading 0x00 */
    uint8_t tmp[64];
    size_t f2_len = bsp_cobs_tlv_encode_frame(0x20U, p2, sizeof(p2), BSP_CRC16_CCITT, tmp, sizeof(tmp));
    ASSERT_TRUE(f2_len > 1U);
    memcpy(stream + pos, tmp + 1U, f2_len - 1U);
    pos += (f2_len - 1U);

    size_t f3_len = bsp_cobs_tlv_encode_frame(0x30U, p3, sizeof(p3), BSP_CRC16_CCITT, stream + pos, sizeof(stream) - pos);
    ASSERT_TRUE(f3_len > 0U);
    pos += f3_len;

    capture_ctx_t cap;
    memset(&cap, 0, sizeof(cap));

    /* Split across jagged half-packet & sticky boundaries: 4B, 5B, 17B, remainder */
    size_t off = 0U;
    const size_t cuts[3] = { 4U, 5U, 17U };
    for (size_t i = 0U; i < 3U; ++i) {
        const size_t n = (cuts[i] <= (pos - off)) ? cuts[i] : (pos - off);
        (void)bsp_cobs_tlv_rx_feed_chunk(&rx, stream + off, n, on_frame_capture, &cap);
        off += n;
    }
    (void)bsp_cobs_tlv_rx_feed_chunk(&rx, stream + off, pos - off, on_frame_capture, &cap);

    ASSERT_EQ_U32(3U, cap.count);
    ASSERT_EQ_U32(0x10U, cap.types[0]);
    ASSERT_MEM_EQ(p1, cap.payloads[0], sizeof(p1));
    ASSERT_EQ_U32(0x20U, cap.types[1]);
    ASSERT_MEM_EQ(p2, cap.payloads[1], sizeof(p2));
    ASSERT_EQ_U32(0x30U, cap.types[2]);
    ASSERT_MEM_EQ(p3, cap.payloads[2], sizeof(p3));
    ASSERT_EQ_U32(0U, rx.err_cobs + rx.err_crc + rx.err_length + rx.err_overflow);
}

static void test_cobs_tlv_leading_noise_and_overflow_recovery(void)
{
    /* Deliberately tight rx buffer (32 bytes) to exercise overflow recovery */
    uint8_t enc_buf[32];
    uint8_t dec_buf[32];
    bsp_cobs_tlv_rx_t rx;
    ASSERT_TRUE(bsp_cobs_tlv_rx_init(&rx, BSP_CRC16_MODBUS, enc_buf, sizeof(enc_buf), dec_buf, sizeof(dec_buf)));

    /* 1. Short leading line noise before frame 1 */
    const uint8_t leading_noise[6] = { 0xDEU, 0xADU, 0xBEU, 0xEFU, 0x55U, 0xAAU };
    const uint8_t good_payload[4] = { 0x01U, 0x00U, 0x02U, 0xFFU };
    uint8_t wire[64];
    const size_t wlen = bsp_cobs_tlv_encode_frame(0x0405U, good_payload, sizeof(good_payload),
                                                  BSP_CRC16_MODBUS, wire, sizeof(wire));
    ASSERT_TRUE(wlen > 0U);

    capture_ctx_t cap;
    memset(&cap, 0, sizeof(cap));
    ASSERT_EQ_U32(0U, bsp_cobs_tlv_rx_feed_chunk(&rx, leading_noise, sizeof(leading_noise), on_frame_capture, &cap));
    ASSERT_EQ_U32(1U, bsp_cobs_tlv_rx_feed_chunk(&rx, wire, wlen, on_frame_capture, &cap));
    ASSERT_TRUE((rx.err_cobs + rx.err_crc + rx.err_length) >= 1U);
    ASSERT_EQ_U32(0x0405U, cap.types[0]);
    ASSERT_MEM_EQ(good_payload, cap.payloads[0], sizeof(good_payload));

    /* 2. Oversized non-zero burst (>32 bytes) triggers ERR_OVERFLOW, then recovers cleanly */
    uint8_t burst[48];
    memset(burst, 0x5AU, sizeof(burst));
    ASSERT_EQ_U32(0U, bsp_cobs_tlv_rx_feed_chunk(&rx, burst, sizeof(burst), on_frame_capture, &cap));
    /* Next valid frame's leading 0x00 closes overflow chunk, then frame decodes cleanly */
    ASSERT_EQ_U32(1U, bsp_cobs_tlv_rx_feed_chunk(&rx, wire, wlen, on_frame_capture, &cap));
    ASSERT_EQ_U32(1U, rx.err_overflow);
    ASSERT_EQ_U32(2U, cap.count);
    ASSERT_MEM_EQ(good_payload, cap.payloads[1], sizeof(good_payload));
}

static void test_cobs_tlv_every_bitflip_rejected(void)
{
    uint8_t enc_buf[128];
    uint8_t dec_buf[128];
    const uint8_t payload[12] = { 0x10U, 0x00U, 0x20U, 0xFFU, 0x55U, 0xAAU,
                                  0x00U, 0x00U, 0x99U, 0x88U, 0x77U, 0x66U };
    uint8_t clean_wire[64];
    const size_t wlen = bsp_cobs_tlv_encode_frame(0x1234U, payload, sizeof(payload),
                                                  BSP_CRC16_CCITT, clean_wire, sizeof(clean_wire));
    ASSERT_TRUE(wlen > 4U);

    /* Flip every single bit in the interior COBS body and assert zero false accepts */
    for (size_t byte_idx = 1U; byte_idx < (wlen - 1U); ++byte_idx) {
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            uint8_t corrupted[64];
            memcpy(corrupted, clean_wire, wlen);
            corrupted[byte_idx] ^= (uint8_t)(1U << bit);

            bsp_cobs_tlv_rx_t rx;
            ASSERT_TRUE(bsp_cobs_tlv_rx_init(&rx, BSP_CRC16_CCITT, enc_buf, sizeof(enc_buf), dec_buf, sizeof(dec_buf)));
            capture_ctx_t cap;
            memset(&cap, 0, sizeof(cap));
            const size_t ok = bsp_cobs_tlv_rx_feed_chunk(&rx, corrupted, wlen, on_frame_capture, &cap);
            ASSERT_EQ_U32(0U, ok);
            ASSERT_TRUE((rx.err_crc + rx.err_cobs + rx.err_length) >= 1U);
        }
    }
}

int main(void)
{
    RUN_TEST(test_crc16_ccitt_and_modbus_standard_vectors);
    RUN_TEST(test_cobs_roundtrip_edge_payloads);
    RUN_TEST(test_cobs_tlv_all_zero_and_all_ff_payloads);
    RUN_TEST(test_cobs_tlv_half_packets_and_sticky_multi_frames);
    RUN_TEST(test_cobs_tlv_leading_noise_and_overflow_recovery);
    RUN_TEST(test_cobs_tlv_every_bitflip_rejected);
    UL_SUMMARY("bsp_cobs_tlv");
}
