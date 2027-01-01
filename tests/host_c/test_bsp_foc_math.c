/**
 * @file    test_bsp_foc_math.c
 * @brief   Host C11 behavioral unit tests for common/bsp_foc_math (Clarke/Park/CircleLimit/7-seg SVPWM)
 */
#include "unity_lite.h"

#include "bsp_foc_math.h"

#include <math.h>

static void test_clarke_park_roundtrip_all_angles(void)
{
    for (int deg = 0; deg < 360; deg += 5) {
        const float theta = ((float)deg) * (BSP_FOC_TWO_PI / 360.0f);
        const float amp = 12.5f;
        bsp_foc_abc_t abc_in;
        abc_in.a = amp * cosf(theta);
        abc_in.b = amp * cosf(theta - (BSP_FOC_TWO_PI / 3.0f));
        abc_in.c = amp * cosf(theta + (BSP_FOC_TWO_PI / 3.0f));

        /* Balanced 3-phase sum must be ~0 */
        ASSERT_NEAR_F(0.0f, abc_in.a + abc_in.b + abc_in.c, 1e-4f);

        bsp_foc_ab_t ab_2ph;
        bsp_foc_ab_t ab_3ph;
        ASSERT_TRUE(bsp_foc_clarke_2ph(abc_in.a, abc_in.b, &ab_2ph));
        ASSERT_TRUE(bsp_foc_clarke_3ph(&abc_in, &ab_3ph));
        ASSERT_NEAR_F(ab_3ph.alpha, ab_2ph.alpha, 1e-4f);
        ASSERT_NEAR_F(ab_3ph.beta, ab_2ph.beta, 1e-4f);

        /* Inverse Clarke must recover original balanced 3-phase quantities */
        bsp_foc_abc_t abc_rec;
        ASSERT_TRUE(bsp_foc_inv_clarke(&ab_3ph, &abc_rec));
        ASSERT_NEAR_F(abc_in.a, abc_rec.a, 1e-4f);
        ASSERT_NEAR_F(abc_in.b, abc_rec.b, 1e-4f);
        ASSERT_NEAR_F(abc_in.c, abc_rec.c, 1e-4f);

        /* Park at synchronous angle theta aligns vector purely onto d-axis */
        bsp_foc_sincos_t sc;
        bsp_foc_dq_t dq;
        ASSERT_TRUE(bsp_foc_sincos(theta, &sc));
        ASSERT_TRUE(bsp_foc_park(&ab_3ph, &sc, &dq));
        ASSERT_NEAR_F(amp, dq.d, 1e-4f);
        ASSERT_NEAR_F(0.0f, dq.q, 1e-4f);

        /* Inverse Park roundtrip */
        bsp_foc_ab_t ab_rec;
        ASSERT_TRUE(bsp_foc_inv_park(&dq, &sc, &ab_rec));
        ASSERT_NEAR_F(ab_3ph.alpha, ab_rec.alpha, 1e-4f);
        ASSERT_NEAR_F(ab_3ph.beta, ab_rec.beta, 1e-4f);
    }
}

static void test_circle_limit_preserves_angle_and_clamps_magnitude(void)
{
    /* Inside limit: untouched */
    float x = 3.0f;
    float y = 4.0f;
    ASSERT_FALSE(bsp_foc_circle_limit(&x, &y, 10.0f));
    ASSERT_NEAR_F(3.0f, x, 1e-6f);
    ASSERT_NEAR_F(4.0f, y, 1e-6f);

    /* Outside limit: magnitude clamped, angle preserved */
    bsp_foc_dq_t vdq = { .d = 12.0f, .q = -16.0f };
    const float orig_angle = atan2f(vdq.q, vdq.d);
    ASSERT_TRUE(bsp_foc_dq_circle_limit(&vdq, 10.0f));
    ASSERT_NEAR_F(10.0f, sqrtf(vdq.d * vdq.d + vdq.q * vdq.q), 1e-5f);
    ASSERT_NEAR_F(orig_angle, atan2f(vdq.q, vdq.d), 1e-5f);

    /* Zero/negative max_mag safely zeroes vector */
    float zx = 5.0f;
    float zy = -2.0f;
    ASSERT_TRUE(bsp_foc_circle_limit(&zx, &zy, 0.0f));
    ASSERT_NEAR_F(0.0f, zx, 1e-6f);
    ASSERT_NEAR_F(0.0f, zy, 1e-6f);
}

static void test_svpwm_sectors_continuity_symmetry_and_reconstruction(void)
{
    const float v_bus = 24.0f;
    const float v_max = v_bus * BSP_FOC_INV_SQRT3;
    const float mod_levels[4] = { 0.0f, 0.35f, 0.75f, 0.99f };

    for (size_t m = 0U; m < 4U; ++m) {
        const float mag = v_max * mod_levels[m];
        uint8_t seen_mask = 0U;
        uint8_t prev_sector = 0U;
        bsp_foc_svpwm_t prev_pwm;
        bool has_prev = false;

        /* 720 steps (0.5 deg spacing) across full electrical revolution */
        for (int step = 0; step < 720; ++step) {
            /* Offset by +0.25 deg so angle never sits ambiguously on exact 60-deg edge */
            const float deg = ((float)step * 0.5f) + 0.25f;
            const float rad = deg * (BSP_FOC_TWO_PI / 360.0f);
            bsp_foc_ab_t v_ref = { .alpha = mag * cosf(rad), .beta = mag * sinf(rad) };
            bsp_foc_svpwm_t pwm;

            ASSERT_TRUE(bsp_foc_svpwm_calc(&v_ref, v_bus, 1.0f, &pwm));
            ASSERT_FALSE(pwm.overmodulated);
            ASSERT_TRUE((pwm.sector >= 1U) && (pwm.sector <= 6U));

            /* Duties strictly bounded in [0, 1] and dwell times sum to 1 */
            ASSERT_TRUE((pwm.duty_a >= 0.0f) && (pwm.duty_a <= 1.0f));
            ASSERT_TRUE((pwm.duty_b >= 0.0f) && (pwm.duty_b <= 1.0f));
            ASSERT_TRUE((pwm.duty_c >= 0.0f) && (pwm.duty_c <= 1.0f));
            ASSERT_NEAR_F(1.0f, pwm.t0 + pwm.t1 + pwm.t2, 1e-4f);

            /* 7-segment symmetric zero-vector distribution: d_min == 1 - d_max == t0/2 */
            float d_min = pwm.duty_a;
            float d_max = pwm.duty_a;
            if (pwm.duty_b < d_min) { d_min = pwm.duty_b; }
            if (pwm.duty_c < d_min) { d_min = pwm.duty_c; }
            if (pwm.duty_b > d_max) { d_max = pwm.duty_b; }
            if (pwm.duty_c > d_max) { d_max = pwm.duty_c; }
            ASSERT_NEAR_F(0.5f * pwm.t0, d_min, 1e-4f);
            ASSERT_NEAR_F(0.5f * pwm.t0, 1.0f - d_max, 1e-4f);

            /* Three-phase symmetric voltage reconstruction error gate */
            bsp_foc_ab_t v_rec;
            bsp_foc_abc_t v_abc_rec;
            ASSERT_TRUE(bsp_foc_svpwm_reconstruct_ab(&pwm, v_bus, &v_rec));
            ASSERT_TRUE(bsp_foc_svpwm_reconstruct_abc(&pwm, v_bus, &v_abc_rec));
            ASSERT_NEAR_F(0.0f, v_abc_rec.a + v_abc_rec.b + v_abc_rec.c, 1e-3f);
            const float err_ab = hypotf(v_rec.alpha - v_ref.alpha, v_rec.beta - v_ref.beta);
            ASSERT_TRUE(err_ab < 1e-3f);

            if (mag > 0.0f) {
                const uint8_t expected_sector = (uint8_t)((int)(deg / 60.0f) + 1);
                ASSERT_EQ_INT(expected_sector, pwm.sector);
                seen_mask |= (uint8_t)(1U << (pwm.sector - 1U));
                if (has_prev) {
                    /* Monotonic sector transition & duty continuity across sector boundaries */
                    ASSERT_TRUE((pwm.sector == prev_sector) || (pwm.sector == (uint8_t)(prev_sector + 1U)));
                    ASSERT_TRUE(fabsf(pwm.duty_a - prev_pwm.duty_a) < 0.02f);
                    ASSERT_TRUE(fabsf(pwm.duty_b - prev_pwm.duty_b) < 0.02f);
                    ASSERT_TRUE(fabsf(pwm.duty_c - prev_pwm.duty_c) < 0.02f);
                }
                prev_sector = pwm.sector;
                prev_pwm = pwm;
                has_prev = true;
            } else {
                ASSERT_NEAR_F(0.5f, pwm.duty_a, 1e-5f);
                ASSERT_NEAR_F(0.5f, pwm.duty_b, 1e-5f);
                ASSERT_NEAR_F(0.5f, pwm.duty_c, 1e-5f);
            }
        }

        if (mag > 0.0f) {
            /* All 6 sectors must be covered */
            ASSERT_EQ_U32(0x3FU, seen_mask);
        }
    }
}

static void test_svpwm_overmodulation_and_invalid_inputs(void)
{
    const float v_bus = 48.0f;
    const float max_ratio = 0.95f;
    const float v_limit = v_bus * BSP_FOC_INV_SQRT3 * max_ratio;
    const float angle = 1.15f; /* Sector 2 */

    /* Input vector far outside inscribed circle */
    bsp_foc_ab_t v_over = { .alpha = 80.0f * cosf(angle), .beta = 80.0f * sinf(angle) };
    bsp_foc_svpwm_t pwm;
    ASSERT_TRUE(bsp_foc_svpwm_calc(&v_over, v_bus, max_ratio, &pwm));
    ASSERT_TRUE(pwm.overmodulated);
    ASSERT_NEAR_F(max_ratio, pwm.mod_index, 1e-4f);

    /* Reconstructed vector must preserve angle and match v_limit magnitude */
    bsp_foc_ab_t v_rec;
    ASSERT_TRUE(bsp_foc_svpwm_reconstruct_ab(&pwm, v_bus, &v_rec));
    ASSERT_NEAR_F(v_limit, hypotf(v_rec.alpha, v_rec.beta), 1e-3f);
    ASSERT_NEAR_F(angle, atan2f(v_rec.beta, v_rec.alpha), 1e-4f);

    /* Invalid / non-finite arguments must fail cleanly */
    bsp_foc_ab_t v_nan = { .alpha = NAN, .beta = 1.0f };
    ASSERT_FALSE(bsp_foc_svpwm_calc(NULL, v_bus, 1.0f, &pwm));
    ASSERT_FALSE(bsp_foc_svpwm_calc(&v_over, 0.0f, 1.0f, &pwm));
    ASSERT_FALSE(bsp_foc_svpwm_calc(&v_over, -12.0f, 1.0f, &pwm));
    ASSERT_FALSE(bsp_foc_svpwm_calc(&v_over, v_bus, 0.0f, &pwm));
    ASSERT_FALSE(bsp_foc_svpwm_calc(&v_nan, v_bus, 1.0f, &pwm));
    ASSERT_FALSE(bsp_foc_sincos(INFINITY, NULL));
}

int main(void)
{
    RUN_TEST(test_clarke_park_roundtrip_all_angles);
    RUN_TEST(test_circle_limit_preserves_angle_and_clamps_magnitude);
    RUN_TEST(test_svpwm_sectors_continuity_symmetry_and_reconstruction);
    RUN_TEST(test_svpwm_overmodulation_and_invalid_inputs);
    UL_SUMMARY("bsp_foc_math");
}
