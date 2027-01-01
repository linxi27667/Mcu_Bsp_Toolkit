/**
 * @file    bsp_foc_math.c
 * @brief   Portable pure-C11 FOC coordinate transforms & 7-segment SVPWM modulator
 */

#include "bsp_foc_math.h"

#include <math.h>
#include <stddef.h>

static bool foc_is_finite(float v)
{
    return isfinite(v) != 0;
}

static float foc_clampf(float v, float lo, float hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

/* ================= 1. Coordinate Transforms ================= */

bool bsp_foc_sincos(float theta_rad, bsp_foc_sincos_t *out)
{
    if ((out == NULL) || !foc_is_finite(theta_rad)) {
        return false;
    }
    out->sin_val = sinf(theta_rad);
    out->cos_val = cosf(theta_rad);
    return true;
}

bool bsp_foc_clarke_2ph(float ia, float ib, bsp_foc_ab_t *out)
{
    if ((out == NULL) || !foc_is_finite(ia) || !foc_is_finite(ib)) {
        return false;
    }
    out->alpha = ia;
    out->beta = (ia + 2.0f * ib) * BSP_FOC_INV_SQRT3;
    return true;
}

bool bsp_foc_clarke_3ph(const bsp_foc_abc_t *in, bsp_foc_ab_t *out)
{
    if ((in == NULL) || (out == NULL) ||
        !foc_is_finite(in->a) || !foc_is_finite(in->b) || !foc_is_finite(in->c)) {
        return false;
    }
    out->alpha = BSP_FOC_TWO_THIRDS * in->a
               - BSP_FOC_ONE_THIRD * (in->b + in->c);
    out->beta = (in->b - in->c) * BSP_FOC_INV_SQRT3;
    return true;
}

bool bsp_foc_inv_clarke(const bsp_foc_ab_t *in, bsp_foc_abc_t *out)
{
    if ((in == NULL) || (out == NULL) ||
        !foc_is_finite(in->alpha) || !foc_is_finite(in->beta)) {
        return false;
    }
    const float half_alpha = -0.5f * in->alpha;
    const float beta_term = BSP_FOC_SQRT3_BY_2 * in->beta;
    out->a = in->alpha;
    out->b = half_alpha + beta_term;
    out->c = half_alpha - beta_term;
    return true;
}

bool bsp_foc_park(const bsp_foc_ab_t *in, const bsp_foc_sincos_t *sc, bsp_foc_dq_t *out)
{
    if ((in == NULL) || (sc == NULL) || (out == NULL) ||
        !foc_is_finite(in->alpha) || !foc_is_finite(in->beta) ||
        !foc_is_finite(sc->sin_val) || !foc_is_finite(sc->cos_val)) {
        return false;
    }
    out->d = in->alpha * sc->cos_val + in->beta * sc->sin_val;
    out->q = -in->alpha * sc->sin_val + in->beta * sc->cos_val;
    return true;
}

bool bsp_foc_inv_park(const bsp_foc_dq_t *in, const bsp_foc_sincos_t *sc, bsp_foc_ab_t *out)
{
    if ((in == NULL) || (sc == NULL) || (out == NULL) ||
        !foc_is_finite(in->d) || !foc_is_finite(in->q) ||
        !foc_is_finite(sc->sin_val) || !foc_is_finite(sc->cos_val)) {
        return false;
    }
    out->alpha = in->d * sc->cos_val - in->q * sc->sin_val;
    out->beta = in->d * sc->sin_val + in->q * sc->cos_val;
    return true;
}

/* ================= 2. Circular Overmodulation Protection ================= */

bool bsp_foc_circle_limit(float *x, float *y, float max_mag)
{
    if ((x == NULL) || (y == NULL) || !foc_is_finite(*x) || !foc_is_finite(*y) ||
        !foc_is_finite(max_mag)) {
        return false;
    }
    if (max_mag <= 0.0f) {
        const bool was_nonzero = (*x != 0.0f) || (*y != 0.0f);
        *x = 0.0f;
        *y = 0.0f;
        return was_nonzero;
    }

    const float mag_sq = (*x) * (*x) + (*y) * (*y);
    const float max_sq = max_mag * max_mag;
    if (mag_sq <= max_sq) {
        return false;
    }

    const float mag = sqrtf(mag_sq);
    if (mag > 0.0f) {
        const float scale = max_mag / mag;
        *x *= scale;
        *y *= scale;
    }
    return true;
}

bool bsp_foc_dq_circle_limit(bsp_foc_dq_t *vdq, float v_max)
{
    if (vdq == NULL) {
        return false;
    }
    return bsp_foc_circle_limit(&vdq->d, &vdq->q, v_max);
}

/* ================= 3. 7-Segment Symmetric SVPWM ================= */

bool bsp_foc_svpwm_calc(const bsp_foc_ab_t *v_ab,
                        float v_bus,
                        float max_mod_ratio,
                        bsp_foc_svpwm_t *out)
{
    if ((v_ab == NULL) || (out == NULL) ||
        !foc_is_finite(v_ab->alpha) || !foc_is_finite(v_ab->beta) ||
        !foc_is_finite(v_bus) || !foc_is_finite(max_mod_ratio) ||
        (v_bus <= 0.0f) || (max_mod_ratio <= 0.0f)) {
        return false;
    }

    const float clamped_ratio = foc_clampf(max_mod_ratio, 0.0f, 1.0f);
    const float v_linear_max = v_bus * BSP_FOC_INV_SQRT3;
    const float v_limit = v_linear_max * clamped_ratio;

    float va = v_ab->alpha;
    float vb = v_ab->beta;
    const bool limited = bsp_foc_circle_limit(&va, &vb, v_limit);

    const float v_mag = sqrtf(va * va + vb * vb);
    const float mod_index = (v_linear_max > 0.0f) ? (v_mag / v_linear_max) : 0.0f;

    /* Three auxiliary projections at 120-degree spacing (u1 + u2 + u3 == 0) */
    const float u1 = vb;
    const float u2 = BSP_FOC_SQRT3_BY_2 * va - 0.5f * vb;
    const float u3 = -BSP_FOC_SQRT3_BY_2 * va - 0.5f * vb;

    const uint8_t a_bit = (u1 > 0.0f) ? 1U : 0U;
    const uint8_t b_bit = (u2 > 0.0f) ? 2U : 0U;
    const uint8_t c_bit = (u3 > 0.0f) ? 4U : 0U;
    const uint8_t code = (uint8_t)(a_bit | b_bit | c_bit);

    const float k = BSP_FOC_SQRT3 / v_bus;
    const float x = k * u1;
    const float y = k * u2;
    const float z = k * u3;

    uint8_t sector = 1U;
    float t1 = 0.0f;
    float t2 = 0.0f;

    switch (code) {
    case 3U: /* Sector 1: 0..60 deg (V1=100, V2=110) */
        sector = 1U;
        t1 = y;
        t2 = x;
        break;
    case 1U: /* Sector 2: 60..120 deg (V2=110, V3=010) */
        sector = 2U;
        t1 = -z;
        t2 = -y;
        break;
    case 5U: /* Sector 3: 120..180 deg (V3=010, V4=011) */
        sector = 3U;
        t1 = x;
        t2 = z;
        break;
    case 4U: /* Sector 4: 180..240 deg (V4=011, V5=001) */
        sector = 4U;
        t1 = -y;
        t2 = -x;
        break;
    case 6U: /* Sector 5: 240..300 deg (V5=001, V6=101) */
        sector = 5U;
        t1 = z;
        t2 = y;
        break;
    case 2U: /* Sector 6: 300..360 deg (V6=101, V1=100) */
        sector = 6U;
        t1 = -x;
        t2 = -z;
        break;
    default: /* Zero vector (va == 0 && vb == 0) */
        sector = 1U;
        t1 = 0.0f;
        t2 = 0.0f;
        break;
    }

    if (t1 < 0.0f) {
        t1 = 0.0f;
    }
    if (t2 < 0.0f) {
        t2 = 0.0f;
    }

    const float t_sum = t1 + t2;
    if (t_sum > 1.0f) {
        const float inv_sum = 1.0f / t_sum;
        t1 *= inv_sum;
        t2 *= inv_sum;
    }

    float t0 = 1.0f - t1 - t2;
    if (t0 < 0.0f) {
        t0 = 0.0f;
    }
    const float half_t0 = 0.5f * t0;

    float da = 0.5f;
    float db = 0.5f;
    float dc = 0.5f;

    /* 7-segment symmetric allocation: T0/4 (000) -> active -> T0/2 (111) -> active -> T0/4 (000) */
    switch (sector) {
    case 1U:
        da = t1 + t2 + half_t0;
        db = t2 + half_t0;
        dc = half_t0;
        break;
    case 2U:
        da = t1 + half_t0;
        db = t1 + t2 + half_t0;
        dc = half_t0;
        break;
    case 3U:
        da = half_t0;
        db = t1 + t2 + half_t0;
        dc = t2 + half_t0;
        break;
    case 4U:
        da = half_t0;
        db = t1 + half_t0;
        dc = t1 + t2 + half_t0;
        break;
    case 5U:
        da = t2 + half_t0;
        db = half_t0;
        dc = t1 + t2 + half_t0;
        break;
    case 6U:
        da = t1 + t2 + half_t0;
        db = half_t0;
        dc = t1 + half_t0;
        break;
    default:
        break;
    }

    out->duty_a = foc_clampf(da, 0.0f, 1.0f);
    out->duty_b = foc_clampf(db, 0.0f, 1.0f);
    out->duty_c = foc_clampf(dc, 0.0f, 1.0f);
    out->t0 = t0;
    out->t1 = t1;
    out->t2 = t2;
    out->mod_index = mod_index;
    out->sector = sector;
    out->overmodulated = limited;
    return true;
}

bool bsp_foc_svpwm_reconstruct_abc(const bsp_foc_svpwm_t *pwm,
                                   float v_bus,
                                   bsp_foc_abc_t *out_abc)
{
    if ((pwm == NULL) || (out_abc == NULL) || !foc_is_finite(v_bus) || (v_bus <= 0.0f)) {
        return false;
    }
    /* Line-to-neutral phase voltages remove common-mode neutral shift: v_n = (da+db+dc)/3 * Vdc */
    const float common_mode = BSP_FOC_ONE_THIRD * (pwm->duty_a + pwm->duty_b + pwm->duty_c);
    out_abc->a = (pwm->duty_a - common_mode) * v_bus;
    out_abc->b = (pwm->duty_b - common_mode) * v_bus;
    out_abc->c = (pwm->duty_c - common_mode) * v_bus;
    return true;
}

bool bsp_foc_svpwm_reconstruct_ab(const bsp_foc_svpwm_t *pwm,
                                  float v_bus,
                                  bsp_foc_ab_t *out_ab)
{
    bsp_foc_abc_t abc;
    if (!bsp_foc_svpwm_reconstruct_abc(pwm, v_bus, &abc)) {
        return false;
    }
    return bsp_foc_clarke_3ph(&abc, out_ab);
}
