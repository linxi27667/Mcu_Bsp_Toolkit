/**
 * @file    bsp_foc_math.h
 * @brief   Portable pure-C11 FOC coordinate transforms & 7-segment SVPWM modulator
 * @note    Zero heap allocation, zero hardware dependencies, -Wall -Wextra -Werror clean.
 *          Uses amplitude-invariant Clarke/Park transforms and inscribed-circle overmodulation clamping.
 */

#ifndef BSP_FOC_MATH_H
#define BSP_FOC_MATH_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ================= 1. Mathematical Constants ================= */

#define BSP_FOC_PI              (3.14159265358979323846f)
#define BSP_FOC_TWO_PI          (6.28318530717958647692f)
#define BSP_FOC_SQRT3           (1.73205080756887729353f)
#define BSP_FOC_INV_SQRT3       (0.57735026918962576451f)
#define BSP_FOC_SQRT3_BY_2      (0.86602540378443864676f)
#define BSP_FOC_TWO_THIRDS      (0.66666666666666666667f)
#define BSP_FOC_ONE_THIRD       (0.33333333333333333333f)

/* ================= 2. Core Data Types ================= */

/** @brief Three-phase quantities (currents or phase voltages) */
typedef struct {
    float a;
    float b;
    float c;
} bsp_foc_abc_t;

/** @brief Stationary two-axis alpha-beta frame */
typedef struct {
    float alpha;
    float beta;
} bsp_foc_ab_t;

/** @brief Rotating synchronous d-q frame */
typedef struct {
    float d;
    float q;
} bsp_foc_dq_t;

/** @brief Precomputed electrical angle sine/cosine pair */
typedef struct {
    float sin_val;
    float cos_val;
} bsp_foc_sincos_t;

/** @brief 7-segment symmetric SVPWM output state */
typedef struct {
    float duty_a;        /**< Phase-A PWM duty cycle in [0.0, 1.0] */
    float duty_b;        /**< Phase-B PWM duty cycle in [0.0, 1.0] */
    float duty_c;        /**< Phase-C PWM duty cycle in [0.0, 1.0] */
    float t0;            /**< Normalized total zero-vector dwell time (T0 + T7) */
    float t1;            /**< Normalized first active vector dwell time */
    float t2;            /**< Normalized second active vector dwell time */
    float mod_index;     /**< Applied magnitude / (v_bus / sqrt(3)) */
    uint8_t sector;      /**< Geometric voltage sector in [1..6] */
    bool overmodulated;  /**< True if circular voltage limiting was triggered */
} bsp_foc_svpwm_t;

/* ================= 3. Coordinate Transforms ================= */

/**
 * @brief  Precompute sine and cosine of electrical angle (radians).
 * @return true on success, false if out is NULL or theta_rad is non-finite.
 */
bool bsp_foc_sincos(float theta_rad, bsp_foc_sincos_t *out);

/**
 * @brief  Amplitude-invariant 2-phase Clarke transform assuming ia + ib + ic = 0.
 */
bool bsp_foc_clarke_2ph(float ia, float ib, bsp_foc_ab_t *out);

/**
 * @brief  Amplitude-invariant full 3-phase Clarke transform.
 */
bool bsp_foc_clarke_3ph(const bsp_foc_abc_t *in, bsp_foc_ab_t *out);

/**
 * @brief  Amplitude-invariant inverse Clarke transform (alpha-beta -> abc).
 */
bool bsp_foc_inv_clarke(const bsp_foc_ab_t *in, bsp_foc_abc_t *out);

/**
 * @brief  Park transform (stationary alpha-beta -> rotating d-q).
 */
bool bsp_foc_park(const bsp_foc_ab_t *in, const bsp_foc_sincos_t *sc, bsp_foc_dq_t *out);

/**
 * @brief  Inverse Park transform (rotating d-q -> stationary alpha-beta).
 */
bool bsp_foc_inv_park(const bsp_foc_dq_t *in, const bsp_foc_sincos_t *sc, bsp_foc_ab_t *out);

/* ================= 4. Circular Overmodulation Protection ================= */

/**
 * @brief  Clamp 2D vector (x, y) inside circle of radius max_mag preserving angle.
 * @return true if vector was clamped (overmodulated), false otherwise.
 */
bool bsp_foc_circle_limit(float *x, float *y, float max_mag);

/**
 * @brief  Clamp d-q voltage vector inside circular radius v_max.
 * @return true if vector was clamped, false otherwise.
 */
bool bsp_foc_dq_circle_limit(bsp_foc_dq_t *vdq, float v_max);

/* ================= 5. 7-Segment Symmetric SVPWM ================= */

/**
 * @brief  Compute 7-segment symmetric SVPWM duty cycles from alpha-beta reference voltage.
 * @param  v_ab            Input reference voltage vector (Volts).
 * @param  v_bus           DC bus voltage (Volts, must be > 0).
 * @param  max_mod_ratio   Inscribed-circle utilization cap in (0.0, 1.0] (typically 0.95..1.0).
 * @param  out             Output SVPWM duties, dwell times, sector (1..6), and flags.
 * @return true on valid calculation, false on invalid arguments or non-finite inputs.
 */
bool bsp_foc_svpwm_calc(const bsp_foc_ab_t *v_ab,
                        float v_bus,
                        float max_mod_ratio,
                        bsp_foc_svpwm_t *out);

/**
 * @brief  Reconstruct average line-to-neutral alpha-beta voltage from SVPWM duty cycles.
 * @note   Useful for diagnostics, observer feedforward, and host verification gates.
 */
bool bsp_foc_svpwm_reconstruct_ab(const bsp_foc_svpwm_t *pwm,
                                  float v_bus,
                                  bsp_foc_ab_t *out_ab);

/**
 * @brief  Reconstruct balanced line-to-neutral 3-phase voltages (va, vb, vc) from SVPWM duties.
 */
bool bsp_foc_svpwm_reconstruct_abc(const bsp_foc_svpwm_t *pwm,
                                   float v_bus,
                                   bsp_foc_abc_t *out_abc);

#ifdef __cplusplus
}
#endif

#endif /* BSP_FOC_MATH_H */
