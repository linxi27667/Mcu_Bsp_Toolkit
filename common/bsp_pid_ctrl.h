/**
 * @file    bsp_pid_ctrl.h
 * @brief   Industrial anti-windup PID controller with integral separation,
 *          incomplete derivative filtering, slew-rate ramp limiter, and 0-latency E-Stop bypass
 * @note    Pure C11, zero heap allocation, zero hardware dependencies.
 */

#ifndef BSP_PID_CTRL_H
#define BSP_PID_CTRL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ================= 1. Standalone Output Ramp Limiter ================= */

/** @brief Asymmetric slew-rate (ramp) limiter state */
typedef struct {
    float up_rate;     /**< Max positive slew rate (units/sec), 0 = unlimited */
    float down_rate;   /**< Max negative slew rate (units/sec), 0 = unlimited */
    float value;       /**< Current ramped output */
    bool initialized;  /**< Initialization guard */
} bsp_ramp_t;

/**
 * @brief  Initialize ramp limiter with asymmetric up/down rates.
 * @return true on valid parameters, false on NULL or negative/non-finite rates.
 */
bool bsp_ramp_init(bsp_ramp_t *ramp, float up_rate, float down_rate, float init_val);

/**
 * @brief  Advance ramp output toward target over sample period dt (seconds).
 */
float bsp_ramp_step(bsp_ramp_t *ramp, float target, float dt);

/**
 * @brief  Immediately snap ramp output to value (0-latency bypass for E-Stop/init).
 */
void bsp_ramp_force(bsp_ramp_t *ramp, float value);

/* ================= 2. Industrial Anti-Windup PID Controller ================= */

/** @brief Industrial PID configuration parameters */
typedef struct {
    float kp;                /**< Proportional gain */
    float ki;                /**< Integral gain (units / sec) */
    float kd;                /**< Derivative gain (units * sec) */
    float out_min;           /**< Minimum output clamp */
    float out_max;           /**< Maximum output clamp */
    float integ_min;         /**< Minimum clamped integral contribution */
    float integ_max;         /**< Maximum clamped integral contribution */
    float integ_sep_thresh;  /**< Integral separation threshold |e| <= thresh (0 = disabled) */
    float d_filter_tau;      /**< Incomplete derivative 1st-order LPF time constant in sec (0 = off) */
    float ramp_up_rate;      /**< Output rising slew rate limit in units/sec (0 = unlimited) */
    float ramp_down_rate;    /**< Output falling slew rate limit in units/sec (0 = unlimited) */
    float safe_output;       /**< Immediate bypass output forced during E-Stop */
    bool d_on_measurement;   /**< True: derivative on -measurement (no setpoint kick) */
} bsp_pid_cfg_t;

/** @brief Industrial PID runtime state */
typedef struct {
    bsp_pid_cfg_t cfg;
    bsp_ramp_t ramp;
    float p_term;
    float integral;          /**< Stored as integrated contribution I(k) for bumpless gain updates */
    float d_filtered;        /**< Low-pass filtered derivative contribution D(k) */
    float prev_error;
    float prev_meas;
    float raw_output;        /**< Clamped PID output prior to output ramp limiting */
    float output;            /**< Final output after slew-rate ramp or E-Stop bypass */
    bool initialized;
    bool has_prev;
    bool estop_active;
    bool saturated_high;
    bool saturated_low;
    bool integ_separated;
} bsp_pid_ctrl_t;

/**
 * @brief  Fill configuration struct with safe industrial defaults.
 */
void bsp_pid_cfg_default(bsp_pid_cfg_t *cfg,
                         float kp,
                         float ki,
                         float kd,
                         float out_min,
                         float out_max);

/**
 * @brief  Validate configuration and initialize PID controller state.
 */
bool bsp_pid_ctrl_init(bsp_pid_ctrl_t *ctrl, const bsp_pid_cfg_t *cfg);

/**
 * @brief  Reset dynamic states (integrator, derivative filter, ramp) to init_output.
 */
void bsp_pid_ctrl_reset(bsp_pid_ctrl_t *ctrl, float init_output);

/**
 * @brief  Execute one control cycle of the industrial PID + output ramp limiter.
 * @param  ctrl         Controller instance.
 * @param  setpoint     Desired reference value.
 * @param  measurement  Current process measurement.
 * @param  dt           Sample interval in seconds (must be > 0 and finite).
 * @return Final controlled output (or safe_output immediately when E-Stop is latched).
 */
float bsp_pid_ctrl_step(bsp_pid_ctrl_t *ctrl, float setpoint, float measurement, float dt);

/**
 * @brief  Trigger 0-latency emergency stop bypass and clear integrator/derivative states.
 * @note   Bypasses output ramp limiter immediately and latches E-Stop until released.
 * @return Applied safe_output value.
 */
float bsp_pid_ctrl_estop(bsp_pid_ctrl_t *ctrl);

/**
 * @brief  Release E-Stop latch so subsequent steps ramp smoothly from safe_output.
 */
void bsp_pid_ctrl_estop_release(bsp_pid_ctrl_t *ctrl);

#ifdef __cplusplus
}
#endif

#endif /* BSP_PID_CTRL_H */
