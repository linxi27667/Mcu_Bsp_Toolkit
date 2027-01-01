/**
 * @file    bsp_pid_ctrl.c
 * @brief   Industrial anti-windup PID controller with integral separation,
 *          incomplete derivative filtering, slew-rate ramp limiter, and 0-latency E-Stop bypass
 */

#include "bsp_pid_ctrl.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static bool pid_is_finite(float v)
{
    return isfinite(v) != 0;
}

static float pid_clampf(float v, float lo, float hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

/* ================= 1. Standalone Output Ramp Limiter ================= */

bool bsp_ramp_init(bsp_ramp_t *ramp, float up_rate, float down_rate, float init_val)
{
    if ((ramp == NULL) ||
        !pid_is_finite(up_rate) || !pid_is_finite(down_rate) || !pid_is_finite(init_val) ||
        (up_rate < 0.0f) || (down_rate < 0.0f)) {
        return false;
    }
    ramp->up_rate = up_rate;
    ramp->down_rate = down_rate;
    ramp->value = init_val;
    ramp->initialized = true;
    return true;
}

float bsp_ramp_step(bsp_ramp_t *ramp, float target, float dt)
{
    if ((ramp == NULL) || !ramp->initialized) {
        return 0.0f;
    }
    if (!pid_is_finite(target) || !pid_is_finite(dt) || (dt <= 0.0f)) {
        return ramp->value;
    }

    const float diff = target - ramp->value;
    if (diff > 0.0f) {
        if (ramp->up_rate > 0.0f) {
            const float max_step = ramp->up_rate * dt;
            ramp->value = (diff > max_step) ? (ramp->value + max_step) : target;
        } else {
            ramp->value = target;
        }
    } else if (diff < 0.0f) {
        if (ramp->down_rate > 0.0f) {
            const float max_step = ramp->down_rate * dt;
            ramp->value = (-diff > max_step) ? (ramp->value - max_step) : target;
        } else {
            ramp->value = target;
        }
    }
    return ramp->value;
}

void bsp_ramp_force(bsp_ramp_t *ramp, float value)
{
    if ((ramp == NULL) || !pid_is_finite(value)) {
        return;
    }
    ramp->value = value;
}

/* ================= 2. Industrial Anti-Windup PID Controller ================= */

void bsp_pid_cfg_default(bsp_pid_cfg_t *cfg,
                         float kp,
                         float ki,
                         float kd,
                         float out_min,
                         float out_max)
{
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->kp = kp;
    cfg->ki = ki;
    cfg->kd = kd;
    cfg->out_min = out_min;
    cfg->out_max = out_max;
    cfg->integ_min = out_min;
    cfg->integ_max = out_max;
    cfg->integ_sep_thresh = 0.0f;
    cfg->d_filter_tau = 0.0f;
    cfg->ramp_up_rate = 0.0f;
    cfg->ramp_down_rate = 0.0f;
    cfg->safe_output = pid_clampf(0.0f, out_min, out_max);
    cfg->d_on_measurement = false;
}

bool bsp_pid_ctrl_init(bsp_pid_ctrl_t *ctrl, const bsp_pid_cfg_t *cfg)
{
    if ((ctrl == NULL) || (cfg == NULL)) {
        return false;
    }
    if (!pid_is_finite(cfg->kp) || !pid_is_finite(cfg->ki) || !pid_is_finite(cfg->kd) ||
        !pid_is_finite(cfg->out_min) || !pid_is_finite(cfg->out_max) ||
        !pid_is_finite(cfg->integ_min) || !pid_is_finite(cfg->integ_max) ||
        !pid_is_finite(cfg->integ_sep_thresh) || !pid_is_finite(cfg->d_filter_tau) ||
        !pid_is_finite(cfg->ramp_up_rate) || !pid_is_finite(cfg->ramp_down_rate) ||
        !pid_is_finite(cfg->safe_output)) {
        return false;
    }
    if ((cfg->out_min > cfg->out_max) || (cfg->integ_min > cfg->integ_max) ||
        (cfg->integ_sep_thresh < 0.0f) || (cfg->d_filter_tau < 0.0f) ||
        (cfg->ramp_up_rate < 0.0f) || (cfg->ramp_down_rate < 0.0f)) {
        return false;
    }

    memset(ctrl, 0, sizeof(*ctrl));
    ctrl->cfg = *cfg;
    ctrl->cfg.safe_output = pid_clampf(cfg->safe_output, cfg->out_min, cfg->out_max);
    if (!bsp_ramp_init(&ctrl->ramp,
                       ctrl->cfg.ramp_up_rate,
                       ctrl->cfg.ramp_down_rate,
                       ctrl->cfg.safe_output)) {
        return false;
    }
    ctrl->raw_output = ctrl->cfg.safe_output;
    ctrl->output = ctrl->cfg.safe_output;
    ctrl->initialized = true;
    return true;
}

void bsp_pid_ctrl_reset(bsp_pid_ctrl_t *ctrl, float init_output)
{
    if ((ctrl == NULL) || !ctrl->initialized) {
        return;
    }
    const float clamped = pid_is_finite(init_output)
                        ? pid_clampf(init_output, ctrl->cfg.out_min, ctrl->cfg.out_max)
                        : ctrl->cfg.safe_output;
    ctrl->p_term = 0.0f;
    ctrl->integral = 0.0f;
    ctrl->d_filtered = 0.0f;
    ctrl->prev_error = 0.0f;
    ctrl->prev_meas = 0.0f;
    ctrl->raw_output = clamped;
    ctrl->output = clamped;
    ctrl->has_prev = false;
    ctrl->estop_active = false;
    ctrl->saturated_high = false;
    ctrl->saturated_low = false;
    ctrl->integ_separated = false;
    bsp_ramp_force(&ctrl->ramp, clamped);
}

float bsp_pid_ctrl_step(bsp_pid_ctrl_t *ctrl, float setpoint, float measurement, float dt)
{
    if ((ctrl == NULL) || !ctrl->initialized) {
        return 0.0f;
    }
    if (ctrl->estop_active) {
        ctrl->raw_output = ctrl->cfg.safe_output;
        ctrl->output = ctrl->cfg.safe_output;
        bsp_ramp_force(&ctrl->ramp, ctrl->cfg.safe_output);
        return ctrl->output;
    }
    if (!pid_is_finite(setpoint) || !pid_is_finite(measurement) ||
        !pid_is_finite(dt) || (dt <= 0.0f)) {
        return ctrl->output;
    }

    const float error = setpoint - measurement;

    /* 1. Proportional term */
    const float p_term = ctrl->cfg.kp * error;

    /* 2. Incomplete derivative with 1st-order low-pass filter (no startup kick) */
    float d_raw = 0.0f;
    if (ctrl->has_prev) {
        const float deriv_delta = ctrl->cfg.d_on_measurement
                                ? -(measurement - ctrl->prev_meas)
                                : (error - ctrl->prev_error);
        d_raw = ctrl->cfg.kd * (deriv_delta / dt);
    }
    if (ctrl->cfg.d_filter_tau > 0.0f) {
        const float alpha = dt / (ctrl->cfg.d_filter_tau + dt);
        ctrl->d_filtered += alpha * (d_raw - ctrl->d_filtered);
    } else {
        ctrl->d_filtered = d_raw;
    }

    /* 3. Integral separation + conditional integration anti-windup (clamping) */
    const bool sep_blocked = (ctrl->cfg.integ_sep_thresh > 0.0f) &&
                             (fabsf(error) > ctrl->cfg.integ_sep_thresh);
    ctrl->integ_separated = sep_blocked;

    if (!sep_blocked) {
        const float di = ctrl->cfg.ki * error * dt;
        const float cand_integ = pid_clampf(ctrl->integral + di,
                                            ctrl->cfg.integ_min,
                                            ctrl->cfg.integ_max);
        const float u_unsat = p_term + cand_integ + ctrl->d_filtered;

        /* Inhibit integration only when it pushes output deeper into saturation */
        const bool windup_hi = (u_unsat > ctrl->cfg.out_max) && (di > 0.0f);
        const bool windup_lo = (u_unsat < ctrl->cfg.out_min) && (di < 0.0f);

        if (!windup_hi && !windup_lo) {
            ctrl->integral = cand_integ;
        } else {
            /* If pre-step output was not yet at the rail, allow partial integration up to rail */
            const float u_pre = p_term + ctrl->integral + ctrl->d_filtered;
            if (windup_hi && (u_pre < ctrl->cfg.out_max)) {
                const float headroom = ctrl->cfg.out_max - u_pre;
                ctrl->integral = pid_clampf(ctrl->integral + headroom,
                                            ctrl->cfg.integ_min,
                                            ctrl->cfg.integ_max);
            } else if (windup_lo && (u_pre > ctrl->cfg.out_min)) {
                const float headroom = ctrl->cfg.out_min - u_pre;
                ctrl->integral = pid_clampf(ctrl->integral + headroom,
                                            ctrl->cfg.integ_min,
                                            ctrl->cfg.integ_max);
            }
        }
    }

    /* 4. Unramped PID sum and hard output saturation */
    const float u_total = p_term + ctrl->integral + ctrl->d_filtered;
    ctrl->p_term = p_term;
    ctrl->saturated_high = (u_total >= ctrl->cfg.out_max);
    ctrl->saturated_low = (u_total <= ctrl->cfg.out_min);
    ctrl->raw_output = pid_clampf(u_total, ctrl->cfg.out_min, ctrl->cfg.out_max);

    /* 5. Output slew-rate ramp limiter */
    const float ramped = bsp_ramp_step(&ctrl->ramp, ctrl->raw_output, dt);
    ctrl->output = pid_clampf(ramped, ctrl->cfg.out_min, ctrl->cfg.out_max);

    ctrl->prev_error = error;
    ctrl->prev_meas = measurement;
    ctrl->has_prev = true;
    return ctrl->output;
}

float bsp_pid_ctrl_estop(bsp_pid_ctrl_t *ctrl)
{
    if ((ctrl == NULL) || !ctrl->initialized) {
        return 0.0f;
    }
    ctrl->estop_active = true;
    ctrl->p_term = 0.0f;
    ctrl->integral = 0.0f;
    ctrl->d_filtered = 0.0f;
    ctrl->prev_error = 0.0f;
    ctrl->prev_meas = 0.0f;
    ctrl->has_prev = false;
    ctrl->saturated_high = false;
    ctrl->saturated_low = false;
    ctrl->integ_separated = false;
    ctrl->raw_output = ctrl->cfg.safe_output;
    ctrl->output = ctrl->cfg.safe_output;
    /* 0-latency bypass: force ramp output immediately */
    bsp_ramp_force(&ctrl->ramp, ctrl->cfg.safe_output);
    return ctrl->output;
}

void bsp_pid_ctrl_estop_release(bsp_pid_ctrl_t *ctrl)
{
    if ((ctrl == NULL) || !ctrl->initialized) {
        return;
    }
    ctrl->estop_active = false;
    ctrl->has_prev = false;
}
