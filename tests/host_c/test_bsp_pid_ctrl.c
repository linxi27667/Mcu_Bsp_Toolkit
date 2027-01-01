/**
 * @file    test_bsp_pid_ctrl.c
 * @brief   Host C11 behavioral unit tests for common/bsp_pid_ctrl
 *          (conditional anti-windup, integral separation, incomplete derivative, ramp & 0-latency E-Stop)
 */
#include "unity_lite.h"

#include "bsp_pid_ctrl.h"

#include <math.h>

static void test_pid_conditional_anti_windup_fast_recovery(void)
{
    bsp_pid_cfg_t cfg;
    bsp_pid_cfg_default(&cfg, 2.0f, 20.0f, 0.0f, -100.0f, 100.0f);
    cfg.integ_min = -100.0f;
    cfg.integ_max = 100.0f;

    bsp_pid_ctrl_t pid;
    ASSERT_TRUE(bsp_pid_ctrl_init(&pid, &cfg));

    /* Drive deep into positive saturation (P = 2 * 80 = 160 > 100) for 100 cycles */
    float out = 0.0f;
    for (int i = 0; i < 100; ++i) {
        out = bsp_pid_ctrl_step(&pid, 80.0f, 0.0f, 0.01f);
    }
    ASSERT_NEAR_F(100.0f, out, 1e-4f);
    ASSERT_TRUE(pid.saturated_high);
    /* Conditional integration must prevent integrator from winding up at all during saturation */
    ASSERT_NEAR_F(0.0f, pid.integral, 1e-4f);

    /* Reverse error immediately: output must desaturate on the very first step! */
    out = bsp_pid_ctrl_step(&pid, 20.0f, 25.0f, 0.01f);
    ASSERT_TRUE(out < 0.0f);
    ASSERT_FALSE(pid.saturated_high);
}

static void test_pid_integral_separation(void)
{
    bsp_pid_cfg_t cfg;
    bsp_pid_cfg_default(&cfg, 1.0f, 10.0f, 0.0f, -100.0f, 100.0f);
    cfg.integ_sep_thresh = 10.0f;

    bsp_pid_ctrl_t pid;
    ASSERT_TRUE(bsp_pid_ctrl_init(&pid, &cfg));

    /* Large error |e| = 30 > 10: integral must remain paused */
    for (int i = 0; i < 10; ++i) {
        (void)bsp_pid_ctrl_step(&pid, 30.0f, 0.0f, 0.05f);
        ASSERT_TRUE(pid.integ_separated);
        ASSERT_NEAR_F(0.0f, pid.integral, 1e-6f);
    }

    /* Small error |e| = 5 <= 10: integral resumes and accumulates 10 * 5 * 0.05 = 2.5 per step */
    float out = bsp_pid_ctrl_step(&pid, 5.0f, 0.0f, 0.05f);
    ASSERT_FALSE(pid.integ_separated);
    ASSERT_NEAR_F(2.5f, pid.integral, 1e-4f);
    ASSERT_NEAR_F(7.5f, out, 1e-4f);
}

static void test_pid_incomplete_derivative_attenuates_hf_noise(void)
{
    bsp_pid_cfg_t cfg_raw;
    bsp_pid_cfg_default(&cfg_raw, 0.0f, 0.0f, 0.5f, -500.0f, 500.0f);
    cfg_raw.d_filter_tau = 0.0f;

    bsp_pid_cfg_t cfg_filt = cfg_raw;
    cfg_filt.d_filter_tau = 0.1f; /* 10x larger than dt = 0.01s */

    bsp_pid_ctrl_t pid_raw;
    bsp_pid_ctrl_t pid_filt;
    ASSERT_TRUE(bsp_pid_ctrl_init(&pid_raw, &cfg_raw));
    ASSERT_TRUE(bsp_pid_ctrl_init(&pid_filt, &cfg_filt));

    /* Step 0 must produce zero startup derivative kick on both */
    ASSERT_NEAR_F(0.0f, bsp_pid_ctrl_step(&pid_raw, 50.0f, 0.0f, 0.01f), 1e-6f);
    ASSERT_NEAR_F(0.0f, bsp_pid_ctrl_step(&pid_filt, 50.0f, 0.0f, 0.01f), 1e-6f);

    /* Reset and hold steady setpoint=0 while injecting +/-1.0 alternating sensor jitter */
    bsp_pid_ctrl_reset(&pid_raw, 0.0f);
    bsp_pid_ctrl_reset(&pid_filt, 0.0f);
    (void)bsp_pid_ctrl_step(&pid_raw, 0.0f, 0.0f, 0.01f);
    (void)bsp_pid_ctrl_step(&pid_filt, 0.0f, 0.0f, 0.01f);

    float peak_raw = 0.0f;
    float peak_filt = 0.0f;
    for (int i = 1; i <= 20; ++i) {
        const float meas = (i % 2 == 0) ? 1.0f : -1.0f;
        const float o_raw = fabsf(bsp_pid_ctrl_step(&pid_raw, 0.0f, meas, 0.01f));
        const float o_filt = fabsf(bsp_pid_ctrl_step(&pid_filt, 0.0f, meas, 0.01f));
        if (o_raw > peak_raw) { peak_raw = o_raw; }
        if (o_filt > peak_filt) { peak_filt = o_filt; }
    }
    /* Incomplete derivative filter must attenuate high-frequency chatter by > 5x */
    ASSERT_TRUE(peak_raw > 50.0f);
    ASSERT_TRUE(peak_filt < (peak_raw * 0.2f));
}

static void test_pid_output_ramp_and_closed_loop_tracking(void)
{
    bsp_pid_cfg_t cfg;
    bsp_pid_cfg_default(&cfg, 2.5f, 3.0f, 0.05f, -100.0f, 100.0f);
    cfg.d_filter_tau = 0.04f;
    cfg.d_on_measurement = true;
    cfg.integ_sep_thresh = 60.0f;
    cfg.ramp_up_rate = 50.0f;   /* max +0.5 per 10ms step */
    cfg.ramp_down_rate = 80.0f; /* max -0.8 per 10ms step */

    bsp_pid_ctrl_t pid;
    ASSERT_TRUE(bsp_pid_ctrl_init(&pid, &cfg));

    const float dt = 0.01f;
    float plant = 0.0f;
    float prev_u = 0.0f;

    /* First 10 steps verify strict rising ramp slew bound */
    for (int k = 0; k < 10; ++k) {
        const float u = bsp_pid_ctrl_step(&pid, 50.0f, plant, dt);
        ASSERT_TRUE((u - prev_u) <= (cfg.ramp_up_rate * dt + 1e-4f));
        prev_u = u;
        plant += (u - plant) * 0.1f;
    }

    /* Continue closed-loop simulation and verify convergence to setpoint */
    for (int k = 0; k < 400; ++k) {
        const float u = bsp_pid_ctrl_step(&pid, 50.0f, plant, dt);
        plant += (u - plant) * 0.1f;
    }
    ASSERT_NEAR_F(50.0f, plant, 0.5f);
}

static void test_pid_estop_zero_latency_bypass_and_smooth_release(void)
{
    bsp_pid_cfg_t cfg;
    bsp_pid_cfg_default(&cfg, 5.0f, 4.0f, 0.1f, -100.0f, 100.0f);
    cfg.ramp_up_rate = 20.0f;
    cfg.ramp_down_rate = 5.0f; /* Very slow normal ramp-down */
    cfg.safe_output = 0.0f;

    bsp_pid_ctrl_t pid;
    ASSERT_TRUE(bsp_pid_ctrl_init(&pid, &cfg));

    /* Ramp output up to a high level and accumulate non-zero integral */
    float out = 0.0f;
    for (int k = 0; k < 30; ++k) {
        out = bsp_pid_ctrl_step(&pid, 15.0f, 5.0f, 0.1f);
    }
    ASSERT_TRUE(out > 50.0f);
    ASSERT_TRUE(pid.integral > 0.0f);

    /* Trigger E-Stop: must drop to safe_output with 0 latency, ignoring slow ramp_down_rate! */
    const float estop_out = bsp_pid_ctrl_estop(&pid);
    ASSERT_NEAR_F(0.0f, estop_out, 1e-6f);
    ASSERT_NEAR_F(0.0f, pid.output, 1e-6f);
    ASSERT_NEAR_F(0.0f, pid.integral, 1e-6f);
    ASSERT_NEAR_F(0.0f, pid.d_filtered, 1e-6f);
    ASSERT_TRUE(pid.estop_active);

    /* While E-Stop is latched, control steps keep forcing safe_output */
    ASSERT_NEAR_F(0.0f, bsp_pid_ctrl_step(&pid, 100.0f, 0.0f, 0.1f), 1e-6f);

    /* Release E-Stop: output resumes smoothly from safe_output obeying ramp_up_rate */
    bsp_pid_ctrl_estop_release(&pid);
    ASSERT_FALSE(pid.estop_active);
    const float first_after = bsp_pid_ctrl_step(&pid, 100.0f, 0.0f, 0.1f);
    ASSERT_NEAR_F(2.0f, first_after, 1e-4f); /* ramp_up_rate(20) * dt(0.1) = 2.0 */
}

static void test_pid_defensive_guards(void)
{
    bsp_pid_cfg_t bad;
    bsp_pid_cfg_default(&bad, 1.0f, 0.0f, 0.0f, 10.0f, -10.0f); /* out_min > out_max */
    bsp_pid_ctrl_t pid;
    ASSERT_FALSE(bsp_pid_ctrl_init(&pid, &bad));
    ASSERT_FALSE(bsp_pid_ctrl_init(NULL, &bad));

    bsp_pid_cfg_default(&bad, 1.0f, 0.0f, 0.0f, -10.0f, 10.0f);
    bad.d_filter_tau = -0.1f;
    ASSERT_FALSE(bsp_pid_ctrl_init(&pid, &bad));

    bsp_pid_cfg_default(&bad, 1.0f, 0.5f, 0.0f, -10.0f, 10.0f);
    ASSERT_TRUE(bsp_pid_ctrl_init(&pid, &bad));
    const float ok = bsp_pid_ctrl_step(&pid, 4.0f, 0.0f, 0.1f);
    /* Non-finite or non-positive dt must hold last valid output without NaN corruption */
    ASSERT_NEAR_F(ok, bsp_pid_ctrl_step(&pid, NAN, 0.0f, 0.1f), 1e-6f);
    ASSERT_NEAR_F(ok, bsp_pid_ctrl_step(&pid, 4.0f, INFINITY, 0.1f), 1e-6f);
    ASSERT_NEAR_F(ok, bsp_pid_ctrl_step(&pid, 4.0f, 0.0f, 0.0f), 1e-6f);
    ASSERT_NEAR_F(ok, bsp_pid_ctrl_step(&pid, 4.0f, 0.0f, -0.01f), 1e-6f);

    bsp_pid_ctrl_reset(&pid, 3.0f);
    ASSERT_NEAR_F(3.0f, pid.output, 1e-6f);
    ASSERT_NEAR_F(0.0f, pid.integral, 1e-6f);
}

int main(void)
{
    RUN_TEST(test_pid_conditional_anti_windup_fast_recovery);
    RUN_TEST(test_pid_integral_separation);
    RUN_TEST(test_pid_incomplete_derivative_attenuates_hf_noise);
    RUN_TEST(test_pid_output_ramp_and_closed_loop_tracking);
    RUN_TEST(test_pid_estop_zero_latency_bypass_and_smooth_release);
    RUN_TEST(test_pid_defensive_guards);
    UL_SUMMARY("bsp_pid_ctrl");
}
