/**
 * @file    test_alg_suite.c
 * @brief   Host C11 behavioral unit tests for ALG/ (alg_pid, alg_kalman, alg_competition)
 */
#include "unity_lite.h"

#include "alg_competition.h"
#include "alg_kalman.h"
#include "alg_pid.h"

/* ================= 1. PID Tests ================= */

static void test_pid_position_clamp_and_anti_windup(void)
{
    pid_t pid;
    Pid_Init(&pid, 2.0f, 0.5f, 0.1f, 100.0f, -100.0f);
    ASSERT_NEAR_F(60.0f, pid.integral_max, 1e-4);
    ASSERT_NEAR_F(-60.0f, pid.integral_min, 1e-4);

    /* Large positive step should saturate output at +100 and clamp integral at +60 */
    float out = 0.0f;
    for (int i = 0; i < 20; i++) {
        out = Pid_Position_Calc(&pid, 200.0f, 0.0f);
    }
    ASSERT_NEAR_F(100.0f, out, 1e-4);
    ASSERT_NEAR_F(60.0f, pid.integral, 1e-4);

    /* Large negative step should clamp at -100 and -60 */
    for (int i = 0; i < 30; i++) {
        out = Pid_Position_Calc(&pid, -200.0f, 0.0f);
    }
    ASSERT_NEAR_F(-100.0f, out, 1e-4);
    ASSERT_NEAR_F(-60.0f, pid.integral, 1e-4);

    /* Reset clears all internal state */
    Pid_Reset(&pid);
    ASSERT_NEAR_F(0.0f, pid.error, 1e-6);
    ASSERT_NEAR_F(0.0f, pid.error_last, 1e-6);
    ASSERT_NEAR_F(0.0f, pid.error_ll, 1e-6);
    ASSERT_NEAR_F(0.0f, pid.integral, 1e-6);
}

static void test_pid_increment_converges_on_plant(void)
{
    pid_t pid;
    Pid_Init(&pid, 0.4f, 0.25f, 0.05f, 50.0f, -50.0f);

    float speed = 0.0f;
    float pwm = 0.0f;
    const float target = 100.0f;

    for (int step = 0; step < 120; step++) {
        pwm += Pid_Increment_Calc(&pid, target, speed);
        if (pwm > 150.0f) pwm = 150.0f;
        if (pwm < -150.0f) pwm = -150.0f;
        /* Simple 1st-order motor plant */
        speed = speed * 0.8f + pwm * 0.2f;
    }

    ASSERT_NEAR_F(target, speed, 1.0f);
}

/* ================= 2. Kalman Filter Tests ================= */

static void test_kalman_1d_denoises_and_converges(void)
{
    kalman_1d_t kf;
    Kalman_1D_Init(&kf, 0.0f, 0.01f, 1.0f);
    float prev_p = kf.p;

    const float noisy_samples[12] = {
        24.8f, 23.2f, 24.5f, 23.7f, 24.3f, 23.9f,
        24.1f, 23.8f, 24.2f, 23.9f, 24.1f, 24.0f
    };

    float est = 0.0f;
    for (int i = 0; i < 12; i++) {
        est = Kalman_1D_Update(&kf, noisy_samples[i]);
    }
    ASSERT_NEAR_F(24.0f, est, 1.5f);
    ASSERT_TRUE(kf.p < prev_p);
    ASSERT_TRUE(kf.k_gain > 0.0f && kf.k_gain < 1.0f);
}

static void test_kalman_2d_tracks_constant_velocity(void)
{
    kalman_2d_t kf;
    const float dt = 0.1f;
    const float true_v = 10.0f;
    Kalman_2D_Init(&kf, 0.0f, 0.05f, 0.2f, dt);

    for (int k = 1; k <= 50; k++) {
        float true_pos = true_v * (k * dt);
        float noise = (k % 2 == 0) ? 0.15f : -0.15f;
        Kalman_2D_Update(&kf, true_pos + noise);
    }

    ASSERT_NEAR_F(50.0f, kf.x, 0.6f);
    ASSERT_NEAR_F(true_v, kf.v, 0.6f);
}

/* ================= 3. Competition Algorithms Tests ================= */

static void test_moving_avg_and_max_len_clamp(void)
{
    moving_avg_t f;
    Moving_Avg_Init(&f, 4);
    ASSERT_NEAR_F(2.5f, Moving_Avg_Update(&f, 10.0f), 1e-4);
    ASSERT_NEAR_F(5.0f, Moving_Avg_Update(&f, 10.0f), 1e-4);
    ASSERT_NEAR_F(7.5f, Moving_Avg_Update(&f, 10.0f), 1e-4);
    ASSERT_NEAR_F(10.0f, Moving_Avg_Update(&f, 10.0f), 1e-4);
    /* Circular wrap replaces first 10.0 with 20.0 -> avg = 50/4 = 12.5 */
    ASSERT_NEAR_F(12.5f, Moving_Avg_Update(&f, 20.0f), 1e-4);

    /* Window larger than ALG_MOVING_AVG_MAX_LEN clamps safely */
    Moving_Avg_Init(&f, 200);
    ASSERT_EQ_INT(ALG_MOVING_AVG_MAX_LEN, f.len);
}

static void test_lowpass_median_amplitude_complementary(void)
{
    /* Low-pass filter */
    lowpass_filter_t lp;
    Lowpass_Filter_Init(&lp, 0.25f, 0.0f);
    ASSERT_NEAR_F(25.0f, Lowpass_Filter_Update(&lp, 100.0f), 1e-4);
    ASSERT_NEAR_F(43.75f, Lowpass_Filter_Update(&lp, 100.0f), 1e-4);

    /* Median filter rejects single large impulse spike */
    median_filter_t med;
    Median_Filter_Init(&med, 5);
    Median_Filter_Update(&med, 10.0f);
    Median_Filter_Update(&med, 11.0f);
    Median_Filter_Update(&med, 9999.0f);
    Median_Filter_Update(&med, 10.5f);
    float m = Median_Filter_Update(&med, 9.5f);
    ASSERT_NEAR_F(10.5f, m, 1e-4);

    /* Amplitude-limit slew-rate filter */
    amplitude_limit_filter_t al;
    Amplitude_Limit_Init(&al, 5.0f, 10.0f);
    ASSERT_NEAR_F(15.0f, Amplitude_Limit_Update(&al, 50.0f), 1e-4);
    ASSERT_NEAR_F(10.0f, Amplitude_Limit_Update(&al, -20.0f), 1e-4);
    ASSERT_NEAR_F(12.0f, Amplitude_Limit_Update(&al, 12.0f), 1e-4);

    /* Complementary filter */
    complementary_filter_t cf;
    Complementary_Filter_Init(&cf, 0.9f);
    float ang = Complementary_Filter_Update(&cf, 100.0f, 20.0f, 0.1f);
    /* 0.9 * (0 + 10) + 0.1 * 20 = 11.0 */
    ASSERT_NEAR_F(11.0f, ang, 1e-4);
}

static void test_dead_zone_symmetric_sign_regression(void)
{
    /* Inside dead zone -> 0 */
    ASSERT_NEAR_F(0.0f, Dead_Zone_Apply(0.0f, -10.0f, 10.0f, 100.0f), 1e-4);
    ASSERT_NEAR_F(0.0f, Dead_Zone_Apply(10.0f, -10.0f, 10.0f, 100.0f), 1e-4);
    ASSERT_NEAR_F(0.0f, Dead_Zone_Apply(-10.0f, -10.0f, 10.0f, 100.0f), 1e-4);

    /* Positive active region */
    ASSERT_NEAR_F(50.0f, Dead_Zone_Apply(55.0f, -10.0f, 10.0f, 100.0f), 1e-4);
    ASSERT_NEAR_F(100.0f, Dead_Zone_Apply(100.0f, -10.0f, 10.0f, 100.0f), 1e-4);

    /* Negative active region (regression test for historical sign inversion bug!) */
    ASSERT_NEAR_F(-50.0f, Dead_Zone_Apply(-55.0f, -10.0f, 10.0f, 100.0f), 1e-4);
    ASSERT_NEAR_F(-100.0f, Dead_Zone_Apply(-100.0f, -10.0f, 10.0f, 100.0f), 1e-4);
}

static void test_linear_interp_mean_and_sort(void)
{
    const float xs[3] = {0.0f, 10.0f, 20.0f};
    const float ys[3] = {0.0f, 100.0f, 500.0f};

    ASSERT_NEAR_F(0.0f, Linear_Interp(-5.0f, xs, ys, 3), 1e-4);
    ASSERT_NEAR_F(50.0f, Linear_Interp(5.0f, xs, ys, 3), 1e-4);
    ASSERT_NEAR_F(300.0f, Linear_Interp(15.0f, xs, ys, 3), 1e-4);
    ASSERT_NEAR_F(500.0f, Linear_Interp(30.0f, xs, ys, 3), 1e-4);

    float vals[5] = {4.0f, 1.0f, 5.0f, 2.0f, 3.0f};
    ASSERT_NEAR_F(0.0f, Array_Mean(vals, 0), 1e-6);
    ASSERT_NEAR_F(3.0f, Array_Mean(vals, 5), 1e-4);

    Bubble_Sort(vals, 5);
    ASSERT_NEAR_F(1.0f, vals[0], 1e-6);
    ASSERT_NEAR_F(3.0f, vals[2], 1e-6);
    ASSERT_NEAR_F(5.0f, vals[4], 1e-6);
}

int main(void)
{
    RUN_TEST(test_pid_position_clamp_and_anti_windup);
    RUN_TEST(test_pid_increment_converges_on_plant);
    RUN_TEST(test_kalman_1d_denoises_and_converges);
    RUN_TEST(test_kalman_2d_tracks_constant_velocity);
    RUN_TEST(test_moving_avg_and_max_len_clamp);
    RUN_TEST(test_lowpass_median_amplitude_complementary);
    RUN_TEST(test_dead_zone_symmetric_sign_regression);
    RUN_TEST(test_linear_interp_mean_and_sort);
    UL_SUMMARY("alg_suite");
}
