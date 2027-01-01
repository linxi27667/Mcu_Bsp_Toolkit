/**
 * @file    test_bsp_actuators.c
 * @brief   Host C11 behavioral unit tests for bsp_servo, bsp_stepper & bsp_encoder_motor
 *          Supports both STM32 and MSPM0G3507 BSP implementations via -DTARGET_MSPM0.
 */
#include "unity_lite.h"

#include "bsp_encoder_motor.h"
#include "bsp_servo.h"
#include "bsp_stepper.h"

/* ================= 1. Servo Mock & Tests ================= */

static int g_servo_init_calls = 0;
static void *g_servo_last_timer = NULL;
static uint32_t g_servo_last_ch = 0;
static uint16_t g_servo_last_pulse = 0;

static int8_t mock_servo_init(void *timer, uint32_t channel)
{
    g_servo_init_calls++;
    g_servo_last_timer = timer;
    g_servo_last_ch = channel;
    return 0;
}

static void mock_servo_set_pulse(void *timer, uint32_t channel, uint16_t pulse)
{
    g_servo_last_timer = timer;
    g_servo_last_ch = channel;
    g_servo_last_pulse = pulse;
}

static void test_bsp_servo_angle_mapping_and_clamping(void)
{
    g_servo_init_calls = 0;
    Servo_Init_Device(NULL);
    Servo_Set_Angle(NULL, 90.0f);
    ASSERT_EQ_INT(0, g_servo_init_calls);

    servo_t s = {
        .pwm_pin = {(void *)0x40000000, 2},
        .angle = 45.0f,
        .Init = mock_servo_init,
        .Set_Pulse = mock_servo_set_pulse,
    };

    Servo_Init_Device(&s);
    ASSERT_EQ_INT(1, g_servo_init_calls);
    ASSERT_NEAR_F(0.0f, s.angle, 1e-5);

    Servo_Set_Angle(&s, 0.0f);
    ASSERT_EQ_U32(500, g_servo_last_pulse);

    Servo_Set_Angle(&s, 90.0f);
    ASSERT_NEAR_F(90.0f, s.angle, 1e-4);
    ASSERT_EQ_U32(1500, g_servo_last_pulse);

    Servo_Set_Angle(&s, 180.0f);
    ASSERT_EQ_U32(2500, g_servo_last_pulse);

    /* Out-of-range clamping */
    Servo_Set_Angle(&s, -30.0f);
    ASSERT_NEAR_F(0.0f, s.angle, 1e-4);
    ASSERT_EQ_U32(500, g_servo_last_pulse);

    Servo_Set_Angle(&s, 270.0f);
    ASSERT_NEAR_F(180.0f, s.angle, 1e-4);
    ASSERT_EQ_U32(2500, g_servo_last_pulse);
}

/* ================= 2. Stepper Mock & Tests ================= */

static int g_stp_init_calls = 0;
static uint8_t g_stp_dir_level = 0xFF;
static int g_stp_high_pulses = 0;
static int g_stp_low_pulses = 0;
static uint32_t g_stp_delay_total_us = 0;

static void mock_stp_init(void) { g_stp_init_calls++; }

static void mock_stp_write(void *port, uint16_t pin, uint8_t level)
{
    (void)port;
    if (pin == 1) {
        g_stp_dir_level = level;
    } else if (pin == 2) {
        if (level) g_stp_high_pulses++;
        else g_stp_low_pulses++;
    }
}

static void mock_stp_delay(uint32_t us) { g_stp_delay_total_us += us; }

static void test_bsp_stepper_dir_and_exact_step_pulses(void)
{
    g_stp_init_calls = 0;
    g_stp_high_pulses = 0;
    g_stp_low_pulses = 0;
    g_stp_delay_total_us = 0;

    stepper_t stp = {
        .dir_pin = {(void *)0x1, 1},
        .step_pin = {(void *)0x1, 2},
        .Init = mock_stp_init,
        .Gpio_Write = mock_stp_write,
        .Delay_us = mock_stp_delay,
    };

    Stepper_Init_Device(&stp);
    ASSERT_EQ_INT(1, g_stp_init_calls);

    Stepper_Run(&stp, 1, 25, 40);
    ASSERT_EQ_INT(1, g_stp_dir_level);
    ASSERT_EQ_INT(25, g_stp_high_pulses);
    ASSERT_EQ_INT(25, g_stp_low_pulses);
    ASSERT_EQ_U32(25U * 2U * 40U, g_stp_delay_total_us);

    Stepper_Run(&stp, 0, 10, 50);
    ASSERT_EQ_INT(0, g_stp_dir_level);
    ASSERT_EQ_INT(35, g_stp_high_pulses);
    ASSERT_EQ_INT(35, g_stp_low_pulses);
}

/* ================= 3. Encoder Motor Mock & Tests ================= */

static uint8_t g_mot_dir1 = 0xFF;
static uint8_t g_mot_dir2 = 0xFF;
static uint32_t g_mot_pwm = 0xFFFFFFFF;
static int32_t g_enc_deltas[3] = {120, 80, -50};
static int g_enc_idx = 0;

#ifdef TARGET_MSPM0
static int g_mot_init_calls = 0;
static void mock_mot_init_mspm0(bsp_motor_t *m) { (void)m; g_mot_init_calls++; }
static void mock_mot_gpio_mspm0(void *port, uint32_t pin, uint8_t level)
{
    (void)port;
    if (pin == 10) g_mot_dir1 = level;
    if (pin == 11) g_mot_dir2 = level;
}
static void mock_mot_pwm(void *timer, uint32_t ch, uint32_t duty)
{
    (void)timer; (void)ch;
    g_mot_pwm = duty;
}
static int32_t mock_enc_read_mspm0(void *enc_timer, uint32_t *last_count, bool *first_read)
{
    (void)enc_timer;
    if (*first_read) {
        *first_read = false;
    }
    int32_t d = (g_enc_idx < 3) ? g_enc_deltas[g_enc_idx++] : 0;
    *last_count += (uint32_t)d;
    return d;
}

static void test_bsp_encoder_motor_hbridge_and_odometry(void)
{
    g_mot_init_calls = 0;
    g_enc_idx = 0;
    bsp_motor_t m = {
        .dir_pin1 = {(void *)0x1, 10},
        .dir_pin2 = {(void *)0x1, 11},
        .pwm_timer = (void *)0x2,
        .pwm_channel = 0,
        .enc_timer = (void *)0x3,
        .Init = mock_mot_init_mspm0,
        .Gpio_Write = mock_mot_gpio_mspm0,
        .Pwm_Write = mock_mot_pwm,
        .Enc_Read = mock_enc_read_mspm0,
    };

    BSP_Motor_Init_Device(&m);
    ASSERT_EQ_INT(1, g_mot_init_calls);
    ASSERT_TRUE(m.first_enc_read);

    BSP_Motor_Set_Speed(&m, 450);
    ASSERT_EQ_INT(1, g_mot_dir1);
    ASSERT_EQ_INT(0, g_mot_dir2);
    ASSERT_EQ_U32(450, g_mot_pwm);

    BSP_Motor_Set_Speed(&m, -320);
    ASSERT_EQ_INT(0, g_mot_dir1);
    ASSERT_EQ_INT(1, g_mot_dir2);
    ASSERT_EQ_U32(320, g_mot_pwm);

    BSP_Motor_Set_Speed(&m, 0);
    ASSERT_EQ_INT(0, g_mot_dir1);
    ASSERT_EQ_INT(0, g_mot_dir2);
    ASSERT_EQ_U32(0, g_mot_pwm);

    BSP_Motor_Update_Status(&m);
    BSP_Motor_Update_Status(&m);
    BSP_Motor_Update_Status(&m);
    ASSERT_FALSE(m.first_enc_read);
    ASSERT_EQ_INT(-50, m.encoder_speed);
    ASSERT_EQ_INT(150, m.total_position);
}
#else
static int g_mot_init_calls = 0;
static void mock_mot_init_stm32(void) { g_mot_init_calls++; }
static void mock_mot_gpio_stm32(void *port, uint16_t pin, uint8_t level)
{
    (void)port;
    if (pin == 10) g_mot_dir1 = level;
    if (pin == 11) g_mot_dir2 = level;
}
static void mock_mot_pwm(void *timer, uint32_t ch, uint32_t duty)
{
    (void)timer; (void)ch;
    g_mot_pwm = duty;
}
static int32_t mock_enc_read_stm32(void)
{
    return (g_enc_idx < 3) ? g_enc_deltas[g_enc_idx++] : 0;
}

static void test_bsp_encoder_motor_hbridge_and_odometry(void)
{
    g_mot_init_calls = 0;
    g_enc_idx = 0;
    motor_t m = {
        .dir_pin1 = {(void *)0x1, 10},
        .dir_pin2 = {(void *)0x1, 11},
        .pwm_timer = (void *)0x2,
        .pwm_channel = 1,
        .Init = mock_mot_init_stm32,
        .Gpio_Write = mock_mot_gpio_stm32,
        .Pwm_Write = mock_mot_pwm,
        .Enc_Read = mock_enc_read_stm32,
    };

    Motor_Init_Device(&m);
    ASSERT_EQ_INT(1, g_mot_init_calls);

    Motor_Set_Speed(&m, 450);
    ASSERT_EQ_INT(1, g_mot_dir1);
    ASSERT_EQ_INT(0, g_mot_dir2);
    ASSERT_EQ_U32(450, g_mot_pwm);

    Motor_Set_Speed(&m, -320);
    ASSERT_EQ_INT(0, g_mot_dir1);
    ASSERT_EQ_INT(1, g_mot_dir2);
    ASSERT_EQ_U32(320, g_mot_pwm);

    Motor_Set_Speed(&m, 0);
    ASSERT_EQ_INT(0, g_mot_dir1);
    ASSERT_EQ_INT(0, g_mot_dir2);
    ASSERT_EQ_U32(0, g_mot_pwm);

    Motor_Update_Status(&m);
    Motor_Update_Status(&m);
    Motor_Update_Status(&m);
    ASSERT_EQ_INT(-50, m.encoder_speed);
    ASSERT_EQ_INT(150, m.total_position);
}
#endif

int main(void)
{
    RUN_TEST(test_bsp_servo_angle_mapping_and_clamping);
    RUN_TEST(test_bsp_stepper_dir_and_exact_step_pulses);
    RUN_TEST(test_bsp_encoder_motor_hbridge_and_odometry);
    UL_SUMMARY("bsp_actuators");
}
