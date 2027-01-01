/**
 * @file    test_bsp_key_led_uart.c
 * @brief   Host C11 behavioral unit tests for bsp_key, bsp_led, and bsp_uart with HAL mocks
 */
#include "unity_lite.h"

#include "bsp_key.h"
#include "bsp_led.h"
#include "bsp_uart.h"

/* ================= 1. Mock GPIO for Key & LED ================= */

static uint8_t g_key_levels[4] = {KEY_RELEASE, KEY_RELEASE, KEY_RELEASE, KEY_RELEASE};

static uint8_t mock_key_read(void *port, uint16_t pin)
{
    (void)port;
    return (pin < 4) ? g_key_levels[pin] : KEY_RELEASE;
}

static void *g_led_last_port = NULL;
static uint16_t g_led_last_pin = 0;
static uint8_t g_led_last_level = 0xFF;
static int g_led_write_calls = 0;

static void mock_led_write(void *port, uint16_t pin, uint8_t level)
{
    g_led_last_port = port;
    g_led_last_pin = pin;
    g_led_last_level = level;
    g_led_write_calls++;
}

static void test_bsp_key_glitch_short_double_and_long_press(void)
{
    key_t keys[2];
    keys[0].gpio.port = (void *)0x1000;
    keys[0].gpio.pin = 0;
    keys[0].Gpio_Read = mock_key_read;
    keys[1].gpio.port = (void *)0x1000;
    keys[1].gpio.pin = 1;
    keys[1].Gpio_Read = mock_key_read;

    g_key_levels[0] = KEY_RELEASE;
    g_key_levels[1] = KEY_RELEASE;
    BSP_Key_Init(keys, 2);

    /* 1. Single-tick noise glitch must be rejected */
    g_key_levels[0] = KEY_PRESS;
    BSP_Key_Scan(keys, 2);
    g_key_levels[0] = KEY_RELEASE;
    BSP_Key_Scan(keys, 2);
    ASSERT_EQ_INT(KEY_JUDGE_IDLE, keys[0].judge);
    ASSERT_EQ_INT(KEY_EVENT_IDLE, BSP_Key_GetEvent(&keys[0]));

    /* 2. Short press: hold 3 ticks, release, wait > KEY_DOUBLECLICK_TIMEOUT */
    g_key_levels[0] = KEY_PRESS;
    for (int i = 0; i < 3; i++) BSP_Key_Scan(keys, 2);
    g_key_levels[0] = KEY_RELEASE;
    for (int i = 0; i <= KEY_DOUBLECLICK_TIMEOUT + 2; i++) BSP_Key_Scan(keys, 2);
    ASSERT_EQ_INT(KEY_EVENT_PUSH, BSP_Key_GetEvent(&keys[0]));
    /* Event flag clears after read */
    ASSERT_EQ_INT(KEY_EVENT_IDLE, BSP_Key_GetEvent(&keys[0]));
    /* Key 1 remained untouched */
    ASSERT_EQ_INT(KEY_EVENT_IDLE, BSP_Key_GetEvent(&keys[1]));

    /* 3. Double click: press, release, second press within timeout */
    g_key_levels[0] = KEY_PRESS;
    for (int i = 0; i < 3; i++) BSP_Key_Scan(keys, 2);
    g_key_levels[0] = KEY_RELEASE;
    for (int i = 0; i < 4; i++) BSP_Key_Scan(keys, 2);
    g_key_levels[0] = KEY_PRESS;
    BSP_Key_Scan(keys, 2);
    ASSERT_EQ_INT(KEY_EVENT_DOUBLECLICK, BSP_Key_GetEvent(&keys[0]));
    g_key_levels[0] = KEY_RELEASE;
    BSP_Key_Scan(keys, 2);
    ASSERT_EQ_INT(KEY_JUDGE_IDLE, keys[0].judge);

    /* 4. Long press: hold >= KEY_LONGPUSH_MINTIME + 2 ticks */
    g_key_levels[1] = KEY_PRESS;
    for (int i = 0; i < KEY_LONGPUSH_MINTIME + 3; i++) BSP_Key_Scan(keys, 2);
    ASSERT_EQ_INT(KEY_EVENT_LONGPUSH, BSP_Key_GetEvent(&keys[1]));
    g_key_levels[1] = KEY_RELEASE;
    BSP_Key_Scan(keys, 2);
    ASSERT_EQ_INT(KEY_JUDGE_IDLE, keys[1].judge);
}

static void test_bsp_key_easy_scan(void)
{
    key_t k;
    k.gpio.port = (void *)0x2000;
    k.gpio.pin = 2;
    k.Gpio_Read = mock_key_read;
    g_key_levels[2] = KEY_RELEASE;
    BSP_Key_Init(&k, 1);

    g_key_levels[2] = KEY_PRESS;
    BSP_Key_EasyScan(&k, 1); /* IDLE -> PRESS */
    BSP_Key_EasyScan(&k, 1); /* PRESS -> LONGPUSH */
    g_key_levels[2] = KEY_RELEASE;
    BSP_Key_EasyScan(&k, 1); /* LONGPUSH + RELEASE -> f_push=1 */
    ASSERT_EQ_INT(KEY_EVENT_PUSH, BSP_Key_GetEvent(&k));
}

static void test_bsp_led_state_and_null_safety(void)
{
    g_led_write_calls = 0;
    BSP_LED_Init(NULL);
    BSP_LED_On(NULL);
    BSP_LED_Off(NULL);
    BSP_LED_Toggle(NULL);
    ASSERT_EQ_INT(0, g_led_write_calls);

    led_t led = {
        .gpio = {(void *)0x40020000, 13},
        .state = LED_STATE_OFF,
        .Gpio_Write = mock_led_write,
    };
    BSP_LED_Init(&led);
    ASSERT_EQ_INT(1, g_led_write_calls);
    ASSERT_EQ_INT(LED_STATE_OFF, g_led_last_level);
    ASSERT_EQ_U32(13, g_led_last_pin);
    ASSERT_TRUE(g_led_last_port == (void *)0x40020000);

    BSP_LED_On(&led);
    ASSERT_EQ_INT(LED_STATE_ON, led.state);
    ASSERT_EQ_INT(LED_STATE_ON, g_led_last_level);

    BSP_LED_Toggle(&led);
    ASSERT_EQ_INT(LED_STATE_OFF, led.state);
    ASSERT_EQ_INT(LED_STATE_OFF, g_led_last_level);

    BSP_LED_Toggle(&led);
    ASSERT_EQ_INT(LED_STATE_ON, led.state);
    ASSERT_EQ_INT(LED_STATE_ON, g_led_last_level);

    BSP_LED_Off(&led);
    ASSERT_EQ_INT(LED_STATE_OFF, led.state);
    ASSERT_EQ_INT(LED_STATE_OFF, g_led_last_level);
}

static void test_bsp_uart_timeout_framing_and_overflow_guard(void)
{
    uint8_t out[260];
    uint16_t len = 0;

    /* No frame initially */
    ASSERT_FALSE(BSP_UART_Get_Frame(out, &len));

    /* Feed 3 bytes, tick 5ms (not expired), feed 2 more bytes (resets 10ms timer) */
    const uint8_t payload[5] = {0xAA, 0x55, 0x01, 0x02, 0xFE};
    BSP_UART_RxCallback(payload[0]);
    BSP_UART_RxCallback(payload[1]);
    BSP_UART_RxCallback(payload[2]);
    for (int ms = 0; ms < 5; ms++) BSP_UART_Timeout_Tick();
    ASSERT_FALSE(BSP_UART_Get_Frame(out, &len));

    BSP_UART_RxCallback(payload[3]);
    BSP_UART_RxCallback(payload[4]);
    for (int ms = 0; ms < 9; ms++) BSP_UART_Timeout_Tick();
    ASSERT_FALSE(BSP_UART_Get_Frame(out, &len));

    /* 10th ms tick completes the frame */
    BSP_UART_Timeout_Tick();
    ASSERT_TRUE(BSP_UART_Get_Frame(out, &len));
    ASSERT_EQ_INT(5, len);
    ASSERT_MEM_EQ(payload, out, 5);

    /* Second read returns false */
    ASSERT_FALSE(BSP_UART_Get_Frame(out, &len));

    /* Overflow guard: feed 300 bytes -> capped safely at 256 bytes */
    for (int i = 0; i < 300; i++) {
        BSP_UART_RxCallback((uint8_t)(i & 0xFF));
    }
    for (int ms = 0; ms < 10; ms++) BSP_UART_Timeout_Tick();
    ASSERT_TRUE(BSP_UART_Get_Frame(out, &len));
    ASSERT_EQ_INT(256, len);
    ASSERT_EQ_U32(0x00, out[0]);
    ASSERT_EQ_U32(0xFF, out[255]);
}

int main(void)
{
    RUN_TEST(test_bsp_key_glitch_short_double_and_long_press);
    RUN_TEST(test_bsp_key_easy_scan);
    RUN_TEST(test_bsp_led_state_and_null_safety);
    RUN_TEST(test_bsp_uart_timeout_framing_and_overflow_guard);
    UL_SUMMARY("bsp_key_led_uart");
}
