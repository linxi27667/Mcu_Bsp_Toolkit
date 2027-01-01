/**
 * @file    test_bsp_i2c_mpu6050.c
 * @brief   Host C11 bit-level virtual I2C slave + MPU6050 emulator testing bsp_sw_i2c & bsp_mpu6050
 */
#include "unity_lite.h"

#include "bsp_mpu6050.h"
#include "bsp_sw_i2c.h"

typedef enum {
    I2C_ST_IDLE = 0,
    I2C_ST_ADDR,
    I2C_ST_ADDR_ACK,
    I2C_ST_REG,
    I2C_ST_REG_ACK,
    I2C_ST_WRITE_DATA,
    I2C_ST_WRITE_ACK,
    I2C_ST_READ_DATA,
    I2C_ST_READ_ACK,
    I2C_ST_IGNORE
} vi2c_state_t;

typedef struct {
    uint8_t scl;
    uint8_t sda_master;
    uint8_t sda_slave;
    uint8_t dev_addr;
    uint8_t regs[256];
    uint8_t reg_ptr;
    vi2c_state_t st;
    uint8_t shift;
    uint8_t bit_cnt;
    uint8_t tx_byte;
    uint32_t delay_ms_total;
} vi2c_mpu_t;

static vi2c_mpu_t g_mpu;

static void vi2c_reset(uint8_t dev_addr)
{
    memset(&g_mpu, 0, sizeof(g_mpu));
    g_mpu.scl = 1;
    g_mpu.sda_master = 1;
    g_mpu.sda_slave = 1;
    g_mpu.dev_addr = dev_addr;
    g_mpu.st = I2C_ST_IDLE;
    g_mpu.regs[MPU_WHO_AM_I_REG] = 0x68;
}

static uint8_t vi2c_sda_line(void)
{
    return (g_mpu.sda_master && g_mpu.sda_slave) ? 1 : 0;
}

static void vi2c_on_scl_rise(void)
{
    uint8_t sda = vi2c_sda_line();
    switch (g_mpu.st) {
    case I2C_ST_ADDR:
    case I2C_ST_REG:
    case I2C_ST_WRITE_DATA:
        g_mpu.shift = (uint8_t)((g_mpu.shift << 1) | (sda & 1U));
        g_mpu.bit_cnt++;
        break;
    case I2C_ST_READ_ACK:
        /* Sample master ACK (0) vs NACK (1) */
        if (sda == 0) {
            g_mpu.reg_ptr++;
            g_mpu.tx_byte = g_mpu.regs[g_mpu.reg_ptr];
            g_mpu.bit_cnt = 0;
        } else {
            g_mpu.st = I2C_ST_IGNORE;
        }
        break;
    default:
        break;
    }
}

static void vi2c_on_scl_fall(void)
{
    switch (g_mpu.st) {
    case I2C_ST_ADDR:
        if (g_mpu.bit_cnt == 8) {
            uint8_t addr7 = g_mpu.shift >> 1;
            uint8_t is_read = g_mpu.shift & 1U;
            g_mpu.bit_cnt = 0;
            if (addr7 == g_mpu.dev_addr) {
                g_mpu.sda_slave = 0; /* Drive ACK */
                g_mpu.st = is_read ? I2C_ST_ADDR_ACK : I2C_ST_ADDR_ACK;
                g_mpu.tx_byte = is_read; /* remember R/W in tx_byte during ADDR_ACK */
            } else {
                g_mpu.sda_slave = 1; /* NACK */
                g_mpu.st = I2C_ST_IGNORE;
            }
        }
        break;
    case I2C_ST_ADDR_ACK:
        if (g_mpu.tx_byte == 1) { /* Read transaction */
            g_mpu.st = I2C_ST_READ_DATA;
            g_mpu.tx_byte = g_mpu.regs[g_mpu.reg_ptr];
            g_mpu.bit_cnt = 0;
            g_mpu.sda_slave = (g_mpu.tx_byte & 0x80U) ? 1 : 0;
        } else { /* Write transaction: next byte is register address */
            g_mpu.sda_slave = 1;
            g_mpu.st = I2C_ST_REG;
            g_mpu.shift = 0;
            g_mpu.bit_cnt = 0;
        }
        break;
    case I2C_ST_REG:
        if (g_mpu.bit_cnt == 8) {
            g_mpu.reg_ptr = g_mpu.shift;
            g_mpu.bit_cnt = 0;
            g_mpu.sda_slave = 0; /* ACK */
            g_mpu.st = I2C_ST_REG_ACK;
        }
        break;
    case I2C_ST_REG_ACK:
        g_mpu.sda_slave = 1;
        g_mpu.st = I2C_ST_WRITE_DATA;
        g_mpu.shift = 0;
        g_mpu.bit_cnt = 0;
        break;
    case I2C_ST_WRITE_DATA:
        if (g_mpu.bit_cnt == 8) {
            g_mpu.regs[g_mpu.reg_ptr++] = g_mpu.shift;
            g_mpu.bit_cnt = 0;
            g_mpu.sda_slave = 0; /* ACK */
            g_mpu.st = I2C_ST_WRITE_ACK;
        }
        break;
    case I2C_ST_WRITE_ACK:
        g_mpu.sda_slave = 1;
        g_mpu.st = I2C_ST_WRITE_DATA;
        g_mpu.shift = 0;
        g_mpu.bit_cnt = 0;
        break;
    case I2C_ST_READ_DATA:
        g_mpu.bit_cnt++;
        if (g_mpu.bit_cnt < 8) {
            g_mpu.sda_slave = ((g_mpu.tx_byte << g_mpu.bit_cnt) & 0x80U) ? 1 : 0;
        } else {
            g_mpu.sda_slave = 1; /* Release SDA for master ACK/NACK */
            g_mpu.st = I2C_ST_READ_ACK;
        }
        break;
    case I2C_ST_READ_ACK:
        g_mpu.st = I2C_ST_READ_DATA;
        g_mpu.bit_cnt = 0;
        g_mpu.sda_slave = (g_mpu.tx_byte & 0x80U) ? 1 : 0;
        break;
    default:
        g_mpu.sda_slave = 1;
        break;
    }
}

static void mock_i2c_init(void) {}

static void mock_i2c_write(void *port, uint16_t pin, uint8_t level)
{
    (void)port;
    uint8_t lv = level ? 1 : 0;
    if (pin == 1) { /* SCL */
        uint8_t prev = g_mpu.scl;
        g_mpu.scl = lv;
        if (prev == 0 && lv == 1) vi2c_on_scl_rise();
        else if (prev == 1 && lv == 0) vi2c_on_scl_fall();
    } else if (pin == 2) { /* SDA */
        uint8_t prev = g_mpu.sda_master;
        g_mpu.sda_master = lv;
        if (g_mpu.scl == 1) {
            if (prev == 1 && lv == 0) {
                /* START / Repeated START */
                g_mpu.st = I2C_ST_ADDR;
                g_mpu.shift = 0;
                g_mpu.bit_cnt = 0;
                g_mpu.sda_slave = 1;
            } else if (prev == 0 && lv == 1) {
                /* STOP */
                g_mpu.st = I2C_ST_IDLE;
                g_mpu.sda_slave = 1;
            }
        }
    }
}

static uint8_t mock_i2c_read(void *port, uint16_t pin)
{
    (void)port;
    return (pin == 2) ? vi2c_sda_line() : g_mpu.scl;
}

static void mock_i2c_delay_us(uint32_t us) { (void)us; }
static void mock_mpu_delay_ms(uint32_t ms) { g_mpu.delay_ms_total += ms; }

static sw_i2c_t make_i2c(void)
{
    sw_i2c_t bus = {
        .scl = {(void *)0x1, 1},
        .sda = {(void *)0x1, 2},
        .Init = mock_i2c_init,
        .Pin_Write = mock_i2c_write,
        .Pin_Read = mock_i2c_read,
        .Delay_us = mock_i2c_delay_us,
    };
    return bus;
}

static void put_be16(uint8_t *dst, int16_t val)
{
    dst[0] = (uint8_t)(((uint16_t)val >> 8) & 0xFFU);
    dst[1] = (uint8_t)((uint16_t)val & 0xFFU);
}

static void test_mpu6050_init_config_and_14byte_burst_read(void)
{
    vi2c_reset(0x68);
    sw_i2c_t bus = make_i2c();
    I2C_Init_Device(&bus);

    /* Seed PWR_MGMT_1 as sleeping (0x40) so init must wake it */
    g_mpu.regs[MPU_PWR_MGMT_1_REG] = 0x40;

    mpu_t mpu = {
        .bus = &bus,
        .dev_addr = 0x68,
        .Delay_ms = mock_mpu_delay_ms,
    };

    ASSERT_EQ_INT(0, MPU6050_Init_Device(&mpu));
    ASSERT_EQ_U32(50, g_mpu.delay_ms_total);
    ASSERT_EQ_U32(0x00, g_mpu.regs[MPU_PWR_MGMT_1_REG]);
    ASSERT_EQ_U32(0x07, g_mpu.regs[MPU_SMPLRT_DIV_REG]);
    ASSERT_EQ_U32(0x06, g_mpu.regs[MPU_CONFIG_REG]);
    ASSERT_EQ_U32(0x00, g_mpu.regs[MPU_ACCEL_CONFIG_REG]);
    ASSERT_EQ_U32(0x18, g_mpu.regs[MPU_GYRO_CONFIG_REG]);

    /* Load known 14-byte raw IMU frame at 0x3B..0x48 */
    put_be16(&g_mpu.regs[MPU_ACCEL_XOUT_H_REG + 0], 16384);   /* +1.00 g */
    put_be16(&g_mpu.regs[MPU_ACCEL_XOUT_H_REG + 2], -8192);   /* -0.50 g */
    put_be16(&g_mpu.regs[MPU_ACCEL_XOUT_H_REG + 4], 16384);   /* +1.00 g */
    put_be16(&g_mpu.regs[MPU_ACCEL_XOUT_H_REG + 6], 340);     /* 37.53 C */
    put_be16(&g_mpu.regs[MPU_ACCEL_XOUT_H_REG + 8], 1640);    /* +100.0 dps */
    put_be16(&g_mpu.regs[MPU_ACCEL_XOUT_H_REG + 10], -820);   /* -50.0 dps */
    put_be16(&g_mpu.regs[MPU_ACCEL_XOUT_H_REG + 12], 328);    /* +20.0 dps */

    MPU6050_Read_Data(&mpu);
    ASSERT_NEAR_F(1.0f, mpu.accel_x, 1e-3);
    ASSERT_NEAR_F(-0.5f, mpu.accel_y, 1e-3);
    ASSERT_NEAR_F(1.0f, mpu.accel_z, 1e-3);
    ASSERT_NEAR_F(37.53f, mpu.temp, 1e-2);
    ASSERT_NEAR_F(100.0f, mpu.gyro_x, 1e-2);
    ASSERT_NEAR_F(-50.0f, mpu.gyro_y, 1e-2);
    ASSERT_NEAR_F(20.0f, mpu.gyro_z, 1e-2);
}

static void test_mpu6050_bad_whoami_and_i2c_nack(void)
{
    vi2c_reset(0x68);
    sw_i2c_t bus = make_i2c();
    mpu_t mpu = {.bus = &bus, .dev_addr = 0x68, .Delay_ms = mock_mpu_delay_ms};

    /* Wrong WHO_AM_I fails init */
    g_mpu.regs[MPU_WHO_AM_I_REG] = 0x00;
    ASSERT_EQ_INT(1, MPU6050_Init_Device(&mpu));

    /* Wrong I2C address triggers NACK error */
    uint8_t val = 0xAA;
    ASSERT_EQ_INT(1, I2C_Write_Reg(&bus, 0x50, 0x01, &val, 1));
    ASSERT_EQ_INT(1, I2C_Read_Reg(&bus, 0x50, 0x01, &val, 1));
}

int main(void)
{
    RUN_TEST(test_mpu6050_init_config_and_14byte_burst_read);
    RUN_TEST(test_mpu6050_bad_whoami_and_i2c_nack);
    UL_SUMMARY("bsp_i2c_mpu6050");
}
