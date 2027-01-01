/**
 * @file    test_bsp_spi_w25qxx.c
 * @brief   Host C11 behavioral tests for bsp_spi + bsp_w25qxx against a virtual W25Q128 NOR Flash emulator
 */
#include "unity_lite.h"

#include "bsp_spi.h"
#include "bsp_w25qxx.h"

#define VFLASH_SIZE 16384U /* 4 sectors x 4096 B */

typedef struct {
    uint8_t mem[VFLASH_SIZE];
    uint8_t cs_active;
    uint8_t wel;
    uint8_t busy_polls_left;
    uint8_t cur_cmd;
    uint32_t cur_addr;
    uint8_t addr_set;
    uint8_t inject_spi_error;
} vflash_t;

static vflash_t g_flash;

static void vflash_reset(void)
{
    memset(g_flash.mem, 0xFF, sizeof(g_flash.mem));
    g_flash.cs_active = 0;
    g_flash.wel = 0;
    g_flash.busy_polls_left = 0;
    g_flash.cur_cmd = 0;
    g_flash.cur_addr = 0;
    g_flash.addr_set = 0;
    g_flash.inject_spi_error = 0;
}

static void mock_spi_init(void) {}

static void mock_spi_cs(void *port, uint16_t pin, uint8_t level)
{
    (void)port;
    (void)pin;
    if (level == 0) {
        g_flash.cs_active = 1;
        g_flash.cur_cmd = 0;
        g_flash.addr_set = 0;
    } else {
        g_flash.cs_active = 0;
        g_flash.cur_cmd = 0;
        g_flash.addr_set = 0;
    }
}

static uint8_t mock_spi_tx(void *hspi, const uint8_t *tx_data, uint16_t size, uint32_t timeout)
{
    (void)hspi;
    (void)timeout;
    if (g_flash.inject_spi_error) return 1;
    if (!g_flash.cs_active || tx_data == NULL || size == 0) return 1;

    if (g_flash.cur_cmd == 0) {
        g_flash.cur_cmd = tx_data[0];
        if (g_flash.cur_cmd == 0x06) { /* WRITE_ENABLE */
            g_flash.wel = 1;
            return 0;
        }
        if (g_flash.cur_cmd == 0xC7) { /* CHIP_ERASE */
            if (g_flash.wel) {
                memset(g_flash.mem, 0xFF, sizeof(g_flash.mem));
                g_flash.wel = 0;
                g_flash.busy_polls_left = 2;
            }
            return 0;
        }
        if (size >= 4 && (g_flash.cur_cmd == 0x03 || g_flash.cur_cmd == 0x02 || g_flash.cur_cmd == 0x20)) {
            g_flash.cur_addr = ((uint32_t)tx_data[1] << 16) | ((uint32_t)tx_data[2] << 8) | tx_data[3];
            g_flash.addr_set = 1;
            if (g_flash.cur_cmd == 0x20 && g_flash.wel && (g_flash.cur_addr + 4096U <= VFLASH_SIZE)) {
                memset(&g_flash.mem[g_flash.cur_addr], 0xFF, 4096U);
                g_flash.wel = 0;
                g_flash.busy_polls_left = 2;
            }
            return 0;
        }
        return 0;
    }

    /* Follow-up payload write for PAGE_PROGRAM (0x02) */
    if (g_flash.cur_cmd == 0x02 && g_flash.addr_set && g_flash.wel) {
        for (uint16_t i = 0; i < size; i++) {
            uint32_t a = g_flash.cur_addr + i;
            if (a < VFLASH_SIZE) {
                /* NOR flash programming can only clear 1 -> 0 bits */
                g_flash.mem[a] &= tx_data[i];
            }
        }
        g_flash.wel = 0;
        g_flash.busy_polls_left = 1;
        return 0;
    }
    return 0;
}

static uint8_t mock_spi_txrx(void *hspi, const uint8_t *tx_data, uint8_t *rx_data, uint16_t size, uint32_t timeout)
{
    (void)hspi;
    (void)timeout;
    if (g_flash.inject_spi_error) return 1;
    if (!g_flash.cs_active || rx_data == NULL || size == 0) return 1;

    /* Read continuation after 0x03 command + 24-bit address */
    if (tx_data == NULL && g_flash.cur_cmd == 0x03 && g_flash.addr_set) {
        for (uint16_t i = 0; i < size; i++) {
            uint32_t a = g_flash.cur_addr + i;
            rx_data[i] = (a < VFLASH_SIZE) ? g_flash.mem[a] : 0xFF;
        }
        return 0;
    }

    if (tx_data != NULL) {
        uint8_t cmd = tx_data[0];
        memset(rx_data, 0xFF, size);
        if (cmd == 0x05 && size >= 2) { /* STATUS_REG */
            if (g_flash.busy_polls_left > 0) {
                g_flash.busy_polls_left--;
                rx_data[1] = 0x01; /* BUSY=1 */
            } else {
                rx_data[1] = g_flash.wel ? 0x02 : 0x00;
            }
            return 0;
        }
        if (cmd == 0x9F && size >= 4) { /* JEDEC_ID */
            rx_data[1] = 0xEF;
            rx_data[2] = 0x40;
            rx_data[3] = 0x18;
            return 0;
        }
        if (cmd == 0x90 && size >= 5) { /* DEVICE_ID */
            rx_data[3] = 0xEF;
            rx_data[4] = 0x17;
            return 0;
        }
    }
    return 0;
}

static spi_bus_t make_bus(void)
{
    spi_bus_t bus = {
        .handle = (void *)0x40013000,
        .cs = {(void *)0x40020000, 4},
        .Init = mock_spi_init,
        .CS_Write = mock_spi_cs,
        .Transmit = mock_spi_tx,
        .Transmit_Receive = mock_spi_txrx,
    };
    return bus;
}

static void test_w25qxx_ids_and_guards(void)
{
    vflash_reset();
    spi_bus_t bus = make_bus();
    SPI_Bus_Init(&bus);
    w25q_t flash = {.bus = &bus};

    ASSERT_EQ_INT(W25Q_OK, W25Q_Init_Device(&flash));
    ASSERT_EQ_U32(0xEF4018U, W25Q_Read_JEDEC_ID(&flash));
    ASSERT_EQ_U32(0xEF17U, W25Q_Read_Device_ID(&flash));

    /* Unaligned sector erase must fail */
    ASSERT_EQ_INT(W25Q_ERR, W25Q_Sector_Erase(&flash, 0x0100));
    /* Cross-page single Page_Program must fail (addr=250 + len=10 > 256) */
    uint8_t dummy[10] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    ASSERT_EQ_INT(W25Q_ERR, W25Q_Page_Program(&flash, 250, dummy, 10));
    /* Zero length rejected */
    ASSERT_EQ_INT(W25Q_ERR, W25Q_Page_Program(&flash, 0, dummy, 0));
    ASSERT_EQ_INT(W25Q_ERR, W25Q_Write_MultiPage(&flash, 0, dummy, 0));
}

static void test_w25qxx_multipage_write_readback_and_erase(void)
{
    vflash_reset();
    spi_bus_t bus = make_bus();
    w25q_t flash = {.bus = &bus};

    /* Write 520 bytes starting at unaligned offset 0x00F0 -> spans 3 pages! */
    uint8_t tx_buf[520];
    uint8_t rx_buf[520];
    for (uint16_t i = 0; i < 520; i++) {
        tx_buf[i] = (uint8_t)((i * 37U + 13U) & 0xFFU);
    }

    ASSERT_EQ_INT(W25Q_OK, W25Q_Write_MultiPage(&flash, 0x00F0, tx_buf, 520));
    ASSERT_EQ_INT(W25Q_OK, W25Q_Read_Buffer(&flash, 0x00F0, rx_buf, 520));
    ASSERT_MEM_EQ(tx_buf, rx_buf, 520);
    ASSERT_EQ_U32(tx_buf[0], W25Q_Read_Byte(&flash, 0x00F0));
    ASSERT_EQ_U32(tx_buf[519], W25Q_Read_Byte(&flash, 0x00F0 + 519));

    /* Write signature in sector 1 (0x1000), erase sector 0 (0x0000) -> sector 1 survives */
    uint8_t sig[4] = {0xDE, 0xAD, 0xBE, 0xEF};
    ASSERT_EQ_INT(W25Q_OK, W25Q_Page_Program(&flash, 0x1000, sig, 4));
    ASSERT_EQ_INT(W25Q_OK, W25Q_Sector_Erase(&flash, 0x0000));
    ASSERT_EQ_U32(0xFF, W25Q_Read_Byte(&flash, 0x00F0));
    ASSERT_EQ_U32(0xDE, W25Q_Read_Byte(&flash, 0x1000));

    /* Chip erase wipes sector 1 as well */
    ASSERT_EQ_INT(W25Q_OK, W25Q_Chip_Erase(&flash));
    ASSERT_EQ_U32(0xFF, W25Q_Read_Byte(&flash, 0x1000));

    /* SPI bus fault propagates cleanly as W25Q_ERR */
    g_flash.inject_spi_error = 1;
    ASSERT_EQ_U32(0U, W25Q_Read_JEDEC_ID(&flash));
    ASSERT_EQ_INT(W25Q_ERR, W25Q_Read_Buffer(&flash, 0x0000, rx_buf, 4));
}

int main(void)
{
    RUN_TEST(test_w25qxx_ids_and_guards);
    RUN_TEST(test_w25qxx_multipage_write_readback_and_erase);
    UL_SUMMARY("bsp_spi_w25qxx");
}
