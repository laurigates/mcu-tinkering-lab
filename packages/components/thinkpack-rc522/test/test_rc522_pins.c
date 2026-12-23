/**
 * @file test_rc522_pins.c
 * @brief Which GPIOs thinkpack_rc522_init() claims, built with the board one
 *        consumer's sdkconfig.defaults selects.
 *
 * Until #1173 the pins hung on a macro no build defined, so finderbox drove
 * the XIAO's pins. The Makefile builds this file once per consumer and passes
 * the pins its WIRING.md gives: <sck> <miso> <mosi> <cs> <rst>.
 */
#include <stdlib.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "thinkpack_rc522.h"
#include "unity_compat.h"

static spi_bus_config_t bus;
static spi_device_interface_config_t dev;
static uint64_t output_mask;
static int driven_pin = -1;

esp_err_t gpio_config(const gpio_config_t *cfg)
{
    output_mask |= cfg->pin_bit_mask;
    return ESP_OK;
}

esp_err_t gpio_set_level(int gpio_num, uint32_t level)
{
    (void)level;
    driven_pin = gpio_num;
    return ESP_OK;
}

esp_err_t spi_bus_initialize(int host, const spi_bus_config_t *cfg, int dma)
{
    (void)host;
    (void)dma;
    bus = *cfg;
    return ESP_OK;
}

esp_err_t spi_bus_add_device(int host, const spi_device_interface_config_t *cfg,
                             spi_device_handle_t *handle)
{
    (void)host;
    dev = *cfg;
    *handle = NULL;
    return ESP_OK;
}

/* Every register reads 0x00, so init ends in "RC522 not detected". */
esp_err_t spi_device_transmit(spi_device_handle_t handle, spi_transaction_t *t)
{
    (void)handle;
    if (t->rx_buffer) {
        memset(t->rx_buffer, 0, t->length / 8);
    }
    return ESP_OK;
}

void vTaskDelay(TickType_t ticks)
{
    (void)ticks;
}

int main(int argc, char **argv)
{
    if (argc != 6) {
        fprintf(stderr, "usage: %s <sck> <miso> <mosi> <cs> <rst>\n", argv[0]);
        return 2;
    }
    UNITY_BEGIN();
    TEST_ASSERT_EQUAL_INT(ESP_ERR_NOT_FOUND, thinkpack_rc522_init());
    TEST_ASSERT_EQUAL_INT(atoi(argv[1]), bus.sclk_io_num);
    TEST_ASSERT_EQUAL_INT(atoi(argv[2]), bus.miso_io_num);
    TEST_ASSERT_EQUAL_INT(atoi(argv[3]), bus.mosi_io_num);
    TEST_ASSERT_EQUAL_INT(atoi(argv[4]), dev.spics_io_num);
    TEST_ASSERT_EQUAL_INT(atoi(argv[5]), driven_pin);
    TEST_ASSERT_TRUE(output_mask == 1ULL << atoi(argv[5]));
    return UNITY_END();
}
