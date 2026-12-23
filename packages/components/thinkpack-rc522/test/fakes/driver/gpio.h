/** @file gpio.h
 *  @brief Faked for the thinkpack-rc522 suite. */
#pragma once

#include <stdint.h>

#include "esp_err.h"

/* Codes rc522_driver.c returns that host-test/esp_err.h lacks. */
#define ESP_ERR_INVALID_STATE 0x103
#define ESP_ERR_NOT_FOUND 0x105
#define ESP_ERR_TIMEOUT 0x107
#define ESP_ERR_INVALID_CRC 0x109

typedef enum { GPIO_MODE_INPUT, GPIO_MODE_OUTPUT } gpio_mode_t;
typedef struct {
    uint64_t pin_bit_mask;
    gpio_mode_t mode;
} gpio_config_t;

esp_err_t gpio_config(const gpio_config_t *cfg);
esp_err_t gpio_set_level(int gpio_num, uint32_t level);
