/**
 * @file esp_system.h — behaviour-twin shim.
 *
 * esp_reset_reason(), which gemini_gate.c reads at boot to tell a reset a
 * person caused from one nobody did. src/twin_gate.c supplies it. The values
 * are ESP-IDF's (components/esp_system/include/esp_system.h).
 */
#pragma once

typedef enum {
    ESP_RST_UNKNOWN = 0,
    ESP_RST_POWERON = 1,
    ESP_RST_EXT = 2,
    ESP_RST_SW = 3,
    ESP_RST_PANIC = 4,
    ESP_RST_INT_WDT = 5,
    ESP_RST_TASK_WDT = 6,
    ESP_RST_WDT = 7,
    ESP_RST_DEEPSLEEP = 8,
    ESP_RST_BROWNOUT = 9,
    ESP_RST_SDIO = 10,
    ESP_RST_USB = 11,
} esp_reset_reason_t;

esp_reset_reason_t esp_reset_reason(void);
