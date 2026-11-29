/**
 * @file power_setting.c
 * @brief NVS storage for the pack-monitor switch (see power_setting.h).
 */
#include "power_setting.h"

#include <stdint.h>

#include "nvs.h"

#define POWER_NVS_NAMESPACE "power"
#define POWER_NVS_KEY_MONITOR "monitor"

bool power_setting_monitor_enabled(void)
{
    nvs_handle_t handle;
    if (nvs_open(POWER_NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return false;
    }
    uint8_t value = 0;
    const esp_err_t err = nvs_get_u8(handle, POWER_NVS_KEY_MONITOR, &value);
    nvs_close(handle);
    return err == ESP_OK && value != 0;
}

esp_err_t power_setting_set_monitor(bool enabled)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(POWER_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_u8(handle, POWER_NVS_KEY_MONITOR, enabled ? 1 : 0);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}
