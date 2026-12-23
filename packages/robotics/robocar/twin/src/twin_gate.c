/**
 * @file twin_gate.c
 * @brief The reset reason and the NVS integers gemini_gate.c reads.
 */

#include "twin_gate.h"

#include <stdint.h>
#include <string.h>

#include "esp_err.h"
#include "esp_system.h"
#include "nvs.h"

static esp_reset_reason_t s_reason = ESP_RST_POWERON;

void twin_gate_set_boot(bool attended)
{
    s_reason = attended ? ESP_RST_POWERON : ESP_RST_PANIC;
}

esp_reset_reason_t esp_reset_reason(void)
{
    return s_reason;
}

/* One namespace is all the twin's sources open ("gemini_gate"), with two keys. */
#define NVS_ENTRIES 4
#define NVS_KEY_BYTES 16 /* NVS_KEY_NAME_MAX_SIZE */

static struct {
    char key[NVS_KEY_BYTES];
    uint32_t value;
} s_store[NVS_ENTRIES];
static size_t s_store_count;

static esp_err_t get(const char *key, uint32_t *out)
{
    for (size_t i = 0; i < s_store_count; i++) {
        if (strcmp(s_store[i].key, key) == 0) {
            *out = s_store[i].value;
            return ESP_OK;
        }
    }
    return ESP_ERR_NVS_NOT_FOUND;
}

static esp_err_t set(const char *key, uint32_t value)
{
    size_t i = 0;
    while (i < s_store_count && strcmp(s_store[i].key, key) != 0) {
        i++;
    }
    if (i == NVS_ENTRIES || strlen(key) >= NVS_KEY_BYTES) {
        return ESP_ERR_NO_MEM;
    }
    if (i == s_store_count) {
        strcpy(s_store[i].key, key);
        s_store_count++;
    }
    s_store[i].value = value;
    return ESP_OK;
}

esp_err_t nvs_open(const char *namespace_name, nvs_open_mode_t open_mode, nvs_handle_t *out_handle)
{
    (void)namespace_name;
    *out_handle = 1;
    /* A read-only open of a namespace nobody has written fails, as in ESP-IDF. */
    return (open_mode == NVS_READONLY && s_store_count == 0) ? ESP_ERR_NVS_NOT_FOUND : ESP_OK;
}

esp_err_t nvs_get_u8(nvs_handle_t handle, const char *key, uint8_t *out_value)
{
    (void)handle;
    uint32_t v = 0;
    const esp_err_t err = get(key, &v);
    if (err == ESP_OK) {
        *out_value = (uint8_t)v;
    }
    return err;
}

esp_err_t nvs_get_u32(nvs_handle_t handle, const char *key, uint32_t *out_value)
{
    (void)handle;
    return get(key, out_value);
}

esp_err_t nvs_set_u8(nvs_handle_t handle, const char *key, uint8_t value)
{
    (void)handle;
    return set(key, value);
}

esp_err_t nvs_set_u32(nvs_handle_t handle, const char *key, uint32_t value)
{
    (void)handle;
    return set(key, value);
}

esp_err_t nvs_commit(nvs_handle_t handle)
{
    (void)handle;
    return ESP_OK;
}

void nvs_close(nvs_handle_t handle)
{
    (void)handle;
}
