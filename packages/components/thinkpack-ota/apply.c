/**
 * @file apply.c
 * @brief ESP-only flash sink for the OTA receiver: chunks are written
 *        straight to the next OTA partition at their offset, read back
 *        from it for the SHA256, then committed and booted (#1102).
 *        Guarded behind ESP_PLATFORM so host tests skip this translation
 *        unit entirely.
 */

#ifdef ESP_PLATFORM

#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "thinkpack_ota.h"

static const char *TAG = "thinkpack_ota_apply";

/* One session at a time: the receiver assembles one image at a time. */
typedef struct {
    bool open;
    esp_ota_handle_t handle;
    const esp_partition_t *part;
    uint32_t total_size;
} flash_session_t;

static flash_session_t s_session;

static esp_err_t flash_write(void *ctx, uint32_t offset, const uint8_t *data, size_t len)
{
    flash_session_t *fs = (flash_session_t *)ctx;
    if (fs == NULL || !fs->open) {
        return ESP_ERR_INVALID_STATE;
    }
    if ((uint64_t)offset + len > fs->total_size) {
        return ESP_ERR_INVALID_SIZE;
    }
    /* The slot was erased by esp_ota_begin, so any order works. */
    return esp_ota_write_with_offset(fs->handle, data, len, offset);
}

static esp_err_t flash_read(void *ctx, uint32_t offset, uint8_t *data, size_t len)
{
    flash_session_t *fs = (flash_session_t *)ctx;
    if (fs == NULL || !fs->open) {
        return ESP_ERR_INVALID_STATE;
    }
    if ((uint64_t)offset + len > fs->total_size) {
        return ESP_ERR_INVALID_SIZE;
    }
    return esp_partition_read(fs->part, offset, data, len);
}

esp_err_t thinkpack_ota_flash_begin(uint32_t total_size, thinkpack_ota_sink_t *out_sink)
{
    if (out_sink == NULL || total_size == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_session.open) {
        return ESP_ERR_INVALID_STATE;
    }

    const esp_partition_t *next = esp_ota_get_next_update_partition(NULL);
    if (next == NULL) {
        ESP_LOGE(TAG, "No next OTA partition available");
        return ESP_ERR_NOT_FOUND;
    }
    if (total_size > next->size) {
        ESP_LOGE(TAG, "Image of %u bytes does not fit partition %s (%u bytes)",
                 (unsigned)total_size, next->label, (unsigned)next->size);
        return ESP_ERR_INVALID_SIZE;
    }

    ESP_LOGI(TAG, "Erasing %u bytes of partition %s", (unsigned)total_size, next->label);
    esp_ota_handle_t handle = 0;
    /* With a size (not OTA_SIZE_UNKNOWN / OTA_WITH_SEQUENTIAL_WRITES) this
     * erases the needed sectors up front, which esp_ota_write_with_offset
     * relies on. Blocks for seconds. */
    esp_err_t err = esp_ota_begin(next, total_size, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_begin: %s", esp_err_to_name(err));
        return err;
    }

    s_session.open = true;
    s_session.handle = handle;
    s_session.part = next;
    s_session.total_size = total_size;

    out_sink->write = flash_write;
    out_sink->read = flash_read;
    out_sink->ctx = &s_session;
    return ESP_OK;
}

esp_err_t thinkpack_ota_flash_commit(void)
{
    if (!s_session.open) {
        return ESP_ERR_INVALID_STATE;
    }

    const esp_partition_t *part = s_session.part;
    /* esp_ota_end releases the handle whether or not it succeeds. */
    esp_err_t err = esp_ota_end(s_session.handle);
    s_session.open = false;
    s_session.handle = 0;
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_end: %s", esp_err_to_name(err));
        return err;
    }

    err = esp_ota_set_boot_partition(part);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_set_boot_partition: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "OTA image committed to %s; rebooting...", part->label);
    esp_restart();
    /* Never reached. */
    return ESP_OK;
}

void thinkpack_ota_flash_abort(void)
{
    if (!s_session.open) {
        return;
    }
    esp_err_t err = esp_ota_abort(s_session.handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "esp_ota_abort: %s", esp_err_to_name(err));
    }
    s_session.open = false;
    s_session.handle = 0;
    s_session.part = NULL;
    s_session.total_size = 0;
}

#endif /* ESP_PLATFORM */
