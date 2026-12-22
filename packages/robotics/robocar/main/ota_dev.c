/**
 * @file ota_dev.c
 * @brief Dev OTA: download, trial and revert (see ota_dev.h, ADR-046).
 *
 * esp_https_ota() is not used: it refuses http:// unless
 * CONFIG_ESP_HTTPS_OTA_ALLOW_HTTP is set, which would open the release path to
 * http:// as well, and it cannot check a hash of the file.
 */

#include "ota_dev.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mbedtls/sha256.h"
#include "mqtt_logger.h"
#include "nvs.h"
#include "ota_manager.h"
#include "reactive_controller.h"

static const char *TAG = "ota_dev";

#define NVS_NAMESPACE "ota_dev"
#define NVS_KEY_ALLOW "allow"
#define NVS_KEY_IMAGE "image"

#define DOWNLOAD_CHUNK_BYTES 4096
/** esp_ota_write() of a chunk keeps this task busy without blocking; let IDLE
 *  run this often even when the network never makes it wait. */
#define DOWNLOAD_CHUNKS_PER_YIELD 8
#define TRIAL_POLL_MS 1000
/** Executor ticks (33 ms) for the hold to coast the wheels before a reboot. */
#define HOLD_SETTLE_MS 200

/** The last image `ota dev` selected. One blob, so it is never half written. */
typedef struct {
    uint8_t file_sha256[OTA_DEV_SHA256_LEN]; /**< names it to the workstation */
    uint8_t elf_sha256[32];                  /**< names it in esp_app_desc_t */
    /** The dev image that was running when this one was installed, else zeros:
     *  after a rollback the robot runs it again, and it is still a dev image. */
    uint8_t previous_elf_sha256[32];
    uint8_t pending; /**< outcome not yet reported */
} dev_image_t;

static bool s_allowed;
static bool s_have_image;
static dev_image_t s_image;
static bool s_running_dev;
static volatile bool s_on_trial;

static esp_err_t nvs_put(const char *key, const void *data, size_t len)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_blob(h, key, data, len);
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

static bool nvs_get(const char *key, void *data, size_t len)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    size_t got = len;
    const bool ok = nvs_get_blob(h, key, data, &got) == ESP_OK && got == len;
    nvs_close(h);
    return ok;
}

static esp_err_t save_image(const dev_image_t *image)
{
    const esp_err_t err = nvs_put(NVS_KEY_IMAGE, image, sizeof(*image));
    if (err == ESP_OK) {
        s_image = *image;
        s_have_image = true;
    } else {
        ESP_LOGE(TAG, "saving the dev image record failed (%s)", esp_err_to_name(err));
    }
    return err;
}

static void clear_pending(void)
{
    dev_image_t image = s_image;
    image.pending = 0;
    (void)save_image(&image);
}

void ota_dev_publish(const char *status, const uint8_t *sha256, const char *reason)
{
    char sha[OTA_DEV_SHA_TAG_LEN + 1] = "";
    if (sha256 != NULL) {
        ota_dev_sha_tag(sha256, sha);
    }
    /* Every string here is one of our own tokens or hex: safe in JSON as-is. */
    char payload[160];
    snprintf(payload, sizeof(payload), "{\"status\":\"%s\",\"sha\":\"%s\"%s%s%s}", status, sha,
             reason ? ",\"reason\":\"" : "", reason ? reason : "", reason ? "\"" : "");
    (void)mqtt_logger_publish(OTA_MQTT_STATUS_TOPIC, payload, 1, false);
}

/* -------------------------------------------------------------------------
 * After the reboot: the trial, or the report that the image rolled back
 * ------------------------------------------------------------------------- */

static void run_trial(void)
{
    const int64_t start_us = esp_timer_get_time();
    for (;;) {
        const uint32_t elapsed_ms = (uint32_t)((esp_timer_get_time() - start_us) / 1000);
        switch (ota_dev_trial_step(elapsed_ms, mqtt_logger_is_connected())) {
            case OTA_DEV_TRIAL_CONFIRM:
                if (ota_manager_confirm_valid() != ESP_OK) {
                    break; /* logged there; tried again until the deadline */
                }
                s_on_trial = false;
                clear_pending();
                ota_dev_publish("confirmed", s_image.file_sha256, NULL);
                return;
            case OTA_DEV_TRIAL_REVERT: {
                ESP_LOGE(TAG, "no MQTT within %u s — going back to the previous image",
                         (unsigned)(OTA_DEV_TRIAL_DEADLINE_MS / 1000u));
                /* The PCA9685 keeps its outputs through the reset. */
                reactive_controller_set_hold(true);
                vTaskDelay(pdMS_TO_TICKS(HOLD_SETTLE_MS));
                const esp_err_t err = esp_ota_mark_app_invalid_rollback_and_reboot();
                /* Returns only when there is nothing to go back to. */
                ESP_LOGE(TAG, "rollback not possible (%s) — staying on this image",
                         esp_err_to_name(err));
                reactive_controller_set_hold(false);
                return;
            }
            case OTA_DEV_TRIAL_WAIT:
                break;
        }
        vTaskDelay(pdMS_TO_TICKS(TRIAL_POLL_MS));
    }
}

static void trial_task(void *arg)
{
    (void)arg;
    if (s_on_trial) {
        run_trial();
    } else {
        while (!mqtt_logger_is_connected()) {
            vTaskDelay(pdMS_TO_TICKS(TRIAL_POLL_MS));
        }
        ota_dev_publish("rolled_back", s_image.file_sha256, NULL);
        clear_pending();
    }
    vTaskDelete(NULL);
}

/** The slot that last failed its trial holds the recorded dev image. */
static bool dev_image_rolled_back(void)
{
    const esp_partition_t *invalid = esp_ota_get_last_invalid_partition();
    esp_app_desc_t desc;
    return invalid != NULL && esp_ota_get_partition_description(invalid, &desc) == ESP_OK &&
           memcmp(desc.app_elf_sha256, s_image.elf_sha256, sizeof(s_image.elf_sha256)) == 0;
}

void ota_dev_init(void)
{
    uint8_t allow = 0;
    s_allowed = nvs_get(NVS_KEY_ALLOW, &allow, sizeof(allow)) && allow == 1;
    s_have_image = nvs_get(NVS_KEY_IMAGE, &s_image, sizeof(s_image));
    s_running_dev = ota_dev_is_dev_image(esp_app_get_description());

    esp_ota_img_states_t state = ESP_OTA_IMG_UNDEFINED;
    s_on_trial = s_running_dev &&
                 esp_ota_get_state_partition(esp_ota_get_running_partition(), &state) == ESP_OK &&
                 state == ESP_OTA_IMG_PENDING_VERIFY;

    if (s_running_dev) {
        ESP_LOGW(TAG, "dev image%s; automatic release checks are off (`ota check` still works)",
                 s_on_trial ? " on trial" : "");
    }
    if (!s_have_image || (!s_on_trial && !s_image.pending)) {
        return;
    }
    if (!s_on_trial && !dev_image_rolled_back()) {
        clear_pending(); /* confirmed, or replaced over USB: nothing to report */
        return;
    }
    if (xTaskCreatePinnedToCore(trial_task, "ota_dev", OTA_DEV_TASK_STACK_SIZE, NULL,
                                OTA_DEV_TASK_PRIORITY, NULL, OTA_DEV_TASK_CORE) != pdPASS) {
        ESP_LOGE(TAG, "trial task not created — a reset rolls this image back");
    }
}

bool ota_dev_allowed(void)
{
    return s_allowed;
}

esp_err_t ota_dev_set_allowed(bool allowed)
{
    const uint8_t v = allowed ? 1 : 0;
    const esp_err_t err = nvs_put(NVS_KEY_ALLOW, &v, sizeof(v));
    if (err == ESP_OK) {
        s_allowed = allowed;
    }
    return err;
}

bool ota_dev_running(void)
{
    return s_running_dev;
}

bool ota_dev_on_trial(void)
{
    return s_on_trial;
}

bool ota_dev_is_dev_image(const esp_app_desc_t *desc)
{
    _Static_assert(sizeof(desc->app_elf_sha256) == sizeof(s_image.elf_sha256),
                   "the record holds the whole ELF hash");
    const size_t n = sizeof(s_image.elf_sha256);
    return s_have_image && (memcmp(desc->app_elf_sha256, s_image.elf_sha256, n) == 0 ||
                            memcmp(desc->app_elf_sha256, s_image.previous_elf_sha256, n) == 0);
}

/* -------------------------------------------------------------------------
 * The install
 * ------------------------------------------------------------------------- */

/** Stream the body into @p ota, hashing it. NULL on success. */
static const char *write_body(esp_http_client_handle_t http, int64_t length, esp_ota_handle_t ota,
                              uint8_t digest[OTA_DEV_SHA256_LEN])
{
    char *chunk = malloc(DOWNLOAD_CHUNK_BYTES);
    if (chunk == NULL) {
        return "no_memory";
    }
    mbedtls_sha256_context sha;
    mbedtls_sha256_init(&sha);
    const char *fail = mbedtls_sha256_starts(&sha, 0) == 0 ? NULL : "hash";
    int64_t total = 0;
    for (unsigned n = 1; fail == NULL && total < length; n++) {
        const int got = esp_http_client_read(http, chunk, DOWNLOAD_CHUNK_BYTES);
        if (got <= 0) {
            fail = "download_cut";
        } else if (mbedtls_sha256_update(&sha, (const unsigned char *)chunk, (size_t)got) != 0) {
            fail = "hash";
        } else {
            const esp_err_t err = esp_ota_write(ota, chunk, (size_t)got);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "esp_ota_write: %s", esp_err_to_name(err));
                /* The first chunk's magic byte is checked here. */
                fail = err == ESP_ERR_OTA_VALIDATE_FAILED ? "not_an_app_image" : "flash_write";
            }
            total += got;
        }
        if (n % DOWNLOAD_CHUNKS_PER_YIELD == 0) {
            vTaskDelay(1);
        }
    }
    if (fail == NULL && mbedtls_sha256_finish(&sha, digest) != 0) {
        fail = "hash";
    }
    mbedtls_sha256_free(&sha);
    free(chunk);
    return fail;
}

/** Record the image, then make its slot bootable. In that order: a reset in
 *  between boots the old image, whose next boot clears the record. */
static const char *select_image(const esp_partition_t *slot, const uint8_t *file_sha256)
{
    esp_app_desc_t desc;
    if (esp_ota_get_partition_description(slot, &desc) != ESP_OK) {
        return "not_an_app_image";
    }
    dev_image_t image = {.pending = 1};
    memcpy(image.file_sha256, file_sha256, sizeof(image.file_sha256));
    memcpy(image.elf_sha256, desc.app_elf_sha256, sizeof(image.elf_sha256));
    if (s_running_dev) {
        memcpy(image.previous_elf_sha256, esp_app_get_description()->app_elf_sha256,
               sizeof(image.previous_elf_sha256));
    }
    if (save_image(&image) != ESP_OK) {
        return "nvs";
    }
    const esp_err_t err = esp_ota_set_boot_partition(slot);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_set_boot_partition: %s", esp_err_to_name(err));
        clear_pending();
        return "boot_select";
    }
    return NULL;
}

/** Everything between an open connection and a bootable slot. */
static const char *install_from(esp_http_client_handle_t http, const uint8_t *want_sha256)
{
    const int64_t length = esp_http_client_fetch_headers(http);
    const int status = esp_http_client_get_status_code(http);
    if (status != 200) {
        ESP_LOGE(TAG, "HTTP %d", status);
        return "http_status";
    }
    const esp_partition_t *slot = esp_ota_get_next_update_partition(NULL);
    if (slot == NULL || length <= 0 || length > (int64_t)slot->size) {
        ESP_LOGE(TAG, "image of %lld bytes does not fit the slot", (long long)length);
        return "size";
    }

    esp_ota_handle_t ota;
    esp_err_t err = esp_ota_begin(slot, OTA_WITH_SEQUENTIAL_WRITES, &ota);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_begin: %s", esp_err_to_name(err));
        /* The bootloader's rollback target may not be overwritten yet. */
        return err == ESP_ERR_OTA_ROLLBACK_INVALID_STATE ? "running_image_unconfirmed"
                                                         : "flash_begin";
    }
    uint8_t digest[OTA_DEV_SHA256_LEN];
    const char *fail = write_body(http, length, ota, digest);
    if (fail == NULL && memcmp(digest, want_sha256, sizeof(digest)) != 0) {
        fail = "sha_mismatch";
    }
    if (fail != NULL) {
        (void)esp_ota_abort(ota);
        return fail;
    }
    err = esp_ota_end(ota);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_end: %s", esp_err_to_name(err));
        return "image_invalid";
    }
    return select_image(slot, digest);
}

const char *ota_dev_install(const ota_dev_request_t *req)
{
    const esp_http_client_config_t cfg = {
        .url = req->url,
        .timeout_ms = OTA_DEV_HTTP_TIMEOUT_MS,
    };
    esp_http_client_handle_t http = esp_http_client_init(&cfg);
    if (http == NULL) {
        return "http_init";
    }
    ESP_LOGW(TAG, "installing a dev image from %s", req->url);
    const char *fail;
    const esp_err_t err = esp_http_client_open(http, 0);
    if (err == ESP_OK) {
        fail = install_from(http, req->sha256);
    } else {
        ESP_LOGE(TAG, "connect: %s", esp_err_to_name(err));
        fail = "connect";
    }
    (void)esp_http_client_cleanup(http);
    return fail;
}
