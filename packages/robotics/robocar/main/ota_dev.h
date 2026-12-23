/**
 * @file ota_dev.h
 * @brief Dev OTA: install a build pushed from the LAN and put it on trial
 *        (ADR-046, issue #956).
 *
 * `ota dev <url> <sha256>` replaces the running build whatever its version.
 * It runs only while the robot allows it (`mqtt ota on`, serial only, kept in
 * NVS, off by default). The image is hashed while it is written to the idle
 * slot, and the slot is made bootable only when the hash matches.
 *
 * A dev image then boots on trial: it is confirmed once it has run for
 * OTA_DEV_TRIAL_STABLE_MS with MQTT connected, and reverts by itself at
 * OTA_DEV_TRIAL_DEADLINE_MS. A reset before that also reverts, through the
 * bootloader's rollback. ota_manager.c runs the install on its own task.
 */

#ifndef OTA_DEV_H
#define OTA_DEV_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_app_desc.h"
#include "esp_err.h"
#include "ota_dev_core.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Read the stored state and, on a trial boot, start the trial task.
 *
 * Call from app_main right after NVS init: a dev image that never reaches
 * WiFi has to revert too, so this does not wait for the link.
 */
void ota_dev_init(void);

/** Whether `ota dev` is allowed on this robot. */
bool ota_dev_allowed(void);

/** Allow or refuse `ota dev`, in NVS and at once. */
esp_err_t ota_dev_set_allowed(bool allowed);

/** The running image was installed by `ota dev`. */
bool ota_dev_running(void);

/** The running image is a dev image that is not confirmed yet. */
bool ota_dev_on_trial(void);

/** @p desc describes the image `ota dev` last installed, or the dev image that
 *  one replaced. */
bool ota_dev_is_dev_image(const esp_app_desc_t *desc);

/**
 * @brief Download, verify and select the image. Blocks for the download.
 *
 * The caller stops the wheels first and reboots after success.
 *
 * @return NULL on success, else a stable token for the status message.
 */
const char *ota_dev_install(const ota_dev_request_t *req);

/**
 * @brief Publish {"status":...,"sha":...[,"reason":...]} on
 *        OTA_MQTT_STATUS_TOPIC. @p sha256 and @p reason may be NULL.
 */
void ota_dev_publish(const char *status, const uint8_t *sha256, const char *reason);

#ifdef __cplusplus
}
#endif

#endif  // OTA_DEV_H
