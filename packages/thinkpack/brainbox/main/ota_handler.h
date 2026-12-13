/**
 * @file ota_handler.h
 * @brief Brainbox OTA sender — downloads a follower box's app image from a
 *        GitHub Release and broadcasts it over the ESP-NOW mesh.
 *
 * A push is started by the console line `OTA-PUSH <box> <version>` on
 * UART0 (`just ota-push <box> <version>`), or by @ref ota_handler_push.
 * The image `thinkpack-<box>.bin` is fetched from the release tagged
 * `thinkpack-<box>-v<version>` into PSRAM, then sent as the carousel
 * described in thinkpack_ota.h: MSG_OTA_MANIFEST and every MSG_OTA_CHUNK,
 * repeated THINKPACK_OTA_DEFAULT_PASSES times, then one MSG_OTA_COMPLETE.
 */

#ifndef OTA_HANDLER_H
#define OTA_HANDLER_H

#include "esp_err.h"
#include "thinkpack_ota.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief One-shot init. Call after the mesh is started.
 */
esp_err_t ota_handler_init(void);

/**
 * @brief Start the low-priority task that reads UART0 lines and runs
 *        `OTA-PUSH <box> <version>` commands. Call after Improv
 *        provisioning has returned (it reads UART0 too).
 */
esp_err_t ota_handler_start_console(void);

/**
 * @brief Download the release image for @p cmd and broadcast it to the
 *        boxes of type @p cmd->box_type.
 *
 * Blocks for the download and every carousel pass (minutes for a large
 * image). Needs WiFi connected and about 8 KB of stack for TLS.
 *
 * @return ESP_OK when the broadcast finished; ESP_ERR_INVALID_STATE when
 *         another push is running or WiFi is down; ESP_ERR_INVALID_SIZE
 *         for a missing, oversize or truncated download; ESP_ERR_NO_MEM;
 *         ESP_ERR_INVALID_RESPONSE for a non-200 reply or a file that is
 *         not an ESP app image; or the esp_http_client error.
 */
esp_err_t ota_handler_push(const thinkpack_ota_push_cmd_t *cmd);

#ifdef __cplusplus
}
#endif

#endif /* OTA_HANDLER_H */
