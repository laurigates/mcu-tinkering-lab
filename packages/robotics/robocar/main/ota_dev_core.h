/**
 * @file ota_dev_core.h
 * @brief Dev OTA decisions (ADR-046, issue #956): the command line and the
 *        trial that a pushed image has to pass.
 *
 * Pure C, no ESP-IDF or FreeRTOS dependency (.claude/rules/testing.md's
 * shared-core pattern). ota_dev.c downloads, writes flash and reboots.
 */

#ifndef OTA_DEV_CORE_H
#define OTA_DEV_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OTA_DEV_SHA256_LEN 32

/** The console and MQTT line limit (127 characters) less `ota dev `, a space
 *  and the 64 hash digits leaves 54 for the URL. */
#define OTA_DEV_URL_MAX 54

/** Leading hash digits that name an image in logs and status messages. */
#define OTA_DEV_SHA_TAG_LEN 16

typedef struct {
    char url[OTA_DEV_URL_MAX + 1];
    uint8_t sha256[OTA_DEV_SHA256_LEN]; /**< of the whole .bin file */
} ota_dev_request_t;

typedef enum {
    OTA_DEV_PARSE_OK = 0,
    OTA_DEV_PARSE_USAGE,   /**< not exactly a URL and a hash */
    OTA_DEV_PARSE_BAD_URL, /**< not http://<host>..., or longer than OTA_DEV_URL_MAX */
    OTA_DEV_PARSE_BAD_SHA, /**< not exactly 64 hex digits */
} ota_dev_parse_t;

/**
 * Parse `ota dev <url> <sha256>`. @p out is written only on OTA_DEV_PARSE_OK.
 * Only http:// is taken: the hash, which arrives over the authenticated MQTT
 * session, is what vouches for the image, not the transport.
 */
ota_dev_parse_t ota_dev_parse(const char *line, ota_dev_request_t *out);

/** Stable token for the status message and the console. */
const char *ota_dev_parse_reason(ota_dev_parse_t result);

/** The first OTA_DEV_SHA_TAG_LEN hex digits of @p sha256, NUL-terminated. */
void ota_dev_sha_tag(const uint8_t sha256[OTA_DEV_SHA256_LEN], char out[OTA_DEV_SHA_TAG_LEN + 1]);

typedef enum {
    OTA_DEV_TRIAL_WAIT = 0,
    OTA_DEV_TRIAL_CONFIRM, /**< keep the image */
    OTA_DEV_TRIAL_REVERT,  /**< go back to the previous image and reboot */
} ota_dev_trial_t;

/** A dev image is confirmed no earlier than this after its boot. */
#define OTA_DEV_TRIAL_STABLE_MS 60000u
/** Not confirmed by now: the image cannot be reached, so it reverts. Room for
 *  a router that is slow to answer and a few WiFi backoff steps. */
#define OTA_DEV_TRIAL_DEADLINE_MS 300000u

/**
 * One step of a freshly booted dev image's trial. It has to run for
 * OTA_DEV_TRIAL_STABLE_MS and be connected to MQTT, since an image that cannot
 * reach the broker cannot be replaced over the air.
 *
 * @param elapsed_ms time since the trial started, by uint32 subtraction.
 */
ota_dev_trial_t ota_dev_trial_step(uint32_t elapsed_ms, bool mqtt_connected);

#ifdef __cplusplus
}
#endif

#endif  // OTA_DEV_CORE_H
