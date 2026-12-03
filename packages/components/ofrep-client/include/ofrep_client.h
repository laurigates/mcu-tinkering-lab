/**
 * @file ofrep_client.h
 * @brief Thin OpenFeature Remote Evaluation Protocol (OFREP) client for ESP-IDF.
 *
 * Bulk-evaluates every flag with `POST <base>/ofrep/v1/evaluate/flags` at
 * start and then on a poll interval, from one small task. Any OFREP server
 * works; flagd serves it on port 8016. The last good response is kept in NVS,
 * so a boot with the server unreachable reads the flags it had last time.
 *
 * Lookup order for every getter: the server's latest evaluation, else the NVS
 * cache from an earlier boot (same server and context only), else the
 * caller's default. Pass the Kconfig value as the default and a build with no
 * server behaves exactly like one without flags.
 *
 * Conditional requests: the response ETag is sent back as If-None-Match and a
 * 304 keeps the current set. 429 honours Retry-After (seconds or a date).
 * Other failures back off from 5 s, doubling, up to the poll interval.
 *
 * Not for safety. A flag can be stale, missing or wrong, so a code path whose
 * failure hurts someone (a brake, a cliff or obstacle reflex) never reads one.
 *
 * Thread-safe: the getters take a mutex and copy out; call them from any task.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "ofrep_core.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Called once from ofrep_client_start() after the cache loads (or does not),
 *  then from the client task each time the evaluated set changes. Keep it
 *  short: read the flags you care about and hand them on. */
typedef void (*ofrep_change_cb_t)(void *ctx);

typedef struct {
    /** Server origin, e.g. "http://flagd.lan:8016". No trailing path. */
    const char *base_url;
    /** Evaluation context `targetingKey` (e.g. a device id); may be NULL. */
    const char *targeting_key;
    /** More static context, each sent as a string; copied at start. */
    const ofrep_attr_t *attrs;
    size_t attr_count;
    /** Optional `X-API-Key` header. */
    const char *api_key;
    /** Optional `Authorization: Bearer` token. */
    const char *bearer_token;
    /** 0: CONFIG_OFREP_POLL_INTERVAL_S. */
    uint32_t poll_interval_ms;
    /** 0: CONFIG_OFREP_TIMEOUT_MS. */
    uint32_t timeout_ms;
    ofrep_change_cb_t on_change;
    void *cb_ctx;
} ofrep_client_config_t;

typedef enum {
    OFREP_SOURCE_DEFAULTS = 0, /**< Nothing evaluated yet: getters return defaults. */
    OFREP_SOURCE_CACHE,        /**< The NVS copy from an earlier boot. */
    OFREP_SOURCE_SERVER,       /**< Fetched (or confirmed by a 304) this boot. */
} ofrep_source_t;

typedef struct {
    bool running;
    ofrep_source_t source;
    int last_status;         /**< HTTP status of the last fetch; -1 transport error, 0 none yet. */
    int64_t last_attempt_ms; /**< esp_timer ms of the last fetch, 0 none. */
    int64_t last_success_ms; /**< esp_timer ms of the last 200/304, 0 none. */
    uint32_t next_fetch_in_ms;
    uint32_t failures; /**< In a row. */
    size_t flag_count;
    size_t skipped; /**< Entries of the last evaluation left out (see ofrep_set_t). */
    char etag[OFREP_ETAG_MAX];
} ofrep_client_status_t;

/**
 * @brief Load the NVS cache, call on_change once, and start the poll task.
 *
 * Needs nvs_flash_init() first. Does not wait for the network: the first
 * fetch fails and backs off until the link is up, or call
 * ofrep_client_refresh() on link-up. Call once per boot.
 *
 * @return ESP_ERR_INVALID_ARG without a base_url, ESP_ERR_INVALID_STATE when
 *         already started, ESP_ERR_NO_MEM, else ESP_OK.
 */
esp_err_t ofrep_client_start(const ofrep_client_config_t *cfg);

/** Fetch now: wakes the task and clears the failure backoff, but still waits
 *  out a server's Retry-After. No-op before start. */
void ofrep_client_refresh(void);

bool ofrep_client_get_bool(const char *key, bool def);
int64_t ofrep_client_get_int(const char *key, int64_t def);
double ofrep_client_get_float(const char *key, double def);
/** Copies the value (or @p def) into @p out. @return true when the flag was found. */
bool ofrep_client_get_string(const char *key, const char *def, char *out, size_t out_len);

/** Copy the @p i-th evaluated flag into @p out. @return false past the end. */
bool ofrep_client_flag_at(size_t i, ofrep_flag_t *out);

void ofrep_client_get_status(ofrep_client_status_t *out);

/** "defaults", "cache" or "server". */
const char *ofrep_client_source_name(ofrep_source_t source);

#ifdef __cplusplus
}
#endif
