/**
 * @file wifi_sta_retry.c
 * @brief Reconnect delays for wifi-sta. No ESP-IDF calls, so it runs on a host.
 */
#include "wifi_sta_retry.h"

uint32_t wifi_sta_retry_next(wifi_sta_retry_t *r)
{
    if (r->fast_used < WIFI_LINK_FAST_RETRIES) {
        r->fast_used++;
        return WIFI_LINK_FAST_RETRY_MS;
    }
    if (r->backoff_ms == 0) {
        r->backoff_ms = WIFI_LINK_BACKOFF_START_MS;
    } else if (r->backoff_ms > WIFI_LINK_BACKOFF_MAX_MS / 2) {
        r->backoff_ms = WIFI_LINK_BACKOFF_MAX_MS;
    } else {
        r->backoff_ms *= 2;
    }
    return r->backoff_ms;
}
