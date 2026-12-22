/**
 * @file wifi_sta_retry.h
 * @brief Reconnect delays: a few quick attempts, then exponential backoff.
 */
#pragma once

#include <stdint.h>

/** Attempts made after a drop before a join counts as failed. */
#define WIFI_LINK_FAST_RETRIES 5
/** Retrying straight from the disconnect event spends every quick attempt in
 *  under a second, before a rebooting AP is back. */
#define WIFI_LINK_FAST_RETRY_MS 1000
#define WIFI_LINK_BACKOFF_START_MS 10000
#define WIFI_LINK_BACKOFF_MAX_MS 300000

typedef struct {
    uint32_t fast_used;
    uint32_t backoff_ms; /**< 0 until the quick attempts are spent */
} wifi_sta_retry_t;

/** Count one disconnect and return the delay before the next attempt. The
 *  quick attempts are spent once backoff_ms is non-zero. */
uint32_t wifi_sta_retry_next(wifi_sta_retry_t *r);
