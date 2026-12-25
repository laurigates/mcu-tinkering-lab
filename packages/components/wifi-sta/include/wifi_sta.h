/**
 * @file wifi_sta.h
 * @brief Shared WiFi station setup: driver init, joining, reconnecting.
 *
 * Holds the settings every STA project here uses (see README.md) and the
 * reconnect policy. Credentials and the hostname are passed in; NVS must be
 * initialised first. The functions are named wifi_link_*, because ESP-IDF's
 * closed WiFi library already defines wifi_sta_disconnect and others.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

/** Pass to wifi_link_wait_connected() to wait without a time limit. */
#define WIFI_LINK_WAIT_FOREVER UINT32_MAX

/** Buffer for an SSID: 32 bytes and the terminator. */
#define WIFI_LINK_SSID_SIZE 33

/**
 * @brief Set up the network stack and start the radio in STA mode.
 *
 * Joins nothing yet, so ESP-NOW can pick its channel before
 * wifi_link_connect(). A second call after success does nothing.
 *
 * @param hostname Name sent with DHCP requests, or NULL for the ESP-IDF default.
 * @return ESP_OK, or the first error; nothing aborts.
 */
esp_err_t wifi_link_init(const char *hostname);

/**
 * @brief Start joining a network and return at once.
 *
 * Replaces any join or association in progress. After WIFI_LINK_FAST_RETRIES
 * quick attempts it keeps retrying in the background with a growing delay, so
 * a router outage heals without a power cycle.
 *
 * @param ssid     1 to 32 bytes.
 * @param password Up to 64 bytes; NULL or "" joins an open network.
 * @return ESP_ERR_INVALID_STATE before wifi_link_init(), ESP_ERR_INVALID_ARG
 *         for a bad length, otherwise the driver's result.
 */
esp_err_t wifi_link_connect(const char *ssid, const char *password);

/** @brief True while the station is associated and has an IP address. */
bool wifi_link_is_connected(void);

/**
 * @brief True once the quick attempts of the last wifi_link_connect() are
 *        spent, or when it could not start.
 *
 * For a caller that polls rather than waits. Retrying goes on in the
 * background. Cleared by the next wifi_link_connect() or wifi_link_scan_start()
 * and by the link coming up.
 */
bool wifi_link_failed(void);

/** @brief SSID of the last wifi_link_connect(), "" before the first. */
const char *wifi_link_ssid(void);

/**
 * @brief Block until the link is up or the quick attempts are spent.
 *
 * @return ESP_OK when connected, ESP_FAIL when the quick attempts are spent or
 *         the join could not start (retrying may go on in the background),
 *         ESP_ERR_TIMEOUT when @p timeout_ms passed first.
 */
esp_err_t wifi_link_wait_connected(uint32_t timeout_ms);

/**
 * @brief Leave any network and scan all channels, without waiting.
 *
 * For a caller that picks between networks. Reconnecting stops until the next
 * wifi_link_connect(). Poll wifi_link_scan_done(), then read the results with
 * wifi_link_scan_next(). A wifi_link_connect() before the scan is done stops it.
 *
 * @return ESP_ERR_INVALID_STATE before wifi_link_init(), otherwise the
 *         driver's result.
 */
esp_err_t wifi_link_scan_start(void);

/** @brief True once the scan from wifi_link_scan_start() has finished. */
bool wifi_link_scan_done(void);

/**
 * @brief Take one access point off the results.
 *
 * Read until it returns false: that also frees the driver's list.
 */
bool wifi_link_scan_next(char ssid[WIFI_LINK_SSID_SIZE], int8_t *rssi);
