/**
 * @file wifi_manager.h
 * @brief The robot's WiFi link.
 *
 * Thin calls into packages/components/wifi-sta, which holds the driver setup
 * and the reconnecting, so the rest of the firmware does not depend on that
 * component. Which network to join is wifi_join.h's decision. Nothing here
 * waits for the radio (issue #846), and a driver error is logged and returned,
 * never fatal.
 */

#ifndef WIFI_MANAGER_H
#define WIFI_MANAGER_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

/** Start the radio without joining a network. */
esp_err_t wifi_init(void);

/**
 * @brief Start joining a network, replacing any attempt or link there is.
 *
 * wifi_is_connected() reports the link; wifi_connect_failed() says when the
 * quick attempts are spent, or when this call returned an error. Reconnecting
 * goes on in the background with a growing delay.
 */
esp_err_t wifi_connect(const char *ssid, const char *password);

/** SSID of the last wifi_connect(), "" before the first. */
const char *wifi_target_ssid(void);

/**
 * @brief Leave any network and scan all channels.
 *
 * Reconnecting stops until the next wifi_connect(). Poll wifi_scan_done(),
 * then read the results with wifi_scan_next().
 */
esp_err_t wifi_scan_start(void);

/** True once the scan started by wifi_scan_start() has finished. */
bool wifi_scan_done(void);

/** Take one access point off the results; false when none is left, which also
 *  frees the driver's list. @p ssid holds 33 bytes. */
bool wifi_scan_next(char *ssid, int8_t *rssi);

/** True once the current wifi_connect() has spent its quick attempts or could
 *  not start. Cleared by the next wifi_connect() and by a link-up. */
bool wifi_connect_failed(void);

/** True while associated and holding an IP address. */
bool wifi_is_connected(void);

#endif  // WIFI_MANAGER_H
