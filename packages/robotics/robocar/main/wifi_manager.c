/**
 * @file wifi_manager.c
 * @brief The robot's WiFi link, on packages/components/wifi-sta.
 */

#include "wifi_manager.h"

#include "wifi_sta.h"

esp_err_t wifi_init(void)
{
    /* The DHCP name matches the mDNS one set in main.c. */
    return wifi_link_init("robocar");
}

esp_err_t wifi_connect(const char *ssid, const char *password)
{
    /* Does nothing once the radio is up. A start that failed at boot gets
     * another chance here, so Improv can still bring the robot online. */
    (void)wifi_init();
    return wifi_link_connect(ssid, password);
}

const char *wifi_target_ssid(void)
{
    return wifi_link_ssid();
}

esp_err_t wifi_scan_start(void)
{
    (void)wifi_init();
    return wifi_link_scan_start();
}

bool wifi_scan_done(void)
{
    return wifi_link_scan_done();
}

bool wifi_scan_next(char *ssid, int8_t *rssi)
{
    return wifi_link_scan_next(ssid, rssi);
}

bool wifi_connect_failed(void)
{
    return wifi_link_failed();
}

bool wifi_is_connected(void)
{
    return wifi_link_is_connected();
}
