/**
 * @file wifi_join.c
 * @brief Scan for the known WiFi networks and join the best one (wifi_join.h).
 */

#include "wifi_join.h"

#include <stdatomic.h>
#include <stdint.h>

#include "credentials_loader.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "wifi_manager.h"
#include "wifi_networks_core.h"

static const char *TAG = "wifi_join";

static wifi_networks_t s_networks;
static wifi_join_t s_join;
static atomic_bool s_reload;

bool wifi_join_start(void)
{
    credentials_wifi_networks(&s_networks);
    wifi_join_reset(&s_join, s_networks.count);
    ESP_LOGI(TAG, "%u known network(s)", (unsigned)s_networks.count);
    return s_networks.count > 0;
}

void wifi_join_adopt_link(void)
{
    credentials_wifi_networks(&s_networks);
    wifi_join_note_up(&s_join, s_networks.count);
}

void wifi_join_request_reload(void)
{
    atomic_store(&s_reload, true);
}

/** Best RSSI per known network; several access points may share an SSID. */
static void read_scan(int8_t *rssi)
{
    char ssid[WIFI_NETWORK_SSID_SIZE];
    int8_t level;
    while (wifi_scan_next(ssid, &level)) {
        const int i = wifi_networks_find(&s_networks, ssid);
        if (i >= 0 && level > rssi[i]) {
            rssi[i] = level;
        }
    }
    for (size_t i = 0; i < s_networks.count; i++) {
        if (rssi[i] == WIFI_RSSI_UNSEEN) {
            ESP_LOGI(TAG, "'%s': not seen", s_networks.net[i].ssid);
        } else {
            ESP_LOGI(TAG, "'%s': %d dBm", s_networks.net[i].ssid, rssi[i]);
        }
    }
}

void wifi_join_poll(void)
{
    if (atomic_exchange(&s_reload, false)) {
        /* A link that is up stays up; the new list counts from the next search. */
        if (wifi_is_connected()) {
            wifi_join_adopt_link();
        } else {
            (void)wifi_join_start();
        }
    }

    int8_t rssi[WIFI_NETWORKS_MAX];
    for (size_t i = 0; i < WIFI_NETWORKS_MAX; i++) {
        rssi[i] = WIFI_RSSI_UNSEEN;
    }
    wifi_join_input_t in = {
        .link_up = wifi_is_connected(),
        .connect_failed = wifi_connect_failed(),
        .rssi = rssi,
    };
    if (s_join.state == WIFI_JOIN_SCANNING && wifi_scan_done()) {
        read_scan(rssi);
        in.scan_done = true;
    }

    switch (wifi_join_step(&s_join, &in, (uint32_t)(esp_timer_get_time() / 1000))) {
        case WIFI_JOIN_DO_NOTHING:
            break;
        case WIFI_JOIN_DO_SCAN:
            /* A scan that cannot start times out in the core, which then goes
             * through the list without one. */
            (void)wifi_scan_start();
            break;
        case WIFI_JOIN_DO_CONNECT: {
            const wifi_network_t *n = &s_networks.net[wifi_join_target(&s_join)];
            (void)wifi_connect(n->ssid, n->password);
            break;
        }
    }
}
