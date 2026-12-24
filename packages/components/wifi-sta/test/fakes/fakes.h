/**
 * @file fakes.h
 * @brief What the faked ESP-IDF calls recorded, and how the suite drives them.
 *
 * The other headers here declare the parts of ESP-IDF v5.5 that wifi_sta.c
 * uses. fakes.c records the calls; the suite posts events and fires the timer
 * by hand.
 */
#pragma once

#include "esp_event.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"

typedef struct {
    int inits;
    int starts;
    int connects;
    int disconnects;
    wifi_country_t country;
    wifi_ps_type_t ps;
    wifi_config_t config;
    const char *hostname;
    uint64_t timer_us;   /**< 0 while the timer is not armed */
    TickType_t waited;   /**< ticks passed to the last xEventGroupWaitBits */
    esp_err_t loop_err;  /**< returned by esp_event_loop_create_default */
    esp_err_t start_err; /**< returned by esp_wifi_start */
    esp_err_t config_err;
    esp_err_t connect_err;
    int64_t now_us; /**< returned by esp_timer_get_time */
    int scans;
    int scan_stops;
    esp_err_t scan_err;
    const wifi_ap_record_t *aps; /**< what the scan finds, and how many are left */
    int ap_count;
    int ap_clears;
} fake_wifi_t;
extern fake_wifi_t fake;
void fake_post(esp_event_base_t base, int32_t id, void *data);
void fake_fire_timer(void);
