/**
 * @file wifi_sta.c
 * @brief Shared WiFi station setup. See wifi_sta.h and README.md.
 */
#include "wifi_sta.h"

#include <inttypes.h>
#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "wifi_sta_retry.h"

static const char *TAG = "wifi_sta";

#define LINK_UP_BIT BIT0
#define LINK_FAILED_BIT BIT1

static EventGroupHandle_t s_bits;
static esp_timer_handle_t s_timer;
static esp_netif_t *s_netif;
static bool s_wifi_handler;
static bool s_ip_handler;
static bool s_started;
static volatile bool s_joining; /**< a network has been given to join */
static wifi_sta_retry_t s_retry;

/** The reasons a person can act on; the rest log as a number. */
static const char *reason_name(uint8_t reason)
{
    switch (reason) {
        case WIFI_REASON_NO_AP_FOUND:
            return "AP not found";
        case WIFI_REASON_NO_AP_FOUND_W_COMPATIBLE_SECURITY:
        case WIFI_REASON_NO_AP_FOUND_IN_AUTHMODE_THRESHOLD:
            return "AP found, security mode not accepted";
        case WIFI_REASON_AUTH_FAIL:
            return "Auth failed";
        case WIFI_REASON_ASSOC_FAIL:
            return "Assoc failed";
        case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT:
        case WIFI_REASON_HANDSHAKE_TIMEOUT:
            return "Handshake timeout";
        case WIFI_REASON_BEACON_TIMEOUT:
            return "Beacon timeout";
        default:
            return "Other";
    }
}

static void schedule_attempt(uint32_t delay_ms)
{
    esp_timer_stop(s_timer); /* no-op unless armed */
    esp_err_t err = esp_timer_start_once(s_timer, (uint64_t)delay_ms * 1000);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Could not arm the reconnect timer (%s)", esp_err_to_name(err));
    }
}

static void attempt(void)
{
    esp_err_t err = esp_wifi_connect();
    if (err != ESP_OK) {
        /* Refused, usually because the driver is still leaving or joining a
         * network. No event need follow, so ask again. */
        ESP_LOGW(TAG, "esp_wifi_connect refused (%s)", esp_err_to_name(err));
        schedule_attempt(WIFI_LINK_FAST_RETRY_MS);
    }
}

static void timer_cb(void *arg)
{
    (void)arg;
    attempt();
}

static void on_disconnected(uint8_t reason)
{
    xEventGroupClearBits(s_bits, LINK_UP_BIT);
    ESP_LOGW(TAG, "WiFi disconnected. Reason: %d (%s)", reason, reason_name(reason));
    if (!s_joining) {
        return;
    }
    uint32_t delay_ms = wifi_sta_retry_next(&s_retry);
    if (s_retry.backoff_ms != 0) {
        xEventGroupSetBits(s_bits, LINK_FAILED_BIT);
    }
    ESP_LOGI(TAG, "Next attempt in %" PRIu32 " ms", delay_ms);
    schedule_attempt(delay_ms);
}

static void event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        on_disconnected(((const wifi_event_sta_disconnected_t *)data)->reason);
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *ev = (const ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&ev->ip_info.ip));
        esp_timer_stop(s_timer);
        s_retry = (wifi_sta_retry_t){0};
        xEventGroupClearBits(s_bits, LINK_FAILED_BIT);
        xEventGroupSetBits(s_bits, LINK_UP_BIT);
    }
}

static esp_err_t start_radio(const char *hostname)
{
    if (s_bits == NULL && (s_bits = xEventGroupCreate()) == NULL) {
        return ESP_ERR_NO_MEM;
    }
    esp_err_t err;
    if (s_timer == NULL) {
        const esp_timer_create_args_t args = {.callback = timer_cb, .name = "wifi_sta"};
        if ((err = esp_timer_create(&args, &s_timer)) != ESP_OK) {
            return err;
        }
    }
    if ((err = esp_netif_init()) != ESP_OK) {
        return err;
    }
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) { /* INVALID_STATE: it exists */
        return err;
    }
    if (s_netif == NULL && (s_netif = esp_netif_create_default_wifi_sta()) == NULL) {
        return ESP_FAIL;
    }
    if (hostname != NULL && (err = esp_netif_set_hostname(s_netif, hostname)) != ESP_OK) {
        ESP_LOGW(TAG, "Hostname not set (%s)", esp_err_to_name(err));
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    if ((err = esp_wifi_init(&cfg)) != ESP_OK) {
        return err;
    }
    /* Finland: channels 1-13. The default stops at 11 and hides APs on 12-13. */
    const wifi_country_t country = {
        .cc = "FI", .schan = 1, .nchan = 13, .policy = WIFI_COUNTRY_POLICY_AUTO};
    if ((err = esp_wifi_set_country(&country)) != ESP_OK) {
        ESP_LOGW(TAG, "Country not set (%s)", esp_err_to_name(err));
    }
    if ((err = esp_wifi_set_ps(WIFI_PS_NONE)) != ESP_OK) {
        ESP_LOGW(TAG, "Power save not disabled (%s)", esp_err_to_name(err));
    }

    if (!s_wifi_handler) {
        err = esp_event_handler_instance_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED,
                                                  event_handler, NULL, NULL);
        if (err != ESP_OK) {
            return err;
        }
        s_wifi_handler = true;
    }
    if (!s_ip_handler) {
        err = esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, event_handler,
                                                  NULL, NULL);
        if (err != ESP_OK) {
            return err;
        }
        s_ip_handler = true;
    }
    if ((err = esp_wifi_set_mode(WIFI_MODE_STA)) != ESP_OK) {
        return err;
    }
    return esp_wifi_start();
}

esp_err_t wifi_link_init(const char *hostname)
{
    if (s_started) {
        return ESP_OK;
    }
    esp_err_t err = start_radio(hostname);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "WiFi init failed (%s)", esp_err_to_name(err));
        return err;
    }
    s_started = true;
    return ESP_OK;
}

esp_err_t wifi_link_connect(const char *ssid, const char *password)
{
    if (!s_started) {
        return ESP_ERR_INVALID_STATE;
    }
    if (password == NULL) {
        password = "";
    }

    wifi_config_t cfg = {
        .sta =
            {
                /* Accepts WPA and WPA2 mixed-mode APs. */
                .threshold.authmode = password[0] == '\0' ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA_WPA2_PSK,
                /* Capable but not required: APs that advertise PMF otherwise
                 * time out the 4-way handshake. */
                .pmf_cfg = {.capable = true, .required = false},
                .scan_method = WIFI_FAST_SCAN,
                .sort_method = WIFI_CONNECT_AP_BY_SIGNAL,
            },
    };
    const size_t ssid_len = ssid == NULL ? 0 : strlen(ssid);
    const size_t password_len = strlen(password);
    if (ssid_len == 0 || ssid_len > sizeof(cfg.sta.ssid) ||
        password_len > sizeof(cfg.sta.password)) {
        ESP_LOGE(TAG, "No SSID, or an SSID or password that is too long");
        xEventGroupSetBits(s_bits, LINK_FAILED_BIT);
        return ESP_ERR_INVALID_ARG;
    }
    /* Both fields may be full, with no terminating NUL. */
    memcpy(cfg.sta.ssid, ssid, ssid_len);
    memcpy(cfg.sta.password, password, password_len);

    esp_timer_stop(s_timer);
    if (s_joining) {
        /* The driver refuses a new config while it is associating. */
        s_joining = false;
        esp_wifi_disconnect();
    }
    s_retry = (wifi_sta_retry_t){0};
    xEventGroupClearBits(s_bits, LINK_UP_BIT | LINK_FAILED_BIT);

    esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Could not configure '%s' (%s)", ssid, esp_err_to_name(err));
        xEventGroupSetBits(s_bits, LINK_FAILED_BIT);
        return err;
    }
    ESP_LOGI(TAG, "Connecting to '%s'", ssid);
    s_joining = true;
    attempt();
    return ESP_OK;
}

bool wifi_link_is_connected(void)
{
    return s_bits != NULL && (xEventGroupGetBits(s_bits) & LINK_UP_BIT) != 0;
}

esp_err_t wifi_link_wait_connected(uint32_t timeout_ms)
{
    if (!s_started) {
        return ESP_ERR_INVALID_STATE;
    }
    const TickType_t ticks =
        timeout_ms == WIFI_LINK_WAIT_FOREVER ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    const EventBits_t bits =
        xEventGroupWaitBits(s_bits, LINK_UP_BIT | LINK_FAILED_BIT, pdFALSE, pdFALSE, ticks);
    if (bits & LINK_UP_BIT) {
        return ESP_OK;
    }
    return (bits & LINK_FAILED_BIT) ? ESP_FAIL : ESP_ERR_TIMEOUT;
}
