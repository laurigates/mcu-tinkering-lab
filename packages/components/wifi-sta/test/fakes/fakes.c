#include <stddef.h>

#include "fakes.h"

const esp_event_base_t WIFI_EVENT = "WIFI_EVENT";
const esp_event_base_t IP_EVENT = "IP_EVENT";

struct esp_netif_obj {
    int unused;
};
struct fake_timer {
    esp_timer_create_args_t args;
};

fake_wifi_t fake;
static struct {
    esp_event_base_t base;
    int32_t id;
    esp_event_handler_t fn;
} s_handlers[4];
static int s_handler_count;
static struct fake_timer s_timer;
static EventBits_t s_bits;
static esp_netif_t s_netif;

void fake_post(esp_event_base_t base, int32_t id, void *data)
{
    for (int i = 0; i < s_handler_count; i++) {
        if (s_handlers[i].base == base &&
            (s_handlers[i].id == id || s_handlers[i].id == ESP_EVENT_ANY_ID)) {
            s_handlers[i].fn(NULL, base, id, data);
        }
    }
}

void fake_fire_timer(void)
{
    fake.timer_us = 0;
    s_timer.args.callback(s_timer.args.arg);
}

esp_err_t esp_event_loop_create_default(void)
{
    return fake.loop_err;
}

esp_err_t esp_event_handler_instance_register(esp_event_base_t base, int32_t id,
                                              esp_event_handler_t handler, void *arg,
                                              esp_event_handler_instance_t *instance)
{
    (void)arg;
    (void)instance;
    s_handlers[s_handler_count].base = base;
    s_handlers[s_handler_count].id = id;
    s_handlers[s_handler_count++].fn = handler;
    return ESP_OK;
}

esp_err_t esp_netif_init(void)
{
    return ESP_OK;
}

esp_err_t esp_netif_set_hostname(esp_netif_t *netif, const char *hostname)
{
    (void)netif;
    fake.hostname = hostname;
    return ESP_OK;
}

esp_err_t esp_netif_get_dns_info(esp_netif_t *netif, esp_netif_dns_type_t type,
                                 esp_netif_dns_info_t *dns)
{
    (void)netif;
    (void)type;
    *dns = (esp_netif_dns_info_t){0};
    return ESP_OK;
}

esp_netif_t *esp_netif_create_default_wifi_sta(void)
{
    return &s_netif;
}

esp_err_t esp_wifi_init(const wifi_init_config_t *cfg)
{
    (void)cfg;
    fake.inits++;
    return ESP_OK;
}

esp_err_t esp_wifi_set_country(const wifi_country_t *country)
{
    fake.country = *country;
    return ESP_OK;
}

esp_err_t esp_wifi_set_ps(wifi_ps_type_t type)
{
    fake.ps = type;
    return ESP_OK;
}

esp_err_t esp_wifi_set_mode(wifi_mode_t mode)
{
    (void)mode;
    return ESP_OK;
}

// cppcheck-suppress constParameterPointer // ESP-IDF's signature
esp_err_t esp_wifi_set_config(wifi_interface_t ifx, wifi_config_t *cfg)
{
    (void)ifx;
    fake.config = *cfg;
    return fake.config_err;
}

esp_err_t esp_wifi_start(void)
{
    fake.starts++;
    return fake.start_err;
}

esp_err_t esp_wifi_connect(void)
{
    fake.connects++;
    return fake.connect_err;
}

esp_err_t esp_wifi_disconnect(void)
{
    fake.disconnects++;
    return ESP_OK;
}

esp_err_t esp_wifi_scan_start(const wifi_scan_config_t *config, bool block)
{
    (void)config;
    (void)block;
    fake.scans++;
    return fake.scan_err;
}

esp_err_t esp_wifi_scan_stop(void)
{
    fake.scan_stops++;
    return ESP_OK;
}

esp_err_t esp_wifi_scan_get_ap_record(wifi_ap_record_t *record)
{
    if (fake.ap_count == 0) {
        return ESP_FAIL;
    }
    fake.ap_count--;
    *record = *fake.aps++;
    return ESP_OK;
}

esp_err_t esp_wifi_clear_ap_list(void)
{
    fake.ap_clears++;
    return ESP_OK;
}

int64_t esp_timer_get_time(void)
{
    return fake.now_us;
}

esp_err_t esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *out)
{
    s_timer.args = *args;
    *out = &s_timer;
    return ESP_OK;
}

esp_err_t esp_timer_start_once(esp_timer_handle_t timer, uint64_t us)
{
    (void)timer;
    if (fake.timer_us != 0) {
        return ESP_ERR_INVALID_STATE; /* as esp_timer does when already armed */
    }
    fake.timer_us = us;
    return ESP_OK;
}

esp_err_t esp_timer_stop(esp_timer_handle_t timer)
{
    (void)timer;
    fake.timer_us = 0;
    return ESP_OK;
}

EventGroupHandle_t xEventGroupCreate(void)
{
    s_bits = 0;
    return &s_bits;
}

EventBits_t xEventGroupSetBits(EventGroupHandle_t g, EventBits_t bits)
{
    return *g |= bits;
}

EventBits_t xEventGroupClearBits(EventGroupHandle_t g, EventBits_t bits)
{
    EventBits_t old = *g;
    *g &= ~bits;
    return old;
}

EventBits_t xEventGroupGetBits(EventGroupHandle_t g)
{
    return *g;
}

EventBits_t xEventGroupWaitBits(EventGroupHandle_t g, EventBits_t bits, int clear, int all,
                                TickType_t ticks)
{
    (void)bits;
    (void)clear;
    (void)all;
    fake.waited = ticks;
    return *g;
}
