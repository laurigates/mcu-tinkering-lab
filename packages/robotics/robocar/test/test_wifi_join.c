/**
 * @file test_wifi_join.c
 * @brief The robot's whole WiFi path on a host: wifi_join.c, its core and
 *        wifi_manager.c over packages/components/wifi-sta, unmodified, with
 *        that component's faked ESP-IDF calls below them.
 *
 * The core's own suite pins every decision. This one pins that they reach the
 * driver, and that the driver's events come back as the right inputs (#848,
 * #1081). It keeps static state, so the tests run in order.
 */

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "credentials_loader.h"
#include "fakes.h"
#include "wifi_join.h"
#include "wifi_manager.h"

static wifi_networks_t s_stored;

void credentials_wifi_networks(wifi_networks_t *out)
{
    *out = s_stored;
}

static void store(const char *const *ssids, size_t count)
{
    memset(&s_stored, 0, sizeof(s_stored));
    for (size_t i = 0; i < count; i++) {
        char password[16];
        snprintf(password, sizeof(password), "pass-%s", ssids[i]);
        assert(wifi_networks_append(&s_stored, ssids[i], password));
    }
}

static void drop(uint8_t reason)
{
    wifi_event_sta_disconnected_t ev = {.reason = reason};
    fake_post(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, &ev);
}

static void come_up(void)
{
    ip_event_got_ip_t ev = {0};
    fake_post(WIFI_EVENT, WIFI_EVENT_STA_CONNECTED, NULL);
    fake_post(IP_EVENT, IP_EVENT_STA_GOT_IP, &ev);
}

/** Every quick attempt fails: the first, then one per timer. */
static void fail_all_attempts(void)
{
    for (int i = 0; i < 6; i++) {
        assert(!wifi_connect_failed());
        drop(WIFI_REASON_NO_AP_FOUND);
        fake_fire_timer();
    }
    assert(wifi_connect_failed());
}

static void expect_joining(const char *ssid)
{
    char password[16];
    snprintf(password, sizeof(password), "pass-%s", ssid);
    assert(strcmp((const char *)fake.config.sta.ssid, ssid) == 0);
    assert(strcmp((const char *)fake.config.sta.password, password) == 0);
    assert(strcmp(wifi_target_ssid(), ssid) == 0);
}

static void test_boot_with_one_network_joins_it_without_a_scan(void)
{
    store((const char *const[]){"home"}, 1);
    assert(wifi_join_start());
    assert(wifi_init() == ESP_OK);
    wifi_join_poll();
    fake_post(WIFI_EVENT, WIFI_EVENT_STA_START, NULL);
    assert(fake.scans == 0);
    assert(fake.connects == 1);
    expect_joining("home");
    assert(!wifi_is_connected());
    come_up();
    assert(wifi_is_connected());
    wifi_join_poll();
    assert(fake.connects == 1);
}

static void test_one_network_is_retried_for_ever_without_a_scan(void)
{
    fail_all_attempts();
    assert(!wifi_is_connected());
    wifi_join_poll();
    int connects = fake.connects;
    drop(WIFI_REASON_NO_AP_FOUND);
    assert(fake.timer_us == 20000u * 1000u);
    fake_fire_timer();
    assert(fake.connects == connects + 1);
    assert(fake.scans == 0);
    come_up();
    wifi_join_poll();
}

static void test_a_second_network_starts_a_search_only_once_the_link_is_lost(void)
{
    store((const char *const[]){"home", "cabin", "phone"}, 3);
    wifi_join_request_reload();
    wifi_join_poll();
    assert(wifi_is_connected() && fake.scans == 0);

    drop(WIFI_REASON_BEACON_TIMEOUT); /* a blip: stay with this network */
    wifi_join_poll();
    assert(fake.scans == 0);
    fake_fire_timer();
    come_up();
    wifi_join_poll();

    fail_all_attempts();
    wifi_join_poll();
    assert(fake.scans == 1);
}

static void test_networks_in_range_are_tried_strongest_first(void)
{
    static const wifi_ap_record_t aps[] = {
        {.ssid = "neighbour", .rssi = -30},
        {.ssid = "home", .rssi = -80},
        {.ssid = "cabin", .rssi = -75},
        {.ssid = "home", .rssi = -60},
    };
    int connects = fake.connects;
    wifi_join_poll();
    drop(WIFI_REASON_ASSOC_LEAVE); /* the network the scan left */
    fake_fire_timer();
    assert(fake.connects == connects); /* nothing joins during a scan */

    fake.aps = aps;
    fake.ap_count = 4;
    fake_post(WIFI_EVENT, WIFI_EVENT_SCAN_DONE, NULL);
    wifi_join_poll();
    assert(fake.ap_count == 0 && fake.ap_clears == 1);
    expect_joining("home");
    assert(fake.connects == connects + 1);

    fail_all_attempts();
    wifi_join_poll();
    expect_joining("cabin");
    assert(!wifi_connect_failed());
    fail_all_attempts();
    wifi_join_poll();
    expect_joining("phone"); /* not seen: it may be hidden */
    come_up();
    wifi_join_poll();
    assert(wifi_is_connected());
}

static void test_a_scan_that_never_ends_is_stopped_and_the_list_tried(void)
{
    fail_all_attempts();
    int scans = fake.scans;
    wifi_join_poll();
    assert(fake.scans == scans + 1);
    fake.now_us += (int64_t)WIFI_JOIN_SCAN_TIMEOUT_MS * 1000;
    wifi_join_poll();
    assert(fake.scan_stops == 1);
    expect_joining("home");
}

static void test_when_nothing_joins_it_waits_and_scans_again(void)
{
    fail_all_attempts();
    wifi_join_poll();
    fail_all_attempts();
    wifi_join_poll();
    expect_joining("phone");
    fail_all_attempts();
    int scans = fake.scans;
    wifi_join_poll();
    wifi_join_poll();
    assert(fake.scans == scans);
    fake.now_us += (int64_t)WIFI_JOIN_WAIT_MIN_MS * 1000;
    wifi_join_poll();
    assert(fake.scans == scans + 1);
}

/** Improv joins by itself (main.c), also in the middle of a search. */
static void test_improv_takes_over_the_radio(void)
{
    char ssid[WIFI_NETWORK_SSID_SIZE];
    char password[WIFI_NETWORK_PASSWORD_SIZE];
    memset(ssid, 'n', sizeof(ssid) - 1);
    ssid[sizeof(ssid) - 1] = '\0';
    memset(password, 'f', sizeof(password) - 1);
    password[sizeof(password) - 1] = '\0';
    assert(wifi_connect(ssid, password) == ESP_OK);
    assert(memcmp(fake.config.sta.ssid, ssid, 32) == 0);
    assert(memcmp(fake.config.sta.password, password, 64) == 0);
    assert(strcmp(wifi_target_ssid(), ssid) == 0);
    assert(!wifi_connect_failed());
    come_up();
    wifi_join_adopt_link();
    int connects = fake.connects;
    wifi_join_poll();
    assert(wifi_is_connected() && fake.connects == connects);

    assert(wifi_connect("cafe", "") == ESP_OK);
    assert(fake.config.sta.threshold.authmode == WIFI_AUTH_OPEN);
    fake.config_err = ESP_FAIL; /* reported as a failed attempt, not a hang */
    assert(wifi_connect("cafe", "") != ESP_OK);
    assert(wifi_connect_failed());
    fake.config_err = ESP_OK;
}

int main(void)
{
    test_boot_with_one_network_joins_it_without_a_scan();
    test_one_network_is_retried_for_ever_without_a_scan();
    test_a_second_network_starts_a_search_only_once_the_link_is_lost();
    test_networks_in_range_are_tried_strongest_first();
    test_a_scan_that_never_ends_is_stopped_and_the_list_tried();
    test_when_nothing_joins_it_waits_and_scans_again();
    test_improv_takes_over_the_radio();
    printf("wifi_join: all tests passed\n");
    return 0;
}
