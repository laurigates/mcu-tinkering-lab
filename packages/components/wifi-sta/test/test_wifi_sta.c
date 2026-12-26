/**
 * @file test_wifi_sta.c
 * @brief Host suite for wifi-sta: the retry delays, and wifi_sta.c against
 *        faked ESP-IDF calls (fakes/). Nothing here touches a radio.
 *
 * wifi_sta.c keeps static state, so the tests run in order: the first ones
 * need a driver that has not been initialised.
 */
#include <string.h>

#include "fakes.h"
#include "unity_compat.h"
#include "wifi_sta.h"
#include "wifi_sta_retry.h"

static void drop(uint8_t reason)
{
    wifi_event_sta_disconnected_t ev = {.reason = reason};
    fake_post(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, &ev);
}

static void got_ip(void)
{
    ip_event_got_ip_t ev = {0};
    fake_post(IP_EVENT, IP_EVENT_STA_GOT_IP, &ev);
}

static void test_retry_five_quick_then_doubles_to_the_cap(void)
{
    wifi_sta_retry_t r = {0};
    for (int i = 0; i < WIFI_LINK_FAST_RETRIES; i++) {
        TEST_ASSERT_EQUAL_UINT32(1000, wifi_sta_retry_next(&r));
        TEST_ASSERT_EQUAL_UINT32(0, r.backoff_ms);
    }
    static const uint32_t expected[] = {10000, 20000, 40000, 80000, 160000, 300000, 300000};
    for (size_t i = 0; i < sizeof(expected) / sizeof(expected[0]); i++) {
        TEST_ASSERT_EQUAL_UINT32(expected[i], wifi_sta_retry_next(&r));
    }
}

static void test_calls_before_init_are_refused(void)
{
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_STATE, wifi_link_connect("net", "secret123"));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_STATE, wifi_link_wait_connected(10));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_STATE, wifi_link_scan_start());
    /* No event group yet, and still a caller that polls has to learn of it. */
    TEST_ASSERT_TRUE(wifi_link_failed());
    TEST_ASSERT_FALSE(wifi_link_scan_done());
    TEST_ASSERT_EQUAL_STRING("", wifi_link_ssid());
    TEST_ASSERT_FALSE(wifi_link_is_connected());
}

static void test_failed_init_reports_the_error_and_can_be_retried(void)
{
    fake.start_err = ESP_FAIL;
    TEST_ASSERT_EQUAL_INT(ESP_FAIL, wifi_link_init(NULL));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_STATE, wifi_link_connect("net", "secret123"));
    TEST_ASSERT_TRUE(wifi_link_failed()); /* a caller that polls must not wait for it */
    fake.start_err = ESP_OK;
}

static void test_init_starts_the_radio_without_joining(void)
{
    /* The application, or the failed init above, already made the loop. */
    fake.loop_err = ESP_ERR_INVALID_STATE;
    TEST_ASSERT_EQUAL_INT(ESP_OK, wifi_link_init("my-box"));
    TEST_ASSERT_EQUAL_STRING("my-box", fake.hostname);
    TEST_ASSERT_EQUAL_STRING("FI", fake.country.cc);
    TEST_ASSERT_EQUAL_INT(13, fake.country.nchan);
    TEST_ASSERT_EQUAL_INT(WIFI_PS_NONE, fake.ps);
    fake_post(WIFI_EVENT, WIFI_EVENT_STA_START, NULL);
    TEST_ASSERT_EQUAL_INT(0, fake.connects);

    /* The join refused before this is still owed an answer, until a new request. */
    TEST_ASSERT_EQUAL_INT(ESP_FAIL, wifi_link_wait_connected(WIFI_LINK_WAIT_FOREVER));
    fake.scan_err = ESP_FAIL;
    TEST_ASSERT_EQUAL_INT(ESP_FAIL, wifi_link_scan_start());
    fake.scan_err = ESP_OK;
    TEST_ASSERT_FALSE(wifi_link_failed());

    int starts = fake.starts;
    TEST_ASSERT_EQUAL_INT(ESP_OK, wifi_link_init("my-box"));
    TEST_ASSERT_EQUAL_INT(starts, fake.starts);
}

static void test_drop_before_any_join_does_not_retry(void)
{
    drop(WIFI_REASON_NO_AP_FOUND);
    TEST_ASSERT_TRUE(fake.timer_us == 0);
}

static void test_bad_credentials_lengths_fail_the_wait(void)
{
    char long_ssid[34];
    char long_pass[66];
    memset(long_ssid, 's', sizeof(long_ssid) - 1);
    long_ssid[33] = '\0';
    memset(long_pass, 'p', sizeof(long_pass) - 1);
    long_pass[65] = '\0';

    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, wifi_link_connect(NULL, "x"));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, wifi_link_connect("", ""));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, wifi_link_connect(long_ssid, "secret123"));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, wifi_link_connect("net", long_pass));
    /* A caller waiting without a limit must not hang on a build with no SSID. */
    TEST_ASSERT_EQUAL_INT(ESP_FAIL, wifi_link_wait_connected(WIFI_LINK_WAIT_FOREVER));
    TEST_ASSERT_EQUAL_INT(0, fake.connects);
}

static void test_connect_uses_the_shared_settings(void)
{
    TEST_ASSERT_EQUAL_INT(ESP_OK, wifi_link_connect("net", "secret123"));
    TEST_ASSERT_EQUAL_INT(1, fake.connects);
    TEST_ASSERT_EQUAL_STRING("net", (const char *)fake.config.sta.ssid);
    TEST_ASSERT_EQUAL_STRING("secret123", (const char *)fake.config.sta.password);
    TEST_ASSERT_EQUAL_INT(WIFI_AUTH_WPA_WPA2_PSK, fake.config.sta.threshold.authmode);
    TEST_ASSERT_TRUE(fake.config.sta.pmf_cfg.capable);
    TEST_ASSERT_FALSE(fake.config.sta.pmf_cfg.required);
    TEST_ASSERT_EQUAL_INT(WIFI_FAST_SCAN, fake.config.sta.scan_method);
    TEST_ASSERT_EQUAL_INT(ESP_ERR_TIMEOUT, wifi_link_wait_connected(50));
    TEST_ASSERT_EQUAL_UINT32(50, fake.waited);
    (void)wifi_link_wait_connected(WIFI_LINK_WAIT_FOREVER);
    TEST_ASSERT_TRUE(fake.waited == portMAX_DELAY);
}

static void test_full_length_credentials_are_not_cut(void)
{
    char ssid[33];
    char pass[65];
    memset(ssid, 'a', 32);
    ssid[32] = '\0';
    memset(pass, 'f', 64);
    pass[64] = '\0';
    TEST_ASSERT_EQUAL_INT(ESP_OK, wifi_link_connect(ssid, pass));
    TEST_ASSERT_EQUAL_INT(0, memcmp(fake.config.sta.ssid, ssid, 32));
    TEST_ASSERT_EQUAL_STRING(ssid, wifi_link_ssid());
    TEST_ASSERT_EQUAL_INT(0, memcmp(fake.config.sta.password, pass, 64));
}

static void test_empty_password_accepts_an_open_network(void)
{
    TEST_ASSERT_EQUAL_INT(ESP_OK, wifi_link_connect("cafe", NULL));
    TEST_ASSERT_EQUAL_INT(WIFI_AUTH_OPEN, fake.config.sta.threshold.authmode);
}

static void test_link_up_then_drop_reconnects_and_reports_down(void)
{
    TEST_ASSERT_EQUAL_INT(ESP_OK, wifi_link_connect("net", "secret123"));
    got_ip();
    TEST_ASSERT_TRUE(wifi_link_is_connected());
    TEST_ASSERT_EQUAL_INT(ESP_OK, wifi_link_wait_connected(0));

    int before = fake.connects;
    drop(WIFI_REASON_BEACON_TIMEOUT);
    TEST_ASSERT_FALSE(wifi_link_is_connected());
    TEST_ASSERT_TRUE(fake.timer_us == 1000u * 1000u);
    TEST_ASSERT_EQUAL_INT(before, fake.connects); /* not from the event task */
    fake_fire_timer();
    TEST_ASSERT_EQUAL_INT(before + 1, fake.connects);
}

static void test_spent_retries_fail_the_wait_but_keep_trying(void)
{
    TEST_ASSERT_EQUAL_INT(ESP_OK, wifi_link_connect("net", "secret123"));
    for (int i = 0; i < WIFI_LINK_FAST_RETRIES; i++) {
        drop(WIFI_REASON_NO_AP_FOUND);
        TEST_ASSERT_EQUAL_INT(ESP_ERR_TIMEOUT, wifi_link_wait_connected(0));
        TEST_ASSERT_FALSE(wifi_link_failed());
    }
    drop(WIFI_REASON_NO_AP_FOUND);
    TEST_ASSERT_EQUAL_INT(ESP_FAIL, wifi_link_wait_connected(0));
    TEST_ASSERT_TRUE(wifi_link_failed());
    TEST_ASSERT_TRUE(fake.timer_us == 10000u * 1000u);

    /* The AP comes back: the failure is forgotten and the budget is fresh. */
    got_ip();
    TEST_ASSERT_TRUE(fake.timer_us == 0);
    TEST_ASSERT_FALSE(wifi_link_failed());
    TEST_ASSERT_EQUAL_INT(ESP_OK, wifi_link_wait_connected(0));
    drop(WIFI_REASON_BEACON_TIMEOUT);
    TEST_ASSERT_TRUE(fake.timer_us == 1000u * 1000u);
    TEST_ASSERT_EQUAL_INT(ESP_ERR_TIMEOUT, wifi_link_wait_connected(0));
}

static void test_new_network_replaces_the_current_one(void)
{
    got_ip();
    int before = fake.disconnects;
    TEST_ASSERT_EQUAL_INT(ESP_OK, wifi_link_connect("other", "secret456"));
    TEST_ASSERT_EQUAL_INT(before + 1, fake.disconnects);
    TEST_ASSERT_FALSE(wifi_link_is_connected());
    TEST_ASSERT_EQUAL_STRING("other", (const char *)fake.config.sta.ssid);
}

static void test_switching_networks_leaves_the_new_association_alone(void)
{
    got_ip();
    TEST_ASSERT_EQUAL_INT(ESP_OK, wifi_link_connect("other", "secret456"));
    int connects = fake.connects;
    /* Leaving the old network arms a retry. When it fires, the new one is
     * associated and waiting for an address, and must be left alone. */
    drop(WIFI_REASON_ASSOC_LEAVE);
    fake_post(WIFI_EVENT, WIFI_EVENT_STA_CONNECTED, NULL);
    TEST_ASSERT_TRUE(fake.timer_us == 0);
    fake_fire_timer(); /* already on its way when the event stopped it */
    TEST_ASSERT_EQUAL_INT(connects, fake.connects);

    drop(WIFI_REASON_BEACON_TIMEOUT);
    fake_fire_timer();
    TEST_ASSERT_EQUAL_INT(connects + 1, fake.connects);
}

static void scan_done(void)
{
    fake_post(WIFI_EVENT, WIFI_EVENT_SCAN_DONE, NULL);
}

static void test_scan_suspends_reconnecting_and_lists_what_it_found(void)
{
    static const wifi_ap_record_t aps[] = {
        {.ssid = "home", .rssi = -40},
        {.ssid = "abcdefghijklmnopqrstuvwxyz012345", .rssi = -70},
    };
    TEST_ASSERT_EQUAL_INT(ESP_OK, wifi_link_connect("net", "secret123"));
    got_ip();
    int scans = fake.scans;
    int connects = fake.connects;
    TEST_ASSERT_EQUAL_INT(ESP_OK, wifi_link_scan_start());
    TEST_ASSERT_EQUAL_INT(scans + 1, fake.scans);
    TEST_ASSERT_FALSE(wifi_link_is_connected());
    TEST_ASSERT_FALSE(wifi_link_scan_done());

    /* The driver refuses to scan while it joins, so nothing may join. */
    drop(WIFI_REASON_ASSOC_LEAVE);
    TEST_ASSERT_TRUE(fake.timer_us == 0);
    fake_fire_timer();
    TEST_ASSERT_EQUAL_INT(connects, fake.connects);
    TEST_ASSERT_EQUAL_INT(scans + 1, fake.scans);

    scan_done();
    TEST_ASSERT_TRUE(wifi_link_scan_done());
    fake.aps = aps;
    fake.ap_count = 2;
    char ssid[WIFI_LINK_SSID_SIZE];
    int8_t rssi = 0;
    TEST_ASSERT_TRUE(wifi_link_scan_next(ssid, &rssi));
    TEST_ASSERT_EQUAL_STRING("home", ssid);
    TEST_ASSERT_EQUAL_INT(-40, rssi);
    TEST_ASSERT_TRUE(wifi_link_scan_next(ssid, &rssi));
    TEST_ASSERT_EQUAL_STRING("abcdefghijklmnopqrstuvwxyz012345", ssid);
    int clears = fake.ap_clears;
    TEST_ASSERT_FALSE(wifi_link_scan_next(ssid, &rssi));
    TEST_ASSERT_EQUAL_INT(clears + 1, fake.ap_clears);
}

static void test_scan_waits_until_the_old_network_is_left(void)
{
    TEST_ASSERT_EQUAL_INT(ESP_OK, wifi_link_connect("net", "secret123"));
    fake.scan_err = ESP_ERR_WIFI_STATE;
    TEST_ASSERT_EQUAL_INT(ESP_OK, wifi_link_scan_start());
    int scans = fake.scans;
    scan_done(); /* not ours: none is running */
    TEST_ASSERT_FALSE(wifi_link_scan_done());

    fake.scan_err = ESP_OK;
    drop(WIFI_REASON_ASSOC_LEAVE);
    TEST_ASSERT_EQUAL_INT(scans + 1, fake.scans);
    scan_done();
    TEST_ASSERT_TRUE(wifi_link_scan_done());

    fake.scan_err = ESP_FAIL;
    TEST_ASSERT_EQUAL_INT(ESP_FAIL, wifi_link_scan_start());
    fake.scan_err = ESP_OK;
}

static void test_connect_stops_a_scan_that_has_not_finished(void)
{
    TEST_ASSERT_EQUAL_INT(ESP_OK, wifi_link_scan_start());
    int stops = fake.scan_stops;
    TEST_ASSERT_EQUAL_INT(ESP_OK, wifi_link_connect("net", "secret123"));
    TEST_ASSERT_EQUAL_INT(stops + 1, fake.scan_stops);
    scan_done(); /* the stopped scan still reports */
    TEST_ASSERT_FALSE(wifi_link_scan_done());

    TEST_ASSERT_EQUAL_INT(ESP_OK, wifi_link_connect("net", "secret123"));
    TEST_ASSERT_EQUAL_INT(stops + 1, fake.scan_stops);
}

static void test_a_second_scan_request_keeps_the_one_that_runs(void)
{
    TEST_ASSERT_EQUAL_INT(ESP_OK, wifi_link_scan_start());
    fake.scan_err = ESP_ERR_WIFI_STATE; /* what the driver may say to a second one */
    TEST_ASSERT_EQUAL_INT(ESP_OK, wifi_link_scan_start());
    fake.scan_err = ESP_OK;
    scan_done();
    TEST_ASSERT_TRUE(wifi_link_scan_done());
}

static void test_an_address_that_arrives_after_leaving_is_ignored(void)
{
    TEST_ASSERT_EQUAL_INT(ESP_OK, wifi_link_connect("net", "secret123"));
    TEST_ASSERT_EQUAL_INT(ESP_OK, wifi_link_scan_start());
    got_ip(); /* was queued when the scan started */
    TEST_ASSERT_FALSE(wifi_link_is_connected());
}

static void test_driver_refusals(void)
{
    fake.config_err = ESP_FAIL;
    TEST_ASSERT_EQUAL_INT(ESP_FAIL, wifi_link_connect("net", "secret123"));
    TEST_ASSERT_EQUAL_INT(ESP_FAIL, wifi_link_wait_connected(0));
    fake.config_err = ESP_OK;

    /* A refused connect has no disconnect event to retry from. */
    fake.connect_err = ESP_FAIL;
    TEST_ASSERT_EQUAL_INT(ESP_OK, wifi_link_connect("net", "secret123"));
    TEST_ASSERT_TRUE(fake.timer_us == 1000u * 1000u);
    fake_fire_timer();
    TEST_ASSERT_TRUE(fake.timer_us == 1000u * 1000u);
    fake.connect_err = ESP_OK;
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_retry_five_quick_then_doubles_to_the_cap);
    RUN_TEST(test_calls_before_init_are_refused);
    RUN_TEST(test_failed_init_reports_the_error_and_can_be_retried);
    RUN_TEST(test_init_starts_the_radio_without_joining);
    RUN_TEST(test_drop_before_any_join_does_not_retry);
    RUN_TEST(test_bad_credentials_lengths_fail_the_wait);
    RUN_TEST(test_connect_uses_the_shared_settings);
    RUN_TEST(test_full_length_credentials_are_not_cut);
    RUN_TEST(test_empty_password_accepts_an_open_network);
    RUN_TEST(test_link_up_then_drop_reconnects_and_reports_down);
    RUN_TEST(test_spent_retries_fail_the_wait_but_keep_trying);
    RUN_TEST(test_new_network_replaces_the_current_one);
    RUN_TEST(test_switching_networks_leaves_the_new_association_alone);
    RUN_TEST(test_scan_suspends_reconnecting_and_lists_what_it_found);
    RUN_TEST(test_scan_waits_until_the_old_network_is_left);
    RUN_TEST(test_connect_stops_a_scan_that_has_not_finished);
    RUN_TEST(test_a_second_scan_request_keeps_the_one_that_runs);
    RUN_TEST(test_an_address_that_arrives_after_leaving_is_ignored);
    RUN_TEST(test_driver_refusals);
    return UNITY_END();
}
