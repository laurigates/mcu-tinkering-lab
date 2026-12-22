/**
 * @file test_wifi_networks_core.c
 * @brief Host tests for the known WiFi networks and the choice between them.
 *
 * The cases a bench is slow to stage: a full list, a network that is in range
 * but refuses the password, a hidden SSID, a router outage of hours, and the
 * uint32 millisecond wrap.
 */

#include <stdio.h>
#include <string.h>

#include "wifi_networks_core.h"

static int g_failures;

#define ASSERT(cond)                                                 \
    do {                                                             \
        if (!(cond)) {                                               \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            g_failures++;                                            \
        }                                                            \
    } while (0)

static bool ssid_at(const wifi_networks_t *l, size_t i, const char *ssid)
{
    return i < l->count && strcmp(l->net[i].ssid, ssid) == 0;
}

/* ---- the list ------------------------------------------------------------ */

static void test_the_newest_network_comes_first(void)
{
    wifi_networks_t l = {0};
    ASSERT(wifi_networks_remember(&l, "home", "a"));
    ASSERT(wifi_networks_remember(&l, "work", "b"));
    ASSERT(l.count == 2 && ssid_at(&l, 0, "work") && ssid_at(&l, 1, "home"));
}

static void test_a_known_network_moves_up_with_its_new_password(void)
{
    wifi_networks_t l = {0};
    wifi_networks_remember(&l, "home", "old");
    wifi_networks_remember(&l, "work", "b");
    ASSERT(wifi_networks_remember(&l, "home", "new"));
    ASSERT(l.count == 2 && ssid_at(&l, 0, "home") && ssid_at(&l, 1, "work"));
    ASSERT(strcmp(l.net[0].password, "new") == 0);
}

static void test_a_full_list_drops_the_oldest(void)
{
    wifi_networks_t l = {0};
    char ssid[] = "n0";
    for (int i = 0; i <= WIFI_NETWORKS_MAX; i++) {
        ssid[1] = (char)('0' + i);
        ASSERT(wifi_networks_remember(&l, ssid, "p"));
    }
    ASSERT(l.count == WIFI_NETWORKS_MAX);
    ASSERT(wifi_networks_find(&l, "n0") == -1);
    ASSERT(ssid_at(&l, WIFI_NETWORKS_MAX - 1, "n1"));
    ASSERT(!wifi_networks_append(&l, "extra", "p"));
    /* Refreshing one of a full list drops nobody. */
    ASSERT(wifi_networks_remember(&l, "n1", "p2"));
    ASSERT(l.count == WIFI_NETWORKS_MAX && wifi_networks_find(&l, "n2") >= 0);
}

static void test_unusable_values_are_refused(void)
{
    wifi_networks_t l = {0};
    char ssid[WIFI_NETWORK_SSID_SIZE + 1];
    char pass[WIFI_NETWORK_PASSWORD_SIZE + 1];
    memset(ssid, 's', sizeof(ssid));
    memset(pass, 'p', sizeof(pass));
    ssid[WIFI_NETWORK_SSID_SIZE] = '\0';
    pass[WIFI_NETWORK_PASSWORD_SIZE] = '\0';
    ASSERT(!wifi_networks_remember(&l, "", "p"));
    ASSERT(!wifi_networks_remember(&l, NULL, "p"));
    ASSERT(!wifi_networks_remember(&l, "home", NULL));
    ASSERT(!wifi_networks_remember(&l, ssid, "p"));
    ASSERT(!wifi_networks_remember(&l, "home", pass));
    ASSERT(l.count == 0);
    /* The longest that fit, and an open network. */
    ssid[WIFI_NETWORK_SSID_SIZE - 1] = '\0';
    pass[WIFI_NETWORK_PASSWORD_SIZE - 1] = '\0';
    ASSERT(wifi_networks_remember(&l, ssid, pass));
    ASSERT(wifi_networks_remember(&l, "open", ""));
    ASSERT(l.count == 2);
}

static void test_forget(void)
{
    wifi_networks_t l = {0};
    wifi_networks_append(&l, "a", "1");
    wifi_networks_append(&l, "b", "2");
    wifi_networks_append(&l, "c", "3");
    ASSERT(wifi_networks_forget(&l, "b"));
    ASSERT(l.count == 2 && ssid_at(&l, 0, "a") && ssid_at(&l, 1, "c"));
    ASSERT(!wifi_networks_forget(&l, "b"));
    ASSERT(wifi_networks_forget(&l, "c") && wifi_networks_forget(&l, "a") && l.count == 0);
}

/* ---- the stored string --------------------------------------------------- */

static void test_encode_round_trip_at_the_widest(void)
{
    wifi_networks_t l = {0};
    for (int i = 0; i < WIFI_NETWORKS_MAX; i++) {
        char ssid[WIFI_NETWORK_SSID_SIZE] = {0};
        char pass[WIFI_NETWORK_PASSWORD_SIZE] = {0};
        memset(ssid, 'a' + i, sizeof(ssid) - 1);
        memset(pass, '0' + i, sizeof(pass) - 1); /* digits, like the lengths */
        ASSERT(wifi_networks_append(&l, ssid, pass));
    }
    char text[WIFI_NETWORKS_ENCODED_SIZE];
    ASSERT(wifi_networks_encode(&l, 0, text, sizeof(text)));
    ASSERT(strlen(text) == sizeof(text) - 1);
    ASSERT(!wifi_networks_encode(&l, 0, text, sizeof(text) - 1));
    ASSERT(wifi_networks_encode(&l, 0, text, sizeof(text)));

    wifi_networks_t back = {0};
    ASSERT(wifi_networks_decode(text, &back));
    ASSERT(memcmp(&l, &back, sizeof(l)) == 0);
}

static void test_encode_from_the_second_entry(void)
{
    wifi_networks_t l = {0};
    char text[WIFI_NETWORKS_ENCODED_SIZE];
    wifi_networks_append(&l, "home", "a");
    ASSERT(wifi_networks_encode(&l, 1, text, sizeof(text)) && text[0] == '\0');
    wifi_networks_append(&l, "caf\xc3\xa9 5", "");
    ASSERT(wifi_networks_encode(&l, 1, text, sizeof(text)));
    ASSERT(strcmp(text, "07caf\xc3\xa9 500") == 0);
}

static void test_decode_keeps_what_precedes_a_malformed_entry(void)
{
    static const char *const bad[] = {"x", "0", "05hom", "04home", "04home99p", "33", "04home02p"};
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        char text[64];
        snprintf(text, sizeof(text), "02ok01p%s", bad[i]);
        wifi_networks_t l = {0};
        ASSERT(!wifi_networks_decode(text, &l));
        ASSERT(l.count == 1 && ssid_at(&l, 0, "ok"));
    }
}

static void test_decode_skips_a_duplicate(void)
{
    wifi_networks_t l = {0};
    wifi_networks_append(&l, "home", "new");
    ASSERT(wifi_networks_decode("04home03old04work01b", &l));
    ASSERT(l.count == 2 && strcmp(l.net[0].password, "new") == 0 && ssid_at(&l, 1, "work"));
}

/* ---- joining ------------------------------------------------------------- */

static wifi_join_action_t step(wifi_join_t *j, uint32_t now)
{
    const wifi_join_input_t in = {0};
    return wifi_join_step(j, &in, now);
}

static wifi_join_action_t step_failed(wifi_join_t *j, uint32_t now)
{
    const wifi_join_input_t in = {.connect_failed = true};
    return wifi_join_step(j, &in, now);
}

static wifi_join_action_t step_up(wifi_join_t *j, uint32_t now)
{
    const wifi_join_input_t in = {.link_up = true};
    return wifi_join_step(j, &in, now);
}

static wifi_join_action_t step_scanned(wifi_join_t *j, const int8_t *rssi, uint32_t now)
{
    const wifi_join_input_t in = {.scan_done = true, .rssi = rssi};
    return wifi_join_step(j, &in, now);
}

static void test_no_network_does_nothing(void)
{
    wifi_join_t j;
    wifi_join_reset(&j, 0);
    ASSERT(step(&j, 0) == WIFI_JOIN_DO_NOTHING);
    ASSERT(step_failed(&j, 1000000) == WIFI_JOIN_DO_NOTHING);
}

static void test_one_network_is_joined_without_a_scan(void)
{
    wifi_join_t j;
    wifi_join_reset(&j, 1);
    ASSERT(step(&j, 0) == WIFI_JOIN_DO_CONNECT && wifi_join_target(&j) == 0);
    /* wifi_manager's own backoff goes on; this must not restart it. */
    for (uint32_t t = 500; t < 3600000; t += 500) {
        ASSERT(step_failed(&j, t) == WIFI_JOIN_DO_NOTHING);
    }
    step_up(&j, 3600000);
    ASSERT(step_failed(&j, 3700000) == WIFI_JOIN_DO_NOTHING);
}

static void test_the_strongest_known_network_wins(void)
{
    wifi_join_t j;
    const int8_t rssi[] = {-80, WIFI_RSSI_UNSEEN, -45, -60};
    wifi_join_reset(&j, 4);
    ASSERT(step(&j, 0) == WIFI_JOIN_DO_SCAN);
    ASSERT(step(&j, 500) == WIFI_JOIN_DO_NOTHING);
    ASSERT(step_scanned(&j, rssi, 2000) == WIFI_JOIN_DO_CONNECT && wifi_join_target(&j) == 2);
    /* It refuses the password: the next strongest, and the unseen one last. */
    ASSERT(step_failed(&j, 9000) == WIFI_JOIN_DO_CONNECT && wifi_join_target(&j) == 3);
    ASSERT(step(&j, 9500) == WIFI_JOIN_DO_NOTHING);
    ASSERT(step_failed(&j, 16000) == WIFI_JOIN_DO_CONNECT && wifi_join_target(&j) == 0);
    ASSERT(step_failed(&j, 23000) == WIFI_JOIN_DO_CONNECT && wifi_join_target(&j) == 1);
}

static void test_equal_and_unseen_networks_keep_the_list_order(void)
{
    wifi_join_t j;
    const int8_t rssi[] = {WIFI_RSSI_UNSEEN, -50, WIFI_RSSI_UNSEEN, -50};
    static const size_t want[] = {1, 3, 0, 2};
    wifi_join_reset(&j, 4);
    step(&j, 0);
    step_scanned(&j, rssi, 1);
    for (size_t i = 0; i < 4; i++) {
        ASSERT(wifi_join_target(&j) == want[i]);
        step_failed(&j, 2);
    }
}

static void test_a_scan_that_never_finishes_falls_back_to_the_list(void)
{
    wifi_join_t j;
    const uint32_t t0 = UINT32_MAX - 3000; /* across the wrap */
    wifi_join_reset(&j, 2);
    ASSERT(step(&j, t0) == WIFI_JOIN_DO_SCAN);
    ASSERT(step(&j, t0 + WIFI_JOIN_SCAN_TIMEOUT_MS - 1) == WIFI_JOIN_DO_NOTHING);
    ASSERT(step(&j, t0 + WIFI_JOIN_SCAN_TIMEOUT_MS) == WIFI_JOIN_DO_CONNECT);
    ASSERT(wifi_join_target(&j) == 0);
}

/** Scan, fail both networks; returns when the round ended. */
static uint32_t fail_a_round(wifi_join_t *j, uint32_t t)
{
    const int8_t rssi[] = {-50, -60};
    ASSERT(step_scanned(j, rssi, t += 2000) == WIFI_JOIN_DO_CONNECT);
    ASSERT(step_failed(j, t += 6000) == WIFI_JOIN_DO_CONNECT);
    ASSERT(step_failed(j, t += 6000) == WIFI_JOIN_DO_NOTHING);
    return t;
}

static void test_rounds_back_off_to_the_ceiling_and_never_stop(void)
{
    wifi_join_t j;
    wifi_join_reset(&j, 2);
    uint32_t t = 0;
    ASSERT(step(&j, t) == WIFI_JOIN_DO_SCAN);
    uint32_t want = WIFI_JOIN_WAIT_MIN_MS;
    for (int round = 0; round < 12; round++) {
        t = fail_a_round(&j, t);
        ASSERT(step_failed(&j, t + want - 1) == WIFI_JOIN_DO_NOTHING);
        ASSERT(step_failed(&j, t + want) == WIFI_JOIN_DO_SCAN);
        t += want;
        want = want * 2 > WIFI_JOIN_WAIT_MAX_MS ? WIFI_JOIN_WAIT_MAX_MS : want * 2;
    }
    ASSERT(want == WIFI_JOIN_WAIT_MAX_MS);

    /* A link resets the wait. */
    step_up(&j, t += 1000);
    ASSERT(step_failed(&j, t += 7000) == WIFI_JOIN_DO_SCAN);
    t = fail_a_round(&j, t);
    ASSERT(step_failed(&j, t + WIFI_JOIN_WAIT_MIN_MS) == WIFI_JOIN_DO_SCAN);
}

static void test_a_brief_drop_stays_with_the_network(void)
{
    wifi_join_t j;
    wifi_join_reset(&j, 2);
    step(&j, 0);
    ASSERT(step_up(&j, 3000) == WIFI_JOIN_DO_NOTHING);
    ASSERT(step(&j, 4000) == WIFI_JOIN_DO_NOTHING); /* down, retries running */
    ASSERT(step_up(&j, 6000) == WIFI_JOIN_DO_NOTHING);
    ASSERT(step(&j, 7000) == WIFI_JOIN_DO_NOTHING);
    ASSERT(step_failed(&j, 12000) == WIFI_JOIN_DO_SCAN); /* moved elsewhere */
}

static void test_a_link_found_while_waiting_ends_the_search(void)
{
    wifi_join_t j;
    wifi_join_reset(&j, 2);
    step(&j, 0);
    const uint32_t t = fail_a_round(&j, 0);
    ASSERT(step_up(&j, t + 500) == WIFI_JOIN_DO_NOTHING);
    ASSERT(step_up(&j, t + 100000) == WIFI_JOIN_DO_NOTHING);
}

static void test_improv_brings_the_link_up(void)
{
    wifi_join_t j;
    wifi_join_reset(&j, 0);
    wifi_join_note_up(&j, 1);
    ASSERT(step(&j, 1000) == WIFI_JOIN_DO_NOTHING);
    wifi_join_note_up(&j, 2);
    ASSERT(step_failed(&j, 2000) == WIFI_JOIN_DO_SCAN);
}

int main(void)
{
    test_the_newest_network_comes_first();
    test_a_known_network_moves_up_with_its_new_password();
    test_a_full_list_drops_the_oldest();
    test_unusable_values_are_refused();
    test_forget();
    test_encode_round_trip_at_the_widest();
    test_encode_from_the_second_entry();
    test_decode_keeps_what_precedes_a_malformed_entry();
    test_decode_skips_a_duplicate();
    test_no_network_does_nothing();
    test_one_network_is_joined_without_a_scan();
    test_the_strongest_known_network_wins();
    test_equal_and_unseen_networks_keep_the_list_order();
    test_a_scan_that_never_finishes_falls_back_to_the_list();
    test_rounds_back_off_to_the_ceiling_and_never_stop();
    test_a_brief_drop_stays_with_the_network();
    test_a_link_found_while_waiting_ends_the_search();
    test_improv_brings_the_link_up();
    if (g_failures) {
        printf("%d failure(s)\n", g_failures);
        return 1;
    }
    printf("wifi_networks_core: all tests passed\n");
    return 0;
}
