/**
 * @file test_oled_view_core.c
 * @brief Host tests for the OLED's selectable views.
 *
 * Each formatter is driven at its widest values: the panel holds 21 characters
 * (10 at double size) and clips the rest without a sign, so "it fits" is
 * checked as "the last field is still there".
 */

#include <stdio.h>
#include <string.h>

#include "oled_view_core.h"

static int g_failures;

#define ASSERT(cond)                                                 \
    do {                                                             \
        if (!(cond)) {                                               \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            g_failures++;                                            \
        }                                                            \
    } while (0)

static oled_view_rows_t g_out;

#define ASSERT_ROW(i, expected)                                                             \
    do {                                                                                    \
        if (strcmp(g_out.row[i], (expected)) != 0) {                                        \
            printf("  FAIL %s:%d: row %d = \"%s\", want \"%s\"\n", __FILE__, __LINE__, (i), \
                   g_out.row[i], (expected));                                               \
            g_failures++;                                                                   \
        }                                                                                   \
    } while (0)

/** Every row fits the panel and uses only characters oled.c has. */
static void assert_renderable(void)
{
    const size_t width = g_out.big ? OLED_VIEW_BIG_COLS : OLED_VIEW_COLS;
    for (int r = 0; r < OLED_VIEW_SMALL_ROWS; r++) {
        ASSERT(strlen(g_out.row[r]) <= width);
        for (const char *p = g_out.row[r]; *p; p++) {
            ASSERT((*p >= 'A' && *p <= 'Z') || (*p >= '0' && *p <= '9') ||
                   strchr(" -+_./:", *p) != NULL);
        }
    }
    if (g_out.big) {
        ASSERT(g_out.row[2][0] == '\0' && g_out.row[3][0] == '\0');
    }
}

/* ---- the choice ---------------------------------------------------------- */

static void test_every_view_parses_by_its_name(void)
{
    for (int i = 0; i < OLED_VIEW_COUNT; i++) {
        char line[40];
        oled_view_t v = OLED_VIEW_COUNT;
        uint32_t s = 7;
        snprintf(line, sizeof(line), "oled view %s", oled_view_name((oled_view_t)i));
        ASSERT(oled_view_parse(line, &v, &s) == OLED_VIEW_CMD_SET);
        ASSERT(v == (oled_view_t)i && s == 0);
        snprintf(line, sizeof(line), "oled view %s 120", oled_view_name((oled_view_t)i));
        ASSERT(oled_view_parse(line, &v, &s) == OLED_VIEW_CMD_SET && s == 120);
    }
    ASSERT(oled_view_name(OLED_VIEW_COUNT) == NULL);
}

static void test_bare_oled_lists(void)
{
    oled_view_t v;
    uint32_t s;
    ASSERT(oled_view_parse("oled", &v, &s) == OLED_VIEW_CMD_LIST);
    ASSERT(oled_view_parse("oled ", &v, &s) == OLED_VIEW_CMD_LIST);
}

static void test_bad_lines_change_nothing(void)
{
    static const char *const bad[] = {
        "oledx",
        "oled view",
        "oled head",
        "oled view heads",
        "oled view Head",
        "oled view head 0",
        "oled view head -5",
        "oled view head 5s",
        "oled view head 86401",
        "oled view head 4294967297",
        "oled view head 5 6",
        "oled view averyverylongviewname",
        "",
    };
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        oled_view_t v = OLED_VIEW_NET;
        uint32_t s = 7;
        ASSERT(oled_view_parse(bad[i], &v, &s) == OLED_VIEW_CMD_BAD);
        ASSERT(v == OLED_VIEW_NET && s == 7);
    }
    oled_view_t v;
    uint32_t s;
    ASSERT(oled_view_parse(NULL, &v, &s) == OLED_VIEW_CMD_BAD);
    ASSERT(oled_view_parse("oled view head 86400", &v, &s) == OLED_VIEW_CMD_SET);
}

static void test_a_zeroed_choice_is_status_for_good(void)
{
    oled_view_choice_t c = {0}; /* what a boot starts with */
    ASSERT(oled_view_current(&c, 0) == OLED_VIEW_STATUS);
    ASSERT(oled_view_current(&c, UINT32_MAX) == OLED_VIEW_STATUS);
    ASSERT(oled_view_seconds_left(&c, 5) == 0);
}

static void test_a_timed_view_expires_across_the_wrap(void)
{
    const uint32_t t0 = UINT32_MAX - 1000;
    oled_view_choice_t c = {.view = OLED_VIEW_HEAD, .set_ms = t0, .duration_ms = 120000};
    ASSERT(oled_view_seconds_left(&c, t0) == 120);
    ASSERT(oled_view_current(&c, t0 + 119999) == OLED_VIEW_HEAD);
    ASSERT(oled_view_seconds_left(&c, t0 + 119999) == 1);
    ASSERT(oled_view_seconds_left(&c, t0 + 120000) == 0);
    ASSERT(oled_view_current(&c, t0 + 120000) == OLED_VIEW_STATUS);
    /* 49 days on, the same clock value must not show the head again. */
    ASSERT(oled_view_current(&c, t0 + 10) == OLED_VIEW_STATUS);
}

static void test_an_untimed_view_stays(void)
{
    oled_view_choice_t c = {.view = OLED_VIEW_NET, .set_ms = 5};
    ASSERT(oled_view_current(&c, 4) == OLED_VIEW_NET);
}

static void test_moving_values_redraw_faster(void)
{
    ASSERT(oled_view_refresh_ms(OLED_VIEW_STATUS, 1000) == 1000);
    ASSERT(oled_view_refresh_ms(OLED_VIEW_HEAD, 1000) == 150);
    ASSERT(oled_view_refresh_ms(OLED_VIEW_SONAR, 1000) == 300);
    ASSERT(oled_view_refresh_ms(OLED_VIEW_NET, 1000) == 1000);
}

/* ---- the formatters ------------------------------------------------------ */

static void test_head(void)
{
    oled_view_head_t v = {.known = true, .pan_deg = -45, .tilt_deg = 12};
    oled_view_format_head(&v, &g_out);
    ASSERT(g_out.big);
    ASSERT_ROW(0, "PAN  -45");
    ASSERT_ROW(1, "TILT +12");

    v.pan_deg = 0;
    v.tilt_deg = -5;
    oled_view_format_head(&v, &g_out);
    ASSERT_ROW(0, "PAN   +0");
    ASSERT_ROW(1, "TILT  -5");

    v.pan_deg = INT16_MIN;
    v.tilt_deg = INT16_MAX;
    oled_view_format_head(&v, &g_out);
    ASSERT_ROW(0, "PAN  -999");
    ASSERT_ROW(1, "TILT +999");
    assert_renderable();

    v.known = false;
    oled_view_format_head(&v, &g_out);
    ASSERT_ROW(1, "NO SERVOS");
    assert_renderable();
}

static void test_sonar(void)
{
    oled_view_sonar_t v = {.known = true, .front_cm = 123, .rear_cm = 45};
    oled_view_format_sonar(&v, &g_out);
    ASSERT(g_out.big);
    ASSERT_ROW(0, "F 123");
    ASSERT_ROW(1, "R 045");

    v.reflex_active = true;
    v.front_cm = 999;
    v.rear_cm = UINT16_MAX; /* ULTRASONIC_DIST_ERROR is never a distance */
    oled_view_format_sonar(&v, &g_out);
    ASSERT_ROW(0, "F 999 STOP");
    ASSERT_ROW(1, "R ERR");
    assert_renderable();

    v.front_failed = true;
    oled_view_format_sonar(&v, &g_out);
    ASSERT_ROW(0, "F ERR STOP");
    v.known = false;
    oled_view_format_sonar(&v, &g_out);
    ASSERT_ROW(1, "NO DATA");
    assert_renderable();
}

static void test_plan(void)
{
    oled_view_plan_t v = {
        .goal = OLED_GOAL_DRIVE,
        .distance_cm = 120,
        .angle_deg = 30,
        .gate_on = true,
        .period_ms = 15000,
        .verdict = "MV",
        .requests = 12,
        .max_requests = 500,
        .tokens = 45678,
    };
    oled_view_format_plan(&v, &g_out);
    ASSERT(!g_out.big);
    ASSERT_ROW(0, "DRIVE 120CM +30DEG");
    ASSERT_ROW(1, "AWAKE EVERY 15S");
    ASSERT_ROW(2, "WHY MV");
    ASSERT_ROW(3, "REQ 12/500 T 45K");

    v.dormant = true;
    v.goal = OLED_GOAL_NONE;
    v.max_requests = 0;
    v.tokens = 0;
    oled_view_format_plan(&v, &g_out);
    ASSERT_ROW(0, "NO FRESH GOAL");
    ASSERT_ROW(1, "SLEEP EVERY 15S");
    ASSERT_ROW(3, "REQ 12/- T 0");
    v.fused = true;
    v.goal = OLED_GOAL_STOP;
    oled_view_format_plan(&v, &g_out);
    ASSERT_ROW(0, "GOAL STOP");
    ASSERT_ROW(1, "FUSED EVERY 15S");
}

static void test_plan_at_its_widest(void)
{
    oled_view_plan_t v = {
        .goal = OLED_GOAL_DRIVE,
        .distance_cm = UINT16_MAX,
        .angle_deg = INT16_MIN,
        .speed_pct = UINT8_MAX,
        .period_ms = UINT32_MAX,
        .verdict = "WMVAR.+",
        .requests = 999999,
        .max_requests = 999999,
        .tokens = 999999999,
    };
    oled_view_format_plan(&v, &g_out);
    ASSERT_ROW(0, "DRIVE 9999CM -180DEG");
    ASSERT_ROW(1, "NOGATE EVERY 9999S");
    ASSERT_ROW(2, "WHY WMVAR.+");
    ASSERT_ROW(3, "REQ 999K/999K T 999M");
    assert_renderable();

    v.requests = v.max_requests = UINT32_MAX;
    v.tokens = UINT64_MAX;
    v.goal = OLED_GOAL_ROTATE;
    oled_view_format_plan(&v, &g_out);
    ASSERT_ROW(0, "ROTATE -999DEG");
    ASSERT_ROW(3, "REQ MAX/MAX T MAX");
    v.goal = OLED_GOAL_TRACK;
    oled_view_format_plan(&v, &g_out);
    ASSERT_ROW(0, "TRACK MAX 255 PCT");
    v.verdict = NULL;
    oled_view_format_plan(&v, &g_out);
    ASSERT_ROW(2, "WHY ");
    assert_renderable();
}

static void test_voice(void)
{
    oled_view_voice_t v = {
        .attention = "follow-up",
        .live = "on",
        .live_sessions = 12,
        .live_failures = 3,
        .turns = 45,
        .vad = true,
        .volume_pct = 80,
    };
    oled_view_format_voice(&v, &g_out);
    ASSERT_ROW(0, "VOICE FOLLOW-UP");
    ASSERT_ROW(1, "LIVE ON ERR 3");
    ASSERT_ROW(2, "TURN 45 LIVE 12");
    ASSERT_ROW(3, "VOL 80 VAD ON");

    v.live = "failed";
    v.live_sessions = v.live_failures = v.turns = 9999;
    v.vad = false;
    v.volume_pct = 255;
    oled_view_format_voice(&v, &g_out);
    ASSERT_ROW(1, "LIVE FAILED ERR 9999");
    ASSERT_ROW(2, "TURN 9999 LIVE 9999");
    ASSERT_ROW(3, "VOL 255 VAD OFF");
    assert_renderable();

    v.attention = v.live = NULL;
    oled_view_format_voice(&v, &g_out);
    assert_renderable();
}

static void test_net(void)
{
    oled_view_net_t v = {
        .wifi_up = true,
        .ssid = "home",
        .ip = {192, 168, 0, 42},
        .rssi = -55,
        .channel = 11,
        .mqtt_up = true,
        .mqtt_reconnects = 3,
    };
    oled_view_format_net(&v, &g_out);
    ASSERT_ROW(0, "HOME");
    ASSERT_ROW(1, "IP 192.168.0.42");
    ASSERT_ROW(2, "-55 DBM CH 11");
    ASSERT_ROW(3, "MQTT UP RETRY 3");

    v.ssid = "caf\xc3\xa9 (guest) network 5 GHz ext";
    v.ip[0] = v.ip[1] = v.ip[2] = v.ip[3] = 255;
    v.rssi = INT8_MIN;
    v.channel = 255;
    v.mqtt_up = false;
    v.mqtt_reconnects = UINT32_MAX;
    oled_view_format_net(&v, &g_out);
    ASSERT_ROW(0, "CAF-- -GUEST- NETWORK");
    ASSERT_ROW(1, "IP 255.255.255.255");
    ASSERT_ROW(2, "-128 DBM CH 255");
    ASSERT_ROW(3, "MQTT DOWN RETRY MAX");
    assert_renderable();

    v.wifi_up = false;
    v.ssid = "";
    oled_view_format_net(&v, &g_out);
    ASSERT_ROW(0, "NO NETWORK KNOWN");
    ASSERT_ROW(1, "WIFI DOWN");
    ASSERT_ROW(2, "NO SIGNAL DATA");
    assert_renderable();
}

int main(void)
{
    test_every_view_parses_by_its_name();
    test_bare_oled_lists();
    test_bad_lines_change_nothing();
    test_a_zeroed_choice_is_status_for_good();
    test_a_timed_view_expires_across_the_wrap();
    test_an_untimed_view_stays();
    test_moving_values_redraw_faster();
    test_head();
    test_sonar();
    test_plan();
    test_plan_at_its_widest();
    test_voice();
    test_net();
    if (g_failures) {
        printf("%d failure(s)\n", g_failures);
        return 1;
    }
    printf("oled_view_core: all tests passed\n");
    return 0;
}
