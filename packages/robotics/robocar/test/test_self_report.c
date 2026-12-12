/**
 * @file test_self_report.c
 * @brief Per-peripheral health reporting (issue #500).
 *
 * The hardware phase used to abort the boot when any one of the PCA9685-backed
 * peripherals failed to initialise, so "which peripheral is missing?" was a
 * question the firmware never had to answer — the board just reboot-looped.
 * Now it keeps booting, which makes the self-report the only thing standing
 * between a half-populated board and a silent, unexplained loss of function.
 *
 * The cases below are the ones a bench cannot stage: a working I2C bus with a
 * servo that refuses to initialise, or a buzzer whose GPIO config failed. Both
 * need a fault injected at exactly one peripheral while the rest come up.
 *
 * self_report.c is compiled UNMODIFIED against the shims in test/include and
 * the recording stubs in self_report_stubs.c, so the code under test is the
 * code the device runs.
 */

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "gemini_key_state.h"
#include "self_report.h"
#include "self_report_stubs.h"

static int g_checks = 0;

#define CHECK(cond)                                                         \
    do {                                                                    \
        ++g_checks;                                                         \
        if (!(cond)) {                                                      \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            return 1;                                                       \
        }                                                                   \
    } while (0)

/** Collect a snapshot and render it, returning the facts buffer. */
static void facts_now(char *buf, size_t len)
{
    robocar_status_t status;
    self_report_collect(&status);
    self_report_format_facts(&status, buf, len);
}

/* -------------------------------------------------------------------------- */

/** A fully populated, fully healthy board names no degraded peripheral. */
static int test_healthy_board_reports_ok(void)
{
    stub_reset_healthy();

    char facts[SELF_REPORT_FACTS_MAX];
    facts_now(facts, sizeof(facts));

    CHECK(strstr(facts, "i2c_peripherals=ok") != NULL);
    CHECK(strstr(facts, "buzzer=ok") != NULL);
    CHECK(strstr(facts, "degraded") == NULL);
    return 0;
}

/**
 * A bare board (no I2C hardware at all) must still read exactly
 * "not-responding". The persona's spoken fault line keys off i2c_bus_ok, and
 * this is the wording the bare-board path has always produced — a peripheral
 * breakdown must not change what a missing bus looks like.
 */
static int test_absent_bus_still_reads_not_responding(void)
{
    stub_reset_healthy();
    g_stub.i2c_bus_ready = false;
    /* With no bus, nothing behind it can have initialised either. */
    g_stub.motors_initialized = false;
    g_stub.leds_initialized = false;
    g_stub.servos_initialized = false;

    char facts[SELF_REPORT_FACTS_MAX];
    facts_now(facts, sizeof(facts));

    CHECK(strstr(facts, "i2c_peripherals=not-responding") != NULL);
    /* The buzzer is on a dedicated GPIO, so a dead bus must not implicate it. */
    CHECK(strstr(facts, "buzzer=ok") != NULL);
    return 0;
}

/**
 * The case issue #500 is about: the bus answers, one peripheral does not, and
 * the board keeps booting. The report has to name the peripheral — otherwise
 * the only difference from a healthy robot is that the pan/tilt head never
 * moves, with nothing anywhere saying why.
 */
static int test_single_failed_peripheral_is_named(void)
{
    stub_reset_healthy();
    g_stub.servos_initialized = false;

    char facts[SELF_REPORT_FACTS_MAX];
    facts_now(facts, sizeof(facts));

    CHECK(strstr(facts, "i2c_peripherals=degraded(servos)") != NULL);
    /* Still a live bus: it must not be reported as absent. */
    CHECK(strstr(facts, "not-responding") == NULL ||
          strstr(facts, "i2c_peripherals=not-responding") == NULL);
    return 0;
}

/** Several failures list in a stable order, so the facts line is diffable. */
static int test_multiple_failures_all_listed(void)
{
    stub_reset_healthy();
    g_stub.motors_initialized = false;
    g_stub.leds_initialized = false;
    g_stub.servos_initialized = false;

    char facts[SELF_REPORT_FACTS_MAX];
    facts_now(facts, sizeof(facts));

    CHECK(strstr(facts, "i2c_peripherals=degraded(motors,leds,servos)") != NULL);
    return 0;
}

/**
 * The buzzer is a GPIO peripheral, not an I2C one. A failed buzzer must be
 * reported without implying anything about the bus behind the PCA9685.
 */
static int test_buzzer_reported_separately(void)
{
    stub_reset_healthy();
    g_stub.buzzer_initialized = false;

    char facts[SELF_REPORT_FACTS_MAX];
    facts_now(facts, sizeof(facts));

    CHECK(strstr(facts, "buzzer=not-responding") != NULL);
    CHECK(strstr(facts, "i2c_peripherals=ok") != NULL);
    return 0;
}

/**
 * The facts line feeds the narration prompt and the MQTT status topic, and it
 * is assembled with snprintf into a fixed buffer — so the worst case (every
 * subsystem down, a maximum-length SSID and version) has to fit, or the tail
 * keys are silently truncated away exactly when they carry the most.
 */
static int test_worst_case_fits_the_buffer(void)
{
    stub_reset_healthy();
    /* Bus UP with every peripheral behind it down. Counter-intuitive, but this
     * is the longest line: "degraded(motors,leds,servos)" is fourteen
     * characters longer than the "not-responding" a dead bus renders, so
     * staging the *more* broken board (no bus at all) measures the SHORTER
     * string and passes on a buffer that overflows in the field. */
    g_stub.i2c_bus_ready = true;
    g_stub.motors_initialized = false;
    g_stub.leds_initialized = false;
    g_stub.servos_initialized = false;
    g_stub.buzzer_initialized = false;
    g_stub.audio_ready = false;
    g_stub.wifi_connected = false;
    /* Absent, not present: "absent(optional)" is nine characters longer than
     * "present", so the expander being FITTED is the shorter line. Getting this
     * backwards is what makes a worst-case test pass on a buffer that overflows
     * in the field. */
    g_stub.expander_available = false;
    /* "absent" is one character shorter than "present", so the floor sensors
     * are FITTED in the worst case. */
    g_stub.cliff_sensors_available = true;
    /* A key the last response called exhausted: "exhausted" is three
     * characters longer than "absent" (issue #845). */
    g_stub.api_key = "k";
    gemini_key_state_note(402);
    /* MAX_SSID_LENGTH - 1 characters, the longest strlcpy will keep. */
    g_stub.ssid = "abcdefghijklmnopqrstuvwxyz01234";
    g_stub.version = "1234567890.1234567890.12345678";
    /* "failed" is the longest Live word, and both counts at their widest. */
    g_stub.live_mode = LIVE_MODE_FAILED;
    g_stub.live_sessions = UINT32_MAX;
    g_stub.live_failures = UINT32_MAX;

    robocar_status_t status;
    self_report_collect(&status);

    char facts[SELF_REPORT_FACTS_MAX];
    const size_t n = self_report_format_facts(&status, facts, sizeof(facts));

    /* strlcpy-style truncation would report len-1 and lose the tail. */
    CHECK(n < SELF_REPORT_FACTS_MAX - 1);
    /* The tail keys are the ones snprintf drops first, and they are exactly
     * the ones a degraded board most needs to report. */
    CHECK(strstr(facts, "i2c_peripherals=degraded(motors,leds,servos)") != NULL);
    CHECK(strstr(facts, "gemini_key=exhausted") != NULL);
    CHECK(strstr(facts, "buzzer=not-responding") != NULL);
    /* "read-only" is the longer of the two mode words. */
    CHECK(strstr(facts, "mqtt_commands=read-only") != NULL);
    /* The Live keys are last, so they are the first snprintf would drop. */
    CHECK(strstr(facts, "live=failed live_sessions=4294967295 live_failures=4294967295") != NULL);
    return 0;
}

/**
 * MQTT could not tell whether Live was on (issue #1346): `robocar/status` had
 * no voice field. The facts line now says on, off, or failed (switched off by
 * LIVE_SESSION_MAX_CONNECT_FAILURES failed opens in a row), with the counts.
 */
static int test_live_mode_is_reported(void)
{
    stub_reset_healthy();
    char facts[SELF_REPORT_FACTS_MAX];

    facts_now(facts, sizeof(facts));
    CHECK(strstr(facts, "live=off live_sessions=0 live_failures=0") != NULL);

    g_stub.live_mode = LIVE_MODE_ON;
    g_stub.live_sessions = 4;
    g_stub.live_failures = 1;
    facts_now(facts, sizeof(facts));
    CHECK(strstr(facts, "live=on live_sessions=4 live_failures=1") != NULL);

    g_stub.live_mode = LIVE_MODE_FAILED;
    facts_now(facts, sizeof(facts));
    CHECK(strstr(facts, "live=failed ") != NULL);
    return 0;
}

/** A Live switch or a session count is not a health change: flipping
 *  `voice live` from the console must not make the robot re-announce. */
static int test_live_does_not_reannounce(void)
{
    stub_reset_healthy();
    robocar_status_t status;
    self_report_collect(&status);
    const uint32_t before = self_report_health_signature(&status);

    g_stub.live_mode = LIVE_MODE_FAILED;
    g_stub.live_sessions = 7;
    g_stub.live_failures = 3;
    self_report_collect(&status);
    CHECK(self_report_health_signature(&status) == before);
    return 0;
}

/** on while enabled; failed when the failure fallback switched it off; off
 *  when someone did. */
static int test_live_mode_rule(void)
{
    CHECK(live_mode_of(true, 0) == LIVE_MODE_ON);
    CHECK(live_mode_of(true, LIVE_SESSION_MAX_CONNECT_FAILURES - 1) == LIVE_MODE_ON);
    CHECK(live_mode_of(false, 0) == LIVE_MODE_OFF);
    CHECK(live_mode_of(false, LIVE_SESSION_MAX_CONNECT_FAILURES - 1) == LIVE_MODE_OFF);
    CHECK(live_mode_of(false, LIVE_SESSION_MAX_CONNECT_FAILURES) == LIVE_MODE_FAILED);
    CHECK(strcmp(live_mode_name(LIVE_MODE_ON), "on") == 0);
    CHECK(strcmp(live_mode_name(LIVE_MODE_OFF), "off") == 0);
    CHECK(strcmp(live_mode_name(LIVE_MODE_FAILED), "failed") == 0);
    CHECK(strcmp(live_mode_name((live_mode_t)99), "?") == 0);
    return 0;
}

/**
 * No key, a key Google rejects and a spent balance all silence the robot, and
 * need different fixes, so the facts line names which (issue #845). A 429 or a
 * transport failure says nothing about the key and must not change the word.
 */
static int test_key_state_is_reported(void)
{
    stub_reset_healthy();
    char facts[SELF_REPORT_FACTS_MAX];
    robocar_status_t status;

    g_stub.api_key = "";
    self_report_collect(&status);
    self_report_format_facts(&status, facts, sizeof(facts));
    CHECK(strstr(facts, "gemini_key=absent ") != NULL);

    g_stub.api_key = "k";
    self_report_collect(&status);
    self_report_format_facts(&status, facts, sizeof(facts));
    CHECK(strstr(facts, "gemini_key=present ") != NULL);

    gemini_key_state_note(403);
    self_report_collect(&status);
    self_report_format_facts(&status, facts, sizeof(facts));
    CHECK(strstr(facts, "gemini_key=rejected ") != NULL);

    gemini_key_state_note(429);
    gemini_key_state_note(0);
    self_report_collect(&status);
    self_report_format_facts(&status, facts, sizeof(facts));
    CHECK(strstr(facts, "gemini_key=rejected ") != NULL);

    gemini_key_state_note(402);
    self_report_collect(&status);
    self_report_format_facts(&status, facts, sizeof(facts));
    CHECK(strstr(facts, "gemini_key=exhausted ") != NULL);

    gemini_key_state_note(200);
    self_report_collect(&status);
    self_report_format_facts(&status, facts, sizeof(facts));
    CHECK(strstr(facts, "gemini_key=present ") != NULL);
    return 0;
}

/*
 * The re-announcement fires on a change in what a listener would hear. The
 * first HTTP 200 of every boot moves the key from UNTESTED to OK, which both
 * read "present", and used to trigger a second spoken status line saying
 * nothing new. A rejected or exhausted key must still change the signature.
 */
static int test_key_untested_to_ok_does_not_reannounce(void)
{
    stub_reset_healthy();
    gemini_key_state_reset();
    g_stub.api_key = "k";
    robocar_status_t status;

    self_report_collect(&status);
    const uint32_t untested = self_report_health_signature(&status);

    gemini_key_state_note(200);
    self_report_collect(&status);
    CHECK(self_report_health_signature(&status) == untested);

    gemini_key_state_note(403);
    self_report_collect(&status);
    CHECK(self_report_health_signature(&status) != untested);

    gemini_key_state_note(402);
    self_report_collect(&status);
    const uint32_t exhausted = self_report_health_signature(&status);
    CHECK(exhausted != untested);

    /* A real health change still moves it, so the signature is not constant. */
    gemini_key_state_note(200);
    g_stub.motors_initialized = false;
    self_report_collect(&status);
    CHECK(self_report_health_signature(&status) != untested);
    return 0;
}

/**
 * The MQTT command mode is in the facts line (issue #626), because the
 * published status is where somebody whose MQTT drive command did nothing will
 * look — and "refused: read-only" is otherwise only in the serial log. The
 * mode follows the same both-halves rule as the dispatcher, so a username
 * alone still reads read-only.
 */
static int test_mqtt_mode_is_reported(void)
{
    stub_reset_healthy();
    char facts[SELF_REPORT_FACTS_MAX];

    g_stub.mqtt_user = NULL;
    g_stub.mqtt_pass = NULL;
    facts_now(facts, sizeof(facts));
    CHECK(strstr(facts, "mqtt_commands=read-only") != NULL);

    g_stub.mqtt_user = "robocar";
    facts_now(facts, sizeof(facts));
    CHECK(strstr(facts, "mqtt_commands=read-only") != NULL);

    g_stub.mqtt_pass = "secret";
    facts_now(facts, sizeof(facts));
    CHECK(strstr(facts, "mqtt_commands=full") != NULL);
    /* The credential itself never reaches the line that is published. */
    CHECK(strstr(facts, "secret") == NULL);
    return 0;
}

/** The floor sensors get their own key, and a change in them re-announces. */
static int test_cliff_sensors_are_reported(void)
{
    stub_reset_healthy();
    char facts[SELF_REPORT_FACTS_MAX];

    g_stub.cliff_sensors_available = false;
    facts_now(facts, sizeof(facts));
    CHECK(strstr(facts, "cliff=absent") != NULL);
    robocar_status_t status;
    self_report_collect(&status);
    const uint32_t before = self_report_health_signature(&status);

    g_stub.cliff_sensors_available = true;
    facts_now(facts, sizeof(facts));
    CHECK(strstr(facts, "cliff=present") != NULL);
    self_report_collect(&status);
    CHECK(self_report_health_signature(&status) != before);
    return 0;
}

/** collect() must read the live accessors, not a cached boot result. */
static int test_collect_reads_live_state(void)
{
    stub_reset_healthy();

    robocar_status_t status;
    self_report_collect(&status);
    CHECK(status.motors_ok);
    CHECK(status.leds_ok);
    CHECK(status.servos_ok);
    CHECK(status.buzzer_ok);

    g_stub.motors_initialized = false;
    self_report_collect(&status);
    CHECK(!status.motors_ok);
    CHECK(status.leds_ok);
    return 0;
}

/** The self-report is quiet until told to speak (feature_flags.c applies the
 *  `self-report-speech` flag or its Kconfig default), and the setter is the
 *  only switch. Runs first, so it sees the module's initial state. */
static int test_speech_is_off_until_enabled(void)
{
    CHECK(!self_report_speech_enabled());
    self_report_set_speech(true);
    CHECK(self_report_speech_enabled());
    self_report_set_speech(false);
    CHECK(!self_report_speech_enabled());
    return 0;
}

/* -------------------------------------------------------------------------- */

int main(void)
{
    struct {
        const char *name;
        int (*fn)(void);
    } tests[] = {
        {"speech_is_off_until_enabled", test_speech_is_off_until_enabled},
        {"healthy_board_reports_ok", test_healthy_board_reports_ok},
        {"absent_bus_still_reads_not_responding", test_absent_bus_still_reads_not_responding},
        {"single_failed_peripheral_is_named", test_single_failed_peripheral_is_named},
        {"multiple_failures_all_listed", test_multiple_failures_all_listed},
        {"buzzer_reported_separately", test_buzzer_reported_separately},
        {"worst_case_fits_the_buffer", test_worst_case_fits_the_buffer},
        {"mqtt_mode_is_reported", test_mqtt_mode_is_reported},
        {"key_state_is_reported", test_key_state_is_reported},
        {"key_untested_to_ok_does_not_reannounce", test_key_untested_to_ok_does_not_reannounce},
        {"cliff_sensors_are_reported", test_cliff_sensors_are_reported},
        {"collect_reads_live_state", test_collect_reads_live_state},
        {"live_mode_is_reported", test_live_mode_is_reported},
        {"live_does_not_reannounce", test_live_does_not_reannounce},
        {"live_mode_rule", test_live_mode_rule},
    };

    for (size_t i = 0; i < sizeof(tests) / sizeof(tests[0]); ++i) {
        if (tests[i].fn() != 0) {
            fprintf(stderr, "test_self_report: %s FAILED\n", tests[i].name);
            return 1;
        }
        printf("  ok  %s\n", tests[i].name);
    }

    printf("test_self_report: all tests passed (%d checks)\n", g_checks);
    return 0;
}
