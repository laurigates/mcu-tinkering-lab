/**
 * @file test_ota_dev_core.c
 * @brief Dev OTA command parsing and the trial of a pushed image (ADR-046).
 */

#include "console_line.h"
#include "mqtt_command.h"
#include "ota_dev_core.h"

#include <stdio.h>
#include <string.h>

static int s_failures;

#define ASSERT(cond)                                                 \
    do {                                                             \
        if (!(cond)) {                                               \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            s_failures++;                                            \
        }                                                            \
    } while (0)

#define SHA "00112233445566778899aabbccddeeff00112233445566778899AABBCCDDEEFF"

static void test_accepts_a_url_and_a_hash(void)
{
    ota_dev_request_t r;
    ASSERT(ota_dev_parse("ota dev http://192.168.1.20:8123/robocar.bin " SHA, &r) ==
           OTA_DEV_PARSE_OK);
    ASSERT(strcmp(r.url, "http://192.168.1.20:8123/robocar.bin") == 0);
    ASSERT(r.sha256[0] == 0x00 && r.sha256[1] == 0x11 && r.sha256[15] == 0xff);
    ASSERT(r.sha256[31] == 0xff && r.sha256[26] == 0xaa);
    char tag[OTA_DEV_SHA_TAG_LEN + 1];
    ota_dev_sha_tag(r.sha256, tag);
    ASSERT(strcmp(tag, "0011223344556677") == 0);
}

/* Each refusal leaves the caller's request alone. */
static void test_refusals(void)
{
    static const struct {
        const char *line;
        ota_dev_parse_t want;
    } cases[] = {
        {"ota dev", OTA_DEV_PARSE_USAGE},
        {"ota dev http://h/a.bin", OTA_DEV_PARSE_USAGE},
        {"ota dev http://h/a.bin " SHA " now", OTA_DEV_PARSE_USAGE},
        {"ota device http://h/a.bin " SHA, OTA_DEV_PARSE_USAGE},
        {"", OTA_DEV_PARSE_USAGE},
        {"ota dev https://h/a.bin " SHA, OTA_DEV_PARSE_BAD_URL},
        {"ota dev ftp://h/a.bin " SHA, OTA_DEV_PARSE_BAD_URL},
        {"ota dev http:// " SHA, OTA_DEV_PARSE_BAD_URL},
        {"ota dev http:///a.bin " SHA, OTA_DEV_PARSE_BAD_URL},
        {"ota dev http://h/a.bin 0011", OTA_DEV_PARSE_BAD_SHA},
        {"ota dev http://h/a.bin " SHA "00", OTA_DEV_PARSE_BAD_SHA},
        {"ota dev http://h/a.bin "
         "zz112233445566778899aabbccddeeff00112233445566778899aabbccddeeff",
         OTA_DEV_PARSE_BAD_SHA},
    };
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        ota_dev_request_t r = {.url = "untouched"};
        const ota_dev_parse_t got = ota_dev_parse(cases[i].line, &r);
        if (got != cases[i].want) {
            printf("  case %zu: got %s\n", i, ota_dev_parse_reason(got));
        }
        ASSERT(got == cases[i].want);
        ASSERT(strcmp(r.url, "untouched") == 0);
    }
    ota_dev_request_t r;
    ASSERT(ota_dev_parse(NULL, &r) == OTA_DEV_PARSE_USAGE);
}

/* The longest URL exactly fills one MQTT command and one console line. */
static void test_longest_url_fits_both_transports(void)
{
    char url[OTA_DEV_URL_MAX + 2] = "http://";
    memset(url + 7, 'a', OTA_DEV_URL_MAX - 7);
    url[OTA_DEV_URL_MAX] = '\0';
    char line[256];
    const int n = snprintf(line, sizeof(line), "ota dev %s %s", url, SHA);
    ASSERT(n == MQTT_COMMAND_MAX_LEN);
    ASSERT(n == CONSOLE_LINE_MAX - 1);
    ota_dev_request_t r;
    ASSERT(ota_dev_parse(line, &r) == OTA_DEV_PARSE_OK);
    ASSERT(strcmp(r.url, url) == 0);

    snprintf(line, sizeof(line), "ota dev %sb %s", url, SHA);
    ASSERT(ota_dev_parse(line, &r) == OTA_DEV_PARSE_BAD_URL);
}

static void test_trial(void)
{
    /* Connected early: still has to run for the whole stable period. */
    ASSERT(ota_dev_trial_step(0, true) == OTA_DEV_TRIAL_WAIT);
    ASSERT(ota_dev_trial_step(OTA_DEV_TRIAL_STABLE_MS - 1, true) == OTA_DEV_TRIAL_WAIT);
    ASSERT(ota_dev_trial_step(OTA_DEV_TRIAL_STABLE_MS, true) == OTA_DEV_TRIAL_CONFIRM);
    /* Runs but is unreachable: waits, then reverts. */
    ASSERT(ota_dev_trial_step(OTA_DEV_TRIAL_STABLE_MS, false) == OTA_DEV_TRIAL_WAIT);
    ASSERT(ota_dev_trial_step(OTA_DEV_TRIAL_DEADLINE_MS - 1, false) == OTA_DEV_TRIAL_WAIT);
    ASSERT(ota_dev_trial_step(OTA_DEV_TRIAL_DEADLINE_MS, false) == OTA_DEV_TRIAL_REVERT);
    /* Back online late, at the very deadline: keep it. */
    ASSERT(ota_dev_trial_step(OTA_DEV_TRIAL_DEADLINE_MS, true) == OTA_DEV_TRIAL_CONFIRM);
}

int main(void)
{
    test_accepts_a_url_and_a_hash();
    test_refusals();
    test_longest_url_fits_both_transports();
    test_trial();
    if (s_failures) {
        printf("ota_dev_core: %d failure(s)\n", s_failures);
        return 1;
    }
    printf("ota_dev_core: all passed\n");
    return 0;
}
