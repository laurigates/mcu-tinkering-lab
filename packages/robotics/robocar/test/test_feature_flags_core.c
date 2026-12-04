/**
 * @file test_feature_flags_core.c
 * @brief Host tests for feature_flags_core.c: the flagd URL check and the
 *        apply-on-change latches behind the voice-live-at-boot and
 *        toy-greetings flags.
 */

#include "feature_flags_core.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static int test_count = 0;

static void test_assert(int cond, const char *file, int line, const char *expr)
{
    if (!cond) {
        printf("FAIL: %s:%d assertion failed: %s\n", file, line, expr);
        fflush(stdout);
        assert(cond);
    }
}

#define ASSERT(cond) test_assert((cond), __FILE__, __LINE__, #cond)
#define RUN(fn)                                          \
    do {                                                 \
        printf("[%d] Running: %s\n", ++test_count, #fn); \
        fn();                                            \
    } while (0)

static void url_accepts_origins(void)
{
    ASSERT(feature_flags_url_valid("http://flagd.lan:8016"));
    ASSERT(feature_flags_url_valid("http://192.168.1.10:8016/"));
    ASSERT(feature_flags_url_valid("https://flags.example.com"));
}

static void url_rejects_the_rest(void)
{
    ASSERT(!feature_flags_url_valid(NULL));
    ASSERT(!feature_flags_url_valid(""));
    ASSERT(!feature_flags_url_valid("flagd.lan:8016"));
    ASSERT(!feature_flags_url_valid("mqtt://broker:1883"));
    ASSERT(!feature_flags_url_valid("http://"));
    ASSERT(!feature_flags_url_valid("http:///path"));
    ASSERT(!feature_flags_url_valid("http://:8016"));
    ASSERT(!feature_flags_url_valid("http://flagd.lan:8016/ofrep/v1"));
    ASSERT(!feature_flags_url_valid("http://flagd.lan:8016?x=1"));
    ASSERT(!feature_flags_url_valid("http://user:pw@flagd.lan"));
    ASSERT(!feature_flags_url_valid("http://flagd lan"));
    ASSERT(!feature_flags_url_valid("http://flagd.lan\n"));

    char longurl[FEATURE_FLAGS_URL_MAX + 1];
    memset(longurl, 'a', sizeof(longurl) - 1);
    memcpy(longurl, "http://", 7);
    longurl[sizeof(longurl) - 1] = '\0';
    ASSERT(!feature_flags_url_valid(longurl));
    longurl[FEATURE_FLAGS_URL_MAX - 1] = '\0'; /* 127 chars: fits */
    ASSERT(feature_flags_url_valid(longurl));
}

static void latch_applies_first_value(void)
{
    feature_flag_latch_t l = {0};
    ASSERT(feature_flag_latch_update(&l, false));
    feature_flag_latch_t m = {0};
    ASSERT(feature_flag_latch_update(&m, true));
}

static void latch_applies_only_changes(void)
{
    /* Boot from cache (on), the server confirms on: applied once. A
     * `voice live off` in between is not undone by the confirmation. */
    feature_flag_latch_t l = {0};
    ASSERT(feature_flag_latch_update(&l, true));
    ASSERT(!feature_flag_latch_update(&l, true));
    /* The flag flips in git: applied. */
    ASSERT(feature_flag_latch_update(&l, false));
    ASSERT(!feature_flag_latch_update(&l, false));
    ASSERT(feature_flag_latch_update(&l, true));
}

static void int_latch_applies_first_and_changes(void)
{
    /* toy-greetings: off/greet/banter as 0/1/2. A `toys` console override
     * lasts until the flag itself changes, as for the bool latch. */
    feature_flag_int_latch_t l = {0};
    ASSERT(feature_flag_int_latch_update(&l, 0));
    ASSERT(!feature_flag_int_latch_update(&l, 0));
    ASSERT(feature_flag_int_latch_update(&l, 2));
    ASSERT(!feature_flag_int_latch_update(&l, 2));
    ASSERT(feature_flag_int_latch_update(&l, 1));
}

int main(void)
{
    RUN(url_accepts_origins);
    RUN(url_rejects_the_rest);
    RUN(latch_applies_first_value);
    RUN(latch_applies_only_changes);
    RUN(int_latch_applies_first_and_changes);
    printf("feature_flags_core: %d tests passed\n", test_count);
    return 0;
}
