/**
 * @file test_feature_flags_core.c
 * @brief Host tests for feature_flags_core.c: the flagd URL check and the
 *        apply-on-change latches behind the voice-live-at-boot and
 *        toy-greetings flags, and the range check behind the tunable
 *        integer flags.
 */

#include "feature_flags_core.h"

#include <assert.h>
#include <stdint.h>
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

static const feature_flag_int_spec_t k_gap = {"speech-min-gap-s", 20, 0, 600, false};

static void int_flag_missing_reads_default(void)
{
    bool rejected = true;
    ASSERT(feature_flag_int_resolve(&k_gap, false, 0, &rejected) == 20);
    ASSERT(!rejected);
}

static void int_flag_in_range_is_used(void)
{
    bool rejected = true;
    ASSERT(feature_flag_int_resolve(&k_gap, true, 45, &rejected) == 45);
    ASSERT(!rejected);
    ASSERT(feature_flag_int_resolve(&k_gap, true, 0, &rejected) == 0);
    ASSERT(feature_flag_int_resolve(&k_gap, true, 600, &rejected) == 600);
    ASSERT(!rejected);
}

static void int_flag_out_of_range_reads_default(void)
{
    /* Rejected, not clamped: 20000 is a gap typed in ms, and clamping it to
     * 600 s would silence the robot for ten minutes. The NVS cache keeps a
     * bad value across reboots, so the check sits in the getter. */
    bool rejected = false;
    ASSERT(feature_flag_int_resolve(&k_gap, true, 20000, &rejected) == 20);
    ASSERT(rejected);
    rejected = false;
    ASSERT(feature_flag_int_resolve(&k_gap, true, -1, &rejected) == 20);
    ASSERT(rejected);
    rejected = false;
    ASSERT(feature_flag_int_resolve(&k_gap, true, INT64_MAX, &rejected) == 20);
    ASSERT(rejected);
    /* rejected may be NULL. */
    ASSERT(feature_flag_int_resolve(&k_gap, true, 601, NULL) == 20);
}

static void tighten_only_flag_cannot_raise_the_default(void)
{
    /* A fuse: the flag may lower the ceiling, never raise or remove it. */
    const feature_flag_int_spec_t fuse = {"plan-max-requests", 500, 1, 100000, true};
    int32_t lo = 0;
    int32_t hi = 0;
    feature_flag_int_range(&fuse, &lo, &hi);
    ASSERT(lo == 1 && hi == 500);
    bool rejected = true;
    ASSERT(feature_flag_int_resolve(&fuse, true, 50, &rejected) == 50);
    ASSERT(!rejected);
    ASSERT(feature_flag_int_resolve(&fuse, true, 500, &rejected) == 500);
    ASSERT(feature_flag_int_resolve(&fuse, true, 501, &rejected) == 500);
    ASSERT(rejected);
    /* 0 means "no ceiling" to the fuse, so it is out of range. */
    ASSERT(feature_flag_int_resolve(&fuse, true, 0, &rejected) == 500);
    ASSERT(rejected);
}

static void tighten_only_with_no_ceiling_takes_any_ceiling(void)
{
    /* A build with the fuse off (default 0): any ceiling in range tightens. */
    const feature_flag_int_spec_t fuse = {"plan-max-requests", 0, 1, 100000, true};
    int32_t lo = 0;
    int32_t hi = 0;
    feature_flag_int_range(&fuse, &lo, &hi);
    ASSERT(lo == 1 && hi == 100000);
    bool rejected = true;
    ASSERT(feature_flag_int_resolve(&fuse, true, 300, &rejected) == 300);
    ASSERT(!rejected);
    ASSERT(feature_flag_int_resolve(&fuse, true, 0, &rejected) == 0);
    ASSERT(rejected);
}

static void plain_range_is_the_spec(void)
{
    int32_t lo = -1;
    int32_t hi = -1;
    feature_flag_int_range(&k_gap, &lo, &hi);
    ASSERT(lo == 0 && hi == 600);
}

int main(void)
{
    RUN(url_accepts_origins);
    RUN(url_rejects_the_rest);
    RUN(latch_applies_first_value);
    RUN(latch_applies_only_changes);
    RUN(int_latch_applies_first_and_changes);
    RUN(int_flag_missing_reads_default);
    RUN(int_flag_in_range_is_used);
    RUN(int_flag_out_of_range_reads_default);
    RUN(tighten_only_flag_cannot_raise_the_default);
    RUN(tighten_only_with_no_ceiling_takes_any_ceiling);
    RUN(plain_range_is_the_spec);
    printf("feature_flags_core: %d tests passed\n", test_count);
    return 0;
}
