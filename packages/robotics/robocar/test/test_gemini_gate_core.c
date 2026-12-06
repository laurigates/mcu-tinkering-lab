/**
 * @file test_gemini_gate_core.c
 * @brief Host tests for the attended-window rule on Gemini requests.
 *
 * Pins what a bench cannot stage on demand: a robot left alone for exactly the
 * window, the uint32 millisecond wrap at day 49, and both overrides.
 */

#include <stdio.h>

#include "gemini_gate_core.h"

static int g_failures;

#define ASSERT_EQ(got, want)                                                                  \
    do {                                                                                      \
        const long long g_ = (long long)(got);                                                \
        const long long w_ = (long long)(want);                                               \
        if (g_ != w_) {                                                                       \
            printf("  FAIL %s:%d: %s = %lld, want %lld\n", __FILE__, __LINE__, #got, g_, w_); \
            fflush(stdout);                                                                   \
            g_failures++;                                                                     \
        }                                                                                     \
    } while (0)

#define WINDOW GEMINI_GATE_WINDOW_MS_DEFAULT

static void test_auto_allows_inside_the_window_and_denies_after(void)
{
    /* Boot counts as presence: someone powered the robot on. */
    ASSERT_EQ(gemini_gate_decide(GEMINI_GATE_AUTO, WINDOW, 0u, 0u), GEMINI_GATE_ALLOW_ATTENDED);
    ASSERT_EQ(gemini_gate_decide(GEMINI_GATE_AUTO, WINDOW, WINDOW - 1u, 0u),
              GEMINI_GATE_ALLOW_ATTENDED);
    /* The window is half-open: exactly WINDOW after the last presence is idle. */
    ASSERT_EQ(gemini_gate_decide(GEMINI_GATE_AUTO, WINDOW, WINDOW, 0u), GEMINI_GATE_DENY_IDLE);
    ASSERT_EQ(gemini_gate_decide(GEMINI_GATE_AUTO, WINDOW, 5u * WINDOW, 0u), GEMINI_GATE_DENY_IDLE);
}

static void test_new_presence_reopens_the_window(void)
{
    const uint32_t seen = 3u * WINDOW;
    ASSERT_EQ(gemini_gate_decide(GEMINI_GATE_AUTO, WINDOW, seen + 1000u, seen),
              GEMINI_GATE_ALLOW_ATTENDED);
    ASSERT_EQ(gemini_gate_remaining_ms(WINDOW, seen + 1000u, seen), WINDOW - 1000u);
}

static void test_the_day_49_wrap_neither_opens_nor_shuts_the_window(void)
{
    /* Presence 1 s before the wrap, asked 1 s after it: 2 s elapsed. */
    const uint32_t seen = 0xFFFFFFFFu - 999u;
    ASSERT_EQ(gemini_gate_decide(GEMINI_GATE_AUTO, WINDOW, 1000u, seen),
              GEMINI_GATE_ALLOW_ATTENDED);
    ASSERT_EQ(gemini_gate_remaining_ms(WINDOW, 1000u, seen), WINDOW - 2000u);
    /* And a lapsed window stays lapsed across the wrap. */
    ASSERT_EQ(gemini_gate_decide(GEMINI_GATE_AUTO, WINDOW, WINDOW + 5000u, seen),
              GEMINI_GATE_DENY_IDLE);
}

static void test_no_presence_since_boot_keeps_the_window_shut(void)
{
    /* A reset nobody caused (panic, watchdog, OTA) leaves presence unset. */
    const uint32_t elapsed = gemini_gate_elapsed_ms(5000u, GEMINI_GATE_NO_PRESENCE);
    ASSERT_EQ(elapsed, 0xFFFFFFFFu);
    ASSERT_EQ(gemini_gate_decide(GEMINI_GATE_AUTO, WINDOW, elapsed, 0u), GEMINI_GATE_DENY_IDLE);
    /* ON still overrides it. */
    ASSERT_EQ(gemini_gate_decide(GEMINI_GATE_ON, WINDOW, elapsed, 0u), GEMINI_GATE_ALLOW_FORCED);
}

static void test_elapsed_time_does_not_wrap_past_day_49(void)
{
    const uint64_t day_ms = 24ull * 60u * 60u * 1000u;
    /* Presence at boot, asked on day 60: a uint32 ms clock would have wrapped
     * at day 49.7 and reopened the window; the elapsed time saturates instead. */
    const uint32_t elapsed = gemini_gate_elapsed_ms(60u * day_ms, 0u);
    ASSERT_EQ(elapsed, 0xFFFFFFFFu);
    ASSERT_EQ(gemini_gate_decide(GEMINI_GATE_AUTO, WINDOW, elapsed, 0u), GEMINI_GATE_DENY_IDLE);
    /* Presence on day 60, asked 2 s later: well inside the window. */
    const uint32_t seen_s = (uint32_t)(60u * day_ms / 1000u);
    ASSERT_EQ(gemini_gate_elapsed_ms(60u * day_ms + 2000u, seen_s), 2000u);
    ASSERT_EQ(gemini_gate_decide(GEMINI_GATE_AUTO, WINDOW,
                                 gemini_gate_elapsed_ms(60u * day_ms + 2000u, seen_s), 0u),
              GEMINI_GATE_ALLOW_ATTENDED);
    /* A clock reading before the presence (cannot happen, but must not wrap). */
    ASSERT_EQ(gemini_gate_elapsed_ms(1000u, 5u), 0u);
}

static void test_overrides_ignore_the_window(void)
{
    ASSERT_EQ(gemini_gate_decide(GEMINI_GATE_ON, WINDOW, 9u * WINDOW, 0u),
              GEMINI_GATE_ALLOW_FORCED);
    ASSERT_EQ(gemini_gate_decide(GEMINI_GATE_OFF, WINDOW, 0u, 0u), GEMINI_GATE_DENY_OFF);
}

static void test_a_zero_window_denies_in_auto(void)
{
    ASSERT_EQ(gemini_gate_decide(GEMINI_GATE_AUTO, 0u, 0u, 0u), GEMINI_GATE_DENY_IDLE);
}

static void test_verdicts_and_modes_round_trip(void)
{
    ASSERT_EQ(gemini_gate_allows(GEMINI_GATE_ALLOW_ATTENDED), 1);
    ASSERT_EQ(gemini_gate_allows(GEMINI_GATE_ALLOW_FORCED), 1);
    ASSERT_EQ(gemini_gate_allows(GEMINI_GATE_DENY_IDLE), 0);
    ASSERT_EQ(gemini_gate_allows(GEMINI_GATE_DENY_OFF), 0);

    const gemini_gate_mode_t modes[] = {GEMINI_GATE_AUTO, GEMINI_GATE_ON, GEMINI_GATE_OFF};
    for (unsigned i = 0; i < sizeof(modes) / sizeof(modes[0]); i++) {
        gemini_gate_mode_t parsed = GEMINI_GATE_AUTO;
        ASSERT_EQ(gemini_gate_mode_parse(gemini_gate_mode_name(modes[i]), &parsed), 1);
        ASSERT_EQ(parsed, modes[i]);
    }
    gemini_gate_mode_t untouched = GEMINI_GATE_ON;
    ASSERT_EQ(gemini_gate_mode_parse("maybe", &untouched), 0);
    ASSERT_EQ(untouched, GEMINI_GATE_ON);
    ASSERT_EQ(gemini_gate_mode_parse(NULL, &untouched), 0);
}

static void test_voice_counts_only_within_the_cap_of_hard_presence(void)
{
    const uint32_t cap = GEMINI_GATE_VOICE_CAP_MS_DEFAULT;
    ASSERT_EQ(gemini_gate_voice_counts(0u, cap), 1);
    ASSERT_EQ(gemini_gate_voice_counts(cap - 1u, cap), 1);
    /* Half-open like the window: exactly the cap after the last hard sign. */
    ASSERT_EQ(gemini_gate_voice_counts(cap, cap), 0);
    /* Nobody seen since boot (an OTA or panic reboot): speech never counts. */
    ASSERT_EQ(gemini_gate_voice_counts(gemini_gate_elapsed_ms(1000u, GEMINI_GATE_NO_PRESENCE), cap),
              0);
    /* A zero cap turns voice presence off. */
    ASSERT_EQ(gemini_gate_voice_counts(0u, 0u), 0);
}

int main(void)
{
    test_auto_allows_inside_the_window_and_denies_after();
    test_voice_counts_only_within_the_cap_of_hard_presence();
    test_new_presence_reopens_the_window();
    test_the_day_49_wrap_neither_opens_nor_shuts_the_window();
    test_no_presence_since_boot_keeps_the_window_shut();
    test_elapsed_time_does_not_wrap_past_day_49();
    test_overrides_ignore_the_window();
    test_a_zero_window_denies_in_auto();
    test_verdicts_and_modes_round_trip();
    if (g_failures) {
        printf("%d failure(s)\n", g_failures);
        return 1;
    }
    printf("gemini_gate_core: all passed\n");
    return 0;
}
