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

int main(void)
{
    test_auto_allows_inside_the_window_and_denies_after();
    test_new_presence_reopens_the_window();
    test_the_day_49_wrap_neither_opens_nor_shuts_the_window();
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
