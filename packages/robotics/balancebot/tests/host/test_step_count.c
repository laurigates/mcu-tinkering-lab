// Host unit tests for step_count.c (no Pico SDK).
#include "step_count.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

// assert() aborts without flushing a redirected stdout, so print and flush
// the failing case's name first (.claude/rules/testing.md).
static void check(int cond, const char *what)
{
    if (!cond) {
        printf("FAIL: %s\n", what);
        fflush(stdout);
    }
    assert(cond);
}

static const float DT = 0.002f;

static void run(step_count_t *c, float rate, int ticks)
{
    for (int i = 0; i < ticks; i++) {
        step_count_add(c, rate, DT);
    }
}

static void test_counts_fractions(void)
{
    // 125 steps/s is a quarter of a step per tick.
    step_count_t c = {0};
    run(&c, 125.0f, 3);
    check(c.steps == 0, "three quarters of a step is not a step");
    run(&c, 125.0f, 1);
    check(c.steps == 1, "the fourth quarter completes it");
    run(&c, -125.0f, 8);
    check(c.steps == -1 && c.fraction == 0.0f, "backwards counts down through zero");
}

static void test_long_run_keeps_count(void)
{
    // An hour at 1234.5 steps/s; a float total would be off by hundreds.
    step_count_t c = {0};
    run(&c, 1234.5f, 500 * 3600);
    const int32_t want = (int32_t)(1234.5 * 3600.0);
    if (abs(c.steps - want) > 5) {
        printf("got %ld, want %ld\n", (long)c.steps, (long)want);
    }
    check(abs(c.steps - want) <= 5, "an hour stays within 5 steps");
}

static void test_wraps(void)
{
    step_count_t c = {.steps = INT32_MAX, .fraction = 0.0f};
    step_count_add(&c, 500.0f, DT);  // one step
    check(c.steps == INT32_MIN, "past INT32_MAX it wraps");
}

static void test_turn_shows_in_difference(void)
{
    step_count_t left = {0}, right = {0};
    run(&left, 700.0f, 500);
    run(&right, 300.0f, 500);
    check(abs((left.steps - right.steps) - 400) <= 1, "1 s of +/-200 steps/s differs by 400");
}

int main(void)
{
    test_counts_fractions();
    test_long_run_keeps_count();
    test_wraps();
    test_turn_shows_in_difference();
    printf("test_step_count: all tests passed\n");
    return 0;
}
