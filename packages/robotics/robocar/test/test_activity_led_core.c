/**
 * @file test_activity_led_core.c
 * @brief The activity LEDs' colour rule (main/activity_led_core.c), the table in
 *        docs/firmware/activity-trace.md.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "activity_led_core.h"

static int s_failures;

#define CHECK_COLOR(got, want)                                                     \
    do {                                                                           \
        const activity_led_color_t g_ = (got);                                     \
        if (g_ != (want)) {                                                        \
            s_failures++;                                                          \
            fprintf(stderr, "  FAIL %s:%d: %s, expected %s\n", __FILE__, __LINE__, \
                    activity_led_color_name(g_), activity_led_color_name(want));   \
        }                                                                          \
    } while (0)

static void test_nothing_yet_is_dark(void)
{
    const activity_led_t led = {0};
    CHECK_COLOR(activity_led_camera_color(&led, 0), ACTIVITY_LED_OFF);
    CHECK_COLOR(activity_led_network_color(&led, 0), ACTIVITY_LED_OFF);
}

static void test_a_capture_pulses_and_a_failed_one_holds(void)
{
    activity_led_t led = {0};
    activity_led_camera(&led, true, 1000);
    CHECK_COLOR(activity_led_camera_color(&led, 1000 + ACTIVITY_LED_PULSE_MS - 1),
                ACTIVITY_LED_WHITE);
    CHECK_COLOR(activity_led_camera_color(&led, 1000 + ACTIVITY_LED_PULSE_MS), ACTIVITY_LED_OFF);
    activity_led_camera(&led, false, 2000);
    CHECK_COLOR(activity_led_camera_color(&led, 3600000), ACTIVITY_LED_RED);
    activity_led_camera(&led, true, 3600000);
    CHECK_COLOR(activity_led_camera_color(&led, 3600000), ACTIVITY_LED_WHITE);
}

static void test_a_request_is_blue_for_as_long_as_it_is_out(void)
{
    activity_led_t led = {0};
    activity_led_http_begin(&led);
    CHECK_COLOR(activity_led_network_color(&led, 3600000), ACTIVITY_LED_BLUE);
    /* A second one: the first's return does not put the light out. */
    activity_led_http_begin(&led);
    activity_led_http_end(&led, false, 500, 3600000);
    CHECK_COLOR(activity_led_network_color(&led, 3600000), ACTIVITY_LED_BLUE);
    activity_led_http_end(&led, true, 200, 3600000);
    CHECK_COLOR(activity_led_network_color(&led, 3600000), ACTIVITY_LED_GREEN);
    CHECK_COLOR(activity_led_network_color(&led, 3600000 + ACTIVITY_LED_PULSE_MS),
                ACTIVITY_LED_OFF);
}

static void test_failures_hold_and_a_429_has_its_own_colour(void)
{
    activity_led_t led = {0};
    activity_led_http_begin(&led);
    activity_led_http_end(&led, false, 429, 1000);
    CHECK_COLOR(activity_led_network_color(&led, 3600000), ACTIVITY_LED_YELLOW);
    activity_led_http_begin(&led);
    activity_led_http_end(&led, false, 0, 2000);
    CHECK_COLOR(activity_led_network_color(&led, 3600000), ACTIVITY_LED_RED);
}

static void test_a_reset_clears_failures_and_not_a_request(void)
{
    activity_led_t led = {0};
    activity_led_camera(&led, false, 1000);
    activity_led_http_begin(&led);
    activity_led_http_end(&led, false, 500, 1000);
    activity_led_http_begin(&led);
    activity_led_reset(&led);
    CHECK_COLOR(activity_led_camera_color(&led, 1001), ACTIVITY_LED_OFF);
    CHECK_COLOR(activity_led_network_color(&led, 1001), ACTIVITY_LED_BLUE);
    activity_led_http_end(&led, true, 200, 1001);
    /* A stray end does not wrap the count into a blue that never goes out. */
    activity_led_http_end(&led, true, 200, 1001);
    CHECK_COLOR(activity_led_network_color(&led, 1002), ACTIVITY_LED_GREEN);
}

static void test_pulses_cross_the_millisecond_wrap(void)
{
    activity_led_t led = {0};
    activity_led_camera(&led, true, UINT32_MAX - 50u);
    CHECK_COLOR(activity_led_camera_color(&led, 100), ACTIVITY_LED_WHITE);
    CHECK_COLOR(activity_led_camera_color(&led, 200), ACTIVITY_LED_OFF);
    /* A capture on the wrap itself: 0 is not mistaken for "never". */
    activity_led_camera(&led, true, 0);
    CHECK_COLOR(activity_led_camera_color(&led, 40), ACTIVITY_LED_WHITE);
}

int main(void)
{
    printf("test_activity_led_core\n");
    test_nothing_yet_is_dark();
    test_a_capture_pulses_and_a_failed_one_holds();
    test_a_request_is_blue_for_as_long_as_it_is_out();
    test_failures_hold_and_a_429_has_its_own_colour();
    test_a_reset_clears_failures_and_not_a_request();
    test_pulses_cross_the_millisecond_wrap();
    if (s_failures != 0) {
        printf("FAILED (%d)\n", s_failures);
        return EXIT_FAILURE;
    }
    printf("PASSED\n");
    return EXIT_SUCCESS;
}
