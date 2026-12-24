/**
 * @file activity_led_core.c
 * @brief Activity LED colours. See activity_led_core.h.
 */

#include "activity_led_core.h"

/** @p now_ms as a pulse stamp: 0 is the "never" sentinel. */
static uint32_t stamp(uint32_t now_ms)
{
    return (now_ms == 0u) ? 1u : now_ms;
}

/** True while @p at is within ACTIVITY_LED_PULSE_MS of now. Unsigned difference,
 *  so it behaves across the uint32 millisecond wrap at day 49 rather than
 *  latching a pulse on for the rest of the cycle. */
static bool pulse_active(uint32_t at, uint32_t now_ms)
{
    return at != 0u && (uint32_t)(now_ms - at) < ACTIVITY_LED_PULSE_MS;
}

void activity_led_reset(activity_led_t *led)
{
    led->cam_failed = false;
    led->cam_pulse_ms = 0u;
    led->net_last_failed = false;
    led->net_last_status = 0;
    led->net_pulse_ms = 0u;
}

void activity_led_camera(activity_led_t *led, bool ok, uint32_t now_ms)
{
    led->cam_failed = !ok;
    if (ok) {
        led->cam_pulse_ms = stamp(now_ms);
    }
}

void activity_led_http_begin(activity_led_t *led)
{
    led->net_in_flight++;
}

void activity_led_http_end(activity_led_t *led, bool ok, int status, uint32_t now_ms)
{
    if (led->net_in_flight > 0u) {
        led->net_in_flight--;
    }
    led->net_last_failed = !ok;
    led->net_last_status = status;
    led->net_pulse_ms = stamp(now_ms);
}

activity_led_color_t activity_led_camera_color(const activity_led_t *led, uint32_t now_ms)
{
    /* A failure holds, so a fault that happened while nobody was watching is
     * still on the robot. */
    if (led->cam_failed) {
        return ACTIVITY_LED_RED;
    }
    return pulse_active(led->cam_pulse_ms, now_ms) ? ACTIVITY_LED_WHITE : ACTIVITY_LED_OFF;
}

activity_led_color_t activity_led_network_color(const activity_led_t *led, uint32_t now_ms)
{
    /* In flight outranks everything else: a held blue is the whole point of the
     * indicator, because a request that never returns is otherwise
     * indistinguishable from an idle robot until its timeout expires. */
    if (led->net_in_flight > 0u) {
        return ACTIVITY_LED_BLUE;
    }
    if (led->net_last_failed) {
        /* 429 has its own colour because "you are asking too fast" and "the call
         * broke" want different responses from whoever is watching. */
        return (led->net_last_status == 429) ? ACTIVITY_LED_YELLOW : ACTIVITY_LED_RED;
    }
    return pulse_active(led->net_pulse_ms, now_ms) ? ACTIVITY_LED_GREEN : ACTIVITY_LED_OFF;
}

const char *activity_led_color_name(activity_led_color_t color)
{
    switch (color) {
        case ACTIVITY_LED_WHITE:
            return "white";
        case ACTIVITY_LED_RED:
            return "red";
        case ACTIVITY_LED_BLUE:
            return "blue";
        case ACTIVITY_LED_GREEN:
            return "green";
        case ACTIVITY_LED_YELLOW:
            return "yellow";
        case ACTIVITY_LED_OFF:
        default:
            return "off";
    }
}
