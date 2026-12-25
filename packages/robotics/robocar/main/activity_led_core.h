/**
 * @file activity_led_core.h
 * @brief Which colour each activity LED shows (activity_trace.h, PRD-017 US-C3).
 *
 * The left LED is the camera and the right one the network. activity_trace.c
 * records the captures and requests here and writes the colours on its
 * indicator task; this file holds the rule between the two.
 *
 * Shared-core pattern (.claude/rules/testing.md): the firmware, the behaviour
 * twin and test/test_activity_led_core.c compile this file unmodified.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** How long a success pulse stays lit, in ms. Long enough to catch by eye at a
 *  glance across a room, short enough that back-to-back TTS chunks still read as
 *  separate blinks rather than one continuous glow. */
#define ACTIVITY_LED_PULSE_MS 180u

/** Indicator tick, in ms. Sets the granularity of a pulse's end, so it must be
 *  comfortably shorter than ACTIVITY_LED_PULSE_MS or a pulse would outlive
 *  itself by a visible margin. */
#define ACTIVITY_LED_TICK_MS 40u

typedef enum {
    ACTIVITY_LED_OFF = 0,
    ACTIVITY_LED_WHITE,  /**< Camera: a frame was just captured. */
    ACTIVITY_LED_RED,    /**< Either: the last one failed. Holds. */
    ACTIVITY_LED_BLUE,   /**< Network: a request is in flight. */
    ACTIVITY_LED_GREEN,  /**< Network: a request just returned 200. */
    ACTIVITY_LED_YELLOW, /**< Network: the last request was a 429. Holds. */
} activity_led_color_t;

/**
 * LED intent, written by the hot paths and read by the indicator task. Plain
 * scalars, so each is a single naturally-aligned word: the task can read them
 * without a mutex, and the worst a torn read can do is show one frame of the
 * wrong colour for one tick.
 */
typedef struct {
    volatile uint32_t cam_pulse_ms; /**< Clock at the last OK capture; 0 = never. */
    volatile bool cam_failed;       /**< Last capture failed. */
    volatile uint32_t net_pulse_ms; /**< Clock at the last completion; 0 = never. */
    volatile int net_last_status;
    volatile bool net_last_failed;
    volatile uint32_t net_in_flight; /**< Requests currently outstanding. */
} activity_led_t;

/** Forget held failures and pulses. A request in flight stays in flight: its
 *  end is still to come. */
void activity_led_reset(activity_led_t *led);

/** A capture returned. */
void activity_led_camera(activity_led_t *led, bool ok, uint32_t now_ms);

/** A request was sent. Every one needs its activity_led_http_end(). */
void activity_led_http_begin(activity_led_t *led);

/** A request returned; @p ok is a 200 over a working transport. */
void activity_led_http_end(activity_led_t *led, bool ok, int status, uint32_t now_ms);

/** The left LED: a failure holds, a success only pulses. */
activity_led_color_t activity_led_camera_color(const activity_led_t *led, uint32_t now_ms);

/** The right LED: in flight outranks everything, failures hold, a 200 pulses. */
activity_led_color_t activity_led_network_color(const activity_led_t *led, uint32_t now_ms);

/** "off", "white", "red", "blue", "green" or "yellow". */
const char *activity_led_color_name(activity_led_color_t color);

#ifdef __cplusplus
}
#endif
