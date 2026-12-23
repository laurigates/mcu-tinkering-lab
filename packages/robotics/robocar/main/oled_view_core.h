/**
 * @file oled_view_core.h
 * @brief The OLED's selectable views: which one shows, and what it says (#962).
 *
 * `oled view <name> [seconds]` picks one; with a time it goes back to the
 * status view by itself. The choice is never stored, so a boot always shows
 * `status`, the view that says why a robot is not doing what it should.
 *
 * No ESP-IDF headers: oled_status.c gathers the values on the device, and
 * test/test_oled_view_core.c drives the formatters at their widest. The status
 * view itself is oled_status_core.c. The font carries A-Z, 0-9, space and
 * `- + _ . / :`; clean() folds or replaces anything else in a name.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OLED_VIEW_COLS 21
/** Double-size text: 12x16 cells, two rows of ten on the 128x32 panel. */
#define OLED_VIEW_BIG_COLS 10
#define OLED_VIEW_BIG_ROWS 2
#define OLED_VIEW_SMALL_ROWS 4

/** Longest self-expiring view: one day. */
#define OLED_VIEW_MAX_SECONDS 86400u

typedef enum {
    OLED_VIEW_STATUS = 0,
    OLED_VIEW_HEAD,  /**< Commanded pan and tilt, double size. */
    OLED_VIEW_SONAR, /**< Both rangefinders, double size. */
    OLED_VIEW_PLAN,  /**< Goal, gate, period and spend. */
    OLED_VIEW_VOICE, /**< Attention, Live, turns and volume. */
    OLED_VIEW_NET,   /**< Network, address, signal and MQTT. */
    OLED_VIEW_COUNT,
} oled_view_t;

/** Rows a formatter filled, and whether they are drawn double size. */
typedef struct {
    bool big;
    char row[OLED_VIEW_SMALL_ROWS][OLED_VIEW_COLS + 1];
} oled_view_rows_t;

/* ---- the choice ---------------------------------------------------------- */

typedef struct {
    oled_view_t view;
    uint32_t set_ms;
    uint32_t duration_ms; /**< 0: until changed. */
} oled_view_choice_t;

typedef enum {
    OLED_VIEW_CMD_LIST, /**< bare `oled` */
    OLED_VIEW_CMD_SET,
    OLED_VIEW_CMD_BAD,
} oled_view_cmd_t;

/** The name the console uses, or NULL past the end. */
const char *oled_view_name(oled_view_t view);

/** Parse a console line that starts with `oled`. @p view and @p seconds (0
 *  without a time) are set only for OLED_VIEW_CMD_SET. */
oled_view_cmd_t oled_view_parse(const char *line, oled_view_t *view, uint32_t *seconds);

/** The view to draw now; an expired choice becomes `status` for good. */
oled_view_t oled_view_current(oled_view_choice_t *c, uint32_t now_ms);

/** Seconds until the choice expires, rounded up; 0 when it does not. */
uint32_t oled_view_seconds_left(const oled_view_choice_t *c, uint32_t now_ms);

/** How often a view redraws. The status view keeps OLED_STATUS_REFRESH_MS. */
uint32_t oled_view_refresh_ms(oled_view_t view, uint32_t status_refresh_ms);

/* ---- the formatters ------------------------------------------------------ */

typedef struct {
    bool known; /**< The servos are initialised. */
    int16_t pan_deg;
    int16_t tilt_deg;
} oled_view_head_t;

/** `PAN  -45` / `TILT +12`. */
void oled_view_format_head(const oled_view_head_t *v, oled_view_rows_t *out);

typedef struct {
    bool known; /**< The executor's telemetry was readable. */
    bool front_failed;
    bool rear_failed;
    bool reflex_active;
    uint16_t front_cm;
    uint16_t rear_cm;
} oled_view_sonar_t;

/** `F 123 STOP` / `R 045`. */
void oled_view_format_sonar(const oled_view_sonar_t *v, oled_view_rows_t *out);

typedef enum {
    OLED_GOAL_NONE = 0, /**< None yet, or the last one expired. */
    OLED_GOAL_STOP,
    OLED_GOAL_DRIVE,
    OLED_GOAL_TRACK,
    OLED_GOAL_ROTATE,
} oled_goal_t;

typedef struct {
    oled_goal_t goal;
    uint16_t distance_cm; /**< drive */
    int16_t angle_deg;    /**< drive heading, rotate angle */
    uint8_t speed_pct;    /**< track */
    bool gate_on;
    bool dormant;
    bool fused;
    uint32_t period_ms;
    const char *verdict; /**< plan_activity_verdict() */
    uint32_t requests;
    uint32_t max_requests; /**< 0: no ceiling */
    uint64_t tokens;
} oled_view_plan_t;

void oled_view_format_plan(const oled_view_plan_t *v, oled_view_rows_t *out);

typedef struct {
    const char *attention; /**< attention_state_name() */
    const char *live;      /**< live_mode_name() */
    uint32_t live_sessions;
    uint32_t live_failures;
    uint32_t turns;
    bool vad;
    uint8_t volume_pct;
} oled_view_voice_t;

void oled_view_format_voice(const oled_view_voice_t *v, oled_view_rows_t *out);

typedef struct {
    bool wifi_up;
    const char *ssid; /**< The network in use or being joined. */
    uint8_t ip[4];
    int8_t rssi;     /**< dBm; 0 when unknown. */
    uint8_t channel; /**< 0 when unknown. */
    bool mqtt_up;
    uint32_t mqtt_reconnects;
} oled_view_net_t;

void oled_view_format_net(const oled_view_net_t *v, oled_view_rows_t *out);

#ifdef __cplusplus
}
#endif
