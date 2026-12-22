/**
 * @file oled_status.c
 * @brief Gathers the status screen's facts on the device (see oled_status.h).
 */

#include "oled_status.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "attention_core.h"
#include "audio_player.h"
#include "config.h"
#include "console_handlers.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "goal_state.h"
#include "i2c_bus.h"
#include "led_controller.h"
#include "live_session.h"
#include "motor_controller.h"
#include "mqtt_logger.h"
#include "oled.h"
#include "oled_status_core.h"
#include "oled_view_core.h"
#include "ota_manager.h"
#include "plan_activity.h"
#include "plan_budget.h"
#include "power_manager.h"
#include "reactive_controller.h"
#include "servo_controller.h"
#include "ultrasonic_core.h"
#include "voice_turn.h"
#include "wifi_manager.h"

_Static_assert(OLED_STATUS_ROWS <= OLED_ROWS, "oled_status: more rows than the panel has");
_Static_assert(OLED_STATUS_COLS <= OLED_COLS, "oled_status: rows wider than the panel");
_Static_assert(OLED_VIEW_SMALL_ROWS <= OLED_ROWS, "oled_view: more rows than the panel has");
_Static_assert(OLED_VIEW_COLS <= OLED_COLS, "oled_view: rows wider than the panel");

/* Written by the console (serial or MQTT task), read by peripheral_task. Zero
 * is the status view, so every boot starts there. */
static oled_view_choice_t s_choice;
static portMUX_TYPE s_choice_lock = portMUX_INITIALIZER_UNLOCKED;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static oled_view_t current_view(void)
{
    const uint32_t now = now_ms();
    taskENTER_CRITICAL(&s_choice_lock);
    const oled_view_t view = oled_view_current(&s_choice, now);
    taskEXIT_CRITICAL(&s_choice_lock);
    return view;
}

/** The STA interface's IPv4 address, most significant octet first. */
static bool read_ip(uint8_t ip[4])
{
    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    esp_netif_ip_info_t info;
    if (netif == NULL || esp_netif_get_ip_info(netif, &info) != ESP_OK || info.ip.addr == 0) {
        return false;
    }
    /* esp_ip4_addr_t holds the address in network byte order; byte 0 is the
     * first octet, as IP2STR reads it. */
    const uint8_t *b = (const uint8_t *)&info.ip.addr;
    memcpy(ip, b, 4);
    return true;
}

static void collect(oled_status_t *s)
{
    memset(s, 0, sizeof(*s));

    s->wifi_up = wifi_is_connected() && read_ip(s->ip);

    s->i2c_bus_ok = i2c_bus_is_ready();
    s->motors_ok = motor_is_initialized();
    s->servos_ok = servo_is_initialized();
    s->leds_ok = led_is_initialized();

    s->plan_gate_on = plan_activity_enabled();
    s->plan_dormant = plan_activity_dormant();
    s->plan_fused = !plan_budget_allows();
    s->plan_requests = plan_budget_requests();
    plan_budget_get(&s->plan_max_requests, NULL);

    s->pack_mv = power_manager_pack_mv();

    reactive_telemetry_t tele;
    if (reactive_controller_get_telemetry(&tele) == ESP_OK) {
        s->sonar_known = true;
        s->reflex_active = tele.reflex_active;
        s->front_failed = tele.sensor_failed;
        s->rear_failed = tele.rear_failed || tele.distance_rear_cm == ULTRASONIC_DIST_ERROR;
        s->front_cm = tele.distance_cm;
        s->rear_cm = tele.distance_rear_cm;
    }
}

esp_err_t oled_status_init(void)
{
    const esp_err_t err = oled_init();
    if (err != ESP_OK) {
        return err;
    }
    oled_clear();
    oled_text(0, 0, "ROBOCAR");
    oled_text(0, 1, ota_manager_get_version());
    oled_text(0, 2, "BOOTING");
    return oled_flush();
}

static void draw_status(void)
{
    oled_status_t s;
    collect(&s);

    char rows[OLED_STATUS_ROWS][OLED_STATUS_COLS + 1];
    oled_status_format(&s, rows);
    for (uint8_t r = 0; r < OLED_STATUS_ROWS; r++) {
        oled_text(0, r, rows[r]);
    }
}

static void format_head(oled_view_rows_t *out)
{
    servo_position_t pos = {0};
    oled_view_head_t v = {.known = servo_get_position(&pos) == ESP_OK};
    v.pan_deg = pos.pan_angle;
    v.tilt_deg = pos.tilt_angle;
    oled_view_format_head(&v, out);
}

static void format_sonar(oled_view_rows_t *out)
{
    reactive_telemetry_t tele;
    oled_view_sonar_t v = {0};
    if (reactive_controller_get_telemetry(&tele) == ESP_OK) {
        v.known = true;
        v.front_failed = tele.sensor_failed || !tele.distance_valid;
        v.rear_failed = tele.rear_failed || tele.distance_rear_cm == ULTRASONIC_DIST_ERROR;
        v.reflex_active = tele.reflex_active;
        v.front_cm = tele.distance_cm;
        v.rear_cm = tele.distance_rear_cm;
    }
    oled_view_format_sonar(&v, out);
}

static void collect_goal(oled_view_plan_t *v)
{
    goal_t goal;
    bool fresh = false;
    if (goal_state_read(&goal, &fresh) != ESP_OK || !fresh) {
        return; /* OLED_GOAL_NONE */
    }
    switch (goal.kind) {
        case GOAL_KIND_NONE:
            break;
        case GOAL_KIND_STOP:
            v->goal = OLED_GOAL_STOP;
            break;
        case GOAL_KIND_DRIVE:
            v->goal = OLED_GOAL_DRIVE;
            v->distance_cm = goal.params.drive.distance_cm;
            v->angle_deg = goal.params.drive.heading_deg;
            break;
        case GOAL_KIND_TRACK:
            v->goal = OLED_GOAL_TRACK;
            v->speed_pct = goal.params.track.max_speed_pct;
            break;
        case GOAL_KIND_ROTATE:
            v->goal = OLED_GOAL_ROTATE;
            v->angle_deg = goal.params.rotate.angle_deg;
            break;
    }
}

static void format_plan(oled_view_rows_t *out)
{
    oled_view_plan_t v = {
        .gate_on = plan_activity_enabled(),
        .dormant = plan_activity_dormant(),
        .fused = !plan_budget_allows(),
        .period_ms = plan_activity_period_ms(),
        .verdict = plan_activity_verdict(),
        .requests = plan_budget_requests(),
        .tokens = plan_budget_tokens(),
    };
    plan_budget_get(&v.max_requests, NULL);
    collect_goal(&v);
    oled_view_format_plan(&v, out);
}

static void format_voice(oled_view_rows_t *out)
{
    oled_view_voice_t v = {
        .attention = attention_state_name(attention_state(now_ms())),
        .live = live_mode_name(live_session_mode()),
        .turns = voice_turn_count(),
        .vad = voice_turn_get_vad(),
        .volume_pct = audio_player_volume_pct(),
    };
    live_session_stats(&v.live_sessions, &v.live_failures, NULL, NULL);
    oled_view_format_voice(&v, out);
}

static void format_net(oled_view_rows_t *out)
{
    oled_view_net_t v = {
        .ssid = wifi_target_ssid(),
        .mqtt_up = mqtt_logger_is_connected(),
    };
    v.wifi_up = wifi_is_connected() && read_ip(v.ip);
    wifi_ap_record_t ap;
    if (v.wifi_up && esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
        v.rssi = ap.rssi;
        v.channel = ap.primary;
    }
    mqtt_logger_stats_t stats;
    if (mqtt_logger_get_stats(&stats) == ESP_OK) {
        v.mqtt_reconnects = stats.reconnect_count;
    }
    oled_view_format_net(&v, out);
}

static void draw_view(void (*format)(oled_view_rows_t *))
{
    oled_view_rows_t rows;
    format(&rows);
    for (uint8_t r = 0; r < OLED_VIEW_SMALL_ROWS; r++) {
        if (!rows.big) {
            oled_text(0, r, rows.row[r]);
        } else if (r < OLED_VIEW_BIG_ROWS) {
            oled_text_2x(0, r, rows.row[r]);
        }
    }
}

void oled_status_refresh(void)
{
    if (!oled_available()) {
        return;
    }
    oled_clear();
    /* No default: -Wswitch names a view without a drawing here. */
    switch (current_view()) {
        case OLED_VIEW_STATUS:
        case OLED_VIEW_COUNT:
            draw_status();
            break;
        case OLED_VIEW_HEAD:
            draw_view(format_head);
            break;
        case OLED_VIEW_SONAR:
            draw_view(format_sonar);
            break;
        case OLED_VIEW_PLAN:
            draw_view(format_plan);
            break;
        case OLED_VIEW_VOICE:
            draw_view(format_voice);
            break;
        case OLED_VIEW_NET:
            draw_view(format_net);
            break;
    }
    (void)oled_flush();
}

uint32_t oled_status_refresh_period_ms(void)
{
    return oled_view_refresh_ms(current_view(), OLED_STATUS_REFRESH_MS);
}

/** `oled` prints the view and the names; `oled view <name> [seconds]` picks
 *  one. Bare `oled` is on the MQTT read-only list, so it must only print. */
void handle_oled_cmd(const char *buf)
{
    oled_view_t view;
    uint32_t seconds;
    const oled_view_cmd_t cmd = oled_view_parse(buf, &view, &seconds);
    if (cmd == OLED_VIEW_CMD_SET) {
        const oled_view_choice_t choice = {
            .view = view,
            .set_ms = now_ms(),
            .duration_ms = seconds * 1000u,
        };
        taskENTER_CRITICAL(&s_choice_lock);
        s_choice = choice;
        taskEXIT_CRITICAL(&s_choice_lock);
    }
    if (cmd != OLED_VIEW_CMD_BAD) {
        const oled_view_t shown = current_view();
        taskENTER_CRITICAL(&s_choice_lock);
        const oled_view_choice_t choice = s_choice;
        taskEXIT_CRITICAL(&s_choice_lock);
        const uint32_t left = oled_view_seconds_left(&choice, now_ms());
        printf("oled: view=%s%s", oled_view_name(shown),
               oled_available() ? "" : " (no panel fitted)");
        if (left > 0) {
            printf(", back to status in %" PRIu32 " s", left);
        }
        printf("\n");
    }
    if (cmd != OLED_VIEW_CMD_SET) {
        printf("  usage: oled view ");
        for (int i = 0; i < OLED_VIEW_COUNT; i++) {
            printf("%s%s", i ? "|" : "", oled_view_name((oled_view_t)i));
        }
        printf(" [seconds]   (at most %u)\n", (unsigned)OLED_VIEW_MAX_SECONDS);
    }
}
