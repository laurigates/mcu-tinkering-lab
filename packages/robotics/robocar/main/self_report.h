/**
 * @file self_report.h
 * @brief Spoken self-introduction and status self-diagnostic.
 *
 * The robot has a voice (MAX98357A + Gemini TTS, ADR-019) but until now only
 * spoke when the vision planner emitted a `speak`. This module makes it
 * announce itself the moment it becomes *able to speak*, and re-announce when a
 * subsystem's health changes — so a silent, part-populated board can tell you
 * what came up and what didn't.
 *
 * Design (see the plan / ADR-019):
 *   - Facts are gathered deterministically on-device (never hallucinated).
 *   - A lightweight Gemini *text* call phrases them into one spoken line
 *     (gemini_backend_narrate); on failure an on-device template speaks instead.
 *   - The line is posted to the existing speech_queue — the same path the
 *     planner's `speak` uses, so the two never collide (drop-newest queue).
 *   - Cadence: once when first voice-able, then on health change (debounced +
 *     rate-limited). The facts are always logged (and MQTT-published when up)
 *     so the diagnostic is observable even while the robot cannot talk.
 *
 * The monitor is independent of the camera/planner, so it can report
 * "camera not responding" even when the planner cannot run.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "credentials_loader.h"  // MAX_SSID_LENGTH
#include "esp_err.h"
#include "gemini_key_state.h"
#include "live_session.h"  // live_mode_t
#include "mqtt_command.h"  // mqtt_command_access_t

#ifdef __cplusplus
extern "C" {
#endif

/** Subsystems whose boot result is recorded by main.c's init phases. */
typedef enum {
    SELF_REPORT_SUBSYS_CAMERA = 0,
    SELF_REPORT_SUBSYS_I2C_BUS,  //!< mux + PCA9685: motors, servos, LEDs
    SELF_REPORT_SUBSYS_AUDIO,
    SELF_REPORT_SUBSYS_PLANNER,  //!< Gemini planner task (needs WiFi + API key)
} self_report_subsystem_t;

/**
 * @brief A snapshot of the robot's subsystem health.
 *
 * Booleans plus a little context. Each is rendered into the facts string as
 * OK / not-responding (expected) / absent (optional) so a genuine fault reads
 * differently from optional hardware that simply isn't fitted.
 */
typedef struct {
    bool wifi_up;                //!< STA connected
    char ssid[MAX_SSID_LENGTH];  //!< SSID when known, else ""
    bool camera_ok;              //!< camera init succeeded (boot-recorded)
    bool i2c_bus_ok;             //!< TCA9548A + PCA9685 up (the bus itself)
    /* Per-peripheral state behind that bus. The hardware phase is non-fatal end
     * to end (issue #500), so a board can come up with a live bus and one dead
     * peripheral — and then the only difference from a healthy robot is a
     * function that silently never happens. These are what name it. */
    bool motors_ok;         //!< motor_controller_init() succeeded
    bool leds_ok;           //!< led_controller_init() succeeded
    bool servos_ok;         //!< servo_controller_init() succeeded
    bool buzzer_ok;         //!< buzzer_init() succeeded (GPIO, not I2C)
    bool mcp23017_present;  //!< optional GPIO expander detected
    bool cliff_sensors_ok;  //!< floor sensors configured on the expander (cliff reflex can arm)
    bool audio_ok;          //!< I2S player task + ring ready
    bool key_present;       //!< Gemini API key available
    /* What the last response said about that key (issue #845): a key Google
     * rejects and a spent balance both silence the robot, and need different
     * fixes. Rendered as gemini_key=absent|present|rejected|exhausted. */
    gemini_key_state_t key_state;
    char version[32];  //!< firmware version
    /* What the MQTT command topic may reach (issue #626). Not part of the
     * health signature: it is fixed for the boot and is not a fault. */
    mqtt_command_access_t mqtt_access;
    /* Live conversation mode and totals since boot (issue #1346): MQTT had no
     * way to tell whether Live was on. Not part of the health signature: a
     * `voice live` switch is not a fault to announce. */
    live_mode_t live_mode;
    uint32_t live_sessions;
    uint32_t live_failures;
} robocar_status_t;

/** Longest facts string produced by self_report_format_facts(), incl. NUL.
 *
 * The worst case measures 349 characters: a live bus with all three
 * peripherals degraded (a longer value than the "not-responding" a DEAD bus
 * renders), no expander fitted ("absent(optional)" beats "present" by nine),
 * a maximum-length SSID and version, `mqtt_commands=read-only`, and
 * `live=failed` with both Live counts at UINT32_MAX. Pinned by
 * test_worst_case_fits_the_buffer, because snprintf truncates the TAIL — and
 * the tail is `gemini_key`, `buzzer`, `mqtt_commands` and the Live keys. */
#define SELF_REPORT_FACTS_MAX 384

/**
 * @brief Record a subsystem's boot result. Called from main.c init phases.
 *
 * Only the fields without a live runtime accessor (currently the camera) are
 * read back from here; the rest are refreshed live in self_report_collect().
 * Recording all three still feeds the boot-time summary log.
 */
void self_report_note_init(self_report_subsystem_t subsystem, bool ok);

/**
 * @brief Fill @p out with the current health snapshot.
 *
 * Refreshes the dynamic bits from live accessors (wifi_is_connected,
 * i2c_bus_is_ready, motor_is_initialized, led_is_initialized,
 * servo_is_initialized, buzzer_is_initialized, audio_player_is_ready,
 * gpio_expander_available, get_gemini_api_key) and folds in the boot-recorded
 * camera result.
 */
void self_report_collect(robocar_status_t *out);

/**
 * @brief Whether the robot can currently speak: WiFi + API key + audio.
 */
bool self_report_voice_able(const robocar_status_t *status);

/**
 * @brief Render the snapshot as a compact `key=state` facts line.
 *
 * Used for BOTH the Gemini narration prompt and the on-device template
 * fallback, and for the serial/MQTT diagnostic log.
 *
 * @return strlen of the written string (may be truncated to @p len - 1).
 */
size_t self_report_format_facts(const robocar_status_t *status, char *buf, size_t len);

/**
 * @brief Hash of the health facts a listener would hear change.
 *
 * The monitor re-announces when this changes. The Gemini key enters as the
 * spoken word (absent/present/rejected/exhausted), so an untested key becoming
 * accepted does not change it. The MQTT command access is left out (fixed for
 * the boot, not a fault).
 */
uint32_t self_report_health_signature(const robocar_status_t *status);

/**
 * @brief Start the status monitor task (Core 1).
 *
 * Polls ~every 3 s: logs (and MQTT-publishes) the facts, and — when speech is
 * enabled (self_report_set_speech()), the robot is voice-able, and it is either
 * announcing for the first time or the health signature changed — narrates a
 * spoken line and posts it to the speech_queue. Idempotent.
 *
 * @return ESP_OK, or ESP_FAIL if the task could not be created.
 */
esp_err_t self_report_start(void);

/**
 * @brief Allow or silence the spoken self-introduction and health lines.
 *
 * Off until called. feature_flags.c sets it from the `self-report-speech` flag,
 * or CONFIG_ROBOCAR_SELF_REPORT_SPEECH without one. Turning it on later speaks
 * the introduction then, once the robot is voice-able.
 */
void self_report_set_speech(bool enabled);

/** @brief Whether the self-report may speak (see self_report_set_speech()). */
bool self_report_speech_enabled(void);

#ifdef __cplusplus
}
#endif
