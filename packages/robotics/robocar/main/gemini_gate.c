/**
 * @file gemini_gate.c
 * @brief Device side of the attended window on Gemini requests.
 */
#include "gemini_gate.h"

#include <stdatomic.h>

#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "nvs.h"
#include "sdkconfig.h"

#define GATE_NVS_NAMESPACE "gemini_gate"
#define GATE_NVS_KEY_MODE "mode"
#define GATE_NVS_KEY_WINDOW "window_ms"

static const char *TAG = "gemini_gate";

static _Atomic int s_mode = GEMINI_GATE_AUTO;
static _Atomic uint32_t s_window_ms = GEMINI_GATE_WINDOW_MS_DEFAULT;
/* Seconds of uptime at the last sign of a person. gemini_gate_init() sets it
 * to 0 (boot is presence) only for a reset a person causes; otherwise nobody
 * has been seen. */
static _Atomic uint32_t s_last_presence_s = GEMINI_GATE_NO_PRESENCE;
/* The last presence a person proved by hand (console, MQTT, attended reset):
 * what voice presence is capped against (ADR-043 §1). */
static _Atomic uint32_t s_last_hard_presence_s = GEMINI_GATE_NO_PRESENCE;
static _Atomic int s_last_verdict = -1;
static _Atomic uint32_t s_allowed = 0;
static _Atomic uint32_t s_denied = 0;

static uint64_t now_ms(void)
{
    return (uint64_t)(esp_timer_get_time() / 1000);
}

/** Ask the rule with the wrap-free elapsed time (gemini_gate_elapsed_ms()). */
static gemini_gate_verdict_t decide_now(void)
{
    const uint32_t elapsed = gemini_gate_elapsed_ms(now_ms(), atomic_load(&s_last_presence_s));
    return gemini_gate_decide(gemini_gate_mode(), atomic_load(&s_window_ms), elapsed, 0u);
}

void gemini_gate_init(void)
{
    nvs_handle_t handle;
    if (nvs_open(GATE_NVS_NAMESPACE, NVS_READONLY, &handle) == ESP_OK) {
        uint8_t mode = GEMINI_GATE_AUTO;
        if (nvs_get_u8(handle, GATE_NVS_KEY_MODE, &mode) == ESP_OK && mode <= GEMINI_GATE_OFF) {
            atomic_store(&s_mode, (int)mode);
        }
        uint32_t window = 0;
        if (nvs_get_u32(handle, GATE_NVS_KEY_WINDOW, &window) == ESP_OK && window > 0u &&
            window <= GEMINI_GATE_WINDOW_MS_MAX) {
            atomic_store(&s_window_ms, window);
        }
        nvs_close(handle);
    }
    /* Power-on, the reset button or a USB reset (a flash) means a person is at
     * the robot. A panic, a watchdog or an OTA reboot does not: counting those
     * would give an unattended crash loop a fresh paid window every boot. */
    const esp_reset_reason_t reason = esp_reset_reason();
    const bool attended_boot =
        reason == ESP_RST_POWERON || reason == ESP_RST_EXT || reason == ESP_RST_USB;
    if (attended_boot) {
        atomic_store(&s_last_presence_s, 0u);
        atomic_store(&s_last_hard_presence_s, 0u);
    }
    ESP_LOGI(TAG, "Gemini gate: mode %s, window %u min, boot %s",
             gemini_gate_mode_name((gemini_gate_mode_t)atomic_load(&s_mode)),
             (unsigned)(atomic_load(&s_window_ms) / 60000u),
             attended_boot ? "opens the window" : "leaves it closed (reset not by a person)");
}

void gemini_gate_note_presence(void)
{
    const uint32_t now_s = (uint32_t)(now_ms() / 1000u);
    atomic_store(&s_last_presence_s, now_s);
    atomic_store(&s_last_hard_presence_s, now_s);
}

bool gemini_gate_note_voice_presence(void)
{
    const uint32_t cap_ms = (uint32_t)CONFIG_ROBOCAR_GEMINI_VOICE_PRESENCE_CAP_MIN * 60000u;
    const uint32_t since_hard =
        gemini_gate_elapsed_ms(now_ms(), atomic_load(&s_last_hard_presence_s));
    if (!gemini_gate_voice_counts(since_hard, cap_ms)) {
        return false;
    }
    atomic_store(&s_last_presence_s, (uint32_t)(now_ms() / 1000u));
    return true;
}

gemini_gate_mode_t gemini_gate_mode(void)
{
    return (gemini_gate_mode_t)atomic_load(&s_mode);
}

uint32_t gemini_gate_window_ms(void)
{
    return atomic_load(&s_window_ms);
}

uint32_t gemini_gate_remaining(void)
{
    const uint32_t elapsed = gemini_gate_elapsed_ms(now_ms(), atomic_load(&s_last_presence_s));
    return gemini_gate_remaining_ms(atomic_load(&s_window_ms), elapsed, 0u);
}

uint32_t gemini_gate_allowed_count(void)
{
    return atomic_load(&s_allowed);
}

uint32_t gemini_gate_denied_count(void)
{
    return atomic_load(&s_denied);
}

bool gemini_gate_check(const char *who)
{
    const gemini_gate_verdict_t verdict = decide_now();
    const bool allow = gemini_gate_allows(verdict);
    atomic_fetch_add(allow ? &s_allowed : &s_denied, 1u);

    /* One line per change of verdict, so a robot left alone logs the moment it
     * stopped spending rather than a refusal every cycle. */
    if (atomic_exchange(&s_last_verdict, (int)verdict) != (int)verdict) {
        if (allow) {
            ESP_LOGI(TAG, "Gemini requests allowed (%s, mode %s) — first: %s",
                     gemini_gate_verdict_name(verdict), gemini_gate_mode_name(gemini_gate_mode()),
                     who ? who : "?");
        } else {
            ESP_LOGW(TAG,
                     "Gemini requests refused (%s, mode %s) — first: %s. A console line or "
                     "an MQTT command reopens the window; `gemini gate on` overrides",
                     gemini_gate_verdict_name(verdict), gemini_gate_mode_name(gemini_gate_mode()),
                     who ? who : "?");
        }
    }
    return allow;
}

bool gemini_gate_is_open(void)
{
    return gemini_gate_allows(decide_now());
}

bool gemini_gate_refuse_early(const char *who)
{
    if (gemini_gate_is_open()) {
        return false;
    }
    return !gemini_gate_check(who);
}

static esp_err_t store(const char *key, bool is_u8, uint32_t value)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(GATE_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = is_u8 ? nvs_set_u8(handle, key, (uint8_t)value) : nvs_set_u32(handle, key, value);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

esp_err_t gemini_gate_set_mode(gemini_gate_mode_t mode)
{
    if (mode > GEMINI_GATE_OFF) {
        return ESP_ERR_INVALID_ARG;
    }
    const esp_err_t err = store(GATE_NVS_KEY_MODE, true, (uint32_t)mode);
    if (err == ESP_OK) {
        atomic_store(&s_mode, (int)mode);
    }
    return err;
}

esp_err_t gemini_gate_set_window_ms(uint32_t window_ms)
{
    if (window_ms == 0u || window_ms > GEMINI_GATE_WINDOW_MS_MAX) {
        return ESP_ERR_INVALID_ARG;
    }
    const esp_err_t err = store(GATE_NVS_KEY_WINDOW, false, window_ms);
    if (err == ESP_OK) {
        atomic_store(&s_window_ms, window_ms);
    }
    return err;
}
