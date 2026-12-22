/**
 * @file self_report.c
 * @brief Spoken self-introduction and status self-diagnostic. See the header.
 */

#include "self_report.h"

#include <inttypes.h>
#include <string.h>

#include "audio_player.h"
#include "buzzer.h"
#include "cliff_sensor.h"
#include "core_load.h"
#include "credentials_loader.h"
#include "dialogue_style.h"
#include "esp_app_desc.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "gemini_backend.h"
#include "gpio_expander.h"
#include "i2c_bus.h"
#include "led_controller.h"
#include "live_session.h"
#include "motor_controller.h"
#include "mqtt_logger.h"
#include "servo_controller.h"
#include "speech_queue.h"
#include "voice_persona.h"
#include "wifi_manager.h"

static const char *TAG = "self_report";

/* Written by the flag consumer, read by the monitor task; a single aligned
 * bool, so no lock. Quiet until feature_flags.c says otherwise. */
static volatile bool s_speech_enabled = false;

void self_report_set_speech(bool enabled)
{
    s_speech_enabled = enabled;
}

bool self_report_speech_enabled(void)
{
    return s_speech_enabled;
}

/* -------------------------------------------------------------------------- */
/* Task tuning                                                                 */
/* -------------------------------------------------------------------------- */

/* 8 KB, matching the planner task: this task calls gemini_backend_narrate(),
 * which opens an HTTPS/TLS connection (esp_http_client + mbedTLS + cJSON). The
 * TLS handshake alone needs several KB of stack — 4 KB overflowed (crash in the
 * self_report task the moment narration reached the handshake). */
#define STATUS_MONITOR_TASK_STACK_SIZE 8192U
#define STATUS_MONITOR_TASK_PRIORITY 2U
#define STATUS_MONITOR_TASK_CORE 1  //!< bursty + network-bound, like the planner

/** How often the monitor samples subsystem health. */
#define STATUS_POLL_MS 3000U

/** Minimum gap between spoken announcements — guards against chatter when a
 *  flaky link toggles repeatedly. */
#define ANNOUNCE_RATE_LIMIT_US (15 * 1000 * 1000)

/* -------------------------------------------------------------------------- */
/* Boot-recorded results                                                       */
/* -------------------------------------------------------------------------- */

/* Only the camera is stored: it has no live "is ready" accessor, so its boot
 * result is the sole source for camera_ok. The I2C bus and audio have live
 * accessors (i2c_bus_is_ready / audio_player_is_ready) that collect() reads, so
 * recording them here would be dead state — they are only logged. */
static bool s_camera_ok = false;

static TaskHandle_t s_monitor_task = NULL;

void self_report_note_init(self_report_subsystem_t subsystem, bool ok)
{
    if (subsystem == SELF_REPORT_SUBSYS_CAMERA) {
        s_camera_ok = ok;
    }
    ESP_LOGI(TAG, "init: subsystem=%d ok=%d", (int)subsystem, (int)ok);
}

/* -------------------------------------------------------------------------- */
/* Snapshot + facts                                                            */
/* -------------------------------------------------------------------------- */

void self_report_collect(robocar_status_t *out)
{
    if (!out) {
        return;
    }
    memset(out, 0, sizeof(*out));

    /* Boot-recorded (the camera has no live "is ready" accessor). */
    out->camera_ok = s_camera_ok;

    /* Live accessors — authoritative, and what makes change-detection work.
     * Every peripheral has one, so nothing here is a cached boot result that
     * could disagree with the hardware. */
    out->i2c_bus_ok = i2c_bus_is_ready();
    out->motors_ok = motor_is_initialized();
    out->leds_ok = led_is_initialized();
    out->servos_ok = servo_is_initialized();
    out->buzzer_ok = buzzer_is_initialized();
    out->audio_ok = audio_player_is_ready();
    out->mcp23017_present = gpio_expander_available();
    out->cliff_sensors_ok = cliff_sensor_available();
    out->wifi_up = wifi_is_connected();

    const char *key = get_gemini_api_key();
    out->key_present = (key != NULL && key[0] != '\0');
    out->key_state = gemini_key_state_get();

    /* The same rule the dispatcher applies, so the published line cannot
     * claim a mode the command topic is not actually in. */
    out->mqtt_access =
        mqtt_command_access_for_credentials(get_mqtt_username(), get_mqtt_password());

    out->live_mode = live_session_mode();
    live_session_stats(&out->live_sessions, &out->live_failures, NULL, NULL);

    /* The network in use, which need not be the newest known one (#848). */
    strlcpy(out->ssid, wifi_target_ssid(), sizeof(out->ssid));

    const esp_app_desc_t *desc = esp_app_get_description();
    strlcpy(out->version, (desc != NULL) ? desc->version : "?", sizeof(out->version));
}

bool self_report_voice_able(const robocar_status_t *status)
{
    return status != NULL && status->wifi_up && status->key_present && status->audio_ok;
}

/** gemini_key word: absent, or what the last response said about the key.
 *  An untested or accepted key both read "present". */
static const char *key_word(const robocar_status_t *status)
{
    if (!status->key_present) {
        return "absent";
    }
    switch (status->key_state) {
        case GEMINI_KEY_REJECTED:
            return "rejected";
        case GEMINI_KEY_EXHAUSTED:
            return "exhausted";
        default:
            return "present";
    }
}

/** Required-subsystem state word: fault reads differently from "ok". */
static const char *req_state(bool ok)
{
    return ok ? "ok" : "not-responding";
}

/** Longest i2c_state() output: "degraded(motors,leds,servos)" plus NUL. */
#define I2C_STATE_MAX 32

/**
 * @brief Render the I2C peripheral group as one state word.
 *
 * Three outcomes, and the distinction matters to whoever reads the line:
 *   - "not-responding"      — no bus at all (a bare board, or a bus fault).
 *   - "ok"                  — bus up, every peripheral behind it up.
 *   - "degraded(motors,..)" — bus up, these peripherals did not initialise.
 *
 * The bus-down wording is deliberately unchanged: the persona's spoken fault
 * line keys off i2c_bus_ok, and a bare board has always read exactly this.
 */
static void i2c_state(const robocar_status_t *s, char *buf, size_t len)
{
    if (!s->i2c_bus_ok) {
        strlcpy(buf, req_state(false), len);
        return;
    }
    if (s->motors_ok && s->leds_ok && s->servos_ok) {
        strlcpy(buf, "ok", len);
        return;
    }

    /* Fixed order so two consecutive facts lines diff cleanly. */
    strlcpy(buf, "degraded(", len);
    const char *sep = "";
    if (!s->motors_ok) {
        strlcat(buf, "motors", len);
        sep = ",";
    }
    if (!s->leds_ok) {
        strlcat(buf, sep, len);
        strlcat(buf, "leds", len);
        sep = ",";
    }
    if (!s->servos_ok) {
        strlcat(buf, sep, len);
        strlcat(buf, "servos", len);
    }
    strlcat(buf, ")", len);
}

size_t self_report_format_facts(const robocar_status_t *status, char *buf, size_t len)
{
    if (!buf || len == 0) {
        return 0;
    }
    if (!status) {
        buf[0] = '\0';
        return 0;
    }

    char i2c[I2C_STATE_MAX];
    i2c_state(status, i2c, sizeof(i2c));

    /* The buzzer gets its own key rather than joining the degraded list: it is
     * on a dedicated GPIO, so a dead buzzer says nothing about the I2C bus and
     * a dead bus says nothing about the buzzer. */
    int n = snprintf(
        buf, len,
        "robot=robocar version=%s wifi=%s ssid=%s camera=%s i2c_peripherals=%s "
        "audio=%s mcp23017=%s cliff=%s gemini_key=%s buzzer=%s mqtt_commands=%s "
        "live=%s live_sessions=%" PRIu32 " live_failures=%" PRIu32,
        status->version, req_state(status->wifi_up), status->ssid[0] ? status->ssid : "none",
        req_state(status->camera_ok), i2c, req_state(status->audio_ok),
        status->mcp23017_present ? "present" : "absent(optional)",
        status->cliff_sensors_ok ? "present" : "absent", key_word(status),
        req_state(status->buzzer_ok), mqtt_command_access_name(status->mqtt_access),
        live_mode_name(status->live_mode), status->live_sessions, status->live_failures);

    if (n < 0) {
        buf[0] = '\0';
        return 0;
    }
    return (size_t)n < len ? (size_t)n : len - 1;
}

/* -------------------------------------------------------------------------- */
/* Change detection                                                            */
/* -------------------------------------------------------------------------- */

/** FNV-1a over the health booleans + ssid. A change in any one flips it. */
uint32_t self_report_health_signature(const robocar_status_t *s)
{
    uint32_t h = 2166136261u;
#define MIX_BYTE(b)        \
    do {                   \
        h ^= (uint8_t)(b); \
        h *= 16777619u;    \
    } while (0)
    MIX_BYTE(s->wifi_up);
    MIX_BYTE(s->camera_ok);
    MIX_BYTE(s->i2c_bus_ok);
    MIX_BYTE(s->motors_ok);
    MIX_BYTE(s->leds_ok);
    MIX_BYTE(s->servos_ok);
    MIX_BYTE(s->buzzer_ok);
    MIX_BYTE(s->mcp23017_present);
    MIX_BYTE(s->cliff_sensors_ok);
    MIX_BYTE(s->audio_ok);
    /* The key as the listener hears it (key_word()), not the raw state: an
     * untested and an accepted key both read "present", so the first HTTP 200
     * moving UNTESTED to OK must not trigger a re-announcement that says
     * nothing new. A rejected or exhausted key still changes the word. */
    for (const char *p = key_word(s); *p != '\0'; ++p) {
        MIX_BYTE(*p);
    }
    for (const char *p = s->ssid; *p != '\0'; ++p) {
        MIX_BYTE(*p);
    }
#undef MIX_BYTE
    return h;
}

/* -------------------------------------------------------------------------- */
/* Template fallback                                                           */
/* -------------------------------------------------------------------------- */

/* Spoken when the Gemini text call fails. Deliberately plain; truncated to the
 * speech buffer. Names only what is wrong so a healthy robot stays brief. */
static void template_line(const robocar_status_t *s, char *out, size_t len)
{
    /* Wording and subsystem names come from the active persona: this line is
     * spoken exactly when the narrate call failed, and a hardcoded English
     * sentence there would break character precisely when the robot is already
     * degraded. The opener is drawn rather than fixed — an API outage lasts
     * many announcements, and one canned sentence repeated through all of them
     * is the most conspicuous repetition the robot can produce. */
    const voice_persona_t *persona = voice_persona_get();

    char faults[160];
    faults[0] = '\0';
    if (!s->wifi_up) {
        strlcat(faults, persona->fault_wifi, sizeof(faults));
    }
    if (!s->camera_ok) {
        strlcat(faults, persona->fault_camera, sizeof(faults));
    }
    /* One spoken phrase covers both "no bus" and "bus up, motors did not
     * initialise" — from outside the robot the symptom is identical, and the
     * persona has no separate wording for the LEDs, servos or buzzer. The
     * per-peripheral breakdown lives in the logged/published facts line, which
     * is where somebody diagnosing the board is actually looking. */
    if (!s->i2c_bus_ok || !s->motors_ok) {
        strlcat(faults, persona->fault_motors, sizeof(faults));
    }
    if (!s->audio_ok) {
        strlcat(faults, persona->fault_audio, sizeof(faults));
    }

    if (faults[0] == '\0') {
        const char *ok = dialogue_style_pick(&persona->fallback_ok, DIALOGUE_SLOT_FALLBACK);
        strlcpy(out, ok ? ok : "", len);
    } else {
        const char *prefix = dialogue_style_pick(&persona->fallback_prefix, DIALOGUE_SLOT_FALLBACK);
        snprintf(out, len, "%s%s%s", prefix ? prefix : "", faults, persona->fallback_suffix);
    }
}

/* -------------------------------------------------------------------------- */
/* Narrate + post                                                              */
/* -------------------------------------------------------------------------- */

static void narrate_and_post(const robocar_status_t *status, const char *facts, bool is_update)
{
    char line[SPEECH_TEXT_MAX];
    line[0] = '\0';

    esp_err_t ret = gemini_backend_narrate(facts, is_update, line, sizeof(line));
    if (ret != ESP_OK || line[0] == '\0') {
        ESP_LOGW(TAG, "narrate failed (%s) — speaking template line", esp_err_to_name(ret));
        template_line(status, line, sizeof(line));
    }

    esp_err_t sp = speech_queue_post(line);
    if (sp == ESP_OK) {
        /* Only once the line is actually queued: a dropped line is never heard,
         * so telling the next prompt to avoid its opening would spend the
         * avoid-list on phrasing nobody has had to sit through. */
        dialogue_style_note_spoken(line);
        ESP_LOGI(TAG, "self-report%s: \"%s\"", is_update ? " (update)" : "", line);
    } else if (sp == ESP_ERR_NO_MEM) {
        ESP_LOGD(TAG, "speech queue full — dropped self-report: \"%s\"", line);
    } else {
        ESP_LOGW(TAG, "speech_queue_post failed: %s", esp_err_to_name(sp));
    }
}

/* -------------------------------------------------------------------------- */
/* Monitor task                                                                */
/* -------------------------------------------------------------------------- */

static void status_monitor_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "status monitor started on core %d, poll %u ms", xPortGetCoreID(),
             (unsigned)STATUS_POLL_MS);

    robocar_status_t status;
    char facts[SELF_REPORT_FACTS_MAX];

    bool announced = false;       /* has the first announcement fired? */
    uint32_t announced_sig = 0;   /* signature of the last spoken state */
    uint32_t pending_sig = 0;     /* a change seen once, awaiting confirm */
    bool have_pending = false;    /* one-cycle debounce armed */
    int64_t last_announce_us = 0; /* for the rate limit */
    uint32_t heap_cycles = 0;     /* polls since boot, for the heap line */

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(STATUS_POLL_MS));

        self_report_collect(&status);
        const uint32_t sig = self_report_health_signature(&status);

        /* The diagnostic is always logged (and published) so it is observable
         * even while the robot cannot talk. */
        self_report_format_facts(&status, facts, sizeof(facts));
        ESP_LOGI(TAG, "status: %s", facts);
        core_load_log(); /* empty unless CONFIG_ROBOCAR_CORE_LOAD_LOG */
        if (++heap_cycles % 5u == 0u) {
            /* Internal RAM is the scarce pool (#1312): log it every 15 s so a
             * shortage is visible before a request fails on it. */
            ESP_LOGI(
                TAG, "heap: internal free=%u min=%u largest=%u, dma free=%u largest=%u",
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA),
                (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA));
        }
        if (mqtt_logger_is_connected()) {
            mqtt_logger_publish_status(facts);
        }

        if (!s_speech_enabled || !self_report_voice_able(&status)) {
            /* Silenced, or not able to speak yet. Drop any armed change so we
             * don't fire a stale "update" the instant voice comes up — the
             * first-announce path already covers "here is my status" then. */
            have_pending = false;
            continue;
        }

        const int64_t now = esp_timer_get_time();

        /* First announcement, the moment the robot becomes voice-able. */
        if (!announced) {
            narrate_and_post(&status, facts, false);
            announced = true;
            announced_sig = sig;
            last_announce_us = now;
            have_pending = false;
            continue;
        }

        /* Re-announce on health change: debounce one cycle, then rate-limit. */
        if (sig != announced_sig) {
            if (!have_pending || pending_sig != sig) {
                pending_sig = sig;
                have_pending = true;
                continue;  // confirm it is stable next cycle
            }
            if (now - last_announce_us < ANNOUNCE_RATE_LIMIT_US) {
                continue;  // stable, but too soon — retry next cycle
            }
            narrate_and_post(&status, facts, true);
            announced_sig = sig;
            last_announce_us = now;
            have_pending = false;
        } else {
            have_pending = false;  // reverted before it could be confirmed
        }
    }
}

esp_err_t self_report_start(void)
{
    if (s_monitor_task != NULL) {
        return ESP_OK;
    }

    BaseType_t ok = xTaskCreatePinnedToCore(
        status_monitor_task, "self_report", STATUS_MONITOR_TASK_STACK_SIZE, NULL,
        STATUS_MONITOR_TASK_PRIORITY, &s_monitor_task, STATUS_MONITOR_TASK_CORE);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "failed to create status monitor task");
        return ESP_FAIL;
    }
    return ESP_OK;
}
