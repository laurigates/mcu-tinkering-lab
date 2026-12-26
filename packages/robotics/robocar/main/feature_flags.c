/**
 * @file feature_flags.c
 * @brief OFREP client setup, the flag consumers and the `flags` command
 *        (see feature_flags.h).
 */
#include "feature_flags.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "audio_player.h"
#include "auto_volume.h"
#include "dialogue_style.h"
#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "feature_flags_core.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "idle_gaze.h"
#include "live_session.h"
#include "model_select.h"
#include "nvs.h"
#include "ofrep_client.h"
#include "pin_config.h"
#include "plan_activity.h"
#include "plan_budget.h"
#include "scene_change.h"
#include "sdkconfig.h"
#include "self_report.h"
#include "speech_budget.h"
#include "speech_trigger.h"
#include "toy_greet_core.h"
#include "voice_budget.h"
#include "voice_fx_core.h"
#include "voice_turn.h"

static const char *TAG = "flags";

#define FLAGS_NVS_NAMESPACE "flags"
#define FLAGS_NVS_KEY_URL "url"

/* The build's boot default (ADR-032), the same one live_session.c starts
 * from; a bool Kconfig symbol set to n is left undefined. */
#ifdef CONFIG_ROBOCAR_VOICE_LIVE_AT_BOOT
#define VOICE_LIVE_AT_BOOT_DEFAULT true
#else
#define VOICE_LIVE_AT_BOOT_DEFAULT false
#endif

#ifdef CONFIG_ROBOCAR_SELF_REPORT_SPEECH
#define SELF_REPORT_SPEECH_DEFAULT true
#else
#define SELF_REPORT_SPEECH_DEFAULT false
#endif

#if defined(CONFIG_ROBOCAR_TOY_GREETINGS_BANTER)
#define TOY_GREETINGS_DEFAULT TOY_MODE_BANTER
#elif defined(CONFIG_ROBOCAR_TOY_GREETINGS_GREET)
#define TOY_GREETINGS_DEFAULT TOY_MODE_GREET
#else
#define TOY_GREETINGS_DEFAULT TOY_MODE_OFF
#endif

#ifdef CONFIG_ROBOCAR_VOICE_FX
#define VOICE_FX_FLAG_DEFAULT true
#else
#define VOICE_FX_FLAG_DEFAULT false
#endif

static char s_url[FEATURE_FLAGS_URL_MAX];
static const char *s_url_source = "none";
static char s_targeting_key[24];
static bool s_started;
static feature_flag_latch_t s_voice_live_latch;
static feature_flag_latch_t s_self_report_latch;
static feature_flag_int_latch_t s_toy_latch;

/* ------------------------------------------------------------- tunables */

/* Each setter is the one its console command calls, so a flag and the
 * console set the same thing; the console wins until the flag changes. The
 * pair setters read the other half back, as the console does. */

static void set_speech_gap_s(int32_t v)
{
    uint8_t max_per = 0;
    uint32_t window_ms = 0;
    speech_budget_get(NULL, &max_per, &window_ms);
    speech_budget_configure((uint32_t)v * 1000u, max_per, window_ms);
}

static void set_speech_max_per_window(int32_t v)
{
    uint32_t gap_ms = 0;
    uint32_t window_ms = 0;
    speech_budget_get(&gap_ms, NULL, &window_ms);
    speech_budget_configure(gap_ms, (uint8_t)v, window_ms);
}

static void set_speech_window_s(int32_t v)
{
    uint32_t gap_ms = 0;
    uint8_t max_per = 0;
    speech_budget_get(&gap_ms, &max_per, NULL);
    speech_budget_configure(gap_ms, max_per, (uint32_t)v * 1000u);
}

static void set_repeat_pct(int32_t v)
{
    dialogue_style_set_repeat_pct((uint8_t)v);
}

static void set_live_idle_s(int32_t v)
{
    live_session_configure((uint32_t)v * 1000u, 0);
}

static void set_live_max_s(int32_t v)
{
    live_session_configure(0, (uint32_t)v * 1000u);
}

static void set_endpoint_silence_ms(int32_t v)
{
    uint8_t margin = 0;
    voice_turn_get_endpoint(NULL, &margin, NULL, NULL);
    voice_turn_set_endpoint((uint32_t)v, margin);
}

static void set_endpoint_margin_db(int32_t v)
{
    uint32_t silence = 0;
    voice_turn_get_endpoint(&silence, NULL, NULL, NULL);
    voice_turn_set_endpoint(silence, (uint8_t)v);
}

static void set_trigger_share_pct(int32_t v)
{
    speech_trigger_set_share_pct((uint8_t)v);
}

static void set_trigger_margin_db(int32_t v)
{
    speech_trigger_set_margin_db((uint8_t)v);
}

static void set_trigger_sustain_ms(int32_t v)
{
    speech_trigger_set_sustain_ms((uint32_t)v);
}

static void set_plan_wake_scene(int32_t v)
{
    uint8_t range = 0;
    plan_activity_get(NULL, &range);
    plan_activity_configure((uint8_t)v, range);
}

static void set_plan_wake_range_cm(int32_t v)
{
    uint8_t scene = 0;
    plan_activity_get(&scene, NULL);
    plan_activity_configure(scene, (uint8_t)v);
}

static void set_voice_scene(int32_t v)
{
    scene_change_set_threshold((uint8_t)v);
}

static void set_volume_pct(int32_t v)
{
    auto_volume_set_base((uint8_t)v);
}

static void set_volume_max_pct(int32_t v)
{
    auto_volume_set_max((uint8_t)v);
}

static void set_fx_body(int32_t v)
{
    if (!voice_fx_set_body_ms(audio_player_fx(), (float)v / 10.0f)) {
        ESP_LOGW(TAG, "voice-fx-body=%" PRId32 " refused at this sample rate", v);
    }
}

static void set_fx_metal(int32_t v)
{
    (void)voice_fx_set_feedback(audio_player_fx(), (float)v / 100.0f);
}

static void set_fx_drive(int32_t v)
{
    (void)voice_fx_set_drive(audio_player_fx(), (float)v / 100.0f);
}

static void set_gaze_min_ms(int32_t v)
{
    uint32_t hi = 0;
    idle_gaze_get_dwell_ms(NULL, &hi);
    idle_gaze_set_dwell_ms((uint32_t)v, hi);
}

static void set_gaze_max_ms(int32_t v)
{
    uint32_t lo = 0;
    idle_gaze_get_dwell_ms(&lo, NULL);
    idle_gaze_set_dwell_ms(lo, (uint32_t)v);
}

static void set_plan_max_requests(int32_t v)
{
    uint32_t tokens = 0;
    plan_budget_get(NULL, &tokens);
    plan_budget_configure((uint32_t)v, tokens);
}

static void set_plan_max_tokens(int32_t v)
{
    uint32_t requests = 0;
    plan_budget_get(&requests, NULL);
    plan_budget_configure(requests, (uint32_t)v);
}

static void set_voice_max_requests(int32_t v)
{
    voice_budget_configure_ceiling((uint32_t)v);
}

typedef struct {
    feature_flag_int_spec_t spec;
    void (*apply)(int32_t value);
} int_flag_t;

/* Ranges are the console's. Nothing here moves the robot: the reflexes, motor
 * output and the attended window take no flag. The three fuses are
 * tighten-only, so a flag can lower a ceiling but never raise or remove it. */
static const int_flag_t k_int_flags[] = {
    {{"speech-min-gap-s", CONFIG_ROBOCAR_SPEECH_MIN_GAP_S, 0, 600, false}, set_speech_gap_s},
    {{"speech-max-per-window", CONFIG_ROBOCAR_SPEECH_MAX_PER_WINDOW, 0, SPEECH_BUDGET_HISTORY,
      false},
     set_speech_max_per_window},
    {{"speech-window-s", CONFIG_ROBOCAR_SPEECH_WINDOW_S, 10, 3600, false}, set_speech_window_s},
    {{"dialogue-repeat-pct", CONFIG_ROBOCAR_DIALOGUE_REPEAT_PCT, 1, 100, false}, set_repeat_pct},
    {{"live-idle-s", CONFIG_ROBOCAR_LIVE_IDLE_S, 2, 120, false}, set_live_idle_s},
    {{"live-max-s", CONFIG_ROBOCAR_LIVE_MAX_S, 30, 540, false}, set_live_max_s},
    {{"endpoint-silence-ms", CONFIG_ROBOCAR_ENDPOINT_SILENCE_MS, 100, 5000, false},
     set_endpoint_silence_ms},
    {{"endpoint-margin-db", CONFIG_ROBOCAR_ENDPOINT_MARGIN_DB, 0, 40, false},
     set_endpoint_margin_db},
    {{"trigger-share-pct", CONFIG_ROBOCAR_TRIGGER_SHARE_PCT, 0, 100, false}, set_trigger_share_pct},
    {{"trigger-margin-db", CONFIG_ROBOCAR_TRIGGER_MARGIN_DB, 0, 40, false}, set_trigger_margin_db},
    {{"trigger-sustain-ms", CONFIG_ROBOCAR_TRIGGER_SUSTAIN_MS, 0, 2000, false},
     set_trigger_sustain_ms},
    {{"plan-wake-scene", CONFIG_ROBOCAR_PLAN_WAKE_SCENE, 0, 255, false}, set_plan_wake_scene},
    {{"plan-wake-range-cm", CONFIG_ROBOCAR_PLAN_WAKE_RANGE_CM, 0, 255, false},
     set_plan_wake_range_cm},
    {{"voice-scene-threshold", CONFIG_ROBOCAR_VOICE_SCENE_THRESHOLD, 0, 255, false},
     set_voice_scene},
    {{"voice-volume-pct", CONFIG_ROBOCAR_VOICE_VOLUME_PCT, 0, AUDIO_VOLUME_PCT_MAX, false},
     set_volume_pct},
    {{"voice-volume-max-pct", CONFIG_ROBOCAR_VOICE_VOLUME_MAX_PCT, 0, AUDIO_VOLUME_PCT_MAX, false},
     set_volume_max_pct},
    {{"voice-fx-body", CONFIG_ROBOCAR_VOICE_FX_BODY, 10, 200, false}, set_fx_body},
    {{"voice-fx-metal", CONFIG_ROBOCAR_VOICE_FX_METAL, 0, 85, false}, set_fx_metal},
    {{"voice-fx-drive", CONFIG_ROBOCAR_VOICE_FX_DRIVE, 10, 400, false}, set_fx_drive},
    {{"gaze-dwell-min-ms", CONFIG_ROBOCAR_GAZE_DWELL_MIN_MS, 500, 60000, false}, set_gaze_min_ms},
    {{"gaze-dwell-max-ms", CONFIG_ROBOCAR_GAZE_DWELL_MAX_MS, 500, 60000, false}, set_gaze_max_ms},
    {{"plan-max-requests", CONFIG_ROBOCAR_PLAN_MAX_REQUESTS, 1, 1000000, true},
     set_plan_max_requests},
    {{"plan-max-tokens", CONFIG_ROBOCAR_PLAN_MAX_TOKENS, 1, 2000000000, true}, set_plan_max_tokens},
    {{"voice-max-requests", CONFIG_ROBOCAR_VOICE_MAX_REQUESTS, 1, 1000000, true},
     set_voice_max_requests},
};
#define INT_FLAGS (sizeof(k_int_flags) / sizeof(k_int_flags[0]))

typedef struct {
    feature_flag_int_latch_t latch;
    bool rejected; /**< the flag's last value was out of range */
    bool from_flag;
} int_flag_state_t;

static int_flag_state_t s_int_state[INT_FLAGS];
static feature_flag_latch_t s_fx_latch;
static feature_flag_int_latch_t s_toy_voice_latch;
/* The tunables wait for feature_flags_apply_tunables(): their subsystems
 * initialise after feature_flags_init() and would reset them. */
static bool s_tunables_ready;
static SemaphoreHandle_t s_apply_mutex;

/* ------------------------------------------------------------- consumers */

/** toy-greetings: an unknown variant reads as the Kconfig default. */
static void apply_toy_greetings(void)
{
    char value[16];
    const bool found = ofrep_client_get_string(
        FEATURE_FLAG_TOY_GREETINGS, toy_mode_name(TOY_GREETINGS_DEFAULT), value, sizeof(value));
    toy_mode_t mode = TOY_GREETINGS_DEFAULT;
    const bool known = toy_mode_from_name(value, &mode);
    if (found && !known) {
        ESP_LOGW(TAG, "%s=\"%s\" is not off|greet|banter — %s", FEATURE_FLAG_TOY_GREETINGS, value,
                 toy_mode_name(TOY_GREETINGS_DEFAULT));
    }
    if (!feature_flag_int_latch_update(&s_toy_latch, (int)mode)) {
        return;
    }
    toy_source_t source = TOY_SOURCE_DEFAULT;
    if (found && known) {
        ofrep_client_status_t st;
        ofrep_client_get_status(&st);
        source = st.source == OFREP_SOURCE_SERVER  ? TOY_SOURCE_REMOTE
                 : st.source == OFREP_SOURCE_CACHE ? TOY_SOURCE_CACHE
                                                   : TOY_SOURCE_DEFAULT;
    }
    toy_greet_set_mode(mode, source);
    ESP_LOGI(TAG, "%s=%s (%s)", FEATURE_FLAG_TOY_GREETINGS, toy_mode_name(mode),
             toy_source_name(source));
}

/* A value no flag carries comes back as this, so "missing" and "out of
 * range" can be told apart. */
#define INT_FLAG_MISSING INT64_MIN

static void apply_int_flags(void)
{
    for (size_t i = 0; i < INT_FLAGS; i++) {
        const int_flag_t *f = &k_int_flags[i];
        int_flag_state_t *st = &s_int_state[i];
        const int64_t raw = ofrep_client_get_int(f->spec.key, INT_FLAG_MISSING);
        const bool found = raw != INT_FLAG_MISSING;
        bool rejected = false;
        const int32_t v = feature_flag_int_resolve(&f->spec, found, raw, &rejected);
        if (rejected && !st->rejected) {
            int32_t lo = 0;
            int32_t hi = 0;
            feature_flag_int_range(&f->spec, &lo, &hi);
            ESP_LOGW(TAG, "%s=%" PRId64 " is outside %" PRId32 "..%" PRId32 " — %" PRId32,
                     f->spec.key, raw, lo, hi, f->spec.def);
        }
        st->rejected = rejected;
        if (!feature_flag_int_latch_update(&st->latch, (int)v)) {
            continue;
        }
        st->from_flag = found && !rejected;
        f->apply(v);
        if (st->from_flag || v != f->spec.def) {
            ESP_LOGI(TAG, "%s=%" PRId32 " (%s)", f->spec.key, v,
                     st->from_flag ? "flag" : "default");
        }
    }
}

static void apply_toy_voice(void)
{
    char value[24];
    const bool found = ofrep_client_get_string(FEATURE_FLAG_TOY_VOICE, CONFIG_ROBOCAR_TOY_VOICE,
                                               value, sizeof(value));
    if (!toy_greet_voice_known(value)) {
        ESP_LOGW(TAG, "%s=\"%s\" is not a prebuilt voice — %s", FEATURE_FLAG_TOY_VOICE, value,
                 found ? CONFIG_ROBOCAR_TOY_VOICE : TOY_VOICE_DEFAULT);
        snprintf(value, sizeof(value), "%s",
                 found && toy_greet_voice_known(CONFIG_ROBOCAR_TOY_VOICE) ? CONFIG_ROBOCAR_TOY_VOICE
                                                                          : TOY_VOICE_DEFAULT);
    }
    /* The latch keys on the name's hash: a changed name is applied once. */
    int h = 0;
    for (const char *p = value; *p != '\0'; p++) {
        h = h * 31 + *p;
    }
    if (feature_flag_int_latch_update(&s_toy_voice_latch, h)) {
        toy_greet_set_toy_voice(value);
        ESP_LOGI(TAG, "%s=%s", FEATURE_FLAG_TOY_VOICE, value);
    }
}

/* Not gated on s_tunables_ready: model_select is ready at any time, and the
 * planner, TTS and voice tasks should start on the flagged ids. An invalid
 * id reads as none (the build's id). */
static void apply_models(void)
{
    for (int r = 0; r < MODEL_ROLE_COUNT; r++) {
        char id[MODEL_ID_MAX + 1];
        const bool found =
            ofrep_client_get_string(model_role_flag((model_role_t)r), "", id, sizeof(id));
        if (found && id[0] != '\0' && !model_id_valid(id)) {
            ESP_LOGW(TAG, "%s=\"%s\" is not a model id — the build's",
                     model_role_flag((model_role_t)r), id);
        }
        model_select_set_flag((model_role_t)r, found ? id : NULL);
    }
}

static void apply_tunables(void)
{
    apply_int_flags();
    apply_toy_voice();
    const bool fx = ofrep_client_get_bool(FEATURE_FLAG_VOICE_FX, VOICE_FX_FLAG_DEFAULT);
    if (feature_flag_latch_update(&s_fx_latch, fx)) {
        voice_fx_set_enabled(audio_player_fx(), fx);
    }
}

/* On the ofrep task (and once from ofrep_client_start()). */
static void apply_flags(void *ctx)
{
    (void)ctx;
    if (s_apply_mutex != NULL) {
        xSemaphoreTake(s_apply_mutex, portMAX_DELAY);
    }
    apply_models();
    if (s_tunables_ready) {
        apply_tunables();
    }
    if (s_apply_mutex != NULL) {
        xSemaphoreGive(s_apply_mutex);
    }
    apply_toy_greetings();
    const bool live =
        ofrep_client_get_bool(FEATURE_FLAG_VOICE_LIVE_AT_BOOT, VOICE_LIVE_AT_BOOT_DEFAULT);
    if (feature_flag_latch_update(&s_voice_live_latch, live)) {
        live_session_set_enabled(live);
        ESP_LOGI(TAG, "%s=%s — hands-free turns %s", FEATURE_FLAG_VOICE_LIVE_AT_BOOT,
                 live ? "true" : "false", live ? "open Live sessions" : "use the voice turn");
    }
    const bool speech =
        ofrep_client_get_bool(FEATURE_FLAG_SELF_REPORT_SPEECH, SELF_REPORT_SPEECH_DEFAULT);
    if (feature_flag_latch_update(&s_self_report_latch, speech)) {
        self_report_set_speech(speech);
        ESP_LOGI(TAG, "%s=%s — self-report %s", FEATURE_FLAG_SELF_REPORT_SPEECH,
                 speech ? "true" : "false", speech ? "speaks" : "stays quiet");
    }
}

/* ------------------------------------------------------------------ setup */

static void load_url(void)
{
    nvs_handle_t h;
    if (nvs_open(FLAGS_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        size_t len = sizeof(s_url);
        if (nvs_get_str(h, FLAGS_NVS_KEY_URL, s_url, &len) == ESP_OK &&
            feature_flags_url_valid(s_url)) {
            s_url_source = "nvs";
        } else {
            s_url[0] = '\0';
        }
        nvs_close(h);
    }
    if (s_url[0] == '\0' && feature_flags_url_valid(CONFIG_ROBOCAR_FLAGS_URL)) {
        snprintf(s_url, sizeof(s_url), "%s", CONFIG_ROBOCAR_FLAGS_URL);
        s_url_source = "build";
    }
}

void feature_flags_apply_tunables(void)
{
    if (s_apply_mutex == NULL) {
        s_apply_mutex = xSemaphoreCreateMutex();
    }
    xSemaphoreTake(s_apply_mutex, portMAX_DELAY);
    s_tunables_ready = true;
    apply_tunables();
    xSemaphoreGive(s_apply_mutex);
}

esp_err_t feature_flags_init(void)
{
    if (s_apply_mutex == NULL) {
        s_apply_mutex = xSemaphoreCreateMutex();
    }
    /* The build defaults hold when no client runs; a cached or served value
     * replaces them through apply_flags(). */
    self_report_set_speech(SELF_REPORT_SPEECH_DEFAULT);
    toy_greet_set_mode(TOY_GREETINGS_DEFAULT, TOY_SOURCE_DEFAULT);
    load_url();
    if (s_url[0] == '\0') {
        ESP_LOGI(TAG, "no flagd URL (`flags url <uri>`) — Kconfig defaults");
        return ESP_ERR_NOT_FOUND;
    }

    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    snprintf(s_targeting_key, sizeof(s_targeting_key), "robocar-%02x%02x%02x", mac[3], mac[4],
             mac[5]);
    /* Part of the cache identity: an OTA to another version re-evaluates
     * before trusting the cache, since targeting may key on it. */
    const ofrep_attr_t attrs[] = {
        {"device", "robocar"},
        {"version", esp_app_get_description()->version},
    };
    const ofrep_client_config_t cfg = {
        .base_url = s_url,
        .targeting_key = s_targeting_key,
        .attrs = attrs,
        .attr_count = sizeof(attrs) / sizeof(attrs[0]),
        .poll_interval_ms = (uint32_t)CONFIG_ROBOCAR_FLAGS_POLL_S * 1000u,
        .on_change = apply_flags,
    };
    const esp_err_t err = ofrep_client_start(&cfg);
    s_started = err == ESP_OK;
    return err;
}

void feature_flags_link_up(void)
{
    if (s_started) {
        ofrep_client_refresh();
    }
}

/* ---------------------------------------------------------------- console */

static void print_status(void)
{
    printf("flags: url %s (%s), targetingKey %s\n", s_url[0] ? s_url : "-", s_url_source,
           s_targeting_key[0] ? s_targeting_key : "-");
    printf("  %s in effect: %s (%s)\n", FEATURE_FLAG_TOY_GREETINGS, toy_mode_name(toy_greet_mode()),
           toy_source_name(toy_greet_source()));
    model_select_print();
    printf("  tunables as last applied (a console command overrides until the flag changes):\n");
    for (size_t i = 0; i < INT_FLAGS; i++) {
        const int_flag_state_t *st = &s_int_state[i];
        printf("    %-22s %" PRId32 "%s%s\n", k_int_flags[i].spec.key,
               st->latch.applied ? (int32_t)st->latch.value : k_int_flags[i].spec.def,
               st->from_flag ? " (flag)" : " (default)",
               st->rejected ? ", flag value out of range" : "");
    }
    if (!s_started) {
        printf("  client not running — every flag at its Kconfig default\n");
        return;
    }
    ofrep_client_status_t st;
    ofrep_client_get_status(&st);
    const int64_t now = esp_timer_get_time() / 1000;
    printf("  source %s, last HTTP %d, %u failures in a row, next fetch in %u s\n",
           ofrep_client_source_name(st.source), st.last_status, (unsigned)st.failures,
           (unsigned)(st.next_fetch_in_ms / 1000));
    if (st.last_success_ms > 0) {
        printf("  last success %" PRId64 " s ago, etag %s\n", (now - st.last_success_ms) / 1000,
               st.etag[0] ? st.etag : "-");
    }
    printf("  %u flags (%u left out):\n", (unsigned)st.flag_count, (unsigned)st.skipped);
    ofrep_flag_t f;
    for (size_t i = 0; ofrep_client_flag_at(i, &f); i++) {
        switch (f.type) {
            case OFREP_TYPE_BOOL:
                printf("    %s = %s", f.key, f.b ? "true" : "false");
                break;
            case OFREP_TYPE_INT:
                printf("    %s = %" PRId64, f.key, f.i);
                break;
            case OFREP_TYPE_FLOAT:
                printf("    %s = %g", f.key, f.f);
                break;
            case OFREP_TYPE_STRING:
            default:
                printf("    %s = \"%s\"", f.key, f.s);
                break;
        }
        if (f.variant[0] != '\0') {
            printf(" (%s)", f.variant);
        }
        printf("\n");
    }
}

static esp_err_t save_url(const char *url)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(FLAGS_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    err =
        url != NULL ? nvs_set_str(h, FLAGS_NVS_KEY_URL, url) : nvs_erase_key(h, FLAGS_NVS_KEY_URL);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        err = ESP_OK; /* clearing what was never set */
    }
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

void feature_flags_console(const char *line)
{
    char op[8] = {0};
    char arg[FEATURE_FLAGS_URL_MAX] = {0};
    char extra[2] = {0};
    const int n = sscanf(line, "flags %7s %127s %1s", op, arg, extra);

    if (n <= 0) {
        print_status();
        return;
    }
    if (strcmp(op, "refresh") == 0 && n == 1) {
        if (s_started) {
            ofrep_client_refresh();
            printf("flags: fetching now (a server's Retry-After still applies)\n");
        } else {
            printf("flags: client not running — set `flags url <uri>` and reboot\n");
        }
        return;
    }
    if (strcmp(op, "url") == 0 && n == 2) {
        const bool clear = strcmp(arg, "clear") == 0;
        if (!clear && !feature_flags_url_valid(arg)) {
            printf("flags: not an http(s) origin: %s (e.g. http://flagd.lan:8016)\n", arg);
            return;
        }
        const esp_err_t err = save_url(clear ? NULL : arg);
        if (err == ESP_OK) {
            printf("flags: url %s — reboot to apply\n",
                   clear ? "cleared from NVS" : "saved to NVS");
        } else {
            printf("flags: saving FAILED (%s)\n", esp_err_to_name(err));
        }
        return;
    }
    printf(
        "flags: usage: flags | flags refresh | flags url <http://host:8016> | flags url clear\n");
}
