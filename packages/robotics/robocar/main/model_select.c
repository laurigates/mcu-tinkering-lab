/**
 * @file model_select.c
 * @brief See model_select.h.
 */
#include "model_select.h"

#include <stdio.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "sdkconfig.h"

static const char *TAG = "model";

/* HTTP: three 404s in a row. Live: two sessions closed before setupComplete,
 * so the fall back happens before live_session's own three-failure switch to
 * the old voice path. */
#define MODEL_HTTP_THRESHOLD 3
#define MODEL_LIVE_THRESHOLD 2

static const char *const k_names[MODEL_ROLE_COUNT] = {"planner", "narrate", "voice-turn", "tts",
                                                      "live"};
static const char *const k_flags[MODEL_ROLE_COUNT] = {
    "model-planner", "model-narrate", "model-voice-turn", "model-tts", "model-live"};
static const char *const k_builtin[MODEL_ROLE_COUNT] = {
    CONFIG_ROBOCAR_MODEL_PLANNER, CONFIG_ROBOCAR_MODEL_NARRATE, CONFIG_ROBOCAR_MODEL_VOICE_TURN,
    CONFIG_ROBOCAR_MODEL_TTS, CONFIG_ROBOCAR_MODEL_LIVE};

static model_choice_t s_choice[MODEL_ROLE_COUNT];
static SemaphoreHandle_t s_mutex;
void model_select_init(void)
{
    if (s_mutex != NULL) {
        return;
    }
    for (int r = 0; r < MODEL_ROLE_COUNT; r++) {
        model_choice_init(&s_choice[r], k_builtin[r],
                          r == MODEL_ROLE_LIVE ? MODEL_LIVE_THRESHOLD : MODEL_HTTP_THRESHOLD);
    }
    s_mutex = xSemaphoreCreateMutex();
}

static bool valid_role(model_role_t role)
{
    return (int)role >= 0 && role < MODEL_ROLE_COUNT;
}

const char *model_role_name(model_role_t role)
{
    return valid_role(role) ? k_names[role] : "?";
}

const char *model_role_flag(model_role_t role)
{
    return valid_role(role) ? k_flags[role] : "";
}

void model_select_get(model_role_t role, char *out, size_t cap)
{
    if (out == NULL || cap == 0) {
        return;
    }
    if (!valid_role(role)) {
        out[0] = '\0';
        return;
    }
    if (s_mutex == NULL) {
        snprintf(out, cap, "%s", k_builtin[role]);
        return;
    }
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    snprintf(out, cap, "%s", model_choice_effective(&s_choice[role]));
    xSemaphoreGive(s_mutex);
}

void model_select_url(model_role_t role, const char *suffix, char *out, size_t cap)
{
    char id[MODEL_ID_MAX];
    model_select_get(role, id, sizeof(id));
    snprintf(out, cap, "https://generativelanguage.googleapis.com/v1beta/models/%s%s", id,
             suffix ? suffix : "");
}

bool model_select_set_flag(model_role_t role, const char *id)
{
    if (!valid_role(role)) {
        return false;
    }
    if (s_mutex == NULL) {
        return false;
    }
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    const bool changed = model_choice_set_flag(&s_choice[role], id);
    const bool flagged = model_choice_flagged(&s_choice[role]);
    xSemaphoreGive(s_mutex);
    if (changed) {
        ESP_LOGI(TAG, "%s model: %s (%s)", k_names[role], flagged ? id : k_builtin[role],
                 flagged ? "flag" : "build");
    }
    return changed;
}

void model_select_note(model_role_t role, model_result_t result)
{
    if (!valid_role(role)) {
        return;
    }
    if (s_mutex == NULL) {
        return;
    }
    char was[MODEL_ID_MAX];
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    snprintf(was, sizeof(was), "%s", s_choice[role].flag);
    const bool fell = model_choice_note(&s_choice[role], result);
    xSemaphoreGive(s_mutex);
    if (fell) {
        ESP_LOGE(TAG,
                 "%s model %s not found %u times — back to the build's %s until the %s flag "
                 "changes",
                 k_names[role], was, (unsigned)s_choice[role].threshold, k_builtin[role],
                 k_flags[role]);
    }
}

void model_select_note_http(model_role_t role, int status)
{
    model_select_note(role, model_result_from_http(status));
}

void model_select_print(void)
{
    if (s_mutex == NULL) {
        return;
    }
    printf("  models:\n");
    for (int r = 0; r < MODEL_ROLE_COUNT; r++) {
        xSemaphoreTake(s_mutex, portMAX_DELAY);
        const model_choice_t c = s_choice[r];
        xSemaphoreGive(s_mutex);
        const char *how = model_choice_flagged(&c)     ? "flag"
                          : model_choice_fell_back(&c) ? "build, flag's id not found"
                                                       : "build";
        printf("    %-10s %s (%s)", k_names[r], model_choice_effective(&c), how);
        if (model_choice_fell_back(&c)) {
            printf(" [flag: %s]", c.flag);
        }
        printf("\n");
    }
}
