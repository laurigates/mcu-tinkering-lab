/**
 * @file voice_persona.c
 * @brief Voice persona runtime selection and NVS persistence; the table is in
 *        voice_persona_table.c, which builds on the host too.
 */

#include "voice_persona.h"

#include <string.h>

#include "config.h"
#include "esp_log.h"
#include "esp_random.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *TAG = "voice_persona";

#define NVS_NAMESPACE "voice"
#define NVS_KEY_PERSONA "persona"
#define NVS_KEY_VOICE "voice"

/* -------------------------------------------------------------------------- */
/* State                                                                       */
/* -------------------------------------------------------------------------- */

/* Single-word selection: readers (planner, TTS, self-report tasks) never lock,
 * and a switch lands atomically. */
static volatile voice_persona_id_t s_current = VOICE_PERSONA_DEFAULT;

/* The override is mutable storage rather than a literal, so it needs a lock —
 * a reader must not copy a half-written name into a request body. */
static char s_voice_override[VOICE_PERSONA_VOICE_MAX];
static SemaphoreHandle_t s_lock;

static esp_err_t nvs_store(const char *key, const char *value)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs_open failed: %s", esp_err_to_name(err));
        return err;
    }
    err = (value && value[0] != '\0') ? nvs_set_str(h, key, value) : nvs_erase_key(h, key);
    if (err == ESP_OK) {
        err = nvs_commit(h);
    } else if (err == ESP_ERR_NVS_NOT_FOUND) {
        err = ESP_OK; /* erasing an absent key is not a failure */
    }
    nvs_close(h);
    return err;
}

/* -------------------------------------------------------------------------- */
/* API                                                                         */
/* -------------------------------------------------------------------------- */

void voice_persona_init(void)
{
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
    }

    /* Seeded here because this is where the voice subsystem comes up, ahead of
     * both consumers (the planner and self-report tasks). Without a seed the
     * draw sequence is identical after every boot, which is audible in exactly
     * the worst place: the self-introduction spoken at power-on would open the
     * same way every single time — the complaint that motivated the pools. */
    dialogue_style_seed(esp_random());

    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        ESP_LOGI(TAG, "no stored persona — using default '%s'", voice_persona_at(s_current)->slug);
        return;
    }

    char slug[24] = {0};
    size_t len = sizeof(slug);
    if (nvs_get_str(h, NVS_KEY_PERSONA, slug, &len) == ESP_OK) {
        for (size_t i = 0; i < VOICE_PERSONA_COUNT; ++i) {
            if (strcmp(voice_persona_at(i)->slug, slug) == 0) {
                s_current = (voice_persona_id_t)i;
                break;
            }
        }
    }

    len = sizeof(s_voice_override);
    if (nvs_get_str(h, NVS_KEY_VOICE, s_voice_override, &len) != ESP_OK) {
        s_voice_override[0] = '\0';
    }
    nvs_close(h);

    ESP_LOGI(TAG, "persona '%s' (%s), voice %s", voice_persona_at(s_current)->slug,
             voice_persona_at(s_current)->language_code,
             s_voice_override[0] ? s_voice_override : voice_persona_at(s_current)->voice);
}

const voice_persona_t *voice_persona_get(void)
{
    voice_persona_id_t id = s_current;
    if (id >= VOICE_PERSONA_COUNT) {
        id = VOICE_PERSONA_EN_DEFAULT;
    }
    return voice_persona_at(id);
}

void voice_persona_effective_voice(char *out, size_t out_len)
{
    if (!out || out_len == 0) {
        return;
    }
    const voice_persona_t *p = voice_persona_get();

    if (s_lock && xSemaphoreTake(s_lock, pdMS_TO_TICKS(100)) == pdTRUE) {
        strlcpy(out, s_voice_override[0] ? s_voice_override : p->voice, out_len);
        xSemaphoreGive(s_lock);
    } else {
        /* Lock unavailable: the persona default is a literal and always safe. */
        strlcpy(out, p->voice, out_len);
    }
}

esp_err_t voice_persona_set(const char *slug, bool persist)
{
    if (!slug) {
        return ESP_ERR_INVALID_ARG;
    }
    for (size_t i = 0; i < VOICE_PERSONA_COUNT; ++i) {
        if (strcmp(voice_persona_at(i)->slug, slug) == 0) {
            s_current = (voice_persona_id_t)i;
            /* The avoid-list holds openings in the outgoing persona's language;
             * carrying them into the new one asks the model not to start with
             * phrases it was never going to use anyway. */
            dialogue_style_reset_recent();
            ESP_LOGI(TAG, "persona -> '%s' (%s)", voice_persona_at(i)->slug,
                     voice_persona_at(i)->language_code);
            return persist ? nvs_store(NVS_KEY_PERSONA, slug) : ESP_OK;
        }
    }
    return ESP_ERR_NOT_FOUND;
}

esp_err_t voice_persona_set_voice(const char *voice, bool persist)
{
    if (s_lock && xSemaphoreTake(s_lock, pdMS_TO_TICKS(100)) == pdTRUE) {
        if (voice && voice[0] != '\0') {
            strlcpy(s_voice_override, voice, sizeof(s_voice_override));
        } else {
            s_voice_override[0] = '\0';
        }
        xSemaphoreGive(s_lock);
    } else {
        return ESP_ERR_TIMEOUT;
    }
    ESP_LOGI(TAG, "voice -> %s", (voice && voice[0]) ? voice : "(persona default)");
    return persist ? nvs_store(NVS_KEY_VOICE, voice) : ESP_OK;
}
