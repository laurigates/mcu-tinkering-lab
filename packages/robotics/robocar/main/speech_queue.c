/**
 * @file speech_queue.c
 * @brief Utterance queue implementation. See speech_queue.h for the rationale.
 */

#include "speech_queue.h"

#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "speech_tags.h"

static const char *TAG = "speech_queue";

static QueueHandle_t s_queue = NULL;

esp_err_t speech_queue_init(void)
{
    if (s_queue) {
        return ESP_OK;
    }

    s_queue = xQueueCreate(SPEECH_QUEUE_DEPTH, sizeof(speech_request_t));
    if (!s_queue) {
        ESP_LOGE(TAG, "failed to create queue (%d x %u bytes)", SPEECH_QUEUE_DEPTH,
                 (unsigned)sizeof(speech_request_t));
        return ESP_FAIL;
    }

    return ESP_OK;
}

static esp_err_t post(const char *text, const char *second_voice)
{
    if (!s_queue) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!text || text[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }

    speech_request_t req;
    strlcpy(req.text, text, sizeof(req.text));
    strlcpy(req.second_voice, second_voice, sizeof(req.second_voice));

    /* Single choke point for delivery-tag filtering: every producer (planner
     * `speak`, self-report narration, the console audition) posts here, so
     * nothing unvetted can reach the TTS request body. An unrecognised
     * bracketed run is liable to be spoken aloud rather than performed — see
     * speech_tags.h. */
    const size_t dropped = speech_tags_sanitize(req.text);
    if (dropped > 0) {
        ESP_LOGD(TAG, "dropped %u unrecognised delivery tag(s)", (unsigned)dropped);
    }
    if (req.text[0] == '\0') {
        return ESP_ERR_INVALID_ARG; /* the line was nothing but tags */
    }

    // Zero timeout: posting happens from the planner task, which must never
    // stall on a busy speaker.
    if (xQueueSend(s_queue, &req, 0) != pdTRUE) {
        ESP_LOGD(TAG, "queue full — dropped: \"%s\"", req.text);
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}

esp_err_t speech_queue_post(const char *text)
{
    return post(text, "");
}

esp_err_t speech_queue_post_dialogue(const char *transcript, const char *second_voice)
{
    if (!second_voice || second_voice[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }
    return post(transcript, second_voice);
}

esp_err_t speech_queue_receive(speech_request_t *out, uint32_t timeout_ms)
{
    if (!s_queue) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!out) {
        return ESP_ERR_INVALID_ARG;
    }

    const TickType_t ticks = (timeout_ms == UINT32_MAX) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);

    return (xQueueReceive(s_queue, out, ticks) == pdTRUE) ? ESP_OK : ESP_ERR_TIMEOUT;
}

void speech_queue_flush(void)
{
    if (s_queue) {
        xQueueReset(s_queue);
    }
}
