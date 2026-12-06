/**
 * @file gemini_backend.c
 * @brief Google Gemini Robotics-ER 2 planner backend.
 *
 * Uploads a JPEG frame to the Gemini generateContent endpoint with a set of
 * tool declarations.  The model responds with a functionCall object which is
 * parsed into a goal_t for the reactive executor.
 *
 * Design notes:
 * - thinking_budget = 0  for minimum latency (~500–1500 ms target).
 * - API key sent via "x-goog-api-key" header (preferred over query param).
 * - crt_bundle_attach used for TLS — requires CONFIG_MBEDTLS_CERTIFICATE_BUNDLE.
 * - Single-task assumption: do NOT call gemini_backend_plan() concurrently.
 * - On any failure the caller receives GOAL_KIND_STOP so the executor holds.
 */

#include "gemini_backend.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "attention_core.h"
#include "base64.h"
#include "cJSON.h"
#include "context.h"
#include "credentials_loader.h"
#include "esp_attr.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "gemini_gate.h"
#include "gemini_http.h"
#include "gemini_parse.h"
#include "gemini_request.h"
#include "goal_state.h"
#include "model_select.h"
#include "plan_budget.h"
#include "planner_cycle_core.h"
#include "planner_range.h"
#include "planner_task.h" /* PLANNER_LOOP_PERIOD_MS — keeps the stated cadence honest */
#include "reactive_controller.h"
#include "voice_persona.h"
#include "wifi_manager.h"

static const char *TAG = "gemini_backend";

/* -------------------------------------------------------------------------- */
/* Constants                                                                   */
/* -------------------------------------------------------------------------- */

/* Model id must carry the "-preview" suffix — the bare "gemini-robotics-er-2"
 * 404s on v1beta ("not found ... or is not supported for generateContent").
 * Verified against ListModels (2026-09-05): the API advertises
 * gemini-robotics-er-2-preview (generateContent) and
 * gemini-robotics-er-2-streaming-preview (Live API only). The previous id,
 * gemini-robotics-er-1.6-preview, was shut down at the end of August 2026 and
 * now 404s with the same message. Probed live with this request shape: ER 2
 * honours thinkingBudget=0 (0 thought tokens) and mode=ANY function calling.
 *
 * The id is CONFIG_ROBOCAR_MODEL_PLANNER, and the `model-planner` flag can
 * name another (model_select.h). The narrate line uses a cheap flash text
 * model, CONFIG_ROBOCAR_MODEL_NARRATE / `model-narrate`: a short one-sentence
 * completion, not vision. */
#define GENERATE_SUFFIX ":generateContent"

/** Narrate uses its own small buffer (not s_response_buf) so it can run
 *  concurrently with the planner on another task without racing the shared
 *  buffer. A one-sentence reply is tiny; 4 kB also absorbs an error body. */
#define NARRATE_RESPONSE_BUF_SIZE (4 * 1024)
#define NARRATE_TIMEOUT_MS 15000

/** HTTP response buffer.  16 kB matches the reference client; function-call
 *  responses are much smaller but the buffer is also used to absorb error
 *  bodies from the API. */
#define GEMINI_RESPONSE_BUF_SIZE (16 * 1024)

/** Request timeout.  Gemini ER with thinking_budget=0 is typically <2 s on a
 *  good WiFi link; 15 s gives headroom without holding up the planner loop for
 *  too long when the network is degraded. */
#define GEMINI_TIMEOUT_MS 15000

/* -------------------------------------------------------------------------- */
/* Module state                                                                 */
/* -------------------------------------------------------------------------- */

static char *s_response_buf = NULL; /* allocated in gemini_backend_init() */

/* -------------------------------------------------------------------------- */
/* HTTP accumulator                                                             */
/* -------------------------------------------------------------------------- */

typedef struct {
    char *buf;
    size_t len;
    size_t cap;
} response_acc_t;

static esp_err_t http_event_handler(esp_http_client_event_t *evt)
{
    if (evt->event_id != HTTP_EVENT_ON_DATA) {
        return ESP_OK;
    }
    response_acc_t *acc = (response_acc_t *)evt->user_data;
    if (!acc || !acc->buf || !evt->data || evt->data_len <= 0) {
        return ESP_OK;
    }
    size_t avail = acc->cap - 1 - acc->len;
    size_t to_copy = ((size_t)evt->data_len < avail) ? (size_t)evt->data_len : avail;
    if (to_copy > 0) {
        memcpy(acc->buf + acc->len, evt->data, to_copy);
        acc->len += to_copy;
        acc->buf[acc->len] = '\0';
    }
    // cppcheck-suppress knownConditionTrueFalse // true when buffer fills (to_copy==avail<data_len)
    if (to_copy < (size_t)evt->data_len) {
        ESP_LOGW(TAG, "response truncated — discarded %d bytes",
                 (int)((size_t)evt->data_len - to_copy));
    }
    return ESP_OK;
}

/* -------------------------------------------------------------------------- */
/* Request JSON construction                                                    */
/* -------------------------------------------------------------------------- */

static char *build_request_json(const char *b64_image, note_trigger_t note_offer,
                                const quest_offer_t *quest, const toy_offer_t *toy,
                                toy_mode_t *toy_offered)
{
    /* Built per call rather than static: the spoken register follows the active
     * persona, which is switchable at runtime. The cadence is stated from
     * PLANNER_LOOP_PERIOD_MS so the model's sense of how often it is consulted
     * cannot drift from the loop that actually calls it. */
    const voice_persona_t *persona = voice_persona_get();

    /* The speech half of the prompt — and the `speak` declaration itself — is
     * assembled only on a cycle where an utterance is both permitted and
     * warranted. Every request is stateless, so this is the only place the
     * robot's own recent history exists.
     *
     * Three gates in two roles, and the shape of the expression is the whole
     * design. The budget RATIONS: it knows how recently the robot spoke
     * (speech_budget.h) and caps how much it may talk at all. The scene detector
     * (scene_change.h) and the ambient detector (ambient_audio.h) are EVIDENCE:
     * they answer one question — is there anything new to remark on? — through two
     * different senses.
     *
     * So a ration ANDs and the two senses OR. A ration that could be voted down by
     * evidence is not a ration. Two conservative evidence gates ANDed together
     * multiply their miss rates, and the case that matters most is precisely the
     * one AND fails: a person walks into a still room and speaks to the robot. The
     * soundscape changed; the view may not have moved at all. Under AND the robot
     * is mute exactly when a human has just addressed it, which reads as broken
     * rather than as laconic. Under OR the worst case is spending the full ration
     * — three sentences in five minutes, tunable from the console in seconds.
     *
     * Rationing alone still narrates a motionless bench, just less often;
     * change-detection alone would chatter continuously while the robot is
     * driving. See ADR-020 for the full argument. */
    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    /* The gates are read in planner_cycle_core.c, which the behaviour twin
     * runs too, so the twin's request bodies offer `speak` on the same cycles. */
    /* What was said near the robot (ADR-043 step 2). File scope: the planner
     * task is the only caller, and its stack is sized for the prompt frame. */
    static EXT_RAM_BSS_ATTR char s_context[CONTEXT_CLAUSE_MAX];
    (void)context_lines(s_context, sizeof(s_context));
    const bool heard_in_session = context_heard_since(attention_session_opened_ms());
    const planner_speak_inputs_t speak = planner_cycle_speak_inputs(now_ms, heard_in_session);

    /* What the rangefinders measured; NULL leaves the clause out. */
    reactive_telemetry_t tele = {0};
    const bool have_range = reactive_controller_get_telemetry(&tele) == ESP_OK;
    const planner_range_t range = {
        .front_cm = tele.distance_cm,
        .front_failed = tele.sensor_failed,
        .front_unread = !tele.distance_valid,
        .reflex_active = tele.reflex_active,
        .rear_cm = tele.distance_rear_cm,
        .rear_failed = tele.rear_failed,
    };

    const gemini_plan_request_t req = {
        .b64_image = b64_image,
        .persona = persona,
        .range = have_range ? &range : NULL,
        .note_offer = note_offer,
        .quest = quest,
        .may_speak = speak.may_speak,
        .view = speak.view,
        .sound = speak.sound,
        .period_s = PLANNER_LOOP_PERIOD_MS / 1000U,
        .toy_mode = toy != NULL ? toy->mode : TOY_MODE_OFF,
        .toy_recent = toy != NULL ? toy->recent : NULL,
        .context_lines = s_context,
        .follow_up = speak.follow_up,
    };
    *toy_offered = gemini_request_toy_offered(&req);
    return gemini_request_plan_json(&req); /* caller must free() */
}

/* -------------------------------------------------------------------------- */
/* Response parsing delegated to gemini_parse.c so it can be unit-tested on   */
/* the host without pulling in esp_http_client / WiFi / mbedtls.              */
/* -------------------------------------------------------------------------- */

/* -------------------------------------------------------------------------- */
/* Public API                                                                   */
/* -------------------------------------------------------------------------- */

esp_err_t gemini_backend_init(void)
{
    /* A missing key no longer stops the planner from starting (issue #845):
     * `gemini auth <key>` sets one at runtime, and the planner must pick it up
     * from its next cycle rather than after a reboot. Each request checks for
     * the key instead. */
    if (!get_gemini_api_key()) {
        ESP_LOGW(TAG, "No Gemini API key yet — planner idles until `gemini auth <key>`");
    }

    if (s_response_buf) {
        /* Already initialised — idempotent. */
        return ESP_OK;
    }

    s_response_buf = malloc(GEMINI_RESPONSE_BUF_SIZE);
    if (!s_response_buf) {
        ESP_LOGE(TAG, "failed to allocate %d-byte response buffer", GEMINI_RESPONSE_BUF_SIZE);
        return ESP_ERR_NO_MEM;
    }

    char model[MODEL_ID_MAX];
    model_select_get(MODEL_ROLE_PLANNER, model, sizeof(model));
    ESP_LOGI(TAG, "initialised — model=%s thinking_budget=%d", model, GEMINI_THINKING_BUDGET);
    return ESP_OK;
}

esp_err_t gemini_backend_plan(const uint8_t *jpeg, size_t jpeg_len, goal_t *out_goal,
                              uint32_t *latency_ms_out, char *out_speech, size_t speech_cap,
                              note_trigger_t note_offer, gemini_note_t *out_note,
                              const quest_offer_t *quest, quest_reply_t *out_quest,
                              const toy_offer_t *toy, toy_call_t *out_toy)
{
    if (!jpeg || jpeg_len == 0 || !out_goal) {
        return ESP_ERR_INVALID_ARG;
    }
    if (out_speech && speech_cap > 0) {
        out_speech[0] = '\0';
    }
    /* Cleared on every path, so a request that fails before the parse can
     * never hand back the previous response's note. */
    if (out_note) {
        out_note->kind = NOTE_KIND_NONE;
        out_note->text[0] = '\0';
    }
    if (out_quest) {
        quest_reply_clear(out_quest);
    }
    toy_call_clear(out_toy);
    if (!s_response_buf) {
        ESP_LOGE(TAG, "gemini_backend_plan() called before gemini_backend_init()");
        out_goal->kind = GOAL_KIND_STOP;
        return ESP_FAIL;
    }

    /* The spend ceiling is enforced HERE rather than in planner_task.c, for the
     * same reason the activity_trace hooks live in gemini_http_post() rather
     * than at its call sites: a future second caller of this endpoint then
     * inherits the fuse instead of quietly spending outside it. The planner
     * checks plan_budget_allows() too, so on the normal path this branch is
     * never reached — it is the backstop's backstop. */
    if (!plan_budget_allows()) {
        ESP_LOGW(TAG, "planner budget exhausted — refusing request (`plan resume` to clear)");
        out_goal->kind = GOAL_KIND_STOP;
        return ESP_ERR_NOT_ALLOWED;
    }

    /* No link, no request (issue #846): a request that cannot leave the board
     * still counted against the per-boot request fuse, so an offline hour
     * spent it. Checked after the fuse so `plan` still reports a tripped one. */
    if (!wifi_is_connected()) {
        ESP_LOGD(TAG, "no WiFi link — skipping planner request");
        out_goal->kind = GOAL_KIND_STOP;
        return ESP_ERR_INVALID_STATE;
    }
    /* Outside the attended window (gemini_gate.h): the same quiet path as no
     * link, so a refusal is not charged to the request fuse and does not back
     * the planner off; the first cycle after someone returns plans at once. */
    if (gemini_gate_refuse_early("planner")) {
        out_goal->kind = GOAL_KIND_STOP;
        return ESP_ERR_INVALID_STATE;
    }

    /* No key: nothing is sent, so the same quiet, no-backoff path as no
     * link. self_report says gemini_key=absent. */
    const char *api_key = get_gemini_api_key();
    if (!api_key || api_key[0] == '\0') {
        ESP_LOGD(TAG, "no API key — skipping planner request");
        out_goal->kind = GOAL_KIND_STOP;
        return ESP_ERR_INVALID_STATE;
    }

    const int64_t t_start = esp_timer_get_time();
    esp_err_t err = ESP_FAIL;

    /* ---- Base64-encode the JPEG ---- */
    char *b64 = base64_encode_alloc(jpeg, jpeg_len);
    if (!b64) {
        ESP_LOGE(TAG, "base64 allocation failed");
        out_goal->kind = GOAL_KIND_STOP;
        return ESP_ERR_NO_MEM;
    }

    /* ---- Build request body ---- */
    toy_mode_t toy_offered = TOY_MODE_OFF;
    char *request_body = build_request_json(b64, note_offer, quest, toy, &toy_offered);
    free(b64);
    b64 = NULL;

    if (!request_body) {
        ESP_LOGE(TAG, "request JSON build failed");
        out_goal->kind = GOAL_KIND_STOP;
        return ESP_ERR_NO_MEM;
    }

    /* Static: only the planner task calls this, and its stack is tight. */
    static char url[MODEL_URL_MAX];
    model_select_url(MODEL_ROLE_PLANNER, GENERATE_SUFFIX, url, sizeof(url));
    ESP_LOGI(TAG, "POST %s (body=%zu bytes, jpeg=%zu bytes)", url, strlen(request_body), jpeg_len);

    /* ---- HTTP client ---- */
    response_acc_t acc = {
        .buf = s_response_buf,
        .len = 0,
        .cap = GEMINI_RESPONSE_BUF_SIZE,
    };
    acc.buf[0] = '\0';

    int status = 0;
    err = gemini_http_post(ACTIVITY_EP_PLANNER, url, api_key, request_body, GEMINI_TIMEOUT_MS,
                           http_event_handler, &acc, &status);
    model_select_note_http(MODEL_ROLE_PLANNER, status);

    const int64_t t_end = esp_timer_get_time();
    const uint32_t latency_ms = (uint32_t)((t_end - t_start) / 1000);
    if (latency_ms_out) {
        *latency_ms_out = latency_ms;
    }
    ESP_LOGI(TAG, "HTTP %d in %u ms (response body=%zu bytes)", status, (unsigned)latency_ms,
             acc.len);

    if (err != ESP_OK) {
        if (err == ESP_ERR_NOT_ALLOWED) {
            /* The attended gate refused it and logged that once (gemini_gate.h);
             * at ERROR this line repeated every cycle while idle (#1353). */
            ESP_LOGD(TAG, "request refused by the Gemini gate");
        } else {
            ESP_LOGE(TAG, "request failed: %s status=%d", esp_err_to_name(err), status);
        }
        if (acc.len > 0) {
            ESP_LOGE(TAG, "error body: %.*s", (int)acc.len, acc.buf);
        }
        /* Counted against the request ceiling, charged no tokens. A 429 or a
         * 400 did consume quota somewhere, but not tokens we can name; a DNS
         * failure consumed nothing at all. Guessing a cost here would let a
         * WiFi outage trip the fuse, which is the one situation where the robot
         * is provably not spending. The request ceiling still bounds the loop. */
        plan_budget_note(-1, false);
        out_goal->kind = GOAL_KIND_STOP;
        free(request_body);
        return ESP_FAIL;
    }

    /* ---- Parse function calls from response ---- */
    err = gemini_parse_response(acc.buf, out_goal, out_speech, speech_cap);

    /* Charged whether or not the parse produced a usable goal: the tokens were
     * spent by the time the body arrived, and a response this firmware cannot
     * read is not a free one. Reading usage AFTER the parse is what makes the
     * figure this response's rather than the previous one's. */
    gemini_usage_t usage;
    gemini_parse_last_usage(&usage);
    plan_budget_note(usage.present ? usage.total : -1, true);

    /* Only a note the request offered is handed back: a reply carrying one
     * otherwise is not something this request could have produced. */
    if (out_note) {
        gemini_parse_last_note(out_note);
        if (out_note->kind != NOTE_KIND_NONE && note_offer == NOTE_TRIGGER_NONE) {
            ESP_LOGW(TAG, "note call in a reply that did not offer it — dropped");
            out_note->kind = NOTE_KIND_NONE;
            out_note->text[0] = '\0';
        }
    }

    /* Handed back as parsed: quest_prompt_apply() checks it against the offer. */
    if (out_quest) {
        gemini_parse_last_quest(out_quest);
    }

    /* Handed back with what the request offered: toy_greet_screen() drops a
     * call the request did not declare. */
    if (out_toy) {
        gemini_parse_last_toy(out_toy);
        out_toy->offered = toy_offered;
    }

    if (err != ESP_OK) {
        /* gemini_parse_response already set out_goal->kind = GOAL_KIND_STOP.
         * out_speech may still be populated — a speech-only response is not a
         * reason to stay silent. */
        ESP_LOGW(TAG, "falling back to STOP due to parse failure");
    }

    free(request_body);
    return err;
}

/* -------------------------------------------------------------------------- */
/* Narration (text-only self-report phrasing)                                  */
/* -------------------------------------------------------------------------- */

static esp_err_t text_request_send(char *request_body, char *out, size_t out_len);

esp_err_t gemini_backend_narrate(const char *facts, bool is_update, char *out, size_t out_len)
{
    if (!facts || !out || out_len == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    out[0] = '\0';
    return text_request_send(gemini_request_narrate_json(voice_persona_get(), facts, is_update),
                             out, out_len);
}

/** Post a text-only body to the narrate model and parse the spoken line. Takes
 *  ownership of @p request_body (NULL means the build failed). */
static esp_err_t text_request_send(char *request_body, char *out, size_t out_len)
{
    if (!request_body) {
        return ESP_ERR_NO_MEM;
    }
    const char *api_key = get_gemini_api_key();
    if (!api_key || api_key[0] == '\0') {
        ESP_LOGW(TAG, "narrate: API key unavailable");
        free(request_body);
        return ESP_FAIL;
    }
    if (!wifi_is_connected()) {
        free(request_body);
        return ESP_ERR_INVALID_STATE; /* issue #846: no request without a link */
    }

    /* Own buffer — do not touch s_response_buf, which the planner task uses. */
    char *resp = malloc(NARRATE_RESPONSE_BUF_SIZE);
    if (!resp) {
        free(request_body);
        return ESP_ERR_NO_MEM;
    }
    resp[0] = '\0';

    response_acc_t acc = {.buf = resp, .len = 0, .cap = NARRATE_RESPONSE_BUF_SIZE};

    int status = 0;
    char url[MODEL_URL_MAX];
    model_select_url(MODEL_ROLE_NARRATE, GENERATE_SUFFIX, url, sizeof(url));
    esp_err_t err = gemini_http_post(ACTIVITY_EP_NARRATE, url, api_key, request_body,
                                     NARRATE_TIMEOUT_MS, http_event_handler, &acc, &status);
    model_select_note_http(MODEL_ROLE_NARRATE, status);

    if (err != ESP_OK) {
        if (err == ESP_ERR_NOT_ALLOWED) {
            ESP_LOGD(TAG, "narrate request refused by the Gemini gate");
        } else {
            ESP_LOGW(TAG, "narrate request failed: %s status=%d", esp_err_to_name(err), status);
        }
        if (acc.len > 0) {
            /* Error at E, matching the planner path: at D this body is hidden
             * at the default log level, which left a 400 showing only its
             * status code and no indication of which field the API rejected. */
            ESP_LOGE(TAG, "narrate error body: %.*s", (int)acc.len, acc.buf);
        }
        free(request_body);
        free(resp);
        return ESP_FAIL;
    }

    err = gemini_parse_text(acc.buf, out, out_len);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "narrate: no usable text in response");
    }

    free(request_body);
    free(resp);
    return err;
}

esp_err_t gemini_backend_announce_update(const char *facts, char *out, size_t out_len)
{
    if (!facts || !out || out_len == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    out[0] = '\0';
    return text_request_send(gemini_request_announce_json(voice_persona_get(), facts), out,
                             out_len);
}

/* -------------------------------------------------------------------------- */
/* describe_view: one frame to the planner's model for the Live session        */
/* -------------------------------------------------------------------------- */

esp_err_t gemini_backend_describe(const uint8_t *jpeg, size_t jpeg_len, const char *question,
                                  char *out, size_t out_len)
{
    if (!jpeg || jpeg_len == 0 || !out || out_len == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    out[0] = '\0';
    /* The same gates as gemini_backend_plan(), in the same order: this spends
     * the planner's ration, so it stops when the planner would. */
    if (!plan_budget_allows()) {
        ESP_LOGW(TAG, "describe: planner budget exhausted — refused");
        return ESP_ERR_NOT_ALLOWED;
    }
    if (!wifi_is_connected() || gemini_gate_refuse_early("describe")) {
        return ESP_ERR_INVALID_STATE;
    }
    const char *api_key = get_gemini_api_key();
    if (!api_key || api_key[0] == '\0') {
        return ESP_ERR_INVALID_STATE;
    }

    char *b64 = base64_encode_alloc(jpeg, jpeg_len);
    if (!b64) {
        return ESP_ERR_NO_MEM;
    }
    char *body = gemini_request_describe_json(b64, question);
    free(b64);
    if (!body) {
        return ESP_ERR_NO_MEM;
    }
    /* Own buffer: s_response_buf belongs to the planner task. */
    char *resp = malloc(NARRATE_RESPONSE_BUF_SIZE);
    if (!resp) {
        free(body);
        return ESP_ERR_NO_MEM;
    }
    resp[0] = '\0';
    response_acc_t acc = {.buf = resp, .len = 0, .cap = NARRATE_RESPONSE_BUF_SIZE};

    /* Static: only the voice-turn task calls this, and its 8 kB stack also
     * carries the TLS handshake. */
    static EXT_RAM_BSS_ATTR char url[MODEL_URL_MAX];
    model_select_url(MODEL_ROLE_PLANNER, GENERATE_SUFFIX, url, sizeof(url));
    const int64_t t_start = esp_timer_get_time();
    int status = 0;
    /* Traced on the planner row: it is the planner's model and ration. */
    esp_err_t err = gemini_http_post(ACTIVITY_EP_PLANNER, url, api_key, body, GEMINI_TIMEOUT_MS,
                                     http_event_handler, &acc, &status);
    model_select_note_http(MODEL_ROLE_PLANNER, status);
    free(body);
    const uint32_t latency_ms = (uint32_t)((esp_timer_get_time() - t_start) / 1000);

    if (err != ESP_OK) {
        ESP_LOGW(TAG, "describe: request failed: %s status=%d in %u ms", esp_err_to_name(err),
                 status, (unsigned)latency_ms);
        if (acc.len > 0) {
            ESP_LOGE(TAG, "describe error body: %.*s", (int)acc.len, acc.buf);
        }
        if (err != ESP_ERR_NOT_ALLOWED) {
            plan_budget_note(-1, false); /* as the planner path: a request, no tokens */
        }
        free(resp);
        return ESP_FAIL;
    }

    gemini_usage_t usage;
    gemini_parse_usage(acc.buf, &usage);
    plan_budget_note(usage.present ? usage.total : -1, true);
    err = gemini_parse_text(acc.buf, out, out_len);
    ESP_LOGI(TAG, "describe: HTTP %d in %u ms, %d tokens: \"%s\"", status, (unsigned)latency_ms,
             (int)usage.total, out);
    free(resp);
    return err;
}

void gemini_backend_deinit(void)
{
    if (s_response_buf) {
        free(s_response_buf);
        s_response_buf = NULL;
    }
    ESP_LOGI(TAG, "deinitialized");
}
