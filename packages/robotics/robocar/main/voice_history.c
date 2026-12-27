/**
 * @file voice_history.c
 * @brief Rolling multi-turn conversational memory and prompt formatting.
 */

#include "voice_history.h"

#include <limits.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static voice_history_entry_t s_history[VOICE_HISTORY_MAX_TURNS];
static size_t s_count = 0;
static size_t s_head = 0;
static uint32_t s_last_turn_ms = 0;
static bool s_has_history = false;
static uint32_t s_conversation_active_until_ms = 0;

void voice_history_reset(void)
{
    s_count = 0;
    s_head = 0;
    s_last_turn_ms = 0;
    s_has_history = false;
    s_conversation_active_until_ms = 0;
    memset(s_history, 0, sizeof(s_history));
}

bool voice_history_is_ignore(const char *reply)
{
    if (!reply) {
        return true;
    }
    while (*reply == ' ' || *reply == '\t' || *reply == '\r' || *reply == '\n') {
        reply++;
    }
    if (*reply == '\0') {
        return true;
    }
    /* Anywhere, not only as a prefix (#950): the model has ended a reply of
     * plain-text reasoning with the sentinel, and a prefix match spoke it. */
    return strstr(reply, VOICE_HISTORY_IGNORE_TAG) != NULL;
}

void voice_history_mark_conversation_active(uint32_t now_ms)
{
    s_conversation_active_until_ms = now_ms + VOICE_HISTORY_CONVERSATION_WINDOW_MS;
}

bool voice_history_in_conversation(uint32_t now_ms)
{
    if (s_conversation_active_until_ms == 0) {
        return false;
    }
    const int32_t diff = (int32_t)(s_conversation_active_until_ms - now_ms);
    return diff > 0;
}

void voice_history_expire(uint32_t now_ms)
{
    if (s_has_history) {
        const uint32_t elapsed = now_ms - s_last_turn_ms;
        if (elapsed > VOICE_HISTORY_IDLE_TIMEOUT_MS) {
            voice_history_reset();
        }
    }
}

void voice_history_record(const char *reply, uint32_t now_ms)
{
    if (!reply || reply[0] == '\0' || voice_history_is_ignore(reply)) {
        return;
    }

    voice_history_expire(now_ms);

    voice_history_entry_t *entry = &s_history[s_head];
    snprintf(entry->reply, sizeof(entry->reply), "%s", reply);

    s_head = (s_head + 1) % VOICE_HISTORY_MAX_TURNS;
    if (s_count < VOICE_HISTORY_MAX_TURNS) {
        s_count++;
    }
    s_last_turn_ms = now_ms;
    s_has_history = true;
}

size_t voice_history_count(uint32_t now_ms)
{
    voice_history_expire(now_ms);
    return s_count;
}

const char *voice_history_get_reply(size_t index, uint32_t now_ms)
{
    voice_history_expire(now_ms);
    if (index >= s_count) {
        return NULL;
    }
    const size_t slot =
        (s_head + VOICE_HISTORY_MAX_TURNS - s_count + index) % VOICE_HISTORY_MAX_TURNS;
    return s_history[slot].reply;
}

/** What the executor is doing with the head, in words for the model. */
static const char *head_mode_words(reactive_head_mode_t mode)
{
    switch (mode) {
        case REACTIVE_HEAD_CENTRE:
            return "re-centring";
        case REACTIVE_HEAD_AIM:
            return "tracking a target";
        case REACTIVE_HEAD_TURN:
            return "turning the body toward a target";
        case REACTIVE_HEAD_LEASE:
            return "held by a console command";
        case REACTIVE_HEAD_GAZE:
            return "idle gaze";
        case REACTIVE_HEAD_UNAVAILABLE:
        default:
            return NULL;
    }
}

/** Append to @p out at @p *len, clamping @p *len to the buffer. */
static void append(char *out, size_t out_size, size_t *len, const char *fmt, ...)
    __attribute__((format(printf, 4, 5)));
static void append(char *out, size_t out_size, size_t *len, const char *fmt, ...)
{
    if (*len >= out_size - 1) {
        return;
    }
    va_list ap;
    va_start(ap, fmt);
    const int n = vsnprintf(out + *len, out_size - *len, fmt, ap);
    va_end(ap);
    if (n > 0) {
        *len += (size_t)n;
        if (*len > out_size - 1) {
            *len = out_size - 1;
        }
    }
}

bool voice_history_format_telemetry(const reactive_telemetry_t *tele, const voice_body_t *body,
                                    char *out, size_t out_size)
{
    if (!out || out_size == 0) {
        return false;
    }
    out[0] = '\0';
    if (!tele) {
        return false;
    }
    size_t len = 0;
    if (tele->sensor_failed) {
        append(out, out_size, &len, "Physical state: ultrasonic sensor unavailable.");
    } else {
        append(out, out_size, &len, "Physical state: distance to obstacle ahead is %u cm%s.",
               (unsigned)tele->distance_cm, tele->reflex_active ? " (obstacle reflex active)" : "");
    }
    if (!body) {
        return true;
    }
    /* Issue #947: without these the model made up "my wheels won't cooperate"
     * and "my gaze turns smoothly". */
    if (body->wheels_known) {
        append(out, out_size, &len, body->driving ? " Wheels moving." : " Wheels stopped.");
    }
    if (body->head_known) {
        const char *mode = head_mode_words(tele->head_mode);
        if (!mode) {
            append(out, out_size, &len, " Head servos off.");
        } else if (body->pan_deg == 0 && body->tilt_deg == 0) {
            append(out, out_size, &len, " Head facing straight ahead (%s).", mode);
        } else {
            const int32_t pan = body->pan_deg;
            const int32_t tilt = body->tilt_deg;
            append(out, out_size, &len, " Head turned %ld deg %s and %ld deg %s (%s).",
                   (long)(pan < 0 ? -pan : pan), pan < 0 ? "left" : "right",
                   (long)(tilt < 0 ? -tilt : tilt), tilt < 0 ? "down" : "up", mode);
        }
    }
    return true;
}

size_t voice_history_build_prompt(const char *name, bool has_image, const char *tele_summary,
                                  char *out, size_t out_size)
{
    const char *robot_name = (name && name[0] != '\0') ? name : "Robocar";
    const char *media = has_image ? "the camera view and audio follow." : "the audio follows.";
    const bool has_tele = tele_summary && tele_summary[0] != '\0';

    char dummy;
    if (!out || out_size == 0) {
        out = &dummy;
        out_size = 0;
    }
    const int n = snprintf(out, out_size,
                           "You are a small wheeled robot named %s. %s %s%s"
                           "Reply with ONE short spoken sentence — "
                           "no preamble, no quotation marks, no markdown.",
                           robot_name, media, has_tele ? tele_summary : "", has_tele ? " " : "");
    return (n < 0) ? 0 : (size_t)n;
}

/** snprintf into a buffer allocated to fit; NULL on allocation failure. */
static char *format_alloc(const char *fmt, const char *a, const char *b, const char *c,
                          const char *d)
{
    const int n = snprintf(NULL, 0, fmt, a, b, c, d);
    if (n < 0) {
        return NULL;
    }
    char *out = malloc((size_t)n + 1);
    if (out) {
        snprintf(out, (size_t)n + 1, fmt, a, b, c, d);
    }
    return out;
}

char *voice_history_build_system_prompt(const char *name, const char *text_brief,
                                        const char *tag_brief)
{
    const char *robot_name = (name && name[0] != '\0') ? name : "Robocar";
    const char *brief = text_brief ? text_brief : "Be brief.";
    const bool has_tags = text_brief && tag_brief && tag_brief[0] != '\0';

    return format_alloc(
        "%s%s%s\n"
        "Listen to the audio.\n"
        "- If someone speaks to you (addresses you as %s or 'robotti', asks you a question, "
        "or makes a comment directed at you), answer them in ONE short spoken sentence in "
        "your persona.\n"
        "- If people are talking in the room and you are idle, you may occasionally chime in "
        "with a brief, dry witty remark.\n"
        "- If the audio contains only background noise, coughs, typing, or speech not "
        "directed at you, reply with '__IGNORE__'.\n"
        "- You cannot move, drive or turn your head while answering. If asked to do "
        "something physical, say in your persona that you cannot do it right now; never "
        "promise an action. Describe your body only as the turn's physical state says it is.",
        brief, has_tags ? " " : "", has_tags ? tag_brief : "", robot_name);
}

char *voice_history_append(char *text, const char *extra)
{
    if (!text || !extra || extra[0] == '\0') {
        return text;
    }
    const size_t len = strlen(text);
    const size_t more = strlen(extra);
    char *grown = realloc(text, len + more + 1);
    if (!grown) {
        return text;
    }
    memcpy(grown + len, extra, more + 1);
    return grown;
}

/** Attach @p value under @p key WITHOUT copying it. The caller's string must
 *  outlive the tree; a reference item never frees what it points at. */
static bool add_string_reference(cJSON *object, const char *key, const char *value)
{
    cJSON *item = cJSON_CreateStringReference(value);
    if (!item) {
        return false;
    }
    if (!cJSON_AddItemToObject(object, key, item)) {
        cJSON_Delete(item);
        return false;
    }
    return true;
}

bool voice_history_build_contents(cJSON *contents, const char *prompt_text, const char *b64_jpeg,
                                  const char *b64_wav, uint32_t now_ms)
{
    if (!contents || !prompt_text || !b64_wav) {
        return false;
    }

    voice_history_expire(now_ms);
    const size_t count = s_count;

    for (size_t i = 0; i < count; i++) {
        const char *reply = voice_history_get_reply(i, now_ms);

        cJSON *user_turn = cJSON_CreateObject();
        if (!user_turn) {
            return false;
        }
        cJSON_AddItemToArray(contents, user_turn);
        cJSON_AddStringToObject(user_turn, "role", "user");
        cJSON *user_parts = cJSON_AddArrayToObject(user_turn, "parts");
        if (!user_parts) {
            return false;
        }
        cJSON *user_part = cJSON_CreateObject();
        if (!user_part) {
            return false;
        }
        cJSON_AddItemToArray(user_parts, user_part);
        cJSON_AddStringToObject(user_part, "text", "(User spoke to you)");

        cJSON *model_turn = cJSON_CreateObject();
        if (!model_turn) {
            return false;
        }
        cJSON_AddItemToArray(contents, model_turn);
        cJSON_AddStringToObject(model_turn, "role", "model");
        cJSON *model_parts = cJSON_AddArrayToObject(model_turn, "parts");
        if (!model_parts) {
            return false;
        }
        cJSON *model_part = cJSON_CreateObject();
        if (!model_part) {
            return false;
        }
        cJSON_AddItemToArray(model_parts, model_part);
        cJSON_AddStringToObject(model_part, "text", reply ? reply : "");
    }

    /* Current turn (user) */
    cJSON *curr_turn = cJSON_CreateObject();
    if (!curr_turn) {
        return false;
    }
    cJSON_AddItemToArray(contents, curr_turn);
    cJSON_AddStringToObject(curr_turn, "role", "user");
    cJSON *curr_parts = cJSON_AddArrayToObject(curr_turn, "parts");
    if (!curr_parts) {
        return false;
    }

    cJSON *text_part = cJSON_CreateObject();
    if (!text_part) {
        return false;
    }
    cJSON_AddItemToArray(curr_parts, text_part);
    cJSON_AddStringToObject(text_part, "text", prompt_text);

    if (b64_jpeg && b64_jpeg[0] != '\0') {
        cJSON *img_part = cJSON_CreateObject();
        if (!img_part) {
            return false;
        }
        cJSON_AddItemToArray(curr_parts, img_part);
        cJSON *inline_img = cJSON_AddObjectToObject(img_part, "inlineData");
        if (!inline_img) {
            return false;
        }
        cJSON_AddStringToObject(inline_img, "mimeType", "image/jpeg");
        if (!add_string_reference(inline_img, "data", b64_jpeg)) {
            return false;
        }
    }

    cJSON *audio_part = cJSON_CreateObject();
    if (!audio_part) {
        return false;
    }
    cJSON_AddItemToArray(curr_parts, audio_part);
    cJSON *inline_audio = cJSON_AddObjectToObject(audio_part, "inlineData");
    if (!inline_audio) {
        return false;
    }
    cJSON_AddStringToObject(inline_audio, "mimeType", "audio/wav");
    /* By reference, never cJSON_AddStringToObject(): that duplicates the clip's
     * base64 — 341 kB for an 8 s `listen` — into the tree while the caller still
     * holds its own copy (issue #625). Same for the JPEG above. */
    if (!add_string_reference(inline_audio, "data", b64_wav)) {
        return false;
    }

    return true;
}

char *voice_history_build_request_body(const char *name, const char *sys_prompt,
                                       const reactive_telemetry_t *tele, bool has_telemetry,
                                       const voice_body_t *body_state, const char *b64_jpeg,
                                       const char *b64_wav, uint32_t now_ms)
{
    if (!b64_wav) {
        return NULL; /* the clip is the turn; there is no request without it */
    }

    char tele_summary[VOICE_HISTORY_TELE_MAX] = {0};
    if (has_telemetry && tele) {
        voice_history_format_telemetry(tele, body_state, tele_summary, sizeof(tele_summary));
    }

    /* Sized from the inputs, not a fixed buffer (issue #847). */
    const bool has_image = b64_jpeg != NULL && b64_jpeg[0] != '\0';
    const size_t prompt_len = voice_history_build_prompt(name, has_image, tele_summary, NULL, 0);
    char *prompt_text = malloc(prompt_len + 1);
    if (!prompt_text) {
        return NULL;
    }
    voice_history_build_prompt(name, has_image, tele_summary, prompt_text, prompt_len + 1);

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        free(prompt_text);
        return NULL;
    }

    cJSON *contents = cJSON_AddArrayToObject(root, "contents");
    if (!contents ||
        !voice_history_build_contents(contents, prompt_text, b64_jpeg, b64_wav, now_ms)) {
        cJSON_Delete(root);
        free(prompt_text);
        return NULL;
    }

    cJSON *sys = cJSON_AddObjectToObject(root, "systemInstruction");
    cJSON *sys_parts = cJSON_AddArrayToObject(sys, "parts");
    cJSON *sys_text = cJSON_CreateObject();
    cJSON_AddItemToArray(sys_parts, sys_text);
    cJSON_AddStringToObject(sys_text, "text",
                            (sys_prompt && sys_prompt[0] != '\0') ? sys_prompt : "Be brief.");

    cJSON *gen = cJSON_AddObjectToObject(root, "generationConfig");
    cJSON_AddNumberToObject(gen, "maxOutputTokens", VOICE_HISTORY_MAX_OUTPUT_TOKENS);
    cJSON *thinking = cJSON_AddObjectToObject(gen, "thinkingConfig");
    cJSON_AddStringToObject(thinking, "thinkingLevel", "low");

    /* Presized, never cJSON_PrintUnformatted(): that starts at 256 bytes and,
     * whenever it runs short, grows to TWICE the bytes needed so far. Reaching
     * the clip's string it asks for ~2x the whole body — ~860 kB for an 8 s
     * `listen` with a 64 kB frame — and on a heap that cannot extend in place it
     * holds the old buffer too (issue #625). Sized for both payloads plus the
     * skeleton, the buffer never grows; if the skeleton ever outgrew the
     * headroom, cJSON would fall back to growing, so the body stays correct and
     * only the peak rises. */
    const size_t payload = strlen(b64_wav) + ((b64_jpeg != NULL) ? strlen(b64_jpeg) : 0);
    char *body = NULL;
    if (payload <= (size_t)INT_MAX - VOICE_HISTORY_BODY_HEADROOM) {
        body = cJSON_PrintBuffered(root, (int)(payload + VOICE_HISTORY_BODY_HEADROOM), false);
    }
    cJSON_Delete(root);
    free(prompt_text);
    return body;
}
