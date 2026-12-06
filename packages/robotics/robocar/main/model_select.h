/**
 * @file model_select.h
 * @brief The Gemini model id each request kind uses (model_choice_core.h
 *        behind a mutex). The build's ids are Kconfig strings
 *        (CONFIG_ROBOCAR_MODEL_*); the model-* feature flags override them,
 *        and a flagged id that keeps answering "not found" falls back to the
 *        build's id until the flag's value changes.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "model_choice_core.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MODEL_ROLE_PLANNER,    /**< Robotics-ER, the planner request */
    MODEL_ROLE_NARRATE,    /**< flash text model, the planner's spoken line */
    MODEL_ROLE_VOICE_TURN, /**< flash model, push-to-talk and VAD voice turns */
    MODEL_ROLE_TTS,        /**< TTS model, every spoken clip */
    MODEL_ROLE_LIVE,       /**< Live model, hands-free sessions */
    MODEL_ROLE_COUNT,
} model_role_t;

/** Call once at boot, before feature_flags_init() and the tasks that make
 *  requests. Until then (or if the mutex cannot be made) every role uses the
 *  build's id. */
void model_select_init(void);

/** "planner", "narrate", ... for logs and `flags`. */
const char *model_role_name(model_role_t role);

/** The flag key for @p role ("model-planner", ...). */
const char *model_role_flag(model_role_t role);

/** Copy the id to request now into @p out (MODEL_ID_MAX fits any). Safe from
 *  any task, also before the first flag arrives. */
void model_select_get(model_role_t role, char *out, size_t cap);

/** Longest URL model_select_url() writes, with the NUL. */
#define MODEL_URL_MAX 160

/** "https://generativelanguage.googleapis.com/v1beta/models/<id><suffix>",
 *  with @p suffix such as ":generateContent". */
void model_select_url(model_role_t role, const char *suffix, char *out, size_t cap);

/** Set or clear (NULL, "", invalid) the flag's id. True when it changed. */
bool model_select_set_flag(model_role_t role, const char *id);

/** Record an HTTP request's status (2xx resets, 404 counts, others ignored). */
void model_select_note_http(model_role_t role, int status);

/** Record a request's outcome directly (the Live session). */
void model_select_note(model_role_t role, model_result_t result);

/** One line per role for `flags`: id in use, and whether it is the flag's,
 *  the build's or a fall back. */
void model_select_print(void);

#ifdef __cplusplus
}
#endif
