/**
 * @file model_choice_core.h
 * @brief Which Gemini model id a request uses: the build's id, or one a
 *        feature flag names, with a fall back to the build's id after
 *        repeated "model not found" answers. No ESP-IDF dependency;
 *        compiled unmodified by test/test_model_choice_core.c.
 *
 * Why: a preview model is retired on Google's schedule, not ours. A flag
 * moves the robot to its successor without an OTA, and the fall back keeps a
 * typo in the flag file from silencing the planner or the voice.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Longest model id kept, including the NUL. */
#define MODEL_ID_MAX 48

/** A bare id: lower-case letters, digits, '.', '-' and '_', starting with a
 *  letter, under MODEL_ID_MAX. No "models/" prefix, no ':' or query. */
bool model_id_valid(const char *id);

typedef enum {
    MODEL_RESULT_OK,        /**< the model answered */
    MODEL_RESULT_NOT_FOUND, /**< the model id was refused (HTTP 404, Live closed before setup) */
    MODEL_RESULT_OTHER,     /**< anything else: quota, network, server; not counted */
} model_result_t;

/** 2xx: OK; 404: NOT_FOUND; anything else, including a transport error: OTHER. */
model_result_t model_result_from_http(int status);

typedef struct {
    const char *builtin;     /**< the build's id (a Kconfig string); never NULL */
    char flag[MODEL_ID_MAX]; /**< the flag's id, or "" */
    uint8_t threshold;       /**< NOT_FOUND answers in a row that fall back */
    uint8_t misses;
    bool fell_back; /**< latched until the flag's value changes */
} model_choice_t;

void model_choice_init(model_choice_t *m, const char *builtin, uint8_t threshold);

/**
 * Set the flag's id; NULL, "" or an invalid id clear it. A changed value
 * resets the miss count and the fall back.
 * @return true when the stored value changed.
 */
bool model_choice_set_flag(model_choice_t *m, const char *id);

/** The id to request now. */
const char *model_choice_effective(const model_choice_t *m);

/** A flag names a model and it has not fallen back. */
bool model_choice_flagged(const model_choice_t *m);

bool model_choice_fell_back(const model_choice_t *m);

/** Record a request's outcome. @return true when this call fell back. */
bool model_choice_note(model_choice_t *m, model_result_t result);

#ifdef __cplusplus
}
#endif
