/**
 * @file model_choice_core.c
 * @brief See model_choice_core.h.
 */
#include "model_choice_core.h"

#include <stdio.h>
#include <string.h>

bool model_id_valid(const char *id)
{
    if (id == NULL || id[0] < 'a' || id[0] > 'z') {
        return false;
    }
    size_t n = 0;
    for (const char *p = id; *p != '\0'; p++, n++) {
        const char c = *p;
        const bool ok =
            (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '.' || c == '-' || c == '_';
        if (!ok || n + 1 >= MODEL_ID_MAX) {
            return false;
        }
    }
    return true;
}

model_result_t model_result_from_http(int status)
{
    if (status >= 200 && status < 300) {
        return MODEL_RESULT_OK;
    }
    return status == 404 ? MODEL_RESULT_NOT_FOUND : MODEL_RESULT_OTHER;
}

void model_choice_init(model_choice_t *m, const char *builtin, uint8_t threshold)
{
    memset(m, 0, sizeof(*m));
    m->builtin = builtin;
    m->threshold = threshold ? threshold : 1;
}

bool model_choice_set_flag(model_choice_t *m, const char *id)
{
    const char *want = model_id_valid(id) ? id : "";
    if (strcmp(m->flag, want) == 0) {
        return false;
    }
    snprintf(m->flag, sizeof(m->flag), "%s", want);
    m->misses = 0;
    m->fell_back = false;
    return true;
}

bool model_choice_flagged(const model_choice_t *m)
{
    return m->flag[0] != '\0' && !m->fell_back;
}

const char *model_choice_effective(const model_choice_t *m)
{
    return model_choice_flagged(m) ? m->flag : m->builtin;
}

bool model_choice_fell_back(const model_choice_t *m)
{
    return m->fell_back;
}

bool model_choice_note(model_choice_t *m, model_result_t result)
{
    if (!model_choice_flagged(m)) {
        return false;
    }
    if (result == MODEL_RESULT_OK) {
        m->misses = 0;
        return false;
    }
    if (result != MODEL_RESULT_NOT_FOUND) {
        return false;
    }
    if (++m->misses < m->threshold) {
        return false;
    }
    m->fell_back = true;
    return true;
}
