/**
 * @file test_model_choice_core.c
 * @brief Host tests for model_choice_core.c: which Gemini model id a request
 *        uses when a flag names one, and the fall back to the build's id
 *        after repeated "model not found" answers.
 */

#include "model_choice_core.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static int test_count = 0;

static void test_assert(int cond, const char *file, int line, const char *expr)
{
    if (!cond) {
        printf("FAIL: %s:%d assertion failed: %s\n", file, line, expr);
        fflush(stdout);
        assert(cond);
    }
}

#define ASSERT(cond) test_assert((cond), __FILE__, __LINE__, #cond)
#define RUN(fn)                                          \
    do {                                                 \
        printf("[%d] Running: %s\n", ++test_count, #fn); \
        fn();                                            \
    } while (0)

#define BUILTIN "gemini-robotics-er-2-preview"

static void ids_are_checked(void)
{
    ASSERT(model_id_valid("gemini-robotics-er-2-preview"));
    ASSERT(model_id_valid("gemini-3.8-flash-tts"));
    ASSERT(model_id_valid("gemini-flash-latest"));
    ASSERT(!model_id_valid(NULL));
    ASSERT(!model_id_valid(""));
    ASSERT(!model_id_valid("models/gemini-flash")); /* the prefix is added */
    ASSERT(!model_id_valid("gemini flash"));
    ASSERT(!model_id_valid("gemini-flash:generateContent"));
    ASSERT(!model_id_valid("gemini-flash?key=x"));
    ASSERT(!model_id_valid("Gemini-Flash"));
    ASSERT(!model_id_valid("-gemini"));
    char longid[MODEL_ID_MAX + 1];
    memset(longid, 'a', sizeof(longid) - 1);
    longid[sizeof(longid) - 1] = '\0';
    ASSERT(!model_id_valid(longid));
    longid[MODEL_ID_MAX - 1] = '\0';
    ASSERT(model_id_valid(longid));
}

static void builtin_until_a_flag_names_one(void)
{
    model_choice_t m;
    model_choice_init(&m, BUILTIN, 3);
    ASSERT(strcmp(model_choice_effective(&m), BUILTIN) == 0);
    ASSERT(!model_choice_flagged(&m));

    ASSERT(model_choice_set_flag(&m, "gemini-robotics-er-3-preview"));
    ASSERT(strcmp(model_choice_effective(&m), "gemini-robotics-er-3-preview") == 0);
    ASSERT(model_choice_flagged(&m));
    /* The same value again changes nothing. */
    ASSERT(!model_choice_set_flag(&m, "gemini-robotics-er-3-preview"));
    /* Cleared: back to the build's id. */
    ASSERT(model_choice_set_flag(&m, NULL));
    ASSERT(strcmp(model_choice_effective(&m), BUILTIN) == 0);
    ASSERT(!model_choice_set_flag(&m, ""));
}

static void invalid_flag_reads_as_none(void)
{
    model_choice_t m;
    model_choice_init(&m, BUILTIN, 3);
    ASSERT(model_choice_set_flag(&m, "gemini-x"));
    ASSERT(model_choice_set_flag(&m, "models/gemini-y")); /* invalid: cleared */
    ASSERT(strcmp(model_choice_effective(&m), BUILTIN) == 0);
    ASSERT(!model_choice_flagged(&m));
}

static void falls_back_after_threshold_not_found(void)
{
    model_choice_t m;
    model_choice_init(&m, BUILTIN, 3);
    model_choice_set_flag(&m, "gemini-typo");
    ASSERT(!model_choice_note(&m, MODEL_RESULT_NOT_FOUND));
    ASSERT(!model_choice_note(&m, MODEL_RESULT_NOT_FOUND));
    ASSERT(strcmp(model_choice_effective(&m), "gemini-typo") == 0);
    ASSERT(model_choice_note(&m, MODEL_RESULT_NOT_FOUND)); /* this call fell back */
    ASSERT(strcmp(model_choice_effective(&m), BUILTIN) == 0);
    ASSERT(model_choice_fell_back(&m));
    /* Latched: the build's id 404s too (it was retired), still no flapping. */
    ASSERT(!model_choice_note(&m, MODEL_RESULT_NOT_FOUND));
    ASSERT(!model_choice_note(&m, MODEL_RESULT_OK));
    ASSERT(strcmp(model_choice_effective(&m), BUILTIN) == 0);
    /* The same flag value polled again keeps the fall back. */
    ASSERT(!model_choice_set_flag(&m, "gemini-typo"));
    ASSERT(model_choice_fell_back(&m));
    /* A new value is tried afresh. */
    ASSERT(model_choice_set_flag(&m, "gemini-fixed"));
    ASSERT(!model_choice_fell_back(&m));
    ASSERT(strcmp(model_choice_effective(&m), "gemini-fixed") == 0);
}

static void success_and_other_errors(void)
{
    model_choice_t m;
    model_choice_init(&m, BUILTIN, 2);
    model_choice_set_flag(&m, "gemini-new");
    /* A success resets the run; other failures (429, network) do not count. */
    ASSERT(!model_choice_note(&m, MODEL_RESULT_NOT_FOUND));
    ASSERT(!model_choice_note(&m, MODEL_RESULT_OK));
    ASSERT(!model_choice_note(&m, MODEL_RESULT_NOT_FOUND));
    ASSERT(!model_choice_note(&m, MODEL_RESULT_OTHER));
    ASSERT(strcmp(model_choice_effective(&m), "gemini-new") == 0);
    ASSERT(model_choice_note(&m, MODEL_RESULT_NOT_FOUND));
    ASSERT(strcmp(model_choice_effective(&m), BUILTIN) == 0);
}

static void builtin_never_falls_back(void)
{
    /* With no flag there is nothing to fall back to. */
    model_choice_t m;
    model_choice_init(&m, BUILTIN, 1);
    ASSERT(!model_choice_note(&m, MODEL_RESULT_NOT_FOUND));
    ASSERT(!model_choice_fell_back(&m));
}

static void http_status_mapping(void)
{
    ASSERT(model_result_from_http(200) == MODEL_RESULT_OK);
    ASSERT(model_result_from_http(204) == MODEL_RESULT_OK);
    ASSERT(model_result_from_http(404) == MODEL_RESULT_NOT_FOUND);
    ASSERT(model_result_from_http(400) == MODEL_RESULT_OTHER);
    ASSERT(model_result_from_http(429) == MODEL_RESULT_OTHER);
    ASSERT(model_result_from_http(0) == MODEL_RESULT_OTHER);
    ASSERT(model_result_from_http(-1) == MODEL_RESULT_OTHER);
}

int main(void)
{
    RUN(ids_are_checked);
    RUN(builtin_until_a_flag_names_one);
    RUN(invalid_flag_reads_as_none);
    RUN(falls_back_after_threshold_not_found);
    RUN(success_and_other_errors);
    RUN(builtin_never_falls_back);
    RUN(http_status_mapping);
    printf("model_choice_core: %d tests passed\n", test_count);
    return 0;
}
