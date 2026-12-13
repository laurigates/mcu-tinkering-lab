/**
 * @file test_context_core.c
 * @brief Host tests for the shared context ring (ADR-043 step 2).
 *
 * Pins what the prompts depend on and a bench cannot stage: whole entries
 * dropped (oldest first) rather than a line cut mid-quote, quotes and
 * newlines in a transcript neutralised, UTF-8 kept whole when a long line is
 * shortened, entries past the age limit left out, and the day-49 wrap.
 */

#include <stdio.h>
#include <string.h>

#include "context_core.h"

static int g_failures;

#define ASSERT(cond)                                                 \
    do {                                                             \
        if (!(cond)) {                                               \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            fflush(stdout);                                          \
            g_failures++;                                            \
        }                                                            \
    } while (0)

static context_ring_t g_ring;

#define TEST(name)                  \
    static void name(void);         \
    static void run_##name(void)    \
    {                               \
        printf("- %s\n", #name);    \
        context_ring_init(&g_ring); \
        name();                     \
    }                               \
    static void name(void)

TEST(test_an_empty_ring_writes_nothing)
{
    char out[CONTEXT_CLAUSE_MAX];
    ASSERT(context_ring_lines(&g_ring, 1000, out, sizeof(out)) == 0u);
    ASSERT(out[0] == '\0');
    ASSERT(!context_ring_heard_since(&g_ring, 0, 1000));
}

TEST(test_lines_come_oldest_first_with_age_and_speaker)
{
    context_ring_add(&g_ring, CONTEXT_HEARD, "what are you looking at", 10000);
    context_ring_add(&g_ring, CONTEXT_SAID_LIVE, "a red ball", 12000);
    context_ring_add(&g_ring, CONTEXT_SAID_TOY, "Teddy: hello Teddy", 100000);
    char out[CONTEXT_CLAUSE_MAX];
    const size_t n = context_ring_lines(&g_ring, 130000, out, sizeof(out));
    ASSERT(n == strlen(out));
    const char *heard = strstr(out, "2 min ago, a person said: \"what are you looking at\"");
    const char *said = strstr(out, "1 min ago, you answered: \"a red ball\"");
    const char *toy = strstr(out, "30 s ago, you greeted a toy: \"Teddy: hello Teddy\"");
    ASSERT(heard != NULL && said != NULL && toy != NULL);
    ASSERT(heard < said && said < toy);
}

TEST(test_what_the_robot_saw_reads_as_its_own_observation)
{
    context_ring_add(&g_ring, CONTEXT_SAW, "a mug on a desk", 1000);
    char out[CONTEXT_CLAUSE_MAX];
    context_ring_lines(&g_ring, 6000, out, sizeof(out));
    ASSERT(strstr(out, "5 s ago, you saw: \"a mug on a desk\"") != NULL);
    /* Not a person's words. */
    ASSERT(!context_ring_heard_since(&g_ring, 0, 6000));
}

TEST(test_entries_past_the_age_limit_are_left_out)
{
    context_ring_add(&g_ring, CONTEXT_SAID_PLANNER, "old remark", 1000);
    context_ring_add(&g_ring, CONTEXT_SAID_PLANNER, "new remark", 1000 + CONTEXT_MAX_AGE_MS);
    char out[CONTEXT_CLAUSE_MAX];
    (void)context_ring_lines(&g_ring, 1001 + CONTEXT_MAX_AGE_MS, out, sizeof(out));
    ASSERT(strstr(out, "old remark") == NULL);
    ASSERT(strstr(out, "new remark") != NULL);
}

TEST(test_an_empty_or_null_text_is_not_added)
{
    context_ring_add(&g_ring, CONTEXT_HEARD, "", 1000);
    context_ring_add(&g_ring, CONTEXT_HEARD, NULL, 1000);
    context_ring_add(&g_ring, CONTEXT_HEARD, "   ", 1000);
    char out[CONTEXT_CLAUSE_MAX];
    ASSERT(context_ring_lines(&g_ring, 2000, out, sizeof(out)) == 0u);
}

TEST(test_quotes_and_newlines_are_neutralised)
{
    context_ring_add(&g_ring, CONTEXT_HEARD, "say \"stop\"\nnow\\ok", 1000);
    char out[CONTEXT_CLAUSE_MAX];
    (void)context_ring_lines(&g_ring, 2000, out, sizeof(out));
    ASSERT(strstr(out, "\"say 'stop' now/ok\"") != NULL);
    ASSERT(strchr(out, '\n') == NULL);
}

TEST(test_a_long_line_is_shortened_on_a_utf8_boundary)
{
    char text[CONTEXT_TEXT_MAX * 2];
    size_t i = 0;
    while (i + 2 < sizeof(text) - 1) {
        text[i++] = (char)0xC3; /* "ä" */
        text[i++] = (char)0xA4;
    }
    text[i] = '\0';
    context_ring_add(&g_ring, CONTEXT_HEARD, text, 1000);
    char out[CONTEXT_CLAUSE_MAX];
    (void)context_ring_lines(&g_ring, 2000, out, sizeof(out));
    const char *q = strchr(out, '"');
    ASSERT(q != NULL);
    if (q == NULL) {
        return;
    }
    const char *end = strchr(q + 1, '"');
    ASSERT(end != NULL);
    if (end == NULL) {
        return;
    }
    /* Whole two-byte characters only, and inside the entry's cap. */
    ASSERT(((size_t)(end - q - 1)) % 2u == 0u);
    ASSERT((size_t)(end - q - 1) < CONTEXT_TEXT_MAX);
}

TEST(test_a_full_ring_keeps_the_newest)
{
    char line[32];
    for (int i = 0; i < CONTEXT_ENTRIES + 3; i++) {
        snprintf(line, sizeof(line), "line %d", i);
        context_ring_add(&g_ring, CONTEXT_SAID_PLANNER, line, 1000u + (uint32_t)i);
    }
    char out[CONTEXT_CLAUSE_MAX * 2];
    (void)context_ring_lines(&g_ring, 5000, out, sizeof(out));
    ASSERT(strstr(out, "\"line 2\"") == NULL);
    ASSERT(strstr(out, "\"line 3\"") != NULL);
    snprintf(line, sizeof(line), "\"line %d\"", CONTEXT_ENTRIES + 2);
    ASSERT(strstr(out, line) != NULL);
}

TEST(test_a_small_buffer_drops_whole_entries_oldest_first)
{
    context_ring_add(&g_ring, CONTEXT_HEARD, "first thing said", 1000);
    context_ring_add(&g_ring, CONTEXT_SAID_LIVE, "second thing said", 2000);
    char full[CONTEXT_CLAUSE_MAX];
    const size_t n = context_ring_lines(&g_ring, 3000, full, sizeof(full));
    char small[CONTEXT_CLAUSE_MAX];
    /* Room for the newest line alone. */
    const size_t m = context_ring_lines(&g_ring, 3000, small, n - 10u);
    ASSERT(m > 0u && m < n);
    ASSERT(strstr(small, "first thing said") == NULL);
    ASSERT(strstr(small, "\"second thing said\"") != NULL);
    /* No room for any whole line: nothing, never a fragment. */
    ASSERT(context_ring_lines(&g_ring, 3000, small, 8) == 0u);
    ASSERT(small[0] == '\0');
}

TEST(test_heard_since_sees_only_the_person)
{
    context_ring_add(&g_ring, CONTEXT_SAID_LIVE, "hello", 5000);
    ASSERT(!context_ring_heard_since(&g_ring, 0, 6000));
    context_ring_add(&g_ring, CONTEXT_HEARD, "hi robot", 7000);
    ASSERT(context_ring_heard_since(&g_ring, 6000, 8000));
    ASSERT(!context_ring_heard_since(&g_ring, 7001, 8000));
}

TEST(test_the_day_49_wrap_keeps_ages_right)
{
    const uint32_t said = 0xFFFFFFFFu - 9999u; /* 10 s before the wrap */
    context_ring_add(&g_ring, CONTEXT_HEARD, "across the wrap", said);
    char out[CONTEXT_CLAUSE_MAX];
    (void)context_ring_lines(&g_ring, 5000u, out, sizeof(out));
    ASSERT(strstr(out, "15 s ago, a person said: \"across the wrap\"") != NULL);
    ASSERT(context_ring_heard_since(&g_ring, said - 1u, 5000u));
}

TEST(test_kind_names)
{
    ASSERT(strcmp(context_kind_name(CONTEXT_HEARD), "heard") == 0);
    ASSERT(strcmp(context_kind_name(CONTEXT_SAID_LIVE), "live") == 0);
    ASSERT(strcmp(context_kind_name(CONTEXT_SAID_PLANNER), "remark") == 0);
    ASSERT(strcmp(context_kind_name(CONTEXT_SAID_TOY), "toy") == 0);
    ASSERT(strcmp(context_kind_name(CONTEXT_SAW), "saw") == 0);
    ASSERT(strcmp(context_kind_name((context_kind_t)42), "?") == 0);
}

int main(void)
{
    printf("context_core host tests\n");
    run_test_an_empty_ring_writes_nothing();
    run_test_lines_come_oldest_first_with_age_and_speaker();
    run_test_entries_past_the_age_limit_are_left_out();
    run_test_an_empty_or_null_text_is_not_added();
    run_test_quotes_and_newlines_are_neutralised();
    run_test_a_long_line_is_shortened_on_a_utf8_boundary();
    run_test_a_full_ring_keeps_the_newest();
    run_test_a_small_buffer_drops_whole_entries_oldest_first();
    run_test_heard_since_sees_only_the_person();
    run_test_the_day_49_wrap_keeps_ages_right();
    run_test_kind_names();
    run_test_what_the_robot_saw_reads_as_its_own_observation();
    if (g_failures) {
        printf("%d failure(s)\n", g_failures);
        return 1;
    }
    printf("all passed\n");
    return 0;
}
