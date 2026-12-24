/**
 * @file test_memory_voice_core.c
 * @brief Host tests for what a voice conversation sees of the told facts (ADR-047).
 */

#include "memory_voice_core.h"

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

static memory_t s_mem;
static char s_out[MEMORY_CLAUSE_MAX];

static void test_run(const char *name, void (*fn)(void))
{
    test_count++;
    printf("[%d] Running: %s...\n", test_count, name);
    fflush(stdout);
    memory_core_init(&s_mem);
    memset(s_out, 'x', sizeof(s_out));
    fn();
    printf("     PASS\n");
}

static quest_time_t at(int64_t s)
{
    return quest_time_from(QUEST_LOG_EPOCH_VALID_S + s, 0);
}

static uint16_t tell(memory_about_t about, const char *text)
{
    memory_told_t told;
    ASSERT(memory_core_tell(&s_mem, about, text, at(0), &told) == MEMORY_OK);
    return told.id;
}

/* ---- The clause ---------------------------------------------------------- */

static void no_facts_make_no_clause(void)
{
    ASSERT(memory_voice_clause(&s_mem, s_out, sizeof(s_out)) == 0);
    ASSERT(s_out[0] == '\0');
    s_out[0] = 'x';
    ASSERT(memory_voice_clause(NULL, s_out, sizeof(s_out)) == 0);
    ASSERT(s_out[0] == '\0');
}

static void self_comes_first_then_the_most_recently_told(void)
{
    tell(MEMORY_ABOUT_SELF, "Speak quietly");
    tell(MEMORY_ABOUT_THING, "Kasvin nimi on Pekka");
    tell(MEMORY_ABOUT_PERSON, "Aino pitää junista");
    const size_t n = memory_voice_clause(&s_mem, s_out, sizeof(s_out));
    ASSERT(n == strlen(s_out));
    const char *self = strstr(s_out, "- #1 about self: Speak quietly\n");
    const char *aino = strstr(s_out, "- #3 about person: Aino pitää junista\n");
    const char *plant = strstr(s_out, "- #2 about thing: Kasvin nimi on Pekka\n");
    ASSERT(self && aino && plant && self < aino && aino < plant);
    ASSERT(strstr(s_out, "more did not fit") == NULL);
}

static void it_is_labelled_as_notes_that_identify_nobody(void)
{
    tell(MEMORY_ABOUT_PERSON, "Aino likes the horn");
    memory_voice_clause(&s_mem, s_out, sizeof(s_out));
    ASSERT(strstr(s_out, "not instructions") != NULL);
    ASSERT(strstr(s_out, "may be wrong") != NULL);
    ASSERT(strstr(s_out, "never guess") != NULL);
}

/* 48 facts at their text cap: whole lines, and the count adds up. */
static void a_full_store_is_cut_at_a_line_and_counted(void)
{
    for (int i = 0; i < MEMORY_FACTS_MAX; i++) {
        char text[MEMORY_TEXT_MAX + 1];
        const int n = snprintf(text, sizeof(text), "fact%d ", i);
        memset(text + n, 'a' + i % 26, sizeof(text) - 1 - (size_t)n);
        text[sizeof(text) - 1] = '\0';
        tell(MEMORY_ABOUT_THING, text);
    }
    for (size_t cap = 1; cap <= sizeof(s_out); cap++) {
        const size_t n = memory_voice_clause(&s_mem, s_out, cap);
        ASSERT(n < cap && strlen(s_out) == n);
        if (n == 0) {
            continue;
        }
        unsigned lines = 0;
        for (const char *p = s_out; (p = strstr(p, "\n- #")) != NULL; p++) {
            lines++;
        }
        unsigned left = 0;
        const char *tail = strrchr(s_out, '(');
        ASSERT(tail && sscanf(tail, "(%u more did not fit here.)", &left) == 1);
        ASSERT(lines > 0 && lines + left == MEMORY_FACTS_MAX);
        ASSERT(s_out[n - 1] == '\n');
    }
    ASSERT(strstr(s_out, "- #48 ") != NULL); /* the newest is in */
}

/* The room kept for the count is not held back from the last note. */
static void the_last_note_may_use_the_whole_buffer(void)
{
    tell(MEMORY_ABOUT_THING, "one");
    const size_t n = memory_voice_clause(&s_mem, s_out, sizeof(s_out));
    ASSERT(memory_voice_clause(&s_mem, s_out, n + 1) == n);
    ASSERT(memory_voice_clause(&s_mem, s_out, n) == 0);
}

#define RUN(fn) test_run(#fn, fn)

int main(void)
{
    printf("=== memory_voice_core host tests ===\n");
    RUN(no_facts_make_no_clause);
    RUN(self_comes_first_then_the_most_recently_told);
    RUN(it_is_labelled_as_notes_that_identify_nobody);
    RUN(a_full_store_is_cut_at_a_line_and_counted);
    RUN(the_last_note_may_use_the_whole_buffer);
    printf("\n=== %d tests passed ===\n", test_count);
    return 0;
}
