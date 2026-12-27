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
static memory_session_t s_session;
static char s_out[MEMORY_CLAUSE_MAX];

static void test_run(const char *name, void (*fn)(void))
{
    test_count++;
    printf("[%d] Running: %s...\n", test_count, name);
    fflush(stdout);
    memory_core_init(&s_mem);
    memset(&s_session, 0, sizeof(s_session));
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
    ASSERT(memory_voice_clause(&s_mem, NULL, s_out, sizeof(s_out)) == 0);
    ASSERT(s_out[0] == '\0');
    s_out[0] = 'x';
    ASSERT(memory_voice_clause(NULL, NULL, s_out, sizeof(s_out)) == 0);
    ASSERT(s_out[0] == '\0');
}

static void self_comes_first_then_the_most_recently_told(void)
{
    tell(MEMORY_ABOUT_SELF, "Speak quietly");
    tell(MEMORY_ABOUT_THING, "Kasvin nimi on Pekka");
    tell(MEMORY_ABOUT_PERSON, "Aino pitää junista");
    const size_t n = memory_voice_clause(&s_mem, NULL, s_out, sizeof(s_out));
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
    memory_voice_clause(&s_mem, NULL, s_out, sizeof(s_out));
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
        const size_t n = memory_voice_clause(&s_mem, NULL, s_out, cap);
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
    const size_t n = memory_voice_clause(&s_mem, NULL, s_out, sizeof(s_out));
    ASSERT(memory_voice_clause(&s_mem, NULL, s_out, n + 1) == n);
    ASSERT(memory_voice_clause(&s_mem, NULL, s_out, n) == 0);
}

/* ---- remember ------------------------------------------------------------ */

static memory_voice_did_t remember(const char *about, const char *text)
{
    return memory_voice_remember(&s_mem, &s_session, about, text, 0, true, at(10), s_out,
                                 sizeof(s_out));
}

static memory_voice_did_t correct(uint16_t id, const char *about, const char *text)
{
    return memory_voice_remember(&s_mem, &s_session, about, text, id, true, at(20), s_out,
                                 sizeof(s_out));
}

static memory_voice_did_t forget(uint16_t id)
{
    return memory_voice_forget(&s_mem, &s_session, id, true, s_out, sizeof(s_out));
}

static void a_fact_is_stored_and_the_answer_quotes_it(void)
{
    const memory_voice_did_t did = remember("thing", " Kasvin nimi\ton Pekka ");
    ASSERT(did.changed && did.id == 1 && did.evicted_id == 0);
    ASSERT(memory_core_find(&s_mem, 1)->about == MEMORY_ABOUT_THING);
    ASSERT(strstr(s_out, "note #1: \"Kasvin nimi on Pekka\"") != NULL);
    ASSERT(strstr(s_out, "say this fact back") != NULL);
}

static void the_fourth_fact_of_a_session_is_refused(void)
{
    ASSERT(remember("thing", "one").changed && remember("thing", "two").changed);
    ASSERT(remember("thing", "one").changed); /* a repeat does not count */
    ASSERT(remember("thing", "three").changed);
    ASSERT(!remember("thing", "four").changed);
    ASSERT(strstr(s_out, "Not stored") != NULL);
    ASSERT(s_mem.fact_count == 3);
    memset(&s_session, 0, sizeof(s_session));
    ASSERT(remember("thing", "four").changed);
}

static void a_session_that_heard_nothing_changes_nothing(void)
{
    tell(MEMORY_ABOUT_THING, "one");
    memory_voice_clause(&s_mem, &s_session, s_out, sizeof(s_out));
    ASSERT(!memory_voice_remember(&s_mem, &s_session, "thing", "two", 0, false, at(0), s_out,
                                  sizeof(s_out))
                .changed);
    ASSERT(!memory_voice_forget(&s_mem, &s_session, 1, false, s_out, sizeof(s_out)).changed);
    ASSERT(s_mem.fact_count == 1);
}

static void bad_arguments_store_nothing(void)
{
    ASSERT(!remember("weather", "It rains").changed);
    ASSERT(!remember("", "It rains").changed);
    ASSERT(!remember("thing", " ").changed);
    ASSERT(s_mem.fact_count == 0 && s_session.stored == 0);
}

static void memory_switched_off_mid_session_is_said(void)
{
    ASSERT(
        !memory_voice_remember(NULL, &s_session, "thing", "x", 0, true, at(0), s_out, sizeof(s_out))
             .changed);
    ASSERT(strstr(s_out, "not available") != NULL);
    ASSERT(!memory_voice_forget(NULL, &s_session, 1, true, s_out, sizeof(s_out)).changed);
}

/* ---- forget -------------------------------------------------------------- */

static void forget_takes_only_a_note_the_model_was_shown(void)
{
    tell(MEMORY_ABOUT_THING, "one");
    ASSERT(!forget(1).changed); /* in the store, not in this session */
    ASSERT(s_mem.fact_count == 1);
    memory_voice_clause(&s_mem, &s_session, s_out, sizeof(s_out));
    const memory_voice_did_t did = forget(1);
    ASSERT(did.changed && did.id == 1 && s_mem.fact_count == 0);
    ASSERT(strstr(s_out, "Forgot note #1: \"one\"") != NULL);
    ASSERT(!forget(1).changed); /* already gone */
    ASSERT(!forget(0).changed);
}

static void a_correction_stores_the_new_and_forgets_the_old(void)
{
    tell(MEMORY_ABOUT_THING, "Kasvin nimi on Pekka");
    memory_voice_clause(&s_mem, &s_session, s_out, sizeof(s_out));
    ASSERT(remember("thing", "Kasvin nimi on Ville").id == 2);
    ASSERT(forget(1).changed);
    ASSERT(s_mem.fact_count == 1 && strstr(s_mem.facts[0].text, "Ville") != NULL);
    memory_voice_new_ask(&s_session);
    ASSERT(forget(2).changed); /* stored in this session, so known to it */
}

/* "pekka" to "Pekka" is the same words: the note is rewritten in place, and the
 * forget that follows a correction names the same note. */
static void a_correction_of_the_spelling_survives_its_forget(void)
{
    tell(MEMORY_ABOUT_THING, "kasvin nimi on pekka");
    memory_voice_clause(&s_mem, &s_session, s_out, sizeof(s_out));
    ASSERT(remember("thing", "Kasvin nimi on Pekka.").id == 1);
    ASSERT(!forget(1).changed);
    ASSERT(strstr(s_out, "Kept note #1") != NULL && strstr(s_out, "Pekka") != NULL);
    ASSERT(s_mem.fact_count == 1 && strstr(s_mem.facts[0].text, "Pekka") != NULL);
    memory_voice_new_ask(&s_session);
    ASSERT(forget(1).changed); /* asked for later */
}

static void a_correction_that_was_not_stored_keeps_the_old_note(void)
{
    tell(MEMORY_ABOUT_THING, "Kasvin nimi on Pekka");
    memory_voice_clause(&s_mem, &s_session, s_out, sizeof(s_out));
    ASSERT(remember("thing", "one").changed && remember("thing", "two").changed);
    ASSERT(remember("thing", "three").changed);
    ASSERT(!remember("thing", "Kasvin nimi on Ville").changed);
    ASSERT(!forget(1).changed);
    ASSERT(strstr(s_out, "was not stored") != NULL);
    ASSERT(memory_core_find(&s_mem, 1) != NULL);
    memory_voice_new_ask(&s_session);
    ASSERT(forget(1).changed);
}

static void a_retry_that_is_stored_lets_the_old_note_go(void)
{
    tell(MEMORY_ABOUT_THING, "Kasvin nimi on Pekka");
    memory_voice_clause(&s_mem, &s_session, s_out, sizeof(s_out));
    ASSERT(!remember("plant", "Kasvin nimi on Ville").changed);
    ASSERT(!forget(1).changed);
    ASSERT(remember("thing", "Kasvin nimi on Ville").changed);
    ASSERT(forget(1).changed);
}

/* The other order: the deletion makes room for the new version. */
static void a_correction_may_forget_first_at_the_cap(void)
{
    tell(MEMORY_ABOUT_THING, "Kasvin nimi on Pekka");
    memory_voice_clause(&s_mem, &s_session, s_out, sizeof(s_out));
    ASSERT(remember("thing", "one").changed && remember("thing", "two").changed);
    ASSERT(remember("thing", "three").changed);
    ASSERT(forget(1).changed);
    ASSERT(remember("thing", "Kasvin nimi on Ville").changed);
    ASSERT(!remember("thing", "four").changed);
}

static void replaces_rewrites_the_note_in_one_call(void)
{
    tell(MEMORY_ABOUT_THING, "Kasvin nimi on Pekka");
    memory_voice_clause(&s_mem, &s_session, s_out, sizeof(s_out));
    const memory_voice_did_t did = correct(1, "thing", "Kasvin nimi on Ville");
    ASSERT(did.changed && did.id == 1 && did.evicted_id == 0);
    ASSERT(strstr(s_out, "Corrected note #1: \"Kasvin nimi on Ville\"") != NULL);
    ASSERT(s_mem.fact_count == 1 && s_session.stored == 0);
    ASSERT(!forget(1).changed); /* a model that forgets the old one as well */
    ASSERT(s_mem.fact_count == 1);
}

static void a_correction_works_at_the_cap_and_a_bad_one_changes_nothing(void)
{
    tell(MEMORY_ABOUT_THING, "Kasvin nimi on Pekka");
    memory_voice_clause(&s_mem, &s_session, s_out, sizeof(s_out));
    remember("thing", "one");
    remember("thing", "two");
    remember("thing", "three");
    ASSERT(!correct(1, "thing", " ").changed);
    ASSERT(strstr(memory_core_find(&s_mem, 1)->text, "Pekka") != NULL);
    ASSERT(correct(1, "thing", "Kasvin nimi on Ville").changed);
    ASSERT(s_mem.fact_count == 4);
}

/* A number the session was not shown is a guess: that note stays. */
static void replaces_of_an_unknown_note_stores_a_new_fact(void)
{
    tell(MEMORY_ABOUT_THING, "Kasvin nimi on Pekka");
    ASSERT(correct(1, "thing", "Auton nimi on Ville").id == 2);
    ASSERT(correct(9, "thing", "Kissan nimi on Miisu").id == 3);
    ASSERT(s_mem.fact_count == 3 && s_session.stored == 2);
}

/* The clause left a note out, so its number is unknown to the session. */
static void a_note_left_out_of_the_clause_cannot_be_forgotten(void)
{
    for (int i = 0; i < MEMORY_FACTS_MAX; i++) {
        char text[MEMORY_TEXT_MAX];
        snprintf(text, sizeof(text), "fact%d %0100d", i, i);
        tell(MEMORY_ABOUT_THING, text);
    }
    memory_voice_clause(&s_mem, &s_session, s_out, sizeof(s_out));
    ASSERT(!forget(1).changed);
    ASSERT(forget(MEMORY_FACTS_MAX).changed);
}

/* live_session.c gives each answer 336 bytes. */
static void the_longest_fact_fits_its_answer(void)
{
    char text[MEMORY_TEXT_MAX + 1];
    memset(text, 'a', sizeof(text) - 1);
    text[sizeof(text) - 1] = '\0';
    remember("person", text);
    ASSERT(strlen(s_out) < 336);
    ASSERT(!forget(1).changed); /* kept: just written */
    ASSERT(strlen(s_out) < 336);
    memory_voice_new_ask(&s_session);
    ASSERT(!remember("plant", "x").changed && !forget(1).changed); /* kept: not stored */
    ASSERT(strlen(s_out) < 336);
    memory_voice_new_ask(&s_session);
    ASSERT(forget(1).changed);
    ASSERT(strlen(s_out) < 336);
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
    RUN(a_fact_is_stored_and_the_answer_quotes_it);
    RUN(the_fourth_fact_of_a_session_is_refused);
    RUN(a_session_that_heard_nothing_changes_nothing);
    RUN(bad_arguments_store_nothing);
    RUN(memory_switched_off_mid_session_is_said);
    RUN(forget_takes_only_a_note_the_model_was_shown);
    RUN(a_correction_stores_the_new_and_forgets_the_old);
    RUN(replaces_rewrites_the_note_in_one_call);
    RUN(a_correction_works_at_the_cap_and_a_bad_one_changes_nothing);
    RUN(replaces_of_an_unknown_note_stores_a_new_fact);
    RUN(a_correction_of_the_spelling_survives_its_forget);
    RUN(a_correction_that_was_not_stored_keeps_the_old_note);
    RUN(a_retry_that_is_stored_lets_the_old_note_go);
    RUN(a_correction_may_forget_first_at_the_cap);
    RUN(a_note_left_out_of_the_clause_cannot_be_forgotten);
    RUN(the_longest_fact_fits_its_answer);
    printf("\n=== %d tests passed ===\n", test_count);
    return 0;
}
