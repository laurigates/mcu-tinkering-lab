/**
 * @file test_memory_core.c
 * @brief Host tests for Teuvo's told facts (ADR-047).
 *
 * What a bench cannot stage: the 49th fact, 180 days, a file cut at every byte
 * by a power loss, and a deletion whose broker message is still to be cleared.
 */

#include "memory_core.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static int test_count = 0;
static int test_pass = 0;

static void test_assert(int cond, const char *file, int line, const char *expr)
{
    if (!cond) {
        printf("FAIL: %s:%d assertion failed: %s\n", file, line, expr);
        fflush(stdout);
        assert(cond);
    }
}

#define ASSERT(cond) test_assert((cond), __FILE__, __LINE__, #cond)

#define DAY_S (24LL * 3600)

static memory_t s_mem;
static memory_t s_copy;
static char s_buf[MEMORY_SERIALIZED_MAX + 1];

static void test_run(const char *name, void (*fn)(void))
{
    test_count++;
    printf("[%d] Running: %s...\n", test_count, name);
    fflush(stdout);
    memory_core_init(&s_mem);
    fn();
    test_pass++;
    printf("     PASS\n");
}

static quest_time_t at(int64_t s)
{
    return quest_time_from(QUEST_LOG_EPOCH_VALID_S + s, 0);
}

static quest_time_t unsynced(int64_t uptime_s)
{
    return quest_time_from(0, uptime_s);
}

static uint16_t tell(const char *text, quest_time_t now)
{
    memory_told_t told;
    ASSERT(memory_core_tell(&s_mem, MEMORY_ABOUT_THING, text, now, &told) == MEMORY_OK);
    return told.id;
}

/* Fill to the cap with facts that share no words. */
static void fill(void)
{
    for (int i = 0; i < MEMORY_FACTS_MAX; i++) {
        char text[32];
        snprintf(text, sizeof(text), "fact%d", i);
        tell(text, at(i));
    }
    ASSERT(s_mem.fact_count == MEMORY_FACTS_MAX);
}

static bool times_equal(quest_time_t a, quest_time_t b)
{
    return a.s == b.s && a.synced == b.synced;
}

static bool facts_equal(const memory_fact_t *a, const memory_fact_t *b)
{
    return a->id == b->id && a->about == b->about && times_equal(a->told_at, b->told_at) &&
           times_equal(a->last_told_at, b->last_told_at) && a->archived == b->archived &&
           strcmp(a->text, b->text) == 0;
}

static bool memories_equal(const memory_t *a, const memory_t *b)
{
    if (a->fact_count != b->fact_count || a->tombstone_count != b->tombstone_count ||
        a->next_id != b->next_id) {
        return false;
    }
    for (size_t i = 0; i < a->fact_count; i++) {
        if (!facts_equal(&a->facts[i], &b->facts[i])) {
            return false;
        }
    }
    return memcmp(a->tombstones, b->tombstones, a->tombstone_count * sizeof(a->tombstones[0])) == 0;
}

/* ---- Telling ------------------------------------------------------------- */

static void a_fact_is_stored_cleaned(void)
{
    memory_told_t told;
    ASSERT(memory_core_tell(&s_mem, MEMORY_ABOUT_PERSON, "  Aino\tlikes\nthe horn ", at(5),
                            &told) == MEMORY_OK);
    ASSERT(told.id == 1);
    ASSERT(!told.refreshed);
    ASSERT(told.evicted_id == 0);
    const memory_fact_t *f = memory_core_find(&s_mem, 1);
    ASSERT(f != NULL);
    ASSERT(strcmp(f->text, "Aino likes the horn") == 0);
    ASSERT(f->about == MEMORY_ABOUT_PERSON);
    ASSERT(times_equal(f->told_at, at(5)));
    ASSERT(times_equal(f->last_told_at, at(5)));
    ASSERT(!f->archived);
}

static void long_text_is_cut_at_a_character(void)
{
    char text[MEMORY_TEXT_MAX + 3];
    memset(text, 'x', sizeof(text));
    memcpy(text + MEMORY_TEXT_MAX - 1, "\xc3\xa4", 3); /* ä across the cap */
    tell(text, at(0));
    ASSERT(strlen(s_mem.facts[0].text) == MEMORY_TEXT_MAX - 1);
}

static void bad_arguments_are_refused(void)
{
    ASSERT(memory_core_tell(&s_mem, MEMORY_ABOUT_COUNT, "x", at(0), NULL) == MEMORY_ERR_ARG);
    ASSERT(memory_core_tell(&s_mem, MEMORY_ABOUT_SELF, " \t ", at(0), NULL) == MEMORY_ERR_ARG);
    ASSERT(memory_core_tell(&s_mem, MEMORY_ABOUT_SELF, NULL, at(0), NULL) == MEMORY_ERR_ARG);
    ASSERT(s_mem.fact_count == 0);
    ASSERT(s_mem.next_id == 1);
}

static void the_same_words_refresh_a_fact(void)
{
    const uint16_t plant = tell("the plant is called pekka", at(0));
    tell("Aino likes the horn", at(10));
    memory_told_t told;
    ASSERT(memory_core_tell(&s_mem, MEMORY_ABOUT_SELF, "The plant is called Pekka!", at(20),
                            &told) == MEMORY_OK);
    ASSERT(told.id == plant);
    ASSERT(told.refreshed);
    ASSERT(s_mem.fact_count == 2);
    /* Now the most recently told, with the first telling kept. */
    const memory_fact_t *f = &s_mem.facts[1];
    ASSERT(f->id == plant);
    ASSERT(times_equal(f->told_at, at(0)));
    ASSERT(times_equal(f->last_told_at, at(20)));
    /* The latest wording and kind win. */
    ASSERT(strcmp(f->text, "The plant is called Pekka!") == 0);
    ASSERT(f->about == MEMORY_ABOUT_SELF);
}

static void a_correction_is_not_taken_for_a_repeat(void)
{
    tell("The plant is called Pekka", at(0));
    tell("The plant is called Ville", at(1));
    tell("Aino likes the horn", at(2));
    tell("Eino likes the horn", at(3));
    tell("Aino ei pid\xc3\xa4 torvesta", at(4));
    tell("Aino pit\xc3\xa4\xc3\xa4 torvesta", at(5));
    ASSERT(s_mem.fact_count == 6);
}

static void the_49th_fact_evicts_the_one_told_longest_ago(void)
{
    fill();
    tell("fact0", at(100)); /* told again, so fact1 is now the oldest */
    memory_told_t told;
    ASSERT(memory_core_tell(&s_mem, MEMORY_ABOUT_THING, "one more", at(101), &told) == MEMORY_OK);
    ASSERT(told.evicted_id == 2);
    ASSERT(s_mem.fact_count == MEMORY_FACTS_MAX);
    ASSERT(memory_core_find(&s_mem, 2) == NULL);
    ASSERT(memory_core_find(&s_mem, 1) != NULL);
    ASSERT(memory_core_find(&s_mem, told.id) != NULL);
}

static void a_refresh_at_the_cap_evicts_nothing(void)
{
    fill();
    memory_told_t told;
    ASSERT(memory_core_tell(&s_mem, MEMORY_ABOUT_THING, "fact7", at(100), &told) == MEMORY_OK);
    ASSERT(told.refreshed);
    ASSERT(told.evicted_id == 0);
    ASSERT(s_mem.fact_count == MEMORY_FACTS_MAX);
}

static void eviction_needs_no_synced_clock(void)
{
    /* The second boot's uptimes are smaller than the first's. */
    for (int i = 0; i < MEMORY_FACTS_MAX; i++) {
        char text[32];
        snprintf(text, sizeof(text), "fact%d", i);
        tell(text, unsynced(10000 - i));
    }
    memory_told_t told;
    memory_core_tell(&s_mem, MEMORY_ABOUT_THING, "one more", unsynced(1), &told);
    ASSERT(told.evicted_id == 1);
}

/* ---- Forgetting ---------------------------------------------------------- */

static void a_correction_keeps_the_number_and_evicts_nothing(void)
{
    fill();
    const uint16_t id = s_mem.facts[5].id;
    memory_told_t told;
    ASSERT(memory_core_correct(&s_mem, id, MEMORY_ABOUT_PLACE, " new\twords ", at(200), &told) ==
           MEMORY_OK);
    ASSERT(told.id == id && told.evicted_id == 0);
    ASSERT(s_mem.fact_count == MEMORY_FACTS_MAX);
    const memory_fact_t *f = memory_core_find(&s_mem, id);
    ASSERT(strcmp(f->text, "new words") == 0 && f->about == MEMORY_ABOUT_PLACE);
    ASSERT(f == &s_mem.facts[MEMORY_FACTS_MAX - 1]); /* told last */
}

static void a_correction_to_a_known_fact_leaves_one_of_them(void)
{
    const uint16_t wrong = tell("The plant is called Pekka", at(0));
    const uint16_t right = tell("The plant is called Ville", at(1));
    memory_told_t told;
    ASSERT(memory_core_correct(&s_mem, wrong, MEMORY_ABOUT_THING, "The plant is called Ville",
                               at(2), &told) == MEMORY_OK);
    ASSERT(told.id == right && s_mem.fact_count == 1);
}

static void a_refused_correction_changes_nothing(void)
{
    const uint16_t id = tell("alpha", at(0));
    ASSERT(memory_core_correct(&s_mem, id, MEMORY_ABOUT_THING, " ", at(1), NULL) == MEMORY_ERR_ARG);
    ASSERT(memory_core_correct(&s_mem, 99, MEMORY_ABOUT_THING, "beta", at(1), NULL) ==
           MEMORY_ERR_NOT_FOUND);
    ASSERT(s_mem.fact_count == 1 && strcmp(s_mem.facts[0].text, "alpha") == 0);
}

static void forget_removes_one_fact(void)
{
    const uint16_t a = tell("alpha", at(0));
    const uint16_t b = tell("beta", at(1));
    ASSERT(memory_core_forget(&s_mem, a) == MEMORY_OK);
    ASSERT(memory_core_find(&s_mem, a) == NULL);
    ASSERT(memory_core_find(&s_mem, b) != NULL);
    ASSERT(memory_core_forget(&s_mem, a) == MEMORY_ERR_NOT_FOUND);
    ASSERT(memory_core_forget(&s_mem, 0) == MEMORY_ERR_NOT_FOUND);
    /* It was never archived, so there is nothing to clear on the broker. */
    ASSERT(s_mem.tombstone_count == 0);
}

static void a_forgotten_text_is_gone_from_the_file_and_ram(void)
{
    const uint16_t id = tell("secretword", at(0));
    memory_core_forget(&s_mem, id);
    memory_core_serialize(&s_mem, s_buf, sizeof(s_buf));
    ASSERT(strstr(s_buf, "secretword") == NULL);
    ASSERT(s_mem.facts[0].text[0] == '\0');
}

static void clear_removes_all_and_keeps_counting_ids(void)
{
    const uint16_t a = tell("alpha", at(0));
    tell("beta", at(1));
    ASSERT(memory_core_mark_archived(&s_mem, a));
    memory_core_clear(&s_mem);
    ASSERT(s_mem.fact_count == 0);
    ASSERT(s_mem.tombstone_count == 1);
    ASSERT(s_mem.tombstones[0] == a);
    ASSERT(tell("gamma", at(2)) == 3);
}

static void a_fact_expires_after_180_days_untold(void)
{
    const uint16_t old = tell("alpha", at(0));
    const uint16_t retold = tell("beta", at(0));
    tell("beta", at(DAY_S));
    ASSERT(!memory_core_expire(&s_mem, at(MEMORY_EXPIRY_S - 1)));
    ASSERT(s_mem.fact_count == 2);
    ASSERT(memory_core_expire(&s_mem, at(MEMORY_EXPIRY_S)));
    ASSERT(memory_core_find(&s_mem, old) == NULL);
    ASSERT(memory_core_find(&s_mem, retold) != NULL);
}

static void expiry_waits_for_a_synced_clock(void)
{
    tell("alpha", at(0));
    ASSERT(!memory_core_expire(&s_mem, unsynced(INT64_MAX)));
    ASSERT(s_mem.fact_count == 1);
}

static void a_fact_told_before_the_sync_is_dated_at_the_sync(void)
{
    tell("alpha", unsynced(30));
    ASSERT(memory_core_expire(&s_mem, at(100)));
    ASSERT(s_mem.fact_count == 1);
    ASSERT(times_equal(s_mem.facts[0].told_at, at(100)));
    ASSERT(times_equal(s_mem.facts[0].last_told_at, at(100)));
    ASSERT(!memory_core_expire(&s_mem, at(101))); /* once */
    ASSERT(memory_core_expire(&s_mem, at(100 + MEMORY_EXPIRY_S)));
    ASSERT(s_mem.fact_count == 0);
}

static void retelling_before_the_sync_keeps_the_first_date(void)
{
    tell("alpha", at(0));
    tell("alpha", unsynced(30));
    ASSERT(memory_core_expire(&s_mem, at(DAY_S)));
    ASSERT(times_equal(s_mem.facts[0].told_at, at(0)));
    ASSERT(times_equal(s_mem.facts[0].last_told_at, at(DAY_S)));
}

static void a_date_in_the_future_is_corrected(void)
{
    tell("alpha", at(1000 * DAY_S));
    ASSERT(memory_core_expire(&s_mem, at(0)));
    ASSERT(times_equal(s_mem.facts[0].told_at, at(0)));
    ASSERT(times_equal(s_mem.facts[0].last_told_at, at(0)));
}

/* ---- Tombstones ---------------------------------------------------------- */

static void deleting_an_archived_fact_leaves_a_tombstone(void)
{
    const uint16_t a = tell("alpha", at(0));
    const uint16_t b = tell("beta", at(0));
    ASSERT(memory_core_mark_archived(&s_mem, a));
    ASSERT(memory_core_mark_archived(&s_mem, b));
    ASSERT(!memory_core_mark_archived(&s_mem, 99));
    memory_core_forget(&s_mem, a);
    memory_core_expire(&s_mem, at(MEMORY_EXPIRY_S));
    ASSERT(s_mem.fact_count == 0);
    ASSERT(s_mem.tombstone_count == 2);
    ASSERT(s_mem.tombstones[0] == a);
    ASSERT(s_mem.tombstones[1] == b);
    ASSERT(memory_core_drop_tombstone(&s_mem, a));
    ASSERT(!memory_core_drop_tombstone(&s_mem, a));
    ASSERT(s_mem.tombstone_count == 1);
    ASSERT(s_mem.tombstones[0] == b);
}

static void an_evicted_fact_stays_in_the_archive(void)
{
    fill();
    ASSERT(memory_core_mark_archived(&s_mem, 1));
    memory_told_t told;
    memory_core_tell(&s_mem, MEMORY_ABOUT_THING, "one more", at(100), &told);
    ASSERT(told.evicted_id == 1);
    ASSERT(s_mem.tombstone_count == 0);
}

static void a_refresh_keeps_the_archived_mark(void)
{
    const uint16_t a = tell("alpha", at(0));
    ASSERT(memory_core_mark_archived(&s_mem, a));
    tell("Alpha", at(1));
    memory_core_forget(&s_mem, a);
    ASSERT(s_mem.tombstone_count == 1);
}

static void every_deletion_has_room_for_its_tombstone(void)
{
    fill();
    for (uint16_t id = 1; id <= MEMORY_FACTS_MAX; id++) {
        ASSERT(memory_core_mark_archived(&s_mem, id));
    }
    memory_core_clear(&s_mem);
    ASSERT(s_mem.tombstone_count == MEMORY_TOMBSTONES_MAX);

    /* With none cleared on the broker yet, nothing new may be archived. */
    const uint16_t id = tell("new", at(200));
    ASSERT(!memory_core_mark_archived(&s_mem, id));
    ASSERT(memory_core_drop_tombstone(&s_mem, 1));
    ASSERT(memory_core_mark_archived(&s_mem, id));
    ASSERT(memory_core_mark_archived(&s_mem, id)); /* again: no second slot */
    memory_core_forget(&s_mem, id);
    ASSERT(s_mem.tombstone_count == MEMORY_TOMBSTONES_MAX);
}

static void a_wrapped_id_skips_facts_and_tombstones(void)
{
    const uint16_t a = tell("alpha", at(0));
    const uint16_t b = tell("beta", at(0));
    memory_core_mark_archived(&s_mem, a);
    memory_core_forget(&s_mem, a);
    s_mem.next_id = UINT16_MAX;
    ASSERT(tell("gamma", at(1)) == UINT16_MAX);
    ASSERT(a == 1 && b == 2);
    ASSERT(tell("delta", at(2)) == 3);
}

/* ---- The file ------------------------------------------------------------ */

static void build_sample(void)
{
    memory_core_tell(&s_mem, MEMORY_ABOUT_PERSON, "Aino likes the horn", at(10), NULL);
    memory_core_tell(&s_mem, MEMORY_ABOUT_PLACE, "The sauna is downstairs", unsynced(40), NULL);
    memory_core_tell(&s_mem, MEMORY_ABOUT_SELF, "Puhu hiljaa y\xc3\xb6ll\xc3\xa4", at(30), NULL);
    memory_core_tell(&s_mem, MEMORY_ABOUT_THING, "gone", at(40), NULL);
    memory_core_mark_archived(&s_mem, 1);
    memory_core_mark_archived(&s_mem, 4);
    memory_core_forget(&s_mem, 4);
    memory_core_tell(&s_mem, MEMORY_ABOUT_PERSON, "Aino likes the horn", at(50), NULL);
}

static void a_memory_survives_a_round_trip(void)
{
    build_sample();
    const size_t n = memory_core_serialize(&s_mem, s_buf, sizeof(s_buf));
    ASSERT(n == strlen(s_buf));
    ASSERT(memory_core_parse(&s_copy, s_buf, n) == 3);
    ASSERT(memories_equal(&s_mem, &s_copy));
}

static void an_empty_file_loads_as_empty(void)
{
    ASSERT(memory_core_parse(&s_copy, "", 0) == 0);
    ASSERT(memories_equal(&s_mem, &s_copy));
    ASSERT(memory_core_parse(&s_copy, NULL, 0) == 0);
    ASSERT(s_copy.next_id == 1);
}

static void a_short_buffer_reports_the_needed_length(void)
{
    build_sample();
    const size_t need = memory_core_serialize(&s_mem, NULL, 0);
    ASSERT(memory_core_serialize(&s_mem, s_buf, need) == need);
    ASSERT(s_buf[0] == '\0');
    ASSERT(memory_core_serialize(&s_mem, s_buf, need + 1) == need);
    ASSERT(strlen(s_buf) == need);
}

static void a_full_memory_fits_the_serialized_max(void)
{
    s_mem.next_id = UINT16_MAX - MEMORY_FACTS_MAX - MEMORY_TOMBSTONES_MAX;
    for (int i = 0; i < MEMORY_TOMBSTONES_MAX; i++) {
        s_mem.tombstones[s_mem.tombstone_count++] = s_mem.next_id++;
    }
    for (int i = 0; i < MEMORY_FACTS_MAX; i++) {
        char text[MEMORY_TEXT_MAX + 1];
        memset(text, 'x', sizeof(text) - 1);
        text[sizeof(text) - 1] = '\0';
        text[0] = (char)('0' + i / 10);
        text[1] = (char)('0' + i % 10);
        tell(text, unsynced(INT64_MIN));
    }
    ASSERT(s_mem.fact_count == MEMORY_FACTS_MAX);
    const size_t need = memory_core_serialize(&s_mem, s_buf, sizeof(s_buf));
    ASSERT(need < MEMORY_SERIALIZED_MAX);
    ASSERT(memory_core_parse(&s_copy, s_buf, need) == MEMORY_FACTS_MAX);
    ASSERT(memories_equal(&s_mem, &s_copy));
}

static void a_file_cut_at_any_byte_loads_only_whole_lines(void)
{
    build_sample();
    const size_t n = memory_core_serialize(&s_mem, s_buf, sizeof(s_buf));
    size_t prev = 0;
    for (size_t cut = 0; cut <= n; cut++) {
        const size_t loaded = memory_core_parse(&s_copy, s_buf, cut);
        ASSERT(loaded >= prev);
        ASSERT(loaded == s_copy.fact_count);
        prev = loaded;
        for (size_t i = 0; i < s_copy.fact_count; i++) {
            ASSERT(facts_equal(&s_copy.facts[i], &s_mem.facts[i]));
        }
        /* An id still in use is never handed out again. */
        ASSERT(memory_core_find(&s_copy, s_copy.next_id) == NULL);
        for (size_t i = 0; i < s_copy.tombstone_count; i++) {
            ASSERT(s_copy.tombstones[i] != s_copy.next_id);
        }
        /* The tombstones come before any fact, so a cut that loads a fact has
         * loaded them all. */
        ASSERT(loaded == 0 || s_copy.tombstone_count == s_mem.tombstone_count);
    }
    ASSERT(prev == 3);
}

static void other_versions_and_garbage_are_skipped(void)
{
    const char *file = "1\tM\t5\n"
                       "2\tF\t9\t0\t0\t0\t0\t0\t0\tfuture\n"
                       "garbage\n"
                       "\n"
                       "1\tX\t3\n"
                       "1\tD\t0\n"
                       "1\tD\t7\n"
                       "1\tD\t7\n"
                       "1\tF\t3\t1\t100\t1\t200\t1\t0\tkept\n"
                       "1\tF\t3\t1\t100\t1\t200\t1\t0\tduplicate id\n"
                       "1\tF\t4\t9\t100\t1\t200\t1\t0\tbad about\n"
                       "1\tF\t5\t1\t100\t2\t200\t1\t0\tbad flag\n"
                       "1\tF\tx\t1\t100\t1\t200\t1\t0\tbad id\n"
                       "1\tF\t6\t1\t100\t1\t200\t1\t0\t\n"
                       "1\tF\t6\t1\t100\t1\t200\t1\t0\textra\tfield\n"
                       "1\tF\t7\t1\t100\t1\t200\t1\t0\tdeleted\n";
    ASSERT(memory_core_parse(&s_copy, file, strlen(file)) == 1);
    ASSERT(strcmp(s_copy.facts[0].text, "kept") == 0);
    ASSERT(s_copy.tombstone_count == 1);
    ASSERT(s_copy.tombstones[0] == 7);
    ASSERT(s_copy.next_id == 8);
}

static void a_file_over_the_cap_keeps_the_newest(void)
{
    size_t pos = 0;
    for (int i = 1; i <= MEMORY_FACTS_MAX + 2; i++) {
        pos += (size_t)snprintf(s_buf + pos, sizeof(s_buf) - pos,
                                "1\tF\t%d\t0\t0\t0\t0\t0\t0\tf%d\n", i, i);
    }
    ASSERT(memory_core_parse(&s_copy, s_buf, pos) == MEMORY_FACTS_MAX);
    ASSERT(s_copy.facts[0].id == 3);
}

/* ---- Text ---------------------------------------------------------------- */

static void ages_read_in_the_largest_whole_unit(void)
{
    char out[16];
    memory_core_format_age(at(0), at(59), out, sizeof(out));
    ASSERT(strcmp(out, "0 min") == 0);
    memory_core_format_age(at(0), at(3599), out, sizeof(out));
    ASSERT(strcmp(out, "59 min") == 0);
    memory_core_format_age(at(0), at(3600), out, sizeof(out));
    ASSERT(strcmp(out, "1 h") == 0);
    memory_core_format_age(at(0), at(12 * DAY_S + 5), out, sizeof(out));
    ASSERT(strcmp(out, "12 d") == 0);
    memory_core_format_age(at(10), at(0), out, sizeof(out));
    ASSERT(strcmp(out, "0 min") == 0);
    memory_core_format_age(unsynced(0), at(0), out, sizeof(out));
    ASSERT(strcmp(out, "?") == 0);
    memory_core_format_age(at(0), unsynced(0), out, sizeof(out));
    ASSERT(strcmp(out, "?") == 0);
}

static void names_round_trip(void)
{
    for (int a = 0; a < MEMORY_ABOUT_COUNT; a++) {
        memory_about_t out;
        ASSERT(memory_about_from_name(memory_about_name((memory_about_t)a), &out));
        ASSERT(out == (memory_about_t)a);
    }
    ASSERT(!memory_about_from_name("nobody", NULL));
    ASSERT(!memory_about_from_name(NULL, NULL));
    ASSERT(strcmp(memory_err_name(MEMORY_ERR_NOT_FOUND), "no such fact") == 0);
}

#define RUN(fn) test_run(#fn, fn)

int main(void)
{
    printf("=== memory_core host tests ===\n");
    RUN(a_fact_is_stored_cleaned);
    RUN(long_text_is_cut_at_a_character);
    RUN(bad_arguments_are_refused);
    RUN(the_same_words_refresh_a_fact);
    RUN(a_correction_is_not_taken_for_a_repeat);
    RUN(the_49th_fact_evicts_the_one_told_longest_ago);
    RUN(a_refresh_at_the_cap_evicts_nothing);
    RUN(eviction_needs_no_synced_clock);
    RUN(a_correction_keeps_the_number_and_evicts_nothing);
    RUN(a_correction_to_a_known_fact_leaves_one_of_them);
    RUN(a_refused_correction_changes_nothing);
    RUN(forget_removes_one_fact);
    RUN(a_forgotten_text_is_gone_from_the_file_and_ram);
    RUN(clear_removes_all_and_keeps_counting_ids);
    RUN(a_fact_expires_after_180_days_untold);
    RUN(expiry_waits_for_a_synced_clock);
    RUN(a_fact_told_before_the_sync_is_dated_at_the_sync);
    RUN(retelling_before_the_sync_keeps_the_first_date);
    RUN(a_date_in_the_future_is_corrected);
    RUN(deleting_an_archived_fact_leaves_a_tombstone);
    RUN(an_evicted_fact_stays_in_the_archive);
    RUN(a_refresh_keeps_the_archived_mark);
    RUN(every_deletion_has_room_for_its_tombstone);
    RUN(a_wrapped_id_skips_facts_and_tombstones);
    RUN(a_memory_survives_a_round_trip);
    RUN(an_empty_file_loads_as_empty);
    RUN(a_short_buffer_reports_the_needed_length);
    RUN(a_full_memory_fits_the_serialized_max);
    RUN(a_file_cut_at_any_byte_loads_only_whole_lines);
    RUN(other_versions_and_garbage_are_skipped);
    RUN(a_file_over_the_cap_keeps_the_newest);
    RUN(ages_read_in_the_largest_whole_unit);
    RUN(names_round_trip);
    printf("\n=== %d/%d tests passed ===\n", test_pass, test_count);
    return test_pass == test_count ? 0 : 1;
}
