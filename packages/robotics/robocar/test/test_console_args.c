/**
 * @file test_console_args.c
 * @brief Host tests for console_args.h.
 */

#include "console_args.h"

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
#define RUN(fn)                                 \
    do {                                        \
        printf("[%d] %s\n", ++test_count, #fn); \
        fn();                                   \
    } while (0)

static void words_come_one_at_a_time(void)
{
    const char *p = "  add  person   Aino likes  trains";
    char w[16];
    console_args_next_word(&p, w, sizeof(w));
    ASSERT(strcmp(w, "add") == 0);
    console_args_next_word(&p, w, sizeof(w));
    ASSERT(strcmp(w, "person") == 0);
    ASSERT(strcmp(p, "Aino likes  trains") == 0);
}

static void a_missing_word_is_empty(void)
{
    const char *p = "   ";
    char w[4] = "x";
    console_args_next_word(&p, w, sizeof(w));
    ASSERT(w[0] == '\0');
    ASSERT(*p == '\0');
}

static void a_long_word_is_cut_and_skipped_whole(void)
{
    const char *p = "abcdefgh rest";
    char w[4];
    console_args_next_word(&p, w, sizeof(w));
    ASSERT(strcmp(w, "abc") == 0);
    ASSERT(strcmp(p, "rest") == 0);
}

static void ids_parse_with_or_without_a_hash(void)
{
    uint16_t id = 0;
    ASSERT(console_args_parse_id("7", &id) && id == 7);
    ASSERT(console_args_parse_id("#65535", &id) && id == 65535);
    static const char *const bad[] = {"", "#", "0", "65536", "7x", "x", "-1", "+1", "# 7"};
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        ASSERT(!console_args_parse_id(bad[i], &id));
    }
}

int main(void)
{
    RUN(words_come_one_at_a_time);
    RUN(a_missing_word_is_empty);
    RUN(a_long_word_is_cut_and_skipped_whole);
    RUN(ids_parse_with_or_without_a_hash);
    printf("=== %d tests passed ===\n", test_count);
    return 0;
}
