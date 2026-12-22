/**
 * @file test_store_file.c
 * @brief Host tests for store_file.c: the states a power loss leaves.
 */

/* mkdtemp() under -std=c11 */
#define _DEFAULT_SOURCE
#define _DARWIN_C_SOURCE

#include "store_file.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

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

static char s_dir[] = "/tmp/store_file_XXXXXX";
static char s_path[64];
static char s_temp[64];
static char s_buf[32];
static size_t s_len;

static void put(const char *path, const char *text)
{
    FILE *f = fopen(path, "w");
    if (!f) {
        abort();
    }
    fputs(text, f);
    fclose(f);
}

static void reset(void)
{
    remove(s_path);
    remove(s_temp);
    memset(s_buf, 'z', sizeof(s_buf));
    s_len = 99;
}

static store_file_err_t load(void)
{
    return store_file_load(s_path, s_temp, s_buf, sizeof(s_buf), &s_len);
}

static void no_file_is_absent(void)
{
    reset();
    ASSERT(load() == STORE_FILE_ABSENT);
    ASSERT(s_len == 0);
    ASSERT(s_buf[0] == '\0');
}

static void a_save_replaces_the_file(void)
{
    reset();
    ASSERT(store_file_save(s_path, s_temp, "old content", 11) == STORE_FILE_OK);
    ASSERT(store_file_save(s_path, s_temp, "new", 3) == STORE_FILE_OK);
    ASSERT(load() == STORE_FILE_OK);
    ASSERT(s_len == 3);
    ASSERT(strcmp(s_buf, "new") == 0);
    ASSERT(access(s_temp, F_OK) != 0);
}

static void with_both_files_the_temporary_is_dropped(void)
{
    reset();
    put(s_path, "whole");
    put(s_temp, "par");
    ASSERT(load() == STORE_FILE_OK);
    ASSERT(strcmp(s_buf, "whole") == 0);
    ASSERT(access(s_temp, F_OK) != 0);
}

static void a_lone_temporary_is_read(void)
{
    reset();
    put(s_temp, "complete");
    ASSERT(load() == STORE_FILE_OK);
    ASSERT(strcmp(s_buf, "complete") == 0);
    ASSERT(access(s_temp, F_OK) == 0);
    /* And the next save puts the content back under its own name. */
    ASSERT(store_file_save(s_path, s_temp, "next", 4) == STORE_FILE_OK);
    ASSERT(load() == STORE_FILE_OK);
    ASSERT(strcmp(s_buf, "next") == 0);
}

static void a_long_file_is_cut_to_the_buffer(void)
{
    reset();
    put(s_path, "0123456789012345678901234567890123456789");
    ASSERT(load() == STORE_FILE_OK);
    ASSERT(s_len == sizeof(s_buf) - 1);
    ASSERT(s_buf[s_len] == '\0');
}

static void a_failed_create_keeps_the_old_file(void)
{
    reset();
    put(s_path, "old");
    ASSERT(store_file_save(s_path, "/nonexistent/x", "new", 3) == STORE_FILE_ERR_CREATE);
    ASSERT(load() == STORE_FILE_OK);
    ASSERT(strcmp(s_buf, "old") == 0);
}

int main(void)
{
    ASSERT(mkdtemp(s_dir) != NULL);
    snprintf(s_path, sizeof(s_path), "%s/f.tsv", s_dir);
    snprintf(s_temp, sizeof(s_temp), "%s/f.new", s_dir);
    RUN(no_file_is_absent);
    RUN(a_save_replaces_the_file);
    RUN(with_both_files_the_temporary_is_dropped);
    RUN(a_lone_temporary_is_read);
    RUN(a_long_file_is_cut_to_the_buffer);
    RUN(a_failed_create_keeps_the_old_file);
    reset();
    rmdir(s_dir);
    printf("=== %d tests passed ===\n", test_count);
    return 0;
}
