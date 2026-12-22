/**
 * @file tsv_record.h
 * @brief Tab-separated record helpers shared by the quest log and the told
 *        facts (quest_log_core.c, memory_core.c).
 *
 * Header-only, so each of the host and twin targets that compile those cores
 * needs no extra source. Pure C, no ESP-IDF.
 */

#pragma once

#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/** Append formatted text at @p pos and advance it by the full length, also
 *  past the end of @p out, so the caller learns the size it needed. */
static inline void tsv_appendf(char *out, size_t out_len, size_t *pos, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int n;
    if (*pos < out_len) {
        n = vsnprintf(out + *pos, out_len - *pos, fmt, ap);
    } else {
        n = vsnprintf(NULL, 0, fmt, ap);
    }
    va_end(ap);
    if (n > 0) {
        *pos += (size_t)n;
    }
}

/** Parse a whole field as an integer within [min, max]. */
static inline bool tsv_parse_ll(const char *s, long long min, long long max, long long *out)
{
    if (s == NULL || *s == '\0') {
        return false;
    }
    char *end = NULL;
    const long long v = strtoll(s, &end, 10);
    if (end == NULL || *end != '\0' || v < min || v > max) {
        return false;
    }
    *out = v;
    return true;
}

/** Parse a field that is "0" or "1". */
static inline bool tsv_parse_flag(const char *s, bool *out)
{
    long long v;
    if (!tsv_parse_ll(s, 0, 1, &v)) {
        return false;
    }
    *out = (v == 1);
    return true;
}

/** Split @p line in place on tabs. Empty fields are kept.
 *  @return the field count, or 0 when there are more than @p max. */
static inline size_t tsv_split(char *line, char **fields, size_t max)
{
    size_t n = 0;
    char *p = line;
    for (;;) {
        if (n == max) {
            return 0;
        }
        fields[n++] = p;
        char *tab = strchr(p, '\t');
        if (tab == NULL) {
            return n;
        }
        *tab = '\0';
        p = tab + 1;
    }
}

/**
 * Copy the next complete line of @p buf from @p *start into @p line and advance
 * past it. A line that is empty, holds a NUL or does not fit is skipped, and a
 * last line without its newline is incomplete and never returned.
 *
 * @return false at the end.
 */
static inline bool tsv_next_line(const char *buf, size_t len, size_t *start, char *line,
                                 size_t line_size)
{
    while (*start < len) {
        const char *src = buf + *start;
        const char *nl = memchr(src, '\n', len - *start);
        if (nl == NULL) {
            return false;
        }
        const size_t n = (size_t)(nl - src);
        *start += n + 1;
        if (n == 0 || n >= line_size || memchr(src, '\0', n) != NULL) {
            continue;
        }
        memcpy(line, src, n);
        line[n] = '\0';
        return true;
    }
    return false;
}
