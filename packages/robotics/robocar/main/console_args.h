/**
 * @file console_args.h
 * @brief Words and record ids of a console line, for the handlers that take
 *        free text after them (`quest`, `memory`). Header-only, pure C.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static inline const char *console_args_skip_spaces(const char *p)
{
    while (*p == ' ') {
        p++;
    }
    return p;
}

/** Copy the next space-delimited word of @p *p into @p out, cut to fit, and
 *  advance @p *p past it and the spaces after it. */
static inline void console_args_next_word(const char **p, char *out, size_t out_len)
{
    const char *s = console_args_skip_spaces(*p);
    size_t n = 0;
    while (s[n] != '\0' && s[n] != ' ') {
        n++;
    }
    const size_t keep = n < out_len - 1 ? n : out_len - 1;
    memcpy(out, s, keep);
    out[keep] = '\0';
    *p = console_args_skip_spaces(s + n);
}

/** Read "7" or "#7", 1 to 65535. */
static inline bool console_args_parse_id(const char *word, uint16_t *id)
{
    const char *digits = word[0] == '#' ? word + 1 : word;
    if (digits[0] < '0' || digits[0] > '9') {
        return false;
    }
    char *end = NULL;
    const unsigned long v = strtoul(digits, &end, 10);
    if (*end != '\0' || v == 0 || v > UINT16_MAX) {
        return false;
    }
    *id = (uint16_t)v;
    return true;
}
