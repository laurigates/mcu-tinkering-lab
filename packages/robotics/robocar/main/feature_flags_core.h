/**
 * @file feature_flags_core.h
 * @brief The decisions behind feature_flags.c, with no ESP-IDF dependency.
 *
 * Which server URL is acceptable, and when a flag's new value should be
 * applied. Compiled unmodified by test/test_feature_flags_core.c.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Longest OFREP base URL stored, including the NUL. */
#define FEATURE_FLAGS_URL_MAX 128

/** An http:// or https:// origin with a host, under FEATURE_FLAGS_URL_MAX,
 *  printable ASCII with no spaces, and no path beyond an optional `/`
 *  (the client appends /ofrep/v1/evaluate/flags). */
bool feature_flags_url_valid(const char *url);

/**
 * Remembers the value a flag was last applied with, so a runtime override
 * (`voice live off`) lasts until the flag itself changes, not until the next
 * poll. Zero-initialise.
 */
typedef struct {
    bool applied; /**< A value has been applied this boot. */
    bool value;
} feature_flag_latch_t;

/** True when @p value should be applied now: the first call, or a value
 *  different from the last one applied. Records @p value. */
bool feature_flag_latch_update(feature_flag_latch_t *latch, bool value);

/** feature_flag_latch_t for a flag with more than two values (a string
 *  flag's variant as an enum, such as toy-greetings). Zero-initialise. */
typedef struct {
    bool applied;
    int value;
} feature_flag_int_latch_t;

/** As feature_flag_latch_update(), for an int value. */
bool feature_flag_int_latch_update(feature_flag_int_latch_t *latch, int value);

#ifdef __cplusplus
}
#endif
