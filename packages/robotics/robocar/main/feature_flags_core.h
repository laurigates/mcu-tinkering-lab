/**
 * @file feature_flags_core.h
 * @brief The decisions behind feature_flags.c, with no ESP-IDF dependency.
 *
 * Which server URL is acceptable, when a flag's new value should be applied,
 * and which values a tunable integer flag accepts. Compiled unmodified by
 * test/test_feature_flags_core.c.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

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

/**
 * A tunable integer flag: its key, the build's default (a Kconfig value) and
 * the values it accepts. A value outside the range reads as the default
 * rather than being clamped: a gap typed in ms instead of s is a mistake,
 * and clamping would act on it.
 */
typedef struct {
    const char *key;
    int32_t def;
    int32_t min;
    int32_t max;
    /** A fuse: the flag may lower the default, never raise it. The accepted
     *  range is [min, def], or [min, max] when def is 0 ("no ceiling"). */
    bool tighten_only;
} feature_flag_int_spec_t;

/** The range @p spec accepts, inclusive. */
void feature_flag_int_range(const feature_flag_int_spec_t *spec, int32_t *lo, int32_t *hi);

/**
 * The value to apply: spec->def when @p found is false, @p raw when it lies
 * in feature_flag_int_range(), else spec->def with *rejected set (when
 * @p rejected is not NULL; it is cleared otherwise).
 */
int32_t feature_flag_int_resolve(const feature_flag_int_spec_t *spec, bool found, int64_t raw,
                                 bool *rejected);

#ifdef __cplusplus
}
#endif
