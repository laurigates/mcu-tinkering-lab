/**
 * @file ofrep_core.h
 * @brief The ESP-IDF-free half of the OFREP client: request body, response
 *        parser, flag set lookups, Retry-After and the poll schedule.
 *
 * OpenFeature Remote Evaluation Protocol (OFREP), bulk evaluation only:
 * `POST /ofrep/v1/evaluate/flags` with `{"context":{...}}`, answered by
 * `{"flags":[...]}` and an ETag (open-feature/protocol, service/openapi.yaml,
 * v0.4.0). Everything here is pure C over cJSON, compiled unmodified by the
 * host suite in test/ and by ofrep_client.c on the device.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Set for every user of the header by the component's CMakeLists.txt
 * (CONFIG_OFREP_MAX_FLAGS), so ofrep_core.c and its callers agree on the size
 * of ofrep_set_t; the host suite takes the fallback. */
#ifndef OFREP_MAX_FLAGS
#define OFREP_MAX_FLAGS 16
#endif

/** Longest flag key kept, including the NUL. A longer key is dropped. */
#define OFREP_KEY_MAX 48
/** Longest string value kept, including the NUL. A longer value is dropped,
 *  never truncated: a cut-off string could be a different valid value. */
#define OFREP_STR_MAX 64
/** Longest variant name kept, including the NUL; longer ones are cut (it is
 *  only shown, never compared). */
#define OFREP_VARIANT_MAX 24
/** Longest ETag kept, including the NUL. A longer one is not sent back. */
#define OFREP_ETAG_MAX 72

typedef enum {
    OFREP_TYPE_BOOL = 1,
    OFREP_TYPE_INT,   /**< A JSON number with no fraction, within ±2^53. */
    OFREP_TYPE_FLOAT, /**< Any other JSON number. */
    OFREP_TYPE_STRING,
} ofrep_type_t;

typedef struct {
    char key[OFREP_KEY_MAX];
    char variant[OFREP_VARIANT_MAX];
    ofrep_type_t type;
    bool b;
    int64_t i;
    double f; /**< Set for INT too, so a float getter reads an integer flag. */
    char s[OFREP_STR_MAX];
} ofrep_flag_t;

/** One bulk evaluation: the flags that resolved to a usable value. */
typedef struct {
    ofrep_flag_t flags[OFREP_MAX_FLAGS];
    size_t count;
    /** Entries the parser left out: evaluation failures, code defaults,
     *  object values, oversized keys or strings, or past OFREP_MAX_FLAGS. */
    size_t skipped;
} ofrep_set_t;

typedef enum {
    OFREP_PARSE_OK = 0,
    OFREP_PARSE_ERR_JSON,   /**< Not JSON. */
    OFREP_PARSE_ERR_SCHEMA, /**< JSON, but no `flags` array. */
} ofrep_parse_t;

/**
 * @brief Parse a bulk evaluation 200 body into @p out.
 *
 * Per the spec each `flags` entry is a success (`key`, `reason`, `value`) or a
 * failure (`key`, `errorCode`). Failures, code-default successes (no `value`)
 * and object values are skipped, so the caller's default applies to them.
 * A duplicate key keeps its first entry. @p out is fully overwritten, also on
 * error (left empty).
 */
ofrep_parse_t ofrep_parse_bulk(const char *body, size_t len, ofrep_set_t *out);

/** The entry for @p key, or NULL. */
const ofrep_flag_t *ofrep_set_find(const ofrep_set_t *set, const char *key);

/** Typed lookups. A missing flag, or one of another type, returns @p def.
 *  get_float accepts an INT flag; get_int does not accept a FLOAT one. */
bool ofrep_set_get_bool(const ofrep_set_t *set, const char *key, bool def);
int64_t ofrep_set_get_int(const ofrep_set_t *set, const char *key, int64_t def);
double ofrep_set_get_float(const ofrep_set_t *set, const char *key, double def);
/** Returns a pointer into @p set (valid while it is) or @p def. */
const char *ofrep_set_get_string(const ofrep_set_t *set, const char *key, const char *def);

/** One static context attribute, sent as a JSON string. */
typedef struct {
    const char *key;
    const char *value;
} ofrep_attr_t;

/**
 * @brief Write `{"context":{"targetingKey":...,<attrs>}}` into @p out.
 *
 * @p targeting_key may be NULL (left out). Strings are JSON-escaped.
 * @return The length written (excluding the NUL), or 0 when @p cap is too
 *         small or an argument is invalid; @p out is then an empty string.
 */
size_t ofrep_build_request(char *out, size_t cap, const char *targeting_key,
                           const ofrep_attr_t *attrs, size_t attr_count);

/**
 * @brief Seconds to wait from a Retry-After value.
 *
 * Accepts delta-seconds (`120`), an RFC 3339 / ISO 8601 UTC date-time
 * (`2024-02-07T12:00:00Z`, the spec's example) and an IMF-fixdate
 * (`Wed, 07 Feb 2024 12:00:00 GMT`, RFC 9110). A date needs a set clock:
 * @p now_epoch_s below OFREP_CLOCK_VALID_EPOCH makes a date unparseable.
 * A date in the past gives 0.
 *
 * @return false when @p value is empty or unparseable.
 */
bool ofrep_parse_retry_after(const char *value, int64_t now_epoch_s, uint32_t *out_s);

/** 2020-01-01: an earlier wall clock has not been set (no SNTP yet). */
#define OFREP_CLOCK_VALID_EPOCH 1577836800LL

/** What a fetch came to, for the schedule. */
typedef enum {
    OFREP_OUTCOME_UPDATED,      /**< 200 with a body that parsed. */
    OFREP_OUTCOME_NOT_MODIFIED, /**< 304: the ETag still matches. */
    OFREP_OUTCOME_RATE_LIMITED, /**< 429. */
    OFREP_OUTCOME_REJECTED,     /**< 400, 401, 403, 404: retrying soon won't help. */
    OFREP_OUTCOME_FAILED,       /**< Transport error, 5xx, bad body, anything else. */
} ofrep_outcome_t;

/** Map an HTTP status to an outcome. @p body_ok matters only for 200. */
ofrep_outcome_t ofrep_outcome_from_status(int status, bool body_ok);

/** Poll schedule state. Zero-initialise, then set the three periods. */
typedef struct {
    uint32_t poll_ms;        /**< After a success. */
    uint32_t min_backoff_ms; /**< First retry after a failure. */
    uint32_t max_backoff_ms; /**< Backoff ceiling; also the REJECTED delay. */
    uint32_t failures;       /**< Failures in a row. */
} ofrep_sched_t;

/** A Retry-After longer than this is clamped to it: one bad header must not
 *  park the client for days. */
#define OFREP_RETRY_AFTER_MAX_MS (3600u * 1000u)

/**
 * @brief Milliseconds until the next fetch, given the last outcome.
 *
 * Success: poll_ms, failures cleared. FAILED: min_backoff doubled per failure
 * in a row, capped at max_backoff. REJECTED: max_backoff. RATE_LIMITED: the
 * Retry-After (@p retry_after_ms, 0 when absent or unparseable) if given,
 * clamped to OFREP_RETRY_AFTER_MAX_MS, else the FAILED backoff; never sooner
 * than the backoff would be.
 */
uint32_t ofrep_sched_next(ofrep_sched_t *s, ofrep_outcome_t outcome, uint32_t retry_after_ms);

/** Back to the first-failure delay, for a refresh asked from outside (link up). */
void ofrep_sched_reset(ofrep_sched_t *s);

/** FNV-1a 32-bit, chainable: pass the previous result as @p seed, or
 *  OFREP_FNV_SEED to start. Identifies which server and context a cached
 *  response came from. */
#define OFREP_FNV_SEED 0x811C9DC5u
uint32_t ofrep_fnv1a(uint32_t seed, const char *s);

#ifdef __cplusplus
}
#endif
