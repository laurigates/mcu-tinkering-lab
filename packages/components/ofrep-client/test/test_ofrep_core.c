/**
 * @file test_ofrep_core.c
 * @brief Host tests for ofrep_core.c: bulk response parsing, typed lookups,
 *        request body, Retry-After and the poll schedule.
 *
 * Response bodies follow open-feature/protocol service/openapi.yaml (v0.4.0);
 * the first fixture is the spec's own bulk example.
 *
 * Build and run: make test
 */

#include <math.h>
#include <string.h>

#include "ofrep_core.h"
#include "unity_compat.h"

static ofrep_set_t s_set;

static ofrep_parse_t parse(const char *body)
{
    return ofrep_parse_bulk(body, strlen(body), &s_set);
}

/* ------------------------------------------------------------------ */
/* ofrep_parse_bulk                                                    */
/* ------------------------------------------------------------------ */

static void test_parse_spec_example(void)
{
    const char *body =
        "{\"flags\":["
        "{\"key\":\"discount-banner\",\"value\":true,\"reason\":\"TARGETING_MATCH\","
        "\"variant\":\"enabled\"},"
        "{\"key\":\"theme-color\",\"value\":\"blue\",\"reason\":\"STATIC\",\"variant\":\"default\"}"
        ","
        "{\"key\":\"non-existent-flag\",\"errorCode\":\"FLAG_NOT_FOUND\","
        "\"errorDetails\":\"Flag 'non-existent-flag' was not found\"}"
        "],"
        "\"eventStreams\":[{\"type\":\"sse\",\"url\":\"https://sse.example.com/x\"}],"
        "\"metadata\":{\"version\":\"v12\"}}";
    TEST_ASSERT_EQUAL(OFREP_PARSE_OK, parse(body));
    TEST_ASSERT_EQUAL(2, s_set.count);
    TEST_ASSERT_EQUAL(1, s_set.skipped);
    TEST_ASSERT_TRUE(ofrep_set_get_bool(&s_set, "discount-banner", false));
    TEST_ASSERT_EQUAL_STRING("blue", ofrep_set_get_string(&s_set, "theme-color", "red"));
    TEST_ASSERT_EQUAL_STRING("enabled", ofrep_set_find(&s_set, "discount-banner")->variant);
    TEST_ASSERT_NULL(ofrep_set_find(&s_set, "non-existent-flag"));
}

static void test_parse_numbers(void)
{
    const char *body = "{\"flags\":["
                       "{\"key\":\"n\",\"value\":42,\"reason\":\"STATIC\"},"
                       "{\"key\":\"neg\",\"value\":-7,\"reason\":\"STATIC\"},"
                       "{\"key\":\"f\",\"value\":0.25,\"reason\":\"STATIC\"},"
                       "{\"key\":\"big\",\"value\":1e300,\"reason\":\"STATIC\"}"
                       "]}";
    TEST_ASSERT_EQUAL(OFREP_PARSE_OK, parse(body));
    TEST_ASSERT_EQUAL(4, s_set.count);
    TEST_ASSERT_EQUAL(OFREP_TYPE_INT, ofrep_set_find(&s_set, "n")->type);
    TEST_ASSERT_EQUAL(42, ofrep_set_get_int(&s_set, "n", 0));
    TEST_ASSERT_EQUAL(-7, ofrep_set_get_int(&s_set, "neg", 0));
    /* An integer flag reads as a float; a float flag does not read as an int. */
    TEST_ASSERT_TRUE(ofrep_set_get_float(&s_set, "n", 0.0) == 42.0);
    TEST_ASSERT_TRUE(ofrep_set_get_float(&s_set, "f", 0.0) == 0.25);
    TEST_ASSERT_EQUAL(9, ofrep_set_get_int(&s_set, "f", 9));
    /* Beyond 2^53 a double is no longer an exact integer. */
    TEST_ASSERT_EQUAL(OFREP_TYPE_FLOAT, ofrep_set_find(&s_set, "big")->type);
    TEST_ASSERT_EQUAL(5, ofrep_set_get_int(&s_set, "big", 5));
}

static void test_parse_skips_unusable_entries(void)
{
    const char *body = "{\"flags\":["
                       /* codeDefaultFlag: success without a value -> caller default */
                       "{\"key\":\"code-default\",\"reason\":\"DISABLED\"},"
                       /* objectFlag: not supported by this client */
                       "{\"key\":\"obj\",\"value\":{\"a\":1},\"reason\":\"STATIC\"},"
                       /* evaluation failure */
                       "{\"key\":\"bad\",\"errorCode\":\"PARSE_ERROR\"},"
                       /* no key */
                       "{\"value\":true,\"reason\":\"STATIC\"},"
                       /* not an object */
                       "17,"
                       /* null value */
                       "{\"key\":\"nul\",\"value\":null,\"reason\":\"STATIC\"},"
                       "{\"key\":\"ok\",\"value\":false,\"reason\":\"STATIC\"}"
                       "]}";
    TEST_ASSERT_EQUAL(OFREP_PARSE_OK, parse(body));
    TEST_ASSERT_EQUAL(1, s_set.count);
    TEST_ASSERT_EQUAL(6, s_set.skipped);
    TEST_ASSERT_TRUE(ofrep_set_get_bool(&s_set, "code-default", true));
    TEST_ASSERT_FALSE(ofrep_set_get_bool(&s_set, "ok", true));
}

static void test_parse_value_with_error_code_is_failure(void)
{
    /* A failure carries errorCode; a value next to it is not trusted. */
    TEST_ASSERT_EQUAL(
        OFREP_PARSE_OK,
        parse("{\"flags\":[{\"key\":\"x\",\"value\":true,\"errorCode\":\"GENERAL\"}]}"));
    TEST_ASSERT_EQUAL(0, s_set.count);
    TEST_ASSERT_EQUAL(1, s_set.skipped);
}

static void test_parse_oversized_key_and_string_dropped(void)
{
    char body[512];
    char longkey[OFREP_KEY_MAX + 1];
    char longstr[OFREP_STR_MAX + 1];
    memset(longkey, 'k', sizeof(longkey) - 1);
    longkey[sizeof(longkey) - 1] = '\0';
    memset(longstr, 's', sizeof(longstr) - 1);
    longstr[sizeof(longstr) - 1] = '\0';
    snprintf(body, sizeof(body),
             "{\"flags\":[{\"key\":\"%s\",\"value\":true,\"reason\":\"STATIC\"},"
             "{\"key\":\"s\",\"value\":\"%s\",\"reason\":\"STATIC\"},"
             "{\"key\":\"fits\",\"value\":\"%.*s\",\"reason\":\"STATIC\"}]}",
             longkey, longstr, OFREP_STR_MAX - 1, longstr);
    TEST_ASSERT_EQUAL(OFREP_PARSE_OK, parse(body));
    TEST_ASSERT_EQUAL(1, s_set.count);
    TEST_ASSERT_EQUAL(2, s_set.skipped);
    TEST_ASSERT_EQUAL(OFREP_STR_MAX - 1, strlen(ofrep_set_get_string(&s_set, "fits", "")));
}

static void test_parse_caps_at_max_flags(void)
{
    char body[4096];
    size_t n = (size_t)snprintf(body, sizeof(body), "{\"flags\":[");
    for (int i = 0; i < OFREP_MAX_FLAGS + 3; i++) {
        n += (size_t)snprintf(body + n, sizeof(body) - n,
                              "%s{\"key\":\"f%d\",\"value\":%d,\"reason\":\"STATIC\"}",
                              i ? "," : "", i, i);
    }
    snprintf(body + n, sizeof(body) - n, "]}");
    TEST_ASSERT_EQUAL(OFREP_PARSE_OK, parse(body));
    TEST_ASSERT_EQUAL(OFREP_MAX_FLAGS, s_set.count);
    TEST_ASSERT_EQUAL(3, s_set.skipped);
}

static void test_parse_duplicate_key_keeps_first(void)
{
    TEST_ASSERT_EQUAL(OFREP_PARSE_OK, parse("{\"flags\":["
                                            "{\"key\":\"d\",\"value\":1,\"reason\":\"STATIC\"},"
                                            "{\"key\":\"d\",\"value\":2,\"reason\":\"STATIC\"}]}"));
    TEST_ASSERT_EQUAL(1, s_set.count);
    TEST_ASSERT_EQUAL(1, ofrep_set_get_int(&s_set, "d", 0));
}

static void test_parse_errors_leave_set_empty(void)
{
    TEST_ASSERT_EQUAL(OFREP_PARSE_OK,
                      parse("{\"flags\":[{\"key\":\"a\",\"value\":true,\"reason\":\"STATIC\"}]}"));
    TEST_ASSERT_EQUAL(OFREP_PARSE_ERR_JSON, parse("{\"flags\":["));
    TEST_ASSERT_EQUAL(0, s_set.count);
    TEST_ASSERT_EQUAL(OFREP_PARSE_ERR_SCHEMA, parse("{\"errorCode\":\"INVALID_CONTEXT\"}"));
    TEST_ASSERT_EQUAL(OFREP_PARSE_ERR_SCHEMA, parse("{\"flags\":{}}"));
    TEST_ASSERT_EQUAL(OFREP_PARSE_ERR_SCHEMA, parse("[]"));
    TEST_ASSERT_EQUAL(OFREP_PARSE_ERR_JSON, ofrep_parse_bulk(NULL, 0, &s_set));
    /* An empty flags array is a valid answer: no flags defined. */
    TEST_ASSERT_EQUAL(OFREP_PARSE_OK, parse("{\"flags\":[]}"));
    TEST_ASSERT_EQUAL(0, s_set.count);
}

static void test_parse_reads_only_len_bytes(void)
{
    /* The HTTP body buffer is not NUL-terminated at len by contract. */
    const char *body = "{\"flags\":[]}GARBAGE";
    TEST_ASSERT_EQUAL(OFREP_PARSE_OK, ofrep_parse_bulk(body, 12, &s_set));
}

/* ------------------------------------------------------------------ */
/* Lookups                                                             */
/* ------------------------------------------------------------------ */

static void test_lookup_type_mismatch_returns_default(void)
{
    TEST_ASSERT_EQUAL(OFREP_PARSE_OK,
                      parse("{\"flags\":["
                            "{\"key\":\"b\",\"value\":true,\"reason\":\"STATIC\"},"
                            "{\"key\":\"s\",\"value\":\"x\",\"reason\":\"STATIC\"}]}"));
    TEST_ASSERT_EQUAL(3, ofrep_set_get_int(&s_set, "b", 3));
    TEST_ASSERT_FALSE(ofrep_set_get_bool(&s_set, "s", false));
    TEST_ASSERT_EQUAL_STRING("dflt", ofrep_set_get_string(&s_set, "b", "dflt"));
    TEST_ASSERT_TRUE(ofrep_set_get_float(&s_set, "s", 1.5) == 1.5);
}

static void test_lookup_null_safe(void)
{
    TEST_ASSERT_TRUE(ofrep_set_get_bool(NULL, "x", true));
    TEST_ASSERT_NULL(ofrep_set_find(&s_set, NULL));
    TEST_ASSERT_EQUAL_STRING("d", ofrep_set_get_string(NULL, "x", "d"));
}

/* ------------------------------------------------------------------ */
/* ofrep_build_request                                                 */
/* ------------------------------------------------------------------ */

static void test_request_with_attrs(void)
{
    char out[256];
    const ofrep_attr_t attrs[] = {{"version", "0.3.1"}, {"model", "robocar"}};
    const size_t n = ofrep_build_request(out, sizeof(out), "robocar-a1b2c3", attrs, 2);
    TEST_ASSERT_EQUAL_STRING(
        "{\"context\":{\"targetingKey\":\"robocar-a1b2c3\",\"version\":\"0.3.1\","
        "\"model\":\"robocar\"}}",
        out);
    TEST_ASSERT_EQUAL(strlen(out), n);
}

static void test_request_minimal_and_escaped(void)
{
    char out[128];
    TEST_ASSERT_TRUE(ofrep_build_request(out, sizeof(out), NULL, NULL, 0) > 0);
    TEST_ASSERT_EQUAL_STRING("{\"context\":{}}", out);

    const ofrep_attr_t attrs[] = {{"q\"k", "a\\b\n\x01"}};
    TEST_ASSERT_TRUE(ofrep_build_request(out, sizeof(out), NULL, attrs, 1) > 0);
    TEST_ASSERT_EQUAL_STRING("{\"context\":{\"q\\\"k\":\"a\\\\b\\n\\u0001\"}}", out);
}

static void test_request_too_small(void)
{
    char out[16];
    TEST_ASSERT_EQUAL(0, ofrep_build_request(out, sizeof(out), "a-long-targeting-key", NULL, 0));
    TEST_ASSERT_EQUAL_STRING("", out);
    /* Exactly fits: 14 characters plus the NUL. */
    char exact[15];
    TEST_ASSERT_EQUAL(14, ofrep_build_request(exact, sizeof(exact), NULL, NULL, 0));
    TEST_ASSERT_EQUAL(0, ofrep_build_request(exact, sizeof(exact) - 1, NULL, NULL, 0));
}

static void test_request_round_trip_parses_as_json(void)
{
    /* Body built by the client is accepted by the same cJSON the parser uses:
     * reuse the parser's error path as a JSON validity check. */
    char out[256];
    const ofrep_attr_t attrs[] = {{"flags", "x"}};
    ofrep_build_request(out, sizeof(out), "t", attrs, 1);
    TEST_ASSERT_EQUAL(OFREP_PARSE_ERR_SCHEMA, parse(out)); /* JSON, no flags array */
}

/* ------------------------------------------------------------------ */
/* ofrep_parse_retry_after                                             */
/* ------------------------------------------------------------------ */

/* 2024-02-07T12:00:00Z */
#define T_2024_02_07_NOON 1707307200LL

static void test_retry_after_seconds(void)
{
    uint32_t s = 0;
    TEST_ASSERT_TRUE(ofrep_parse_retry_after("120", 0, &s));
    TEST_ASSERT_EQUAL(120, s);
    TEST_ASSERT_TRUE(ofrep_parse_retry_after(" 0 ", 0, &s));
    TEST_ASSERT_EQUAL(0, s);
    TEST_ASSERT_FALSE(ofrep_parse_retry_after("-5", 0, &s));
    TEST_ASSERT_FALSE(ofrep_parse_retry_after("12abc", 0, &s));
    TEST_ASSERT_FALSE(ofrep_parse_retry_after("", 0, &s));
    TEST_ASSERT_FALSE(ofrep_parse_retry_after(NULL, 0, &s));
    /* Absurdly large: saturates rather than wrapping. */
    TEST_ASSERT_TRUE(ofrep_parse_retry_after("99999999999999", 0, &s));
    TEST_ASSERT_EQUAL(UINT32_MAX, s);
}

static void test_retry_after_iso_date(void)
{
    uint32_t s = 0;
    TEST_ASSERT_TRUE(ofrep_parse_retry_after("2024-02-07T12:00:00Z", T_2024_02_07_NOON - 90, &s));
    TEST_ASSERT_EQUAL(90, s);
    /* Fractional seconds and an explicit +00:00 offset. */
    TEST_ASSERT_TRUE(
        ofrep_parse_retry_after("2024-02-07T12:01:00.500+00:00", T_2024_02_07_NOON, &s));
    TEST_ASSERT_EQUAL(60, s);
    /* In the past: retry now. */
    TEST_ASSERT_TRUE(ofrep_parse_retry_after("2024-02-07T12:00:00Z", T_2024_02_07_NOON + 5, &s));
    TEST_ASSERT_EQUAL(0, s);
    /* Leap day. */
    TEST_ASSERT_TRUE(ofrep_parse_retry_after("2024-02-29T00:00:00Z", 1709164800LL - 1, &s));
    TEST_ASSERT_EQUAL(1, s);
}

static void test_retry_after_imf_date(void)
{
    uint32_t s = 0;
    TEST_ASSERT_TRUE(
        ofrep_parse_retry_after("Wed, 07 Feb 2024 12:00:30 GMT", T_2024_02_07_NOON, &s));
    TEST_ASSERT_EQUAL(30, s);
    TEST_ASSERT_FALSE(
        ofrep_parse_retry_after("Wed, 07 Foo 2024 12:00:30 GMT", T_2024_02_07_NOON, &s));
}

static void test_retry_after_date_needs_clock(void)
{
    uint32_t s = 7;
    TEST_ASSERT_FALSE(ofrep_parse_retry_after("2024-02-07T12:00:00Z", 1000, &s));
    TEST_ASSERT_FALSE(ofrep_parse_retry_after("2024-13-07T12:00:00Z", T_2024_02_07_NOON, &s));
    TEST_ASSERT_FALSE(ofrep_parse_retry_after("2024-02-07T25:00:00Z", T_2024_02_07_NOON, &s));
    /* A local time with no zone is ambiguous. */
    TEST_ASSERT_FALSE(ofrep_parse_retry_after("2024-02-07T12:00:00", T_2024_02_07_NOON, &s));
}

/* ------------------------------------------------------------------ */
/* Outcome and schedule                                                */
/* ------------------------------------------------------------------ */

static void test_outcome_from_status(void)
{
    TEST_ASSERT_EQUAL(OFREP_OUTCOME_UPDATED, ofrep_outcome_from_status(200, true));
    TEST_ASSERT_EQUAL(OFREP_OUTCOME_FAILED, ofrep_outcome_from_status(200, false));
    TEST_ASSERT_EQUAL(OFREP_OUTCOME_NOT_MODIFIED, ofrep_outcome_from_status(304, false));
    TEST_ASSERT_EQUAL(OFREP_OUTCOME_RATE_LIMITED, ofrep_outcome_from_status(429, false));
    TEST_ASSERT_EQUAL(OFREP_OUTCOME_REJECTED, ofrep_outcome_from_status(400, false));
    TEST_ASSERT_EQUAL(OFREP_OUTCOME_REJECTED, ofrep_outcome_from_status(401, false));
    TEST_ASSERT_EQUAL(OFREP_OUTCOME_REJECTED, ofrep_outcome_from_status(403, false));
    TEST_ASSERT_EQUAL(OFREP_OUTCOME_REJECTED, ofrep_outcome_from_status(404, false));
    TEST_ASSERT_EQUAL(OFREP_OUTCOME_FAILED, ofrep_outcome_from_status(500, false));
    TEST_ASSERT_EQUAL(OFREP_OUTCOME_FAILED, ofrep_outcome_from_status(-1, false));
}

static ofrep_sched_t sched(void)
{
    ofrep_sched_t s = {.poll_ms = 300000, .min_backoff_ms = 5000, .max_backoff_ms = 300000};
    return s;
}

static void test_sched_success_polls(void)
{
    ofrep_sched_t s = sched();
    TEST_ASSERT_EQUAL(300000, ofrep_sched_next(&s, OFREP_OUTCOME_UPDATED, 0));
    TEST_ASSERT_EQUAL(300000, ofrep_sched_next(&s, OFREP_OUTCOME_NOT_MODIFIED, 0));
}

static void test_sched_failure_backoff_doubles_and_caps(void)
{
    ofrep_sched_t s = sched();
    TEST_ASSERT_EQUAL(5000, ofrep_sched_next(&s, OFREP_OUTCOME_FAILED, 0));
    TEST_ASSERT_EQUAL(10000, ofrep_sched_next(&s, OFREP_OUTCOME_FAILED, 0));
    TEST_ASSERT_EQUAL(20000, ofrep_sched_next(&s, OFREP_OUTCOME_FAILED, 0));
    for (int i = 0; i < 40; i++) {
        (void)ofrep_sched_next(&s, OFREP_OUTCOME_FAILED, 0);
    }
    TEST_ASSERT_EQUAL(300000, ofrep_sched_next(&s, OFREP_OUTCOME_FAILED, 0));
    /* A success clears it. */
    (void)ofrep_sched_next(&s, OFREP_OUTCOME_UPDATED, 0);
    TEST_ASSERT_EQUAL(5000, ofrep_sched_next(&s, OFREP_OUTCOME_FAILED, 0));
}

static void test_sched_rejected_waits_max(void)
{
    ofrep_sched_t s = sched();
    TEST_ASSERT_EQUAL(300000, ofrep_sched_next(&s, OFREP_OUTCOME_REJECTED, 0));
}

static void test_sched_rate_limited_honours_retry_after(void)
{
    ofrep_sched_t s = sched();
    TEST_ASSERT_EQUAL(120000, ofrep_sched_next(&s, OFREP_OUTCOME_RATE_LIMITED, 120000));
    /* No header: back off like a failure (second in a row). */
    TEST_ASSERT_EQUAL(10000, ofrep_sched_next(&s, OFREP_OUTCOME_RATE_LIMITED, 0));
    /* Retry-After shorter than the running backoff: keep the backoff. */
    TEST_ASSERT_EQUAL(20000, ofrep_sched_next(&s, OFREP_OUTCOME_RATE_LIMITED, 1000));
    /* Longer than the poll period: still honoured, up to the clamp. */
    TEST_ASSERT_EQUAL(OFREP_RETRY_AFTER_MAX_MS,
                      ofrep_sched_next(&s, OFREP_OUTCOME_RATE_LIMITED, UINT32_MAX));
}

static void test_sched_reset(void)
{
    ofrep_sched_t s = sched();
    (void)ofrep_sched_next(&s, OFREP_OUTCOME_FAILED, 0);
    (void)ofrep_sched_next(&s, OFREP_OUTCOME_FAILED, 0);
    ofrep_sched_reset(&s);
    TEST_ASSERT_EQUAL(5000, ofrep_sched_next(&s, OFREP_OUTCOME_FAILED, 0));
}

static void test_fnv1a_known_vectors(void)
{
    /* Reference values for FNV-1a 32. */
    TEST_ASSERT_EQUAL(0x811C9DC5u, ofrep_fnv1a(OFREP_FNV_SEED, ""));
    TEST_ASSERT_EQUAL(0xE40C292Cu, ofrep_fnv1a(OFREP_FNV_SEED, "a"));
    TEST_ASSERT_EQUAL(0xBF9CF968u, ofrep_fnv1a(OFREP_FNV_SEED, "foobar"));
    /* Chaining equals hashing the concatenation. */
    TEST_ASSERT_EQUAL(ofrep_fnv1a(OFREP_FNV_SEED, "foobar"),
                      ofrep_fnv1a(ofrep_fnv1a(OFREP_FNV_SEED, "foo"), "bar"));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_parse_spec_example);
    RUN_TEST(test_parse_numbers);
    RUN_TEST(test_parse_skips_unusable_entries);
    RUN_TEST(test_parse_value_with_error_code_is_failure);
    RUN_TEST(test_parse_oversized_key_and_string_dropped);
    RUN_TEST(test_parse_caps_at_max_flags);
    RUN_TEST(test_parse_duplicate_key_keeps_first);
    RUN_TEST(test_parse_errors_leave_set_empty);
    RUN_TEST(test_parse_reads_only_len_bytes);
    RUN_TEST(test_lookup_type_mismatch_returns_default);
    RUN_TEST(test_lookup_null_safe);
    RUN_TEST(test_request_with_attrs);
    RUN_TEST(test_request_minimal_and_escaped);
    RUN_TEST(test_request_too_small);
    RUN_TEST(test_request_round_trip_parses_as_json);
    RUN_TEST(test_retry_after_seconds);
    RUN_TEST(test_retry_after_iso_date);
    RUN_TEST(test_retry_after_imf_date);
    RUN_TEST(test_retry_after_date_needs_clock);
    RUN_TEST(test_outcome_from_status);
    RUN_TEST(test_sched_success_polls);
    RUN_TEST(test_sched_failure_backoff_doubles_and_caps);
    RUN_TEST(test_sched_rejected_waits_max);
    RUN_TEST(test_sched_rate_limited_honours_retry_after);
    RUN_TEST(test_sched_reset);
    RUN_TEST(test_fnv1a_known_vectors);
    return UNITY_END();
}
