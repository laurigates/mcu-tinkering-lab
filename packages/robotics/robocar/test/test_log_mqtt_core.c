/**
 * @file test_log_mqtt_core.c
 * @brief Packing log lines into MQTT messages (ADR-046).
 */

#include "log_mqtt_core.h"

#include <stdio.h>
#include <string.h>

static int s_failures;

#define ASSERT(cond)                                                 \
    do {                                                             \
        if (!(cond)) {                                               \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            s_failures++;                                            \
        }                                                            \
    } while (0)

static bool add(log_mqtt_batch_t *b, const char *s)
{
    return log_mqtt_batch_add(b, s, strlen(s));
}

static void test_joins_lines_without_carriage_returns(void)
{
    char buf[64] = "";
    log_mqtt_batch_t b = {.buf = buf, .cap = sizeof(buf)};
    log_mqtt_batch_reset(&b);
    ASSERT(add(&b, "I (1) a: one\r\n"));
    ASSERT(add(&b, "I (2) a: two\r\n"));
    ASSERT(strcmp(buf, "I (1) a: one\nI (2) a: two\n") == 0);
    ASSERT(b.len == strlen(buf));
    log_mqtt_batch_reset(&b);
    ASSERT(b.len == 0 && buf[0] == '\0');
}

/* A line that does not fit is refused whole; nothing of it is left behind. */
static void test_refuses_what_does_not_fit(void)
{
    char buf[9] = "";
    log_mqtt_batch_t b = {.buf = buf, .cap = sizeof(buf)};
    log_mqtt_batch_reset(&b);
    ASSERT(add(&b, "1234\n"));
    ASSERT(!add(&b, "5678\n"));
    ASSERT(strcmp(buf, "1234\n") == 0 && b.len == 5);
    ASSERT(add(&b, "56\n")); /* exactly full */
    ASSERT(strcmp(buf, "1234\n56\n") == 0);
    ASSERT(!log_mqtt_batch_note_dropped(&b, 3));
}

/* Otherwise flush-and-retry would spin on it for ever. */
static void test_cuts_a_line_longer_than_an_empty_batch(void)
{
    char buf[5] = "";
    log_mqtt_batch_t b = {.buf = buf, .cap = sizeof(buf)};
    log_mqtt_batch_reset(&b);
    ASSERT(add(&b, "123456789"));
    ASSERT(strcmp(buf, "1234") == 0 && b.len == 4);
}

static void test_dropped_note(void)
{
    char buf[64] = "";
    log_mqtt_batch_t b = {.buf = buf, .cap = sizeof(buf)};
    log_mqtt_batch_reset(&b);
    ASSERT(log_mqtt_batch_note_dropped(&b, 4294967295u));
    ASSERT(strcmp(buf, "[log_mqtt: 4294967295 line(s) dropped]\n") == 0);
}

int main(void)
{
    test_joins_lines_without_carriage_returns();
    test_refuses_what_does_not_fit();
    test_cuts_a_line_longer_than_an_empty_batch();
    test_dropped_note();
    if (s_failures) {
        printf("log_mqtt_core: %d failure(s)\n", s_failures);
        return 1;
    }
    printf("log_mqtt_core: all passed\n");
    return 0;
}
