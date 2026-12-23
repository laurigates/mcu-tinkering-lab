/**
 * @file log_mqtt_core.h
 * @brief Pack rendered log lines into one MQTT message (ADR-046, issue #956).
 *
 * Pure C, no ESP-IDF dependency; log_mqtt.c owns the queue and the task.
 */

#ifndef LOG_MQTT_CORE_H
#define LOG_MQTT_CORE_H

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    char *buf;
    size_t cap; /**< including the NUL */
    size_t len;
} log_mqtt_batch_t;

/**
 * Append @p len bytes of @p line, without its carriage returns: the line was
 * rendered for the UART (log_mirror_format()), and a subscriber pipes it to
 * grep or a file. The batch stays NUL-terminated.
 *
 * @return false, leaving the batch as it was, when the line does not fit. A
 *         line that does not fit an empty batch is cut instead, so a caller
 *         that flushes and retries always makes progress.
 */
bool log_mqtt_batch_add(log_mqtt_batch_t *b, const char *line, size_t len);

/** Append `[log_mqtt: N line(s) dropped]`; false when it does not fit. */
bool log_mqtt_batch_note_dropped(log_mqtt_batch_t *b, unsigned dropped);

void log_mqtt_batch_reset(log_mqtt_batch_t *b);

#ifdef __cplusplus
}
#endif

#endif  // LOG_MQTT_CORE_H
