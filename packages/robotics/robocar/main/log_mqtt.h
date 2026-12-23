/**
 * @file log_mqtt.h
 * @brief Forward every ESP_LOG line to MQTT (ADR-046, issue #956).
 *
 * log_mirror.c's vprintf hook hands each rendered line to log_mqtt_enqueue();
 * a low-priority task packs lines into messages on LOG_MQTT_TOPIC at QoS 0.
 * Lines wait in PSRAM until MQTT connects, so the boot log arrives too.
 *
 * Only with broker credentials (full MQTT mode): the log carries what was said
 * to and by the robot, which does not belong on an anonymous broker.
 *
 * Best effort, like the UART mirror: a line that does not fit the queue is
 * dropped and counted. Nothing in log_mqtt.c may call ESP_LOG after start.
 */

#ifndef LOG_MQTT_H
#define LOG_MQTT_H

#include <stdbool.h>
#include <stddef.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Create the queue. Called by log_mirror_init() before it hooks the log. */
esp_err_t log_mqtt_init(void);

/**
 * @brief Start forwarding, or stop queueing for the rest of the boot.
 *
 * @param full_access MQTT runs with broker credentials (init_mqtt_access()).
 */
esp_err_t log_mqtt_start(bool full_access);

/** Queue one rendered line. Runs inside the log hook: never waits or logs. */
void log_mqtt_enqueue(const char *line, size_t len);

#ifdef __cplusplus
}
#endif

#endif  // LOG_MQTT_H
