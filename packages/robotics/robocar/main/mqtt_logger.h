/**
 * @file mqtt_logger.h
 * @brief MQTT-based remote logging for robocar
 */

#ifndef MQTT_LOGGER_H
#define MQTT_LOGGER_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "esp_log.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief MQTT Logger configuration structure
 */
typedef struct {
    const char *broker_uri;       ///< MQTT broker URI (e.g., "mqtt://192.168.0.100:1883")
    const char *client_id;        ///< MQTT client ID
    const char *username;         ///< MQTT username (NULL if not required)
    const char *password;         ///< MQTT password (NULL if not required)
    const char *log_topic;        ///< Base topic for logs
    const char *status_topic;     ///< Topic for status messages
    const char *command_topic;    ///< Topic to subscribe for remote commands
    uint32_t keepalive_interval;  ///< MQTT keepalive interval in seconds
    uint8_t qos_level;            ///< QoS level for log messages (0, 1, or 2)
    bool retain_status;           ///< Whether to retain status messages
} mqtt_logger_config_t;

/**
 * @brief MQTT Logger statistics
 */
typedef struct {
    uint32_t messages_sent;     ///< Total messages sent successfully
    uint32_t messages_failed;   ///< Total messages that failed to send
    uint32_t reconnect_count;   ///< Number of reconnections
    bool is_connected;          ///< Current connection status
    int64_t last_message_time;  ///< Timestamp of last sent message
} mqtt_logger_stats_t;

/**
 * @brief Create the MQTT client without connecting.
 *
 * Called once at boot, before any WiFi link (ADR-028 §2, issue #1054), so
 * modules started on link-up (ota_manager_init()) can register subscriptions
 * with mqtt_logger_subscribe() whichever starts first. mqtt_logger_resume()
 * connects the client; registered subscriptions are sent on connect.
 *
 * @param config Configuration for MQTT logger
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t mqtt_logger_init(const mqtt_logger_config_t *config);

/**
 * @brief Deinitialize MQTT logger
 *
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t mqtt_logger_deinit(void);

/**
 * @brief Stop the MQTT client while the WiFi link is down (issue #846).
 *
 * Keeps the client, queue and task, so mqtt_logger_resume() reconnects with
 * the same configuration. Must not be called from the MQTT event task.
 */
esp_err_t mqtt_logger_pause(void);

/**
 * @brief Connect the client: the first start after mqtt_logger_init(), or a
 * restart after mqtt_logger_pause(). Called on every WiFi link-up.
 */
esp_err_t mqtt_logger_resume(void);

/**
 * @brief Publish device status to MQTT
 *
 * @param status_json JSON string containing status information
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t mqtt_logger_publish_status(const char *status_json);

/**
 * @brief MQTT subscription callback signature
 *
 * Invoked when a message arrives on a topic registered via
 * mqtt_logger_subscribe(). The callback runs from the MQTT event
 * task — keep work short and copy data if it must outlive the call.
 *
 * @param topic    Topic the message arrived on (NUL-terminated copy)
 * @param data     Message payload (NOT NUL-terminated; use data_len)
 * @param data_len Length of the payload in bytes
 */
typedef void (*mqtt_logger_subscribe_cb_t)(const char *topic, const char *data, int data_len);

/**
 * @brief Publish a message to an arbitrary MQTT topic
 *
 * @param topic   Topic to publish to (must not be NULL)
 * @param payload Message payload (NUL-terminated; may be NULL for empty)
 * @param qos     QoS level (0, 1, or 2)
 * @param retain  Whether the broker should retain the message
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t mqtt_logger_publish(const char *topic, const char *payload, int qos, bool retain);

/**
 * @brief mqtt_logger_publish() that also returns the client's message id.
 *
 * For QoS 1 and 2 the id is the one MQTT_EVENT_PUBLISHED later reports when
 * the broker acknowledges the message (see mqtt_logger_set_published_handler()).
 *
 * @param msg_id Out: the message id (0 for QoS 0); untouched on failure
 */
esp_err_t mqtt_logger_publish_tracked(const char *topic, const char *payload, int qos, bool retain,
                                      int *msg_id);

/**
 * @brief Broker-acknowledgement callback signature.
 *
 * Runs from the MQTT event task on MQTT_EVENT_PUBLISHED, i.e. when the broker
 * has acknowledged a QoS 1/2 message. Keep it short: no blocking, no flash.
 */
typedef void (*mqtt_logger_published_cb_t)(int msg_id);

/**
 * @brief Register the acknowledgement callback (one; NULL clears it).
 *
 * May be called before mqtt_logger_init(): the handler lives outside the
 * logger's state, so the module that wants the acknowledgements need not
 * know whether the client exists yet.
 */
void mqtt_logger_set_published_handler(mqtt_logger_published_cb_t callback);

/**
 * @brief Subscribe to an MQTT topic with a callback
 *
 * Registers @p callback for messages arriving on @p topic. If the
 * client is connected the subscription is sent immediately; otherwise
 * it will be sent on the next connect. Wildcards (`+`, `#`) follow
 * MQTT topic-matching rules.
 *
 * Requires mqtt_logger_init(): before it nothing is recorded and the call
 * returns ESP_ERR_INVALID_STATE, which the caller must report (issue #1054).
 *
 * @param topic    Topic filter to subscribe to (must not be NULL)
 * @param callback Callback invoked on each matching message
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE before mqtt_logger_init(),
 *         ESP_ERR_NO_MEM when no slot is free, ESP_ERR_INVALID_ARG on NULL
 */
esp_err_t mqtt_logger_subscribe(const char *topic, mqtt_logger_subscribe_cb_t callback);

/**
 * @brief Command-topic callback signature
 *
 * Invoked with an already bound-checked, NUL-terminated command line
 * received on the configured command_topic (see mqtt_command.h for what
 * "bound-checked" means: printable ASCII, in-bounds, and not a fragment of a
 * larger message). Runs from the MQTT event task — keep work short.
 *
 * @param line NUL-terminated command line, e.g. "F" or "plan resume".
 */
typedef void (*mqtt_logger_command_cb_t)(const char *line);

/**
 * @brief Register the handler for messages on the configured command_topic
 *
 * Distinct from mqtt_logger_subscribe(): the command topic is subscribed
 * internally at QoS 1 on every MQTT_EVENT_CONNECTED, and this only wires what
 * happens when a message arrives on it. Call after mqtt_logger_init().
 * Passing NULL clears the handler — an inbound command is then logged and
 * dropped rather than silently ignored.
 *
 * @param callback Handler for validated command lines, or NULL to clear it
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if not yet initialized
 */
esp_err_t mqtt_logger_set_command_handler(mqtt_logger_command_cb_t callback);

/**
 * @brief Get MQTT logger statistics
 *
 * @param stats Pointer to statistics structure to fill
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t mqtt_logger_get_stats(mqtt_logger_stats_t *stats);

/**
 * @brief Get current MQTT connection status
 *
 * @return true if connected, false otherwise
 */
bool mqtt_logger_is_connected(void);

/**
 * @brief Force reconnection to MQTT broker
 *
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t mqtt_logger_reconnect(void);

#ifdef __cplusplus
}
#endif

#endif  // MQTT_LOGGER_H
