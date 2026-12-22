/**
 * @file mqtt_logger.c
 * @brief MQTT-based remote logging implementation for robocar
 */

#include "mqtt_logger.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <sys/time.h>
#include "config.h"
#include "console_cmd_core.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "mqtt_client.h"
#include "mqtt_command.h"

static const char *TAG = "mqtt_logger";

// Maximum number of distinct topic subscriptions registered via
// mqtt_logger_subscribe(). Bumped only as needed — keep small to
// minimise per-message dispatch cost.
#define MQTT_LOGGER_MAX_SUBSCRIPTIONS 4

typedef struct {
    char *topic;                          ///< Owned copy of topic filter (NULL slot = unused)
    mqtt_logger_subscribe_cb_t callback;  ///< Callback to invoke on match
} mqtt_subscription_t;

typedef struct {
    mqtt_logger_config_t config;
    esp_mqtt_client_handle_t client;
    SemaphoreHandle_t mutex;
    mqtt_logger_stats_t stats;
    bool initialized;
    bool connected;
    mqtt_subscription_t subscriptions[MQTT_LOGGER_MAX_SUBSCRIPTIONS];
    mqtt_logger_command_cb_t command_cb;  ///< Handler for the command_topic; NULL until registered
} mqtt_logger_context_t;

static mqtt_logger_context_t s_context = {0};

/* Outside s_context so it can be set before mqtt_logger_init(). Written once
 * at startup, read on the MQTT event task. */
static volatile mqtt_logger_published_cb_t s_published_cb;

// Forward declarations
static void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id,
                               void *event_data);
static int64_t get_timestamp_ms(void);

esp_err_t mqtt_logger_init(const mqtt_logger_config_t *config)
{
    if (!config) {
        ESP_LOGE(TAG, "Invalid configuration");
        return ESP_ERR_INVALID_ARG;
    }

    if (s_context.initialized) {
        ESP_LOGW(TAG, "MQTT logger already initialized");
        return ESP_OK;
    }

    // Declared up front so the shared cleanup path below can set it.
    esp_err_t ret = ESP_OK;

    // Copy configuration
    memcpy(&s_context.config, config, sizeof(mqtt_logger_config_t));

    // Required topic/uri fields must be present in the caller's config —
    // strdup(NULL) is undefined behavior and a NULL broker URI passed to the
    // MQTT client below would crash inside esp-mqtt.
    if (!config->broker_uri || !config->client_id || !config->log_topic || !config->status_topic ||
        !config->command_topic) {
        ESP_LOGE(TAG, "Required config string is NULL");
        return ESP_ERR_INVALID_ARG;
    }

    // Allocate strings
    s_context.config.broker_uri = strdup(config->broker_uri);
    s_context.config.client_id = strdup(config->client_id);
    s_context.config.log_topic = strdup(config->log_topic);
    s_context.config.status_topic = strdup(config->status_topic);
    s_context.config.command_topic = strdup(config->command_topic);

    if (!s_context.config.broker_uri || !s_context.config.client_id ||
        !s_context.config.log_topic || !s_context.config.status_topic ||
        !s_context.config.command_topic) {
        ESP_LOGE(TAG, "Failed to duplicate config strings (out of memory)");
        goto fail_free_strings;
    }

    if (config->username) {
        s_context.config.username = strdup(config->username);
    }
    if (config->password) {
        s_context.config.password = strdup(config->password);
    }

    // Create mutex
    s_context.mutex = xSemaphoreCreateMutex();
    if (!s_context.mutex) {
        ESP_LOGE(TAG, "Failed to create mutex");
        goto fail_free_strings;
    }

    // Configure MQTT client
    esp_mqtt_client_config_t mqtt_cfg = {
        .broker.address.uri = s_context.config.broker_uri,
        .credentials.client_id = s_context.config.client_id,
        .credentials.username = s_context.config.username,
        .credentials.authentication.password = s_context.config.password,
        .session.keepalive = s_context.config.keepalive_interval,
        .session.last_will.topic = s_context.config.status_topic,
        .session.last_will.msg = "{\"status\":\"offline\",\"timestamp\":0}",
        .session.last_will.msg_len = 0,
        .session.last_will.qos = 1,
        .session.last_will.retain = true,
        .network.reconnect_timeout_ms = 5000,
        .network.timeout_ms = 10000,
    };

    s_context.client = esp_mqtt_client_init(&mqtt_cfg);
    if (!s_context.client) {
        ESP_LOGE(TAG, "Failed to initialize MQTT client");
        vSemaphoreDelete(s_context.mutex);
        s_context.mutex = NULL;
        goto fail_free_strings;
    }

    // Register event handler
    esp_mqtt_client_register_event(s_context.client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);

    /* The client is created here and not started (ADR-028 §2, issue #1054):
     * mqtt_logger_resume() connects it on link-up. Creating it at boot lets
     * ota_manager_init() register its subscription on the first link-up
     * whichever of OTA and MQTT the supervisor starts first; the
     * subscription is sent on MQTT_EVENT_CONNECTED. */

    // Initialize stats
    memset(&s_context.stats, 0, sizeof(mqtt_logger_stats_t));

    s_context.initialized = true;
    s_context.connected = false;

    ESP_LOGI(TAG, "MQTT client created (connects on link-up)");
    ESP_LOGI(TAG, "Broker: %s", s_context.config.broker_uri);
    ESP_LOGI(TAG, "Client ID: %s", s_context.config.client_id);

    return ESP_OK;

    /* One cleanup path for every post-strdup failure. Each of these returns used
     * to leak all seven duplicated strings; free(NULL) is a no-op, so the label
     * is safe from the first strdup onward. */
fail_free_strings:
    ret = ESP_ERR_NO_MEM;
    free((void *)s_context.config.broker_uri);
    free((void *)s_context.config.client_id);
    free((void *)s_context.config.log_topic);
    free((void *)s_context.config.status_topic);
    free((void *)s_context.config.command_topic);
    free((void *)s_context.config.username);
    free((void *)s_context.config.password);
    memset(&s_context.config, 0, sizeof(s_context.config));
    return ret;
}

esp_err_t mqtt_logger_pause(void)
{
    if (!s_context.initialized || !s_context.client) {
        return ESP_ERR_INVALID_STATE;
    }
    const esp_err_t err = esp_mqtt_client_stop(s_context.client);
    s_context.connected = false;
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "esp_mqtt_client_stop failed: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t mqtt_logger_resume(void)
{
    if (!s_context.initialized || !s_context.client) {
        return ESP_ERR_INVALID_STATE;
    }
    const esp_err_t err = esp_mqtt_client_start(s_context.client);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "esp_mqtt_client_start failed: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t mqtt_logger_deinit(void)
{
    if (!s_context.initialized) {
        return ESP_OK;
    }

    // Stop and destroy MQTT client
    if (s_context.client) {
        esp_mqtt_client_stop(s_context.client);
        esp_mqtt_client_destroy(s_context.client);
        s_context.client = NULL;
    }

    // Delete mutex
    if (s_context.mutex) {
        vSemaphoreDelete(s_context.mutex);
        s_context.mutex = NULL;
    }

    // Free configuration strings
    free((void *)s_context.config.broker_uri);
    free((void *)s_context.config.client_id);
    free((void *)s_context.config.log_topic);
    free((void *)s_context.config.status_topic);
    free((void *)s_context.config.command_topic);
    if (s_context.config.username)
        free((void *)s_context.config.username);
    if (s_context.config.password)
        free((void *)s_context.config.password);

    // Free subscription registry
    for (int i = 0; i < MQTT_LOGGER_MAX_SUBSCRIPTIONS; i++) {
        if (s_context.subscriptions[i].topic != NULL) {
            free(s_context.subscriptions[i].topic);
            s_context.subscriptions[i].topic = NULL;
            s_context.subscriptions[i].callback = NULL;
        }
    }

    memset(&s_context, 0, sizeof(s_context));

    ESP_LOGI(TAG, "MQTT logger deinitialized");
    return ESP_OK;
}

esp_err_t mqtt_logger_publish_status(const char *status_json)
{
    if (!s_context.initialized || !s_context.connected) {
        return ESP_ERR_INVALID_STATE;
    }

    if (!status_json) {
        return ESP_ERR_INVALID_ARG;
    }

    int msg_id = esp_mqtt_client_publish(
        s_context.client, s_context.config.status_topic, status_json, strlen(status_json),
        s_context.config.qos_level, s_context.config.retain_status);

    if (msg_id < 0) {
        xSemaphoreTake(s_context.mutex, pdMS_TO_TICKS(SEMAPHORE_TIMEOUT_MS));
        s_context.stats.messages_failed++;
        xSemaphoreGive(s_context.mutex);
        return ESP_FAIL;
    }

    return ESP_OK;
}

void mqtt_logger_set_published_handler(mqtt_logger_published_cb_t callback)
{
    s_published_cb = callback;
}

esp_err_t mqtt_logger_publish(const char *topic, const char *payload, int qos, bool retain)
{
    int msg_id = 0;
    return mqtt_logger_publish_tracked(topic, payload, qos, retain, &msg_id);
}

esp_err_t mqtt_logger_publish_tracked(const char *topic, const char *payload, int qos, bool retain,
                                      int *out_msg_id)
{
    if (!s_context.initialized || !s_context.connected) {
        return ESP_ERR_INVALID_STATE;
    }

    if (!topic) {
        return ESP_ERR_INVALID_ARG;
    }

    int payload_len = (payload != NULL) ? (int)strlen(payload) : 0;
    int msg_id =
        esp_mqtt_client_publish(s_context.client, topic, payload, payload_len, qos, retain);

    if (msg_id < 0) {
        xSemaphoreTake(s_context.mutex, pdMS_TO_TICKS(SEMAPHORE_TIMEOUT_MS));
        s_context.stats.messages_failed++;
        xSemaphoreGive(s_context.mutex);
        return ESP_FAIL;
    }

    if (out_msg_id != NULL) {
        *out_msg_id = msg_id;
    }
    return ESP_OK;
}

esp_err_t mqtt_logger_subscribe(const char *topic, mqtt_logger_subscribe_cb_t callback)
{
    if (!s_context.initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    if (!topic || !callback) {
        return ESP_ERR_INVALID_ARG;
    }

    xSemaphoreTake(s_context.mutex, pdMS_TO_TICKS(SEMAPHORE_TIMEOUT_MS));

    // Find a free slot, or refresh an existing entry for the same topic.
    int slot = -1;
    for (int i = 0; i < MQTT_LOGGER_MAX_SUBSCRIPTIONS; i++) {
        if (s_context.subscriptions[i].topic != NULL &&
            strcmp(s_context.subscriptions[i].topic, topic) == 0) {
            slot = i;
            break;
        }
    }
    if (slot < 0) {
        for (int i = 0; i < MQTT_LOGGER_MAX_SUBSCRIPTIONS; i++) {
            if (s_context.subscriptions[i].topic == NULL) {
                slot = i;
                break;
            }
        }
    }

    if (slot < 0) {
        xSemaphoreGive(s_context.mutex);
        ESP_LOGE(TAG, "No free subscription slot (max %d)", MQTT_LOGGER_MAX_SUBSCRIPTIONS);
        return ESP_ERR_NO_MEM;
    }

    // Replace existing topic copy if updating; otherwise allocate fresh.
    if (s_context.subscriptions[slot].topic != NULL) {
        free(s_context.subscriptions[slot].topic);
    }
    s_context.subscriptions[slot].topic = strdup(topic);
    s_context.subscriptions[slot].callback = callback;

    if (!s_context.subscriptions[slot].topic) {
        s_context.subscriptions[slot].callback = NULL;
        xSemaphoreGive(s_context.mutex);
        return ESP_ERR_NO_MEM;
    }

    xSemaphoreGive(s_context.mutex);

    // If currently connected, send the subscription now. Otherwise it will
    // be (re-)issued on the next MQTT_EVENT_CONNECTED.
    if (s_context.connected && s_context.client) {
        int msg_id = esp_mqtt_client_subscribe(s_context.client, topic, s_context.config.qos_level);
        if (msg_id < 0) {
            ESP_LOGW(TAG, "Failed to subscribe to topic %s (will retry on reconnect)", topic);
            // Keep the registration; reconnect handler will retry.
        }
    }

    return ESP_OK;
}

esp_err_t mqtt_logger_set_command_handler(mqtt_logger_command_cb_t callback)
{
    if (!s_context.initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(s_context.mutex, pdMS_TO_TICKS(SEMAPHORE_TIMEOUT_MS));
    s_context.command_cb = callback;
    xSemaphoreGive(s_context.mutex);

    return ESP_OK;
}

esp_err_t mqtt_logger_get_stats(mqtt_logger_stats_t *stats)
{
    if (!stats) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!s_context.initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(s_context.mutex, pdMS_TO_TICKS(SEMAPHORE_TIMEOUT_MS));
    memcpy(stats, &s_context.stats, sizeof(mqtt_logger_stats_t));
    stats->is_connected = s_context.connected;
    xSemaphoreGive(s_context.mutex);

    return ESP_OK;
}

bool mqtt_logger_is_connected(void)
{
    return s_context.initialized && s_context.connected;
}

esp_err_t mqtt_logger_reconnect(void)
{
    if (!s_context.initialized || !s_context.client) {
        return ESP_ERR_INVALID_STATE;
    }

    return esp_mqtt_client_reconnect(s_context.client);
}

// Private functions

static void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id,
                               void *event_data)
{
    (void)handler_args;
    (void)base;
    esp_mqtt_event_handle_t event = event_data;

    switch ((esp_mqtt_event_id_t)event_id) {
        case MQTT_EVENT_CONNECTED:
            ESP_LOGI(TAG, "MQTT connected");
            s_context.connected = true;

            // Subscribe to command topic
            if (s_context.config.command_topic) {
                esp_mqtt_client_subscribe(s_context.client, s_context.config.command_topic, 1);
            }

            // (Re-)issue any subscriptions registered via mqtt_logger_subscribe()
            for (int i = 0; i < MQTT_LOGGER_MAX_SUBSCRIPTIONS; i++) {
                if (s_context.subscriptions[i].topic != NULL) {
                    esp_mqtt_client_subscribe(s_context.client, s_context.subscriptions[i].topic,
                                              s_context.config.qos_level);
                }
            }

            // Publish online status
            char status_msg[128];
            snprintf(status_msg, sizeof(status_msg),
                     "{\"status\":\"online\",\"timestamp\":%" PRId64 "}", get_timestamp_ms());
            mqtt_logger_publish_status(status_msg);

            xSemaphoreTake(s_context.mutex, pdMS_TO_TICKS(SEMAPHORE_TIMEOUT_MS));
            s_context.stats.reconnect_count++;
            xSemaphoreGive(s_context.mutex);
            break;

        case MQTT_EVENT_DISCONNECTED:
            ESP_LOGW(TAG, "MQTT disconnected");
            s_context.connected = false;
            break;

        case MQTT_EVENT_SUBSCRIBED:
            ESP_LOGI(TAG, "MQTT subscribed, msg_id=%d", event->msg_id);
            break;

        case MQTT_EVENT_UNSUBSCRIBED:
            ESP_LOGI(TAG, "MQTT unsubscribed, msg_id=%d", event->msg_id);
            break;

        case MQTT_EVENT_PUBLISHED: {
            xSemaphoreTake(s_context.mutex, pdMS_TO_TICKS(SEMAPHORE_TIMEOUT_MS));
            s_context.stats.messages_sent++;
            s_context.stats.last_message_time = get_timestamp_ms();
            xSemaphoreGive(s_context.mutex);
            const mqtt_logger_published_cb_t cb = s_published_cb;
            if (cb != NULL) {
                cb(event->msg_id);
            }
            break;
        }

        case MQTT_EVENT_DATA:
            // Handle remote commands. event->topic is NOT NUL-terminated; the
            // received length must match the configured topic exactly,
            // otherwise "robocar" would match "robocar/cmd" via strncmp.
            if (s_context.config.command_topic && event->topic && event->topic_len > 0 &&
                (size_t)event->topic_len == strlen(s_context.config.command_topic) &&
                strncmp(event->topic, s_context.config.command_topic, event->topic_len) == 0) {
                // event->data is untrusted input from a network boundary and is
                // NOT NUL-terminated. mqtt_command_extract_line() also rejects a
                // message fragmented across multiple MQTT_EVENT_DATA callbacks
                // (event->total_data_len / event->current_data_offset) — the
                // topic ("target") was resolved on the first callback, and
                // dispatching on a fragment would act on a truncated command
                // before the rest of it arrives.
                char cmd_line[MQTT_COMMAND_MAX_LEN + 1];
                if (mqtt_command_extract_line(event->data, event->data_len, event->total_data_len,
                                              event->current_data_offset, cmd_line,
                                              sizeof(cmd_line))) {
                    ESP_LOGI(TAG, "Received command: %s", console_cmd_log_text(cmd_line));
                    if (s_context.command_cb) {
                        s_context.command_cb(cmd_line);
                    } else {
                        ESP_LOGW(TAG, "No command handler registered — dropping: %s",
                                 console_cmd_log_text(cmd_line));
                    }
                } else {
                    ESP_LOGW(TAG, "Rejected malformed/oversized command payload (%d/%d bytes)",
                             event->data_len, event->total_data_len);
                }
            }

            // Dispatch to subscriptions registered via mqtt_logger_subscribe().
            // event->topic is NOT NUL-terminated; copy a bounded slice to a stack
            // buffer so the callback can treat its `topic` argument as a C string.
            if (event->topic != NULL && event->topic_len > 0) {
                char topic_buf[128];
                int copy_len = event->topic_len < (int)sizeof(topic_buf) - 1
                                   ? event->topic_len
                                   : (int)sizeof(topic_buf) - 1;
                memcpy(topic_buf, event->topic, copy_len);
                topic_buf[copy_len] = '\0';

                for (int i = 0; i < MQTT_LOGGER_MAX_SUBSCRIPTIONS; i++) {
                    mqtt_subscription_t *sub = &s_context.subscriptions[i];
                    if (sub->topic == NULL || sub->callback == NULL) {
                        continue;
                    }
                    // Exact-match dispatch. Wildcard subscriptions (`+`, `#`)
                    // are still forwarded to the broker, but no consumer in
                    // this codebase relies on wildcard local dispatch yet.
                    if (strcmp(sub->topic, topic_buf) == 0) {
                        sub->callback(topic_buf, event->data, event->data_len);
                    }
                }
            }
            break;

        case MQTT_EVENT_ERROR:
            ESP_LOGE(TAG, "MQTT error occurred");
            xSemaphoreTake(s_context.mutex, pdMS_TO_TICKS(SEMAPHORE_TIMEOUT_MS));
            s_context.stats.messages_failed++;
            xSemaphoreGive(s_context.mutex);
            break;

        default:
            break;
    }
}

static int64_t get_timestamp_ms(void)
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (int64_t)tv.tv_sec * 1000 + tv.tv_usec / 1000;
}
