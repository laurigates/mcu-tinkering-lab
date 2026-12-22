/**
 * @file credentials_loader.h
 * @brief Secure credential loading with environment variable support
 *
 * This module provides secure credential loading that:
 * 1. Checks environment variables first (for CI/CD)
 * 2. Falls back to credentials.h file
 * 3. Provides validation and secure defaults
 */

#ifndef CREDENTIALS_LOADER_H
#define CREDENTIALS_LOADER_H

#include <stdbool.h>

#include "wifi_networks_core.h"

// Buffer sizes for credentials, terminator included
#define MAX_SSID_LENGTH WIFI_NETWORK_SSID_SIZE
#define MAX_PASSWORD_LENGTH WIFI_NETWORK_PASSWORD_SIZE
#define MAX_API_KEY_LENGTH 256

/**
 * @brief Structure to hold loaded credentials
 */
typedef struct {
    char wifi_ssid[MAX_SSID_LENGTH];
    char wifi_password[MAX_PASSWORD_LENGTH];
    bool credentials_loaded;
} credentials_t;

/**
 * @brief Load credentials from environment variables or credentials.h
 *
 * This function attempts to load credentials in the following order:
 * 1. Environment variables (WIFI_SSID, WIFI_PASSWORD, GEMINI_API_KEY)
 * 2. Fallback to credentials.h file
 *
 * @param creds Pointer to credentials structure to populate
 * @return true if credentials were loaded successfully, false otherwise
 */
bool load_credentials(credentials_t *creds);

/**
 * @brief Validate loaded credentials
 *
 * @param creds Pointer to credentials structure to validate
 * @return true if credentials are valid, false otherwise
 */
bool validate_credentials(const credentials_t *creds);

/**
 * @brief Get WiFi SSID
 *
 * @return Pointer to WiFi SSID string
 */
const char *get_wifi_ssid(void);

/**
 * @brief Get WiFi password
 *
 * @return Pointer to WiFi password string
 */
const char *get_wifi_password(void);

/**
 * @brief Gemini API key, or NULL when none is configured (issue #845).
 *
 * Sources, highest priority first: NVS (`gemini auth <key>` on the serial
 * console), GEMINI_API_KEY in the gitignored credentials.h, then the
 * GEMINI_API_KEY environment variable. Independent of where the WiFi
 * credentials came from, so Improv provisioning does not drop it. A key set
 * at runtime is used by the next request; the returned pointer stays valid
 * until the key is changed twice.
 */
const char *get_gemini_api_key(void);

/** "nvs", "credentials.h", "env" or "none" — where the Gemini key came from. */
const char *get_gemini_api_key_source(void);

/**
 * @brief Whether the Gemini key has been loaded this boot, "none" included.
 *
 * The first get_gemini_api_key() reads NVS, which a task with a PSRAM stack
 * must never do (`cache_utils.c` asserts the stack is internal on every flash
 * operation). main.c loads the key before it creates those tasks and checks
 * this at each creation (issue #1346).
 */
bool credentials_gemini_key_loaded(void);

/**
 * @brief Store a Gemini key in NVS and use it from the next request.
 *
 * @return false for an empty key, one of MAX_API_KEY_LENGTH or more, one with
 *         a space or control character, or an NVS error.
 */
bool credentials_nvs_save_gemini(const char *key);

/** Erase the NVS key and fall back to credentials.h or the environment now. */
bool credentials_nvs_clear_gemini(void);

/**
 * @brief Check if credentials are available
 *
 * @return true if credentials are loaded and valid, false otherwise
 */
bool are_credentials_available(void);

/**
 * @brief Remember a WiFi network in NVS (used by the Improv WiFi provisioner).
 *
 * It becomes the first of up to WIFI_NETWORKS_MAX known networks (#848); one
 * already known gets the new password, and a full list drops its oldest.
 *
 * @param ssid      WiFi SSID (null-terminated)
 * @param password  WiFi password (null-terminated)
 * @return true on success
 */
bool credentials_nvs_save_wifi(const char *ssid, const char *password);

/** Remove one network from NVS. False when it is not stored there. A network
 *  compiled in through credentials.h cannot be removed. */
bool credentials_nvs_forget_wifi(const char *ssid);

/**
 * @brief Every network the robot may join: NVS newest first, then the one in
 *        credentials.h unless it is empty or a placeholder.
 *
 * Reads NVS on every call, so not from a task with a PSRAM stack.
 */
void credentials_wifi_networks(wifi_networks_t *out);

/**
 * @brief Reload credentials from all sources (NVS → env → credentials.h).
 *
 * Call this after credentials_nvs_save_wifi() to make the new credentials
 * available via get_wifi_ssid() / get_wifi_password().
 *
 * @return true if valid credentials are now available
 */
bool credentials_reload(void);

// ---------------------------------------------------------------------------
// MQTT broker credentials (issue #626)
//
// Independent of the WiFi/Gemini set above: a board can be on WiFi with no
// broker credentials, and the broker credentials gate whether the MQTT command
// topic may change anything (see mqtt_command_access_for_credentials()).
// Sources, highest priority first: NVS (`mqtt auth` on the serial console),
// then MQTT_USERNAME/MQTT_PASSWORD in the gitignored credentials.h. Nothing is
// compiled into CI or web-flasher builds — their stub leaves both empty.
// ---------------------------------------------------------------------------

#define MAX_MQTT_USERNAME_LENGTH 33  // 32 characters + NUL
#define MAX_MQTT_PASSWORD_LENGTH 65  // 64 characters + NUL

/** Broker username, or NULL when none is configured. */
const char *get_mqtt_username(void);

/** Broker password, or NULL when none is configured. */
const char *get_mqtt_password(void);

/** "nvs", "credentials.h" or "none" — where the broker credentials came from. */
const char *get_mqtt_credentials_source(void);

/**
 * @brief Store broker credentials in NVS. Both must be non-empty and fit.
 *
 * Takes effect at the next boot: the MQTT client is created once, with the
 * credentials it was given.
 */
bool credentials_nvs_save_mqtt(const char *username, const char *password);

/** Erase NVS broker credentials, falling back to credentials.h at the next boot. */
bool credentials_nvs_clear_mqtt(void);

// ---------------------------------------------------------------------------
// MQTT broker URI (issue #1312)
//
// MQTT_BROKER_URI (config.h, or credentials.h) is compiled in, and a release
// is built with the CMake stub, so a released or OTA image could only reach
// the default broker. `mqtt broker <uri>` on the serial console stores one in
// NVS, read before that default. Read once per boot; a change applies at the
// next boot, like `mqtt auth`.
// ---------------------------------------------------------------------------

/** 127 characters + NUL; `mqtt broker ` leaves 115 of a console line. */
#define MAX_MQTT_BROKER_URI_LENGTH 128

/** True for mqtt://, mqtts://, ws:// or wss:// with a non-empty rest, printable
 *  ASCII without spaces, shorter than MAX_MQTT_BROKER_URI_LENGTH. */
bool credentials_mqtt_broker_uri_valid(const char *uri);

/** The NVS broker URI, or @p build_default when none valid is stored. */
const char *get_mqtt_broker_uri(const char *build_default);

/** "nvs" or "build" — where get_mqtt_broker_uri() takes its URI from. */
const char *get_mqtt_broker_uri_source(void);

/** Store a broker URI in NVS; false for an invalid URI or an NVS error. */
bool credentials_nvs_save_mqtt_broker(const char *uri);

/** Erase the NVS broker URI; the build default applies at the next boot. */
bool credentials_nvs_clear_mqtt_broker(void);

/**
 * Why the last WiFi load from NVS did or did not load (issue #1312): "loaded",
 * "no_namespace" (nothing ever saved), "open_failed" (NVS not initialised or
 * broken), "no_ssid", "no_password", "too_long", "read_failed", "empty_ssid",
 * or "not_read" before the first load. Logged at WARN when it changes.
 */
const char *credentials_wifi_nvs_reason(void);

#endif  // CREDENTIALS_LOADER_H
