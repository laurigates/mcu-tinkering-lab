/**
 * @file wifi_manager.h
 * @brief Brainbox WiFi: stored credentials and Improv provisioning on top of
 *        the shared wifi-sta component, which owns the link and reconnecting.
 */

#ifndef WIFI_MANAGER_H
#define WIFI_MANAGER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#define WIFI_SSID_MAX_LEN 32                // Maximum SSID length
#define WIFI_PASSWORD_MAX_LEN 64            // Maximum password length
#define WIFI_HOSTNAME "thinkpack-brainbox"  // DHCP hostname

// WiFi credentials structure
typedef struct {
    char ssid[WIFI_SSID_MAX_LEN + 1];
    char password[WIFI_PASSWORD_MAX_LEN + 1];
} wifi_credentials_t;

/**
 * @brief Initialize NVS and start the radio in STA mode, joining nothing yet.
 *
 * Call thinkpack_mesh_init() between this and wifi_manager_connect(): the mesh
 * sets its channel, which the driver refuses while a join is in progress.
 */
esp_err_t wifi_manager_init(void);

/**
 * @brief Start joining a network and return at once; reconnects by itself.
 *
 * @param ssid     Network name; NULL or "" uses the credentials in NVS.
 * @param password Password for @p ssid.
 * @return ESP_ERR_NOT_FOUND when no SSID is given or stored.
 */
esp_err_t wifi_manager_connect(const char *ssid, const char *password);

/** @brief True while the link is up and has an IP address. */
bool wifi_manager_is_connected(void);

/** @brief Write the station's IPv4 address to @p buf (16 bytes is enough). */
esp_err_t wifi_manager_get_ip(char *buf, size_t len);

/**
 * @brief Save WiFi credentials to NVS
 *
 * Stores credentials for automatic reconnection.
 *
 * @param credentials Pointer to credentials structure
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t wifi_manager_save_credentials(const wifi_credentials_t *credentials);

/**
 * @brief Load WiFi credentials from NVS
 *
 * @param credentials Pointer to structure to fill with loaded credentials
 * @return ESP_OK on success, ESP_ERR_NVS_NOT_FOUND if no stored credentials
 */
esp_err_t wifi_manager_load_credentials(wifi_credentials_t *credentials);

/**
 * @brief Run Improv WiFi Serial provisioning over UART0.
 *
 * This function is intended to be called from the brainbox main() when
 * @ref wifi_manager_load_credentials returns ESP_ERR_NVS_NOT_FOUND (no
 * stored credentials). It installs the UART0 driver, hands bytes to the
 * Improv parser, and blocks the caller up to @p timeout_ms waiting for
 * the browser to send SSID + password.
 *
 * On success the credentials are saved to NVS and the function returns
 * ESP_OK. The caller should then invoke @ref wifi_manager_connect("", "")
 * to actually join the network.
 *
 * The call is idempotent in the sense that repeated invocations when
 * credentials already exist return ESP_OK immediately without starting
 * the parser — callers do not need to re-check NVS state.
 *
 * @param timeout_ms How long to wait for provisioning (0 = wait forever).
 * @return ESP_OK on successful provisioning or when credentials already
 *         exist, ESP_ERR_TIMEOUT on timeout, other ESP errors on driver
 *         failures.
 */
esp_err_t wifi_manager_start_improv_provisioning(uint32_t timeout_ms);

#endif  // WIFI_MANAGER_H
