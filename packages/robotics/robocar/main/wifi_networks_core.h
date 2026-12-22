/**
 * @file wifi_networks_core.h
 * @brief The WiFi networks the robot knows, and which one to join (#848).
 *
 * The robot used to know one network, so provisioning it at a second place
 * made it forget the first. This core keeps up to WIFI_NETWORKS_MAX of them,
 * newest first, and decides from a scan which one to try:
 *
 *   - One known network: join it without a scan, as before. wifi_manager keeps
 *     retrying it with its own backoff.
 *   - Several: scan, then try the ones in range, strongest first, then the
 *     ones not seen (a hidden SSID never shows up in a scan). When none
 *     joins, wait and scan again; the wait doubles up to a ceiling.
 *   - A link that drops and comes back within the fast retries stays with its
 *     network. Only when those are spent does the search start again.
 *
 * Pure C with an injected clock. wifi_join.c carries out the actions.
 */

#ifndef WIFI_NETWORKS_CORE_H
#define WIFI_NETWORKS_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WIFI_NETWORKS_MAX 5
/** Buffer sizes with the terminator: 802.11's 32-byte SSID, a 64-digit PSK. */
#define WIFI_NETWORK_SSID_SIZE 33
#define WIFI_NETWORK_PASSWORD_SIZE 65

typedef struct {
    char ssid[WIFI_NETWORK_SSID_SIZE];
    char password[WIFI_NETWORK_PASSWORD_SIZE];
} wifi_network_t;

/** Known networks, most recently provisioned first. */
typedef struct {
    wifi_network_t net[WIFI_NETWORKS_MAX];
    size_t count;
} wifi_networks_t;

/** Buffer for wifi_networks_encode(): two length digits per string. */
#define WIFI_NETWORKS_ENCODED_SIZE \
    (WIFI_NETWORKS_MAX * (WIFI_NETWORK_SSID_SIZE + WIFI_NETWORK_PASSWORD_SIZE + 2) + 1)

/** Index of @p ssid, or -1. */
int wifi_networks_find(const wifi_networks_t *list, const char *ssid);

/** Add at the end. False, with the list unchanged, for an empty or over-long
 *  value, an SSID already known, or a full list. */
bool wifi_networks_append(wifi_networks_t *list, const char *ssid, const char *password);

/** Put a network first, replacing an entry with the same SSID. A full list
 *  drops its last entry. False for an empty or over-long value. */
bool wifi_networks_remember(wifi_networks_t *list, const char *ssid, const char *password);

/** Remove a network. False when it is not in the list. */
bool wifi_networks_forget(wifi_networks_t *list, const char *ssid);

/** Write entries from @p first on as one string, so NVS replaces them in one
 *  write. False when @p out is too small. */
bool wifi_networks_encode(const wifi_networks_t *list, size_t first, char *out, size_t out_size);

/** Append the networks in @p text. Stops at the first malformed entry and
 *  returns false; the ones before it are kept. */
bool wifi_networks_decode(const char *text, wifi_networks_t *list);

/* ---- which one to join --------------------------------------------------- */

/** RSSI of a known network the scan did not see. */
#define WIFI_RSSI_UNSEEN INT8_MIN

/** A scan that has not finished by now counts as one that saw nothing. */
#define WIFI_JOIN_SCAN_TIMEOUT_MS 10000u
/** Wait after a round in which no known network joined: first and longest. */
#define WIFI_JOIN_WAIT_MIN_MS 10000u
#define WIFI_JOIN_WAIT_MAX_MS 300000u

typedef enum {
    WIFI_JOIN_DO_NOTHING = 0,
    WIFI_JOIN_DO_SCAN,    /**< Start a scan. */
    WIFI_JOIN_DO_CONNECT, /**< Join the network wifi_join_target() names. */
} wifi_join_action_t;

typedef enum {
    WIFI_JOIN_IDLE = 0, /**< No known network. */
    WIFI_JOIN_START,
    WIFI_JOIN_SCANNING,
    WIFI_JOIN_JOINING,
    WIFI_JOIN_UP,
    WIFI_JOIN_WAITING, /**< Every known network failed. */
} wifi_join_state_t;

typedef struct {
    wifi_join_state_t state;
    size_t count;
    uint8_t order[WIFI_NETWORKS_MAX];
    size_t next; /**< Position in order[] being tried. */
    uint32_t since_ms;
    uint32_t wait_ms;
} wifi_join_t;

typedef struct {
    bool link_up;
    bool connect_failed; /**< The fast retries of this attempt are spent. */
    bool scan_done;
    const int8_t *rssi; /**< Per known network; read only when scan_done. */
} wifi_join_input_t;

/** Start over with @p count known networks: at boot, and after the list changed. */
void wifi_join_reset(wifi_join_t *j, size_t count);

/** The link is up on a network this search did not pick (Improv). */
void wifi_join_note_up(wifi_join_t *j, size_t count);

/** One step; call it on every poll of the link. */
wifi_join_action_t wifi_join_step(wifi_join_t *j, const wifi_join_input_t *in, uint32_t now_ms);

/** List index of the network being tried. */
size_t wifi_join_target(const wifi_join_t *j);

#ifdef __cplusplus
}
#endif

#endif /* WIFI_NETWORKS_CORE_H */
