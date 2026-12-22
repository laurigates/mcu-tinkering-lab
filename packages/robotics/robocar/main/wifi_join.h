/**
 * @file wifi_join.h
 * @brief Keep the robot on the best WiFi network it knows (#848).
 *
 * wifi_networks_core.c decides; this file reads the known networks from NVS
 * and carries the decisions out through wifi_manager. Only the network
 * supervisor task calls it once the boot is over, apart from
 * wifi_join_request_reload().
 */

#ifndef WIFI_JOIN_H
#define WIFI_JOIN_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Read the known networks and start over. True when there is at least one. */
bool wifi_join_start(void);

/** One step. Never waits on the radio. */
void wifi_join_poll(void);

/** Improv joined and saved a network by itself: read the list, keep the link. */
void wifi_join_adopt_link(void);

/** The stored networks changed (`wifi forget`). From any task; the list is
 *  read at the next poll. */
void wifi_join_request_reload(void);

#ifdef __cplusplus
}
#endif

#endif /* WIFI_JOIN_H */
