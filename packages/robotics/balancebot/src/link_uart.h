// The companion link's hardware side on core 0 (ADR-048): UART0 TX on XIAO D2
// and UART1 RX on D1, one direction each. The decisions are link_session.c's.
#ifndef BALANCEBOT_LINK_UART_H
#define BALANCEBOT_LINK_UART_H

#include <stdbool.h>
#include <stdint.h>

#include "ipc.h"
#include "link_session.h"

#define LINK_UART_BAUD 460800u

// `version` is the firmware's "major.minor.patch". Call on core 0: the receive
// interrupt runs on the core that calls it. A board with nothing on D1 and D2
// is fine; the RX pull-up keeps it idle.
void link_uart_init(const char *version);

// Handle what arrived and send what is due. Never blocks. `snap` is the latest
// snapshot.
void link_uart_poll(const balance_snapshot_t *snap);

// `link off`: ignore the companion's commands until `link on` or a reset. A
// DRIVE in force runs out on its own.
void link_uart_set_enabled(bool enabled);

typedef struct {
    link_peer_t peer;
    bool enabled;
    link_hello_t hello;  // the companion's last HELLO; protocol 0 before one
    uint32_t heard_ms;   // since the last accepted frame; valid once peer is not NONE
    link_rx_stats_t rx;
    link_session_stats_t session;
    uint32_t line_errors;  // framing, parity, break or overrun, per byte
    uint32_t overflow;     // bytes dropped because core 0 did not poll in time
    uint32_t queue_full;   // of session.commands, those core 1's queue had no room for
} link_status_t;

link_status_t link_uart_get_status(void);

#endif  // BALANCEBOT_LINK_UART_H
