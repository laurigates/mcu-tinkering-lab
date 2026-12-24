// The balance controller's end of the companion link (ADR-048): which received
// messages become commands for core 1, and which frames are due. Pure C with no
// SDK includes so the host tests compile it (tests/host/test_link_session.c);
// link_uart.c moves the bytes. Core 0 only.
//
// A lost link needs no action here. A DRIVE stays in force for at most
// LINK_DRIVE_VALID_MAX_MS, then core 1 ramps to a stop and keeps balancing
// (drive.h), so silence from the companion can never cut the motors.
#ifndef BALANCEBOT_LINK_SESSION_H
#define BALANCEBOT_LINK_SESSION_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ipc.h"
#include "link_codec.h"

#define LINK_STATE_PERIOD_MS 20u  // STATE at 50 Hz
// With nothing received for this long, ask for a HELLO; again at this interval.
#define LINK_PROBE_MS 1000u
// Nothing received for this long: the companion counts as gone.
#define LINK_SILENT_MS 3000u

typedef enum {
    LINK_PEER_NONE = 0,      // no HELLO since boot
    LINK_PEER_SILENT,        // it was there; nothing for LINK_SILENT_MS
    LINK_PEER_INCOMPATIBLE,  // other protocol version: only STOP and DISARM count
    LINK_PEER_OK,
} link_peer_t;

typedef struct {
    uint32_t commands;  // given to the caller to queue for core 1
    uint32_t ignored;   // received while the link is off
    uint32_t idle;      // DRIVE or STOP while not balancing
    uint32_t stale;     // DRIVE that ran out before core 0 read it
} link_session_stats_t;

typedef struct {
    link_tx_t tx;
    link_rx_t rx;
    link_hello_t self;
    bool enabled;  // `link off` clears it: commands are ignored, STATE still goes out
    bool hello_reply_due;
    bool heard;              // anything accepted since boot
    uint32_t last_heard_ms;  // valid while `heard`
    uint32_t last_probe_ms;
    uint32_t last_state_ms;
    // Events are changes between the snapshots seen here.
    uint8_t seen_state;
    bool seen_pack_low;
    bool armed_due;
    bool fell_due;
    bool pack_low_due;
    uint8_t fell_cause;
    link_session_stats_t stats;
} link_session_t;

// `version` is the firmware's "major.minor.patch"; anything else is sent as
// 0.0.0. The first HELLO is due at once.
void link_session_init(link_session_t *ls, const char *version, uint32_t now_ms);

// Feed one received byte. True when it completed a command for core 1, now in
// *cmd. `age_ms` is the longest the byte can have waited since it arrived (the
// time since the last poll): it comes off a DRIVE's valid-for time, so a stall
// on core 0 does not extend a drive.
bool link_session_receive(link_session_t *ls, uint8_t byte, uint32_t now_ms, uint32_t age_ms,
                          const balance_snapshot_t *snap, balance_cmd_t *cmd);

// Write the next frame due into `out` and return its length, or 0 when nothing
// is due. Call until it returns 0, with at least LINK_MAX_FRAME bytes of `cap`.
size_t link_session_next_frame(link_session_t *ls, uint32_t now_ms, const balance_snapshot_t *snap,
                               uint16_t pack_cv, uint8_t *out, size_t cap);

link_peer_t link_session_peer(const link_session_t *ls, uint32_t now_ms);

#endif  // BALANCEBOT_LINK_SESSION_H
