#include "link_session.h"

#include <math.h>
#include <stdlib.h>

// strtoul() rather than sscanf(), which adds about 10 KB to the image.
static link_hello_t hello_from_version(const char *version)
{
    link_hello_t h = {.protocol = LINK_PROTOCOL_VERSION};
    uint16_t part[3];
    const char *p = version;
    for (int i = 0; i < 3; i++) {
        char *end;
        const unsigned long v = strtoul(p, &end, 10);
        if (end == p || v > UINT16_MAX || *end != (i < 2 ? '.' : '\0')) {
            return h;
        }
        part[i] = (uint16_t)v;
        p = end + 1;
    }
    h.fw_major = part[0];
    h.fw_minor = part[1];
    h.fw_patch = part[2];
    return h;
}

void link_session_init(link_session_t *ls, const char *version, uint32_t now_ms)
{
    *ls = (link_session_t){
        .self = hello_from_version(version),
        .enabled = true,
        .last_probe_ms = now_ms - LINK_PROBE_MS,
        .last_state_ms = now_ms - LINK_STATE_PERIOD_MS,
        .seen_state = BAL_STATE_IDLE,
    };
    link_tx_init(&ls->tx);
    link_rx_init(&ls->rx);
}

link_peer_t link_session_peer(const link_session_t *ls, uint32_t now_ms)
{
    if (ls->rx.peer.protocol == 0) {
        return LINK_PEER_NONE;
    }
    if (now_ms - ls->last_heard_ms >= LINK_SILENT_MS) {
        return LINK_PEER_SILENT;
    }
    return link_rx_peer_compatible(&ls->rx) ? LINK_PEER_OK : LINK_PEER_INCOMPATIBLE;
}

// ---- Receive

static bool drive_to_cmd(link_session_t *ls, const link_drive_t *d, uint32_t age_ms,
                         balance_cmd_t *cmd)
{
    if (d->valid_ms != 0 && age_ms >= d->valid_ms) {
        ls->stats.stale++;
        return false;
    }
    const uint32_t left_ms = d->valid_ms != 0 ? d->valid_ms - age_ms : 0u;
    *cmd = (balance_cmd_t){.cmd = CMD_DRIVE,
                           .drive = {.speed_sps = (float)d->speed_sps,
                                     .turn_sps = (float)d->turn_sps,
                                     .seconds = (float)left_ms / 1000.0f}};
    return true;
}

bool link_session_receive(link_session_t *ls, uint8_t byte, uint32_t now_ms, uint32_t age_ms,
                          const balance_snapshot_t *snap, balance_cmd_t *cmd)
{
    link_msg_t msg;
    if (!link_rx_push(&ls->rx, byte, &msg)) {
        return false;
    }
    ls->heard = true;
    ls->last_heard_ms = now_ms;

    if (msg.type == LINK_MSG_HELLO) {
        ls->hello_reply_due = ls->hello_reply_due || msg.hello.reply_wanted;
        return false;
    }
    if (msg.type != LINK_MSG_DRIVE && msg.type != LINK_MSG_STOP && msg.type != LINK_MSG_DISARM) {
        return false;  // STATE and EVENT only go the other way
    }
    if (!ls->enabled) {
        ls->stats.ignored++;
        return false;
    }
    // Core 1 does not drain its queue while it starts up (seconds), and the
    // console and the pack cutoff share it. So a repeated command must not fill
    // it, and one that core 1 would drop is not sent.
    const bool running = snap->state == BAL_STATE_RUN;
    if (snap->core1_starting || (msg.type != LINK_MSG_DISARM && !running)) {
        ls->stats.idle++;
        return false;
    }
    if (msg.type == LINK_MSG_DRIVE) {
        if (!drive_to_cmd(ls, &msg.drive, age_ms, cmd)) {
            return false;
        }
    } else if (msg.type == LINK_MSG_STOP) {
        *cmd = (balance_cmd_t){.cmd = CMD_DRIVE,
                               .drive = {.speed_sps = 0.0f, .turn_sps = 0.0f, .seconds = 0.0f}};
    } else {
        *cmd = (balance_cmd_t){.cmd = CMD_DISARM};
    }
    ls->stats.commands++;
    return true;
}

// ---- Send

static int16_t to_i16(float v)
{
    if (isnan(v)) {
        return 0;
    }
    if (v >= (float)INT16_MAX) {
        return INT16_MAX;
    }
    if (v <= (float)INT16_MIN) {
        return INT16_MIN;
    }
    return (int16_t)lroundf(v);
}

static link_msg_t state_msg(const balance_snapshot_t *snap, uint16_t pack_cv)
{
    return (link_msg_t){.type = LINK_MSG_STATE,
                        .state = {
                            .state = snap->state,
                            .fault_cause = snap->fault_cause,
                            .pitch_cdeg = to_i16(snap->pitch_deg * 100.0f),
                            .steps_left = snap->steps_left,
                            .steps_right = snap->steps_right,
                            .pack_cv = pack_cv,
                            .drive_speed_sps = to_i16(snap->drive_speed_sps),
                            .drive_turn_sps = to_i16(snap->drive_turn_sps),
                        }};
}

// Note what changed since the last snapshot. Without a compatible companion the
// changes are dropped, so one that connects later does not get old ones.
static void watch_events(link_session_t *ls, const balance_snapshot_t *snap)
{
    const bool send = link_rx_peer_compatible(&ls->rx);
    if (snap->state != ls->seen_state) {
        ls->seen_state = snap->state;
        if (snap->state == BAL_STATE_RUN) {
            ls->armed_due = send;
        } else if (snap->state == BAL_STATE_FAULT) {
            ls->fell_due = send;
            ls->fell_cause = snap->fault_cause;
        }
    }
    if (snap->pack_low != ls->seen_pack_low) {
        ls->seen_pack_low = snap->pack_low;
        ls->pack_low_due = send && snap->pack_low;
    }
}

static size_t send_event(link_session_t *ls, bool *due, link_event_code_t event, uint8_t detail,
                         uint8_t *out, size_t cap)
{
    *due = false;
    const link_msg_t msg = {.type = LINK_MSG_EVENT,
                            .event = {.event = (uint8_t)event, .detail = detail}};
    return link_encode(&ls->tx, &msg, out, cap);
}

size_t link_session_next_frame(link_session_t *ls, uint32_t now_ms, const balance_snapshot_t *snap,
                               uint16_t pack_cv, uint8_t *out, size_t cap)
{
    watch_events(ls, snap);

    // Asking also serves as the answer.
    const bool quiet = !ls->heard || now_ms - ls->last_heard_ms >= LINK_PROBE_MS;
    const bool probe = quiet && now_ms - ls->last_probe_ms >= LINK_PROBE_MS;
    if (probe || ls->hello_reply_due) {
        link_msg_t msg = {.type = LINK_MSG_HELLO, .hello = ls->self};
        msg.hello.reply_wanted = probe;
        ls->hello_reply_due = false;
        if (probe) {
            ls->last_probe_ms = now_ms;
        }
        return link_encode(&ls->tx, &msg, out, cap);
    }
    if (ls->armed_due) {
        return send_event(ls, &ls->armed_due, LINK_EVENT_ARMED, 0, out, cap);
    }
    if (ls->fell_due) {
        return send_event(ls, &ls->fell_due, LINK_EVENT_FELL, ls->fell_cause, out, cap);
    }
    if (ls->pack_low_due) {
        return send_event(ls, &ls->pack_low_due, LINK_EVENT_PACK_LOW, 0, out, cap);
    }
    const uint32_t since_state = now_ms - ls->last_state_ms;
    if (link_rx_peer_compatible(&ls->rx) && since_state >= LINK_STATE_PERIOD_MS) {
        // Keep the average rate over a late poll, but never catch up in a burst.
        ls->last_state_ms = since_state < 2u * LINK_STATE_PERIOD_MS
                                ? ls->last_state_ms + LINK_STATE_PERIOD_MS
                                : now_ms;
        const link_msg_t msg = state_msg(snap, pack_cv);
        return link_encode(&ls->tx, &msg, out, cap);
    }
    return 0;
}
