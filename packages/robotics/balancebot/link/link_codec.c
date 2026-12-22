#include "link_codec.h"

#include <string.h>

#define HEADER_LEN 2u  // type, seq
#define CRC_LEN 2u

#define HELLO_LEN 8u
#define DRIVE_LEN 6u
#define STATE_LEN 18u
#define EVENT_LEN 2u

#define HELLO_FLAG_REPLY_WANTED 0x01u

// With a body this short every COBS block is under 254 bytes, so the encoding
// adds exactly one byte and never needs the 0xFF "no zero follows" block.
_Static_assert(LINK_MAX_BODY < 254u, "cobs_encode() handles one-byte overhead only");
_Static_assert(STATE_LEN <= LINK_MAX_PAYLOAD, "the longest message must fit");

// ---- Bytes

static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}

static void put_u32(uint8_t *p, uint32_t v)
{
    put_u16(p, (uint16_t)(v & 0xFFFFu));
    put_u16(p + 2, (uint16_t)(v >> 16));
}

static uint16_t get_u16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

static int16_t get_i16(const uint8_t *p)
{
    return (int16_t)get_u16(p);
}

static int32_t get_i32(const uint8_t *p)
{
    return (int32_t)(get_u16(p) | ((uint32_t)get_u16(p + 2) << 16));
}

uint16_t link_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc = (uint16_t)(crc ^ (data[i] << 8));
        for (int bit = 0; bit < 8; bit++) {
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000u) ? 0x1021 : 0));
        }
    }
    return crc;
}

// ---- COBS

// Writes len + 1 bytes, none of them zero.
static void cobs_encode(const uint8_t *in, size_t len, uint8_t *out)
{
    size_t code_at = 0;
    for (size_t i = 0; i < len; i++) {
        if (in[i] == 0) {
            out[code_at] = (uint8_t)(i + 1 - code_at);
            code_at = i + 1;
        } else {
            out[i + 1] = in[i];
        }
    }
    out[code_at] = (uint8_t)(len + 1 - code_at);
}

// `in` holds no zero and len >= 1. Writes len - 1 bytes; false when a block
// runs past the end.
static bool cobs_decode(const uint8_t *in, size_t len, uint8_t *out)
{
    size_t next_code = in[0];
    for (size_t i = 1; i < len; i++) {
        if (i == next_code) {
            out[i - 1] = 0;
            next_code = i + in[i];
        } else {
            out[i - 1] = in[i];
        }
    }
    return next_code == len;
}

// ---- Messages

static bool state_valid(uint8_t state, uint8_t fault_cause)
{
    return state <= LINK_STATE_FAULT && fault_cause <= LINK_FAULT_PACK_LOW;
}

static bool event_valid(uint8_t event)
{
    return event >= LINK_EVENT_ARMED && event <= LINK_EVENT_UPDATE_RESULT;
}

// Payload of `msg` into p, its length into *len. False when it is invalid.
static bool pack(const link_msg_t *msg, uint8_t *p, size_t *len)
{
    switch (msg->type) {
        case LINK_MSG_HELLO:
            if (msg->hello.protocol == 0) {
                return false;
            }
            p[0] = msg->hello.protocol;
            p[1] = msg->hello.reply_wanted ? HELLO_FLAG_REPLY_WANTED : 0u;
            put_u16(p + 2, msg->hello.fw_major);
            put_u16(p + 4, msg->hello.fw_minor);
            put_u16(p + 6, msg->hello.fw_patch);
            *len = HELLO_LEN;
            return true;
        case LINK_MSG_DRIVE:
            put_u16(p, (uint16_t)msg->drive.speed_sps);
            put_u16(p + 2, (uint16_t)msg->drive.turn_sps);
            put_u16(p + 4, msg->drive.valid_ms);
            *len = DRIVE_LEN;
            return true;
        case LINK_MSG_STOP:
        case LINK_MSG_DISARM:
            *len = 0;
            return true;
        case LINK_MSG_STATE:
            if (!state_valid(msg->state.state, msg->state.fault_cause)) {
                return false;
            }
            p[0] = msg->state.state;
            p[1] = msg->state.fault_cause;
            put_u16(p + 2, (uint16_t)msg->state.pitch_cdeg);
            put_u32(p + 4, (uint32_t)msg->state.steps_left);
            put_u32(p + 8, (uint32_t)msg->state.steps_right);
            put_u16(p + 12, msg->state.pack_cv);
            put_u16(p + 14, (uint16_t)msg->state.drive_speed_sps);
            put_u16(p + 16, (uint16_t)msg->state.drive_turn_sps);
            *len = STATE_LEN;
            return true;
        case LINK_MSG_EVENT:
            if (!event_valid(msg->event.event)) {
                return false;
            }
            p[0] = msg->event.event;
            p[1] = msg->event.detail;
            *len = EVENT_LEN;
            return true;
        default:
            return false;
    }
}

static bool unpack(uint8_t type, const uint8_t *p, size_t len, link_msg_t *msg)
{
    *msg = (link_msg_t){.type = type};
    switch (type) {
        case LINK_MSG_HELLO:
            // Frozen: a later version may be longer.
            if (len < HELLO_LEN || p[0] == 0) {
                return false;
            }
            msg->hello.protocol = p[0];
            msg->hello.reply_wanted = (p[1] & HELLO_FLAG_REPLY_WANTED) != 0;
            msg->hello.fw_major = get_u16(p + 2);
            msg->hello.fw_minor = get_u16(p + 4);
            msg->hello.fw_patch = get_u16(p + 6);
            return true;
        case LINK_MSG_DRIVE:
            if (len != DRIVE_LEN) {
                return false;
            }
            msg->drive.speed_sps = get_i16(p);
            msg->drive.turn_sps = get_i16(p + 2);
            msg->drive.valid_ms = get_u16(p + 4);
            if (msg->drive.valid_ms > LINK_DRIVE_VALID_MAX_MS) {
                msg->drive.valid_ms = LINK_DRIVE_VALID_MAX_MS;
            }
            return true;
        case LINK_MSG_STOP:
        case LINK_MSG_DISARM:
            return true;  // frozen: anything a later version appends is ignored
        case LINK_MSG_STATE:
            if (len != STATE_LEN || !state_valid(p[0], p[1])) {
                return false;
            }
            msg->state.state = p[0];
            msg->state.fault_cause = p[1];
            msg->state.pitch_cdeg = get_i16(p + 2);
            msg->state.steps_left = get_i32(p + 4);
            msg->state.steps_right = get_i32(p + 8);
            msg->state.pack_cv = get_u16(p + 12);
            msg->state.drive_speed_sps = get_i16(p + 14);
            msg->state.drive_turn_sps = get_i16(p + 16);
            return true;
        case LINK_MSG_EVENT:
            if (len != EVENT_LEN || !event_valid(p[0])) {
                return false;
            }
            msg->event.event = p[0];
            msg->event.detail = p[1];
            return true;
        default:
            return false;
    }
}

// ---- Send

void link_tx_init(link_tx_t *tx)
{
    tx->seq = 0;
}

size_t link_encode(link_tx_t *tx, const link_msg_t *msg, uint8_t *out, size_t cap)
{
    uint8_t body[LINK_MAX_BODY];
    size_t payload_len = 0;
    if (!pack(msg, body + HEADER_LEN, &payload_len)) {
        return 0;
    }
    body[0] = msg->type;
    body[1] = tx->seq;
    size_t len = HEADER_LEN + payload_len;
    put_u16(body + len, link_crc16(body, len));
    len += CRC_LEN;

    size_t frame_len = len + 3u;  // COBS code byte, two delimiters
    if (frame_len > cap) {
        return 0;
    }
    out[0] = 0;
    cobs_encode(body, len, out + 1);
    out[frame_len - 1] = 0;
    tx->seq++;
    return frame_len;
}

// ---- Receive

void link_rx_init(link_rx_t *rx)
{
    memset(rx, 0, sizeof *rx);
}

bool link_rx_peer_compatible(const link_rx_t *rx)
{
    return rx->peer.protocol == LINK_PROTOCOL_VERSION;
}

static bool is_frozen(uint8_t type)
{
    return type == LINK_MSG_HELLO || type == LINK_MSG_STOP || type == LINK_MSG_DISARM;
}

// One frame, `len` >= 1 encoded bytes in rx->buf.
static bool receive_frame(link_rx_t *rx, size_t len, link_msg_t *out)
{
    uint8_t body[LINK_MAX_BODY];
    const size_t body_len = len - 1;
    if (body_len < HEADER_LEN + CRC_LEN || !cobs_decode(rx->buf, len, body) ||
        get_u16(body + body_len - CRC_LEN) != link_crc16(body, body_len - CRC_LEN)) {
        rx->stats.corrupt++;
        return false;
    }

    const uint8_t type = body[0];
    const uint8_t seq = body[1];
    link_msg_t msg;
    const bool valid = unpack(type, body + HEADER_LEN, body_len - HEADER_LEN - CRC_LEN, &msg);

    // A peer says HELLO when it starts, with seq back at 0, so the gap before
    // a HELLO is not loss.
    if (rx->seq_known && !(valid && type == LINK_MSG_HELLO)) {
        rx->stats.lost += (uint8_t)(seq - rx->next_seq);
    }
    rx->seq_known = true;
    rx->next_seq = (uint8_t)(seq + 1u);

    if (!valid) {
        rx->stats.invalid++;
        return false;
    }
    if (type == LINK_MSG_HELLO) {
        rx->peer = msg.hello;
    }
    if (!is_frozen(type) && !link_rx_peer_compatible(rx)) {
        rx->stats.refused++;
        return false;
    }
    rx->stats.accepted++;
    *out = msg;
    return true;
}

bool link_rx_push(link_rx_t *rx, uint8_t byte, link_msg_t *out)
{
    if (byte != 0) {
        if (rx->len < sizeof rx->buf) {
            rx->buf[rx->len++] = byte;
        } else {
            rx->overflow = true;
        }
        return false;
    }

    const size_t len = rx->len;
    const bool overflow = rx->overflow;
    rx->len = 0;
    rx->overflow = false;
    if (overflow) {
        rx->stats.oversize++;
        return false;
    }
    return len > 0 && receive_frame(rx, len, out);
}
