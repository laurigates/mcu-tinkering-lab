// Link between the balance controller (RP2350) and the companion (ESP32-S3),
// ADR-048: frame codec, message set and version gate. Pure C with no SDK or
// ESP-IDF includes, no floats and no allocation, because both firmwares and
// the host tests (tests/host/test_link_codec.c) compile this one copy.
//
// Frame on the wire:
//
//   0x00 | COBS( type | seq | payload | crc16 ) | 0x00
//
// - COBS removes every zero from the body, so 0x00 only ever marks a frame
//   edge and a receiver that joins mid-frame recovers at the next one.
// - The leading 0x00 closes whatever noise came before: the S3's ROM prints
//   boot text on the link pin, which holds no 0x00 and would otherwise swallow
//   the first frame. Empty frames are ignored, so it costs one byte.
// - seq counts frames per direction, modulo 256.
// - crc16 is CRC-16/CCITT-FALSE over type, seq and payload.
// - Multi-byte fields, the CRC included, are little-endian.
//
// Payloads (byte offsets):
//
//   HELLO  0 protocol version  1 flags (bit 0: reply wanted)
//          2 firmware major u16  4 minor u16  6 patch u16
//   DRIVE  0 speed i16 steps/s  2 turn i16 steps/s  4 valid-for u16 ms
//   STOP   empty
//   DISARM empty
//   STATE  0 state  1 fault cause  2 pitch i16 0.01 deg
//          4 left steps i32  8 right steps i32  12 pack u16 10 mV (0: no pack)
//          14 drive speed i16 steps/s  16 drive turn i16 steps/s
//   EVENT  0 event  1 detail
//
// HELLO, STOP and DISARM are frozen: a later version may append fields to them
// but not change or remove any, so two boards with different versions can
// still tell, and the companion can still stop the robot. Any change to the
// other messages, or a new one, bumps LINK_PROTOCOL_VERSION.
//
// There is deliberately no message that arms, changes a gain or writes flash.
//
// What the callers do:
// - Send HELLO with reply_wanted at start, and again until the peer's HELLO
//   arrives; answer one that has reply_wanted set with one that has not.
// - The controller also asks for a HELLO after 1 s without a frame, to see that
//   the companion is still there. So a HELLO does not mean the sender restarted.
// - Repeat STOP and DISARM until STATE shows the result. Frames can be lost.
// - Treat EVENT as a hint and STATE as the truth, for the same reason.
#ifndef BALANCEBOT_LINK_CODEC_H
#define BALANCEBOT_LINK_CODEC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// 0 is reserved: it means "no HELLO received yet".
#define LINK_PROTOCOL_VERSION 1u

// Longest time a DRIVE may stay in force. The receiver clamps to it, so a
// companion that asks for more cannot make the robot outrun a dead link.
#define LINK_DRIVE_VALID_MAX_MS 300u

#define LINK_MAX_PAYLOAD 32u
#define LINK_MAX_BODY (2u + LINK_MAX_PAYLOAD + 2u)  // type, seq, payload, CRC
// Body, one COBS code byte and both delimiters.
#define LINK_MAX_FRAME (LINK_MAX_BODY + 3u)

typedef enum {
    LINK_MSG_HELLO = 1,   // both directions
    LINK_MSG_DRIVE = 2,   // S3 -> RP2350
    LINK_MSG_STOP = 3,    // S3 -> RP2350: speed and turn to 0, keep balancing
    LINK_MSG_DISARM = 4,  // S3 -> RP2350: motors off, the robot falls
    LINK_MSG_STATE = 5,   // RP2350 -> S3
    LINK_MSG_EVENT = 6,   // RP2350 -> S3
} link_msg_type_t;

// Same values as balance_state_t (src/ipc.h); test_link_codec.c holds them
// equal. Repeated here because the companion does not include the RP2350's
// headers.
typedef enum {
    LINK_STATE_IDLE = 0,
    LINK_STATE_RUN = 1,
    LINK_STATE_FAULT = 2,
} link_state_code_t;

// Same values as fault_cause_t (src/ipc.h), held equal the same way.
typedef enum {
    LINK_FAULT_NONE = 0,
    LINK_FAULT_TILT = 1,
    LINK_FAULT_IMU = 2,
    LINK_FAULT_PACK_LOW = 3,
} link_fault_code_t;

typedef enum {
    LINK_EVENT_ARMED = 1,
    LINK_EVENT_FELL = 2,           // detail: link_fault_code_t
    LINK_EVENT_PACK_LOW = 3,       // the pack cutoff latched
    LINK_EVENT_UPDATE_RESULT = 4,  // detail: defined with the update path
} link_event_code_t;

typedef struct {
    uint8_t protocol;
    bool reply_wanted;
    uint16_t fw_major;
    uint16_t fw_minor;
    uint16_t fw_patch;
} link_hello_t;

// Signs and units as in src/drive.h.
typedef struct {
    int16_t speed_sps;
    int16_t turn_sps;
    uint16_t valid_ms;
} link_drive_t;

typedef struct {
    uint8_t state;        // link_state_code_t
    uint8_t fault_cause;  // link_fault_code_t
    int16_t pitch_cdeg;
    int32_t steps_left;  // since boot
    int32_t steps_right;
    uint16_t pack_cv;
    int16_t drive_speed_sps;  // the ramped references in force
    int16_t drive_turn_sps;
} link_state_t;

typedef struct {
    uint8_t event;  // link_event_code_t
    uint8_t detail;
} link_event_t;

typedef struct {
    uint8_t type;  // link_msg_type_t
    union {
        link_hello_t hello;
        link_drive_t drive;
        link_state_t state;
        link_event_t event;
    };
} link_msg_t;

// CRC-16/CCITT-FALSE: polynomial 0x1021, init 0xFFFF, not reflected.
uint16_t link_crc16(const uint8_t *data, size_t len);

typedef struct {
    uint8_t seq;  // of the next frame
} link_tx_t;

void link_tx_init(link_tx_t *tx);

// Write one frame to `out`. Returns its length, or 0 with nothing sent and seq
// unchanged when the message is invalid or `cap` is too small; LINK_MAX_FRAME
// always fits.
size_t link_encode(link_tx_t *tx, const link_msg_t *msg, uint8_t *out, size_t cap);

// What the receiver dropped, and why. Counters wrap.
typedef struct {
    uint32_t accepted;  // delivered to the caller
    uint32_t corrupt;   // bad COBS, too short, or CRC mismatch; boot text lands here
    uint32_t oversize;  // longer than any frame
    uint32_t invalid;   // CRC good, but unknown type, wrong length or bad value
    uint32_t refused;   // valid, but the peer's version is unknown or different
    uint32_t lost;      // gaps in seq; a corrupt frame shows up here too
} link_rx_stats_t;

typedef struct {
    uint8_t buf[LINK_MAX_BODY + 1u];  // COBS-encoded bytes since the last 0x00
    uint8_t len;
    bool overflow;
    bool seq_known;
    uint8_t next_seq;
    link_hello_t peer;  // last HELLO; protocol 0 until one arrives
    link_rx_stats_t stats;
} link_rx_t;

// Forget the peer, any partial frame and the counters.
void link_rx_init(link_rx_t *rx);

// Feed one received byte. True when it completed a message the caller should
// act on, now in *out; otherwise *out is untouched. Until the peer has sent a
// HELLO with this build's protocol version, only HELLO, STOP and DISARM are
// delivered.
bool link_rx_push(link_rx_t *rx, uint8_t byte, link_msg_t *out);

// The peer has said HELLO with this build's protocol version.
bool link_rx_peer_compatible(const link_rx_t *rx);

#endif  // BALANCEBOT_LINK_CODEC_H
