// Host unit tests for link/link_codec.c (ADR-048): the wire format, and what
// the receiver does with frame loss, corruption, the S3's boot text and a peer
// on another protocol version.
#include "link_codec.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "ipc.h"

_Static_assert((int)LINK_STATE_IDLE == (int)BAL_STATE_IDLE, "state codes must match ipc.h");
_Static_assert((int)LINK_STATE_RUN == (int)BAL_STATE_RUN, "state codes must match ipc.h");
_Static_assert((int)LINK_STATE_FAULT == (int)BAL_STATE_FAULT, "state codes must match ipc.h");
_Static_assert((int)LINK_FAULT_NONE == (int)FAULT_CAUSE_NONE, "fault codes must match ipc.h");
_Static_assert((int)LINK_FAULT_TILT == (int)FAULT_CAUSE_TILT, "fault codes must match ipc.h");
_Static_assert((int)LINK_FAULT_IMU == (int)FAULT_CAUSE_IMU, "fault codes must match ipc.h");
_Static_assert((int)LINK_FAULT_PACK_LOW == (int)FAULT_CAUSE_PACK_LOW,
               "fault codes must match ipc.h");

// assert() aborts without flushing a redirected stdout, so print and flush
// the failing case's name first (.claude/rules/testing.md).
static void check(int cond, const char *what)
{
    if (!cond) {
        printf("FAIL: %s\n", what);
        fflush(stdout);
    }
    assert(cond);
}

// ---- Helpers

static const link_msg_t HELLO = {
    .type = LINK_MSG_HELLO,
    .hello = {.protocol = LINK_PROTOCOL_VERSION,
              .reply_wanted = true,
              .fw_major = 0,
              .fw_minor = 3,
              .fw_patch = 512},
};
static const link_msg_t DRIVE = {
    .type = LINK_MSG_DRIVE,
    .drive = {.speed_sps = -1500, .turn_sps = 256, .valid_ms = 200},
};
static const link_msg_t STOP = {.type = LINK_MSG_STOP};
static const link_msg_t DISARM = {.type = LINK_MSG_DISARM};
static const link_msg_t STATE = {
    .type = LINK_MSG_STATE,
    .state = {.state = LINK_STATE_FAULT,
              .fault_cause = LINK_FAULT_TILT,
              .pitch_cdeg = -3012,
              .steps_left = -2147483647 - 1,
              .steps_right = 70000,
              .pack_cv = 1185,
              .drive_speed_sps = -2000,
              .drive_turn_sps = 1000},
};
static const link_msg_t EVENT = {
    .type = LINK_MSG_EVENT,
    .event = {.event = LINK_EVENT_FELL, .detail = LINK_FAULT_IMU},
};

static int same(const link_msg_t *a, const link_msg_t *b)
{
    if (a->type != b->type) {
        return 0;
    }
    switch (a->type) {
        case LINK_MSG_HELLO:
            return a->hello.protocol == b->hello.protocol &&
                   a->hello.reply_wanted == b->hello.reply_wanted &&
                   a->hello.fw_major == b->hello.fw_major &&
                   a->hello.fw_minor == b->hello.fw_minor && a->hello.fw_patch == b->hello.fw_patch;
        case LINK_MSG_DRIVE:
            return a->drive.speed_sps == b->drive.speed_sps &&
                   a->drive.turn_sps == b->drive.turn_sps && a->drive.valid_ms == b->drive.valid_ms;
        case LINK_MSG_STATE:
            return a->state.state == b->state.state &&
                   a->state.fault_cause == b->state.fault_cause &&
                   a->state.pitch_cdeg == b->state.pitch_cdeg &&
                   a->state.steps_left == b->state.steps_left &&
                   a->state.steps_right == b->state.steps_right &&
                   a->state.pack_cv == b->state.pack_cv &&
                   a->state.drive_speed_sps == b->state.drive_speed_sps &&
                   a->state.drive_turn_sps == b->state.drive_turn_sps;
        case LINK_MSG_EVENT:
            return a->event.event == b->event.event && a->event.detail == b->event.detail;
        default:
            return 1;
    }
}

// Feed bytes; returns how many messages came out, the last one in *out.
static int feed(link_rx_t *rx, const uint8_t *data, size_t len, link_msg_t *out)
{
    int n = 0;
    for (size_t i = 0; i < len; i++) {
        n += link_rx_push(rx, data[i], out) ? 1 : 0;
    }
    return n;
}

static int send(link_tx_t *tx, link_rx_t *rx, const link_msg_t *msg, link_msg_t *out)
{
    uint8_t frame[LINK_MAX_FRAME];
    size_t len = link_encode(tx, msg, frame, sizeof frame);
    check(len > 0, "message encodes");
    return feed(rx, frame, len, out);
}

// A sender and a receiver that have already exchanged a matching HELLO.
static void connect(link_tx_t *tx, link_rx_t *rx)
{
    link_msg_t out;
    link_tx_init(tx);
    link_rx_init(rx);
    check(send(tx, rx, &HELLO, &out) == 1, "HELLO is delivered");
}

// Frame an arbitrary body with a correct CRC, independently of link_encode(),
// for messages a well-behaved sender would never produce.
static size_t raw_frame(uint8_t type, uint8_t seq, const uint8_t *payload, size_t payload_len,
                        uint8_t *out)
{
    uint8_t body[128];
    size_t n = 0;
    body[n++] = type;
    body[n++] = seq;
    for (size_t i = 0; i < payload_len; i++) {
        body[n++] = payload[i];
    }
    uint16_t crc = link_crc16(body, n);
    body[n++] = (uint8_t)(crc & 0xFFu);
    body[n++] = (uint8_t)(crc >> 8);

    size_t w = 0;
    out[w++] = 0;
    size_t start = 0;
    for (size_t i = 0; i <= n; i++) {
        if (i == n || body[i] == 0) {
            out[w++] = (uint8_t)(i - start + 1);
            for (size_t j = start; j < i; j++) {
                out[w++] = body[j];
            }
            start = i + 1;
        }
    }
    out[w++] = 0;
    return w;
}

// ---- Wire format

static void test_crc_reference_value(void)
{
    check(link_crc16((const uint8_t *)"123456789", 9) == 0x29B1u, "CRC-16/CCITT-FALSE check value");
    check(link_crc16(NULL, 0) == 0xFFFFu, "CRC of nothing is the init value");
}

// The bytes themselves, so an edit that changes both ends alike still fails:
// the boards are flashed separately. CRCs computed with Python's
// binascii.crc_hqx(data, 0xFFFF).
static void test_golden_frames(void)
{
    link_tx_t tx;
    link_tx_init(&tx);
    uint8_t frame[LINK_MAX_FRAME];

    // clang-format off
    static const uint8_t stop[] = {0x00, 0x02, 0x03, 0x03, 0x5C, 0x48, 0x00};
    static const uint8_t drive[] = {
        0x00, 0x05, 0x02, 0x01, 0x24, 0xFA, 0x03, 0x01, 0xC8, 0x03, 0x65, 0xE4,
        0x00,
    };
    static const uint8_t state[] = {
        0x00, 0x07, 0x05, 0x02, 0x02, 0x01, 0x3C, 0xF4, 0x01, 0x01, 0x05, 0x80,
        0x70, 0x11, 0x01, 0x09, 0xA1, 0x04, 0x30, 0xF8, 0xE8, 0x03, 0xCE, 0xD0,
        0x00,
    };
    // clang-format on

    size_t len = link_encode(&tx, &STOP, frame, sizeof frame);
    check(len == sizeof stop && memcmp(frame, stop, len) == 0, "golden STOP, seq 0");
    len = link_encode(&tx, &DRIVE, frame, sizeof frame);
    check(len == sizeof drive && memcmp(frame, drive, len) == 0, "golden DRIVE, seq 1");
    len = link_encode(&tx, &STATE, frame, sizeof frame);
    check(len == sizeof state && memcmp(frame, state, len) == 0, "golden STATE, seq 2");
}

static void test_round_trip(void)
{
    const link_msg_t *all[] = {&HELLO, &DRIVE, &STOP, &DISARM, &STATE, &EVENT};
    link_tx_t tx;
    link_rx_t rx;
    connect(&tx, &rx);
    // Enough frames to take seq through its wrap, and every byte value it has
    // through COBS.
    for (int i = 0; i < 600; i++) {
        link_msg_t out;
        memset(&out, 0xAA, sizeof out);
        const link_msg_t *msg = all[i % 6];
        check(send(&tx, &rx, msg, &out) == 1, "one frame, one message");
        check(same(msg, &out), "fields survive the round trip");
    }
    check(rx.stats.accepted == 601, "all accepted");
    check(rx.stats.lost == 0 && rx.stats.corrupt == 0 && rx.stats.invalid == 0 &&
              rx.stats.refused == 0 && rx.stats.oversize == 0,
          "a clean link counts no errors, the seq wrap included");
    check(rx.peer.fw_minor == 3 && rx.peer.fw_patch == 512, "the peer's firmware version is kept");
}

static void test_frames_hold_no_inner_zero(void)
{
    link_tx_t tx;
    link_tx_init(&tx);
    const link_msg_t zeros = {.type = LINK_MSG_STATE};
    for (int i = 0; i < 256; i++) {
        uint8_t frame[LINK_MAX_FRAME];
        size_t len = link_encode(&tx, &zeros, frame, sizeof frame);
        check(len > 2 && frame[0] == 0 && frame[len - 1] == 0, "delimited at both ends");
        check(memchr(frame + 1, 0, len - 2) == NULL, "no zero inside a frame");
    }
}

static void test_encode_refuses(void)
{
    link_tx_t tx;
    link_tx_init(&tx);
    uint8_t frame[LINK_MAX_FRAME];
    size_t need = link_encode(&tx, &STATE, frame, sizeof frame);
    check(need > 0 && tx.seq == 1, "seq advances with a frame");

    memset(frame, 0x55, sizeof frame);
    check(link_encode(&tx, &STATE, frame, need - 1) == 0, "one byte short is refused");
    check(frame[0] == 0x55, "nothing is written");
    link_msg_t bad = {.type = 0};
    check(link_encode(&tx, &bad, frame, sizeof frame) == 0, "type 0 is refused");
    bad.type = 200;
    check(link_encode(&tx, &bad, frame, sizeof frame) == 0, "an unknown type is refused");
    bad = STATE;
    bad.state.state = 3;
    check(link_encode(&tx, &bad, frame, sizeof frame) == 0, "a bad state is refused");
    bad = HELLO;
    bad.hello.protocol = 0;
    check(link_encode(&tx, &bad, frame, sizeof frame) == 0, "protocol 0 is refused");
    check(tx.seq == 1, "a refused message does not use a seq");
}

// ---- Loss

static void test_lost_frames_are_counted(void)
{
    link_tx_t tx;
    link_rx_t rx;
    connect(&tx, &rx);
    uint8_t frame[LINK_MAX_FRAME];
    link_msg_t out;
    for (int i = 0; i < 3; i++) {
        (void)link_encode(&tx, &DRIVE, frame, sizeof frame);  // never arrives
    }
    check(send(&tx, &rx, &DRIVE, &out) == 1, "the frame after a gap is delivered");
    check(rx.stats.lost == 3, "three lost");
    check(send(&tx, &rx, &DRIVE, &out) == 1 && rx.stats.lost == 3, "counted once");
}

// A peer that reboots starts again at seq 0. That is not 200-odd lost frames.
static void test_peer_restart_is_not_loss(void)
{
    link_tx_t tx;
    link_rx_t rx;
    connect(&tx, &rx);
    link_msg_t out;
    for (int i = 0; i < 50; i++) {
        send(&tx, &rx, &DRIVE, &out);
    }
    link_tx_init(&tx);
    check(send(&tx, &rx, &HELLO, &out) == 1, "HELLO after a restart");
    check(send(&tx, &rx, &DRIVE, &out) == 1, "and the link goes on");
    check(rx.stats.lost == 0, "a restart counts no loss");
}

// The cable is pulled at every possible byte, then the next frame arrives.
static void test_truncated_frame(void)
{
    uint8_t frame[LINK_MAX_FRAME];
    link_tx_t probe = {0};
    size_t len = link_encode(&probe, &DRIVE, frame, sizeof frame);
    for (size_t cut = 0; cut < len - 1; cut++) {
        link_tx_t tx;
        link_rx_t rx;
        connect(&tx, &rx);
        link_msg_t out;
        (void)link_encode(&tx, &DRIVE, frame, sizeof frame);
        check(feed(&rx, frame, cut, &out) == 0, "a cut frame delivers nothing");
        check(send(&tx, &rx, &STOP, &out) == 1 && out.type == LINK_MSG_STOP,
              "the next frame is delivered");
        check(rx.stats.lost == 1, "and the cut one counts as lost");
    }
}

// ---- Corruption

// Every single-bit error in every message: never a changed message, and the
// link is back at the latest one frame later.
static void test_single_bit_errors(void)
{
    const link_msg_t *all[] = {&HELLO, &DRIVE, &STOP, &DISARM, &STATE, &EVENT};
    for (size_t m = 0; m < 6; m++) {
        uint8_t frame[LINK_MAX_FRAME];
        link_tx_t probe = {.seq = 1};
        size_t len = link_encode(&probe, all[m], frame, sizeof frame);
        for (size_t bit = 0; bit < len * 8; bit++) {
            link_tx_t tx;
            link_rx_t rx;
            connect(&tx, &rx);
            link_msg_t out;
            (void)link_encode(&tx, all[m], frame, sizeof frame);
            frame[bit / 8] ^= (uint8_t)(1u << (bit % 8));
            for (size_t i = 0; i < len; i++) {
                if (link_rx_push(&rx, frame[i], &out)) {
                    check(same(all[m], &out), "a delivered message is the one sent");
                }
            }
            check(send(&tx, &rx, &STOP, &out) == 1 && out.type == LINK_MSG_STOP,
                  "the next frame is delivered");
        }
    }
}

// A block length that points past the end decodes to the same bytes, so the CRC
// cannot see it. It is still not a frame the sender wrote.
static void test_cobs_overrun(void)
{
    link_tx_t tx;
    link_rx_t rx;
    connect(&tx, &rx);
    link_msg_t out;
    uint8_t frame[LINK_MAX_FRAME];
    size_t len = link_encode(&tx, &STOP, frame, sizeof frame);
    check(frame[1] == len - 2, "one block, no zero in the body");
    frame[1]++;
    check(feed(&rx, frame, len, &out) == 0 && rx.stats.corrupt == 1, "an overrun is corrupt");
}

// xorshift32, seeded, so a failure repeats.
static uint32_t next_random(uint32_t *s)
{
    *s ^= *s << 13;
    *s ^= *s >> 17;
    *s ^= *s << 5;
    return *s;
}

// Bytes that carry no frame. A random frame passes the CRC once in 65536, and
// must then still have a known type, its length and its values, so this fixed
// seed delivers none.
static void test_random_bytes(void)
{
    link_tx_t tx;
    link_rx_t rx;
    connect(&tx, &rx);
    uint32_t seed = 0xB0B0CAFEu;
    link_msg_t out;
    for (int i = 0; i < 2000000; i++) {
        // One zero in 16, for frame-sized runs.
        uint32_t r = next_random(&seed);
        uint8_t byte = (r & 0xF00u) == 0 ? 0 : (uint8_t)r;
        check(!link_rx_push(&rx, byte, &out), "noise delivers nothing");
        check(rx.len <= sizeof rx.buf, "the buffer is never overrun");
    }
    check(rx.stats.corrupt > 1000, "and it is counted");
    check(send(&tx, &rx, &STOP, &out) == 1, "a frame straight after the noise is delivered");
}

static void test_oversize_frame(void)
{
    link_tx_t tx;
    link_rx_t rx;
    connect(&tx, &rx);
    link_msg_t out;
    for (int i = 0; i < 5000; i++) {
        check(!link_rx_push(&rx, 'U', &out), "a run without a delimiter delivers nothing");
    }
    check(send(&tx, &rx, &STOP, &out) == 1, "the next frame is delivered");
    check(rx.stats.oversize == 1 && rx.stats.corrupt == 0, "counted once, as oversize");

    // The longest frame the format allows is not oversize.
    uint8_t payload[LINK_MAX_PAYLOAD + 1];
    memset(payload, 0x11, sizeof payload);
    uint8_t frame[128];
    size_t len = raw_frame(LINK_MSG_STOP, tx.seq, payload, LINK_MAX_PAYLOAD, frame);
    check(len == LINK_MAX_FRAME, "LINK_MAX_FRAME is the longest frame");
    check(feed(&rx, frame, len, &out) == 1, "the longest frame is received");
    len = raw_frame(LINK_MSG_STOP, (uint8_t)(tx.seq + 1), payload, LINK_MAX_PAYLOAD + 1, frame);
    check(feed(&rx, frame, len, &out) == 0 && rx.stats.oversize == 2, "one byte more is not");
}

// ---- Boot text

// The S3's ROM prints this on the link pin at every reset, with no 0x00 in it.
static void test_boot_text(void)
{
    static const char BOOT[] =
        "ESP-ROM:esp32s3-20210327\r\nBuild:Mar 27 2021\r\n"
        "rst:0x1 (POWERON),boot:0x8 (SPI_FAST_FLASH_BOOT)\r\n"
        "SPIWP:0xee\r\nmode:DIO, clock div:1\r\nload:0x3fce3810,len:0x178c\r\n"
        "entry 0x403c98d0\r\n";
    const size_t boot_len = sizeof BOOT - 1;

    // Every tail of it, so also the short ones that fit a frame buffer.
    for (size_t from = 0; from <= boot_len; from++) {
        link_tx_t tx;
        link_rx_t rx;
        link_tx_init(&tx);
        link_rx_init(&rx);
        link_msg_t out;
        check(feed(&rx, (const uint8_t *)BOOT + from, boot_len - from, &out) == 0,
              "boot text delivers nothing");
        check(send(&tx, &rx, &HELLO, &out) == 1 && out.type == LINK_MSG_HELLO,
              "the first frame after boot text is delivered");
        check(rx.stats.lost == 0, "boot text is not frame loss");
    }
}

// The S3 crashes halfway through a frame, prints boot text and comes back.
static void test_reboot_mid_frame(void)
{
    link_tx_t tx;
    link_rx_t rx;
    connect(&tx, &rx);
    link_msg_t out;
    uint8_t frame[LINK_MAX_FRAME];
    size_t len = link_encode(&tx, &DRIVE, frame, sizeof frame);
    check(feed(&rx, frame, len / 2, &out) == 0, "half a frame");
    check(feed(&rx, (const uint8_t *)"rst:0xc\r\n", 9, &out) == 0, "then boot text");
    link_tx_init(&tx);
    check(send(&tx, &rx, &HELLO, &out) == 1, "then HELLO");
    check(send(&tx, &rx, &DRIVE, &out) == 1 && same(&DRIVE, &out), "then DRIVE");
}

// ---- Versions

static void test_nothing_but_the_frozen_three_before_hello(void)
{
    link_tx_t tx;
    link_rx_t rx;
    link_tx_init(&tx);
    link_rx_init(&rx);
    link_msg_t out;
    check(!link_rx_peer_compatible(&rx), "no peer yet");
    check(send(&tx, &rx, &DRIVE, &out) == 0, "DRIVE before HELLO is refused");
    check(send(&tx, &rx, &STATE, &out) == 0, "STATE before HELLO is refused");
    check(send(&tx, &rx, &EVENT, &out) == 0, "EVENT before HELLO is refused");
    check(rx.stats.refused == 3, "and counted");
    check(send(&tx, &rx, &STOP, &out) == 1, "STOP is delivered");
    check(send(&tx, &rx, &DISARM, &out) == 1, "DISARM is delivered");
    check(send(&tx, &rx, &HELLO, &out) == 1, "HELLO is delivered");
    check(link_rx_peer_compatible(&rx), "and opens the link");
    check(send(&tx, &rx, &DRIVE, &out) == 1, "DRIVE is delivered after it");
}

static void test_version_mismatch(void)
{
    link_tx_t tx;
    link_rx_t rx;
    connect(&tx, &rx);
    link_msg_t out;
    link_msg_t other = HELLO;
    other.hello.protocol = LINK_PROTOCOL_VERSION + 1;

    check(send(&tx, &rx, &other, &out) == 1, "a foreign HELLO is delivered");
    check(!link_rx_peer_compatible(&rx), "and closes a link that was open");
    check(rx.peer.protocol == LINK_PROTOCOL_VERSION + 1, "the version is there for `stat`");
    check(send(&tx, &rx, &DRIVE, &out) == 0 && rx.stats.refused == 1, "DRIVE is refused");
    check(send(&tx, &rx, &STATE, &out) == 0, "STATE is refused");
    check(send(&tx, &rx, &STOP, &out) == 1 && out.type == LINK_MSG_STOP, "STOP works");
    check(send(&tx, &rx, &DISARM, &out) == 1 && out.type == LINK_MSG_DISARM, "DISARM works");
    check(rx.stats.lost == 0, "refused frames are not lost frames");
    check(send(&tx, &rx, &HELLO, &out) == 1 && send(&tx, &rx, &DRIVE, &out) == 1,
          "a matching HELLO opens the link again");
}

// A later version may append to the frozen messages.
static void test_frozen_messages_may_grow(void)
{
    link_rx_t rx;
    link_rx_init(&rx);
    link_msg_t out;
    uint8_t frame[128];
    const uint8_t hello[] = {9, 0xFF, 1, 0, 2, 0, 3, 0, 0xDE, 0xAD};
    size_t len = raw_frame(LINK_MSG_HELLO, 0, hello, sizeof hello, frame);
    check(feed(&rx, frame, len, &out) == 1, "a longer HELLO is delivered");
    check(out.hello.protocol == 9 && out.hello.reply_wanted && out.hello.fw_major == 1 &&
              out.hello.fw_minor == 2 && out.hello.fw_patch == 3,
          "with the fields this version knows");
    len = raw_frame(LINK_MSG_STOP, 1, hello, 4, frame);
    check(feed(&rx, frame, len, &out) == 1 && out.type == LINK_MSG_STOP, "a longer STOP stops");
    len = raw_frame(LINK_MSG_DISARM, 2, hello, 4, frame);
    check(feed(&rx, frame, len, &out) == 1 && out.type == LINK_MSG_DISARM, "a longer DISARM too");
}

// ---- Content checks

// No type outside the list is ever delivered, whatever its length: the
// companion has no way to arm, tune or write flash.
static void test_unknown_types(void)
{
    link_tx_t tx;
    link_rx_t rx;
    connect(&tx, &rx);
    link_msg_t out;
    const uint8_t payload[LINK_MAX_PAYLOAD] = {0};
    uint8_t frame[128];
    uint32_t tried = 0;
    for (unsigned type = 0; type < 256; type++) {
        if (type >= LINK_MSG_HELLO && type <= LINK_MSG_EVENT) {
            continue;
        }
        for (size_t n = 0; n <= LINK_MAX_PAYLOAD; n++) {
            size_t len = raw_frame((uint8_t)type, tx.seq++, payload, n, frame);
            check(feed(&rx, frame, len, &out) == 0, "an unknown type is dropped");
            tried++;
        }
    }
    check(rx.stats.invalid == tried && rx.stats.lost == 0, "and counted as invalid");
}

static void test_wrong_lengths(void)
{
    static const struct {
        uint8_t type;
        size_t len;
    } EXACT[] = {{LINK_MSG_DRIVE, 6}, {LINK_MSG_STATE, 18}, {LINK_MSG_EVENT, 2}};
    link_tx_t tx;
    link_rx_t rx;
    connect(&tx, &rx);
    link_msg_t out;
    const uint8_t payload[LINK_MAX_PAYLOAD] = {1};  // a valid event code
    uint8_t frame[128];
    for (size_t m = 0; m < sizeof EXACT / sizeof EXACT[0]; m++) {
        for (size_t n = 0; n <= LINK_MAX_PAYLOAD; n++) {
            size_t len = raw_frame(EXACT[m].type, tx.seq++, payload, n, frame);
            check(feed(&rx, frame, len, &out) == (n == EXACT[m].len), "only the exact length");
        }
    }
    for (size_t n = 0; n < 8; n++) {
        size_t len = raw_frame(LINK_MSG_HELLO, tx.seq++, payload, n, frame);
        check(feed(&rx, frame, len, &out) == 0, "a short HELLO is dropped");
    }
    check(link_rx_peer_compatible(&rx), "and does not disturb the peer");
}

static void test_bad_values(void)
{
    link_tx_t tx;
    link_rx_t rx;
    connect(&tx, &rx);
    link_msg_t out;
    uint8_t frame[128];
    const uint8_t hello[8] = {0};
    size_t len = raw_frame(LINK_MSG_HELLO, 1, hello, 8, frame);
    check(feed(&rx, frame, len, &out) == 0, "protocol 0 is dropped");
    check(link_rx_peer_compatible(&rx), "and does not disturb the peer");
    uint8_t state[18] = {3};
    len = raw_frame(LINK_MSG_STATE, 2, state, 18, frame);
    check(feed(&rx, frame, len, &out) == 0, "an unknown state is dropped");
    state[0] = LINK_STATE_FAULT;
    state[1] = 4;
    len = raw_frame(LINK_MSG_STATE, 3, state, 18, frame);
    check(feed(&rx, frame, len, &out) == 0, "an unknown fault cause is dropped");
    const uint8_t none[2] = {0, 0};
    len = raw_frame(LINK_MSG_EVENT, 4, none, 2, frame);
    check(feed(&rx, frame, len, &out) == 0, "event 0 is dropped");
    const uint8_t high[2] = {LINK_EVENT_UPDATE_RESULT + 1, 0};
    len = raw_frame(LINK_MSG_EVENT, 5, high, 2, frame);
    check(feed(&rx, frame, len, &out) == 0, "an unknown event is dropped");
    check(rx.stats.invalid == 5, "all counted");
}

static void test_drive_validity_is_clamped(void)
{
    link_tx_t tx;
    link_rx_t rx;
    connect(&tx, &rx);
    link_msg_t out;
    link_msg_t msg = DRIVE;
    msg.drive.valid_ms = LINK_DRIVE_VALID_MAX_MS;
    check(send(&tx, &rx, &msg, &out) == 1 && out.drive.valid_ms == 300, "300 ms passes");
    msg.drive.valid_ms = 0;
    check(send(&tx, &rx, &msg, &out) == 1 && out.drive.valid_ms == 0, "0 passes");

    // From a sender that does not clamp.
    uint8_t frame[128];
    const uint8_t long_drive[] = {100, 0, 0, 0, 0xFF, 0xFF};
    size_t len = raw_frame(LINK_MSG_DRIVE, tx.seq, long_drive, sizeof long_drive, frame);
    check(feed(&rx, frame, len, &out) == 1 && out.drive.speed_sps == 100 &&
              out.drive.valid_ms == LINK_DRIVE_VALID_MAX_MS,
          "65 s is cut to 300 ms by the receiver");
}

int main(void)
{
    test_crc_reference_value();
    test_golden_frames();
    test_round_trip();
    test_frames_hold_no_inner_zero();
    test_encode_refuses();
    test_lost_frames_are_counted();
    test_peer_restart_is_not_loss();
    test_truncated_frame();
    test_single_bit_errors();
    test_cobs_overrun();
    test_random_bytes();
    test_oversize_frame();
    test_boot_text();
    test_reboot_mid_frame();
    test_nothing_but_the_frozen_three_before_hello();
    test_version_mismatch();
    test_frozen_messages_may_grow();
    test_unknown_types();
    test_wrong_lengths();
    test_bad_values();
    test_drive_validity_is_clamped();
    printf("test_link_codec: all passed\n");
    return 0;
}
