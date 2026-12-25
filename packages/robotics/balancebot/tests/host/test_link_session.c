// Host unit tests for link_session.c (ADR-048 step 2): what the balance
// controller does with the companion's messages, and what it sends. A second
// codec instance plays the companion.
#include "link_session.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "config.h"
#include "drive.h"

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

// ---- The companion's side

typedef struct {
    link_session_t ls;
    link_tx_t tx;  // the companion's
    link_rx_t rx;
    balance_snapshot_t snap;
    uint16_t pack_cv;
    uint32_t now;
    uint32_t age;
    // What the companion received since the last clear.
    int hellos, states, events;
    link_msg_t last_hello, last_state;
    link_event_t event[8];
} bench_t;

static link_msg_t hello(uint8_t protocol, bool reply_wanted)
{
    return (link_msg_t){.type = LINK_MSG_HELLO,
                        .hello = {.protocol = protocol, .reply_wanted = reply_wanted}};
}

static link_msg_t drive_msg(int16_t speed, int16_t turn, uint16_t valid_ms)
{
    return (link_msg_t){.type = LINK_MSG_DRIVE,
                        .drive = {.speed_sps = speed, .turn_sps = turn, .valid_ms = valid_ms}};
}

// Send one message to the controller; returns how many commands came out.
static int send(bench_t *b, link_msg_t msg, balance_cmd_t *cmd)
{
    uint8_t frame[LINK_MAX_FRAME];
    const size_t n = link_encode(&b->tx, &msg, frame, sizeof frame);
    check(n > 0, "the companion's message encodes");
    int cmds = 0;
    for (size_t i = 0; i < n; i++) {
        cmds += link_session_receive(&b->ls, frame[i], b->now, b->age, &b->snap, cmd) ? 1 : 0;
    }
    return cmds;
}

// Take every frame due now.
static void collect(bench_t *b)
{
    uint8_t frame[LINK_MAX_FRAME];
    size_t n;
    int frames = 0;
    while ((n = link_session_next_frame(&b->ls, b->now, &b->snap, b->pack_cv, frame,
                                        sizeof frame)) > 0) {
        check(++frames < 10, "the frames due run out");
        for (size_t i = 0; i < n; i++) {
            link_msg_t m;
            if (!link_rx_push(&b->rx, frame[i], &m)) {
                continue;
            }
            if (m.type == LINK_MSG_HELLO) {
                b->hellos++;
                b->last_hello = m;
            } else if (m.type == LINK_MSG_STATE) {
                b->states++;
                b->last_state = m;
            } else if (m.type == LINK_MSG_EVENT) {
                b->event[b->events++ % 8] = m.event;
            }
        }
    }
}

static void clear(bench_t *b)
{
    b->hellos = b->states = b->events = 0;
}

static void run_ms(bench_t *b, uint32_t ms)
{
    for (uint32_t i = 0; i < ms; i++) {
        b->now++;
        collect(b);
    }
}

static void start(bench_t *b, uint32_t now)
{
    memset(b, 0, sizeof *b);
    b->now = now;
    link_session_init(&b->ls, "0.3.12", now);
    link_tx_init(&b->tx);
    link_rx_init(&b->rx);
}

// Up and balancing, with the HELLOs exchanged and the first STATE taken.
static void start_running(bench_t *b)
{
    start(b, 5000);
    b->snap.state = BAL_STATE_RUN;
    balance_cmd_t cmd;
    check(send(b, hello(LINK_PROTOCOL_VERSION, true), &cmd) == 0, "HELLO is not a command");
    collect(b);
    clear(b);
}

// ---- Handshake and liveness

static void test_hello_until_heard(void)
{
    bench_t b;
    start(&b, 0);
    collect(&b);
    check(b.hellos == 1 && b.last_hello.hello.reply_wanted, "asks for a HELLO at start");
    check(b.last_hello.hello.protocol == LINK_PROTOCOL_VERSION, "with its protocol version");
    check(b.last_hello.hello.fw_major == 0 && b.last_hello.hello.fw_minor == 3 &&
              b.last_hello.hello.fw_patch == 12,
          "and its firmware version");
    clear(&b);
    run_ms(&b, 3 * LINK_PROBE_MS);
    check(b.hellos == 3, "repeats at the probe interval while nothing answers");
    check(b.states == 0 && b.events == 0, "and sends nothing else into an empty socket");
    check(link_session_peer(&b.ls, b.now) == LINK_PEER_NONE, "no companion yet");
}

static void test_answers_hello_once(void)
{
    bench_t b;
    start(&b, 0);
    collect(&b);
    clear(&b);
    balance_cmd_t cmd;
    send(&b, hello(LINK_PROTOCOL_VERSION, true), &cmd);
    collect(&b);
    check(b.hellos == 1 && !b.last_hello.hello.reply_wanted, "answers without asking back");
    clear(&b);
    send(&b, hello(LINK_PROTOCOL_VERSION, false), &cmd);
    collect(&b);
    check(b.hellos == 0, "an answer is not answered");
    check(link_session_peer(&b.ls, b.now) == LINK_PEER_OK, "the companion is there");
}

static void test_probe_and_silence(void)
{
    bench_t b;
    start_running(&b);
    run_ms(&b, LINK_PROBE_MS - 1);
    check(b.hellos == 0, "no probe while the companion was heard recently");
    run_ms(&b, 1);
    check(b.hellos == 1 && b.last_hello.hello.reply_wanted, "then it asks");
    balance_cmd_t cmd;
    send(&b, hello(LINK_PROTOCOL_VERSION, false), &cmd);
    clear(&b);
    run_ms(&b, LINK_PROBE_MS - 1);
    check(b.hellos == 0, "an answer resets the wait");
    run_ms(&b, LINK_SILENT_MS);
    check(link_session_peer(&b.ls, b.now) == LINK_PEER_SILENT, "silence is reported");
    send(&b, hello(LINK_PROTOCOL_VERSION, false), &cmd);
    check(link_session_peer(&b.ls, b.now) == LINK_PEER_OK, "and ends with the next frame");
}

static void test_version_string(void)
{
    link_session_t ls;
    link_session_init(&ls, "dev", 0);
    check(ls.self.fw_major == 0 && ls.self.fw_minor == 0 && ls.self.fw_patch == 0,
          "a version that is not x.y.z is sent as 0.0.0");
    link_session_init(&ls, "1.2.70000", 0);
    check(ls.self.fw_major == 0 && ls.self.fw_patch == 0, "so is one that does not fit");
}

// ---- Commands

static void test_drive_command(void)
{
    bench_t b;
    start_running(&b);
    balance_cmd_t cmd;
    check(send(&b, drive_msg(-900, 120, 200), &cmd) == 1, "DRIVE becomes one command");
    check(cmd.cmd == CMD_DRIVE, "CMD_DRIVE");
    check(cmd.drive.speed_sps == -900.0f && cmd.drive.turn_sps == 120.0f, "speed and turn");
    check(fabsf(cmd.drive.seconds - 0.2f) < 1e-6f, "for its valid-for time");
    send(&b, drive_msg(900, 0, 60000), &cmd);
    check(fabsf(cmd.drive.seconds - 0.3f) < 1e-6f, "which is capped at 300 ms");
}

static void test_stop_and_disarm(void)
{
    bench_t b;
    start_running(&b);
    balance_cmd_t cmd;
    check(send(&b, (link_msg_t){.type = LINK_MSG_STOP}, &cmd) == 1, "STOP becomes a command");
    check(cmd.cmd == CMD_DRIVE && cmd.drive.speed_sps == 0.0f && cmd.drive.turn_sps == 0.0f &&
              cmd.drive.seconds == 0.0f,
          "STOP is a drive of nothing, not a disarm");
    check(send(&b, (link_msg_t){.type = LINK_MSG_DISARM}, &cmd) == 1 && cmd.cmd == CMD_DISARM,
          "DISARM disarms");
}

// Core 1 drains its queue only once its loop runs, and the queue also carries
// the console's commands, so nothing useless may be put in it.
static void test_not_balancing(void)
{
    bench_t b;
    start_running(&b);
    balance_cmd_t cmd;
    b.snap.state = BAL_STATE_IDLE;
    check(send(&b, drive_msg(500, 0, 300), &cmd) == 0, "no DRIVE while idle");
    check(send(&b, (link_msg_t){.type = LINK_MSG_STOP}, &cmd) == 0, "no STOP while idle");
    check(b.ls.stats.idle == 2, "both are counted");
    check(send(&b, (link_msg_t){.type = LINK_MSG_DISARM}, &cmd) == 1,
          "DISARM while idle still holds off the auto-arm gesture");
    b.snap.state = BAL_STATE_FAULT;
    check(send(&b, drive_msg(500, 0, 300), &cmd) == 0, "no DRIVE in FAULT");
    b.snap.state = BAL_STATE_IDLE;
    b.snap.core1_starting = true;
    check(send(&b, (link_msg_t){.type = LINK_MSG_DISARM}, &cmd) == 0,
          "nothing at all while core 1 starts");
}

static void test_link_off(void)
{
    bench_t b;
    start_running(&b);
    b.ls.enabled = false;
    balance_cmd_t cmd;
    check(send(&b, drive_msg(500, 0, 300), &cmd) == 0, "off: DRIVE ignored");
    check(send(&b, (link_msg_t){.type = LINK_MSG_STOP}, &cmd) == 0, "off: STOP ignored");
    check(send(&b, (link_msg_t){.type = LINK_MSG_DISARM}, &cmd) == 0, "off: DISARM ignored");
    check(b.ls.stats.ignored == 3, "and counted");
    send(&b, hello(LINK_PROTOCOL_VERSION, true), &cmd);
    clear(&b);
    run_ms(&b, 100);
    check(b.hellos == 1 && b.states == 5, "HELLO and STATE go on");
    b.ls.enabled = true;
    check(send(&b, drive_msg(500, 0, 300), &cmd) == 1, "on again: DRIVE counts");
}

static void test_other_protocol_version(void)
{
    bench_t b;
    start(&b, 0);
    b.snap.state = BAL_STATE_RUN;
    balance_cmd_t cmd;
    send(&b, hello(LINK_PROTOCOL_VERSION + 1, true), &cmd);
    clear(&b);
    run_ms(&b, 100);
    check(link_session_peer(&b.ls, b.now) == LINK_PEER_INCOMPATIBLE, "reported");
    check(b.hellos == 1, "HELLO is answered, so the other side can report it too");
    check(b.states == 0, "no STATE it could misread");
    check(send(&b, drive_msg(500, 0, 300), &cmd) == 0, "DRIVE is refused");
    check(b.ls.rx.stats.refused == 1, "and counted");
    check(send(&b, (link_msg_t){.type = LINK_MSG_STOP}, &cmd) == 1, "STOP works");
    check(send(&b, (link_msg_t){.type = LINK_MSG_DISARM}, &cmd) == 1, "DISARM works");
}

static void test_core0_stall_ages_drive(void)
{
    bench_t b;
    start_running(&b);
    balance_cmd_t cmd;
    b.age = 120;
    check(send(&b, drive_msg(500, 0, 300), &cmd) == 1, "a DRIVE that waited 120 ms counts");
    check(fabsf(cmd.drive.seconds - 0.18f) < 1e-6f, "for what is left of it");
    b.age = 300;
    check(send(&b, drive_msg(500, 0, 300), &cmd) == 0, "one that ran out does not");
    check(b.ls.stats.stale == 1, "and is counted");
    check(send(&b, (link_msg_t){.type = LINK_MSG_STOP}, &cmd) == 1, "STOP never goes stale");
    check(send(&b, drive_msg(500, 0, 0), &cmd) == 1 && cmd.drive.seconds == 0.0f,
          "a DRIVE for 0 ms is a stop, not a stale one");
}

// The cable comes out while driving: core 1's drive ramps to 0 on its own, and
// nothing disarms.
static void test_lost_link_stops_the_drive(void)
{
    bench_t b;
    start_running(&b);
    drive_t d;
    drive_reset(&d);
    const float dt = 0.002f;
    const float speed_max = DRIVE_SPEED_MAX_FRAC * DEFAULT_MAX_RATE_SPS;
    const float turn_max = DRIVE_TURN_MAX_FRAC * DEFAULT_MAX_RATE_SPS;
    int drives = 0;
    int stop_tick = -1;
    const int pull_ms = 3000;
    for (int ms = 0; ms < 6000; ms++) {
        b.now++;
        if (ms < pull_ms && ms % 50 == 0) {
            balance_cmd_t cmd;
            if (send(&b, drive_msg(1000, 300, 300), &cmd) == 1) {
                check(cmd.cmd == CMD_DRIVE, "only drives come out");
                drive_command(&d, cmd.drive.speed_sps, cmd.drive.turn_sps, cmd.drive.seconds,
                              speed_max, turn_max);
                drives++;
            }
        }
        collect(&b);
        if (ms % 2 == 0) {
            drive_step(&d, dt, DRIVE_SPEED_ACCEL_SPS2, DRIVE_TURN_ACCEL_SPS2);
        }
        if (ms == pull_ms - 1) {
            check(d.speed_ref_sps == 1000.0f && d.turn_ref_sps == 300.0f,
                  "20 Hz of DRIVE holds the speed without a gap");
        }
        if (ms > pull_ms && stop_tick < 0 && d.speed_ref_sps == 0.0f && d.turn_ref_sps == 0.0f) {
            stop_tick = ms;
        }
    }
    check(drives == 60, "every DRIVE arrived");
    // 300 ms at most until it runs out, then 1 s to ramp down from 1000.
    check(stop_tick > 0 && stop_tick <= pull_ms + 300 + 1000 + 10, "stopped within 1.3 s");
}

// ---- STATE and EVENT

static void test_state_content(void)
{
    bench_t b;
    start_running(&b);
    b.snap.state = BAL_STATE_FAULT;
    b.snap.fault_cause = FAULT_CAUSE_TILT;
    b.snap.pitch_deg = -30.126f;
    b.snap.steps_left = -123456;
    b.snap.steps_right = 654321;
    b.snap.drive_speed_sps = 499.6f;
    b.snap.drive_turn_sps = -20.4f;
    b.pack_cv = 1187;
    run_ms(&b, LINK_STATE_PERIOD_MS);
    check(b.states == 1, "one STATE per period");
    const link_state_t *s = &b.last_state.state;
    check(s->state == LINK_STATE_FAULT && s->fault_cause == LINK_FAULT_TILT, "state and cause");
    check(s->pitch_cdeg == -3013, "pitch, rounded");
    check(s->steps_left == -123456 && s->steps_right == 654321, "step counts");
    check(s->pack_cv == 1187, "pack voltage");
    check(s->drive_speed_sps == 500 && s->drive_turn_sps == -20, "drive in force");

    b.snap.pitch_deg = 1000.0f;
    b.snap.drive_speed_sps = -1e9f;
    b.snap.drive_turn_sps = NAN;
    run_ms(&b, LINK_STATE_PERIOD_MS);
    check(s->pitch_cdeg == INT16_MAX && s->drive_speed_sps == INT16_MIN && s->drive_turn_sps == 0,
          "values past the field saturate, NaN reads 0");
}

static void test_state_rate(void)
{
    bench_t b;
    start_running(&b);
    run_ms(&b, 1000);
    check(b.states == 50, "50 STATE a second");
    clear(&b);
    // Core 0 away for half a second: no burst to catch up.
    b.now += 500;
    collect(&b);
    check(b.states == 1, "one STATE after a stall");
    // Polled every 3 ms, the average still holds.
    clear(&b);
    for (int i = 0; i < 400; i++) {
        b.now += 3;
        collect(&b);
    }
    check(b.states >= 59 && b.states <= 61, "a slower poll keeps the average rate");
}

static void test_events(void)
{
    bench_t b;
    start_running(&b);
    b.snap.state = BAL_STATE_IDLE;
    run_ms(&b, 5);
    check(b.events == 0, "a disarm is no event");
    b.snap.state = BAL_STATE_RUN;
    run_ms(&b, 5);
    check(b.events == 1 && b.event[0].event == LINK_EVENT_ARMED, "armed, once");
    b.snap.state = BAL_STATE_FAULT;
    b.snap.fault_cause = FAULT_CAUSE_PACK_LOW;
    b.snap.pack_low = true;
    run_ms(&b, 5);
    check(b.events == 3, "a pack cutoff in RUN gives two events");
    check(b.event[1].event == LINK_EVENT_FELL && b.event[1].detail == LINK_FAULT_PACK_LOW,
          "fell, with its cause");
    check(b.event[2].event == LINK_EVENT_PACK_LOW, "and the pack");
    // The hold clears FAULT, and it arms and falls between two polls.
    b.snap.pack_low = false;
    b.snap.state = BAL_STATE_IDLE;
    run_ms(&b, 5);
    b.snap.state = BAL_STATE_FAULT;
    b.snap.fault_cause = FAULT_CAUSE_TILT;
    run_ms(&b, 5);
    check(b.events == 4 && b.event[3].event == LINK_EVENT_FELL &&
              b.event[3].detail == LINK_FAULT_TILT,
          "a fall straight from IDLE is reported");
}

static void test_no_old_events_for_a_new_companion(void)
{
    bench_t b;
    start(&b, 0);
    b.snap.state = BAL_STATE_RUN;
    run_ms(&b, 100);
    balance_cmd_t cmd;
    send(&b, hello(LINK_PROTOCOL_VERSION, true), &cmd);
    run_ms(&b, 100);
    check(b.states > 0 && b.events == 0, "STATE says it is running; the old arming is not sent");
}

static void test_time_wraps(void)
{
    bench_t b;
    start(&b, UINT32_MAX - 500u);
    b.snap.state = BAL_STATE_RUN;
    balance_cmd_t cmd;
    send(&b, hello(LINK_PROTOCOL_VERSION, true), &cmd);
    collect(&b);
    clear(&b);
    run_ms(&b, 990);
    check(b.states == 49 && b.hellos == 0, "the ms clock's wrap at day 49 changes nothing");
    check(link_session_peer(&b.ls, b.now) == LINK_PEER_OK, "nor the companion's state");
}

int main(void)
{
    test_hello_until_heard();
    test_answers_hello_once();
    test_probe_and_silence();
    test_version_string();
    test_drive_command();
    test_stop_and_disarm();
    test_not_balancing();
    test_link_off();
    test_other_protocol_version();
    test_core0_stall_ages_drive();
    test_lost_link_stops_the_drive();
    test_state_content();
    test_state_rate();
    test_events();
    test_no_old_events_for_a_new_companion();
    test_time_wraps();
    printf("test_link_session: all tests passed\n");
    return 0;
}
