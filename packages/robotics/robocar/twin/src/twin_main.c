/**
 * @file twin_main.c
 * @brief robocar-twin: the robocar's planner and executor on a virtual clock
 *        (ADR-030, ADR-036, PRD-017).
 *
 * Every decision below is a call into firmware code compiled for the host:
 * planner_cycle_core.c for the planner cycle, plan_activity / plan_budget /
 * scene_change / ambient_audio / speech_budget / dialogue_style for the gates,
 * gemini_parse.c for the model's reply, goal_state.c for the goal, and
 * reactive_controller.c with motor_controller.c, ultrasonic_core.c, head_aim.c,
 * idle_gaze.c and cliff_core.c for the executor (ADR-036 §1), and
 * voice_turn_core.c, voice_budget.c, ambient_listener_core.c, speech_trigger.c,
 * voice_preroll.c and voice_endpoint.c for the voice path, with gemini_gate.c
 * for the attended window on every request (issue #981). This file owns only what planner_task.c,
 * gemini_backend.c, ambient_listener.c and voice_turn.c own on the robot: sequencing, I/O and time.
 * Where it mirrors one of those, the comment names the firmware lines it follows. What sits under
 * the executor (the rangefinder bus, the PCA9685, the floor sensors) is in
 * twin_exec.c, what sits under the attended window (NVS, the reset reason) in
 * twin_gate.c, and when the speaker is busy in twin_playback.c.
 *
 * Protocol (one JSON object per line):
 *   stdin:  config, world events, {"t":"run"}, then one model_response per
 *           model_request and, with "plant":"external" in config, one
 *           plant_response per plant_request (ADR-036 §3) and one
 *           render_response per render_request (ADR-041 §2).
 *   stdout: trace records (cycle, goal, force_stop, utterance, suppressed,
 *           announce, backoff, note_offered, note, note_not_offered, wheels,
 *           head, led, voice_request, voice_turn, vad, playback), model_request (kind plan or
 *           voice_turn), plant_request, render_request, and a final done.
 *
 * Firmware modules log with printf on the host (goal_state.c's host branch), so
 * stdout is moved to stderr at start and the trace goes to a private dup of the
 * original stdout: nothing a module prints can corrupt the protocol.
 */

#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "activity_led_core.h"
#include "alarm_detect_core.h"
#include "ambient_audio.h"
#include "ambient_listener_core.h"
#include "attention_core.h"
#include "audio_clip.h"
#include "base64.h"
#include "buzzer.h" /* BUZZER_BEEP_MS: the start cue */
#include "cJSON.h"
#include "console_cmd_core.h"
#include "dialogue_style.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "feature_flags_core.h"
#include "gemini_gate.h"
#include "gemini_parse.h"
#include "gemini_request.h"
#include "goal_state.h"
#include "motor_controller.h"
#include "note_gate.h"
#include "plan_activity.h"
#include "plan_budget.h"
#include "planner_capture_core.h"
#include "planner_cycle_core.h"
#include "reactive_controller.h"
#include "scene_change.h"
#include "servo_controller.h"
#include "sound_clips_core.h"
#include "sound_event_core.h"
#include "speech_budget.h"
#include "speech_queue.h" /* SPEECH_TEXT_MAX */
#include "speech_tags.h"
#include "speech_trigger.h"
#include "toy_greet_core.h"
#include "twin_exec.h"
#include "twin_gate.h"
#include "twin_playback.h"
#include "twin_sha256.h"
#include "twin_signals.h"
#include "voice_budget.h"
#include "voice_endpoint.h"
#include "voice_history.h"
#include "voice_persona.h"
#include "voice_preroll.h"
#include "voice_turn_core.h"

/* ========================================================================== */
/* Virtual clock                                                              */
/* ========================================================================== */

/** Milliseconds since boot, 64-bit like esp_timer's microsecond count, so it
 *  never wraps in a run. Firmware modules take their own uint32 casts of it, as
 *  on the robot, which is what puts the day-49 millisecond wrap in reach. */
static uint64_t s_now_ms;

/** The esp_timer shim every firmware module reads: the virtual clock. */
int64_t esp_timer_get_time(void)
{
    return (int64_t)s_now_ms * 1000;
}

/* ========================================================================== */
/* Output                                                                     */
/* ========================================================================== */

static FILE *s_out;

static void die(int code, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    fputs("robocar-twin: ", stderr);
    vfprintf(stderr, fmt, ap);
    fputc('\n', stderr);
    va_end(ap);
    exit(code);
}

/**
 * Append @p s as a JSON string, escaped the way Python's
 * json.dumps(ensure_ascii=False) escapes it: the canonical descriptor is hashed
 * on both sides, so the two serialisations must agree byte for byte.
 */
static size_t json_escape(char *out, size_t cap, size_t pos, const char *s)
{
#define PUT(c)                    \
    do {                          \
        if (pos + 1 < cap) {      \
            out[pos] = (char)(c); \
        }                         \
        pos++;                    \
    } while (0)
    PUT('"');
    for (const unsigned char *p = (const unsigned char *)s; *p; p++) {
        const unsigned char c = *p;
        switch (c) {
            case '"':
                PUT('\\');
                PUT('"');
                break;
            case '\\':
                PUT('\\');
                PUT('\\');
                break;
            case '\n':
                PUT('\\');
                PUT('n');
                break;
            case '\r':
                PUT('\\');
                PUT('r');
                break;
            case '\t':
                PUT('\\');
                PUT('t');
                break;
            case '\b':
                PUT('\\');
                PUT('b');
                break;
            case '\f':
                PUT('\\');
                PUT('f');
                break;
            default:
                if (c < 0x20) {
                    char u[8];
                    snprintf(u, sizeof(u), "\\u%04x", c);
                    for (const char *q = u; *q; q++) {
                        PUT(*q);
                    }
                } else {
                    PUT(c);
                }
        }
    }
    PUT('"');
#undef PUT
    if (cap > 0) {
        out[pos < cap ? pos : cap - 1] = '\0';
    }
    return pos;
}

/** A JSON string literal for @p s in a static buffer, valid until the next call. */
static const char *jstr(const char *s)
{
    static char buf[4 * SPEECH_TEXT_MAX + 64];
    const size_t n = json_escape(buf, sizeof(buf), 0, s ? s : "");
    if (n >= sizeof(buf)) {
        die(4, "string too long to emit (%zu bytes)", n);
    }
    return buf;
}

static void emit(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vfprintf(s_out, fmt, ap);
    va_end(ap);
    fputc('\n', s_out);
    fflush(s_out);
}

/* ========================================================================== */
/* World events                                                               */
/* ========================================================================== */

typedef enum {
    EV_FRAME,
    EV_RANGE,
    EV_RANGE_FAIL,
    EV_SOUND,
    EV_SPEECH,
    EV_VOICE_TURN,
    EV_CONSOLE,
    EV_LINK,
    EV_FLOOR,
    EV_FLAG,
    EV_SOUND_EVENT,
    EV_ALARM,
} ev_kind_t;

typedef struct {
    ev_kind_t kind;
    uint64_t at_ms;
    uint32_t seq; /* file order, for a stable sort */
    char scene[96];
    /* frame: a captured picture in place of the one the scene name makes.
     * Both malloc'd, or both NULL. */
    uint8_t *luma;  /* TWIN_THUMB_W x TWIN_THUMB_H, for the gates */
    char *jpeg_b64; /* for the request body */
    char pose;
    int cm;
    int peak_db;
    uint64_t dur_ms;
    uint32_t window_ms; /* voice_turn: the `listen` window (voice_turn_request()) */
    char line[128];     /* console: the line as typed */
    bool wifi;
    bool key;
    ultrasonic_id_t sensor; /* range, range_fail: which rangefinder */
    bool floor_front;       /* floor: floor present under each sensor */
    bool floor_rear;
    toy_mode_t toy_mode;       /* flag: the toy-greetings variant */
    sound_class_t sound_class; /* sound_event */
    int score;                 /* sound_event: permille */
    bool t4;                   /* alarm: the CO rhythm, not the smoke one */
    int hz;                    /* alarm: 3100 or 520 */
} world_event_t;

static world_event_t *s_events;
static size_t s_event_count;
static size_t s_event_next;

typedef struct {
    uint32_t seed;
    uint64_t duration_ms;
    uint32_t period_ms;
    long max_requests; /* -1: firmware default */
    long max_tokens;
    bool head;  /* servos present: the executor aims the head (ADR-036 §1) */
    bool cliff; /* cliff reflex armed */
    /* false: the boot follows a panic, so it is no sign of a person and the
     * attended window starts closed (gemini_gate_init()). */
    bool attended_boot;
    /* "plant":"external": range and floor readings come from a plant_response
     * after each executor tick, not from world events (ADR-036 §3). */
    bool plant_external;
    /* The persona the request bodies speak in, by voice_persona_at() index. */
    size_t persona;
    sound_mode_t sound_events; /* the `sound-events` flag (ADR-045 §6) */
} twin_config_t;

static twin_config_t s_cfg = {
    .seed = 1,
    .duration_ms = 0,
    .period_ms = 15000,
    .max_requests = -1,
    .max_tokens = -1,
    .head = false,
    .cliff = false,
    .attended_boot = true,
    .plant_external = false,
    /* VOICE_PERSONA_DEFAULT in config.h, which the twin cannot include (it
     * pulls in credentials.h); a scenario's `persona` names another. */
    .persona = VOICE_PERSONA_FI_1950,
    .sound_events = SOUND_MODE_SHADOW,
};

/* ---- World state, as the robot's sensors and links would report it ---- */

static bool s_have_frame;
static scene_fingerprint_t s_frame_fp; /* .pose: the scripted frame.pose */
static char s_frame_scene[96];
/* The frame's JPEG in base64 (malloc'd), the image a planner request body
 * carries: a render, or a captured picture a `frame` event brought. NULL for a
 * scene that is only a name, whose requests are keyed by the descriptor instead (ADR-041 §7). */
static char *s_frame_jpeg_b64;
/** The dwell pose of the frame the planner last captured, as the letter the
 *  request descriptor carries: the scripted frame.pose, or with `head` set the
 *  pose sampled from the servos at the planner tick. */
static char s_capture_pose = 'C';

static bool s_wifi;
static bool s_key;

/* Range, range validity, robot_moving and reflex trips are not kept here: the
 * planner reads them from reactive_controller_get_telemetry(), as on the robot. */

#define MAX_BURSTS 64
typedef struct {
    uint64_t start_ms;
    uint64_t end_ms;
    int peak_db;
    bool speech; /* a `speech` event: voice-band partials, not white noise */
    uint32_t frames;
} burst_t;
static burst_t s_bursts[MAX_BURSTS];
static size_t s_burst_count;

/* ---- Sound events (ADR-045 step 1) ----
 *
 * The cores run on the listener's frames as ADR-045 says the firmware will run
 * them, but the firmware does not call them yet, so nothing here acts on the
 * robot: what the rules ask for is traced (`sound_state`), and the wheels, the
 * planner and the speech gates do not read it. */

static alarm_detect_t s_alarm;
static sound_window_t s_sound_window;
static sound_event_core_t s_sound;
/** When a wheel last had power: the reactive_controller_last_wheel_ms() of
 *  ADR-045 §4, which the firmware does not have yet. */
static uint32_t s_last_wheel_ms;
static bool s_sound_held, s_sound_quiet, s_sound_no_drive; /* as last traced */

/** Scripted sounds: what the classifier would score, and alarms to hear. */
#define MAX_SCRIPTED_SOUNDS 256
typedef struct {
    uint64_t start_ms;
    uint64_t end_ms;
    const world_event_t *ev;
} scripted_sound_t;
static scripted_sound_t s_scores[MAX_SCRIPTED_SOUNDS];
static size_t s_score_count;
static scripted_sound_t s_alarms[MAX_SCRIPTED_SOUNDS];
static size_t s_alarm_count;

static void add_scripted(scripted_sound_t *list, size_t *count, const world_event_t *ev)
{
    if (*count == MAX_SCRIPTED_SOUNDS) {
        die(2, "more than %d sound_event or alarm events", MAX_SCRIPTED_SOUNDS);
    }
    list[(*count)++] =
        (scripted_sound_t){.start_ms = ev->at_ms, .end_ms = ev->at_ms + ev->dur_ms, .ev = ev};
}

/* ---- Voice turn (voice_turn.c's task, around voice_turn_core) ---- */

/** voice_turn.c s_core: turns started and the busy flag the planner reads. */
static voice_turn_core_t s_vcore;
/** voice_turn.c s_vad_enabled: hands-free listening is on at boot (#617). */
static bool s_vad_enabled = true;

/** A request as voice_turn.c queues it (voice_turn_req_t, without `live`). */
typedef struct {
    uint32_t window_ms;
    bool vad;
} voice_req_t;

/** The depth-1 queue's one slot (voice_turn_start(): xQueueCreate(1, ...)). */
static bool s_vq_full;
static voice_req_t s_vq;

/** Where the voice-turn task is in run_turn(). Each phase with a due time is
 *  stepped by advance_to(); a hands-free recording is stepped by the
 *  microphone frames, as record_vad() reads them. */
typedef enum {
    VT_IDLE,    /* blocked in xQueueReceive() */
    VT_DEQUEUE, /* a request is waiting and the task is free: take it now */
    VT_CUE,     /* beep and settle (s_cue_active), until the recording starts */
    VT_RECORD,  /* record_clip() holds the microphone */
    VT_REPLY,   /* the post is out; the reply lands at due_ms */
} vt_phase_t;

static struct {
    vt_phase_t phase;
    uint64_t due_ms; /* VT_DEQUEUE, VT_CUE, VT_REPLY, and VT_RECORD for `listen` */
    voice_req_t req;
    uint64_t began_ms;
    uint64_t cue_start_ms; /* s_cue_active, set and cleared around the beep */
    uint64_t cue_end_ms;
    uint64_t rec_start_ms; /* mic_pdm_lock() .. mic_pdm_unlock() */
    uint64_t rec_end_ms;
    /* The clip, as run_turn() allocates and record_clip() fills it. */
    int16_t *pcm;
    size_t samples;
    size_t filled;
    size_t preroll_samples;
    size_t recorded;
    voice_endpoint_t ep;
    uint32_t ep_t0;
    int16_t floor_db;
    voice_endpoint_verdict_t end;
    uint32_t speech_frames;
    /* The reply, read when the request was posted, acted on at due_ms. */
    int status;
    char *body;
    bool tripped;       /* voice_turn_core_charge(): this request reached the ceiling */
    bool recorded_clip; /* record_clip() ran */
} s_vt;

/** The last start cue (voice_turn_cue_active() true between the two); kept
 *  after the turn so a frame stamped after the cue still sees it overlapped. */
static uint64_t s_cue_start_ms = UINT64_MAX;
static uint64_t s_cue_end_ms;

/* ---- The robot's own noise, as his microphone hears it ---- */

typedef enum {
    NOISE_CUE,     /* the piezo's beep (buzzer_beep()) */
    NOISE_SPEAKER, /* his voice or a sound clip */
    NOISE_SERVO,   /* a servo turning the head */
    NOISE_COUNT,
} noise_kind_t;

/** The latest intervals of each kind. A `listen` recording reads its frames when
 *  it ends, so what sounded up to its longest window ago must still be here:
 *  intervals that touch are kept as one. */
#define NOISE_LOG 32
static struct {
    uint64_t start_ms;
    uint64_t end_ms;
} s_noise[NOISE_COUNT][NOISE_LOG];
static size_t s_noise_count[NOISE_COUNT];

static void note_noise(noise_kind_t kind, uint64_t start_ms, uint64_t end_ms)
{
    if (s_noise_count[kind] > 0) {
        const size_t last = (s_noise_count[kind] - 1u) % NOISE_LOG;
        if (start_ms <= s_noise[kind][last].end_ms) {
            s_noise[kind][last].end_ms = end_ms;
            return;
        }
    }
    const size_t i = s_noise_count[kind]++ % NOISE_LOG;
    s_noise[kind][i].start_ms = start_ms;
    s_noise[kind][i].end_ms = end_ms;
}

static bool noise_overlaps(noise_kind_t kind, uint64_t start_ms, uint64_t end_ms)
{
    const size_t n = s_noise_count[kind] < NOISE_LOG ? s_noise_count[kind] : NOISE_LOG;
    for (size_t i = 0; i < n; i++) {
        if (start_ms < s_noise[kind][i].end_ms && end_ms > s_noise[kind][i].start_ms) {
            return true;
        }
    }
    return false;
}

/* ---- Ambient listener (ambient_listener.c's task, around ambient_listener_core) ---- */

/** ambient_listener.c reads AMBIENT_FRAME_SAMPLES per mic_pdm_read() at
 *  AMBIENT_SAMPLE_RATE_HZ: 1024 / 16000 Hz = 64 ms per frame, back to back
 *  (no delay in the loop; the DMA sets the pace). */
#define AUDIO_FRAME_MS ((AMBIENT_FRAME_SAMPLES * 1000u) / AMBIENT_SAMPLE_RATE_HZ)

static uint64_t s_next_audio_ms = AUDIO_FRAME_MS; /* end of the first frame */
static int16_t s_room_pcm[AMBIENT_FRAME_SAMPLES];
static ambient_fingerprint_t s_room_fp;
/** ambient_listener.c s_core: anchors, VAD cooldown, counters. */
static ambient_listener_core_t s_listener;
/** ambient_listener.c s_preroll, on the host heap's static storage. */
static voice_preroll_t s_preroll;
static int16_t s_preroll_buf[VOICE_PREROLL_SAMPLES];

/* ========================================================================== */
/* Input                                                                      */
/* ========================================================================== */

static char *read_line(void)
{
    static char *line;
    static size_t cap;
    for (;;) {
        const ssize_t n = getline(&line, &cap, stdin);
        if (n < 0) {
            return NULL;
        }
        size_t len = (size_t)n;
        while (len > 0 && (line[len - 1] == '\n' || line[len - 1] == '\r')) {
            line[--len] = '\0';
        }
        if (len > 0) {
            return line;
        }
    }
}

static const cJSON *field(const cJSON *obj, const char *name, bool required, const char *t)
{
    const cJSON *f = cJSON_GetObjectItemCaseSensitive(obj, name);
    if (!f && required) {
        die(2, "'%s' record is missing '%s'", t, name);
    }
    return f;
}

static long int_field(const cJSON *obj, const char *name, bool required, long dflt, const char *t)
{
    const cJSON *f = field(obj, name, required, t);
    if (!f) {
        return dflt;
    }
    if (!cJSON_IsNumber(f)) {
        die(2, "'%s'.%s must be a number", t, name);
    }
    return (long)f->valuedouble;
}

static bool bool_field(const cJSON *obj, const char *name, const char *t)
{
    const cJSON *f = field(obj, name, true, t);
    if (!cJSON_IsBool(f)) {
        die(2, "'%s'.%s must be true or false", t, name);
    }
    return cJSON_IsTrue(f);
}

/** An optional true/false; @p dflt when absent. */
static bool opt_bool_field(const cJSON *obj, const char *name, bool dflt, const char *t)
{
    return field(obj, name, false, t) ? bool_field(obj, name, t) : dflt;
}

static void str_field(const cJSON *obj, const char *name, char *out, size_t cap, const char *t)
{
    const cJSON *f = field(obj, name, true, t);
    if (!cJSON_IsString(f)) {
        die(2, "'%s'.%s must be a string", t, name);
    }
    if (strlen(f->valuestring) >= cap) {
        die(2, "'%s'.%s is longer than %zu bytes", t, name, cap - 1);
    }
    strcpy(out, f->valuestring);
}

/** The optional `sensor` of a range or range_fail event: front when absent. */
static ultrasonic_id_t sensor_field(const cJSON *obj, const char *t)
{
    if (!field(obj, "sensor", false, t)) {
        return ULTRASONIC_FRONT;
    }
    char name[8];
    str_field(obj, "sensor", name, sizeof(name), t);
    if (strcmp(name, "front") == 0) {
        return ULTRASONIC_FRONT;
    }
    if (strcmp(name, "rear") == 0) {
        return ULTRASONIC_REAR;
    }
    die(2, "'%s'.sensor must be front or rear (got '%s')", t, name);
    return ULTRASONIC_FRONT; /* not reached */
}

static void add_event(const world_event_t *ev)
{
    static size_t cap;
    if (s_event_count == cap) {
        cap = cap ? cap * 2 : 64;
        s_events = realloc(s_events, cap * sizeof(*s_events));
        if (!s_events) {
            die(5, "out of memory");
        }
    }
    s_events[s_event_count++] = *ev;
}

static int cmp_event(const void *a, const void *b)
{
    const world_event_t *x = a, *y = b;
    if (x->at_ms != y->at_ms) {
        return x->at_ms < y->at_ms ? -1 : 1;
    }
    return x->seq < y->seq ? -1 : (x->seq > y->seq);
}

/** Read config and world events up to {"t":"run"}. */
/** One base64 character's 6 bits, or -1 for anything else (RFC 4648 §4). */
static int b64_value(char c)
{
    if (c >= 'A' && c <= 'Z') {
        return c - 'A';
    }
    if (c >= 'a' && c <= 'z') {
        return c - 'a' + 26;
    }
    if (c >= '0' && c <= '9') {
        return c - '0' + 52;
    }
    if (c == '+') {
        return 62;
    }
    if (c == '/') {
        return 63;
    }
    return -1;
}

/**
 * Decode standard base64 (with padding) into exactly @p want bytes. Returns
 * false for any other length, a character outside the alphabet or padding
 * anywhere but the end.
 */
static bool b64_decode_exact(const char *in, uint8_t *out, size_t want)
{
    const size_t n = strlen(in);
    if (n % 4 != 0 || n / 4 * 3 < want || n / 4 * 3 > want + 2) {
        return false;
    }
    size_t o = 0;
    for (size_t i = 0; i < n; i += 4) {
        int v[4];
        int pad = 0;
        for (int k = 0; k < 4; k++) {
            const char c = in[i + (size_t)k];
            if (c == '=' && i + 4 == n && k >= 2) {
                v[k] = 0;
                pad++;
            } else if (pad > 0 || (v[k] = b64_value(c)) < 0) {
                return false;
            }
        }
        const uint32_t w = ((uint32_t)v[0] << 18) | ((uint32_t)v[1] << 12) | ((uint32_t)v[2] << 6) |
                           (uint32_t)v[3];
        const uint8_t bytes[3] = {(uint8_t)(w >> 16), (uint8_t)(w >> 8), (uint8_t)w};
        for (int k = 0; k < 3 - pad; k++) {
            if (o == want) {
                return false;
            }
            out[o++] = bytes[k];
        }
    }
    return o == want;
}

/** Standard base64 with padding only at the end, of at least one quantum. */
static bool b64_is_valid(const char *in)
{
    const size_t n = strlen(in);
    if (n == 0 || n % 4 != 0) {
        return false;
    }
    for (size_t i = 0; i < n; i++) {
        if (in[i] == '=') {
            if (i < n - 2 || (i == n - 2 && in[n - 1] != '=')) {
                return false;
            }
        } else if (b64_value(in[i]) < 0) {
            return false;
        }
    }
    return true;
}

/**
 * A frame's optional `luma` and `jpeg`: a picture the robot took (`snap`), the
 * thumbnail for the gates and the JPEG for the request body. Neither goes
 * without the other, or the gates and the model would see different pictures.
 */
static void read_picture(const cJSON *obj, const char *t, world_event_t *ev)
{
    const cJSON *luma = field(obj, "luma", false, t);
    const cJSON *jpeg = field(obj, "jpeg", false, t);
    if (!luma && !jpeg) {
        return;
    }
    if (!cJSON_IsString(luma) || !cJSON_IsString(jpeg)) {
        die(2, "frame.luma and frame.jpeg go together, both base64 strings");
    }
    ev->luma = malloc(TWIN_THUMB_W * TWIN_THUMB_H);
    ev->jpeg_b64 = strdup(jpeg->valuestring);
    if (!ev->luma || !ev->jpeg_b64) {
        die(5, "out of memory");
    }
    if (!b64_decode_exact(luma->valuestring, ev->luma, TWIN_THUMB_W * TWIN_THUMB_H)) {
        die(2, "frame.luma must be base64 of exactly %d bytes", TWIN_THUMB_W * TWIN_THUMB_H);
    }
    if (!b64_is_valid(ev->jpeg_b64) || strncmp(ev->jpeg_b64, "/9j/", 4) != 0) {
        die(2, "frame.jpeg must be base64 of a JPEG (starting FF D8 FF)");
    }
}

static void read_setup(void)
{
    bool have_config = false;
    char *line;
    while ((line = read_line()) != NULL) {
        cJSON *obj = cJSON_Parse(line);
        if (!obj || !cJSON_IsObject(obj)) {
            die(2, "stdin line is not a JSON object: %.200s", line);
        }
        char t[32];
        str_field(obj, "t", t, sizeof(t), "?");
        if (strcmp(t, "run") == 0) {
            cJSON_Delete(obj);
            if (!have_config) {
                die(2, "'run' before 'config'");
            }
            if (s_cfg.plant_external) {
                /* The plant produces these readings; a scripted one would be
                 * overwritten by the next plant_response. Checked here because
                 * nothing orders the config line before the events. */
                for (size_t i = 0; i < s_event_count; i++) {
                    const ev_kind_t k = s_events[i].kind;
                    if (k == EV_RANGE || k == EV_RANGE_FAIL || k == EV_FLOOR) {
                        const char *name = "floor";
                        if (k != EV_FLOOR) {
                            name = (k == EV_RANGE) ? "range" : "range_fail";
                        }
                        die(2,
                            "'%s' event at %llu ms with config.plant \"external\": the plant "
                            "supplies range and floor readings",
                            name, (unsigned long long)s_events[i].at_ms);
                    }
                    if (k == EV_FRAME) {
                        die(2,
                            "'frame' event at %llu ms with config.plant \"external\": the "
                            "plant renders each planner frame (ADR-041 §5)",
                            (unsigned long long)s_events[i].at_ms);
                    }
                }
            }
            qsort(s_events, s_event_count, sizeof(*s_events), cmp_event);
            return;
        }
        if (strcmp(t, "config") == 0) {
            s_cfg.seed = (uint32_t)int_field(obj, "seed", true, 0, t);
            const long duration = int_field(obj, "duration_ms", true, 0, t);
            if (duration < 0) {
                die(2, "duration_ms must be >= 0");
            }
            s_cfg.duration_ms = (uint64_t)duration;
            s_cfg.period_ms = (uint32_t)int_field(obj, "planner_period_ms", false, 15000, t);
            s_cfg.max_requests = int_field(obj, "plan_budget_max_requests", false, -1, t);
            s_cfg.max_tokens = int_field(obj, "plan_budget_max_tokens", false, -1, t);
            if (s_cfg.period_ms == 0) {
                die(2, "planner_period_ms must be > 0");
            }
            s_cfg.head = opt_bool_field(obj, "head", false, t);
            s_cfg.cliff = opt_bool_field(obj, "cliff", false, t);
            s_cfg.attended_boot = opt_bool_field(obj, "attended_boot", true, t);
            s_cfg.plant_external = false;
            if (field(obj, "plant", false, t)) {
                char plant[16];
                str_field(obj, "plant", plant, sizeof(plant), t);
                if (strcmp(plant, "external") != 0) {
                    die(2, "config.plant must be \"external\" when present (got '%s')", plant);
                }
                s_cfg.plant_external = true;
            }
            if (field(obj, "persona", false, t)) {
                char slug[24];
                str_field(obj, "persona", slug, sizeof(slug), t);
                size_t i = 0;
                while (voice_persona_at(i) && strcmp(voice_persona_at(i)->slug, slug) != 0) {
                    i++;
                }
                if (!voice_persona_at(i)) {
                    die(2, "config.persona '%s' is not a persona in voice_persona_table.c", slug);
                }
                s_cfg.persona = i;
            }
            if (field(obj, "sound_events", false, t)) {
                char mode[8];
                str_field(obj, "sound_events", mode, sizeof(mode), t);
                if (strcmp(mode, "off") == 0) {
                    s_cfg.sound_events = SOUND_MODE_OFF;
                } else if (strcmp(mode, "shadow") == 0) {
                    s_cfg.sound_events = SOUND_MODE_SHADOW;
                } else if (strcmp(mode, "on") == 0) {
                    s_cfg.sound_events = SOUND_MODE_ON;
                } else {
                    die(2, "config.sound_events must be off, shadow or on (got '%s')", mode);
                }
            }
            have_config = true;
            cJSON_Delete(obj);
            continue;
        }

        world_event_t ev = {0};
        ev.seq = (uint32_t)s_event_count;
        const long at_ms = int_field(obj, "at_ms", true, 0, t);
        if (at_ms < 0) {
            die(2, "'%s'.at_ms must be >= 0", t);
        }
        ev.at_ms = (uint64_t)at_ms;
        if (strcmp(t, "frame") == 0) {
            ev.kind = EV_FRAME;
            str_field(obj, "scene", ev.scene, sizeof(ev.scene), t);
            char pose[4] = "C";
            if (field(obj, "pose", false, t)) {
                str_field(obj, "pose", pose, sizeof(pose), t);
            }
            if (strlen(pose) != 1 || !strchr("CLRF", pose[0])) {
                die(2, "frame.pose must be one of C, L, R, F (got '%s')", pose);
            }
            ev.pose = pose[0];
            read_picture(obj, t, &ev);
        } else if (strcmp(t, "range") == 0) {
            ev.kind = EV_RANGE;
            ev.cm = (int)int_field(obj, "cm", true, 0, t);
            /* The bounds ultrasonic_core_decode() accepts (ultrasonic_core.h). */
            if (ev.cm < (int)ULTRASONIC_MIN_RANGE_CM || ev.cm > (int)ULTRASONIC_MAX_RANGE_CM) {
                die(2, "range.cm must be in %u..%u (got %d)", ULTRASONIC_MIN_RANGE_CM,
                    ULTRASONIC_MAX_RANGE_CM, ev.cm);
            }
            ev.sensor = sensor_field(obj, t);
        } else if (strcmp(t, "range_fail") == 0) {
            ev.kind = EV_RANGE_FAIL;
            ev.sensor = sensor_field(obj, t);
        } else if (strcmp(t, "floor") == 0) {
            ev.kind = EV_FLOOR;
            ev.floor_front = bool_field(obj, "front", t);
            ev.floor_rear = bool_field(obj, "rear", t);
        } else if (strcmp(t, "sound") == 0) {
            ev.kind = EV_SOUND;
            ev.peak_db = (int)int_field(obj, "peak_db", true, 0, t);
            const long dur = int_field(obj, "dur_ms", true, 0, t);
            ev.dur_ms = (uint64_t)(dur < 0 ? 0 : dur);
        } else if (strcmp(t, "speech") == 0) {
            ev.kind = EV_SPEECH;
            ev.peak_db = (int)int_field(obj, "peak_db", true, 0, t);
            const long dur = int_field(obj, "dur_ms", true, 0, t);
            ev.dur_ms = (uint64_t)(dur < 0 ? 0 : dur);
        } else if (strcmp(t, "sound_event") == 0) {
            ev.kind = EV_SOUND_EVENT;
            char cls[16];
            str_field(obj, "class", cls, sizeof(cls), t);
            int c = 0;
            while (c < SOUND_SCORES && strcmp(sound_class_name((sound_class_t)c), cls) != 0) {
                c++;
            }
            if (c == SOUND_SCORES) {
                die(2, "sound_event.class '%s' is not a class in sound_event_core.h", cls);
            }
            ev.sound_class = (sound_class_t)c;
            ev.score = (int)int_field(obj, "score", true, 0, t);
            if (ev.score < 0 || ev.score > 1000) {
                die(2, "sound_event.score must be in 0..1000 (got %d)", ev.score);
            }
            const long dur = int_field(obj, "dur_ms", true, 0, t);
            ev.dur_ms = (uint64_t)(dur < 0 ? 0 : dur);
        } else if (strcmp(t, "alarm") == 0) {
            ev.kind = EV_ALARM;
            char pattern[4];
            str_field(obj, "pattern", pattern, sizeof(pattern), t);
            if (strcmp(pattern, "t3") != 0 && strcmp(pattern, "t4") != 0) {
                die(2, "alarm.pattern must be t3 or t4 (got '%s')", pattern);
            }
            ev.t4 = strcmp(pattern, "t4") == 0;
            ev.hz = (int)int_field(obj, "band", true, 0, t);
            if (ev.hz != 3100 && ev.hz != 520) {
                die(2, "alarm.band must be 3100 or 520 (got %d)", ev.hz);
            }
            ev.peak_db = (int)int_field(obj, "peak_db", true, 0, t);
            const long dur = int_field(obj, "dur_ms", true, 0, t);
            ev.dur_ms = (uint64_t)(dur < 0 ? 0 : dur);
        } else if (strcmp(t, "voice_turn") == 0) {
            ev.kind = EV_VOICE_TURN;
            if (field(obj, "dur_ms", false, t) || field(obj, "reply", false, t)) {
                die(2, "voice_turn no longer takes dur_ms or reply: the turn runs through "
                       "voice_turn_core, its length is the cue, the recording and the model's "
                       "latency, and its reply is a model_response to a voice_turn request");
            }
            const long window = int_field(obj, "record_ms", false, AUDIO_CLIP_WINDOW_MS_DEFAULT, t);
            if (window < 0 || window > (long)UINT32_MAX) {
                die(2, "voice_turn.record_ms must be >= 0");
            }
            ev.window_ms = (uint32_t)window;
        } else if (strcmp(t, "console") == 0) {
            ev.kind = EV_CONSOLE;
            if (field(obj, "line", false, t)) {
                str_field(obj, "line", ev.line, sizeof(ev.line), t);
            }
        } else if (strcmp(t, "flag") == 0) {
            /* Only toy-greetings is modelled (flags/robocar.flagd.json). */
            ev.kind = EV_FLAG;
            char key[32];
            char value[16];
            str_field(obj, "key", key, sizeof(key), t);
            str_field(obj, "value", value, sizeof(value), t);
            if (strcmp(key, "toy-greetings") != 0) {
                die(2, "flag '%s' is not modelled (toy-greetings only)", key);
            }
            if (!toy_mode_from_name(value, &ev.toy_mode)) {
                die(2, "flag toy-greetings: '%s' is not off|greet|banter", value);
            }
        } else if (strcmp(t, "link") == 0) {
            ev.kind = EV_LINK;
            ev.wifi = bool_field(obj, "wifi", t);
            ev.key = bool_field(obj, "key", t);
        } else if (strcmp(t, "reflex") == 0) {
            die(2, "'reflex' events were removed (ADR-036): the reflex is the executor's "
                   "reaction to a range reading, so script the obstacle with 'range'");
        } else {
            die(2, "unknown record type '%s'", t);
        }
        add_event(&ev);
        cJSON_Delete(obj);
    }
    die(2, "stdin closed before 'run'");
}

/* ========================================================================== */
/* World simulation                                                           */
/* ========================================================================== */

static uint8_t pose_from_letter(char c)
{
    switch (c) {
        case 'L':
            return SCENE_POSE_LEFT;
        case 'R':
            return SCENE_POSE_RIGHT;
        case 'F':
            return SCENE_POSE_FLOOR;
        default:
            return SCENE_POSE_CENTRE;
    }
}

/* The voice-turn task and its requests, below the model port they post through. */
static esp_err_t voice_request(uint32_t window_ms, bool vad);
static void voice_step(void);
static void voice_record_frame(const int16_t *pcm, size_t n);

/**
 * The microphone's PCM for the 64 ms frame ending at @p frame_end_ms: room tone,
 * or the scripted sound or speech it overlaps (the last one listed wins), with
 * the robot's own noise on top: the start cue, the speaker and the servos. A
 * frame that overlaps any of them at all carries it whole. Returns the room tone's
 * precomputed fingerprint in @p fp for a room frame, NULL otherwise, as
 * ambient_listener_core_hear() takes it.
 */
static const int16_t *frame_pcm(uint64_t frame_end_ms, int16_t *buf,
                                const ambient_fingerprint_t **fp)
{
    const uint64_t frame_start = frame_end_ms - AUDIO_FRAME_MS;
    burst_t *burst = NULL;
    for (size_t i = 0; i < s_burst_count; i++) {
        if (frame_start < s_bursts[i].end_ms && frame_end_ms > s_bursts[i].start_ms) {
            burst = &s_bursts[i];
        }
    }
    const bool cue = noise_overlaps(NOISE_CUE, frame_start, frame_end_ms);
    const bool speaker = noise_overlaps(NOISE_SPEAKER, frame_start, frame_end_ms);
    const bool servo = noise_overlaps(NOISE_SERVO, frame_start, frame_end_ms);
    const bool own_noise = cue || speaker || servo;
    const scripted_sound_t *alarm = NULL;
    for (size_t i = 0; i < s_alarm_count; i++) {
        if (frame_start < s_alarms[i].end_ms && frame_end_ms > s_alarms[i].start_ms) {
            alarm = &s_alarms[i];
        }
    }
    if (burst == NULL && !own_noise && alarm == NULL) {
        /* The room tone is the same PCM every frame, so its fingerprint is
         * computed once (main) rather than 15 times a second. */
        *fp = &s_room_fp;
        return s_room_pcm;
    }
    const size_t n = AMBIENT_FRAME_SAMPLES;
    if (burst == NULL) {
        memcpy(buf, s_room_pcm, n * sizeof(buf[0]));
    } else if (burst->speech) {
        twin_pcm_speech(s_cfg.seed, burst->frames++, burst->peak_db, buf, n);
    } else {
        twin_pcm_burst(s_cfg.seed, burst->frames++, burst->peak_db, buf, n);
    }
    if (alarm != NULL) {
        const int64_t per_ms = AMBIENT_SAMPLE_RATE_HZ / 1000;
        twin_pcm_add_alarm(alarm->ev->hz, alarm->ev->t4, alarm->ev->hz == 520,
                           ((int64_t)frame_start - (int64_t)alarm->start_ms) * per_ms,
                           (int64_t)(alarm->end_ms - alarm->start_ms) * per_ms, alarm->ev->peak_db,
                           buf, n);
    }
    const uint32_t frame_index = (uint32_t)(frame_end_ms / AUDIO_FRAME_MS);
    if (cue) {
        twin_pcm_add_tone(BUZZER_BEEP_HZ, frame_start * AMBIENT_SAMPLE_RATE_HZ / 1000u,
                          TWIN_CUE_PEAK_DB, buf, n);
    }
    if (speaker) {
        twin_pcm_add_voice(s_cfg.seed, frame_index, TWIN_SPEAKER_PEAK_DB, buf, n);
    }
    if (servo) {
        twin_pcm_add_noise(s_cfg.seed, frame_index, TWIN_SERVO_PEAK_DB, buf, n);
    }
    *fp = NULL;
    return buf;
}

/** Name of a voice_turn_core_enqueue() verdict, for the voice_request record. */
static const char *enqueue_name(voice_turn_enqueue_t v)
{
    switch (v) {
        case VOICE_TURN_ENQ_OK:
            return "ok";
        case VOICE_TURN_ENQ_BAD_WINDOW:
            return "bad_window";
        case VOICE_TURN_ENQ_MIC_NOT_READY:
            return "mic_not_ready";
        case VOICE_TURN_ENQ_SPEAKING:
            return "speaking";
        case VOICE_TURN_ENQ_NO_LINK:
            return "no_link";
        case VOICE_TURN_ENQ_GATED:
            return "gated";
        case VOICE_TURN_ENQ_RATIONED:
            return "rationed";
        case VOICE_TURN_ENQ_CEILING:
            return "ceiling";
        default:
            return "unknown";
    }
}

/** main.c handle_gemini_cmd(): the two lines that set the attended window. */
static void gemini_line(const char *line)
{
    char op[8] = {0};
    char arg[128] = {0};
    char extra[2] = {0};
    if (sscanf(line, "gemini %7s %127s %1s", op, arg, extra) != 2) {
        return;
    }
    if (strcmp(op, "gate") == 0) {
        gemini_gate_mode_t mode;
        if (gemini_gate_mode_parse(arg, &mode)) {
            (void)gemini_gate_set_mode(mode);
        }
    } else if (strcmp(op, "window") == 0) {
        char *end = NULL;
        const unsigned long minutes = strtoul(arg, &end, 10);
        if (*end == '\0' && minutes > 0 && minutes <= GEMINI_GATE_WINDOW_MS_MAX / 60000u) {
            (void)gemini_gate_set_window_ms((uint32_t)minutes * 60000u);
        }
    }
}

/**
 * A console line, as main.c's command_task() and execute_console_line() handle
 * it: the line is a sign of a person, so it wakes the planner and reopens the
 * attended window before anything acts on it. console_cmd_lookup() (console_cmd_core.c) says which
 * handler the line reaches; of those, the twin acts on the voice-turn and spend lines, parsed as
 * console_voice.c and console_planner.c parse them, calling the same functions. `gemini gate` and
 * `gemini window` are serial-only and matched before that table (main.c handle_gemini_cmd()).
 */
static void console_line(const char *line)
{
    plan_activity_wake();
    gemini_gate_note_presence();
    if (strncmp(line, "gemini ", 7) == 0) {
        gemini_line(line);
        return;
    }
    switch (console_cmd_lookup(line)) {
        case CONSOLE_CMD_LISTEN: {
            /* console_voice.c handle_listen_cmd() */
            if (strcmp(line, "listen clear") == 0) {
                voice_history_reset(); /* voice_turn_reset_history() */
                break;
            }
            unsigned secs = 0;
            uint32_t window_ms = AUDIO_CLIP_WINDOW_MS_DEFAULT;
            if (sscanf(line, "listen %u", &secs) == 1) {
                if (secs < AUDIO_CLIP_WINDOW_S_MIN || secs > AUDIO_CLIP_WINDOW_S_MAX) {
                    break; /* usage */
                }
                window_ms = (uint32_t)secs * 1000U;
            }
            (void)voice_request(window_ms, false); /* voice_turn_request() */
            break;
        }
        case CONSOLE_CMD_VOICE: {
            /* console_voice.c handle_voice_cmd(): `vad`, `ration`, `turns`, `resume` */
            unsigned a = 0;
            unsigned b = 0;
            char state[8] = {0};
            if (strcmp(line, "voice resume") == 0) {
                voice_budget_resume();
            } else if (sscanf(line, "voice turns %u", &a) == 1) {
                voice_budget_configure_ceiling((uint32_t)a);
            } else if (sscanf(line, "voice ration %u %u", &a, &b) == 2 && a <= UINT8_MAX &&
                       b <= UINT32_MAX / 1000U) {
                voice_budget_configure_ration((uint8_t)a, b * 1000U);
            } else if (sscanf(line, "voice vad %7s", state) == 1 &&
                       (strcmp(state, "on") == 0 || strcmp(state, "off") == 0)) {
                s_vad_enabled = strcmp(state, "on") == 0; /* voice_turn_set_vad() */
            }
            break;
        }
        case CONSOLE_CMD_PLAN:
            /* console_planner.c handle_plan_cmd(): `plan resume` */
            if (strcmp(line, "plan resume") == 0) {
                plan_budget_resume();
                note_gate_resume();
                plan_activity_wake();
            }
            break;
        default:
            break;
    }
}

/* Toy greetings (issue #1380): the flag latch feature_flags.c keeps, and the
 * planner task's offer, call and cooldown ring (planner_task.c). */
static feature_flag_int_latch_t s_toy_latch;
static toy_offer_t s_toy_offer;
static toy_call_t s_toy_call;
static toy_recall_t s_toy_recall;

static void apply_event(const world_event_t *ev)
{
    switch (ev->kind) {
        case EV_FRAME: {
            uint8_t luma[TWIN_THUMB_W * TWIN_THUMB_H];
            if (ev->luma) {
                memcpy(luma, ev->luma, sizeof(luma));
            } else {
                twin_scene_luma(ev->scene, luma);
            }
            free(s_frame_jpeg_b64);
            s_frame_jpeg_b64 = ev->jpeg_b64 ? strdup(ev->jpeg_b64) : NULL;
            if (ev->jpeg_b64 && !s_frame_jpeg_b64) {
                die(5, "out of memory");
            }
            scene_fingerprint_from_luma(luma, TWIN_THUMB_W, TWIN_THUMB_H, &s_frame_fp);
            /* With `head` set the pose comes from the servos at the planner
             * tick (planner_tick() step 1b) and this one is not used. */
            s_frame_fp.pose = pose_from_letter(ev->pose);
            snprintf(s_frame_scene, sizeof(s_frame_scene), "%s", ev->scene);
            s_have_frame = true;
            break;
        }
        case EV_RANGE:
            twin_exec_set_range(ev->sensor, ev->cm);
            break;
        case EV_RANGE_FAIL:
            twin_exec_set_range(ev->sensor, TWIN_RANGE_FAILED);
            break;
        case EV_FLOOR:
            twin_exec_set_floor(true, ev->floor_front, ev->floor_rear);
            break;
        case EV_SOUND:
        case EV_SPEECH:
            if (s_burst_count == MAX_BURSTS) {
                die(2, "more than %d sound and speech events", MAX_BURSTS);
            }
            s_bursts[s_burst_count++] = (burst_t){
                .start_ms = ev->at_ms,
                .end_ms = ev->at_ms + ev->dur_ms,
                .peak_db = ev->peak_db,
                .speech = ev->kind == EV_SPEECH,
                .frames = 0,
            };
            break;
        case EV_SOUND_EVENT:
            add_scripted(s_scores, &s_score_count, ev);
            break;
        case EV_ALARM:
            add_scripted(s_alarms, &s_alarm_count, ev);
            break;
        case EV_VOICE_TURN:
            /* A push-to-talk request for this window: what `listen` calls. */
            (void)voice_request(ev->window_ms, false);
            break;
        case EV_CONSOLE:
            console_line(ev->line);
            break;
        case EV_LINK:
            s_wifi = ev->wifi;
            s_key = ev->key;
            break;
        case EV_FLAG:
            /* feature_flags.c apply_toy_greetings(): the same latch, so a
             * repeated value is not re-applied. */
            if (feature_flag_int_latch_update(&s_toy_latch, (int)ev->toy_mode)) {
                toy_greet_set_mode(ev->toy_mode, TOY_SOURCE_REMOTE);
            }
            break;
    }
}

/** ambient_listener.c request_vad(): voice_turn_request_vad(). */
static esp_err_t request_vad(void *ctx)
{
    (void)ctx;
    return voice_request(VOICE_TURN_VAD_MAX_MS, true);
}

static const char *vad_verdict_name(ambient_listener_vad_verdict_t v)
{
    switch (v) {
        case AMBIENT_LISTENER_VAD_TRIGGERED:
            return "triggered";
        case AMBIENT_LISTENER_VAD_RATIONED:
            return "rationed";
        case AMBIENT_LISTENER_VAD_FAILED:
            return "failed";
        case AMBIENT_LISTENER_VAD_GATE_CLOSED:
            return "gate_closed";
        case AMBIENT_LISTENER_VAD_COOLDOWN:
            return "cooldown";
        case AMBIENT_LISTENER_VAD_IDLE:
        default:
            return "idle";
    }
}

/** SOUND_ACT_* as a name for the trace: "wake", "hold+quiet", "none". */
static const char *acts_name(uint32_t acts)
{
    static const struct {
        uint32_t bit;
        const char *name;
    } k_acts[] = {{SOUND_ACT_HOLD_WHEELS, "hold"},
                  {SOUND_ACT_QUIET, "quiet"},
                  {SOUND_ACT_NO_DRIVE, "no_drive"},
                  {SOUND_ACT_WAKE, "wake"}};
    static char buf[40];
    buf[0] = '\0';
    for (size_t i = 0; i < sizeof(k_acts) / sizeof(k_acts[0]); i++) {
        if ((acts & k_acts[i].bit) != 0) {
            if (buf[0] != '\0') {
                strcat(buf, "+");
            }
            strcat(buf, k_acts[i].name);
        }
    }
    return buf[0] != '\0' ? buf : "none";
}

/** Trace what the rules ask for, when it changes. */
static void sound_state_step(void)
{
    const uint32_t now = (uint32_t)s_now_ms;
    sound_event_core_tick(&s_sound, now);
    const bool held = sound_event_core_wheels_held(&s_sound, now);
    const bool quiet = sound_event_core_speech_withheld(&s_sound, now);
    const bool no_drive = sound_event_core_drive_withheld(&s_sound, now);
    if (held == s_sound_held && quiet == s_sound_quiet && no_drive == s_sound_no_drive) {
        return;
    }
    s_sound_held = held;
    s_sound_quiet = quiet;
    s_sound_no_drive = no_drive;
    emit("{\"t\":\"sound_state\",\"at_ms\":%llu,\"wheels_held\":%s,\"speech_withheld\":%s,"
         "\"drive_withheld\":%s}",
         (unsigned long long)s_now_ms, held ? "true" : "false", quiet ? "true" : "false",
         no_drive ? "true" : "false");
}

/**
 * The alarm detector and the classifier's window on one frame the listener
 * read. There is no model here: a window scores what the `sound_event`s
 * that overlap it say, and only such windows are traced. A frame the
 * listener did not read never gets here; the stamps show the gap.
 */
static void sound_frame(ambient_listener_verdict_t verdict, const int16_t *pcm)
{
    const uint32_t t = (uint32_t)s_now_ms;
    const sound_frame_fit_t fit = sound_frame_fit(verdict, t, s_last_wheel_ms);

    const alarm_edge_t edge = fit.alarm ? alarm_detect_note(&s_alarm, pcm, AMBIENT_FRAME_SAMPLES, t)
                                        : alarm_detect_gap(&s_alarm, t);
    sound_event_core_alarm(&s_sound, edge, t);
    if (edge == ALARM_EDGE_STARTED || edge == ALARM_EDGE_ENDED) {
        emit("{\"t\":\"alarm\",\"at_ms\":%llu,\"edge\":\"%s\",\"pattern\":\"%s\",\"band\":\"%s\"}",
             (unsigned long long)s_now_ms, edge == ALARM_EDGE_STARTED ? "started" : "ended",
             alarm_pattern_name(s_alarm.pattern), alarm_band_name(s_alarm.band));
    }

    const sound_window_verdict_t window = sound_window_note(&s_sound_window, fit.model, t);
    if (window != SOUND_WINDOW_OPEN) {
        const uint64_t length = SOUND_WINDOW_FRAMES * AUDIO_FRAME_MS;
        const uint64_t start = s_now_ms > length ? s_now_ms - length : 0;
        uint16_t scores[SOUND_SCORES] = {0};
        bool scripted = false;
        for (size_t i = 0; i < s_score_count; i++) {
            if (start < s_scores[i].end_ms && s_now_ms > s_scores[i].start_ms) {
                scores[s_scores[i].ev->sound_class] = (uint16_t)s_scores[i].ev->score;
                scripted = true;
            }
        }
        if (scripted) {
            emit("{\"t\":\"sound_window\",\"at_ms\":%llu,\"verdict\":\"%s\"}",
                 (unsigned long long)s_now_ms,
                 window == SOUND_WINDOW_LISTENING ? "listening" : "blind");
        }
        sound_event_t events[SOUND_EVENT_CLASSES];
        const size_t n = sound_event_core_window(&s_sound, window, scores, t, events);
        for (size_t i = 0; i < n; i++) {
            emit("{\"t\":\"sound_event\",\"at_ms\":%llu,\"class\":\"%s\",\"score\":%u,"
                 "\"acts\":\"%s\"}",
                 (unsigned long long)s_now_ms, sound_class_name(events[i].cls),
                 (unsigned)events[i].score, acts_name(events[i].acts));
        }
    }
    sound_state_step();
}

/**
 * One microphone frame, called at the frame's END: the listener stamps it
 * with now_ms() after mic_pdm_read() returns (ambient_listener.c), so the frame
 * holds the 64 ms before its stamp. A sound that starts exactly at a tick is
 * therefore first noted one frame later, never by that same tick.
 *
 * While record_clip() holds the microphone (mic_pdm_lock() in voice_turn.c)
 * the listener misses the frame; a hands-free recording reads it instead, as
 * record_vad() continues the DMA stream. Otherwise it is
 * ambient_listener_task()'s loop body: screen under the lock (with the pre-roll
 * offer), then hear and the VAD decision, through ambient_listener_core. The
 * start cue is sampled on both sides of the read in the firmware, so a frame
 * overlapping the cue sees it; playback and the last servo move are sampled
 * once, after it.
 */
static void audio_frame(void)
{
    const uint64_t frame_start = s_now_ms - AUDIO_FRAME_MS;
    int16_t buf[AMBIENT_FRAME_SAMPLES];
    const ambient_fingerprint_t *fp = NULL;

    if (s_vt.phase == VT_RECORD && frame_start >= s_vt.rec_start_ms) {
        if (s_vt.req.vad) {
            voice_record_frame(frame_pcm(s_now_ms, buf, &fp), AMBIENT_FRAME_SAMPLES);
        }
        return; /* the listener is blocked on mic_pdm_lock() */
    }
    if (s_vt.phase != VT_RECORD && frame_start < s_vt.rec_end_ms && s_now_ms > s_vt.rec_start_ms) {
        /* A `listen` recording ended inside this frame: the listener resumes
         * with the first frame that starts once the lock is released. */
        return;
    }

    const int16_t *pcm = frame_pcm(s_now_ms, buf, &fp);
    const uint32_t t = (uint32_t)s_now_ms;
    const ambient_listener_frame_in_t in = {
        .now_ms = t,
        .read_ok = true,
        .playback_active = twin_playback_active(s_now_ms),
        .cue_active = frame_start < s_cue_end_ms && s_now_ms > s_cue_start_ms,
        .servo_last_move_ms = servo_last_move_ms(),
    };
    const ambient_listener_verdict_t verdict =
        ambient_listener_core_screen(&s_listener, &in, pcm, AMBIENT_FRAME_SAMPLES, &s_preroll);
    sound_frame(verdict, pcm);
    if (verdict != AMBIENT_LISTENER_TO_GATE) {
        return;
    }
    const ambient_listener_heard_t heard =
        ambient_listener_core_hear(&s_listener, pcm, AMBIENT_FRAME_SAMPLES, fp, t);

    /* ambient_listener.c: each input is sampled only when the frame is speech. */
    const ambient_listener_vad_in_t vin = {
        .now_ms = t,
        .speech = heard.speech,
        .vad_enabled = heard.speech && s_vad_enabled,
        .voice_busy = heard.speech && s_vcore.busy,
        .playback_active = heard.speech && twin_playback_active(s_now_ms),
        .in_conversation = heard.speech && voice_history_in_conversation(t),
        .gate_open = heard.speech && gemini_gate_is_open(),
    };
    const ambient_listener_vad_t vad =
        ambient_listener_core_vad(&s_listener, &vin, request_vad, NULL);
    if (vad.verdict != AMBIENT_LISTENER_VAD_IDLE && vad.verdict != AMBIENT_LISTENER_VAD_COOLDOWN) {
        emit("{\"t\":\"vad\",\"at_ms\":%llu,\"verdict\":\"%s\",\"run_ms\":%u,\"share_pct\":%u,"
             "\"above_floor_db\":%d}",
             (unsigned long long)s_now_ms, vad_verdict_name(vad.verdict), (unsigned)vad.run_ms,
             (unsigned)vad.share_pct, (int)(heard.level_db - heard.floor_db));
    }
}

/**
 * One range of a plant_response: a whole number of centimetres inside the
 * bounds ultrasonic_core_decode() accepts, or a failed read. null, a number
 * outside the bounds and a number with a fraction are all failed reads
 * (ADR-036 §1 "Rangefinders").
 */
static int plant_range(const cJSON *ranges, const char *sensor)
{
    const cJSON *f = field(ranges, sensor, true, "plant_response.range_cm");
    if (cJSON_IsNull(f)) {
        return TWIN_RANGE_FAILED;
    }
    if (!cJSON_IsNumber(f)) {
        die(2, "plant_response.range_cm.%s must be a number or null", sensor);
    }
    const double cm = f->valuedouble;
    const bool in_range =
        cm >= (double)ULTRASONIC_MIN_RANGE_CM && cm <= (double)ULTRASONIC_MAX_RANGE_CM;
    if (!in_range || cm != (double)(int)cm) {
        return TWIN_RANGE_FAILED;
    }
    return (int)cm;
}

/**
 * Send the plant_request for the executor tick @p id, just run at the current
 * virtual time, and block on stdin for its plant_response, as await_response()
 * does for a model request (ADR-036 §3 "Twin protocol"). The response is the
 * world one tick later: it sets what each rangefinder's next trigger ranges
 * and what the next tick's floor sample reads.
 */
static void plant_exchange(uint64_t id, const twin_exec_report_t *r)
{
    emit("{\"t\":\"plant_request\",\"id\":%llu,\"at_ms\":%llu,\"dt_ms\":%u,"
         "\"left\":{\"drive\":\"%s\",\"duty\":%u},\"right\":{\"drive\":\"%s\",\"duty\":%u}}",
         (unsigned long long)id, (unsigned long long)s_now_ms, (unsigned)REACTIVE_LOOP_PERIOD_MS,
         r->left.drive, (unsigned)r->left.duty, r->right.drive, (unsigned)r->right.duty);

    char *line = read_line();
    if (!line) {
        die(3, "stdin closed while waiting for plant_response %llu", (unsigned long long)id);
    }
    cJSON *obj = cJSON_Parse(line);
    if (!obj || !cJSON_IsObject(obj)) {
        die(2, "plant_response line is not a JSON object: %.200s", line);
    }
    char t[32];
    str_field(obj, "t", t, sizeof(t), "?");
    if (strcmp(t, "plant_response") != 0) {
        die(2, "expected plant_response for request %llu, got '%s'", (unsigned long long)id, t);
    }
    const long got_id = int_field(obj, "id", true, 0, t);
    if (got_id < 0 || (uint64_t)got_id != id) {
        die(2, "plant_response id %ld does not answer request %llu", got_id,
            (unsigned long long)id);
    }
    const cJSON *ranges = field(obj, "range_cm", true, t);
    const cJSON *floors = field(obj, "floor", true, t);
    if (!cJSON_IsObject(ranges) || !cJSON_IsObject(floors)) {
        die(2, "plant_response.range_cm and .floor must be objects");
    }
    twin_exec_set_range(ULTRASONIC_FRONT, plant_range(ranges, "front"));
    twin_exec_set_range(ULTRASONIC_REAR, plant_range(ranges, "rear"));
    twin_exec_set_floor(true, bool_field(floors, "front", "plant_response.floor"),
                        bool_field(floors, "rear", "plant_response.floor"));
    cJSON_Delete(obj);
}

static uint32_t s_render_id;

/**
 * Ask the plant for the head camera's frame at the current virtual time and
 * block on stdin for it (ADR-041 §2). The plant renders the state of its last
 * plant_response, the world at the first executor boundary at or after now.
 * @p pan_deg and @p tilt_deg are the servo position planner_tick() sampled for
 * the fingerprint's pose, so the picture and the pose agree.
 */
static void render_exchange(int pan_deg, int tilt_deg, uint8_t luma[TWIN_THUMB_W * TWIN_THUMB_H])
{
    const uint32_t id = s_render_id++;
    emit("{\"t\":\"render_request\",\"id\":%u,\"at_ms\":%llu,\"pan_deg\":%d,\"tilt_deg\":%d}",
         (unsigned)id, (unsigned long long)s_now_ms, pan_deg, tilt_deg);

    char *line = read_line();
    if (!line) {
        die(3, "stdin closed while waiting for render_response %u", (unsigned)id);
    }
    cJSON *obj = cJSON_Parse(line);
    if (!obj || !cJSON_IsObject(obj)) {
        die(2, "render_response line is not a JSON object: %.200s", line);
    }
    char t[32];
    str_field(obj, "t", t, sizeof(t), "?");
    if (strcmp(t, "render_response") != 0) {
        die(2, "expected render_response for request %u, got '%s'", (unsigned)id, t);
    }
    const long got_id = int_field(obj, "id", true, 0, t);
    if (got_id < 0 || (uint32_t)got_id != id) {
        die(2, "render_response id %ld does not answer request %u", got_id, (unsigned)id);
    }
    const cJSON *f = field(obj, "luma", true, t);
    /* A frame that does not decode would read to the gates as a scene. */
    if (!cJSON_IsString(f) ||
        !b64_decode_exact(f->valuestring, luma, TWIN_THUMB_W * TWIN_THUMB_H)) {
        die(2, "render_response.luma must be base64 of exactly %d bytes",
            TWIN_THUMB_W * TWIN_THUMB_H);
    }
    /* The planner frame, optional: without it the request is keyed by the
     * descriptor, as for a scripted frame. */
    free(s_frame_jpeg_b64);
    s_frame_jpeg_b64 = NULL;
    const cJSON *jpeg = field(obj, "jpeg", false, t);
    if (jpeg) {
        if (!cJSON_IsString(jpeg) || !b64_is_valid(jpeg->valuestring) ||
            strncmp(jpeg->valuestring, "/9j/", 4) != 0) {
            die(2, "render_response.jpeg must be base64 of a JPEG (starting FF D8 FF)");
        }
        s_frame_jpeg_b64 = strdup(jpeg->valuestring);
        if (!s_frame_jpeg_b64) {
            die(5, "out of memory");
        }
    }
    cJSON_Delete(obj);
}

/** When the next executor tick falls due. The first is at t = 0. */
static uint64_t s_next_exec_ms;

/* The activity LEDs: activity_trace.c's record of captures and requests, and
 * the colours its indicator task last showed. The planner's requests and the
 * voice turns' are recorded. TTS requests are not, because how long one stays
 * open is not modelled. */
static activity_led_t s_led;
static activity_led_color_t s_led_camera;
static activity_led_color_t s_led_network;
static uint64_t s_next_led_ms;

/** One indicator tick (activity_trace_tick()): a `led` record when a colour changed. */
static void led_tick(void)
{
    const uint32_t now = (uint32_t)s_now_ms;
    const activity_led_color_t camera = activity_led_camera_color(&s_led, now);
    const activity_led_color_t network = activity_led_network_color(&s_led, now);
    if (camera == s_led_camera && network == s_led_network) {
        return;
    }
    s_led_camera = camera;
    s_led_network = network;
    emit("{\"t\":\"led\",\"at_ms\":%llu,\"camera\":\"%s\",\"network\":\"%s\"}",
         (unsigned long long)s_now_ms, activity_led_color_name(camera),
         activity_led_color_name(network));
}

/**
 * One pass of reactive_task()'s loop body (reactive_controller.c:925-1104) at
 * the current virtual time, then the `wheels` and `head` records for what it
 * changed. xTaskDelayUntil() paces the task at REACTIVE_LOOP_PERIOD_MS on the
 * robot; here advance_to() does.
 *
 * The executor's host path keeps its own clock, ticks * 33 ms
 * (reactive_controller.c s_ticks), while goal_state, motor_controller.c and
 * everything else read esp_timer_get_time(). The two agree only while every
 * tick is issued exactly on its 33 ms boundary, so that is checked.
 */
static void executor_tick(void)
{
    const uint64_t expected_ms = twin_exec_ticks() * REACTIVE_LOOP_PERIOD_MS;
    if (expected_ms != s_now_ms) {
        die(6, "executor tick %llu issued at %llu ms, not %llu ms",
            (unsigned long long)twin_exec_ticks(), (unsigned long long)s_now_ms,
            (unsigned long long)expected_ms);
    }

    twin_exec_report_t r;
    twin_exec_tick(s_vcore.busy, &r);
    if (r.left.duty != 0 || r.right.duty != 0) {
        s_last_wheel_ms = (uint32_t)s_now_ms;
    }
    if (r.wheels_changed) {
        emit("{\"t\":\"wheels\",\"at_ms\":%llu,\"left\":{\"drive\":\"%s\",\"duty\":%u},"
             "\"right\":{\"drive\":\"%s\",\"duty\":%u}}",
             (unsigned long long)s_now_ms, r.left.drive, (unsigned)r.left.duty, r.right.drive,
             (unsigned)r.right.duty);
    }
    if (r.head_changed) {
        emit("{\"t\":\"head\",\"at_ms\":%llu,\"pan_deg\":%d,\"tilt_deg\":%d,\"mode\":\"%s\","
             "\"settled\":%s}",
             (unsigned long long)s_now_ms, r.pan_deg, r.tilt_deg, r.mode,
             r.settled ? "true" : "false");
    }
    if (r.head_moved) {
        note_noise(NOISE_SERVO, s_now_ms, s_now_ms + REACTIVE_LOOP_PERIOD_MS);
    }
    if (r.horn) {
        twin_playback_request_clip(SOUND_CLIP_HORN, s_now_ms);
    }
    if (s_cfg.plant_external) {
        /* After the tick's own records. The tick just run has index
         * twin_exec_ticks() - 1. */
        plant_exchange(twin_exec_ticks() - 1u, &r);
    }
}

static const char *tts_name(twin_tts_t v)
{
    switch (v) {
        case TWIN_TTS_OK:
            return "ok";
        case TWIN_TTS_NO_WORDS:
            return "no_words";
        case TWIN_TTS_NO_KEY:
            return "no_key";
        case TWIN_TTS_NO_LINK:
            return "no_link";
        case TWIN_TTS_GATED:
            return "gated";
        default:
            return "unknown";
    }
}

/** The TTS task takes its next line or reflex clip (gemini_tts.c tts_task()). */
static void playback_step(void)
{
    const twin_playback_env_t env = {
        .key = s_key, .wifi = s_wifi, .gate_allows = gemini_gate_check};
    twin_playback_report_t r;
    twin_playback_step(s_now_ms, &env, &r);
    if (r.plays) {
        note_noise(NOISE_SPEAKER, r.start_ms, r.end_ms);
    }
    const char *const clip = sound_clip_name(r.clip);
    emit("{\"t\":\"playback\",\"at_ms\":%llu,\"source\":\"%s\",\"tts\":\"%s\",\"clip\":\"%s\","
         "\"speech_ms\":%u,\"start_ms\":%lld,\"end_ms\":%lld}",
         (unsigned long long)s_now_ms, r.reflex ? "reflex" : "line", tts_name(r.tts),
         clip ? clip : "-", (unsigned)r.speech_ms, r.plays ? (long long)r.start_ms : -1LL,
         r.plays ? (long long)r.end_ms : -1LL);
}

/**
 * Advance the virtual clock to @p t_ms, applying everything due on the way in
 * time order: world events, the voice turn's steps, the TTS task's, microphone
 * frames, executor ticks, LED ticks. At the same instant world events go first, so an event at a
 * tick's time is seen by that tick, and the executor goes last, so its tick
 * sees everything else that happened at that instant. A sound is the exception
 * in effect, not in order: it is heard through frames, and the first frame
 * that holds it ends after it starts.
 *
 * backend_plan() calls this for a reply's latency window, so executor ticks
 * inside the window run against the previous goal, as on the robot. With an
 * external plant each of those ticks exchanges with it before the reply is
 * handled; the model_response was read before the window began, so the two
 * kinds of request never overlap on stdin.
 */
static void advance_to(uint64_t t_ms)
{
    for (;;) {
        uint64_t next = UINT64_MAX;
        int which = -1;
        if (s_event_next < s_event_count && s_events[s_event_next].at_ms <= t_ms) {
            next = s_events[s_event_next].at_ms;
            which = 0;
        }
        if (s_vt.phase != VT_IDLE && s_vt.due_ms <= t_ms && s_vt.due_ms < next) {
            next = s_vt.due_ms;
            which = 1;
        }
        const uint64_t playback_ms = twin_playback_due_ms(s_now_ms);
        if (playback_ms <= t_ms && playback_ms < next) {
            next = playback_ms;
            which = 4;
        }
        if (s_next_audio_ms <= t_ms && s_next_audio_ms < next) {
            next = s_next_audio_ms;
            which = 2;
        }
        if (s_next_exec_ms <= t_ms && s_next_exec_ms < next) {
            next = s_next_exec_ms;
            which = 3;
        }
        if (s_next_led_ms <= t_ms && s_next_led_ms < next) {
            next = s_next_led_ms;
            which = 5;
        }
        if (which < 0) {
            break;
        }
        if (next > s_now_ms) {
            s_now_ms = next;
        }
        if (which == 0) {
            apply_event(&s_events[s_event_next++]);
        } else if (which == 1) {
            voice_step();
        } else if (which == 4) {
            playback_step();
        } else if (which == 5) {
            led_tick();
            s_next_led_ms += ACTIVITY_LED_TICK_MS;
        } else if (which == 2) {
            audio_frame();
            s_next_audio_ms += AUDIO_FRAME_MS;
        } else {
            executor_tick();
            s_next_exec_ms += REACTIVE_LOOP_PERIOD_MS;
        }
    }
    if (t_ms > s_now_ms) {
        s_now_ms = t_ms;
    }
}

/* ========================================================================== */
/* Model port                                                                 */
/* ========================================================================== */

static uint32_t s_request_id;

typedef struct {
    int status;
    uint32_t latency_ms;
    char *body; /* malloc'd, may be "" */
} model_reply_t;

/** Block on stdin for the model_response answering request @p id. */
static model_reply_t await_response(uint32_t id)
{
    char *line = read_line();
    if (!line) {
        die(3, "stdin closed while waiting for model_response %u", id);
    }
    cJSON *obj = cJSON_Parse(line);
    if (!obj || !cJSON_IsObject(obj)) {
        die(2, "model_response line is not a JSON object: %.200s", line);
    }
    char t[32];
    str_field(obj, "t", t, sizeof(t), "?");
    if (strcmp(t, "model_response") != 0) {
        die(2, "expected model_response for request %u, got '%s'", id, t);
    }
    const long got_id = int_field(obj, "id", true, 0, t);
    if (got_id != (long)id) {
        die(2, "model_response id %ld does not answer request %u", got_id, id);
    }
    model_reply_t r = {0};
    r.status = (int)int_field(obj, "status", true, 0, t);
    const long lat = int_field(obj, "latency_ms", true, 0, t);
    r.latency_ms = (uint32_t)(lat < 0 ? 0 : lat);
    const cJSON *body = field(obj, "body", false, t);
    if (body && !cJSON_IsString(body) && !cJSON_IsNull(body)) {
        die(2, "model_response.body must be a string");
    }
    r.body = strdup((body && cJSON_IsString(body)) ? body->valuestring : "");
    cJSON_Delete(obj);
    if (!r.body) {
        die(5, "out of memory");
    }
    return r;
}

/**
 * The request descriptor: a phase-1 proxy for the request body gemini_backend.c
 * would send, for a scripted frame, which has no image to put in one. Keys in sorted
 * order with no whitespace, so the bytes are the canonical form the harness
 * hashes. The cycle index is deliberately absent: the same evidence must map to
 * the same cassette whenever it occurs.
 */
static void build_descriptor(char *out, size_t cap, const char *gate, bool speak_allowed,
                             note_trigger_t note_offer, toy_mode_t toy_offered)
{
    size_t pos = 0;
    pos += (size_t)snprintf(out + pos, cap - pos, "{\"gate\":");
    pos = json_escape(out, cap, pos, gate);
    pos += (size_t)snprintf(out + pos, cap - pos, ",\"kind\":\"plan\",\"note\":");
    pos = json_escape(out, cap, pos, note_trigger_name(note_offer));
    pos += (size_t)snprintf(out + pos, cap - pos, ",\"pose\":");
    const char pose[2] = {s_capture_pose, '\0'};
    pos = json_escape(out, cap, pos, pose);
    pos += (size_t)snprintf(out + pos, cap - pos, ",\"scene\":");
    pos = json_escape(out, cap, pos, s_frame_scene);
    pos += (size_t)snprintf(out + pos, cap - pos, ",\"speak_allowed\":%s,\"toy\":\"%s\"}",
                            speak_allowed ? "true" : "false", toy_mode_name(toy_offered));
    if (pos >= cap) {
        die(4, "descriptor too long");
    }
}

/**
 * The body gemini_backend.c's build_request_json() would send for this frame,
 * built by the firmware's own gemini_request.c from the same inputs: the
 * speech gates through planner_cycle_speak_inputs(), the rangefinders from the
 * executor's telemetry, the scenario's persona and the planner period. Quests
 * are not modelled, so no quest clause is offered. The firmware decides
 * may_speak from the same gates the verdict string encodes, so a disagreement
 * is a twin defect and stops the run.
 */
static char *build_plan_body(uint64_t request_ms, bool speak_allowed, note_trigger_t note_offer,
                             const toy_offer_t *toy)
{
    const planner_speak_inputs_t speak = planner_cycle_speak_inputs((uint32_t)request_ms, false);
    if (speak.may_speak != speak_allowed) {
        die(4, "speak inputs (may_speak %d) disagree with the gate verdict at %llu ms",
            (int)speak.may_speak, (unsigned long long)request_ms);
    }
    reactive_telemetry_t tele = {0};
    const bool have_range = reactive_controller_get_telemetry(&tele) == ESP_OK;
    const planner_range_t range = {
        .front_cm = tele.distance_cm,
        .front_failed = tele.sensor_failed,
        .front_unread = !tele.distance_valid,
        .reflex_active = tele.reflex_active,
        .rear_cm = tele.distance_rear_cm,
        .rear_failed = tele.rear_failed,
    };
    const gemini_plan_request_t req = {
        .b64_image = s_frame_jpeg_b64,
        .persona = voice_persona_at(s_cfg.persona),
        .range = have_range ? &range : NULL,
        .note_offer = note_offer,
        .quest = NULL,
        .may_speak = speak.may_speak,
        .view = speak.view,
        .sound = speak.sound,
        .period_s = s_cfg.period_ms / 1000U,
        .toy_mode = toy->mode,
        .toy_recent = toy->recent,
    };
    char *body = gemini_request_plan_json(&req);
    if (!body) {
        die(5, "gemini_request_plan_json failed at %llu ms", (unsigned long long)request_ms);
    }
    return body;
}

/**
 * A model_request carrying the request body, keyed by its digest. The body
 * holds the frame's base64, so it is written with a buffer sized for it
 * rather than through emit()'s callers' fixed buffers.
 */
static void emit_body_request(uint32_t id, uint64_t request_ms, const char *kind,
                              const char *descriptor, const char *key, const char *body)
{
    const size_t cap = 6 * strlen(body) + 3; /* worst case: every byte as \u00XX */
    char *escaped = malloc(cap);
    if (!escaped) {
        die(5, "out of memory");
    }
    json_escape(escaped, cap, 0, body);
    emit("{\"t\":\"model_request\",\"id\":%u,\"at_ms\":%llu,\"kind\":\"%s\",\"descriptor\":%s,"
         "\"key\":\"%s\",\"body\":%s}",
         id, (unsigned long long)request_ms, kind, descriptor, key, escaped);
    free(escaped);
}

/**
 * gemini_backend_plan() on the twin. The guard order is that function's
 * (fuse, then WiFi, then the attended window, then key), and so is the result handling,
 * with gemini_http.c:95 turning any status other than 200 into an error:
 * a non-200 status is a failed request, counted against the request ceiling
 * and charged no tokens (plan_budget_note(-1, false)); a 200 is parsed, and the
 * tokens from gemini_parse_last_usage() are charged whether or not the parse
 * produced a goal (-1 when usage is absent, which plan_budget charges at its
 * assumed figure).
 *
 * @p refused names what stopped a request that returned ESP_ERR_INVALID_STATE,
 * for the trace: the firmware takes the same quiet path for all of them.
 *
 * World events due inside the request's latency are applied before the reply
 * is handled, so a voice turn that starts mid-request is visible to the
 * planner's after-request snapshot exactly as on the robot.
 */
static esp_err_t backend_plan(uint64_t request_ms, goal_t *goal, char *speech, size_t cap,
                              note_trigger_t note_offer, gemini_note_t *note,
                              const toy_offer_t *toy, toy_call_t *toy_call, const char **refused)
{
    speech[0] = '\0';
    toy_call_clear(toy_call);    /* gemini_backend_plan() clears it on every path */
    note->kind = NOTE_KIND_NONE; /* gemini_backend_plan() clears it on every path */
    note->text[0] = '\0';
    if (!plan_budget_allows()) {
        goal->kind = GOAL_KIND_STOP;
        return ESP_ERR_NOT_ALLOWED;
    }
    *refused = NULL;
    if (!s_wifi) {
        *refused = "no_link";
    } else if (gemini_gate_refuse_early("planner")) {
        *refused = "gated";
    } else if (!s_key) {
        *refused = "no_link"; /* "the same quiet path" (gemini_backend_plan()) */
    }
    if (*refused != NULL) {
        goal->kind = GOAL_KIND_STOP;
        return ESP_ERR_INVALID_STATE;
    }
    (void)gemini_gate_check("planner"); /* gemini_http_post() counts it */

    /* build_request_json() decides whether to offer `speak` from the gates as
     * they stand before the request (its may_speak); the verdict
     * string encodes the same budget && (scene || audio). */
    const char *gate = planner_cycle_gate_verdict((uint32_t)request_ms);
    const bool speak_allowed = (gate[0] == 'V' || gate[0] == 'A');
    /* gemini_request_toy_offered(): the flag's mode when the request may speak. */
    const toy_mode_t toy_offered = speak_allowed ? toy->mode : TOY_MODE_OFF;
    char descriptor[512];
    build_descriptor(descriptor, sizeof(descriptor), gate, speak_allowed, note_offer, toy_offered);
    char key[65];
    char *body =
        s_frame_jpeg_b64 ? build_plan_body(request_ms, speak_allowed, note_offer, toy) : NULL;
    if (body) {
        twin_sha256_hex(body, strlen(body), key);
    } else {
        twin_sha256_hex(descriptor, strlen(descriptor), key);
    }

    const uint32_t id = ++s_request_id;
    if (body) {
        emit_body_request(id, request_ms, "plan", descriptor, key, body);
        free(body);
    } else {
        emit("{\"t\":\"model_request\",\"id\":%u,\"at_ms\":%llu,\"kind\":\"plan\","
             "\"descriptor\":%s,\"key\":\"%s\"}",
             id, (unsigned long long)request_ms, descriptor, key);
    }
    model_reply_t reply = await_response(id);

    activity_led_http_begin(&s_led);
    advance_to(request_ms + reply.latency_ms);
    activity_led_http_end(&s_led, reply.status == 200, reply.status, (uint32_t)s_now_ms);

    esp_err_t err;
    if (reply.status != 200) {
        plan_budget_note(-1, false);
        goal->kind = GOAL_KIND_STOP;
        err = ESP_FAIL;
    } else {
        err = gemini_parse_response(reply.body, goal, speech, cap);
        gemini_usage_t usage;
        gemini_parse_last_usage(&usage);
        plan_budget_note(usage.present ? usage.total : -1, true);
        /* gemini_tools_build() declares `speak` only under the speak gate
         * (gemini_tools_core.c), so the model cannot call it otherwise. A
         * scripted or recorded reply that does is one the robot could never
         * receive: flag it and drop the line, so no scenario passes on speech
         * the firmware did not offer. */
        if (speech[0] != '\0' && !speak_allowed) {
            emit("{\"t\":\"speak_not_offered\",\"at_ms\":%llu,\"text\":%s}",
                 (unsigned long long)s_now_ms, jstr(speech));
            speech[0] = '\0';
        }
        /* gemini_backend_plan() hands back a note only when it offered one
         * (gemini_backend.c, after the parse); flag and drop the rest. */
        gemini_parse_last_note(note);
        if (note->kind != NOTE_KIND_NONE && note_offer == NOTE_TRIGGER_NONE) {
            emit("{\"t\":\"note_not_offered\",\"at_ms\":%llu,\"text\":%s}",
                 (unsigned long long)s_now_ms, jstr(note->text));
            note->kind = NOTE_KIND_NONE;
            note->text[0] = '\0';
        }
        /* gemini_backend_plan(): the call as parsed, with what was offered. */
        gemini_parse_last_toy(toy_call);
        toy_call->offered = toy_offered;
    }
    free(reply.body);
    return err;
}

/**
 * speech_queue_post() (speech_queue.c post()): the one choke point every
 * spoken line passes, where speech_tags_sanitize() drops delivery tags off the
 * allow-list, a line that was nothing but tags is refused, and a line that
 * finds the queue full is dropped. @p out receives the line as the TTS task
 * would get it.
 */
static esp_err_t speech_post(const char *text, char *out, size_t cap)
{
    snprintf(out, cap, "%s", text);
    (void)speech_tags_sanitize(out);
    if (out[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }
    return twin_playback_post(out) ? ESP_OK : ESP_ERR_NO_MEM;
}

/* ========================================================================== */
/* Voice turn                                                                 */
/* ========================================================================== */

/*
 * voice_turn.c's task and queue, stepped on the virtual clock. Every decision
 * and every counter is voice_turn_core's (enqueue, task_begin/_end, start,
 * drop_if_too_little, build_body, charge, reply, spoken), and the recording's
 * end is voice_endpoint's; this section owns what voice_turn.c owns: the
 * depth-1 queue, the order of the steps, the microphone lock, the clip buffer
 * and the post. The cue is BUZZER_BEEP_MS plus VOICE_TURN_BEEP_SETTLE_MS
 * (run_turn()); the recording takes the microphone at the first frame
 * boundary after it, where the listener's read in progress releases the lock.
 */

static const char *start_name(voice_turn_start_t v)
{
    switch (v) {
        case VOICE_TURN_START_OK:
            return "ok";
        case VOICE_TURN_START_NO_LINK:
            return "no_link";
        case VOICE_TURN_START_GATED:
            return "gated";
        case VOICE_TURN_START_RATIONED:
            return "rationed";
        case VOICE_TURN_START_CEILING:
            return "ceiling";
        default:
            return "unknown";
    }
}

/** voice_turn.c's gate callback: @p ctx is the caller's name. */
static bool voice_gate_refused(void *ctx)
{
    return gemini_gate_refuse_early((const char *)ctx);
}
static char s_voice_who[] = "voice turn";

/**
 * voice_turn.c enqueue(): voice_turn_core_enqueue()'s checks, then
 * xQueueSend(s_queue, req, 0), with its esp_err_t mapping. The microphone is
 * always ready.
 */
static esp_err_t voice_request(uint32_t window_ms, bool vad)
{
    const voice_turn_enqueue_in_t in = {
        .window_ms = window_ms,
        .sample_rate_hz = AMBIENT_SAMPLE_RATE_HZ,
        .vad = vad,
        .mic_ready = true,
        .playback_active = twin_playback_active(s_now_ms),
        .link_up = s_wifi,
        .gate_refused = voice_gate_refused,
        .gate_ctx = s_voice_who,
    };
    const voice_turn_enqueue_t verdict = voice_turn_core_enqueue(&in, (uint32_t)s_now_ms);
    esp_err_t err;
    const char *name = enqueue_name(verdict);
    switch (verdict) {
        case VOICE_TURN_ENQ_OK:
            if (s_vq_full) {
                name = "queue_full";
                err = ESP_ERR_NO_MEM;
            } else {
                s_vq_full = true;
                s_vq = (voice_req_t){.window_ms = window_ms, .vad = vad};
                err = ESP_OK;
                if (s_vt.phase == VT_IDLE) {
                    s_vt.phase = VT_DEQUEUE; /* xQueueReceive() returns */
                    s_vt.due_ms = s_now_ms;
                }
            }
            break;
        case VOICE_TURN_ENQ_BAD_WINDOW:
            err = ESP_ERR_INVALID_ARG;
            break;
        case VOICE_TURN_ENQ_RATIONED:
        case VOICE_TURN_ENQ_CEILING:
            err = ESP_ERR_NOT_ALLOWED;
            break;
        default:
            err = ESP_ERR_INVALID_STATE;
            break;
    }
    emit("{\"t\":\"voice_request\",\"at_ms\":%llu,\"vad\":%s,\"window_ms\":%u,\"verdict\":\"%s\"}",
         (unsigned long long)s_now_ms, vad ? "true" : "false", (unsigned)window_ms, name);
    return err;
}

/** run_turn() has returned: voice_turn_core_task_end(), then back to
 *  xQueueReceive(), which returns at once if a request is waiting. */
static void voice_finish(const char *start, const char *outcome)
{
    const bool woke = voice_turn_core_task_end(&s_vcore, (uint32_t)s_now_ms);
    const bool recorded = s_vt.recorded_clip;
    const uint32_t clip_ms = (uint32_t)(((uint64_t)s_vt.filled * 1000u) / AMBIENT_SAMPLE_RATE_HZ);
    const uint32_t preroll_ms =
        (uint32_t)(((uint64_t)s_vt.preroll_samples * 1000u) / AMBIENT_SAMPLE_RATE_HZ);
    emit("{\"t\":\"voice_turn\",\"at_ms\":%llu,\"began_ms\":%llu,\"vad\":%s,\"start\":\"%s\","
         "\"outcome\":\"%s\",\"rec_start_ms\":%lld,\"rec_end_ms\":%lld,\"clip_ms\":%u,"
         "\"preroll_ms\":%u,\"end\":\"%s\",\"speech_frames\":%u,\"tripped\":%s,\"woke\":%s}",
         (unsigned long long)s_now_ms, (unsigned long long)s_vt.began_ms,
         s_vt.req.vad ? "true" : "false", start, outcome,
         recorded ? (long long)s_vt.rec_start_ms : -1LL,
         recorded ? (long long)s_vt.rec_end_ms : -1LL, (unsigned)clip_ms, (unsigned)preroll_ms,
         recorded ? voice_endpoint_verdict_name(s_vt.end) : "-", (unsigned)s_vt.speech_frames,
         s_vt.tripped ? "true" : "false", woke ? "true" : "false");
    free(s_vt.pcm);
    s_vt.pcm = NULL;
    free(s_vt.body);
    s_vt.body = NULL;
    s_vt.phase = VT_IDLE;
    if (s_vq_full) {
        s_vt.phase = VT_DEQUEUE;
        s_vt.due_ms = s_now_ms;
    }
}

/**
 * The rest of run_turn() once record_clip() has returned, at the current
 * virtual time: the too-little-speech drop, the WAV and its base64, the
 * request body (voice_turn_core_build_body(), as the firmware builds it), the
 * charge and the post. The reply is read now and acted on after its latency.
 * The camera frame is absent, as when camera_capture() fails: the twin has no
 * JPEG for a scripted frame.
 */
static void voice_post(void)
{
    const uint32_t now = (uint32_t)s_now_ms;
    s_vt.rec_end_ms = s_now_ms;
    const size_t got = s_vt.filled;
    if (got == 0) {
        voice_finish("ok", "record_failed"); /* record_clip(): nothing read */
        return;
    }
    if (voice_turn_core_drop_if_too_little(s_vt.req.vad, voice_endpoint_enough_speech(&s_vt.ep))) {
        voice_finish("ok", "dropped");
        return;
    }

    audio_clip_stats_t st;
    audio_clip_normalise(s_vt.pcm, got, &st);
    const size_t got_bytes = got * sizeof(int16_t);
    const size_t wav_bytes = got_bytes + AUDIO_CLIP_WAV_HEADER_BYTES;
    uint8_t *wav = malloc(wav_bytes);
    if (!wav || !audio_clip_wav_header(wav, got_bytes, AMBIENT_SAMPLE_RATE_HZ, 1, 16)) {
        die(5, "WAV framing failed at %llu ms", (unsigned long long)s_now_ms);
    }
    memcpy(wav + AUDIO_CLIP_WAV_HEADER_BYTES, s_vt.pcm, got_bytes);
    char *b64 = base64_encode_alloc(wav, wav_bytes);
    free(wav);
    if (!b64) {
        die(5, "base64 encode failed at %llu ms", (unsigned long long)s_now_ms);
    }

    /* run_turn(): telemetry, then what the body is doing (issue #947). */
    reactive_telemetry_t tele = {0};
    const bool has_telemetry = (reactive_controller_get_telemetry(&tele) == ESP_OK);
    voice_body_t body_state = {0};
    uint8_t left_speed = 0;
    uint8_t right_speed = 0;
    if (motor_get_state(&left_speed, &right_speed, NULL, NULL) == ESP_OK) {
        body_state.wheels_known = true;
        body_state.driving = left_speed != 0 || right_speed != 0;
    }
    servo_position_t pos;
    if (servo_is_initialized() && servo_get_position(&pos) == ESP_OK) {
        body_state.head_known = true;
        body_state.pan_deg = pos.pan_angle;
        body_state.tilt_deg = pos.tilt_angle;
    }
    char *body = voice_turn_core_build_body(voice_persona_at(s_cfg.persona), b64, NULL, &tele,
                                            has_telemetry, &body_state, now);
    free(b64);
    if (!body) {
        die(5, "voice_turn_core_build_body failed at %llu ms", (unsigned long long)s_now_ms);
    }

    s_vt.tripped = voice_turn_core_charge(s_vt.req.vad, now);
    if (!gemini_gate_check(s_voice_who)) {
        /* gemini_http_post(): the window lapsed while he recorded. Already
         * charged; run_turn() ends it as a failed request. */
        free(body);
        voice_finish("ok", "gated");
        return;
    }

    char descriptor[160];
    snprintf(descriptor, sizeof(descriptor), "{\"history\":%u,\"kind\":\"voice_turn\",\"vad\":%s}",
             (unsigned)voice_history_count(now), s_vt.req.vad ? "true" : "false");
    char key[65];
    twin_sha256_hex(body, strlen(body), key);
    const uint32_t id = ++s_request_id;
    emit_body_request(id, s_now_ms, "voice_turn", descriptor, key, body);
    free(body);
    const model_reply_t reply = await_response(id);
    s_vt.status = reply.status;
    s_vt.body = reply.body;
    activity_led_http_begin(&s_led);
    s_vt.phase = VT_REPLY;
    s_vt.due_ms = s_now_ms + reply.latency_ms;
}

/** One frame of a hands-free recording, as record_vad()'s loop reads it. */
static void voice_record_frame(const int16_t *pcm, size_t n)
{
    size_t want = s_vt.samples - s_vt.filled;
    if (want > n) {
        want = n;
    }
    if (want == 0) {
        s_vt.speech_frames = s_vt.ep.speech_frames;
        voice_post();
        return;
    }
    memcpy(s_vt.pcm + s_vt.filled, pcm, want * sizeof(int16_t));
    ambient_fingerprint_t fp;
    ambient_fingerprint_from_pcm(s_vt.pcm + s_vt.filled, want, &fp);
    s_vt.filled += want;
    s_vt.recorded += want;
    if (fp.valid) {
        const uint32_t t =
            s_vt.ep_t0 + (uint32_t)(((uint64_t)s_vt.recorded * 1000u) / AMBIENT_SAMPLE_RATE_HZ);
        s_vt.end = voice_endpoint_update(&s_vt.ep, fp.level_db, s_vt.floor_db, t);
    }
    /* record_vad(): a tail too short to measure, the buffer full or an
     * endpoint verdict ends it; leaving without a verdict reads as END_MAX. */
    if (!fp.valid || s_vt.filled >= s_vt.samples || s_vt.end != VOICE_ENDPOINT_CONTINUE) {
        if (s_vt.end == VOICE_ENDPOINT_CONTINUE) {
            s_vt.end = VOICE_ENDPOINT_END_MAX;
        }
        s_vt.speech_frames = s_vt.ep.speech_frames;
        voice_post();
    }
}

/** The voice-turn task's step due now (s_vt.due_ms). */
static void voice_step(void)
{
    const uint32_t now = (uint32_t)s_now_ms;
    switch (s_vt.phase) {
        case VT_DEQUEUE: {
            /* voice_turn_task(): xQueueReceive(), then voice_turn_core_task_begin(). */
            s_vt.req = s_vq;
            s_vq_full = false;
            s_vt.began_ms = s_now_ms;
            s_vt.rec_start_ms = 0;
            s_vt.rec_end_ms = 0;
            s_vt.filled = 0;
            s_vt.preroll_samples = 0;
            s_vt.recorded = 0;
            s_vt.speech_frames = 0;
            s_vt.tripped = false;
            s_vt.recorded_clip = false;
            s_vt.end = VOICE_ENDPOINT_END_MAX; /* record_clip()'s default */
            memset(&s_vt.ep, 0, sizeof(s_vt.ep));
            voice_turn_core_task_begin(&s_vcore, now);
            /* run_turn(): link, gate and budget before the beep. */
            const voice_turn_start_t start =
                voice_turn_core_start(s_wifi, voice_gate_refused, s_voice_who, s_vt.req.vad, now);
            if (start != VOICE_TURN_START_OK) {
                voice_finish(start_name(start), "refused");
                return;
            }
            if (!s_key) {
                voice_finish("ok", "no_key");
                return;
            }
            const size_t pcm_bytes =
                audio_clip_pcm_bytes(s_vt.req.window_ms, AMBIENT_SAMPLE_RATE_HZ);
            s_vt.samples = pcm_bytes / sizeof(int16_t);
            s_vt.pcm = malloc(pcm_bytes > 0 ? pcm_bytes : 1);
            if (!s_vt.pcm) {
                die(5, "out of memory");
            }
            /* The start cue: buzzer_beep() blocks for the beep, then the settle. */
            s_vt.cue_start_ms = s_now_ms;
            s_vt.cue_end_ms = s_now_ms + BUZZER_BEEP_MS + VOICE_TURN_BEEP_SETTLE_MS;
            s_cue_start_ms = s_vt.cue_start_ms;
            s_cue_end_ms = s_vt.cue_end_ms;
            note_noise(NOISE_CUE, s_now_ms, s_now_ms + BUZZER_BEEP_MS);
            s_vt.phase = VT_CUE;
            /* mic_pdm_lock() is granted when the listener's read ends. */
            s_vt.due_ms = (s_vt.cue_end_ms + AUDIO_FRAME_MS - 1) / AUDIO_FRAME_MS * AUDIO_FRAME_MS;
            return;
        }
        case VT_CUE:
            /* record_clip() holds the microphone from here. */
            s_vt.rec_start_ms = s_now_ms;
            s_vt.recorded_clip = true;
            s_vt.phase = VT_RECORD;
            if (s_vt.req.vad) {
                /* record_vad(): the pre-roll, then frames until the endpoint. */
                s_vt.filled = voice_preroll_take(&s_preroll, s_vt.pcm, s_vt.samples);
                s_vt.preroll_samples = s_vt.filled;
                voice_endpoint_cfg_t cfg = voice_endpoint_default_cfg(VOICE_TURN_VAD_MAX_MS);
                cfg.max_ms = (uint32_t)(((uint64_t)(s_vt.samples - s_vt.filled) * 1000u) /
                                        AMBIENT_SAMPLE_RATE_HZ);
                s_vt.floor_db = ambient_audio_floor_db();
                s_vt.ep_t0 = now;
                voice_endpoint_begin(&s_vt.ep, &cfg, now);
                s_vt.end = VOICE_ENDPOINT_CONTINUE;
                s_vt.due_ms = UINT64_MAX; /* the frames end it */
            } else {
                /* A fixed window: the pre-roll discarded, the DMA flushed, then
                 * exactly the window's samples. */
                (void)voice_preroll_take(&s_preroll, NULL, 0);
                s_vt.due_ms = s_now_ms + (s_vt.samples * 1000u) / AMBIENT_SAMPLE_RATE_HZ;
            }
            return;
        case VT_RECORD: {
            /* The end of a `listen` window: the frames it covered, in order. */
            int16_t buf[AMBIENT_FRAME_SAMPLES];
            for (uint64_t end = s_vt.rec_start_ms + AUDIO_FRAME_MS; s_vt.filled < s_vt.samples;
                 end += AUDIO_FRAME_MS) {
                const ambient_fingerprint_t *fp = NULL;
                const int16_t *pcm = frame_pcm(end, buf, &fp);
                size_t n = s_vt.samples - s_vt.filled;
                if (n > AMBIENT_FRAME_SAMPLES) {
                    n = AMBIENT_FRAME_SAMPLES;
                }
                memcpy(s_vt.pcm + s_vt.filled, pcm, n * sizeof(int16_t));
                s_vt.filled += n;
            }
            voice_post();
            return;
        }
        case VT_REPLY: {
            activity_led_http_end(&s_led, s_vt.status == 200, s_vt.status, now);
            /* run_turn() after gemini_http_post(): a non-200 is a failed turn. */
            if (s_vt.status != 200) {
                voice_finish("ok", "http_error");
                return;
            }
            char reply[SPEECH_TEXT_MAX];
            gemini_text_meta_t meta;
            const voice_turn_reply_t r =
                voice_turn_core_reply(s_vt.body, s_vt.req.vad, now, reply, sizeof(reply), &meta);
            if (r == VOICE_TURN_REPLY_UNUSABLE) {
                voice_finish("ok", "unusable");
                return;
            }
            if (r == VOICE_TURN_REPLY_IGNORED) {
                voice_finish("ok", "ignored");
                return;
            }
            char posted[SPEECH_TEXT_MAX];
            if (speech_post(reply, posted, sizeof(posted)) != ESP_OK) {
                voice_finish("ok", "post_failed"); /* "reply dropped" */
                return;
            }
            emit("{\"t\":\"utterance\",\"at_ms\":%llu,\"source\":\"voice_turn\",\"text\":%s}",
                 (unsigned long long)s_now_ms, jstr(posted));
            /* The shared context ring (context.c) is not modelled. */
            voice_turn_core_spoken(reply, now, NULL);
            voice_finish("ok", "spoken");
            return;
        }
        case VT_IDLE:
        default:
            return;
    }
}

/* ========================================================================== */
/* Planner cycle                                                              */
/* ========================================================================== */

static planner_cycle_state_t s_cycle;

static const char *goal_kind_name(goal_kind_t kind)
{
    switch (kind) {
        case GOAL_KIND_NONE:
            return "none";
        case GOAL_KIND_STOP:
            return "stop";
        case GOAL_KIND_DRIVE:
            return "drive";
        case GOAL_KIND_TRACK:
            return "track";
        case GOAL_KIND_ROTATE:
            return "rotate";
        default:
            return "unknown";
    }
}

static void force_stop(const char *reason)
{
    goal_state_force_stop();
    emit("{\"t\":\"force_stop\",\"at_ms\":%llu,\"reason\":\"%s\"}", (unsigned long long)s_now_ms,
         reason);
}

static void announce(const char *what)
{
    emit("{\"t\":\"announce\",\"at_ms\":%llu,\"what\":\"%s\"}", (unsigned long long)s_now_ms, what);
}

/** The planner log line's fields (planner_task.c "Goal:" / "Idle:"). */
static void emit_cycle(const char *why_cycle, uint64_t tick_ms, const char *gate,
                       const planner_cycle_decision_t *d, bool requested)
{
    emit("{\"t\":\"cycle\",\"at_ms\":%llu,\"tick_ms\":%llu,\"why\":%s,\"cause\":\"%s\","
         "\"requested\":%s,\"step\":%u,\"period_ms\":%u,\"dormant\":%s,\"still\":%u,"
         "\"scene\":%u,\"pose\":\"%c\",\"gate\":\"%s\",\"warranted\":%s,\"affordable\":%s,"
         "\"spent_req\":%u,\"spent_tok\":%llu}",
         (unsigned long long)s_now_ms, (unsigned long long)tick_ms, jstr(plan_activity_verdict()),
         why_cycle, requested ? "true" : "false", (unsigned)plan_activity_step() + 1u,
         (unsigned)plan_activity_period_ms(), plan_activity_dormant() ? "true" : "false",
         plan_activity_scene_score(), scene_change_score(), scene_pose_letter(scene_change_pose()),
         gate, d->warranted ? "true" : "false", d->affordable ? "true" : "false",
         (unsigned)plan_budget_requests(), (unsigned long long)plan_budget_tokens());
}

/** plan_evidence_t as planner_task.c gather_evidence() builds it. */
static plan_evidence_t gather_evidence(const scene_fingerprint_t *fp, uint32_t now_ms)
{
    plan_evidence_t ev = {0};
    ev.frame = *fp;
    ev.audio_event = ambient_audio_event(now_ms);
    /* planner_task.c:165-179, line for line. Nothing in the twin takes a
     * manual lease, so manual_active stays false. */
    reactive_telemetry_t tele = {0};
    if (reactive_controller_get_telemetry(&tele) == ESP_OK) {
        ev.distance_cm = tele.distance_cm;
        ev.range_valid = tele.distance_valid && !tele.sensor_failed;
        ev.robot_moving = tele.manual_active;
    }
    goal_t current = {0};
    bool fresh = false;
    if (!ev.robot_moving && goal_state_read(&current, &fresh) == ESP_OK) {
        ev.robot_moving = goal_moves_wheels(&current, fresh);
    }
    return ev;
}

/** The head reads planner_task.c passes planner_capture_sample(): the servo
 *  stub's and the host executor's. */
static const planner_capture_readers_t k_capture_readers = {
    .servos_present = servo_is_initialized,
    .get_position = servo_get_position,
    .get_telemetry = reactive_controller_get_telemetry,
};

/**
 * One pass of planner_task()'s loop body (planner_task.c, steps 1-6), at the
 * virtual time @p tick_ms. Returns the time of the next tick.
 */
static uint64_t planner_tick(uint64_t tick_ms)
{
    const uint64_t period = s_cfg.period_ms;

    /* Where the head was pointing when the frame was taken, sampled by the
     * firmware's planner_capture_sample() as planner_task.c step 1 samples it
     * right after camera_capture() returns. Without servos (`head` unset) both
     * angles are zero and the head reads as settled. */
    const planner_capture_head_t capture = planner_capture_sample(&k_capture_readers);

    /* ---- 1. Capture frame ---- With a physics plant the frame is its render
     * of the arena from the head at this instant (ADR-041), named in the
     * request descriptor by its digest so a changed view is a changed
     * request. Otherwise it is the latest scripted frame event, and none yet
     * == camera_capture() failed. */
    if (s_cfg.plant_external) {
        uint8_t luma[TWIN_THUMB_W * TWIN_THUMB_H];
        render_exchange(capture.head.pan_angle, capture.head.tilt_angle, luma);
        scene_fingerprint_from_luma(luma, TWIN_THUMB_W, TWIN_THUMB_H, &s_frame_fp);
        s_frame_fp.pose =
            (uint8_t)scene_pose_from_head(capture.head.pan_angle, capture.head.tilt_angle);
        char digest[65];
        twin_sha256_hex(luma, sizeof(luma), digest);
        snprintf(s_frame_scene, sizeof(s_frame_scene), "r:%.8s", digest);
        s_have_frame = true;
    }
    activity_led_camera(&s_led, s_have_frame, (uint32_t)s_now_ms); /* camera_capture() */
    if (!s_have_frame) {
        force_stop("camera");
        return tick_ms + period;
    }

    /* ---- 1b. Fingerprint with the pose at capture, note it ----
     * planner_task.c step 1b, through planner_capture_pose(). With `head` set the pose is the dwell
     * pose the servos are at, or none while the head is unsettled or between poses. Without it the
     * frame keeps its scripted frame.pose, which is how a scenario exercises the per-pose
     * references with no servos fitted. A rendered frame has no scripted pose: with no servos the
     * head is straight ahead and settled, so it is C. */
    scene_fingerprint_t fp = s_frame_fp;
    if (s_cfg.head || s_cfg.plant_external) {
        fp.pose = planner_capture_pose(&capture);
    }
    s_capture_pose = scene_pose_letter(fp.pose);
    scene_change_note(&fp);

    /* ---- 1c. Decide whether this cycle is worth a request ---- */
    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    const plan_evidence_t ev = gather_evidence(&fp, now_ms);
    const planner_cycle_decision_t decision = planner_cycle_decide(&s_cycle, &ev, now_ms);

    if (decision.action != PLANNER_CYCLE_REQUEST) {
        const char *cause = "idle";
        switch (decision.action) {
            case PLANNER_CYCLE_SKIP_BUDGET_ANNOUNCE:
                announce("budget");
                force_stop("budget");
                cause = "budget";
                break;
            case PLANNER_CYCLE_SKIP_BUDGET_SILENT:
                cause = "budget";
                break;
            case PLANNER_CYCLE_SKIP_DORMANT_ANNOUNCE:
                announce("dormant");
                force_stop("dormant");
                cause = "dormant";
                break;
            case PLANNER_CYCLE_SKIP_DORMANT_QUIET:
                cause = "dormant";
                break;
            case PLANNER_CYCLE_SKIP_IDLE:
            case PLANNER_CYCLE_REQUEST:
            default:
                break;
        }
        /* No gate is sampled on a skipped cycle in the firmware; the verdict here
         * is a read of the same gates, reported for the trace only. */
        emit_cycle(cause, tick_ms, planner_cycle_gate_verdict(now_ms), &decision, false);
        return tick_ms + period;
    }

    if (decision.announce_waking) {
        announce("waking");
    }

    /* ---- 1d. Offer the note tool? (planner_task.c step 1d) ---- */
    reactive_telemetry_t note_tele = {0};
    (void)reactive_controller_get_telemetry(&note_tele);
    const planner_note_inputs_t note_in = {
        .reflex_trips = note_tele.reflex_trips,
        .cliff_trips = note_tele.cliff_trips,
        .blind = !scene_change_has_measurement(),
    };
    const note_trigger_t note_offer = planner_cycle_note_offer(&s_cycle, &note_in, now_ms);
    if (note_offer != NOTE_TRIGGER_NONE) {
        emit("{\"t\":\"note_offered\",\"at_ms\":%llu,\"trigger\":\"%s\",\"offers\":%u}",
             (unsigned long long)s_now_ms, note_trigger_name(note_offer),
             (unsigned)note_gate_offers());
    }

    /* ---- 1f. Toy greetings (planner_task.c step 1f) ---- */
    s_toy_offer.mode = toy_greet_mode();
    toy_recall_list(&s_toy_recall, now_ms, s_toy_offer.recent, sizeof(s_toy_offer.recent));

    /* ---- 2. Call the planner model ---- */
    goal_t goal = {0};
    char speech[SPEECH_TEXT_MAX] = {0};
    gemini_note_t note;
    planner_speech_snapshot_t at_request = {0};
    at_request.speech_notes = speech_budget_notes();
    at_request.voice_turns = s_vcore.turns_started;
    const char *refused = NULL;
    const esp_err_t ret = backend_plan(now_ms, &goal, speech, sizeof(speech), note_offer, &note,
                                       &s_toy_offer, &s_toy_call, &refused);

    const char *const gate_verdict =
        planner_cycle_after_request(now_ms, (uint32_t)(esp_timer_get_time() / 1000));

    /* ---- 2b. Screen and post the utterance ---- */
    planner_speech_snapshot_t after_request = {0};
    after_request.voice_busy = s_vcore.busy;
    after_request.voice_turns = s_vcore.turns_started;
    after_request.speech_notes = speech_budget_notes();

    /* planner_task.c step 2b: a greeting the screen accepts replaces any
     * `speak` line and skips the near-repeat check. */
    const uint32_t reply_ms = (uint32_t)(esp_timer_get_time() / 1000);
    const toy_verdict_t toy_verdict =
        toy_greet_screen(&s_toy_call, &s_toy_recall, fp.pose, reply_ms);
    const bool greeting = toy_verdict == TOY_VERDICT_GREET || toy_verdict == TOY_VERDICT_BANTER;
    if (toy_verdict != TOY_VERDICT_NONE && !greeting) {
        emit("{\"t\":\"toy_greeting\",\"at_ms\":%llu,\"verdict\":\"%s\",\"toy\":%s}",
             (unsigned long long)s_now_ms, toy_verdict_name(toy_verdict), jstr(s_toy_call.toy));
    }
    if (greeting) {
        snprintf(speech, sizeof(speech), "%s", s_toy_call.line);
    }
    const planner_speech_verdict_t speech_verdict =
        greeting ? planner_cycle_screen_greeting(speech, &at_request, &after_request)
                 : planner_cycle_screen_speech(speech, &at_request, &after_request);
    bool greeted = false;
    if (greeting && speech_verdict == PLANNER_SPEECH_SUPPRESS_PERSON_SPOKE) {
        emit("{\"t\":\"toy_greeting\",\"at_ms\":%llu,\"verdict\":\"person_spoke\",\"toy\":%s}",
             (unsigned long long)s_now_ms, jstr(s_toy_call.toy));
    }
    if (speech_verdict == PLANNER_SPEECH_SUPPRESS_REPEAT) {
        emit("{\"t\":\"suppressed\",\"at_ms\":%llu,\"reason\":\"repeat\",\"text\":%s}",
             (unsigned long long)s_now_ms, jstr(speech));
    } else if (speech_verdict == PLANNER_SPEECH_SUPPRESS_PERSON_SPOKE) {
        emit("{\"t\":\"suppressed\",\"at_ms\":%llu,\"reason\":\"person_spoke\",\"text\":%s}",
             (unsigned long long)s_now_ms, jstr(speech));
    } else if (speech_verdict == PLANNER_SPEECH_POST) {
        /* post_greeting(): banter as one two-voice transcript when it fits. */
        char dialogue[SPEECH_TEXT_MAX];
        const voice_persona_t *persona = voice_persona_at(s_cfg.persona);
        const bool two_voices =
            greeting && toy_verdict == TOY_VERDICT_BANTER &&
            toy_greet_dialogue(persona->name, &s_toy_call, dialogue, sizeof(dialogue)) > 0;
        char posted[SPEECH_TEXT_MAX];
        const esp_err_t post_err =
            speech_post(two_voices ? dialogue : speech, posted, sizeof(posted));
        if (post_err == ESP_OK) {
            planner_cycle_note_spoken(speech, (uint32_t)(esp_timer_get_time() / 1000));
            emit("{\"t\":\"utterance\",\"at_ms\":%llu,\"source\":\"planner\",\"speakers\":%d,"
                 "\"text\":%s}",
                 (unsigned long long)s_now_ms, two_voices ? 2 : 1, jstr(posted));
        } else if (post_err == ESP_ERR_NO_MEM) {
            emit("{\"t\":\"suppressed\",\"at_ms\":%llu,\"reason\":\"queue_full\",\"text\":%s}",
                 (unsigned long long)s_now_ms, jstr(posted));
        }
        if (greeting && post_err == ESP_OK) {
            toy_recall_note(&s_toy_recall, s_toy_call.toy, s_toy_call.box, fp.pose,
                            (uint32_t)(esp_timer_get_time() / 1000));
            greeted = true;
            emit("{\"t\":\"toy_greeting\",\"at_ms\":%llu,\"verdict\":\"%s\",\"toy\":%s}",
                 (unsigned long long)s_now_ms, toy_verdict_name(toy_verdict), jstr(s_toy_call.toy));
        }
    }

    /* ---- 3 / 4. Write goal or force stop ---- */
    const planner_result_action_t result = planner_cycle_result(&s_cycle, ret);
    if (greeted && result == PLANNER_RESULT_WRITE_GOAL) {
        toy_greet_look_goal(&s_toy_call, &goal); /* planner_task.c: face the toy */
    }

    /* ---- 4b. Notes (planner_task.c step 4b); event_report is not compiled
     * in, so the note is a trace record. */
    planner_cycle_note_outcome(&s_cycle, result, goal.kind, speech_verdict, note_offer);
    if (note_offer != NOTE_TRIGGER_NONE && note.kind != NOTE_KIND_NONE) {
        note_gate_noted();
        emit("{\"t\":\"note\",\"at_ms\":%llu,\"trigger\":\"%s\",\"kind\":\"%s\",\"text\":%s}",
             (unsigned long long)s_now_ms, note_trigger_name(note_offer), note_kind_name(note.kind),
             jstr(note.text));
    }
    if (result == PLANNER_RESULT_WRITE_GOAL) {
        /* planner_task.c step 4b: the goal is read in the frame's coordinates,
         * so it carries the head angles sampled at capture. */
        planner_capture_stamp_goal(&capture, &goal);
        if (goal_state_write(&goal, 0) != ESP_OK) {
            fprintf(stderr, "robocar-twin: goal_state_write failed at %llu ms\n",
                    (unsigned long long)s_now_ms);
        }
        emit("{\"t\":\"goal\",\"at_ms\":%llu,\"kind\":\"%s\"}", (unsigned long long)s_now_ms,
             goal_kind_name(goal.kind));
    } else if (result == PLANNER_RESULT_STOP_IDLE) {
        force_stop(refused);
    } else {
        force_stop("backend_error");
        emit("{\"t\":\"backoff\",\"at_ms\":%llu,\"periods\":%u}", (unsigned long long)s_now_ms,
             (unsigned)s_cycle.backoff_periods);
    }
    emit_cycle("request", tick_ms, gate_verdict, &decision, true);

    /* ---- 6. Sleep until the next period ----
     * xTaskDelayUntil(last_wake, P * wait) delays only while the deadline is
     * still ahead; past it, it returns pdFALSE and the loop resyncs with
     * vTaskDelay(P) (planner_task.c:401-406). */
    const uint64_t deadline = tick_ms + period * planner_cycle_wait_periods(&s_cycle);
    const uint64_t now_after = s_now_ms;
    return (deadline > now_after) ? deadline : now_after + period;
}

/* ========================================================================== */
/* main                                                                       */
/* ========================================================================== */

int main(void)
{
    /* Keep the protocol stream private: firmware modules printf on the host. */
    const int proto_fd = dup(STDOUT_FILENO);
    if (proto_fd < 0 || dup2(STDERR_FILENO, STDOUT_FILENO) < 0) {
        die(5, "cannot set up stdout: %s", strerror(errno));
    }
    s_out = fdopen(proto_fd, "w");
    if (!s_out) {
        die(5, "cannot open protocol stream: %s", strerror(errno));
    }

    read_setup();

    /* Firmware init order: main.c init_hierarchical_ai() (goal_state, then the
     * speech gates, then plan_budget and plan_activity). */
    s_now_ms = 0;
    twin_gate_set_boot(s_cfg.attended_boot);
    gemini_gate_init(); /* main.c app_main(), after nvs_flash_init() */
    goal_state_set_clock_override(esp_timer_get_time);
    if (goal_state_init() != ESP_OK) {
        die(5, "goal_state_init failed");
    }
    dialogue_style_seed(s_cfg.seed); /* voice_persona.c seeds it from esp_random() */
    speech_budget_init();
    attention_init(); /* ADR-043 */
    scene_change_init();
    ambient_audio_init();
    plan_budget_init();
    if (s_cfg.max_requests >= 0 || s_cfg.max_tokens >= 0) {
        uint32_t max_req = 0, max_tok = 0;
        plan_budget_get(&max_req, &max_tok);
        plan_budget_configure(s_cfg.max_requests >= 0 ? (uint32_t)s_cfg.max_requests : max_req,
                              s_cfg.max_tokens >= 0 ? (uint32_t)s_cfg.max_tokens : max_tok);
    }
    plan_activity_init(s_cfg.period_ms);
    note_gate_init();
    /* The voice-turn backstop, then the listener's state as
     * ambient_listener_start() sets it up (main.c init_hierarchical_ai()). */
    voice_budget_init();
    voice_history_reset();
    speech_trigger_init();
    ambient_listener_core_init(&s_listener);
    voice_preroll_init(&s_preroll, s_preroll_buf, VOICE_PREROLL_SAMPLES);
    alarm_detect_init(&s_alarm);
    sound_event_core_init(&s_sound);
    sound_event_core_set_mode(&s_sound, s_cfg.sound_events);
    /* feature_flags_init(): the Kconfig default (off) until a flag event. */
    toy_greet_set_mode(TOY_MODE_OFF, TOY_SOURCE_DEFAULT);
    toy_recall_init(&s_toy_recall, TOY_COOLDOWN_MS_DEFAULT);

    /* The executor: motors and servos from init_hardware(), then
     * reactive_controller_init() (main.c:2396), which planner_task_init()
     * follows. Its first tick is at t = 0. */
    const char *const exec_failed = twin_exec_init(s_cfg.seed, s_cfg.head, s_cfg.cliff);
    if (exec_failed != NULL) {
        die(5, "%s failed", exec_failed);
    }

    twin_pcm_room(s_cfg.seed, s_room_pcm, AMBIENT_FRAME_SAMPLES);
    ambient_fingerprint_from_pcm(s_room_pcm, AMBIENT_FRAME_SAMPLES, &s_room_fp);

    uint64_t next_tick = 0;
    while (next_tick < s_cfg.duration_ms) {
        advance_to(next_tick);
        next_tick = planner_tick(next_tick);
    }
    advance_to(s_cfg.duration_ms);
    emit("{\"t\":\"done\",\"at_ms\":%llu}", (unsigned long long)s_now_ms);
    fclose(s_out);
    return 0;
}
