/**
 * @file sound_event_core.h
 * @brief What Teuvo may do about a sound he recognised (ADR-045).
 *
 * In: which microphone frames were fit to be judged, a classifier's score per
 * class for each 0.96 s window, and the alarm detector's edges. Out: events,
 * and four things the rest of the firmware can ask for: hold the wheels, keep
 * the planner quiet, offer no drive, wake the planner.
 *
 * Limits held here:
 *   - A window with one unfit frame is BLIND, and a blind window never yields
 *     an event or counts as silence.
 *   - The worst a class can do is stop the wheels, or withhold speech and
 *     driving, for a fixed time. None starts a conversation, moves the robot
 *     or opens the attended window.
 *   - In SHADOW an event is reported and nothing is held or withheld.
 *   - The alarm ignores the mode: no flag turns it off (ADR-042).
 *   - A flag can only lower the threshold of a class that stops the wheels.
 *
 * Every threshold is a placeholder until shadow mode has run at home.
 *
 * Pure C, no ESP-IDF, no lock: one task writes. Not called by the firmware
 * yet; the behaviour twin runs it.
 */
#ifndef SOUND_EVENT_CORE_H
#define SOUND_EVENT_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "alarm_detect_core.h"
#include "ambient_listener_core.h"

/** The model's classes. "Other" has no entry: it asks for nothing. */
typedef enum {
    SOUND_CRASH = 0,
    SOUND_SCREAM,
    SOUND_CRYING,
    SOUND_LAUGHTER,
    SOUND_CLAPPING,
    SOUND_DOG,
    SOUND_THUMP,
    SOUND_EVENT_CLASSES,              /**< the classes above can become events */
    SOUND_SELF = SOUND_EVENT_CLASSES, /**< his own motors, servos and speaker */
    SOUND_SCORES,                     /**< length of a score array */
} sound_class_t;

typedef enum {
    SOUND_MODE_OFF = 0,
    SOUND_MODE_SHADOW,
    SOUND_MODE_ON,
} sound_mode_t;

/** What an event asks for. */
#define SOUND_ACT_HOLD_WHEELS (1u << 0) /**< SOUND_CRASH_HOLD_MS */
#define SOUND_ACT_QUIET (1u << 1)       /**< no planner speech for the quiet time */
#define SOUND_ACT_NO_DRIVE (1u << 2)    /**< no drive offered for the quiet time */
#define SOUND_ACT_WAKE (1u << 3)        /**< plan_activity_wake(), and evidence for `speak` */

/** Frames of 64 ms in a window: the model's 0.96 s. */
#define SOUND_WINDOW_FRAMES 15u
/** Frames this soon after the wheels last had power are unfit for the model. */
#define SOUND_WHEEL_HANGOVER_MS 500u
/** Score (permille) at which a window is his own noise. */
#define SOUND_SELF_THRESHOLD 500u
/** Scores older than this are forgotten: a run of blind windows must not join
 *  two unrelated sounds into one event. */
#define SOUND_HISTORY_MAX_GAP_MS 10000u

/** Wheels held after a crash or a scream. */
#define SOUND_CRASH_HOLD_MS 5000u
/** Wheels held after each alarm pulse. Longer than T4's 5 s pause plus its
 *  pulses, so the hold does not lapse between groups. */
#define SOUND_ALARM_HOLD_MS 10000u
/** Speech withheld after crying or a scream. */
#define SOUND_QUIET_S_DEFAULT 300u

/** Which consumers a microphone frame is fit for. */
typedef struct {
    bool model;
    bool alarm;
} sound_frame_fit_t;

/**
 * Judge one frame by the listener's verdict and the wheels.
 *
 * The model takes only frames free of all of his own noise. The alarm detector
 * also takes frames under a head move or driving: the idle gaze moves the head
 * every 3-8 s, so a rhythm that needs 4.5 s of unbroken listening would seldom
 * be heard whole without them, and both noises are broadband where an alarm is
 * one tone. His speaker and the start cue make tones, so neither takes those.
 *
 * @param last_wheel_ms When a wheel last had power; 0 means long ago.
 */
sound_frame_fit_t sound_frame_fit(ambient_listener_verdict_t verdict, uint32_t now_ms,
                                  uint32_t last_wheel_ms);

typedef enum {
    SOUND_WINDOW_OPEN = 0, /**< not complete yet */
    SOUND_WINDOW_LISTENING,
    SOUND_WINDOW_BLIND,
} sound_window_verdict_t;

/** The window being filled. Zero-initialise. */
typedef struct {
    uint32_t frames;
    bool blind;
    bool have_last;
    uint32_t last_end_ms;
} sound_window_t;

/**
 * Add one 64 ms frame by its end stamp. Frames the listener never read (a
 * voice turn held the microphone, or the ring overran) show as a jump in the
 * stamps: the window in progress is dropped and returned as BLIND, and this
 * frame opens the next.
 */
sound_window_verdict_t sound_window_note(sound_window_t *w, bool fit, uint32_t end_ms);

typedef struct {
    sound_mode_t mode;
    uint16_t threshold[SOUND_EVENT_CLASSES]; /**< permille; set through _set_threshold() */
    uint16_t cooldown_s[SOUND_EVENT_CLASSES];
    uint16_t quiet_s;
} sound_event_config_t;

typedef struct {
    bool on;
    uint32_t since_ms;
    uint32_t for_ms;
} sound_timer_t;

typedef struct {
    sound_event_config_t cfg;
    uint8_t hits[SOUND_EVENT_CLASSES]; /**< bit 0: the latest LISTENING window */
    sound_timer_t cooldown[SOUND_EVENT_CLASSES];
    bool heard_any;
    uint32_t last_listening_ms;
    bool alarm;
    sound_timer_t hold;
    sound_timer_t alarm_hold;
    sound_timer_t quiet;
    sound_timer_t no_drive;
    uint32_t fired[SOUND_EVENT_CLASSES];
    uint32_t self_windows;
    uint32_t blind_windows;
} sound_event_core_t;

typedef struct {
    sound_class_t cls;
    uint16_t score; /**< permille, in the window that fired it */
    uint32_t acts;  /**< SOUND_ACT_*; 0 in SHADOW and for a class that only informs */
} sound_event_t;

/** Mode SHADOW, and every threshold, cooldown and time at its default. */
void sound_event_core_init(sound_event_core_t *s);

/** Changing the mode forgets the scores. Leaving ON also releases what the
 *  model's events asked for; an alarm's hold stays. */
void sound_event_core_set_mode(sound_event_core_t *s, sound_mode_t mode);

/**
 * Set a class's threshold, clamped to 1..1000 permille. For a class that stops
 * the wheels (crash, scream) a value above the default is lowered to the
 * default, so a flag can make the stop more eager and never less.
 * @return the value now in force.
 */
uint16_t sound_event_core_set_threshold(sound_event_core_t *s, sound_class_t cls,
                                        uint32_t permille);

/**
 * Take one finished window.
 *
 * @param verdict LISTENING or BLIND, from sound_window_note().
 * @param scores  SOUND_SCORES permille values; not read for a BLIND window.
 * @param out     Room for SOUND_EVENT_CLASSES events.
 * @return events written.
 */
size_t sound_event_core_window(sound_event_core_t *s, sound_window_verdict_t verdict,
                               const uint16_t *scores, uint32_t now_ms, sound_event_t *out);

/** Take the alarm detector's edge for a frame. */
void sound_event_core_alarm(sound_event_core_t *s, alarm_edge_t edge, uint32_t now_ms);

/** Expire timers. Call once per frame, so that none is still set when the
 *  millisecond clock comes round again on day 49. */
void sound_event_core_tick(sound_event_core_t *s, uint32_t now_ms);

/** The wheels must not turn: an alarm, a crash or a scream. */
bool sound_event_core_wheels_held(const sound_event_core_t *s, uint32_t now_ms);
/** The planner may not speak or greet: an alarm episode, a scream or crying. */
bool sound_event_core_speech_withheld(const sound_event_core_t *s, uint32_t now_ms);
/** The planner may not be offered `drive`: crying. */
bool sound_event_core_drive_withheld(const sound_event_core_t *s, uint32_t now_ms);

/** "crash", "scream", "crying", "laughter", "clapping", "dog", "thump",
 *  "self", or "?". */
const char *sound_class_name(sound_class_t cls);

#endif /* SOUND_EVENT_CORE_H */
