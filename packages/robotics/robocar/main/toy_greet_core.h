/**
 * @file toy_greet_core.h
 * @brief Toy greetings (issue #1380): the mode, the cooldown ring, the reply
 *        screen and the two-speaker transcript, with no ESP-IDF dependency.
 *
 * When the `toy-greetings` flag is not `off`, a planner request that may
 * speak also declares `greet_toy` (gemini_tools_core.c). The model fills it in
 * the same reply as the movement, so a greeting costs no extra request:
 *
 * - `greet`: the robot says one line to the toy.
 * - `banter`: the same line, then the toy's imagined reply in a second voice
 *   and the robot's answer, as one multi-speaker TTS clip.
 *
 * What the firmware decides, not the model: whether the tool is offered (the
 * mode and the speech gates), whether this toy was greeted within the cooldown
 * (toy_recall_t, by name or by rough position), and whether a person spoke
 * during the request (planner_cycle_person_spoke()). No reflex, motor path or
 * budget fuse reads the mode (ADR-042).
 *
 * Compiled unmodified by test/test_toy_greet_core.c and the behaviour twin.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "goal_state.h"

#ifdef __cplusplus
extern "C" {
#endif

/** The `toy-greetings` flag's variants. */
typedef enum {
    TOY_MODE_OFF = 0,
    TOY_MODE_GREET,
    TOY_MODE_BANTER,
    TOY_MODE_COUNT,
} toy_mode_t;

/** Where the running mode came from, for `flags` and `toys`. */
typedef enum {
    TOY_SOURCE_DEFAULT = 0, /**< Kconfig, no flag value seen */
    TOY_SOURCE_CACHE,       /**< the OFREP client's NVS cache */
    TOY_SOURCE_REMOTE,      /**< evaluated by flagd this boot */
    TOY_SOURCE_CONSOLE,     /**< `toys off|greet|banter` */
} toy_source_t;

/** Longest toy description kept, excluding the NUL ("red plush bear"). */
#define TOY_NAME_MAX 40
/** Longest greeting line kept, excluding the NUL. */
#define TOY_LINE_MAX 200
/** Longest toy reply or robot answer kept, excluding the NUL. */
#define TOY_REPLY_MAX 120
/** Toys remembered for the cooldown. */
#define TOY_RECALL_N 6
/** Two boxes at the same pose whose centres are within this distance on both
 *  axes (0..1000 frame units) are taken for the same toy. */
#define TOY_NEAR 150
/** Default per-toy cooldown (CONFIG_ROBOCAR_TOY_COOLDOWN_S overrides). */
#define TOY_COOLDOWN_MS_DEFAULT (10u * 60u * 1000u)
/** Room for toy_recall_list(), including the NUL. */
#define TOY_RECENT_LIST_MAX 200
/** The toy's speaker label in a banter transcript. */
#define TOY_SPEAKER "Toy"

/** "off", "greet" or "banter"; "off" for anything else. */
const char *toy_mode_name(toy_mode_t mode);

/** Parse a flag value or console word. False (and @p out untouched) for
 *  anything but the three names. */
bool toy_mode_from_name(const char *name, toy_mode_t *out);

/** "default", "cache", "remote" or "console". */
const char *toy_source_name(toy_source_t source);

/** The running mode. Written by the flag consumer and the console, read by
 *  the planner at each request; a single word, so no lock. */
void toy_greet_set_mode(toy_mode_t mode, toy_source_t source);
toy_mode_t toy_greet_mode(void);
toy_source_t toy_greet_source(void);

/** What one planner request offers: the flag's mode at the request and the
 *  toys still in their cooldown (toy_recall_list()). */
typedef struct {
    toy_mode_t mode;
    char recent[TOY_RECENT_LIST_MAX];
} toy_offer_t;

/** A `greet_toy` call as parsed from a planner reply (gemini_parse.c). */
typedef struct {
    bool present;    /**< the reply carried a greet_toy call */
    bool has_box;    /**< box is four integers 0..1000 with min < max */
    uint16_t box[4]; /**< ymin, xmin, ymax, xmax */
    char toy[TOY_NAME_MAX + 1];
    char line[TOY_LINE_MAX + 1];
    char toy_reply[TOY_REPLY_MAX + 1]; /**< banter only */
    char answer[TOY_REPLY_MAX + 1];    /**< banter only */
    /** The mode the request offered greet_toy under: OFF when it was not
     *  declared. Set by the caller of the parse, not by the parse. */
    toy_mode_t offered;
} toy_call_t;

/** Zero @p c (offered OFF). */
void toy_call_clear(toy_call_t *c);

/** True when @p box is four values 0..1000 with ymin < ymax and xmin < xmax. */
bool toy_box_valid(const int box[4]);

/** One remembered greeting. */
typedef struct {
    bool used;
    char toy[TOY_NAME_MAX + 1];
    uint16_t cx, cy; /**< box centre, 0..1000 */
    uint8_t pose;    /**< scene_pose_t of the frame; SCENE_POSE_NONE: unknown */
    uint32_t at_ms;
} toy_seen_t;

/** The toys greeted recently, oldest overwritten first. */
typedef struct {
    toy_seen_t seen[TOY_RECALL_N];
    uint32_t cooldown_ms;
    uint32_t next; /**< slot the next note takes when none has expired */
} toy_recall_t;

void toy_recall_init(toy_recall_t *r, uint32_t cooldown_ms);

/**
 * True when a toy greeted within the cooldown matches: the same description
 * (ASCII case and surrounding spaces ignored), or a box centre within TOY_NEAR
 * on both axes in a frame taken at the same known @p pose.
 */
bool toy_recall_recent(const toy_recall_t *r, const char *toy, const uint16_t box[4], uint8_t pose,
                       uint32_t now_ms);

/** Remember a greeting. Takes an expired or unused slot, else the oldest. */
void toy_recall_note(toy_recall_t *r, const char *toy, const uint16_t box[4], uint8_t pose,
                     uint32_t now_ms);

/** The descriptions greeted within the cooldown, newest first, joined with
 *  "; ", whole names only. @return the length written ("" when none). */
size_t toy_recall_list(const toy_recall_t *r, uint32_t now_ms, char *out, size_t cap);

/** What the planner does with a reply's greet_toy call. */
typedef enum {
    TOY_VERDICT_NONE = 0,    /**< no call */
    TOY_VERDICT_NOT_OFFERED, /**< a call on a request that did not declare it: dropped */
    TOY_VERDICT_INVALID,     /**< no description, no line or no usable box: dropped */
    TOY_VERDICT_RECENT,      /**< this toy was greeted within the cooldown: dropped */
    TOY_VERDICT_GREET,       /**< speak the line */
    TOY_VERDICT_BANTER,      /**< speak line, toy_reply and answer in two voices */
} toy_verdict_t;

const char *toy_verdict_name(toy_verdict_t v);

/**
 * Screen @p c against what its request offered and the cooldown ring. A
 * banter offer whose reply lacks toy_reply or answer is spoken as a greeting.
 * Whether a person spoke during the request is the caller's second check
 * (planner_cycle_person_spoke()).
 */
toy_verdict_t toy_greet_screen(const toy_call_t *c, const toy_recall_t *r, uint8_t pose,
                               uint32_t now_ms);

/**
 * The banter transcript, one speaker turn per line:
 *   "<robot>: <line>\n" TOY_SPEAKER ": <toy_reply>\n<robot>: <answer>"
 * @return its length, or 0 when it does not fit @p cap (the caller then speaks
 *         the line alone) or a part is missing.
 */
size_t toy_greet_dialogue(const char *robot, const toy_call_t *c, char *out, size_t cap);

/** The toy's preferred voice at boot (CONFIG_ROBOCAR_TOY_VOICE and the
 *  `toy-voice` flag override it). */
#define TOY_VOICE_DEFAULT "Puck"

/** True when @p name is one of Gemini TTS's prebuilt voices (exact case). */
bool toy_greet_voice_known(const char *name);

/** Set the voice the toy prefers. False, and no change, when @p name is not a
 *  prebuilt voice. Safe from any task: stored as an index. */
bool toy_greet_set_toy_voice(const char *name);

/** The prebuilt voice the toy speaks in: the preferred one, but never the
 *  robot's own (then Leda, or Puck when the preference is Leda). */
const char *toy_greet_toy_voice(const char *robot_voice);

/** Turn @p g into a look-only track goal at the toy's box (max_speed_pct 0):
 *  the head aims at it and the wheels are not asked to drive. */
void toy_greet_look_goal(const toy_call_t *c, goal_t *g);

#ifdef __cplusplus
}
#endif
