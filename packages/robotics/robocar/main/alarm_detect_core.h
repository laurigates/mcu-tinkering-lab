/**
 * @file alarm_detect_core.h
 * @brief Hears a smoke or CO alarm by its tone and its rhythm (ADR-044 §5, ADR-045).
 *
 * Not a model: Goertzel filters look for a single tone in one of two bands,
 * and a state machine per band matches the on/off times against
 *
 *   T3 (smoke): three 0.5 s pulses 0.5 s apart, a 1.5 s pause, repeat
 *   T4 (CO):    four 0.1 s pulses 0.1 s apart, a 5 s pause, repeat
 *
 * An alarm is reported at the end of the first pulse after the pause: 4.5 s
 * after the first pulse began for T3, 5.8 s for T4. A steady tone never
 * matches. An alarm with another rhythm is not heard, whatever its tone.
 *
 * The analysis block is 16 ms, not the listener's 64 ms frame, because a T4
 * pulse and its gap are 100 ms each. A block's filters run only when the block
 * is loud enough to hold an alarm, so a quiet room costs an energy sum.
 *
 * Every limit here is a placeholder until a real alarm has been recorded on
 * the robot (ADR-045, bench). No flag reads or changes any of this.
 *
 * Pure C, no ESP-IDF, no lock: one task feeds it.
 */
#ifndef ALARM_DETECT_CORE_H
#define ALARM_DETECT_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** MIC_SAMPLE_RATE_HZ, restated as ambient_audio.h does. */
#define ALARM_SAMPLE_RATE_HZ 16000u
/** 16 ms; a Goertzel bin is 62.5 Hz wide. */
#define ALARM_BLOCK_SAMPLES 256u
#define ALARM_BLOCK_MS (ALARM_BLOCK_SAMPLES * 1000u / ALARM_SAMPLE_RATE_HZ)

/** The quietest alarm tone taken, in LSB RMS. */
#define ALARM_MIN_TONE_RMS_LSB 64.0f
/** The two strongest neighbouring bins must hold this share of their bank: a
 *  tone puts at least 81 % there, noise spreads over the whole bank. */
#define ALARM_TONE_SHARE_MIN 0.6f
/** ... and this share of everything in the block. Low, because the robot has
 *  to hear an alarm over its own motors. */
#define ALARM_TOTAL_SHARE_MIN 0.1f

/** T3 timing: 0.5 s +- 0.15 s for a pulse and the gap after it, 1.5 s +- 0.3 s. */
#define ALARM_T3_PULSE_MIN_MS 350u
#define ALARM_T3_PULSE_MAX_MS 650u
#define ALARM_T3_PAUSE_MIN_MS 1200u
#define ALARM_T3_PAUSE_MAX_MS 1800u
/** T4 timing: 0.1 s and 5 s. */
#define ALARM_T4_PULSE_MIN_MS 60u
#define ALARM_T4_PULSE_MAX_MS 160u
#define ALARM_T4_PAUSE_MIN_MS 4500u
#define ALARM_T4_PAUSE_MAX_MS 5500u

/** Blocks a change of state must last to count as an edge (32 ms). */
#define ALARM_EDGE_BLOCKS 2u
/** A frame whose stamp is further than this from where the last one ended
 *  leaves a gap, and a gap discards the rhythm heard so far. */
#define ALARM_STAMP_SLACK_MS 32u
/** An episode ends this long after its last pulse. */
#define ALARM_CLEAR_MS 60000u

typedef enum {
    ALARM_BAND_HIGH = 0, /**< 2750-3500 Hz: the usual piezo sounder, about 3.1 kHz */
    ALARM_BAND_LOW,      /**< 437-625 Hz: the 520 Hz square wave for sleeping areas */
    ALARM_BAND_COUNT,
} alarm_band_t;

typedef enum {
    ALARM_PATTERN_NONE = 0,
    ALARM_PATTERN_T3,
    ALARM_PATTERN_T4,
} alarm_pattern_t;

typedef enum {
    ALARM_EDGE_NONE = 0,
    ALARM_EDGE_STARTED, /**< the pattern was recognised: a new episode */
    ALARM_EDGE_PULSE,   /**< another pulse of the running episode */
    ALARM_EDGE_ENDED,   /**< ALARM_CLEAR_MS without a pulse */
} alarm_edge_t;

#define ALARM_HISTORY 5 /* T4: four pulses and the first of the next cycle */

/** One band's rhythm. */
typedef struct {
    bool on;                          /**< the tone is sounding */
    uint32_t len;                     /**< blocks in this state, without `pending` */
    uint32_t pending;                 /**< consecutive blocks that disagree with `on` */
    uint32_t last_off;                /**< blocks of silence before the current pulse */
    uint32_t pulse_ms[ALARM_HISTORY]; /**< oldest first */
    uint32_t gap_ms[ALARM_HISTORY];   /**< silence before each pulse; 0 unknown */
} alarm_rhythm_t;

typedef struct {
    alarm_rhythm_t rhythm[ALARM_BAND_COUNT];
    bool have_last;
    uint32_t last_end_ms;
    bool active;
    alarm_pattern_t pattern; /**< of the running episode, or the last one */
    alarm_band_t band;
    uint32_t last_pulse_ms;
    uint32_t episodes; /**< since boot */
    /** One block without its DC, kept off the listener task's small stack. */
    float block[ALARM_BLOCK_SAMPLES];
} alarm_detect_t;

void alarm_detect_init(alarm_detect_t *d);

/**
 * Feed one microphone frame, stamped with the time it ended. @p n must be a
 * whole number of blocks (AMBIENT_FRAME_SAMPLES is four); any other frame, and
 * a stamp that does not follow the last one, counts as a gap.
 */
alarm_edge_t alarm_detect_note(alarm_detect_t *d, const int16_t *pcm, size_t n, uint32_t end_ms);

/**
 * A frame that was not heard: the robot's own sound, or a failed read. It
 * discards the rhythm heard so far, because the silence between pulses cannot
 * be told from a pulse that was missed. A running episode goes on until
 * ALARM_CLEAR_MS after its last pulse. Returns ENDED or NONE.
 */
alarm_edge_t alarm_detect_gap(alarm_detect_t *d, uint32_t now_ms);

/** "high", "low"; "none", "t3", "t4"; "?" for anything else. */
const char *alarm_band_name(alarm_band_t band);
const char *alarm_pattern_name(alarm_pattern_t pattern);

#endif /* ALARM_DETECT_CORE_H */
