/**
 * @file auto_volume_core.h
 * @brief How loud the robot speaks in the room as it is now (issue #966).
 *
 * The owner sets the volume for a quiet room (`voice-volume-pct`) and a ceiling
 * (`voice-volume-max-pct`). Steady noise raises the volume from the first
 * toward the second. The volume never drops below the owner's setting.
 *
 * Noise is measured against the quietest room heard since boot, not on an
 * absolute scale: nobody has measured what this microphone reads in a quiet
 * room, and a wrong constant would make every room loud or every room quiet. A
 * robot that boots in a noisy room therefore speaks at the owner's setting
 * until it has heard that room go quiet.
 *
 * The input is ambient_audio.h's noise floor. The listener drops the robot's own
 * playback before it gets there, so the voice cannot raise its own volume. The
 * floor is followed at AUTO_VOLUME_SLEW_DB_PER_S, and the volume moves in steps of
 * at least AUTO_VOLUME_STEP_DB, so it does not pump and each step is one log line.
 *
 * Nothing is persisted. Free of FreeRTOS, the clock and logging; auto_volume.c
 * owns those.
 */
#ifndef AUTO_VOLUME_CORE_H
#define AUTO_VOLUME_CORE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Ceiling for the automatic raise, % of full scale. +6 dB over the 30 % default. */
#define AUTO_VOLUME_MAX_PCT_DEFAULT 60

/** How fast the followed floor moves, both ways. A 20 dB louder room is followed
 *  in 40 s; a one-second dropout moves it half a dB. */
#define AUTO_VOLUME_SLEW_DB_PER_S 0.5f

/** Listening time before the quiet reference is trusted. ambient_audio's floor is
 *  seeded by the first frame and climbs 1 dB/s, so an odd first frame needs this
 *  long to be forgotten. */
#define AUTO_VOLUME_SETTLE_MS 60000u

/** Noise over the quiet reference that changes nothing. */
#define AUTO_VOLUME_DEADBAND_DB 6.0f

/** dB of volume per dB of noise past the deadband. */
#define AUTO_VOLUME_SLOPE 0.5f

/** Smallest change of volume, except the return to the owner's setting. */
#define AUTO_VOLUME_STEP_DB 2.0f

/** Longest gap between frames that counts as listening time. The listener hears
 *  nothing while the robot plays or a voice turn holds the microphone. */
#define AUTO_VOLUME_MAX_GAP_MS 1000u

typedef struct {
    uint8_t base_pct; /**< Owner's volume for a quiet room. */
    uint8_t max_pct;  /**< Ceiling for the automatic raise. */
    uint8_t held_pct; /**< Console volume, while @ref held. */
    bool held;        /**< `voice volume <pct>` is in force. */

    bool heard;         /**< A frame has been noted. */
    bool settled;       /**< floor_db and quiet_db are trusted. */
    uint32_t last_ms;   /**< Time of the last noted frame. */
    uint32_t listen_ms; /**< Listening time so far, until settled. */
    float floor_db;     /**< Followed noise floor. */
    float quiet_db;     /**< Lowest followed floor since boot. */
    float lift_db;      /**< Raise in force over base_pct. */
} auto_volume_t;

void auto_volume_core_init(auto_volume_t *s, uint8_t base_pct, uint8_t max_pct);

/** Set the quiet-room volume. The owner's newest word, so it ends a hold. */
void auto_volume_core_set_base(auto_volume_t *s, uint8_t pct);

/** Set the ceiling. It limits only the automatic raise: at or below the base,
 *  the volume stays at the base. */
void auto_volume_core_set_max(auto_volume_t *s, uint8_t pct);

/** Console `voice volume <pct>`: this volume, whatever the room does. */
void auto_volume_core_hold(auto_volume_t *s, uint8_t pct);

/** Console `voice volume auto`: follow the room again. */
void auto_volume_core_release(auto_volume_t *s);

/** Feed ambient_audio's floor (dB over 1 LSB) after an accepted frame. A floor of
 *  0 or less is digital silence, a dead microphone, and is ignored. */
void auto_volume_core_note(auto_volume_t *s, int16_t floor_db, uint32_t now_ms);

/** Volume to play at now, 0-100. A base of 0 stays silent. */
uint8_t auto_volume_core_pct(const auto_volume_t *s);

/** Whole dB of steady noise over the quiet reference; 0 until settled. */
unsigned auto_volume_core_noise_db(const auto_volume_t *s);

#ifdef __cplusplus
}
#endif

#endif /* AUTO_VOLUME_CORE_H */
