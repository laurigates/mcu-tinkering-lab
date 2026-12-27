/**
 * @file twin_signals.h
 * @brief Deterministic synthetic sensor data for the behaviour twin.
 *
 * The twin has no camera or microphone fixtures, so it makes the raw data
 * the firmware's own reducers consume: a luma thumbnail for
 * scene_fingerprint_from_luma(), and PCM frames for
 * ambient_fingerprint_from_pcm(), speech_trigger_note() and a voice turn's clip.
 * Everything is a pure function of its inputs, so a run is reproducible bit for
 * bit from the scenario and its seed (PRD-017 FR-2).
 */

#ifndef TWIN_SIGNALS_H
#define TWIN_SIGNALS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** frame_stats_log() decodes a 320x240 frame at JPEG_IMAGE_SCALE_1_8 (frame_dump.c),
 *  and scene_change.h's block grid divides that 40x30 thumbnail exactly. */
#define TWIN_THUMB_W 40
#define TWIN_THUMB_H 30

/** RMS of the background room tone, in LSB (about 40 dB on ambient_audio's scale). */
#define TWIN_ROOM_RMS_LSB 100.0

/**
 * @brief A luma thumbnail that depends only on the scene name.
 *
 * Each 5x5 block gets one luma value drawn from a PRNG seeded by a hash of the
 * name, so the same name always yields the same fingerprint (distance 0) and two
 * different names land tens of luma units apart, far past both scene thresholds.
 */
void twin_scene_luma(const char *scene, uint8_t luma[TWIN_THUMB_W * TWIN_THUMB_H]);

/**
 * @brief One frame of steady room tone (white noise at TWIN_ROOM_RMS_LSB).
 *
 * The same frame is used every time, so the room is perfectly stationary: its
 * level sits on the adaptive floor and its shape never moves, and only scripted
 * sounds produce audio evidence.
 */
void twin_pcm_room(uint32_t seed, int16_t *pcm, size_t n);

/**
 * @brief One frame of a scripted sound: room tone plus a burst @p peak_db above it.
 *
 * @param frame_index  Frame number within the burst; varies the noise per frame.
 */
void twin_pcm_burst(uint32_t seed, uint32_t frame_index, int peak_db, int16_t *pcm, size_t n);

/**
 * @brief One frame of scripted speech: room tone plus a voiced, voice-band
 *        signal @p peak_db above it.
 *
 * Four partials inside speech_trigger.h's 300-3400 Hz band, with phases drawn
 * per frame, so speech_trigger_band_share_pct() reads it as speech-shaped
 * (well above SPEECH_TRIGGER_SHARE_PCT_DEFAULT at +10 dB and more) where
 * twin_pcm_burst()'s white noise reads about 40%.
 *
 * @param frame_index  Frame number within the speech; varies the phases.
 */
void twin_pcm_speech(uint32_t seed, uint32_t frame_index, int peak_db, int16_t *pcm, size_t n);

/*
 * The robot's own noise, added on top of a frame. The levels are estimates of
 * what his microphone hears of him, not measurements: loud enough that a frame
 * the listener should have muted, and did not, reads as an event.
 */
#define TWIN_CUE_PEAK_DB 30     /**< the piezo's start cue            */
#define TWIN_SPEAKER_PEAK_DB 35 /**< his own voice, or a sound clip   */
#define TWIN_SERVO_PEAK_DB 15   /**< a servo turning the head         */

/** @brief Add a steady tone. @p first_sample is the frame's position in time, so
 *         consecutive frames join up. */
void twin_pcm_add_tone(double hz, uint64_t first_sample, int peak_db, int16_t *pcm, size_t n);

/**
 * @brief Add a smoke or CO alarm, sample by sample: a pulse can start or end
 *        inside a frame.
 *
 * @param t4            Four 0.1 s pulses and 5 s, instead of three 0.5 s and 1.5 s.
 * @param square        A square wave (the 520 Hz sounder) instead of a sine.
 * @param first_sample  The frame's position from the alarm's start; negative
 *                      when the alarm starts inside the frame.
 * @param length        The alarm's length in samples; it is cut off there.
 */
void twin_pcm_add_alarm(double hz, bool t4, bool square, int64_t first_sample, int64_t length,
                        int peak_db, int16_t *pcm, size_t n);

/** @brief Add the voiced, voice-band signal twin_pcm_speech() makes. */
void twin_pcm_add_voice(uint32_t seed, uint32_t frame_index, int peak_db, int16_t *pcm, size_t n);

/** @brief Add the broadband noise twin_pcm_burst() makes. */
void twin_pcm_add_noise(uint32_t seed, uint32_t frame_index, int peak_db, int16_t *pcm, size_t n);

#endif /* TWIN_SIGNALS_H */
