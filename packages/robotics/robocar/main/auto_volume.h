/**
 * @file auto_volume.h
 * @brief The robot's volume: owner's setting, console hold, room noise.
 *
 * The one writer of audio_player_set_volume_pct(). The rules are in
 * auto_volume_core.h; this adds the lock (listener, console and flag tasks all
 * call in), the player and a log line for every change with its reason.
 */
#ifndef AUTO_VOLUME_H
#define AUTO_VOLUME_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Flag `voice-volume-pct`: volume in a quiet room. Ends a console hold. */
void auto_volume_set_base(uint8_t pct);

/** Flag `voice-volume-max-pct`, console `voice volume max <pct>`. */
void auto_volume_set_max(uint8_t pct);

/** Console `voice volume <pct>`. */
void auto_volume_hold(uint8_t pct);

/** Console `voice volume auto`. */
void auto_volume_release(void);

/** After each frame the listener accepts: ambient_audio's floor, frame time. */
void auto_volume_note(int16_t floor_db, uint32_t now_ms);

/** The volume lines of `voice` and `voice volume`. */
void auto_volume_print(const char *indent);

#ifdef __cplusplus
}
#endif

#endif /* AUTO_VOLUME_H */
