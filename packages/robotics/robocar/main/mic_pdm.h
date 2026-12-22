/**
 * @file mic_pdm.h
 * @brief The onboard PDM microphone, as a thin I2S0 RX channel and nothing else.
 *
 * What this file is
 * -----------------
 * The camera.c of the audio input path: it owns a piece of hardware, hands out
 * buffers of samples, and performs no analysis whatsoever.  Deciding what a
 * frame of PCM *means* — is the room louder, has its shape changed, is that a
 * human talking — belongs to the modules above, which are pure and host-tested.
 * Nothing here computes a level, a threshold or a verdict.
 *
 * Why the allocation is subtle
 * ----------------------------
 * On the ESP32-S3, PDM RX exists ONLY on I2S0 (esp_driver_i2s/i2s_pdm.c rejects
 * any other controller outright), and audio_player.c has already taken I2S0 for
 * the MAX98357A at 24 kHz.  The mic and the amplifier therefore have no choice
 * but to share controller 0.  That is fine — ESP32-S3 is SOC_I2S_HW_VERSION_2,
 * so TX and RX have independent clock dividers and 24 kHz out / 16 kHz in
 * coexist happily — but ONLY as long as the driver does not decide the
 * controller is in full-duplex mode.  The full reasoning, and the one-line
 * "simplification" that would break it, lives at the allocation site in
 * mic_pdm.c.  Read it before touching channel setup.
 *
 * Single reader, enforced by a mutex
 * ----------------------------------
 * Two callers want this microphone and they must never interleave on one
 * channel:
 *
 *   - the ambient listener, which takes short frames continuously to watch the
 *     room, and
 *   - a voice turn, which needs several uninterrupted seconds of speech.
 *
 * Both go through mic_pdm_lock() / mic_pdm_unlock().  The listener takes the
 * lock per frame; a voice turn holds it for the whole recording window.  That
 * ordering is deliberate on both sides: a recording is never punctured by the
 * listener's reads, and — just as importantly — the listener's noise floor does
 * not learn from a conversation it was excluded from.
 *
 * A capture task fills a ring; readers take from the ring
 * -------------------------------------------------------
 * The readers run at priority 3 on core 1, under the TTS fetch and the Live
 * WebSocket (4), which hold the core for seconds of software TLS. Reading the
 * DMA directly, they lost whatever arrived past its 256 ms: about 13 % of the
 * idle listener's audio, and the words that opened a Live session (#1346). So a
 * task above those (MIC_CAPTURE_TASK_PRIORITY) moves each DMA buffer into
 * MIC_PDM_RING_MS of PSRAM, and mic_pdm_read() takes from there. It copies 1 kB
 * every 32 ms and otherwise sleeps, so its priority costs the others nothing.
 *
 * There is one read position. Whoever holds the lock continues where the last
 * holder stopped, with no gap.
 *
 * A frame can be seconds old: use its stamp
 * -----------------------------------------
 * After a stall a reader works through the ring faster than real time, so the
 * frame in hand describes a moment up to MIC_PDM_RING_MS ago. Testing
 * audio_player_is_active() at that point tests NOW against samples from THEN,
 * and the robot hears its own voice. mic_pdm_read_stamped() returns when the
 * samples were captured and what the robot's noise sources were doing at that
 * moment (mic_stamp_t); decisions about a frame use that.
 *
 * The stamp itself can trail the sound by the DMA depth, MIC_PDM_BACKLOG_MS,
 * if the capture task was held up. Every hangover has to exceed that.
 *
 * There is no hardware help available
 * -----------------------------------
 * SOC_I2S_SUPPORTS_PDM_RX_HP_FILTER is not defined for the ESP32-S3, so the
 * slot config has no high-pass filter, no cut-off, and no `amplify_num`.  DC
 * removal and any gain stage are software problems for the layers above; there
 * is no register to reach for if the amplitude comes back short.
 */

#ifndef MIC_PDM_H
#define MIC_PDM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "mic_ring_core.h"
#include "pin_config.h"  // MIC_PDM_CLK_PIN / MIC_PDM_DATA_PIN / MIC_SAMPLE_RATE_HZ

#ifdef __cplusplus
extern "C" {
#endif

/** RX DMA depth as time at MIC_SAMPLE_RATE_HZ: how long the capture task can be
 *  held up before audio is lost, and how late a stamp can be. */
#define MIC_PDM_BACKLOG_MS 256

/** How far a reader can fall behind before audio is lost. Covers the TLS
 *  handshakes and stream decodes that starve priority 3 (over 5 s measured) and
 *  a Live describe_view, which holds the reading task for one HTTP request.
 *  256 kB of PSRAM. */
#define MIC_PDM_RING_MS 8192

/** Above the TLS tasks (4), the audio player and the camera (5). The stack is
 *  in PSRAM, so the task must never touch flash or NVS. */
#define MIC_CAPTURE_TASK_STACK_SIZE 4096
#define MIC_CAPTURE_TASK_PRIORITY 6
#define MIC_CAPTURE_TASK_CORE 1

/** Fills in a stamp's playing, cue and servo_ms. Runs on the capture task for
 *  every chunk: it must only read state, never wait. */
typedef void (*mic_pdm_probe_fn)(mic_stamp_t *stamp);

/**
 * @brief Start the I2S0 PDM RX channel, the ring and the capture task.
 *
 * Safe to call after audio_player_init(); the order of the two does not matter,
 * because each allocates its own direction on the shared controller.
 *
 * Non-fatal by convention in this firmware: a failure here must leave the robot
 * driving, talking and reachable on the console.  Callers should log and carry
 * on rather than ESP_ERROR_CHECK.
 */
esp_err_t mic_pdm_init(void);

/** True once the RX channel exists and is enabled. */
bool mic_pdm_is_ready(void);

/** DMA buffers dropped since boot because the capture task did not take them in
 *  time. */
uint32_t mic_pdm_overflows(void);

/** Audio overwritten in the ring since boot before a reader got to it, in ms. */
uint32_t mic_pdm_lost_ms(void);

/** Install the source of the stamps' noise flags. Without one, frames are
 *  stamped as captured in silence. */
void mic_pdm_set_probe(mic_pdm_probe_fn probe);

/**
 * @brief Take exclusive use of the microphone.
 *
 * @param timeout_ms  Bound on the wait.  A listener should pass something short
 *                    and simply skip its frame on failure — a voice turn is in
 *                    progress and its samples are the ones that matter.
 * @return ESP_OK, ESP_ERR_TIMEOUT, or ESP_ERR_INVALID_STATE before init.
 */
esp_err_t mic_pdm_lock(uint32_t timeout_ms);

/** Release the microphone.  Only the holder may call this. */
void mic_pdm_unlock(void);

/**
 * @brief Read @p max_samples 16-bit mono samples, waiting for them as needed.
 *
 * The caller must hold the lock. @p out_samples is the count delivered; it is
 * short only when the call fails.
 *
 * @param stamp       Overwritten with when the samples were captured and which
 *                    noise overlapped any of them. May be NULL.
 * @param timeout_ms  Bound on the wait for each 32 ms of audio, not on the whole
 *                    read. ESP_ERR_TIMEOUT means the microphone stopped
 *                    delivering.
 */
esp_err_t mic_pdm_read_stamped(int16_t *dst, size_t max_samples, size_t *out_samples,
                               mic_stamp_t *stamp, uint32_t timeout_ms);

/** mic_pdm_read_stamped() for a caller with no use for the stamp. */
esp_err_t mic_pdm_read(int16_t *dst, size_t max_samples, size_t *out_samples, uint32_t timeout_ms);

/**
 * @brief Skip everything captured so far, so the next read starts now.
 *
 * Up to one chunk (32 ms) still in the DMA can follow. The caller must hold the
 * lock.
 */
void mic_pdm_flush(void);

#ifdef __cplusplus
}
#endif

#endif  // MIC_PDM_H
