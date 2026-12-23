/**
 * @file ambient_listener.c
 * @brief Continuous PDM capture feeding the ambient speech gate.
 *
 * See ambient_listener.h for why this is a task rather than an inline call in the
 * planner.
 */

#include "ambient_listener.h"

#include <string.h>

#include "ambient_audio.h"
#include "ambient_listener_core.h"
#include "audio_player.h"
#include "auto_volume.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "gemini_gate.h"
#include "mic_dump.h"
#include "mic_pdm.h"
#include "pin_config.h"
#include "servo_controller.h"
#include "speech_trigger.h"
#include "voice_preroll.h"
#include "voice_turn.h"

/* A frame's stamp can trail its sound by MIC_PDM_BACKLOG_MS (mic_pdm.h), so
 * every hangover that keeps the robot's own noise out of the gate must outlast
 * it, or a frame of that noise reaches the gate after the hangover ends. */
_Static_assert(AMBIENT_PLAYBACK_HANGOVER_MS_DEFAULT > MIC_PDM_BACKLOG_MS,
               "playback hangover must exceed the mic DMA backlog");
_Static_assert(AMBIENT_SERVO_HANGOVER_MS_DEFAULT > MIC_PDM_BACKLOG_MS,
               "servo hangover must exceed the mic DMA backlog");

static const char *TAG = "ambient_listener";

/** Bound on one frame's DMA wait. Deliberately not portMAX_DELAY: mic_pdm_read()
 *  takes MILLISECONDS, and portMAX_DELAY in a millisecond parameter is ~72 minutes
 *  at CONFIG_FREERTOS_HZ=1000, not "forever" — a wedged channel would then look
 *  like a hang rather than an error. Generous relative to the 64 ms frame so a
 *  timeout means something is genuinely wrong. */
#define LISTENER_READ_TIMEOUT_MS 1000

/** Bound on acquiring the mic. A voice turn holds the lock for its whole recording
 *  window (seconds), so this must comfortably exceed the longest such window;
 *  failing to get the lock is normal, not an error, and simply skips a frame. */
#define LISTENER_LOCK_TIMEOUT_MS 12000

/** Frame buffer at file scope, not on the task stack: 1024 int16 is 2 KB, which is
 *  half of AMBIENT_LISTENER_TASK_STACK_SIZE. Single-reader by construction (only
 *  this task touches it), so it needs no lock of its own. */
static EXT_RAM_BSS_ATTR int16_t s_frame[AMBIENT_FRAME_SAMPLES];

/** The pre-roll for hands-free voice turns (issue #616). Storage is PSRAM —
 *  1.5 s is 48 kB, far too much for internal RAM — allocated at start. Guarded
 *  by the microphone lock: offered here and taken by a voice turn only while
 *  holding it. */
static voice_preroll_t s_preroll;

static volatile bool s_running;

/** The per-frame state (ambient_listener_core.h): playback and cue anchors,
 *  VAD cooldown, the counters and level the accessors below report. Written
 *  only by the listener task; read by the `mic` command, word-sized fields. */
static ambient_listener_core_t s_core;

static inline uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/** The robot's own noise sources, for the capture task's stamps. */
static void probe_noise(mic_stamp_t *stamp)
{
    stamp->playing = audio_player_is_active();
    stamp->cue = voice_turn_cue_active();
    stamp->servo_ms = servo_last_move_ms();
}

static esp_err_t request_vad(void *ctx)
{
    (void)ctx;
    return voice_turn_request_vad();
}

static void ambient_listener_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "Ambient listener running (%d Hz, %d-sample frames, core %d)", MIC_SAMPLE_RATE_HZ,
             AMBIENT_FRAME_SAMPLES, AMBIENT_LISTENER_TASK_CORE);

    for (;;) {
        /* The mic lock is free here. After a stall the ring hands over frame
         * after frame without blocking, so this tick is what lets a waiting
         * voice turn take the lock, and what leaves IDLE1 a slot. The ring
         * absorbs it. */
        vTaskDelay(1);

        /* Skipping a frame because a voice turn owns the mic is expected traffic,
         * not a fault — hence LOGD and no counter of its own. */
        if (mic_pdm_lock(LISTENER_LOCK_TIMEOUT_MS) != ESP_OK) {
            ESP_LOGD(TAG, "mic busy, skipping frame");
            continue;
        }

        size_t got = 0;
        mic_stamp_t stamp;
        const esp_err_t err = mic_pdm_read_stamped(s_frame, AMBIENT_FRAME_SAMPLES, &got, &stamp,
                                                   LISTENER_READ_TIMEOUT_MS);
        const bool read_ok = err == ESP_OK && got != 0;

        /* The frame's own time and noise, not the present's: it may have waited
         * in the ring (mic_pdm.h). A failed read has neither.
         *
         * Offered to the pre-roll while the lock is still held, so a voice
         * turn that takes the lock next finds the pre-roll complete and the next
         * samples directly after its last one. */
        const uint32_t t = read_ok ? stamp.end_ms : now_ms();
        const ambient_listener_frame_in_t in = {
            .now_ms = t,
            .read_ok = read_ok,
            .playback_active = read_ok ? stamp.playing : audio_player_is_active(),
            .cue_active = read_ok ? stamp.cue : voice_turn_cue_active(),
            .servo_last_move_ms = read_ok ? stamp.servo_ms : servo_last_move_ms(),
        };
        const ambient_listener_verdict_t verdict =
            ambient_listener_core_screen(&s_core, &in, s_frame, got, &s_preroll);
        mic_pdm_unlock();

        if (verdict == AMBIENT_LISTENER_READ_FAILED) {
            ESP_LOGW(TAG, "mic read failed: %s (%u samples)", esp_err_to_name(err), (unsigned)got);
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        if (verdict != AMBIENT_LISTENER_TO_GATE) {
            continue;
        }

        const ambient_listener_heard_t heard =
            ambient_listener_core_hear(&s_core, s_frame, got, NULL, t);
        auto_volume_note(heard.floor_db, t);

        /* Per-frame logging is DEBUG only: this loop runs at ~15 Hz and an INFO
         * line per frame would bury every other message in the monitor. The
         * tunable values ride the planner's 15 s line instead. */
        ESP_LOGD(TAG, "frame: %u samples, loud %u, shape %u, voice band %u%%, run %u ms",
                 (unsigned)got, ambient_audio_loud_score(t), ambient_audio_shape_score(t),
                 (unsigned)speech_trigger_last_share_pct(), (unsigned)speech_trigger_run_ms());

        mic_dump_maybe(s_frame, got);

        /* Hands-free voice engagement auto-trigger (VAD): speech-shaped audio
         * sustained (speech_trigger.h, issue #617), VAD on, no turn running,
         * nothing playing, the cooldown passed and the attended window open
         * (ambient_listener_core.h).
         * Above the cooldowns sit the hands-free ration and the spend ceiling
         * (voice_budget.h, issue #623), enforced inside voice_turn_request_vad(). */
        const ambient_listener_vad_in_t vin = {
            .now_ms = t,
            .speech = heard.speech,
            .vad_enabled = heard.speech && voice_turn_get_vad(),
            .voice_busy = heard.speech && voice_turn_is_busy(),
            /* Now, not the frame's: a turn cannot start over a reply. */
            .playback_active = heard.speech && audio_player_is_active(),
            .in_conversation = heard.speech && voice_turn_in_conversation(),
            .gate_open = heard.speech && gemini_gate_is_open(),
        };
        const ambient_listener_vad_t vad =
            ambient_listener_core_vad(&s_core, &vin, request_vad, NULL);
        if (vad.verdict == AMBIENT_LISTENER_VAD_TRIGGERED) {
            ESP_LOGI(TAG, "VAD auto-trigger (speech %u ms, voice band %u%%, +%d dB, in_conv=%d)",
                     (unsigned)vad.run_ms, (unsigned)vad.share_pct,
                     (int)(heard.level_db - heard.floor_db), (int)vin.in_conversation);
        } else if (vad.verdict == AMBIENT_LISTENER_VAD_RATIONED) {
            /* DEBUG: in a rationed room this recurs every 10 s, and `voice` has
             * the totals. */
            ESP_LOGD(TAG, "VAD trigger refused by the voice-turn budget");
        } else if (vad.verdict == AMBIENT_LISTENER_VAD_GATE_CLOSED) {
            /* DEBUG for the same reason; `gemini` shows the window. */
            ESP_LOGD(TAG, "VAD trigger skipped: outside the attended window");
        }
    }
}

esp_err_t ambient_listener_start(void)
{
    if (s_running) {
        return ESP_OK;
    }
    if (!mic_pdm_is_ready()) {
        ESP_LOGW(TAG, "PDM microphone not ready — ambient gate will never report novelty");
        return ESP_ERR_INVALID_STATE;
    }

    speech_trigger_init();
    mic_pdm_set_probe(probe_noise);

    /* Non-fatal like everything else on this path: without the ring a
     * hands-free turn simply starts at the cue, as it did before issue #616. */
    int16_t *preroll = heap_caps_malloc(VOICE_PREROLL_SAMPLES * sizeof(int16_t),
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!preroll) {
        ESP_LOGW(TAG, "no PSRAM for the %u-sample pre-roll — VAD turns start at the cue",
                 (unsigned)VOICE_PREROLL_SAMPLES);
    }
    voice_preroll_init(&s_preroll, preroll, preroll ? VOICE_PREROLL_SAMPLES : 0);

    const BaseType_t ok = xTaskCreatePinnedToCore(
        ambient_listener_task, "ambient_listener", AMBIENT_LISTENER_TASK_STACK_SIZE, NULL,
        AMBIENT_LISTENER_TASK_PRIORITY, NULL, AMBIENT_LISTENER_TASK_CORE);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "failed to create ambient listener task");
        /* A retry would allocate the ring again, so release this one. */
        voice_preroll_init(&s_preroll, NULL, 0);
        heap_caps_free(preroll);
        return ESP_ERR_NO_MEM;
    }
    s_running = true;
    return ESP_OK;
}

bool ambient_listener_is_running(void)
{
    return s_running;
}

int16_t ambient_listener_level_db(void)
{
    return s_core.level_db;
}

uint32_t ambient_listener_last_accept_ms(void)
{
    return s_core.last_accept_ms;
}

uint32_t ambient_listener_frames_accepted(void)
{
    return s_core.frames_accepted;
}

uint32_t ambient_listener_frames_muted(void)
{
    return s_core.frames_muted;
}

uint32_t ambient_listener_frames_head_muted(void)
{
    return s_core.frames_head_muted;
}

size_t ambient_listener_take_preroll(int16_t *dst, size_t max)
{
    return voice_preroll_take(&s_preroll, dst, max);
}
