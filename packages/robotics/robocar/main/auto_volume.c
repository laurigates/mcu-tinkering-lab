/**
 * @file auto_volume.c
 * @brief Device side of the automatic volume (see auto_volume.h).
 */
#include "auto_volume.h"

#include <stdio.h>

#include "audio_player.h"
#include "auto_volume_core.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "pin_config.h"

static const char *TAG = "auto_volume";

/* Static, so the listener may call in before the flag tunables are applied. */
static auto_volume_t s_core = {
    .base_pct = AUDIO_VOLUME_PCT,
    .max_pct = AUTO_VOLUME_MAX_PCT_DEFAULT,
};
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

/** Hand the volume to the player; call with s_mux held, so that a console hold
 *  and a room change on two cores cannot land in the wrong order. Returns the
 *  volume it replaced. */
static uint8_t apply_locked(void)
{
    const uint8_t before = audio_player_volume_pct();
    audio_player_set_volume_pct(auto_volume_core_pct(&s_core));
    return before;
}

static void log_change(uint8_t before, const auto_volume_t *now, const char *why)
{
    const uint8_t pct = auto_volume_core_pct(now);
    if (pct != before) {
        ESP_LOGI(TAG, "volume %u%% -> %u%%: %s (noise +%u dB over quiet, owner %u..%u%%)",
                 (unsigned)before, (unsigned)pct, why, auto_volume_core_noise_db(now),
                 (unsigned)now->base_pct, (unsigned)now->max_pct);
    }
}

void auto_volume_set_base(uint8_t pct)
{
    portENTER_CRITICAL(&s_mux);
    auto_volume_core_set_base(&s_core, pct);
    const uint8_t before = apply_locked();
    const auto_volume_t now = s_core;
    portEXIT_CRITICAL(&s_mux);
    log_change(before, &now, "owner's setting");
}

void auto_volume_set_max(uint8_t pct)
{
    portENTER_CRITICAL(&s_mux);
    auto_volume_core_set_max(&s_core, pct);
    const uint8_t before = apply_locked();
    const auto_volume_t now = s_core;
    portEXIT_CRITICAL(&s_mux);
    log_change(before, &now, "new ceiling");
}

void auto_volume_hold(uint8_t pct)
{
    portENTER_CRITICAL(&s_mux);
    auto_volume_core_hold(&s_core, pct);
    const uint8_t before = apply_locked();
    const auto_volume_t now = s_core;
    portEXIT_CRITICAL(&s_mux);
    log_change(before, &now, "console");
}

void auto_volume_release(void)
{
    portENTER_CRITICAL(&s_mux);
    auto_volume_core_release(&s_core);
    const uint8_t before = apply_locked();
    const auto_volume_t now = s_core;
    portEXIT_CRITICAL(&s_mux);
    log_change(before, &now, "automatic again");
}

void auto_volume_note(int16_t floor_db, uint32_t now_ms)
{
    portENTER_CRITICAL(&s_mux);
    auto_volume_core_note(&s_core, floor_db, now_ms);
    const uint8_t before = apply_locked();
    const auto_volume_t now = s_core;
    portEXIT_CRITICAL(&s_mux);
    log_change(before, &now,
               auto_volume_core_pct(&now) > before ? "the room got noisier"
                                                   : "the room got quieter");
}

void auto_volume_print(const char *indent)
{
    portENTER_CRITICAL(&s_mux);
    const auto_volume_t now = s_core;
    portEXIT_CRITICAL(&s_mux);
    printf("%svolume: %u%% of full scale (%s; quiet room %u%%, ceiling %u%%)\n", indent,
           (unsigned)auto_volume_core_pct(&now),
           now.held ? "held by the console, `voice volume auto` releases" : "automatic",
           (unsigned)now.base_pct, (unsigned)now.max_pct);
    if (now.settled) {
        printf("%s        noise +%u dB over the quietest room since boot\n", indent,
               auto_volume_core_noise_db(&now));
    } else {
        printf("%s        still learning the room (%u of %u s heard)\n", indent,
               (unsigned)(now.listen_ms / 1000u), (unsigned)(AUTO_VOLUME_SETTLE_MS / 1000u));
    }
}
