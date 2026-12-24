/**
 * @file auto_volume_core.c
 * @brief Volume from the room's noise floor (see auto_volume_core.h).
 */
#include "auto_volume_core.h"

#include <math.h>
#include <string.h>

/** Above 100 the player's int16 cast wraps (audio_player_set_volume_pct()). */
#define PCT_FULL_SCALE 100u

static uint8_t clamp_pct(uint8_t pct)
{
    return (pct > PCT_FULL_SCALE) ? (uint8_t)PCT_FULL_SCALE : pct;
}

void auto_volume_core_init(auto_volume_t *s, uint8_t base_pct, uint8_t max_pct)
{
    memset(s, 0, sizeof(*s));
    s->base_pct = clamp_pct(base_pct);
    s->max_pct = clamp_pct(max_pct);
}

void auto_volume_core_set_base(auto_volume_t *s, uint8_t pct)
{
    s->base_pct = clamp_pct(pct);
    s->held = false;
}

void auto_volume_core_set_max(auto_volume_t *s, uint8_t pct)
{
    s->max_pct = clamp_pct(pct);
}

void auto_volume_core_hold(auto_volume_t *s, uint8_t pct)
{
    s->held_pct = clamp_pct(pct);
    s->held = true;
}

void auto_volume_core_release(auto_volume_t *s)
{
    s->held = false;
}

static void update_lift(auto_volume_t *s)
{
    float want = (s->floor_db - s->quiet_db - AUTO_VOLUME_DEADBAND_DB) * AUTO_VOLUME_SLOPE;
    if (want < 0.0f) {
        want = 0.0f;
    }
    if (want == 0.0f || fabsf(want - s->lift_db) >= AUTO_VOLUME_STEP_DB) {
        s->lift_db = want;
    }
}

void auto_volume_core_note(auto_volume_t *s, int16_t floor_db, uint32_t now_ms)
{
    if (floor_db <= 0) {
        return;
    }
    uint32_t dt = s->heard ? now_ms - s->last_ms : 0u;
    if (dt > AUTO_VOLUME_MAX_GAP_MS) {
        dt = AUTO_VOLUME_MAX_GAP_MS;
    }
    s->heard = true;
    s->last_ms = now_ms;

    const float in = (float)floor_db;
    if (!s->settled) {
        s->floor_db = in;
        s->quiet_db = in;
        s->listen_ms += dt;
        s->settled = s->listen_ms >= AUTO_VOLUME_SETTLE_MS;
        return;
    }

    const float step = AUTO_VOLUME_SLEW_DB_PER_S * (float)dt / 1000.0f;
    if (in > s->floor_db + step) {
        s->floor_db += step;
    } else if (in < s->floor_db - step) {
        s->floor_db -= step;
    } else {
        s->floor_db = in;
    }
    if (s->floor_db < s->quiet_db) {
        s->quiet_db = s->floor_db;
    }
    update_lift(s);
}

uint8_t auto_volume_core_pct(const auto_volume_t *s)
{
    if (s->held) {
        return s->held_pct;
    }
    if (s->max_pct <= s->base_pct) {
        return s->base_pct;
    }
    const float pct = (float)s->base_pct * powf(10.0f, s->lift_db / 20.0f);
    return (pct >= (float)s->max_pct) ? s->max_pct : (uint8_t)lroundf(pct);
}

unsigned auto_volume_core_noise_db(const auto_volume_t *s)
{
    return s->settled ? (unsigned)lroundf(s->floor_db - s->quiet_db) : 0u;
}
