/**
 * @file sound_event_core.c
 * @brief From classifier scores and alarm edges to events. See sound_event_core.h.
 */

#include "sound_event_core.h"

#include <string.h>

#define FRAME_MS (AMBIENT_FRAME_SAMPLES * 1000u / AMBIENT_SAMPLE_RATE_HZ)
/** Half a frame: less is jitter in the stamp, more is a missing frame. */
#define STAMP_SLACK_MS (FRAME_MS / 2u)

_Static_assert(SOUND_WINDOW_FRAMES *AMBIENT_FRAME_SAMPLES == 15360u,
               "a window is the model's 0.96 s at 16 kHz");
_Static_assert(SOUND_ALARM_HOLD_MS > ALARM_T4_PAUSE_MAX_MS + ALARM_T4_PULSE_MAX_MS,
               "the hold must outlast the pause between two groups of pulses");

typedef struct {
    const char *name;
    uint16_t threshold; /* permille */
    uint8_t k, n;       /* fires when k of the last n LISTENING windows score */
    uint16_t cooldown_s;
    uint32_t acts;
} class_rule_t;

/* ADR-045 §1 and §5. */
static const class_rule_t k_rules[SOUND_EVENT_CLASSES] = {
    [SOUND_CRASH] = {"crash", 800, 1, 1, 30, SOUND_ACT_HOLD_WHEELS},
    [SOUND_SCREAM] = {"scream", 850, 2, 3, 30, SOUND_ACT_HOLD_WHEELS | SOUND_ACT_QUIET},
    [SOUND_CRYING] = {"crying", 700, 3, 5, 120, SOUND_ACT_QUIET | SOUND_ACT_NO_DRIVE},
    [SOUND_LAUGHTER] = {"laughter", 700, 2, 3, 120, SOUND_ACT_WAKE},
    [SOUND_CLAPPING] = {"clapping", 750, 2, 3, 60, SOUND_ACT_WAKE},
    [SOUND_DOG] = {"dog", 700, 2, 4, 300, 0},
    [SOUND_THUMP] = {"thump", 800, 1, 1, 60, 0},
};

sound_frame_fit_t sound_frame_fit(ambient_listener_verdict_t verdict, uint32_t now_ms,
                                  uint32_t last_wheel_ms)
{
    return (sound_frame_fit_t){
        .model = verdict == AMBIENT_LISTENER_TO_GATE &&
                 now_ms - last_wheel_ms >= SOUND_WHEEL_HANGOVER_MS,
        .alarm = verdict == AMBIENT_LISTENER_TO_GATE || verdict == AMBIENT_LISTENER_HEAD_MUTED,
    };
}

sound_window_verdict_t sound_window_note(sound_window_t *w, bool fit, uint32_t end_ms)
{
    const bool jumped =
        w->have_last && end_ms - (w->last_end_ms + FRAME_MS) + STAMP_SLACK_MS > 2u * STAMP_SLACK_MS;
    w->have_last = true;
    w->last_end_ms = end_ms;
    if (jumped) {
        w->frames = 1;
        w->blind = !fit;
        return SOUND_WINDOW_BLIND;
    }
    w->frames++;
    w->blind = w->blind || !fit;
    if (w->frames < SOUND_WINDOW_FRAMES) {
        return SOUND_WINDOW_OPEN;
    }
    const bool blind = w->blind;
    w->frames = 0;
    w->blind = false;
    return blind ? SOUND_WINDOW_BLIND : SOUND_WINDOW_LISTENING;
}

static void timer_set(sound_timer_t *t, uint32_t now_ms, uint32_t for_ms)
{
    t->on = true;
    t->since_ms = now_ms;
    t->for_ms = for_ms;
}

static bool timer_running(const sound_timer_t *t, uint32_t now_ms)
{
    return t->on && now_ms - t->since_ms < t->for_ms;
}

static void timer_expire(sound_timer_t *t, uint32_t now_ms)
{
    t->on = timer_running(t, now_ms);
}

void sound_event_core_init(sound_event_core_t *s)
{
    memset(s, 0, sizeof(*s));
    s->cfg.mode = SOUND_MODE_SHADOW;
    s->cfg.quiet_s = SOUND_QUIET_S_DEFAULT;
    for (int c = 0; c < SOUND_EVENT_CLASSES; c++) {
        s->cfg.threshold[c] = k_rules[c].threshold;
        s->cfg.cooldown_s[c] = k_rules[c].cooldown_s;
    }
}

void sound_event_core_set_mode(sound_event_core_t *s, sound_mode_t mode)
{
    if (mode == s->cfg.mode) {
        return;
    }
    s->cfg.mode = mode;
    memset(s->hits, 0, sizeof(s->hits));
    if (mode != SOUND_MODE_ON) {
        s->hold.on = false;
        s->quiet.on = false;
        s->no_drive.on = false;
    }
}

uint16_t sound_event_core_set_threshold(sound_event_core_t *s, sound_class_t cls, uint32_t permille)
{
    if ((unsigned)cls >= SOUND_EVENT_CLASSES) {
        return 0;
    }
    const class_rule_t *rule = &k_rules[cls];
    const uint32_t most = (rule->acts & SOUND_ACT_HOLD_WHEELS) != 0 ? rule->threshold : 1000u;
    if (permille > most) {
        permille = most;
    }
    if (permille < 1u) {
        permille = 1u; /* 0 would fire on every window */
    }
    s->cfg.threshold[cls] = (uint16_t)permille;
    return s->cfg.threshold[cls];
}

/** How many of the last @p n windows scored. */
static unsigned count_hits(uint8_t hits, unsigned n)
{
    unsigned count = 0;
    for (unsigned i = 0; i < n; i++) {
        count += (hits >> i) & 1u;
    }
    return count;
}

static void apply(sound_event_core_t *s, uint32_t acts, uint32_t now_ms)
{
    const uint32_t quiet_ms = s->cfg.quiet_s * 1000u;
    if ((acts & SOUND_ACT_HOLD_WHEELS) != 0) {
        timer_set(&s->hold, now_ms, SOUND_CRASH_HOLD_MS);
    }
    if ((acts & SOUND_ACT_QUIET) != 0) {
        timer_set(&s->quiet, now_ms, quiet_ms);
    }
    if ((acts & SOUND_ACT_NO_DRIVE) != 0) {
        timer_set(&s->no_drive, now_ms, quiet_ms);
    }
}

size_t sound_event_core_window(sound_event_core_t *s, sound_window_verdict_t verdict,
                               const uint16_t *scores, uint32_t now_ms, sound_event_t *out)
{
    sound_event_core_tick(s, now_ms);
    if (verdict == SOUND_WINDOW_BLIND) {
        s->blind_windows++;
        return 0;
    }
    if (verdict != SOUND_WINDOW_LISTENING || s->cfg.mode == SOUND_MODE_OFF) {
        return 0;
    }
    if (s->heard_any && now_ms - s->last_listening_ms > SOUND_HISTORY_MAX_GAP_MS) {
        memset(s->hits, 0, sizeof(s->hits));
    }
    s->heard_any = true;
    s->last_listening_ms = now_ms;

    /* His own noise takes the whole window: it counts as heard, and as a miss
     * for every class. */
    const bool self = scores[SOUND_SELF] >= SOUND_SELF_THRESHOLD;
    if (self) {
        s->self_windows++;
    }
    size_t n = 0;
    for (int c = 0; c < SOUND_EVENT_CLASSES; c++) {
        const class_rule_t *rule = &k_rules[c];
        const bool hit = !self && scores[c] >= s->cfg.threshold[c];
        s->hits[c] = (uint8_t)((s->hits[c] << 1) | (hit ? 1u : 0u));
        /* Only a window that scored can fire: otherwise the end of a cooldown
         * would report a sound that has already stopped. */
        if (!hit || s->cooldown[c].on || count_hits(s->hits[c], rule->n) < rule->k) {
            continue;
        }
        timer_set(&s->cooldown[c], now_ms, s->cfg.cooldown_s[c] * 1000u);
        s->fired[c]++;
        const uint32_t acts = s->cfg.mode == SOUND_MODE_ON ? rule->acts : 0u;
        apply(s, acts, now_ms);
        out[n++] = (sound_event_t){.cls = (sound_class_t)c, .score = scores[c], .acts = acts};
    }
    return n;
}

void sound_event_core_alarm(sound_event_core_t *s, alarm_edge_t edge, uint32_t now_ms)
{
    switch (edge) {
        case ALARM_EDGE_STARTED:
        case ALARM_EDGE_PULSE:
            s->alarm = true;
            timer_set(&s->alarm_hold, now_ms, SOUND_ALARM_HOLD_MS);
            break;
        case ALARM_EDGE_ENDED:
            s->alarm = false;
            break;
        case ALARM_EDGE_NONE:
        default:
            break;
    }
}

void sound_event_core_tick(sound_event_core_t *s, uint32_t now_ms)
{
    for (int c = 0; c < SOUND_EVENT_CLASSES; c++) {
        timer_expire(&s->cooldown[c], now_ms);
    }
    timer_expire(&s->hold, now_ms);
    timer_expire(&s->alarm_hold, now_ms);
    timer_expire(&s->quiet, now_ms);
    timer_expire(&s->no_drive, now_ms);
}

bool sound_event_core_wheels_held(const sound_event_core_t *s, uint32_t now_ms)
{
    return timer_running(&s->hold, now_ms) || timer_running(&s->alarm_hold, now_ms);
}

bool sound_event_core_speech_withheld(const sound_event_core_t *s, uint32_t now_ms)
{
    return s->alarm || timer_running(&s->quiet, now_ms);
}

bool sound_event_core_drive_withheld(const sound_event_core_t *s, uint32_t now_ms)
{
    return timer_running(&s->no_drive, now_ms);
}

const char *sound_class_name(sound_class_t cls)
{
    if (cls == SOUND_SELF) {
        return "self";
    }
    return (unsigned)cls < SOUND_EVENT_CLASSES ? k_rules[cls].name : "?";
}
