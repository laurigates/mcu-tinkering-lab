/**
 * @file toy_greet_core.c
 * @brief Toy greetings (issue #1380). See toy_greet_core.h.
 */

#include "toy_greet_core.h"

#include <stdio.h>
#include <string.h>

#include "scene_change.h"

static const char *const k_mode_names[TOY_MODE_COUNT] = {"off", "greet", "banter"};

const char *toy_mode_name(toy_mode_t mode)
{
    return ((int)mode >= 0 && mode < TOY_MODE_COUNT) ? k_mode_names[mode] : k_mode_names[0];
}

bool toy_mode_from_name(const char *name, toy_mode_t *out)
{
    if (name == NULL || out == NULL) {
        return false;
    }
    for (int m = 0; m < TOY_MODE_COUNT; m++) {
        if (strcmp(name, k_mode_names[m]) == 0) {
            *out = (toy_mode_t)m;
            return true;
        }
    }
    return false;
}

const char *toy_source_name(toy_source_t source)
{
    switch (source) {
        case TOY_SOURCE_CACHE:
            return "cache";
        case TOY_SOURCE_REMOTE:
            return "remote";
        case TOY_SOURCE_CONSOLE:
            return "console";
        case TOY_SOURCE_DEFAULT:
        default:
            return "default";
    }
}

/* One word each: the ofrep task and the console write, the planner reads. */
static volatile int s_mode = TOY_MODE_OFF;
static volatile int s_source = TOY_SOURCE_DEFAULT;

void toy_greet_set_mode(toy_mode_t mode, toy_source_t source)
{
    s_mode = ((int)mode >= 0 && mode < TOY_MODE_COUNT) ? (int)mode : (int)TOY_MODE_OFF;
    s_source = (int)source;
}

toy_mode_t toy_greet_mode(void)
{
    return (toy_mode_t)s_mode;
}

toy_source_t toy_greet_source(void)
{
    return (toy_source_t)s_source;
}

void toy_call_clear(toy_call_t *c)
{
    if (c != NULL) {
        memset(c, 0, sizeof(*c));
        c->offered = TOY_MODE_OFF;
    }
}

bool toy_box_valid(const int box[4])
{
    if (box == NULL) {
        return false;
    }
    for (int i = 0; i < 4; i++) {
        if (box[i] < 0 || box[i] > 1000) {
            return false;
        }
    }
    return box[0] < box[2] && box[1] < box[3];
}

/* ------------------------------------------------------------ recall ring */

void toy_recall_init(toy_recall_t *r, uint32_t cooldown_ms)
{
    memset(r, 0, sizeof(*r));
    r->cooldown_ms = cooldown_ms;
}

/** Live: used and younger than the cooldown (uint32 arithmetic wraps). */
static bool seen_live(const toy_recall_t *r, const toy_seen_t *s, uint32_t now_ms)
{
    return s->used && (uint32_t)(now_ms - s->at_ms) < r->cooldown_ms;
}

static unsigned char ascii_lower(unsigned char c)
{
    return (c >= 'A' && c <= 'Z') ? (unsigned char)(c - 'A' + 'a') : c;
}

/** Equal ignoring ASCII case and leading/trailing spaces. */
static bool same_name(const char *a, const char *b)
{
    while (*a == ' ') {
        a++;
    }
    while (*b == ' ') {
        b++;
    }
    size_t la = strlen(a);
    size_t lb = strlen(b);
    while (la > 0 && a[la - 1] == ' ') {
        la--;
    }
    while (lb > 0 && b[lb - 1] == ' ') {
        lb--;
    }
    if (la != lb || la == 0) {
        return false;
    }
    for (size_t i = 0; i < la; i++) {
        if (ascii_lower((unsigned char)a[i]) != ascii_lower((unsigned char)b[i])) {
            return false;
        }
    }
    return true;
}

static void box_centre(const uint16_t box[4], uint16_t *cx, uint16_t *cy)
{
    *cy = (uint16_t)((box[0] + box[2]) / 2u);
    *cx = (uint16_t)((box[1] + box[3]) / 2u);
}

static unsigned dist(uint16_t a, uint16_t b)
{
    return a > b ? (unsigned)(a - b) : (unsigned)(b - a);
}

bool toy_recall_recent(const toy_recall_t *r, const char *toy, const uint16_t box[4], uint8_t pose,
                       uint32_t now_ms)
{
    if (r == NULL) {
        return false;
    }
    uint16_t cx = 0;
    uint16_t cy = 0;
    const bool by_place = box != NULL && pose < SCENE_POSES;
    if (by_place) {
        box_centre(box, &cx, &cy);
    }
    for (size_t i = 0; i < TOY_RECALL_N; i++) {
        const toy_seen_t *s = &r->seen[i];
        if (!seen_live(r, s, now_ms)) {
            continue;
        }
        if (toy != NULL && same_name(s->toy, toy)) {
            return true;
        }
        if (by_place && s->pose == pose && dist(s->cx, cx) <= TOY_NEAR &&
            dist(s->cy, cy) <= TOY_NEAR) {
            return true;
        }
    }
    return false;
}

void toy_recall_note(toy_recall_t *r, const char *toy, const uint16_t box[4], uint8_t pose,
                     uint32_t now_ms)
{
    if (r == NULL || toy == NULL) {
        return;
    }
    size_t slot = TOY_RECALL_N;
    for (size_t i = 0; i < TOY_RECALL_N; i++) {
        if (!seen_live(r, &r->seen[i], now_ms)) {
            slot = i;
            break;
        }
    }
    if (slot == TOY_RECALL_N) {
        /* All live: the oldest goes. */
        slot = 0;
        for (size_t i = 1; i < TOY_RECALL_N; i++) {
            if ((uint32_t)(now_ms - r->seen[i].at_ms) > (uint32_t)(now_ms - r->seen[slot].at_ms)) {
                slot = i;
            }
        }
    }
    toy_seen_t *s = &r->seen[slot];
    memset(s, 0, sizeof(*s));
    s->used = true;
    snprintf(s->toy, sizeof(s->toy), "%s", toy);
    s->at_ms = now_ms;
    if (box != NULL && pose < SCENE_POSES) {
        box_centre(box, &s->cx, &s->cy);
        s->pose = pose;
    } else {
        s->pose = SCENE_POSE_NONE;
    }
}

size_t toy_recall_list(const toy_recall_t *r, uint32_t now_ms, char *out, size_t cap)
{
    if (out == NULL || cap == 0) {
        return 0;
    }
    out[0] = '\0';
    if (r == NULL) {
        return 0;
    }
    bool taken[TOY_RECALL_N] = {false};
    size_t pos = 0;
    for (;;) {
        /* Newest live entry not yet listed. */
        size_t best = TOY_RECALL_N;
        for (size_t i = 0; i < TOY_RECALL_N; i++) {
            if (taken[i] || !seen_live(r, &r->seen[i], now_ms)) {
                continue;
            }
            if (best == TOY_RECALL_N ||
                (uint32_t)(now_ms - r->seen[i].at_ms) < (uint32_t)(now_ms - r->seen[best].at_ms)) {
                best = i;
            }
        }
        if (best == TOY_RECALL_N) {
            break;
        }
        taken[best] = true;
        const char *sep = pos > 0 ? "; " : "";
        const size_t need = strlen(sep) + strlen(r->seen[best].toy);
        if (pos + need + 1 > cap) {
            break; /* whole names only */
        }
        pos += (size_t)snprintf(out + pos, cap - pos, "%s%s", sep, r->seen[best].toy);
    }
    return pos;
}

/* ---------------------------------------------------------------- screen */

const char *toy_verdict_name(toy_verdict_t v)
{
    switch (v) {
        case TOY_VERDICT_NOT_OFFERED:
            return "not_offered";
        case TOY_VERDICT_INVALID:
            return "invalid";
        case TOY_VERDICT_RECENT:
            return "recent";
        case TOY_VERDICT_GREET:
            return "greet";
        case TOY_VERDICT_BANTER:
            return "banter";
        case TOY_VERDICT_NONE:
        default:
            return "none";
    }
}

toy_verdict_t toy_greet_screen(const toy_call_t *c, const toy_recall_t *r, uint8_t pose,
                               uint32_t now_ms)
{
    if (c == NULL || !c->present) {
        return TOY_VERDICT_NONE;
    }
    if (c->offered == TOY_MODE_OFF) {
        return TOY_VERDICT_NOT_OFFERED;
    }
    if (!c->has_box || c->toy[0] == '\0' || c->line[0] == '\0') {
        return TOY_VERDICT_INVALID;
    }
    if (toy_recall_recent(r, c->toy, c->box, pose, now_ms)) {
        return TOY_VERDICT_RECENT;
    }
    if (c->offered == TOY_MODE_BANTER && c->toy_reply[0] != '\0' && c->answer[0] != '\0') {
        return TOY_VERDICT_BANTER;
    }
    return TOY_VERDICT_GREET;
}

size_t toy_greet_dialogue(const char *robot, const toy_call_t *c, char *out, size_t cap)
{
    if (out == NULL || cap == 0) {
        return 0;
    }
    out[0] = '\0';
    if (robot == NULL || robot[0] == '\0' || c == NULL || c->line[0] == '\0' ||
        c->toy_reply[0] == '\0' || c->answer[0] == '\0') {
        return 0;
    }
    const int n = snprintf(out, cap, "%s: %s\n%s: %s\n%s: %s", robot, c->line, TOY_SPEAKER,
                           c->toy_reply, robot, c->answer);
    if (n < 0 || (size_t)n >= cap) {
        out[0] = '\0'; /* a cut transcript would end mid-turn */
        return 0;
    }
    return (size_t)n;
}

/* Bright, youthful prebuilt voices (gemini-tts-voice skill: "Puck" upbeat,
 * "Leda" youthful). The second covers a persona that already uses the first. */
/* Gemini TTS prebuilt voices (.claude/skills/gemini-tts-voice). A name
 * outside this list 404s the whole clip, so a flag cannot pick one. */
static const char *const k_prebuilt_voices[] = {
    "Zephyr",    "Puck",          "Charon",       "Kore",      "Fenrir",     "Leda",
    "Orus",      "Aoede",         "Callirrhoe",   "Autonoe",   "Enceladus",  "Iapetus",
    "Umbriel",   "Algieba",       "Despina",      "Erinome",   "Algenib",    "Rasalgethi",
    "Laomedeia", "Achernar",      "Alnilam",      "Schedar",   "Gacrux",     "Pulcherrima",
    "Achird",    "Zubenelgenubi", "Vindemiatrix", "Sadachbia", "Sadaltager", "Sulafat",
};
#define PREBUILT_VOICES (sizeof(k_prebuilt_voices) / sizeof(k_prebuilt_voices[0]))

static int voice_index(const char *name)
{
    if (name == NULL) {
        return -1;
    }
    for (size_t i = 0; i < PREBUILT_VOICES; i++) {
        if (strcmp(name, k_prebuilt_voices[i]) == 0) {
            return (int)i;
        }
    }
    return -1;
}

/* Index 1 is TOY_VOICE_DEFAULT ("Puck"). Written by the flag task, read by
 * the planner: an int store, so a reader sees the old or the new voice. */
static volatile int s_toy_voice = 1;

bool toy_greet_voice_known(const char *name)
{
    return voice_index(name) >= 0;
}

bool toy_greet_set_toy_voice(const char *name)
{
    const int i = voice_index(name);
    if (i < 0) {
        return false;
    }
    s_toy_voice = i;
    return true;
}

const char *toy_greet_toy_voice(const char *robot_voice)
{
    const char *preferred = k_prebuilt_voices[s_toy_voice];
    if (robot_voice == NULL || strcmp(robot_voice, preferred) != 0) {
        return preferred;
    }
    return strcmp(preferred, "Leda") == 0 ? "Puck" : "Leda";
}

void toy_greet_look_goal(const toy_call_t *c, goal_t *g)
{
    if (c == NULL || g == NULL || !c->has_box) {
        return;
    }
    memset(&g->params, 0, sizeof(g->params));
    g->kind = GOAL_KIND_TRACK;
    g->params.track.ymin = c->box[0];
    g->params.track.xmin = c->box[1];
    g->params.track.ymax = c->box[2];
    g->params.track.xmax = c->box[3];
    g->params.track.max_speed_pct = 0;
}
