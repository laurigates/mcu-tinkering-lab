/**
 * @file oled_view_core.c
 * @brief View choice and formatters for the OLED (see oled_view_core.h).
 */

#include "oled_view_core.h"

#include <ctype.h>
#include <stdio.h>
#include <string.h>

/* As in oled_status_core.c: format wide, then clip to the panel. */
#define SCRATCH_BYTES 96
#define MAX_PRINTABLE_CM 999u

static const char *const k_names[OLED_VIEW_COUNT] = {
    [OLED_VIEW_STATUS] = "status", [OLED_VIEW_HEAD] = "head",   [OLED_VIEW_SONAR] = "sonar",
    [OLED_VIEW_PLAN] = "plan",     [OLED_VIEW_VOICE] = "voice", [OLED_VIEW_NET] = "net",
};

const char *oled_view_name(oled_view_t view)
{
    return (unsigned)view < OLED_VIEW_COUNT ? k_names[view] : NULL;
}

/* ---- the choice ---------------------------------------------------------- */

/** The next space-separated word of @p *p into @p out; false when it is empty
 *  or too long. */
static bool next_word(const char **p, char *out, size_t out_size)
{
    while (**p == ' ') {
        (*p)++;
    }
    size_t n = 0;
    while ((*p)[n] != '\0' && (*p)[n] != ' ') {
        n++;
    }
    if (n == 0 || n >= out_size) {
        return false;
    }
    memcpy(out, *p, n);
    out[n] = '\0';
    *p += n;
    return true;
}

static bool at_end(const char *p)
{
    return p[strspn(p, " ")] == '\0';
}

static bool parse_seconds(const char *word, uint32_t *seconds)
{
    uint32_t v = 0;
    for (const char *c = word; *c != '\0'; c++) {
        if (*c < '0' || *c > '9') {
            return false;
        }
        v = v * 10u + (uint32_t)(*c - '0');
        if (v > OLED_VIEW_MAX_SECONDS) {
            return false;
        }
    }
    *seconds = v;
    return v > 0;
}

oled_view_cmd_t oled_view_parse(const char *line, oled_view_t *view, uint32_t *seconds)
{
    char word[12];
    if (!line || !next_word(&line, word, sizeof(word)) || strcmp(word, "oled") != 0) {
        return OLED_VIEW_CMD_BAD;
    }
    if (at_end(line)) {
        return OLED_VIEW_CMD_LIST;
    }
    if (!next_word(&line, word, sizeof(word)) || strcmp(word, "view") != 0 ||
        !next_word(&line, word, sizeof(word))) {
        return OLED_VIEW_CMD_BAD;
    }
    for (int i = 0; i < OLED_VIEW_COUNT; i++) {
        if (strcmp(word, k_names[i]) != 0) {
            continue;
        }
        uint32_t s = 0;
        if (!at_end(line) &&
            (!next_word(&line, word, sizeof(word)) || !parse_seconds(word, &s) || !at_end(line))) {
            return OLED_VIEW_CMD_BAD;
        }
        *view = (oled_view_t)i;
        *seconds = s;
        return OLED_VIEW_CMD_SET;
    }
    return OLED_VIEW_CMD_BAD;
}

oled_view_t oled_view_current(oled_view_choice_t *c, uint32_t now_ms)
{
    if (c->duration_ms != 0 && now_ms - c->set_ms >= c->duration_ms) {
        memset(c, 0, sizeof(*c)); /* cleared, so the clock's wrap cannot bring it back */
    }
    return c->view;
}

uint32_t oled_view_seconds_left(const oled_view_choice_t *c, uint32_t now_ms)
{
    const uint32_t elapsed = now_ms - c->set_ms;
    if (c->duration_ms == 0 || elapsed >= c->duration_ms) {
        return 0;
    }
    return (c->duration_ms - elapsed + 999u) / 1000u;
}

uint32_t oled_view_refresh_ms(oled_view_t view, uint32_t status_refresh_ms)
{
    switch (view) {
        case OLED_VIEW_HEAD:
            return 150; /* follows a sweep by eye */
        case OLED_VIEW_SONAR:
            return 300; /* follows a hand in front of the sensor */
        default:
            return status_refresh_ms;
    }
}

/* ---- the formatters ------------------------------------------------------ */

static void put_row(oled_view_rows_t *out, int row, const char *text)
{
    const size_t width = out->big ? OLED_VIEW_BIG_COLS : OLED_VIEW_COLS;
    const size_t n = strnlen(text, width);
    memcpy(out->row[row], text, n);
    out->row[row][n] = '\0';
}

/** Upper-case @p in, with `-` for what the font lacks. */
static void clean(char *out, size_t out_size, const char *in)
{
    size_t n = 0;
    for (; in && in[n] != '\0' && n + 1 < out_size; n++) {
        const char c = (char)toupper((unsigned char)in[n]);
        const bool known = (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
                           (c != '\0' && strchr(" -+_./:", c) != NULL);
        out[n] = known ? c : '-';
    }
    out[n] = '\0';
}

static int clamp(int v, int limit)
{
    return v > limit ? limit : v < -limit ? -limit : v;
}

/** A counter in at most four characters: 9999, then 12K to 999K, then 1M on. */
static void short_count(char out[8], uint64_t v)
{
    if (v < 10000u) {
        snprintf(out, 8, "%u", (unsigned)v);
    } else if (v < 1000000u) {
        snprintf(out, 8, "%uK", (unsigned)(v / 1000u));
    } else if (v < 1000000000u) {
        snprintf(out, 8, "%uM", (unsigned)(v / 1000000u));
    } else {
        snprintf(out, 8, "MAX");
    }
}

void oled_view_format_head(const oled_view_head_t *v, oled_view_rows_t *out)
{
    char s[SCRATCH_BYTES];
    memset(out, 0, sizeof(*out));
    out->big = true;
    if (!v->known) {
        put_row(out, 0, "HEAD");
        put_row(out, 1, "NO SERVOS");
        return;
    }
    snprintf(s, sizeof(s), "PAN  %+3d", clamp(v->pan_deg, 999));
    put_row(out, 0, s);
    snprintf(s, sizeof(s), "TILT %+3d", clamp(v->tilt_deg, 999));
    put_row(out, 1, s);
}

static void sonar_row(oled_view_rows_t *out, int row, char name, bool failed, uint16_t cm,
                      const char *note)
{
    char s[SCRATCH_BYTES];
    if (failed || cm > MAX_PRINTABLE_CM) {
        snprintf(s, sizeof(s), "%c ERR%s", name, note);
    } else {
        snprintf(s, sizeof(s), "%c %03u%s", name, (unsigned)cm, note);
    }
    put_row(out, row, s);
}

void oled_view_format_sonar(const oled_view_sonar_t *v, oled_view_rows_t *out)
{
    memset(out, 0, sizeof(*out));
    out->big = true;
    if (!v->known) {
        put_row(out, 0, "SONAR");
        put_row(out, 1, "NO DATA");
        return;
    }
    sonar_row(out, 0, 'F', v->front_failed, v->front_cm, v->reflex_active ? " STOP" : "");
    sonar_row(out, 1, 'R', v->rear_failed, v->rear_cm, "");
}

void oled_view_format_plan(const oled_view_plan_t *v, oled_view_rows_t *out)
{
    char s[SCRATCH_BYTES];
    char a[8];
    char b[8];
    memset(out, 0, sizeof(*out));

    switch (v->goal) {
        case OLED_GOAL_STOP:
            snprintf(s, sizeof(s), "GOAL STOP");
            break;
        case OLED_GOAL_DRIVE:
            snprintf(s, sizeof(s), "DRIVE %uCM %+dDEG",
                     v->distance_cm > 9999u ? 9999u : (unsigned)v->distance_cm,
                     clamp(v->angle_deg, 180));
            break;
        case OLED_GOAL_TRACK:
            snprintf(s, sizeof(s), "TRACK MAX %u PCT", (unsigned)v->speed_pct);
            break;
        case OLED_GOAL_ROTATE:
            snprintf(s, sizeof(s), "ROTATE %+dDEG", clamp(v->angle_deg, 999));
            break;
        case OLED_GOAL_NONE:
        default:
            snprintf(s, sizeof(s), "NO FRESH GOAL");
            break;
    }
    put_row(out, 0, s);

    const uint32_t period_s = v->period_ms / 1000u;
    snprintf(s, sizeof(s), "%s EVERY %uS",
             v->fused      ? "FUSED"
             : !v->gate_on ? "NOGATE"
             : v->dormant  ? "SLEEP"
                           : "AWAKE",
             period_s > 9999u ? 9999u : (unsigned)period_s);
    put_row(out, 1, s);

    char verdict[8];
    clean(verdict, sizeof(verdict), v->verdict);
    snprintf(s, sizeof(s), "WHY %s", verdict);
    put_row(out, 2, s);

    short_count(a, v->requests);
    if (v->max_requests == 0) {
        snprintf(b, sizeof(b), "-");
    } else {
        short_count(b, v->max_requests);
    }
    char tokens[8];
    short_count(tokens, v->tokens);
    snprintf(s, sizeof(s), "REQ %s/%s T %s", a, b, tokens);
    put_row(out, 3, s);
}

void oled_view_format_voice(const oled_view_voice_t *v, oled_view_rows_t *out)
{
    char s[SCRATCH_BYTES];
    char name[OLED_VIEW_COLS + 1];
    char a[8];
    char b[8];
    memset(out, 0, sizeof(*out));

    clean(name, sizeof(name), v->attention);
    snprintf(s, sizeof(s), "VOICE %s", name);
    put_row(out, 0, s);

    clean(name, sizeof(name), v->live);
    short_count(a, v->live_failures);
    snprintf(s, sizeof(s), "LIVE %s ERR %s", name, a);
    put_row(out, 1, s);

    short_count(a, v->turns);
    short_count(b, v->live_sessions);
    snprintf(s, sizeof(s), "TURN %s LIVE %s", a, b);
    put_row(out, 2, s);

    snprintf(s, sizeof(s), "VOL %u VAD %s", (unsigned)v->volume_pct, v->vad ? "ON" : "OFF");
    put_row(out, 3, s);
}

void oled_view_format_net(const oled_view_net_t *v, oled_view_rows_t *out)
{
    char s[SCRATCH_BYTES];
    char name[OLED_VIEW_COLS + 1];
    memset(out, 0, sizeof(*out));

    clean(name, sizeof(name), v->ssid);
    put_row(out, 0, name[0] ? name : "NO NETWORK KNOWN");

    if (v->wifi_up) {
        snprintf(s, sizeof(s), "IP %u.%u.%u.%u", (unsigned)v->ip[0], (unsigned)v->ip[1],
                 (unsigned)v->ip[2], (unsigned)v->ip[3]);
        put_row(out, 1, s);
    } else {
        put_row(out, 1, "WIFI DOWN");
    }

    if (v->wifi_up && v->channel != 0) {
        snprintf(s, sizeof(s), "%d DBM CH %u", v->rssi, (unsigned)v->channel);
        put_row(out, 2, s);
    } else {
        put_row(out, 2, "NO SIGNAL DATA");
    }

    char n[8];
    short_count(n, v->mqtt_reconnects);
    snprintf(s, sizeof(s), "MQTT %s RETRY %s", v->mqtt_up ? "UP" : "DOWN", n);
    put_row(out, 3, s);
}
