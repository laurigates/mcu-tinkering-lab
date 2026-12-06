/**
 * @file context_core.c
 * @brief The shared context ring (ADR-043 step 2). See context_core.h.
 */

#include "context_core.h"

#include <stdio.h>
#include <string.h>

void context_ring_init(context_ring_t *ring)
{
    memset(ring, 0, sizeof(*ring));
}

static bool blank(const char *s)
{
    for (; *s != '\0'; s++) {
        if (*s != ' ' && *s != '\t' && *s != '\n' && *s != '\r') {
            return false;
        }
    }
    return true;
}

void context_ring_add(context_ring_t *ring, context_kind_t kind, const char *text, uint32_t now_ms)
{
    if (ring == NULL || text == NULL || blank(text) || (unsigned)kind >= CONTEXT_KIND_COUNT) {
        return;
    }
    context_entry_t *e = &ring->entries[ring->count % CONTEXT_ENTRIES];
    e->ms = now_ms;
    e->kind = (uint8_t)kind;

    size_t n = strlen(text);
    if (n > CONTEXT_TEXT_MAX - 1u) {
        n = CONTEXT_TEXT_MAX - 1u;
        /* Back off continuation bytes so a multi-byte character stays whole. */
        while (n > 0u && ((unsigned char)text[n] & 0xC0u) == 0x80u) {
            n--;
        }
    }
    for (size_t i = 0; i < n; i++) {
        char c = text[i];
        if (c == '"') {
            c = '\'';
        } else if (c == '\\') {
            c = '/';
        } else if ((unsigned char)c < 0x20u) {
            c = ' ';
        }
        e->text[i] = c;
    }
    e->text[n] = '\0';
    ring->count++;
}

static const char *who(uint8_t kind)
{
    switch ((context_kind_t)kind) {
        case CONTEXT_HEARD:
            return "a person said";
        case CONTEXT_SAID_LIVE:
            return "you answered";
        case CONTEXT_SAID_PLANNER:
            return "you remarked";
        case CONTEXT_SAID_TOY:
            return "you greeted a toy";
        case CONTEXT_SAW:
            return "you saw";
        default:
            return "?";
    }
}

/** One line into @p out (cap > 0). @return its length, or a value >= cap if
 *  it did not fit (snprintf's convention). */
static int render(const context_entry_t *e, uint32_t now_ms, char *out, size_t cap)
{
    const uint32_t age_s = (now_ms - e->ms) / 1000u;
    if (age_s < 60u) {
        return snprintf(out, cap, "%u s ago, %s: \"%s\"; ", (unsigned)age_s, who(e->kind), e->text);
    }
    return snprintf(out, cap, "%u min ago, %s: \"%s\"; ", (unsigned)(age_s / 60u), who(e->kind),
                    e->text);
}

/** Index range [first, count) of the entries still in the ring. */
static uint32_t first_kept(const context_ring_t *ring)
{
    return ring->count > CONTEXT_ENTRIES ? ring->count - CONTEXT_ENTRIES : 0u;
}

size_t context_ring_lines(const context_ring_t *ring, uint32_t now_ms, char *out, size_t cap)
{
    if (out == NULL || cap == 0u) {
        return 0u;
    }
    out[0] = '\0';
    if (ring == NULL) {
        return 0u;
    }

    /* Measure each live line, then drop from the oldest until the rest fit. */
    int len[CONTEXT_ENTRIES] = {0};
    size_t total = 0;
    const uint32_t first = first_kept(ring);
    char scratch[CONTEXT_TEXT_MAX + 48];
    for (uint32_t i = first; i < ring->count; i++) {
        const context_entry_t *e = &ring->entries[i % CONTEXT_ENTRIES];
        if ((uint32_t)(now_ms - e->ms) > CONTEXT_MAX_AGE_MS) {
            len[i - first] = -1;
            continue;
        }
        len[i - first] = render(e, now_ms, scratch, sizeof(scratch));
        total += (size_t)len[i - first];
    }
    uint32_t start = first;
    while (start < ring->count && total + 1u > cap) {
        if (len[start - first] > 0) {
            total -= (size_t)len[start - first];
        }
        start++;
    }

    size_t pos = 0;
    for (uint32_t i = start; i < ring->count; i++) {
        if (len[i - first] <= 0) {
            continue;
        }
        const int w = render(&ring->entries[i % CONTEXT_ENTRIES], now_ms, out + pos, cap - pos);
        if (w < 0 || (size_t)w >= cap - pos) {
            out[pos] = '\0'; /* cannot happen after the measure; never leave a fragment */
            break;
        }
        pos += (size_t)w;
    }
    return pos;
}

bool context_ring_heard_since(const context_ring_t *ring, uint32_t since_ms, uint32_t now_ms)
{
    if (ring == NULL) {
        return false;
    }
    for (uint32_t i = first_kept(ring); i < ring->count; i++) {
        const context_entry_t *e = &ring->entries[i % CONTEXT_ENTRIES];
        if (e->kind != CONTEXT_HEARD || (uint32_t)(now_ms - e->ms) > CONTEXT_MAX_AGE_MS) {
            continue;
        }
        if ((int32_t)(e->ms - since_ms) >= 0) {
            return true;
        }
    }
    return false;
}

const char *context_kind_name(context_kind_t kind)
{
    switch (kind) {
        case CONTEXT_HEARD:
            return "heard";
        case CONTEXT_SAID_LIVE:
            return "live";
        case CONTEXT_SAID_PLANNER:
            return "remark";
        case CONTEXT_SAID_TOY:
            return "toy";
        case CONTEXT_SAW:
            return "saw";
        default:
            return "?";
    }
}
