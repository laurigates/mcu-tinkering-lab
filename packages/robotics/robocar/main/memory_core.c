/**
 * @file memory_core.c
 * @brief Teuvo's told facts: records, caps, expiry and file format (ADR-047).
 */

#include "memory_core.h"

#include <string.h>

#include "dialogue_style.h"
#include "tsv_record.h"

/* The longest line the parser accepts: the text at its cap plus the margin. */
#define MEMORY_LINE_BUF (MEMORY_LINE_MARGIN + MEMORY_TEXT_MAX + 1)

/* Fields in the longest record (F). */
#define MEMORY_FIELDS_MAX 10

static const char *const k_about_names[MEMORY_ABOUT_COUNT] = {"person", "thing", "place", "self"};

void memory_core_init(memory_t *m)
{
    memset(m, 0, sizeof(*m));
    m->next_id = 1;
}

/* ---- Record bookkeeping -------------------------------------------------- */

static int fact_index(const memory_t *m, uint16_t id)
{
    if (id == 0) {
        return -1;
    }
    for (size_t i = 0; i < m->fact_count; i++) {
        if (m->facts[i].id == id) {
            return (int)i;
        }
    }
    return -1;
}

static int tombstone_index(const memory_t *m, uint16_t id)
{
    for (size_t i = 0; i < m->tombstone_count; i++) {
        if (m->tombstones[i] == id) {
            return (int)i;
        }
    }
    return -1;
}

static void remove_fact_at(memory_t *m, size_t idx)
{
    memmove(&m->facts[idx], &m->facts[idx + 1], (m->fact_count - idx - 1) * sizeof(m->facts[0]));
    m->fact_count--;
    memset(&m->facts[m->fact_count], 0, sizeof(m->facts[0]));
}

/* Delete a fact for good, unlike an eviction: its archived message has to go
 * too. memory_core_mark_archived() keeps room for the tombstone. */
static void delete_fact_at(memory_t *m, size_t idx)
{
    if (m->facts[idx].archived && m->tombstone_count < MEMORY_TOMBSTONES_MAX) {
        m->tombstones[m->tombstone_count++] = m->facts[idx].id;
    }
    remove_fact_at(m, idx);
}

/* Add a clean record as the most recently told. @return the evicted id, or 0. */
static uint16_t append_fact(memory_t *m, const memory_fact_t *f)
{
    uint16_t evicted = 0;
    if (m->fact_count >= MEMORY_FACTS_MAX) {
        evicted = m->facts[0].id;
        remove_fact_at(m, 0);
    }
    m->facts[m->fact_count++] = *f;
    return evicted;
}

const memory_fact_t *memory_core_find(const memory_t *m, uint16_t id)
{
    const int i = fact_index(m, id);
    return i < 0 ? NULL : &m->facts[i];
}

/* ---- Mutations ----------------------------------------------------------- */

memory_err_t memory_core_tell(memory_t *m, memory_about_t about, const char *text, quest_time_t now,
                              memory_told_t *told)
{
    if (m == NULL || (unsigned)about >= MEMORY_ABOUT_COUNT) {
        return MEMORY_ERR_ARG;
    }
    memory_fact_t f;
    memset(&f, 0, sizeof(f));
    if (quest_log_clean_text(text, f.text, sizeof(f.text)) == 0) {
        return MEMORY_ERR_ARG;
    }
    f.about = about;
    f.told_at = now;
    f.last_told_at = now;

    memory_told_t result = {0};
    for (size_t i = 0; i < m->fact_count; i++) {
        if (dialogue_style_similarity(m->facts[i].text, f.text) >= MEMORY_REPEAT_PCT) {
            f.id = m->facts[i].id;
            f.told_at = m->facts[i].told_at;
            f.archived = m->facts[i].archived;
            result.refreshed = true;
            remove_fact_at(m, i);
            break;
        }
    }
    if (!result.refreshed) {
        /* 65535 facts later the ids wrap: skip 0 and any id still in use. */
        while (m->next_id == 0 || fact_index(m, m->next_id) >= 0 ||
               tombstone_index(m, m->next_id) >= 0) {
            m->next_id++;
        }
        f.id = m->next_id++;
    }
    result.id = f.id;
    result.evicted_id = append_fact(m, &f);
    if (told != NULL) {
        *told = result;
    }
    return MEMORY_OK;
}

memory_err_t memory_core_correct(memory_t *m, uint16_t id, memory_about_t about, const char *text,
                                 quest_time_t now, memory_told_t *told)
{
    if (m == NULL || (unsigned)about >= MEMORY_ABOUT_COUNT) {
        return MEMORY_ERR_ARG;
    }
    char clean[MEMORY_TEXT_MAX + 1];
    if (quest_log_clean_text(text, clean, sizeof(clean)) == 0) {
        return MEMORY_ERR_ARG;
    }
    const int at = fact_index(m, id);
    if (at < 0) {
        return MEMORY_ERR_NOT_FOUND;
    }
    for (size_t i = 0; i < m->fact_count; i++) {
        if ((int)i != at &&
            dialogue_style_similarity(m->facts[i].text, clean) >= MEMORY_REPEAT_PCT) {
            delete_fact_at(m, (size_t)at);
            return memory_core_tell(m, about, clean, now, told);
        }
    }
    memory_fact_t f = m->facts[at];
    f.about = about;
    f.told_at = now;
    f.last_told_at = now;
    snprintf(f.text, sizeof(f.text), "%s", clean);
    remove_fact_at(m, (size_t)at);
    (void)append_fact(m, &f); /* one was just removed, so there is room */
    if (told != NULL) {
        *told = (memory_told_t){.id = id, .refreshed = true};
    }
    return MEMORY_OK;
}

memory_err_t memory_core_forget(memory_t *m, uint16_t id)
{
    const int i = fact_index(m, id);
    if (i < 0) {
        return MEMORY_ERR_NOT_FOUND;
    }
    delete_fact_at(m, (size_t)i);
    return MEMORY_OK;
}

void memory_core_clear(memory_t *m)
{
    while (m->fact_count > 0) {
        delete_fact_at(m, 0);
    }
}

bool memory_core_expire(memory_t *m, quest_time_t now)
{
    if (!now.synced) {
        return false;
    }
    bool changed = false;
    size_t i = 0;
    while (i < m->fact_count) {
        memory_fact_t *f = &m->facts[i];
        if (!f->last_told_at.synced || f->last_told_at.s > now.s) {
            f->last_told_at = now;
            changed = true;
        }
        if (!f->told_at.synced || f->told_at.s > f->last_told_at.s) {
            f->told_at = f->last_told_at;
            changed = true;
        }
        if (f->last_told_at.s <= now.s - MEMORY_EXPIRY_S) {
            delete_fact_at(m, i);
            changed = true;
        } else {
            i++;
        }
    }
    return changed;
}

bool memory_core_mark_archived(memory_t *m, uint16_t id)
{
    const int idx = fact_index(m, id);
    if (idx < 0) {
        return false;
    }
    if (m->facts[idx].archived) {
        return true;
    }
    size_t reserved = m->tombstone_count;
    for (size_t i = 0; i < m->fact_count; i++) {
        reserved += m->facts[i].archived ? 1u : 0u;
    }
    if (reserved >= MEMORY_TOMBSTONES_MAX) {
        return false;
    }
    m->facts[idx].archived = true;
    return true;
}

bool memory_core_drop_tombstone(memory_t *m, uint16_t id)
{
    const int i = tombstone_index(m, id);
    if (i < 0) {
        return false;
    }
    memmove(&m->tombstones[i], &m->tombstones[i + 1],
            (m->tombstone_count - (size_t)i - 1) * sizeof(m->tombstones[0]));
    m->tombstone_count--;
    return true;
}

/* ---- Text ---------------------------------------------------------------- */

size_t memory_core_format_age(quest_time_t then, quest_time_t now, char *out, size_t out_len)
{
    size_t pos = 0;
    if (!then.synced || !now.synced) {
        tsv_appendf(out, out_len, &pos, "?");
        return pos;
    }
    const long long s = now.s > then.s ? (long long)(now.s - then.s) : 0;
    if (s < 3600) {
        tsv_appendf(out, out_len, &pos, "%lld min", s / 60);
    } else if (s < 24 * 3600) {
        tsv_appendf(out, out_len, &pos, "%lld h", s / 3600);
    } else {
        tsv_appendf(out, out_len, &pos, "%lld d", s / (24 * 3600));
    }
    return pos;
}

const char *memory_about_name(memory_about_t about)
{
    return (unsigned)about < MEMORY_ABOUT_COUNT ? k_about_names[about] : "?";
}

bool memory_about_from_name(const char *name, memory_about_t *out)
{
    if (name == NULL) {
        return false;
    }
    for (int a = 0; a < MEMORY_ABOUT_COUNT; a++) {
        if (strcmp(name, k_about_names[a]) == 0) {
            if (out != NULL) {
                *out = (memory_about_t)a;
            }
            return true;
        }
    }
    return false;
}

const char *memory_err_name(memory_err_t err)
{
    switch (err) {
        case MEMORY_OK:
            return "ok";
        case MEMORY_ERR_ARG:
            return "bad argument";
        case MEMORY_ERR_NOT_FOUND:
            return "no such fact";
    }
    return "?";
}

/* ---- Serialise ----------------------------------------------------------- */

size_t memory_core_serialize(const memory_t *m, char *out, size_t out_len)
{
    size_t pos = 0;
    const int v = MEMORY_FORMAT_VERSION;

    tsv_appendf(out, out_len, &pos, "%d\tM\t%u\n", v, (unsigned)m->next_id);
    /* Before the facts, so a file cut short loses facts, not deletions. */
    for (size_t i = 0; i < m->tombstone_count; i++) {
        tsv_appendf(out, out_len, &pos, "%d\tD\t%u\n", v, (unsigned)m->tombstones[i]);
    }
    for (size_t i = 0; i < m->fact_count; i++) {
        const memory_fact_t *f = &m->facts[i];
        tsv_appendf(out, out_len, &pos, "%d\tF\t%u\t%d\t%lld\t%d\t%lld\t%d\t%d\t%s\n", v,
                    (unsigned)f->id, (int)f->about, (long long)f->told_at.s,
                    f->told_at.synced ? 1 : 0, (long long)f->last_told_at.s,
                    f->last_told_at.synced ? 1 : 0, f->archived ? 1 : 0, f->text);
    }
    if (pos >= out_len && out_len > 0) {
        out[0] = '\0';
    }
    return pos;
}

/* ---- Parse --------------------------------------------------------------- */

static void parse_tombstone(memory_t *m, char **f, size_t nf)
{
    long long id;
    if (nf == 3 && tsv_parse_ll(f[2], 1, UINT16_MAX, &id) && tombstone_index(m, (uint16_t)id) < 0 &&
        m->tombstone_count < MEMORY_TOMBSTONES_MAX) {
        m->tombstones[m->tombstone_count++] = (uint16_t)id;
    }
}

static void parse_fact(memory_t *m, char **f, size_t nf)
{
    if (nf != 10) {
        return;
    }
    long long id, about, told, last;
    memory_fact_t fact;
    memset(&fact, 0, sizeof(fact));
    if (!tsv_parse_ll(f[2], 1, UINT16_MAX, &id) ||
        !tsv_parse_ll(f[3], 0, MEMORY_ABOUT_COUNT - 1, &about) ||
        !tsv_parse_ll(f[4], INT64_MIN, INT64_MAX, &told) ||
        !tsv_parse_flag(f[5], &fact.told_at.synced) ||
        !tsv_parse_ll(f[6], INT64_MIN, INT64_MAX, &last) ||
        !tsv_parse_flag(f[7], &fact.last_told_at.synced) || !tsv_parse_flag(f[8], &fact.archived)) {
        return;
    }
    if (fact_index(m, (uint16_t)id) >= 0 || tombstone_index(m, (uint16_t)id) >= 0 ||
        quest_log_clean_text(f[9], fact.text, sizeof(fact.text)) == 0) {
        return;
    }
    fact.id = (uint16_t)id;
    fact.about = (memory_about_t)about;
    fact.told_at.s = told;
    fact.last_told_at.s = last;
    append_fact(m, &fact);
}

size_t memory_core_parse(memory_t *m, const char *buf, size_t len)
{
    memory_core_init(m);
    if (buf == NULL) {
        return 0;
    }

    long long next = 1;
    char line[MEMORY_LINE_BUF];
    char *fields[MEMORY_FIELDS_MAX];
    size_t start = 0;

    while (tsv_next_line(buf, len, &start, line, sizeof(line))) {
        const size_t nf = tsv_split(line, fields, MEMORY_FIELDS_MAX);
        long long version;
        if (nf < 2 || !tsv_parse_ll(fields[0], 0, 1000, &version) ||
            version != MEMORY_FORMAT_VERSION) {
            continue;
        }
        if (strcmp(fields[1], "M") == 0) {
            long long stored;
            if (nf == 3 && tsv_parse_ll(fields[2], 0, UINT16_MAX, &stored)) {
                next = stored;
            }
        } else if (strcmp(fields[1], "D") == 0) {
            parse_tombstone(m, fields, nf);
        } else if (strcmp(fields[1], "F") == 0) {
            parse_fact(m, fields, nf);
        }
    }

    /* If M was lost, continue past the highest id seen. After a wrap that
     * restarts low; memory_core_tell() skips the ids still in use. */
    for (size_t i = 0; i < m->fact_count; i++) {
        next = (long long)m->facts[i].id >= next ? (long long)m->facts[i].id + 1 : next;
    }
    for (size_t i = 0; i < m->tombstone_count; i++) {
        next = (long long)m->tombstones[i] >= next ? (long long)m->tombstones[i] + 1 : next;
    }
    m->next_id = (next > UINT16_MAX || next == 0) ? 1 : (uint16_t)next;
    return m->fact_count;
}
