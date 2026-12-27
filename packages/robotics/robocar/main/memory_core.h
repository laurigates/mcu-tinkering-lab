/**
 * @file memory_core.h
 * @brief Teuvo's told facts: the records, caps, expiry and file format (ADR-047).
 *
 * A fact is a short text a person told him ("The plant is called Pekka"), not
 * something he found himself, which is a quest note (quest_log_core.h). Pure C
 * with no ESP-IDF dependency: the caller owns the clock and the storage.
 * `memory_store.c` is the firmware glue (mutex, SPIFFS, the on/off switch).
 *
 * Facts are kept in the order they were last told, oldest first. That order is
 * what the cap evicts by, so it needs no synced clock; only expiry does.
 *
 * ## File format
 *
 * One record per line, tab-separated, every line starting with the format
 * version, as in quest_log_core.h and with the same guarantees: a torn last
 * line, a malformed line and a line from another version are skipped.
 *
 *     1  M  <next_id>
 *     1  D  <id>                        a tombstone, see below
 *     1  F  <id>  <about>  <told_s>  <told_synced>  <last_s>  <last_synced>
 *           <archived>  <text>
 *
 * ## The archive
 *
 * Each fact is to have a retained MQTT message (ADR-047 §3, step 4). A fact
 * whose message may be on the broker is marked `archived`; deleting it leaves
 * a tombstone, the id whose message still has to be cleared. Ids are never
 * restarted, `clear` included, since a reused id would overwrite another
 * fact's message.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "quest_log_core.h" /* quest_time_t, quest_log_clean_text() */

#ifdef __cplusplus
extern "C" {
#endif

#define MEMORY_FORMAT_VERSION 1

/** Text cap in bytes, excluding the NUL. Cut at a UTF-8 character boundary. */
#define MEMORY_TEXT_MAX 160
/** Facts kept. One more evicts the fact told longest ago. */
#define MEMORY_FACTS_MAX 48
/** Tombstones kept. memory_core_mark_archived() holds archived facts plus
 *  tombstones to this, so a deletion always has room for its tombstone. */
#define MEMORY_TOMBSTONES_MAX MEMORY_FACTS_MAX
/** A fact not told again for this long is deleted. */
#define MEMORY_EXPIRY_S (180LL * 24 * 3600)

/** Word similarity (dialogue_style_similarity(), percent) at which a new text
 *  repeats a stored fact. 100 means the same words, ignoring order, case and
 *  punctuation. The lower thresholds used for speech and quest notes would
 *  lose corrections here: "The plant is called Ville" is 80 % similar to "The
 *  plant is called Pekka". */
#define MEMORY_REPEAT_PCT 100

/** The largest file memory_core_serialize() can produce. */
#define MEMORY_LINE_MARGIN 96
#define MEMORY_SERIALIZED_MAX                                          \
    (MEMORY_LINE_MARGIN + MEMORY_TOMBSTONES_MAX * MEMORY_LINE_MARGIN + \
     MEMORY_FACTS_MAX * (MEMORY_LINE_MARGIN + MEMORY_TEXT_MAX))

typedef enum {
    MEMORY_ABOUT_PERSON = 0,
    MEMORY_ABOUT_THING,
    MEMORY_ABOUT_PLACE,
    MEMORY_ABOUT_SELF, /**< how he should behave */
    MEMORY_ABOUT_COUNT
} memory_about_t;

typedef enum {
    MEMORY_OK = 0,
    MEMORY_ERR_ARG, /**< bad about, empty text, NULL */
    MEMORY_ERR_NOT_FOUND,
} memory_err_t;

typedef struct {
    uint16_t id; /**< 0 marks an unused slot */
    memory_about_t about;
    quest_time_t told_at;
    quest_time_t last_told_at;
    bool archived; /**< its message may be on the broker */
    char text[MEMORY_TEXT_MAX + 1];
} memory_fact_t;

/** Everything remembered. About 9 kB; the firmware keeps it in PSRAM. */
typedef struct {
    memory_fact_t facts[MEMORY_FACTS_MAX]; /**< told longest ago first */
    size_t fact_count;
    uint16_t tombstones[MEMORY_TOMBSTONES_MAX]; /**< oldest first */
    size_t tombstone_count;
    uint16_t next_id;
} memory_t;

/** What memory_core_tell() did. */
typedef struct {
    uint16_t id;
    bool refreshed;      /**< a repeat: no fact was added */
    uint16_t evicted_id; /**< the fact dropped to make room, or 0 */
} memory_told_t;

void memory_core_init(memory_t *m);

/** Store a fact, or refresh the one it repeats: that fact keeps its id and
 *  told_at, and takes the new wording, @p about and time. @p told may be NULL. */
memory_err_t memory_core_tell(memory_t *m, memory_about_t about, const char *text, quest_time_t now,
                              memory_told_t *told);

/** Rewrite fact @p id: it keeps its number, so a correction adds and evicts
 *  nothing. When another fact already says @p text, that one is refreshed and
 *  @p id is deleted. On an error nothing changes. @p told may be NULL. */
memory_err_t memory_core_correct(memory_t *m, uint16_t id, memory_about_t about, const char *text,
                                 quest_time_t now, memory_told_t *told);

/** Delete one fact, leaving a tombstone if it was archived. */
memory_err_t memory_core_forget(memory_t *m, uint16_t id);

/** Delete every fact, leaving a tombstone for each archived one. */
void memory_core_clear(memory_t *m);

/**
 * Delete the facts not told for MEMORY_EXPIRY_S. Does nothing until @p now is
 * synced. A fact told before the clock synced, or stamped later than @p now by
 * a clock that was wrong, first gets @p now as its time, so it expires late
 * rather than never.
 *
 * @return true when anything changed and the file needs a write.
 */
bool memory_core_expire(memory_t *m, quest_time_t now);

const memory_fact_t *memory_core_find(const memory_t *m, uint16_t id);

/** Mark a fact as archived. Call before publishing it, so that a reset in
 *  between leaves a needless tombstone rather than an orphaned message.
 *  @return false for an unknown id, or while pending tombstones leave no room:
 *  clear those on the broker first. */
bool memory_core_mark_archived(memory_t *m, uint16_t id);

/** Drop the tombstone of @p id once its message is cleared. @return false if
 *  there is none. */
bool memory_core_drop_tombstone(memory_t *m, uint16_t id);

/** Write everything as text. @return the length needed, excluding the NUL; at
 *  or past @p out_len, @p out is left empty. */
size_t memory_core_serialize(const memory_t *m, char *out, size_t out_len);

/** Replace @p m with what @p buf holds. @return the facts loaded. */
size_t memory_core_parse(memory_t *m, const char *buf, size_t len);

/** How long ago @p then was: "5 min", "3 h", "12 d", or "?" when either time
 *  is not synced. */
size_t memory_core_format_age(quest_time_t then, quest_time_t now, char *out, size_t out_len);

const char *memory_about_name(memory_about_t about);
bool memory_about_from_name(const char *name, memory_about_t *out);
const char *memory_err_name(memory_err_t err);

#ifdef __cplusplus
}
#endif
