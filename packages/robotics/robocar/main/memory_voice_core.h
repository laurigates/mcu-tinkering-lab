/**
 * @file memory_voice_core.h
 * @brief What a voice conversation sees of the told facts (ADR-047 §5), and the
 *        Live session's `remember` and `forget` (§4).
 *
 * The clause goes into the Live setup only. The planner's request and the old
 * voice turn's carry the camera image, and a model holding names and a picture
 * guesses who is in view (ADR-047 §2).
 *
 * Pure C; the caller holds the store's lock. Host-tested in
 * test/test_memory_voice_core.c.
 */

#ifndef MEMORY_VOICE_CORE_H
#define MEMORY_VOICE_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "memory_core.h"

#ifdef __cplusplus
extern "C" {
#endif

/** The clause, NUL included. Whole notes only. */
#define MEMORY_CLAUSE_MAX 1024

/** For a conversation that cannot store anything: the old voice turn, and a
 *  Live session with memory off. Without it the model promises to remember. */
#define MEMORY_NO_STORE_LINE                                                       \
    "\nYou cannot store anything for later conversations. If someone asks you to " \
    "remember or forget something, say that you cannot do it now; never promise it."

/** Facts one Live session may add. A forgotten note makes room for one. */
#define MEMORY_STORES_PER_SESSION 3

/** One Live session's view of the memory. Zero it when the session opens. */
typedef struct {
    /** The notes the model has been shown, or has stored itself. */
    uint16_t known[MEMORY_FACTS_MAX + MEMORY_STORES_PER_SESSION];
    /** Per known note: `remember` wrote it for this ask, so `forget` must not. */
    bool written[MEMORY_FACTS_MAX + MEMORY_STORES_PER_SESSION];
    size_t known_count;
    unsigned stored; /**< New facts, less the notes forgotten since. */
    /** The ask's last `remember` was refused, so a correction would lose both. */
    bool store_refused;
} memory_session_t;

/**
 * @brief Render the facts for a conversation's instruction.
 *
 * `self` facts first, then the rest, each most recently told first, as whole
 * lines until the next one does not fit; then how many were left out.
 *
 * @param session Records the notes shown; may be NULL.
 * @return bytes written without the NUL; 0 and an empty string when there are
 *         no facts, @p m is NULL, or @p cap cannot hold one.
 */
size_t memory_voice_clause(const memory_t *m, memory_session_t *session, char *out, size_t cap);

/** What a tool call did, for the caller's log line and its unlock. */
typedef struct {
    bool changed;        /**< The file needs a write. */
    uint16_t id;         /**< The note stored, refreshed or forgotten, else 0. */
    uint16_t evicted_id; /**< Dropped to make room, else 0. */
} memory_voice_did_t;

/**
 * @brief `remember(about, text)`: store a fact, or refresh the one it repeats.
 *
 * Refused with a reason for the model when @p m is NULL (memory off or not
 * mounted), when the session has heard no words, or when it has already stored
 * MEMORY_STORES_PER_SESSION facts. A repeat is not counted, and it takes the
 * new spelling under the old number.
 *
 * @param heard  The session has an input transcript.
 * @param result The tool's answer: the text as stored, to be said back.
 */
memory_voice_did_t memory_voice_remember(memory_t *m, memory_session_t *session, const char *about,
                                         const char *text, bool heard, quest_time_t now,
                                         char *result, size_t cap);

/**
 * @brief `forget(id)`: delete a note this session has been shown.
 *
 * Any other id is refused, even one in the store: the model has not seen that
 * note, so the number is a guess, and a deletion cannot be undone.
 *
 * A correction is a `remember` and a `forget` for one ask, so until the next it
 * is also refused for the note that `remember` just wrote (the correction only
 * changed the spelling) and after a `remember` that stored nothing.
 */
memory_voice_did_t memory_voice_forget(memory_t *m, memory_session_t *session, uint16_t id,
                                       bool heard, char *result, size_t cap);

/** The person has said something new (live_session_t.asks): a `forget` from now
 *  on is a new wish, not the rest of a correction. */
void memory_voice_new_ask(memory_session_t *session);

#ifdef __cplusplus
}
#endif

#endif /* MEMORY_VOICE_CORE_H */
