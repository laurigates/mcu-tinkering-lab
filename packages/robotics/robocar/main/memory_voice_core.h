/**
 * @file memory_voice_core.h
 * @brief What a voice conversation gets to see of the told facts (ADR-047 §5).
 *
 * The clause goes into the Live setup and into the old voice turn's system
 * prompt, never into the planner's: that request carries the camera image, and
 * a model holding names and a picture guesses who is in view (ADR-047 §2).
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

/**
 * @brief Render the facts for a conversation's instruction.
 *
 * `self` facts first, then the rest, each most recently told first, as whole
 * lines until the next one does not fit; then how many were left out.
 *
 * @return bytes written without the NUL; 0 and an empty string when there are
 *         no facts, @p m is NULL, or @p cap cannot hold one.
 */
size_t memory_voice_clause(const memory_t *m, char *out, size_t cap);

#ifdef __cplusplus
}
#endif

#endif /* MEMORY_VOICE_CORE_H */
