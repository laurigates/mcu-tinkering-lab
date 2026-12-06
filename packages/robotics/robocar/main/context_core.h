/**
 * @file context_core.h
 * @brief A short shared memory of what was said, read by the planner and Live (ADR-043 step 2).
 *
 * Every Gemini request is stateless, and before this ring the planner never
 * saw what a person said to the robot, and a Live session never saw what the
 * planner had remarked or which toys it had greeted. The ring keeps the last
 * CONTEXT_ENTRIES lines of four kinds, as plain text so any writer (the HTTP
 * planner, a Live session, a later streaming ER model) can add to it, and
 * renders them as one clause both prompts carry.
 *
 * Only what actually happened goes in: a transcript the server returned, a
 * line the robot posted to the speaker. A Live turn the model answered with
 * `wait` leaves no entry, so talk not meant for the robot does not become
 * something the planner follows up on.
 *
 * Pure C, no ESP-IDF, no lock: context.c holds the robot's ring behind a
 * mutex; the host tests use their own.
 */
#ifndef CONTEXT_CORE_H
#define CONTEXT_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** Lines kept. A Live exchange is two, so this holds about four exchanges. */
#define CONTEXT_ENTRIES 8
/** Bytes per line, NUL included; a longer line is cut on a UTF-8 boundary. */
#define CONTEXT_TEXT_MAX 160
/** Lines older than this are left out of the clause (5 min). */
#define CONTEXT_MAX_AGE_MS (5u * 60u * 1000u)
/** The rendered lines, NUL included. Whole lines are dropped, oldest first,
 *  to fit; never a fragment. */
#define CONTEXT_CLAUSE_MAX 768

typedef enum {
    CONTEXT_HEARD = 0,    /**< a person's words, from the Live input transcript */
    CONTEXT_SAID_LIVE,    /**< the robot's answer in a Live session or voice turn */
    CONTEXT_SAID_PLANNER, /**< a planner remark posted to the speaker */
    CONTEXT_SAID_TOY,     /**< a toy greeting: "<toy>: <line>" */
    CONTEXT_SAW,          /**< a describe_view answer: what the camera showed */
    CONTEXT_KIND_COUNT,
} context_kind_t;

typedef struct {
    uint32_t ms;
    uint8_t kind;
    char text[CONTEXT_TEXT_MAX];
} context_entry_t;

typedef struct {
    context_entry_t entries[CONTEXT_ENTRIES];
    uint32_t count; /**< entries ever added; the newest is at (count - 1) % N */
} context_ring_t;

void context_ring_init(context_ring_t *ring);

/** Add a line. NULL, empty or whitespace-only text is ignored. Quotes become
 *  apostrophes, backslashes slashes, and control characters spaces, so a
 *  transcript cannot close the quote it is rendered in. */
void context_ring_add(context_ring_t *ring, context_kind_t kind, const char *text, uint32_t now_ms);

/**
 * Render the lines no older than CONTEXT_MAX_AGE_MS, oldest first, as
 * `<age> ago, <who>: "<text>"; ` each. Whole lines are dropped, oldest first,
 * until the rest fit in @p cap.
 * @return bytes written, without the NUL (0 and an empty string when none).
 */
size_t context_ring_lines(const context_ring_t *ring, uint32_t now_ms, char *out, size_t cap);

/** True when a person's words (CONTEXT_HEARD) were added at or after
 *  @p since_ms and are no older than CONTEXT_MAX_AGE_MS. */
bool context_ring_heard_since(const context_ring_t *ring, uint32_t since_ms, uint32_t now_ms);

/** "heard", "live", "remark", "toy", "saw", or "?". */
const char *context_kind_name(context_kind_t kind);

#endif /* CONTEXT_CORE_H */
