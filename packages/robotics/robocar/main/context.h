/**
 * @file context.h
 * @brief The robot's shared context ring behind a mutex (ADR-043 step 2).
 *
 * Writers: the Live session and the voice turn (what was heard and answered),
 * the planner (remarks and toy greetings). Readers: the planner prompt and
 * each Live session's setup. See context_core.h for what goes in and why.
 */
#ifndef CONTEXT_H
#define CONTEXT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "context_core.h"

/** Create the mutex and empty the ring. Until it runs every call is a no-op. */
void context_init(void);

/** Add a line now. */
void context_note(context_kind_t kind, const char *text);

/** The ring rendered for a prompt (context_ring_lines()). */
size_t context_lines(char *out, size_t cap);

/** A person's words were added at or after @p since_ms. */
bool context_heard_since(uint32_t since_ms);

#endif /* CONTEXT_H */
