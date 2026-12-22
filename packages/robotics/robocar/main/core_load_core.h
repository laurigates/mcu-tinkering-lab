/**
 * @file core_load_core.h
 * @brief Turns two snapshots of the task run-time counters into one log line:
 *        who had a core between them, and how much was left idle.
 *
 * Pure C; core_load.c takes the snapshots.
 */

#ifndef CORE_LOAD_CORE_H
#define CORE_LOAD_CORE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CORE_LOAD_NAME_MAX 16
/** core_load_task_t::core of a task that may run on either core. */
#define CORE_LOAD_ANY_CORE (-1)

typedef struct {
    char name[CORE_LOAD_NAME_MAX];
    uint32_t id; /**< Unique per task created, so a reused name is a new task. */
    int core;
    uint32_t run_us; /**< Counter value; wraps. */
} core_load_task_t;

/**
 * @brief Format the load of @p core between two snapshots, busiest first:
 *        `IDLE1 4% | gemini_tts 51% planner 38% tiT* 5%`.
 *
 * Tasks under 1 % are left out. A task marked `*` is not pinned, so part of its
 * time may have been on the other core. A task missing from @p prev started in
 * between and is charged its whole counter.
 *
 * @return Length written, truncated to @p cap.
 */
size_t core_load_format(const core_load_task_t *prev, size_t n_prev, const core_load_task_t *now,
                        size_t n_now, uint32_t elapsed_us, int core, char *out, size_t cap);

#ifdef __cplusplus
}
#endif

#endif /* CORE_LOAD_CORE_H */
