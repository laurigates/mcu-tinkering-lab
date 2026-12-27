/**
 * @file memory_store.h
 * @brief Teuvo's told facts on the robot: file, mutex, on/off switch (ADR-047 §3).
 *
 * Firmware glue around memory_core.c. The facts live in PSRAM and in
 * `/quest/memory.tsv`, on the partition the quest log mounts. quest_store's
 * task does the flash work for both files, so this adds no task and no
 * internal RAM for a stack.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "esp_err.h"
#include "memory_core.h"
#include "memory_voice_core.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Allocate the store and read the switch from NVS. Call before
 *  quest_store_start(), whose task loads the file. Non-fatal for the boot. */
esp_err_t memory_store_init(void);

/** Lock the facts for reading or changing, with the expired ones already
 *  deleted. Touches no flash, so a task with a PSRAM stack may call it.
 *  @return NULL while loading or when storage is unavailable; then do not call
 *  memory_store_unlock(). */
memory_t *memory_store_lock(void);

/** Release the lock. @p changed schedules a write of the file. */
void memory_store_unlock(bool changed);

/** One line on where the store is: loading, ready, or why it is unavailable. */
const char *memory_store_state(void);

/** Bytes of the file as last written or read, 0 before. */
size_t memory_store_file_bytes(void);

/** The `memory on|off` switch, on by default. Off means no tool, no clause and
 *  no publishing (ADR-047 §5); the stored facts stay. */
bool memory_store_enabled(void);

/** Set the switch, for this boot and in NVS. Not from a PSRAM-stack task. */
esp_err_t memory_store_set_enabled(bool enabled);

/** The facts as a voice conversation's instruction carries them
 *  (memory_voice_clause()). @p session may be NULL.
 *  @return false, with @p out empty, while memory is off or unavailable: then
 *  the conversation can store nothing either. */
bool memory_store_voice_clause(memory_session_t *session, char *out, size_t cap);

/** The Live session's `remember` and `forget` (memory_voice_core.h), logged by
 *  id. Touch no flash. */
void memory_store_voice_remember(memory_session_t *session, const char *about, const char *text,
                                 uint16_t replaces, bool heard, char *result, size_t cap);
void memory_store_voice_forget(memory_session_t *session, uint16_t id, bool heard, char *result,
                               size_t cap);

/* ---- For quest_store.c's task only ---------------------------------------- */

/** The mount succeeded, load the file; or it failed, stay unavailable. */
void memory_store_on_mount(bool mounted);

/** Expire old facts, then write the file if anything changed since the last
 *  successful write. */
void memory_store_service(void);

#ifdef __cplusplus
}
#endif
