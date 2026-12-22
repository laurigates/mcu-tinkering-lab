/**
 * @file store_file.h
 * @brief Load and replace a small file whole, safely across a power loss.
 *
 * A save writes a temporary file, removes the old one (SPIFFS refuses a rename
 * onto an existing name) and renames. A power loss leaves one of three states,
 * and the load handles each:
 *
 *   - only the file: the normal case;
 *   - both: the temporary may be partial, so the file is read and the
 *     temporary removed;
 *   - only the temporary: it was complete (removal comes after fclose), so it
 *     is read.
 *
 * Standard C and stat() only, so the host suite runs it. Flash access: never
 * call it from a task with a PSRAM stack.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    STORE_FILE_OK = 0,
    STORE_FILE_ABSENT,     /**< load: neither file exists */
    STORE_FILE_UNREADABLE, /**< load: it exists but does not open */
    STORE_FILE_ERR_CREATE, /**< save: the old file is untouched */
    STORE_FILE_ERR_WRITE,  /**< save: the old file is untouched */
    STORE_FILE_ERR_RENAME, /**< save: the temporary holds the new content */
} store_file_err_t;

/** Read the file into @p buf, NUL-terminated, at most @p size - 1 bytes. */
store_file_err_t store_file_load(const char *path, const char *temp, char *buf, size_t size,
                                 size_t *len);

/** Replace the file with @p len bytes of @p data. */
store_file_err_t store_file_save(const char *path, const char *temp, const char *data, size_t len);

const char *store_file_err_name(store_file_err_t err);

#ifdef __cplusplus
}
#endif
