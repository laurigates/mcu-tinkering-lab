/**
 * @file store_file.c
 * @brief Whole-file load and replace (see store_file.h).
 */

#include "store_file.h"

#include <stdio.h>
#include <sys/stat.h>

static bool file_exists(const char *path)
{
    struct stat st;
    return stat(path, &st) == 0;
}

store_file_err_t store_file_load(const char *path, const char *temp, char *buf, size_t size,
                                 size_t *len)
{
    *len = 0;
    buf[0] = '\0';
    const bool have_main = file_exists(path);
    const bool have_temp = file_exists(temp);
    if (!have_main && !have_temp) {
        return STORE_FILE_ABSENT;
    }
    FILE *f = fopen(have_main ? path : temp, "r");
    if (f != NULL) {
        *len = fread(buf, 1, size - 1, f);
        fclose(f);
        buf[*len] = '\0';
    }
    if (have_main && have_temp) {
        remove(temp); /* a write that did not finish */
    }
    return f != NULL ? STORE_FILE_OK : STORE_FILE_UNREADABLE;
}

store_file_err_t store_file_save(const char *path, const char *temp, const char *data, size_t len)
{
    FILE *f = fopen(temp, "w");
    if (f == NULL) {
        return STORE_FILE_ERR_CREATE;
    }
    const size_t written = fwrite(data, 1, len, f);
    const int closed = fclose(f);
    if (written != len || closed != 0) {
        remove(temp);
        return STORE_FILE_ERR_WRITE;
    }
    remove(path);
    return rename(temp, path) == 0 ? STORE_FILE_OK : STORE_FILE_ERR_RENAME;
}

const char *store_file_err_name(store_file_err_t err)
{
    switch (err) {
        case STORE_FILE_OK:
            return "ok";
        case STORE_FILE_ABSENT:
            return "no file";
        case STORE_FILE_UNREADABLE:
            return "cannot open the file";
        case STORE_FILE_ERR_CREATE:
            return "cannot create the temporary file; the old file is kept";
        case STORE_FILE_ERR_WRITE:
            return "write failed; the old file is kept";
        case STORE_FILE_ERR_RENAME:
            return "rename failed; the temporary file holds the new content";
    }
    return "?";
}
