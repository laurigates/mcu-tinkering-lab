/**
 * @file log_mqtt_core.c
 * @brief See log_mqtt_core.h.
 */

#include "log_mqtt_core.h"

#include <stdio.h>

bool log_mqtt_batch_add(log_mqtt_batch_t *b, const char *line, size_t len)
{
    const size_t start = b->len;
    for (size_t i = 0; i < len; i++) {
        if (line[i] == '\r') {
            continue;
        }
        if (b->len + 1 >= b->cap) {
            if (start == 0) {
                break; /* longer than a whole batch: cut */
            }
            b->len = start;
            b->buf[start] = '\0';
            return false;
        }
        b->buf[b->len++] = line[i];
    }
    b->buf[b->len] = '\0';
    return true;
}

bool log_mqtt_batch_note_dropped(log_mqtt_batch_t *b, unsigned dropped)
{
    char note[48];
    const int n = snprintf(note, sizeof(note), "[log_mqtt: %u line(s) dropped]\n", dropped);
    return log_mqtt_batch_add(b, note, (size_t)n);
}

void log_mqtt_batch_reset(log_mqtt_batch_t *b)
{
    b->len = 0;
    b->buf[0] = '\0';
}
