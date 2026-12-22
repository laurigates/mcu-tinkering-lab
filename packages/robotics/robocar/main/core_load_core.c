/**
 * @file core_load_core.c
 * @brief See core_load_core.h.
 */

#include "core_load_core.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

static uint32_t spent_us(const core_load_task_t *prev, size_t n_prev, const core_load_task_t *t)
{
    for (size_t i = 0; i < n_prev; i++) {
        if (prev[i].id == t->id) {
            return t->run_us - prev[i].run_us; /* unsigned: wrap-safe */
        }
    }
    return t->run_us;
}

static unsigned percent(uint32_t us, uint32_t elapsed_us)
{
    return (unsigned)(((uint64_t)us * 100u + elapsed_us / 2u) / elapsed_us);
}

size_t core_load_format(const core_load_task_t *prev, size_t n_prev, const core_load_task_t *now,
                        size_t n_now, uint32_t elapsed_us, int core, char *out, size_t cap)
{
    if (out == NULL || cap == 0u) {
        return 0u;
    }
    out[0] = '\0';
    if (elapsed_us == 0u) {
        return 0u;
    }

    char idle[CORE_LOAD_NAME_MAX];
    snprintf(idle, sizeof(idle), "IDLE%d", core);
    unsigned idle_pct = 0u;
    for (size_t i = 0; i < n_now; i++) {
        if (strcmp(now[i].name, idle) == 0) {
            idle_pct = percent(spent_us(prev, n_prev, &now[i]), elapsed_us);
        }
    }
    size_t len = (size_t)snprintf(out, cap, "%s %u%% |", idle, idle_pct);

    /* Repeated selection of the next largest: a few dozen tasks, no scratch. */
    uint32_t last_us = UINT32_MAX;
    size_t last_i = 0u;
    while (len < cap) {
        bool found = false;
        uint32_t best_us = 0u;
        size_t best_i = 0u;
        for (size_t i = 0; i < n_now; i++) {
            if ((now[i].core != core && now[i].core != CORE_LOAD_ANY_CORE) ||
                strncmp(now[i].name, "IDLE", 4) == 0) {
                continue;
            }
            const uint32_t us = spent_us(prev, n_prev, &now[i]);
            const bool after_last =
                last_us == UINT32_MAX || us < last_us || (us == last_us && i > last_i);
            if (after_last && (!found || us > best_us)) {
                found = true;
                best_us = us;
                best_i = i;
            }
        }
        if (!found || percent(best_us, elapsed_us) == 0u) {
            break;
        }
        len += (size_t)snprintf(out + len, cap - len, " %s%s %u%%", now[best_i].name,
                                now[best_i].core == core ? "" : "*", percent(best_us, elapsed_us));
        last_us = best_us;
        last_i = best_i;
    }
    return len < cap ? len : cap - 1u;
}
