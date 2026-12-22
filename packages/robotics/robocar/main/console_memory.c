/**
 * @file console_memory.c
 * @brief The `memory` console command: what people told Teuvo (ADR-047 §5).
 */

#include <stdio.h>
#include <string.h>

#include "console_args.h"
#include "console_handlers.h"
#include "console_line.h"
#include "esp_err.h"
#include "memory_core.h"
#include "memory_store.h"
#include "wall_clock.h"

static void print_summary(const memory_t *m)
{
    printf("memory: %s, %u of %u fact(s), %u bytes on flash; no archive, kept on the robot only\n",
           memory_store_enabled() ? "on" : "off", (unsigned)m->fact_count,
           (unsigned)MEMORY_FACTS_MAX, (unsigned)memory_store_file_bytes());
}

static void print_facts(const memory_t *m, quest_time_t now)
{
    printf("memory: %u fact(s), most recently told last\n", (unsigned)m->fact_count);
    for (size_t i = 0; i < m->fact_count; i++) {
        const memory_fact_t *f = &m->facts[i];
        char age[16];
        memory_core_format_age(f->last_told_at, now, age, sizeof(age));
        printf("  #%u %-6s %7s  %s\n", (unsigned)f->id, memory_about_name(f->about), age, f->text);
    }
}

/**
 * @brief `memory` console command: read and edit the told facts by hand.
 *
 * Every form needs full MQTT access, the bare `memory` included: none is on
 * mqtt_command.c's read-only list (ADR-047 §5).
 */
void handle_memory_cmd(const char *buf)
{
    static const char *const usage =
        "memory: usage: memory | memory list | memory add <person|thing|place|self> <text> |"
        " memory forget <id> | memory clear yes | memory on|off";
    const char *p = console_args_skip_spaces(buf + strlen("memory"));
    char sub[12];
    console_args_next_word(&p, sub, sizeof(sub));

    if (strcmp(sub, "on") == 0 || strcmp(sub, "off") == 0) {
        const bool on = strcmp(sub, "on") == 0;
        const esp_err_t err = memory_store_set_enabled(on);
        printf("memory: %s%s\n", on ? "on" : "off",
               err == ESP_OK ? "" : " until the next boot (saving it to NVS FAILED)");
        return;
    }

    memory_t *m = memory_store_lock();
    if (m == NULL) {
        printf("memory: store %s\n", memory_store_state());
        return;
    }

    bool changed = false;
    memory_err_t err = MEMORY_OK;
    char word[16];
    uint16_t id = 0;
    const quest_time_t now = wall_clock_now();

    if (sub[0] == '\0') {
        print_summary(m);
        printf("  %s\n", usage + strlen("memory: "));
    } else if (strcmp(sub, "list") == 0) {
        print_facts(m, now);
    } else if (strcmp(sub, "add") == 0) {
        memory_about_t about;
        console_args_next_word(&p, word, sizeof(word));
        if (strlen(buf) >= CONSOLE_LINE_MAX - 1) {
            /* command_task() drops the bytes past the line buffer, so a line
             * that fills it may have lost its end. */
            printf("memory: line too long, not stored (at most %d bytes)\n", CONSOLE_LINE_MAX - 2);
        } else if (!memory_about_from_name(word, &about) || *p == '\0') {
            printf("%s\n", usage);
        } else {
            memory_told_t told;
            err = memory_core_tell(m, about, p, now, &told);
            if (err == MEMORY_OK) {
                changed = true;
                printf("memory: %s #%u\n", told.refreshed ? "already known, refreshed" : "stored",
                       (unsigned)told.id);
                if (told.evicted_id != 0) {
                    printf("memory: full, dropped #%u (told longest ago)\n",
                           (unsigned)told.evicted_id);
                }
            }
        }
    } else if (strcmp(sub, "forget") == 0) {
        console_args_next_word(&p, word, sizeof(word));
        if (!console_args_parse_id(word, &id)) {
            printf("%s\n", usage);
        } else {
            err = memory_core_forget(m, id);
            if (err == MEMORY_OK) {
                changed = true;
                printf("memory: forgot #%u\n", (unsigned)id);
            }
        }
    } else if (strcmp(sub, "clear") == 0) {
        console_args_next_word(&p, word, sizeof(word));
        if (strcmp(word, "yes") != 0) {
            printf("memory: `memory clear yes` deletes every fact\n");
        } else {
            memory_core_clear(m);
            changed = true;
            printf("memory: cleared\n");
        }
    } else {
        printf("%s\n", usage);
    }

    if (err != MEMORY_OK) {
        printf("memory: %s\n", memory_err_name(err));
    }
    memory_store_unlock(changed);
}
