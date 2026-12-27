/**
 * @file live_memory_host.c
 * @brief The robot's Live setup and memory tools on the workstation, for
 *        tools/live-probe/memory_probe.py.
 *
 * Reads one tab-separated command a line and answers each that asks for one
 * with one line. The probe therefore sends the model the setup the firmware
 * builds and the tool answers it gives, not a copy of them.
 *
 *     told <about> <text>              store a fact beforehand; no answer
 *     setup                            the setup message, as JSON
 *     remember <heard> <about> <text>  the tool's answer
 *     forget <heard> <id>              the tool's answer
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "live_proto.h"
#include "memory_voice_core.h"
#include "voice_history.h"
#include "voice_persona.h"

static memory_t s_mem;
static memory_session_t s_session;

static quest_time_t now(void)
{
    return quest_time_from(QUEST_LOG_EPOCH_VALID_S, 0);
}

/** live_session.c's build_setup(), without the lines of the last minutes. */
static void print_setup(void)
{
    char clause[MEMORY_CLAUSE_MAX];
    const voice_persona_t *p = voice_persona_at(VOICE_PERSONA_FI_1950);
    memset(&s_session, 0, sizeof(s_session));
    memory_voice_clause(&s_mem, &s_session, clause, sizeof(clause));
    char *text =
        live_proto_build_instruction(p->name, p->text_brief, p->tts_style, p->language_code);
    text = voice_history_append(text, clause);
    text = voice_history_append(text, MEMORY_STORE_LINE);
    char *setup = live_proto_build_setup(LIVE_PROTO_MODEL, p->voice, text, true, true);
    puts(setup ? setup : "");
    free(setup);
    free(text);
}

/** As live_proto.c: 0 for anything that is not a note's number. */
static uint16_t note_number(const char *s)
{
    const unsigned long id = strtoul(s, NULL, 10);
    return id <= UINT16_MAX ? (uint16_t)id : 0;
}

int main(void)
{
    char line[1024];
    char result[336];
    memory_core_init(&s_mem);
    while (fgets(line, sizeof(line), stdin)) {
        line[strcspn(line, "\n")] = '\0';
        char *f[5] = {line, "", "", "", ""};
        for (int i = 1; i < 5; i++) {
            char *tab = strchr(f[i - 1], '\t');
            if (!tab) {
                break;
            }
            *tab = '\0';
            f[i] = tab + 1;
        }
        if (strcmp(f[0], "told") == 0) {
            memory_about_t about;
            if (!memory_about_from_name(f[1], &about) ||
                memory_core_tell(&s_mem, about, f[2], now(), NULL) != MEMORY_OK) {
                fprintf(stderr, "bad fact: %s / %s\n", f[1], f[2]);
                return 1;
            }
        } else if (strcmp(f[0], "setup") == 0) {
            print_setup();
        } else if (strcmp(f[0], "remember") == 0) {
            memory_voice_remember(&s_mem, &s_session, f[2], f[3], note_number(f[4]),
                                  strcmp(f[1], "1") == 0, now(), result, sizeof(result));
            puts(result);
        } else if (strcmp(f[0], "forget") == 0) {
            memory_voice_forget(&s_mem, &s_session, note_number(f[2]), strcmp(f[1], "1") == 0,
                                result, sizeof(result));
            puts(result);
        } else {
            fprintf(stderr, "unknown command: %s\n", f[0]);
            return 1;
        }
        fflush(stdout);
    }
    return 0;
}
