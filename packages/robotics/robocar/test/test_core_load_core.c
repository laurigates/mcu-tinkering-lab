/**
 * @file test_core_load_core.c
 * @brief Host tests for the core load line (issue #1346).
 */

#include "core_load_core.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define EXPECT(got, want)                                                                     \
    do {                                                                                      \
        if (strcmp((got), (want)) != 0) {                                                     \
            printf("FAIL: %s:%d\n  got  %s\n  want %s\n", __FILE__, __LINE__, (got), (want)); \
            exit(1);                                                                          \
        }                                                                                     \
    } while (0)

int main(void)
{
    const core_load_task_t a[] = {
        {"IDLE0", 1, 0, 0},       {"IDLE1", 2, 1, 1000},
        {"planner", 3, 1, 500},   {"gemini_tts", 4, 1, 0xFFFFFF00u},
        {"tiT", 5, -1, 0},        {"reactive_ctrl", 6, 0, 0},
        {"live_ws", 7, 1, 90000},
    };
    const core_load_task_t b[] = {
        {"IDLE0", 1, 0, 90000},         {"IDLE1", 2, 1, 5000}, /* 4 % */
        {"planner", 3, 1, 20500},                              /* 20 % */
        {"gemini_tts", 4, 1, 49744},                           /* 50 %, across the counter's wrap */
        {"tiT", 5, -1, 5000},                                  /* unpinned */
        {"reactive_ctrl", 6, 0, 30000},                        /* the other core */
        {"live_ws", 8, 1, 20000},                              /* a new task under an old name */
        {"power", 9, 1, 100},                                  /* below 1 % */
    };
    char line[120];
    size_t n = core_load_format(a, 7, b, 8, 100000, 1, line, sizeof(line));
    EXPECT(line, "IDLE1 4% | gemini_tts 50% planner 20% live_ws 20% tiT* 5%");
    if (n != strlen(line)) {
        printf("FAIL: length\n");
        return 1;
    }

    char small[16];
    n = core_load_format(a, 7, b, 8, 100000, 1, small, sizeof(small));
    EXPECT(small, "IDLE1 4% | gemi");
    if (n != 15) {
        printf("FAIL: truncated length\n");
        return 1;
    }
    core_load_format(a, 7, b, 8, 0, 1, line, sizeof(line));
    EXPECT(line, "");
    printf("core_load_core: all tests passed\n");
    return 0;
}
