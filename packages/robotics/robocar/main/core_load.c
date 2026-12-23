/**
 * @file core_load.c
 * @brief See core_load.h.
 */

#include "core_load.h"

#include "sdkconfig.h"

#ifdef CONFIG_ROBOCAR_CORE_LOAD_LOG

#include <string.h>

#include "core_load_core.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "core_load";

/** Room for every task; uxTaskGetSystemState() returns 0 when short. */
#define MAX_TASKS 48

void core_load_log(void)
{
    static EXT_RAM_BSS_ATTR TaskStatus_t raw[MAX_TASKS];
    static EXT_RAM_BSS_ATTR core_load_task_t snap[2][MAX_TASKS];
    static size_t count[2];
    static int64_t taken_us;
    static unsigned cur;

    const unsigned prev = cur;
    cur ^= 1u;
    /* Walks every stack for its high-water mark with the kernel locked, which
     * is why this is not in a normal build. */
    count[cur] = uxTaskGetSystemState(raw, MAX_TASKS, NULL);
    const int64_t now_us = esp_timer_get_time();
    for (size_t i = 0; i < count[cur]; i++) {
        core_load_task_t *t = &snap[cur][i];
        strlcpy(t->name, raw[i].pcTaskName, sizeof(t->name));
        t->id = (uint32_t)raw[i].xTaskNumber;
        t->core = raw[i].xCoreID == tskNO_AFFINITY ? CORE_LOAD_ANY_CORE : (int)raw[i].xCoreID;
        t->run_us = (uint32_t)raw[i].ulRunTimeCounter;
    }
    if (count[prev] != 0u && count[cur] != 0u) {
        char line[200];
        core_load_format(snap[prev], count[prev], snap[cur], count[cur],
                         (uint32_t)(now_us - taken_us), 1, line, sizeof(line));
        ESP_LOGI(TAG, "%u ms: %s", (unsigned)((now_us - taken_us) / 1000), line);
    }
    taken_us = now_us;
}

#else

void core_load_log(void) {}

#endif /* CONFIG_ROBOCAR_CORE_LOAD_LOG */
