/**
 * @file context.c
 * @brief The robot's shared context ring behind a mutex. See context.h.
 */

#include "context.h"

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

/* File scope, not on any task's stack: 8 lines of 160 bytes. */
static context_ring_t s_ring;
static SemaphoreHandle_t s_lock;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

void context_init(void)
{
    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
    }
    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        context_ring_init(&s_ring);
        xSemaphoreGive(s_lock);
    }
}

void context_note(context_kind_t kind, const char *text)
{
    if (s_lock == NULL) {
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    context_ring_add(&s_ring, kind, text, now_ms());
    xSemaphoreGive(s_lock);
}

size_t context_lines(char *out, size_t cap)
{
    if (out != NULL && cap > 0u) {
        out[0] = '\0';
    }
    if (s_lock == NULL) {
        return 0u;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    const size_t n = context_ring_lines(&s_ring, now_ms(), out, cap);
    xSemaphoreGive(s_lock);
    return n;
}

bool context_heard_since(uint32_t since_ms)
{
    if (s_lock == NULL) {
        return false;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    const bool heard = context_ring_heard_since(&s_ring, since_ms, now_ms());
    xSemaphoreGive(s_lock);
    return heard;
}
