/**
 * @file esp_heap_caps.h — host-test shim.
 *
 * audio_player.c passes the capability flags to xRingbufferCreateWithCaps(),
 * which the fake ring ignores. self_report.c logs the heap figures; on the
 * host they read as zero.
 */

#ifndef ROBOCAR_HOST_TEST_ESP_HEAP_CAPS_H
#define ROBOCAR_HOST_TEST_ESP_HEAP_CAPS_H

#include <stddef.h>
#include <stdint.h>

#define MALLOC_CAP_DMA (1 << 3)
#define MALLOC_CAP_8BIT (1 << 2)
#define MALLOC_CAP_SPIRAM (1 << 10)
#define MALLOC_CAP_INTERNAL (1 << 11)

static inline size_t heap_caps_get_free_size(uint32_t caps)
{
    (void)caps;
    return 0;
}

static inline size_t heap_caps_get_minimum_free_size(uint32_t caps)
{
    (void)caps;
    return 0;
}

static inline size_t heap_caps_get_largest_free_block(uint32_t caps)
{
    (void)caps;
    return 0;
}

#endif /* ROBOCAR_HOST_TEST_ESP_HEAP_CAPS_H */
