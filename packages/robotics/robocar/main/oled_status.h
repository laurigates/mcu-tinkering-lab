/**
 * @file oled_status.h
 * @brief Status screen and selectable views on the 0.91-inch SSD1306 (TCA9548A channel 1).
 *
 * Four rows, refreshed by peripheral_task once a second: the IP address, which
 * I2C peripherals came up, the planner's state and spend, and both
 * rangefinders. The rows are built by oled_status_core.c; this file reads the
 * live accessors and pushes the result through oled.c, which writes only the
 * pages that changed.
 *
 * `oled view <name> [seconds]` shows another view instead (oled_view_core.h).
 *
 * Optional like every peripheral behind the bus: with no panel fitted,
 * oled_status_init() returns ESP_ERR_NOT_FOUND and oled_status_refresh() does
 * nothing.
 */

#pragma once

#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Probe and initialise the panel, then show a boot splash.
 *
 * @return ESP_OK with a panel; ESP_ERR_NOT_FOUND when nothing answers at
 *         OLED_I2C_ADDR; ESP_ERR_INVALID_STATE when the I2C bus is not up.
 */
esp_err_t oled_status_init(void);

/** Read what the current view shows and redraw. A no-op when the panel is absent. */
void oled_status_refresh(void);

/** Time between redraws of the current view, in ms. */
uint32_t oled_status_refresh_period_ms(void);

/** The `oled` console command (console_handlers.h) is in this file too. */

#ifdef __cplusplus
}
#endif
