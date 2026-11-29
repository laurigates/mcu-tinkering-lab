/**
 * @file power_setting.h
 * @brief Per-robot switch for the carrier's pack monitor and low-pack cutoff, in NVS.
 *
 * HOLD is driven at boot on every build (power_latch.c), which does nothing
 * where D7 is open. What must not run on a hand-wired robot is the pack
 * monitor: its divider pin floats there, and the noise can end in a false
 * low-pack shutdown. A compile-time flag could not tell the two apart after an
 * OTA, since releases are built once for every robot, so the choice lives in
 * NVS and survives updates. Set it from the serial console with
 * `power monitor on|off`; it applies at the next boot.
 */
#pragma once

#include <stdbool.h>

#include "esp_err.h"

/** True when NVS says this robot has the carrier's pack monitor. Off when the
 *  key is missing or NVS cannot be read. Call after nvs_flash_init(). */
bool power_setting_monitor_enabled(void);

/** Store the setting; it takes effect at the next boot. */
esp_err_t power_setting_set_monitor(bool enabled);
