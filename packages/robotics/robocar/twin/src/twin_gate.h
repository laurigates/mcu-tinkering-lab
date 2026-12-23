/**
 * @file twin_gate.h
 * @brief What sits under the firmware's attended window in the twin.
 *
 * gemini_gate.c and gemini_gate_core.c are compiled unmodified. On the robot
 * they read the reset reason and NVS from ESP-IDF; twin_gate.c supplies both,
 * behind the headers in shims/.
 */
#pragma once

#include <stdbool.h>

/**
 * @brief Say why the robot booted, before gemini_gate_init() asks.
 *
 * @param attended  true: a power-on, which opens the window. false: a panic
 *                  reset, which leaves it closed until someone is there.
 */
void twin_gate_set_boot(bool attended);
