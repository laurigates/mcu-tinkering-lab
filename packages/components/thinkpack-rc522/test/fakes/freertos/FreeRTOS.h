/** @file FreeRTOS.h
 *  @brief Faked for the thinkpack-rc522 suite. */
#pragma once

#include <stdint.h>

typedef uint32_t TickType_t;
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
