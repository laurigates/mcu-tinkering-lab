/** @file FreeRTOS.h
 *  @brief Faked for the wifi-sta suite; see fakes.h. */
#pragma once

#include <stdint.h>

typedef uint32_t TickType_t;
#define BIT0 1u
#define BIT1 2u
#define BIT2 4u
#define pdFALSE 0
#define portMAX_DELAY 0xffffffffu
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
