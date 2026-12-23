/** @file FreeRTOS.h
 *  @brief Faked for the llm-telegram host tests. */
#pragma once

#include <stdint.h>
#include <stdlib.h>

typedef uint32_t TickType_t;
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
#define ESP_ERR_INVALID_STATE 0x103
