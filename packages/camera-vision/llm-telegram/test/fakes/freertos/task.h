/** @file task.h
 *  @brief Faked for the llm-telegram host tests. */
#pragma once

#include "FreeRTOS.h"

void vTaskDelay(TickType_t ticks);
TickType_t xTaskGetTickCount(void);
