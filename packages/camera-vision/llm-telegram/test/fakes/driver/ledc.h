/** @file ledc.h
 *  @brief LEDC calls the test counts: motor control is simulated, so
 *         motor_controller.c must make none (#1193). */
#pragma once

#include "esp_err.h"

#define LEDC_LOW_SPEED_MODE 0
#define LEDC_INTR_DISABLE 0
#define LEDC_TIMER_8_BIT 8
#define LEDC_AUTO_CLK 0

typedef enum { LEDC_TIMER_0 } ledc_timer_t;
typedef enum { LEDC_CHANNEL_0, LEDC_CHANNEL_1, LEDC_CHANNEL_2, LEDC_CHANNEL_3 } ledc_channel_t;

typedef struct {
    int speed_mode;
    int timer_num;
    int duty_resolution;
    int freq_hz;
    int clk_cfg;
} ledc_timer_config_t;

typedef struct {
    int speed_mode;
    int channel;
    int timer_sel;
    int intr_type;
    int gpio_num;
    int duty;
    int hpoint;
} ledc_channel_config_t;

esp_err_t ledc_timer_config(const ledc_timer_config_t *cfg);
esp_err_t ledc_channel_config(const ledc_channel_config_t *cfg);
esp_err_t ledc_set_duty(int mode, int channel, int duty);
esp_err_t ledc_update_duty(int mode, int channel);
esp_err_t ledc_stop(int mode, int channel, int idle_level);
