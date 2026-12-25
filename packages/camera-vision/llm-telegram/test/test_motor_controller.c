/**
 * @file test_motor_controller.c
 * @brief The simulated motors keep state and touch no hardware.
 *
 * LEDC timer 0 and channel 0 clock the camera (camera_handler.c), and GPIO12
 * to 15 are the ESP32-CAM's microSD bus. motor_controller.c used to configure
 * all of them, after camera_init() had started the clock (#1193).
 */
#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "motor_controller.h"
#include "unity_compat.h"

static int ledc_calls;
static uint32_t delayed_ms;

esp_err_t ledc_timer_config(const ledc_timer_config_t *cfg)
{
    (void)cfg;
    ledc_calls++;
    return ESP_OK;
}

esp_err_t ledc_channel_config(const ledc_channel_config_t *cfg)
{
    (void)cfg;
    ledc_calls++;
    return ESP_OK;
}

esp_err_t ledc_set_duty(int mode, int channel, int duty)
{
    (void)mode;
    (void)channel;
    (void)duty;
    ledc_calls++;
    return ESP_OK;
}

esp_err_t ledc_update_duty(int mode, int channel)
{
    (void)mode;
    (void)channel;
    ledc_calls++;
    return ESP_OK;
}

esp_err_t ledc_stop(int mode, int channel, int idle_level)
{
    (void)mode;
    (void)channel;
    (void)idle_level;
    ledc_calls++;
    return ESP_OK;
}

void vTaskDelay(TickType_t ticks)
{
    delayed_ms += ticks;
}

TickType_t xTaskGetTickCount(void)
{
    return 0;
}

static void test_commands_need_init(void)
{
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_STATE, motor_execute_command(MOTOR_CMD_FORWARD, 180, 0));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_STATE, motor_set_speeds(1, 1));
    TEST_ASSERT_EQUAL_INT(ESP_OK, motor_controller_init());
}

static void test_command_sets_the_simulated_speeds(void)
{
    TEST_ASSERT_EQUAL_INT(ESP_OK, motor_execute_command(MOTOR_CMD_ROTATE_LEFT, 180, 0));
    motor_status_t s = motor_get_status();
    TEST_ASSERT_EQUAL_INT(-180, s.left_speed);
    TEST_ASSERT_EQUAL_INT(180, s.right_speed);
    TEST_ASSERT_TRUE(s.is_running);
}

static void test_timed_command_waits_then_stops(void)
{
    delayed_ms = 0;
    TEST_ASSERT_EQUAL_INT(ESP_OK, motor_execute_command(MOTOR_CMD_FORWARD, 180, 2000));
    TEST_ASSERT_EQUAL_UINT32(2000, delayed_ms);
    motor_status_t s = motor_get_status();
    TEST_ASSERT_EQUAL_INT(0, s.left_speed);
    TEST_ASSERT_FALSE(s.is_running);
}

static void test_set_speeds_clamps(void)
{
    TEST_ASSERT_EQUAL_INT(ESP_OK, motor_set_speeds(300, -300));
    motor_status_t s = motor_get_status();
    TEST_ASSERT_EQUAL_INT(255, s.left_speed);
    TEST_ASSERT_EQUAL_INT(-255, s.right_speed);
}

static void test_no_ledc_call_from_init_to_cleanup(void)
{
    motor_controller_cleanup();
    TEST_ASSERT_EQUAL_INT(0, ledc_calls);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_commands_need_init);
    RUN_TEST(test_command_sets_the_simulated_speeds);
    RUN_TEST(test_timed_command_waits_then_stops);
    RUN_TEST(test_set_speeds_clamps);
    RUN_TEST(test_no_ledc_call_from_init_to_cleanup);
    return UNITY_END();
}
