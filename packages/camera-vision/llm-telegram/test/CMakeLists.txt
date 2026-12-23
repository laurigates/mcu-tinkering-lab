# Host tests for motor_controller.c, without ESP-IDF or hardware.
# CI's ESP32 build runs them when this file exists; locally: just telegram::test
cmake_minimum_required(VERSION 3.16)
project(llm_telegram_host_tests C)

enable_testing()

add_executable(test_motor_controller test_motor_controller.c ../main/motor_controller.c)
target_include_directories(test_motor_controller PRIVATE
    ../main
    fakes
    ../../../components/host-test)
# stdlib.h: ESP-IDF's headers bring it in on the target.
target_compile_options(test_motor_controller PRIVATE -std=gnu11 -Wall -Wextra -Werror -Wno-sign-compare)
target_link_libraries(test_motor_controller PRIVATE m)
add_test(NAME motor_controller COMMAND test_motor_controller)
