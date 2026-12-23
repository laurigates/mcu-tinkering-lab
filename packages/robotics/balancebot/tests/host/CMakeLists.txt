# Host-side unit tests for the pure control-logic modules (no Pico SDK).
# Build with the system compiler:
#   cmake -S tests/host -B build-host && cmake --build build-host && ctest --test-dir build-host
cmake_minimum_required(VERSION 3.13)
project(balancebot_host_tests C)
set(CMAKE_C_STANDARD 11)

enable_testing()

set(SRC ${CMAKE_CURRENT_LIST_DIR}/../../src)

foreach(name pid imu_filter crc32 lqr param_record arm_gate cli_gate imu_cal status_color drive log_record pack_sense ctrl_switch step_count)
    add_executable(test_${name} test_${name}.c ${SRC}/${name}.c)
    target_include_directories(test_${name} PRIVATE ${SRC})
    target_compile_options(test_${name} PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_${name} m)
    add_test(NAME ${name} COMMAND test_${name})
endforeach()

# The companion link's codec (ADR-048) lives outside src/ because the ESP32-S3
# firmware compiles it too. src/ is on the path for ipc.h, whose state and
# fault codes the test holds equal to the link's.
set(LINK ${CMAKE_CURRENT_LIST_DIR}/../../link)
add_executable(test_link_codec test_link_codec.c ${LINK}/link_codec.c)
target_include_directories(test_link_codec PRIVATE ${LINK} ${SRC})
target_compile_options(test_link_codec PRIVATE -Wall -Wextra -Wconversion -Werror)
add_test(NAME link_codec COMMAND test_link_codec)

# The balance controller's end of the link, against the codec playing the
# companion, and against drive.c for what a lost link does to the drive.
add_executable(test_link_session test_link_session.c ${SRC}/link_session.c ${SRC}/drive.c
    ${LINK}/link_codec.c)
target_include_directories(test_link_session PRIVATE ${LINK} ${SRC})
target_compile_options(test_link_session PRIVATE -Wall -Wextra -Werror)
target_link_libraries(test_link_session m)
add_test(NAME link_session COMMAND test_link_session)

# The param record carries a CRC32 and validates the pack-sense fields with
# pack_sense.c.
target_sources(test_param_record PRIVATE ${SRC}/crc32.c ${SRC}/pack_sense.c)
# The log header carries CRC32s.
target_sources(test_log_record PRIVATE ${SRC}/crc32.c)
# The arm gate classifies samples with imu_filter.c's gravity check.
target_sources(test_arm_gate PRIVATE ${SRC}/imu_filter.c)
# So do the CLI's arm and load checks.
target_sources(test_cli_gate PRIVATE ${SRC}/imu_filter.c)
# The trim capture checks its result with param_record.c's pitch_trim_valid().
target_sources(test_imu_cal PRIVATE ${SRC}/param_record.c ${SRC}/crc32.c ${SRC}/pack_sense.c)
set_source_files_properties(${SRC}/imu_cal.c PROPERTIES COMPILE_OPTIONS -Wdouble-promotion)
# drive.c runs on core 1, which is float-only.
set_source_files_properties(${SRC}/drive.c PROPERTIES COMPILE_OPTIONS -Wdouble-promotion)
# So does step_count.c.
set_source_files_properties(${SRC}/step_count.c PROPERTIES COMPILE_OPTIONS -Wdouble-promotion)
# The PID/LQR switch back-calculates the angle PID's integral.
target_sources(test_ctrl_switch PRIVATE ${SRC}/pid.c)
# ctrl_switch.c runs on core 1, which is float-only.
set_source_files_properties(${SRC}/ctrl_switch.c PROPERTIES COMPILE_OPTIONS -Wdouble-promotion)
# The LQR sign-invariant test compares against the angle PID.
target_sources(test_lqr PRIVATE ${SRC}/pid.c)
# lqr.c mixes a double solver with a float control law: keep every
# float->double promotion explicit.
set_source_files_properties(${SRC}/lqr.c PROPERTIES COMPILE_OPTIONS -Wdouble-promotion)

# The PID cascade with the default gains, closed around the LQR's model.
add_executable(test_pid_balance test_pid_balance.c ${SRC}/pid.c ${SRC}/ctrl_switch.c ${SRC}/drive.c
    ${SRC}/lqr.c)
target_include_directories(test_pid_balance PRIVATE ${SRC})
target_compile_options(test_pid_balance PRIVATE -Wall -Wextra -Werror)
target_link_libraries(test_pid_balance m)
add_test(NAME pid_balance COMMAND test_pid_balance)

# tools/fit_leff.py (just balancebot::fit-leff) checks itself against
# simulated captures with a known L_eff and pitch offset.
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_test(NAME fit_leff
    COMMAND ${Python3_EXECUTABLE} -I ${CMAKE_CURRENT_LIST_DIR}/../../tools/fit_leff.py --self-test)
# tools/analyze_capture.py (just balancebot::analyze) finds a known swing and
# offset in a synthetic capture.
add_test(NAME analyze_capture
    COMMAND ${Python3_EXECUTABLE} -I ${CMAKE_CURRENT_LIST_DIR}/../../tools/analyze_capture.py --self-test)
# tools/log_inspect.py (just balancebot::timeline|terms|accel) checks each
# view against a synthetic log with known answers (#1279).
add_test(NAME log_inspect
    COMMAND ${Python3_EXECUTABLE} -I ${CMAKE_CURRENT_LIST_DIR}/../../tools/log_inspect.py --self-test)
# tools/push_sim.py (just balancebot::push-sim) checks its simulation against
# the linear model's steady lean; the gain check runs only where scipy imports.
add_test(NAME push_sim
    COMMAND ${Python3_EXECUTABLE} -I ${CMAKE_CURRENT_LIST_DIR}/../../tools/push_sim.py --self-test)
