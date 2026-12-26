# robocar-twin: the robocar planner and executor on a virtual clock (ADR-030,
# ADR-036, PRD-017).
#
# Built from the firmware's own sources in ../main against the host shims in
# ../test/include, the same way the firmware's host tests are.
#
#   cmake -S packages/robotics/robocar/twin -B packages/robotics/robocar/twin/build
#   cmake --build packages/robotics/robocar/twin/build
#   ctest --test-dir packages/robotics/robocar/twin/build --output-on-failure
cmake_minimum_required(VERSION 3.16)
project(robocar_twin C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
if(NOT CMAKE_C_FLAGS)
    set(CMAKE_C_FLAGS "-Wall -Wextra -O2 -g")
endif()

set(FIRMWARE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/..")
set(MAIN_SRC_DIR "${FIRMWARE_DIR}/main")
set(TEST_DIR "${FIRMWARE_DIR}/test")
set(SHIM_DIR "${TEST_DIR}/include")

# Same host flags as ../test/CMakeLists.txt: goal_state.c takes its POSIX
# branch (and goal_state_set_clock_override, which the twin points at its
# virtual clock), reactive_controller.c its task-less host path, and
# cliff_sensor.c its settable sample in place of the MCP23017.
add_compile_definitions(
    GOAL_STATE_HOST_TEST=1
    REACTIVE_CONTROLLER_HOST_TEST=1
    ULTRASONIC_HOST_TEST=1
    CLIFF_SENSOR_HOST_TEST=1
    _POSIX_C_SOURCE=200809L
)

find_package(Threads REQUIRED)

# cJSON — gemini_parse.c and the twin's protocol reader. Discovery copied from
# ../test/CMakeLists.txt: pkg-config first, then Homebrew's prefixes.
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
    pkg_check_modules(CJSON libcjson)
endif()
if(NOT CJSON_FOUND)
    set(_CJSON_HINTS "/opt/homebrew/opt/cjson" "/opt/homebrew" "/usr/local/opt/cjson" "/usr/local")
    find_path(CJSON_INCLUDE_DIR cjson/cJSON.h HINTS ${_CJSON_HINTS} PATH_SUFFIXES include)
    find_library(CJSON_LIB cjson HINTS ${_CJSON_HINTS} PATH_SUFFIXES lib)
    if(CJSON_INCLUDE_DIR AND CJSON_LIB)
        set(CJSON_INCLUDE_DIRS "${CJSON_INCLUDE_DIR}/cjson")
        set(CJSON_LIBRARIES "${CJSON_LIB}")
        set(CJSON_FOUND TRUE)
    endif()
endif()
if(NOT CJSON_FOUND)
    message(FATAL_ERROR "robocar-twin needs cJSON (apt install libcjson-dev / brew install cjson)")
endif()

add_executable(robocar-twin
    src/twin_main.c
    src/twin_exec.c
    src/twin_gate.c
    src/twin_playback.c
    src/twin_sha256.c
    src/twin_signals.c
    # The decision path, compiled unmodified from the firmware.
    "${MAIN_SRC_DIR}/planner_cycle_core.c"
    "${MAIN_SRC_DIR}/planner_capture_core.c"
    "${MAIN_SRC_DIR}/attention_core.c"
    "${MAIN_SRC_DIR}/speech_evidence.c"
    "${MAIN_SRC_DIR}/note_gate.c"
    "${MAIN_SRC_DIR}/plan_activity.c"
    "${MAIN_SRC_DIR}/plan_budget.c"
    "${MAIN_SRC_DIR}/scene_change.c"
    "${MAIN_SRC_DIR}/ambient_audio.c"
    "${MAIN_SRC_DIR}/speech_budget.c"
    "${MAIN_SRC_DIR}/dialogue_style.c"
    "${MAIN_SRC_DIR}/speech_tags.c"
    "${MAIN_SRC_DIR}/sound_clips_core.c"
    "${MAIN_SRC_DIR}/goal_state.c"
    "${MAIN_SRC_DIR}/gemini_parse.c"
    # The planner request body, built as gemini_backend.c builds it (ADR-041 §7).
    "${MAIN_SRC_DIR}/gemini_request.c"
    "${MAIN_SRC_DIR}/gemini_tools_core.c"
    "${MAIN_SRC_DIR}/planner_range.c"
    "${MAIN_SRC_DIR}/voice_persona_table.c"
    # Toy greetings (issue #1380) and the flag latch a `flag` event drives.
    "${MAIN_SRC_DIR}/toy_greet_core.c"
    "${MAIN_SRC_DIR}/feature_flags_core.c"
    # The voice path (issue #981): a voice turn's decisions and bookkeeping,
    # the spend fuse, the conversation history and the request body, and the
    # listener's per-frame screening, speech trigger, pre-roll and endpoint.
    "${MAIN_SRC_DIR}/voice_turn_core.c"
    "${MAIN_SRC_DIR}/voice_budget.c"
    "${MAIN_SRC_DIR}/voice_history.c"
    "${MAIN_SRC_DIR}/audio_clip.c"
    "${MAIN_SRC_DIR}/base64.c"
    "${MAIN_SRC_DIR}/ambient_listener_core.c"
    "${MAIN_SRC_DIR}/speech_trigger.c"
    "${MAIN_SRC_DIR}/voice_preroll.c"
    "${MAIN_SRC_DIR}/voice_endpoint.c"
    # Sound events (ADR-045 step 1): the alarm detector on the microphone's
    # frames, and the event rules on scripted classifier scores.
    "${MAIN_SRC_DIR}/alarm_detect_core.c"
    "${MAIN_SRC_DIR}/sound_event_core.c"
    # The attended window on every Gemini request, over the reset reason and the
    # NVS integers in src/twin_gate.c.
    "${MAIN_SRC_DIR}/gemini_gate.c"
    "${MAIN_SRC_DIR}/gemini_gate_core.c"
    # Which colour the activity LEDs show (US-C3).
    "${MAIN_SRC_DIR}/activity_led_core.c"
    # Which console handler a line reaches (`listen`, `voice`, `plan`).
    "${MAIN_SRC_DIR}/console_cmd_core.c"
    # The executor, compiled unmodified (ADR-036 §1). main/ultrasonic.c is left
    # out: src/twin_exec.c supplies ultrasonic.h over ultrasonic_core.c, so a
    # reading takes the firmware's read cycle, and the PCA9685 write and STBY
    # GPIO calls under motor_controller.c.
    "${MAIN_SRC_DIR}/reactive_controller.c"
    "${MAIN_SRC_DIR}/motor_controller.c"
    "${MAIN_SRC_DIR}/ultrasonic_core.c"
    "${MAIN_SRC_DIR}/head_aim.c"
    "${MAIN_SRC_DIR}/idle_gaze.c"
    "${MAIN_SRC_DIR}/cliff_core.c"
    "${MAIN_SRC_DIR}/cliff_sensor.c"
    "${MAIN_SRC_DIR}/motion_bound_core.c"
    # The servo_controller.h subset the executor uses; servo_stub_reset() says
    # whether the servos are present (config `head`).
    "${TEST_DIR}/servo_controller_stub.c"
)
# Shims first so they shadow ESP-IDF headers, as in the firmware's host tests.
# The two pca9685 directories are what motor_controller.c's i2c_bus.h include
# resolves <i2cdev.h> and <pca9685.h> against (../test/CMakeLists.txt,
# test_motor_controller). The twin's own shims come before all of them: they
# hold what gemini_gate.c needs and the firmware's host tests do not.
target_include_directories(robocar-twin PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src/shims"
    "${SHIM_DIR}/pca9685_host"
    "${SHIM_DIR}/pca9685_decl"
    "${SHIM_DIR}"
    "${MAIN_SRC_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    ${CJSON_INCLUDE_DIRS}
)
# The speaker's timing rules on their own (tests/test_twin_playback.c).
add_executable(test_twin_playback
    tests/test_twin_playback.c
    src/twin_playback.c
    "${MAIN_SRC_DIR}/sound_clips_core.c"
)
target_include_directories(test_twin_playback PRIVATE
    "${SHIM_DIR}" "${MAIN_SRC_DIR}" "${CMAKE_CURRENT_SOURCE_DIR}/src")
# How long each clip plays: the size of the PCM the firmware embeds.
foreach(clip horn aoogah bell boing)
    set(clip_pcm "${MAIN_SRC_DIR}/sounds/${clip}.pcm")
    file(SIZE "${clip_pcm}" clip_bytes)
    string(TOUPPER "${clip}" clip_upper)
    foreach(target robocar-twin test_twin_playback)
        target_compile_definitions(${target} PRIVATE TWIN_CLIP_${clip_upper}_BYTES=${clip_bytes})
    endforeach()
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${clip_pcm}")
endforeach()
target_link_directories(robocar-twin PRIVATE ${CJSON_LIBRARY_DIRS})
target_link_libraries(robocar-twin PRIVATE ${CJSON_LIBRARIES} Threads::Threads m)

enable_testing()
add_test(NAME twin_smoke
    COMMAND sh "${CMAKE_CURRENT_SOURCE_DIR}/tests/smoke.sh" "$<TARGET_FILE:robocar-twin>")
add_test(NAME twin_plant_protocol
    COMMAND sh "${CMAKE_CURRENT_SOURCE_DIR}/tests/plant.sh" "$<TARGET_FILE:robocar-twin>")
add_test(NAME twin_playback COMMAND test_twin_playback)
# The drift guard (issue #981): the main/ sources above stay free of FreeRTOS
# and ESP-IDF-only includes, and every main/*_core.c is built somewhere.
# Also a pre-commit hook; here so `just robocar-twin::test` runs it too.
find_package(Python3 COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
    add_test(NAME twin_drift_guard
        COMMAND "${Python3_EXECUTABLE}" -m unittest discover
                -s "${CMAKE_CURRENT_SOURCE_DIR}/tests" -p "test_*.py")
endif()
