/**
 * @file config.h
 * @brief Unified configuration for robocar (XIAO ESP32-S3 Sense)
 *
 * Merged from robocar-camera/config.h and robocar-main/system_config.h
 */

#ifndef CONFIG_H
#define CONFIG_H

// ========================================
// System Timing Configuration
// ========================================
#define CAPTURE_INTERVAL_MS 5000
#define WIFI_RETRY_INTERVAL_MS 10000
#define COMMAND_TIMEOUT_MS 1000
#define MAX_RETRY_COUNT 3
#define SYSTEM_STABILIZATION_DELAY_MS 1000
#define TASK_DELAY_SHORT_MS 100
#define STATUS_LED_BLINK_SLOW_ON_MS 200
#define STATUS_LED_BLINK_SLOW_OFF_MS 1800
#define STATUS_LED_BLINK_FAST_MS 100

// Camera Configuration
#define CAMERA_FRAME_SIZE FRAMESIZE_QVGA
#define CAMERA_JPEG_QUALITY 15

// ========================================
// Boot Diagnostics
// ========================================
// run_wheel_exercise() (main.c) drives both wheels forward then backward for
// this long at boot, so a drivetrain that does not turn over is distinguishable
// from everything-else-is-silent before a console is reachable. Speed is 0-255
// on the motor_controller / reactive_controller_manual scale, NOT the 12-bit
// PCA9685 scale DEFAULT_SPEED uses. Kept short and slow on purpose: the robot
// actually moves, and only the obstacle reflex bounds how far.
#define MOTOR_EXERCISE_SPEED 100      // 0-255 (~39 % duty)
#define MOTOR_EXERCISE_HOLD_MS 1000U  // per direction

// Debug Configuration
#define ENABLE_VERBOSE_LOGGING 1
#define ENABLE_SERIAL_ECHO 1

// ========================================
// Buffer and Stack Sizes
// ========================================
#define CAPTURE_TASK_STACK_SIZE 16384
#define MOVEMENT_CMD_MAX_LEN 16
#define SOUND_CMD_MAX_LEN 64

// ========================================
// Semaphore Timeouts
// ========================================
#define SEMAPHORE_TIMEOUT_MS 5000

// ========================================
// AI Backend Configuration
// ========================================
// Gemini Robotics-ER 2 is the sole planner backend (see planner_task.c).
// gemini_backend.c owns its own URL and model constants; nothing to configure here.

// ========================================
// Voice Persona
// ========================================
// Language + delivery style of everything the robot says. This is only the
// boot default — the persona and the TTS voice are switchable at runtime with
// the `voice` console command and persist in NVS, so tuning by ear does not
// need a reflash. See voice_persona.h for how a persona reaches the words, the
// audio, and the offline fallback line.
#define VOICE_PERSONA_DEFAULT VOICE_PERSONA_FI_1950

// ========================================
// MQTT Remote Logging Configuration
// ========================================
#define MQTT_LOGGING_ENABLED 1
// The broker is a property of the local network, not of the firmware, so a
// gitignored main/credentials.h may define MQTT_BROKER_URI and win over this
// default. credentials.h always exists at build time — CMakeLists.txt writes a
// stub when it is missing — so the include cannot fail.
#include "credentials.h"
#ifndef MQTT_BROKER_URI
#define MQTT_BROKER_URI "mqtt://192.168.0.100:1883"
#endif
#define MQTT_CLIENT_ID "robocar"
#define MQTT_LOG_TOPIC_BASE "robocar/logs"
#define MQTT_STATUS_TOPIC "robocar/status"
#define MQTT_COMMAND_TOPIC "robocar/commands"
// Broker username/password are NOT defined here: credentials_loader.c reads
// them from NVS (`mqtt auth` on the serial console) or from MQTT_USERNAME /
// MQTT_PASSWORD in credentials.h. Without both, the command topic accepts only
// read-only status commands — see mqtt_command.h (issue #626).
#define MQTT_KEEPALIVE_INTERVAL 60
#define MQTT_QOS_LEVEL 1
#define MQTT_RETAIN_STATUS true

// ========================================
// UART0 log mirror (issue #798)
// ========================================
// Every ESP_LOG line is also written to UART0 TX (XIAO D6, GPIO43), which the
// carrier routes to test header J15: the application log on a wire that keeps
// working off the tether and does not drop bytes when a USB host stops
// reading. The console itself stays on USB-Serial-JTAG. See log_mirror.h.
// 0 compiles the mirror out; J15 then carries only the ROM boot log.
#define LOG_MIRROR_UART0_ENABLED 1
// The ROM bootloader's own rate on the same pin, so one adapter setting reads
// the boot log and the application log in a single capture.
#define LOG_MIRROR_UART0_BAUD 115200
// Queue between the logging tasks and the UART, in PSRAM. 16 kB is ~1.4 s of
// wire time at 115200 8N1 — room for the boot burst. A line that does not fit
// is dropped and counted rather than waited for.
#define LOG_MIRROR_QUEUE_BYTES (16 * 1024)
// The hook formats each line into a buffer of this size on the CALLING task's
// stack (every task that logs pays for it), so it is kept small; a longer
// line reaches J15 cut, ending in "...". The USB console still gets it whole.
#define LOG_MIRROR_LINE_MAX 192
// The drain task only copies queued lines into the UART driver. Lowest
// priority above idle: the mirror must never compete with what it reports.
#define LOG_MIRROR_TASK_STACK_SIZE 3072
#define LOG_MIRROR_TASK_PRIORITY 1
#define LOG_MIRROR_TASK_CORE 1

// ========================================
// Log over MQTT (ADR-046, issue #956)
// ========================================
// Every ESP_LOG line also goes to this topic, several to a message, once the
// robot has broker credentials. See log_mqtt.h. 0 compiles it out. The lines
// come from the UART0 mirror's hook, so LOG_MIRROR_UART0_ENABLED 0 stops both.
#define LOG_MQTT_ENABLED 1
#define LOG_MQTT_TOPIC MQTT_LOG_TOPIC_BASE "/console"
// In PSRAM. Holds the boot log until WiFi and MQTT are up, and rides out a
// short outage; past that, new lines are dropped and counted.
#define LOG_MQTT_QUEUE_BYTES (32 * 1024)
// esp-mqtt's default output buffer is 1024 bytes with the topic and header.
#define LOG_MQTT_MESSAGE_MAX 960
// A batch goes out when no line has come for this long, or when it is full.
#define LOG_MQTT_FLUSH_MS 250
#define LOG_MQTT_RETRY_MS 1000
#define LOG_MQTT_TASK_STACK_SIZE 4096
#define LOG_MQTT_TASK_PRIORITY 1
#define LOG_MQTT_TASK_CORE 1

// ========================================
// Power manager (ADR-038, #1271): pack monitor and power button
// ========================================
// The task polls the pack divider and the button at this period. A press is
// POWER_BUTTON_LONG_PRESS_MS long and the cutoff waits POWER_PACK_MIN_LOW_MS
// (power_core.h), so 100 ms resolves both.
#define POWER_TASK_STACK_SIZE 4096
#define POWER_TASK_PRIORITY 3
#define POWER_TASK_CORE 1
#define POWER_POLL_MS 100
// Pack voltage on MQTT: {"pack_mv":7421,"state":"ok"}. Not retained.
#define POWER_MQTT_TOPIC "robocar/power"
#define POWER_MQTT_PERIOD_MS 10000
// Shutdown: the spoken line may wait this long for the TTS fetch and playback
// (the network may be down, and then it is simply skipped) before HOLD is
// released.
#define POWER_SPEAK_MAX_MS 12000
// After HOLD is released the carrier cuts the supply once the button is up. A
// robot that is still running after this (USB power, or the button held)
// sleeps instead of carrying on.
#define POWER_OFF_GRACE_MS 2000

// ========================================
// Error events to GlitchTip (ADR-033)
// ========================================
// Sentry-shaped JSON on this topic at QoS 1; tools/glitchtip/bridge forwards
// it to GlitchTip. See event_report.h.
#define EVENT_REPORT_TOPIC "robocar/events"
// A reset event, a `report test` or two: events are rare, and one that finds
// the queue full is dropped and counted rather than waited for.
#define EVENT_REPORT_QUEUE_DEPTH 4
// Pause between checks while MQTT is down, and after a failed publish.
#define EVENT_REPORT_RETRY_MS 2000
// A crash event not acknowledged by the broker within this is queued again:
// esp-mqtt silently drops an unacknowledged message from its outbox after 30 s.
#define EVENT_REPORT_ACK_TIMEOUT_MS 60000
// Renders one event with cJSON (~4 kB of JSON with 32 breadcrumbs, on the
// heap), calls esp_mqtt_client_publish() and erases the core dump partition;
// no TLS on this task. The crash event's strings sit on its stack.
#define EVENT_REPORT_TASK_STACK_SIZE 5120
#define EVENT_REPORT_TASK_PRIORITY 2
#define EVENT_REPORT_TASK_CORE 1
// Quest log store (ADR-039 §1): mounts SPIFFS, loads the log, then writes it
// back after each change. Holds stdio FILE buffers and the SPIFFS calls; the
// log and the file image live in PSRAM, not on this stack.
#define QUEST_STORE_TASK_STACK_SIZE 6144
#define QUEST_STORE_TASK_PRIORITY 1
#define QUEST_STORE_TASK_CORE 1
// Changes inside this window after the first are written together, so a burst
// of console edits costs one flash write.
#define QUEST_STORE_SAVE_DELAY_MS 500
// How often that task expires old facts and retries a failed write of the
// memory file when nothing else wakes it (ADR-047 §6).
#define MEMORY_SERVICE_INTERVAL_MS (60 * 60 * 1000)
// 1 adds `report crash`, which calls abort() to test the core dump path end
// to end. Never on in a release: anyone with MQTT full access could reboot the
// robot with it.
#define EVENT_REPORT_CRASH_COMMAND 0

// ========================================
// OTA Configuration
// ========================================
#define OTA_ENABLED 1
#define OTA_GITHUB_ORG CONFIG_OTA_GITHUB_ORG
#define OTA_GITHUB_REPO CONFIG_OTA_GITHUB_REPO
// Web-flasher manifest polled for updates — see ota_manager.c and issue #539.
// Generated by tools/generate-flasher-manifests.sh from this project's own
// flasher.json + partitions.csv on every build-firmware.yml release. The
// directory after firmware/ is this project directory's name (robocar);
// tools/check-ota-consumer-agreement.py fails when the two differ.
#define OTA_MANIFEST_URL \
    "https://laurigates.github.io/mcu-tinkering-lab/firmware/robocar/manifest.json"
#define OTA_CHECK_INTERVAL_MIN 360
// Used only if ota_interval_ticks_from_minutes() reports OTA_CHECK_INTERVAL_MIN
// would overflow a uint32_t tick count at the running tick rate — see
// ota_interval.h. 360 min at any tick rate below ~11.9 MHz fits comfortably,
// so this is a defensive fallback, not an expected path.
#define OTA_INTERVAL_OVERFLOW_FALLBACK_MS 60000
// Per-project topic (PR #558, issue #409): <release-please component>/ota/notify.
// flasher.json's otaNotifyTopic carries the same string and build-firmware.yml's
// notify step publishes to it; tools/check-ota-consumer-agreement.py fails when
// the three disagree. The component is `robocar`, so the string is the one the
// removed dual-board firmware used as its shared topic. This project is the
// only one that names it now.
#define OTA_MQTT_NOTIFY_TOPIC "robocar/ota/notify"
#define OTA_MQTT_STATUS_TOPIC "robocar/ota/status"
#define OTA_STABILITY_TIMEOUT_MS 60000
#define OTA_TASK_STACK_SIZE 8192
#define OTA_TASK_PRIORITY 5
#define OTA_HTTP_TIMEOUT_MS 30000
#define OTA_MAX_RETRY_COUNT 3
// Dev OTA (ADR-046, ota_dev.c). A LAN server answers at once or not at all.
#define OTA_DEV_HTTP_TIMEOUT_MS 10000
// Exists only on a dev image's trial boot, or on the boot after it rolled
// back. Writes NVS and the OTA data, so its stack stays internal.
#define OTA_DEV_TASK_STACK_SIZE 4096
#define OTA_DEV_TASK_PRIORITY 2
#define OTA_DEV_TASK_CORE 1

// Network supervisor (issue #846): polls the link and starts/stops MQTT, OTA
// and Improv on its edges. It only calls init/start/stop functions; the TLS
// work runs on the OTA and MQTT tasks, so it needs no 8 KB TLS stack.
#define NET_SUPERVISOR_TASK_STACK_SIZE 6144
#define NET_SUPERVISOR_TASK_PRIORITY 3
#define NET_SUPERVISOR_TASK_CORE 1
#define NET_SUPERVISOR_PERIOD_MS 500

// ========================================
// Feature Flags
// ========================================
#define FEATURE_PIEZO_ENABLED 1
#define FEATURE_PCA9685_ENABLED 1
#define FEATURE_OLED_ENABLED 1
// Status screen redraw period (oled_status.c, from peripheral_task). Only rows
// that changed reach the bus, so a quiet robot costs nothing per redraw.
#define OLED_STATUS_REFRESH_MS 1000
#define FEATURE_WIFI_ENABLED 1
#define FEATURE_MQTT_ENABLED 1
#define FEATURE_OTA_ENABLED 1
#define FEATURE_AI_ENABLED 1

// Carrier power switch and pack monitor (ADR-038, #1271). Compiled in: every
// build drives GPIO44 (D7, HOLD) high at boot, which does nothing on a
// hand-wired robot where D7 is open. The long-press shutdown always runs, so a
// carrier robot can be switched off. Reading the pack divider on GPIO4 (D3)
// and the low-pack cutoff run only when NVS says the robot is on the carrier
// (`power monitor on`, power_setting.h): on a hand-wired robot D3 floats and
// the noise could end in a false shutdown. The
// setting is in NVS rather than here so that an OTA to a release, built for
// every robot, keeps it. Define this to 0 only to compile the latch out.
#ifndef FEATURE_POWER_LATCH_ENABLED
#define FEATURE_POWER_LATCH_ENABLED 1
#endif

// Status LED is not available on XIAO Sense (no user-accessible LED)
#define STATUS_LED_ENABLED 0

#endif  // CONFIG_H
