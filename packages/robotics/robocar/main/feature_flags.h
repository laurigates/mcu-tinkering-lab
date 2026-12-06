/**
 * @file feature_flags.h
 * @brief Remote feature flags for the robocar, over OFREP from flagd
 *        (packages/components/ofrep-client).
 *
 * The flagd URL comes from NVS (`flags url <uri>` on the serial console), else
 * CONFIG_ROBOCAR_FLAGS_URL; with neither, no client starts and every flag
 * keeps its Kconfig default. Example flag file:
 * packages/robotics/robocar/flags/robocar.flagd.json.
 *
 * Flags tune behaviour that is safe to get wrong (voice mode, cadences). The
 * obstacle, cliff and ToF reflexes and motor output never read one: a flag
 * can be stale, missing or set by mistake. The budget fuses read one only to
 * lower their ceiling (feature_flag_int_spec_t.tighten_only).
 */
#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Hands-free turns open Gemini Live sessions (ADR-032). Applied at boot from
 *  the cache or the Kconfig default, and again whenever its value changes;
 *  `voice live on|off` overrides it until then. */
#define FEATURE_FLAG_VOICE_LIVE_AT_BOOT "voice-live-at-boot"

/** The status monitor speaks its self-introduction and health changes.
 *  Applied at boot and whenever its value changes. */
#define FEATURE_FLAG_SELF_REPORT_SPEECH "self-report-speech"

/** Toy greetings (issue #1380): "off", "greet" or "banter". Default
 *  CONFIG_ROBOCAR_TOY_GREETINGS_*; applied whenever its value changes, and
 *  `toys off|greet|banter` overrides it until then. */
#define FEATURE_FLAG_TOY_GREETINGS "toy-greetings"

/** The toy's preferred TTS voice (a prebuilt name). Default
 *  CONFIG_ROBOCAR_TOY_VOICE; an unknown name is ignored. */
#define FEATURE_FLAG_TOY_VOICE "toy-voice"

/** The retro-robot voice resonance on or off. Default CONFIG_ROBOCAR_VOICE_FX. */
#define FEATURE_FLAG_VOICE_FX "voice-fx"

/* The model-* flags (model-planner, model-narrate, model-voice-turn,
 * model-tts, model-live) name a Gemini model id; see model_select.h. */

/* The integer tunables (speech cadence, Live and endpoint timing, planner
 * wake thresholds, volume, voice fx, idle gaze, and the tighten-only fuses)
 * are a table in feature_flags.c: key, Kconfig default, range and setter. */

/** Start the client when a URL is configured. Call after nvs_flash_init().
 *  Non-fatal: returns ESP_ERR_NOT_FOUND with no URL, else the client's error. */
esp_err_t feature_flags_init(void);

/** Apply the tunables from the cache or their Kconfig defaults, and from then
 *  on whenever a flag changes. Call once their subsystems are initialised
 *  (after init_hierarchical_ai()), with or without a flag server. */
void feature_flags_apply_tunables(void);

/** Fetch now; the network supervisor calls it on each link-up. */
void feature_flags_link_up(void);

/** `flags` — status and the flag list; `flags refresh`; `flags url <uri>|clear`
 *  (applied at next boot). Serial console only: the URL decides what the robot
 *  is told to do. */
void feature_flags_console(const char *line);

#ifdef __cplusplus
}
#endif
