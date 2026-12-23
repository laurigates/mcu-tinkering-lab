/**
 * @file sdkconfig.h — behaviour-twin shim.
 *
 * The Kconfig symbols the twin's firmware sources read, at the defaults in
 * main/Kconfig.projbuild. tests/drift_guard.py fails when a compiled source
 * reads a symbol that is not here, and harness/tests/test_sdkconfig_shim.py
 * when a value here is not the Kconfig default.
 */
#pragma once

/* gemini_gate.c: how long after the last hard sign of a person speech counts. */
#define CONFIG_ROBOCAR_GEMINI_VOICE_PRESENCE_CAP_MIN 240
