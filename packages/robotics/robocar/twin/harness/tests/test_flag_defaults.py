"""The flag tunables' defaults agree across their three copies.

Each integer flag has a row in main/feature_flags.c (key, Kconfig default,
range), a Kconfig symbol the firmware boots from, and a header default the
host suites and the twin run with. A flagd variant outside the row's range
would be ignored on the robot. This keeps them in step without a firmware
build.
"""

import json
import re
from pathlib import Path

import pytest

ROBOCAR = Path(__file__).resolve().parents[3]
MAIN = ROBOCAR / "main"

ROW = re.compile(
    r'\{\{"(?P<key>[a-z0-9-]+)",\s*CONFIG_(?P<sym>\w+),\s*(?P<lo>[\w-]+),\s*'
    r"(?P<hi>[\w-]+),\s*(?P<tighten>true|false)\}"
)
KCONFIG = re.compile(
    r"config (?P<sym>\w+)\n\s+(?P<type>int|string|bool) \"[^\"]*\"\n"
    r"(?:\s+range (?P<lo>-?\d+) (?P<hi>-?\d+)\n)?\s+default (?P<default>[^\n]+)"
)

# Header default each Kconfig value must equal, with the unit conversion
# from the header's unit to the Kconfig one.
HEADER_DEFAULTS = {
    "SPEECH_MIN_GAP_S": (
        "speech_budget.h",
        "SPEECH_BUDGET_MIN_GAP_MS_DEFAULT",
        1 / 1000,
    ),
    "SPEECH_MAX_PER_WINDOW": (
        "speech_budget.h",
        "SPEECH_BUDGET_MAX_PER_WINDOW_DEFAULT",
        1,
    ),
    "SPEECH_WINDOW_S": ("speech_budget.h", "SPEECH_BUDGET_WINDOW_MS_DEFAULT", 1 / 1000),
    "DIALOGUE_REPEAT_PCT": ("dialogue_style.h", "DIALOGUE_REPEAT_PCT_DEFAULT", 1),
    "LIVE_IDLE_S": ("live_session_core.h", "LIVE_SESSION_IDLE_MS_DEFAULT", 1 / 1000),
    "LIVE_MAX_S": ("live_session_core.h", "LIVE_SESSION_MAX_MS_DEFAULT", 1 / 1000),
    "ENDPOINT_SILENCE_MS": ("voice_endpoint.h", "VOICE_ENDPOINT_SILENCE_MS_DEFAULT", 1),
    "ENDPOINT_MARGIN_DB": ("voice_endpoint.h", "VOICE_ENDPOINT_MARGIN_DB_DEFAULT", 1),
    "TRIGGER_SHARE_PCT": ("speech_trigger.h", "SPEECH_TRIGGER_SHARE_PCT_DEFAULT", 1),
    "TRIGGER_MARGIN_DB": ("speech_trigger.h", "SPEECH_TRIGGER_MARGIN_DB_DEFAULT", 1),
    "TRIGGER_SUSTAIN_MS": ("speech_trigger.h", "SPEECH_TRIGGER_SUSTAIN_MS_DEFAULT", 1),
    "PLAN_WAKE_SCENE": ("plan_activity.h", "PLAN_SCENE_THRESHOLD_DEFAULT", 1),
    "PLAN_WAKE_RANGE_CM": ("plan_activity.h", "PLAN_RANGE_THRESHOLD_CM_DEFAULT", 1),
    "VOICE_SCENE_THRESHOLD": ("scene_change.h", "SCENE_CHANGE_THRESHOLD_DEFAULT", 1),
    "VOICE_VOLUME_PCT": ("pin_config.h", "AUDIO_VOLUME_PCT", 1),
    "VOICE_VOLUME_MAX_PCT": ("auto_volume_core.h", "AUTO_VOLUME_MAX_PCT_DEFAULT", 1),
    "VOICE_FX_BODY": ("voice_fx_core.h", "VOICE_FX_DEFAULT_BODY_MS", 10),
    "VOICE_FX_METAL": ("voice_fx_core.h", "VOICE_FX_DEFAULT_FEEDBACK", 100),
    "VOICE_FX_DRIVE": ("voice_fx_core.h", "VOICE_FX_DEFAULT_DRIVE", 100),
    "GAZE_DWELL_MIN_MS": ("idle_gaze.h", "GAZE_DWELL_MIN_MS", 1),
    "GAZE_DWELL_MAX_MS": ("idle_gaze.h", "GAZE_DWELL_MAX_MS", 1),
    "PLAN_MAX_REQUESTS": ("plan_budget.h", "PLAN_BUDGET_MAX_REQUESTS_DEFAULT", 1),
    "PLAN_MAX_TOKENS": ("plan_budget.h", "PLAN_BUDGET_MAX_TOKENS_DEFAULT", 1),
    "VOICE_MAX_REQUESTS": ("voice_budget.h", "VOICE_BUDGET_MAX_REQUESTS_DEFAULT", 1),
}


def c_define(header: str, name: str) -> float:
    text = (MAIN / header).read_text()
    m = re.search(rf"#define {name}\s+(.+)", text)
    assert m, f"{name} not in {header}"
    expr = re.sub(r"(?<=\d)[uUfF]+\b", "", m.group(1).split("//")[0].split("/*")[0])
    expr = re.sub(
        r"\b[A-Z][A-Z0-9_]+\b", lambda n: str(c_define(header, n.group(0))), expr
    )
    return eval(expr, {"__builtins__": {}})


def bound(token: str) -> int:
    if re.fullmatch(r"-?\d+", token):
        return int(token)
    for header in ("speech_budget.h", "pin_config.h"):
        if re.search(rf"#define {token}\b", (MAIN / header).read_text()):
            return int(c_define(header, token))
    raise AssertionError(f"unknown bound {token}")


ROWS = [m.groupdict() for m in ROW.finditer((MAIN / "feature_flags.c").read_text())]
KCONF = {
    m["sym"]: m for m in KCONFIG.finditer((MAIN / "Kconfig.projbuild").read_text())
}
FLAGD = json.loads((ROBOCAR / "flags" / "robocar.flagd.json").read_text())["flags"]


def test_table_parsed():
    assert len(ROWS) == len(HEADER_DEFAULTS)


@pytest.mark.parametrize("row", ROWS, ids=lambda r: r["key"])
def test_kconfig_matches_the_row(row):
    k = KCONF.get(row["sym"])
    assert k is not None, f"CONFIG_{row['sym']} missing from Kconfig.projbuild"
    default = int(k["default"])
    lo, hi = bound(row["lo"]), bound(row["hi"])
    if row["tighten"] == "true":
        # 0 is "no ceiling"; otherwise the default caps what a flag may set.
        assert default == 0 or lo <= default <= hi
    else:
        assert (int(k["lo"]), int(k["hi"])) == (lo, hi), "Kconfig range != flag range"
        assert lo <= default <= hi


@pytest.mark.parametrize("row", ROWS, ids=lambda r: r["key"])
def test_header_default_matches_kconfig(row):
    header, name, scale = HEADER_DEFAULTS[row["sym"].removeprefix("ROBOCAR_")]
    assert round(c_define(header, name) * scale) == int(KCONF[row["sym"]]["default"])


@pytest.mark.parametrize("row", ROWS, ids=lambda r: r["key"])
def test_flagd_variants_are_in_range(row):
    flag = FLAGD.get(row["key"])
    assert flag is not None, f"{row['key']} missing from robocar.flagd.json"
    lo, hi = bound(row["lo"]), bound(row["hi"])
    if row["tighten"] == "true":
        default = int(KCONF[row["sym"]]["default"])
        hi = default or hi
    for name, value in flag["variants"].items():
        assert isinstance(value, int) and not isinstance(value, bool), name
        assert lo <= value <= hi, f"{row['key']}.{name}={value} outside {lo}..{hi}"


def test_toy_voice_variants_are_prebuilt_voices():
    voices = re.findall(r'"([A-Z][a-z]+)"', (MAIN / "toy_greet_core.c").read_text())
    for value in FLAGD["toy-voice"]["variants"].values():
        assert value in voices
    assert KCONF["ROBOCAR_TOY_VOICE"]["default"].strip('"') in voices


# The build's model ids: the Kconfig string, the header id the host suites
# use, and a flagd variant that names it.
MODEL_IDS = {
    "model-planner": ("ROBOCAR_MODEL_PLANNER", None),
    "model-narrate": ("ROBOCAR_MODEL_NARRATE", None),
    "model-voice-turn": ("ROBOCAR_MODEL_VOICE_TURN", None),
    "model-tts": ("ROBOCAR_MODEL_TTS", ("tts_request.h", "TTS_MODEL")),
    "model-live": ("ROBOCAR_MODEL_LIVE", ("live_proto.h", "LIVE_PROTO_MODEL")),
}
MODEL_ID = re.compile(r"[a-z][a-z0-9._-]{0,46}")


@pytest.mark.parametrize("key", MODEL_IDS)
def test_model_ids_agree(key):
    sym, header = MODEL_IDS[key]
    built = KCONF[sym]["default"].strip('"')
    assert MODEL_ID.fullmatch(built)
    if header:
        text = (MAIN / header[0]).read_text()
        m = re.search(rf'#define {header[1]} "([^"]+)"', text)
        assert m and m.group(1) == built
    variants = FLAGD[key]["variants"].values()
    assert built in variants, f"{key} has no variant for the build's {built}"
    assert all(MODEL_ID.fullmatch(v) for v in variants)
    assert FLAGD[key]["defaultVariant"] is None
    assert key in (MAIN / "model_select.c").read_text()
