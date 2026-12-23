"""The matrix, its estimate and its diff. The fake twin and plant stand in for
the real ones except in the test marked ``physics``."""

import copy
import json
import shlex

import pytest
from claude_stub import Claude, message, tool_use, verdict
from robocar_twin import cli
from robocar_twin.adapters import ClaudeAdapter
from robocar_twin.judge import Judge
from robocar_twin.matrix import diff, estimate, run_matrix
from robocar_twin.models import load_models
from robocar_twin.ports import ModelResponse
from robocar_twin.runner import default_twin_dir
from robocar_twin.scenario import ScenarioError, build_body, load_scenario
from robocar_twin.spend import SpendGuard

TWIN = default_twin_dir()
MODELS = load_models(TWIN / "models.yaml")

LIVE = """\
seed: 1
duration: 20s
world:
  - {{at: 5s, console: status}}
models: {{planner: inline}}
plant: {{physics: {{arena: {arena}, start: {{x_cm: 0, y_cm: 0, heading_deg: 0}}}}}}
default: {{status: 200, latency: 1s, call: stop, speak: "Stand-in."}}
expect: [{{requests: {{count: 1}}}}]
live: {{expect: [{{goal: {{kind: stop, min: 1}}}}]}}
rubric: [in-persona]
"""


@pytest.fixture
def scenario(write_scenario, write_arena, monkeypatch, fake_plant_cmd, tmp_path):
    monkeypatch.setenv("ROBOCAR_PLANT_CMD", shlex.join([*fake_plant_cmd, "--jpeg"]))
    rubrics = tmp_path / "twin" / "rubrics"
    rubrics.mkdir(parents=True)
    text = (TWIN / "rubrics" / "in-persona.md").read_text()
    (rubrics / "in-persona.md").write_text(text)
    arena = write_arena(
        "a", "floor: [[-100, -50], [300, -50], [300, 50], [-100, 50]]\n"
    )

    def _make(name="live", body=LIVE):
        return load_scenario(write_scenario(name, body.format(arena=arena)))

    return _make


class Fixed:
    """An adapter that always gives the same reply."""

    def __init__(self, spec, call):
        self.spec = spec
        self.call = call
        self.sent = 0

    def send(self, body):
        self.sent += 1
        return ModelResponse(200, 800, build_body(self.call, {}, "Hei!"))


def matrix(scenarios, tmp_path, twin_cmd, guard=None, judge=True, **kw):
    guard = guard or SpendGuard(100, 1_000_000)
    calls = {"er2": "stop", "opus": "drive"}
    stub = Claude(lambda _: (200, verdict(4)))
    return run_matrix(
        scenarios,
        MODELS,
        guard,
        tmp_path / "cassettes",
        adapter=lambda spec: Fixed(spec, calls[spec.name]),
        judge=Judge(
            MODELS.judge, 3, tmp_path / "cassettes" / "judge", guard, client=stub.client
        )
        if judge
        else None,
        out_dir=tmp_path / "out",
        twin_cmd=twin_cmd,
        **kw,
    )


def test_two_models_are_scored_on_the_same_scenario(scenario, tmp_path, fake_twin_cmd):
    card = matrix([scenario()], tmp_path, fake_twin_cmd)
    er2, opus = card["models"]["er2"], card["models"]["opus"]
    # The live expectations judge it, not the inline ones, and they differ here.
    assert er2["summary"]["pass_rate"] == 1
    assert opus["summary"]["pass_rate"] == 0
    assert opus["scenarios"][0]["failed"]
    assert opus["summary"]["judge_mean"] == 4 and opus["summary"]["judge_spread"] == 0
    assert opus["summary"]["latency_ms_p50"] == 800
    assert opus["summary"]["input_tokens"] == 1200
    assert opus["summary"]["cost_usd"] == round((1200 * 4 + 30 * 20) / 1e6, 4)
    # No price for this one, so no made-up cost.
    assert er2["summary"]["cost_usd"] is None
    assert card["complete"] is True
    assert card["judge"]["calibration"]["calibrated"] is False
    assert card["spend"]["requests"] == 2 + 2 * 3
    assert list((tmp_path / "out" / "evidence").glob("*.json"))


def test_the_second_run_sends_nothing(scenario, tmp_path, fake_twin_cmd):
    scn = scenario()
    first = matrix([scn], tmp_path, fake_twin_cmd)
    again = matrix([scn], tmp_path, fake_twin_cmd, guard=SpendGuard(0, 0))
    assert again["spend"]["requests"] == 0
    assert first["models"]["er2"]["summary"]["judge_items"] == 1
    assert again["models"] == first["models"]


def test_a_ceiling_stops_the_run_and_says_what_is_missing(
    scenario, tmp_path, fake_twin_cmd
):
    scenarios = [scenario("one"), scenario("two")]
    # Their worlds must differ, or the second is answered from the first's cassette.
    scenarios[1].seed = 2
    guard = SpendGuard(0, 1_000_000)
    card = matrix(scenarios, tmp_path, fake_twin_cmd, guard=guard, judge=False)
    assert card["complete"] is False
    assert card["spend"]["requests"] == 0
    assert card["spend"]["not_run"] == ["er2/two", "opus/one", "opus/two"]
    assert "request ceiling" in card["models"]["er2"]["scenarios"][0]["error"]


def test_the_estimate_sends_nothing_and_counts_the_judge(scenario, fake_twin_cmd):
    est = estimate([scenario()], MODELS, twin_cmd=fake_twin_cmd)
    assert est["models"]["er2"]["requests"] == 1
    assert est["judge"]["requests"] == 1 * 3 * len(MODELS.models)
    assert est["requests"] == 2 + 6
    assert est["models"]["er2"]["cost_usd"] is None
    assert est["models"]["opus"]["tokens"] < est["models"]["opus"]["tokens_max"]


def test_dry_run_needs_no_key(scenario, fake_twin_cmd, monkeypatch, capsys, tmp_path):
    monkeypatch.delenv("GEMINI_API_KEY", raising=False)
    monkeypatch.delenv("ANTHROPIC_API_KEY", raising=False)
    path = str(scenario().path)
    base = ["matrix", "--scenarios", path, "--out", str(tmp_path / "o")]
    base += ["--twin", shlex.join(fake_twin_cmd), "--cassettes", str(tmp_path / "c")]
    assert cli.main([*base, "--dry-run"]) == 0
    assert "total 8 of" in capsys.readouterr().out
    # A run that would send stops at the missing key, before any request.
    assert cli.main([*base, "--only", "er2"]) == 2
    assert "GEMINI_API_KEY" in capsys.readouterr().err
    # Without cassettes an offline run fails its scenario and writes the card.
    assert cli.main([*base, "--offline"]) == 0
    card = json.loads((tmp_path / "o" / "matrix.json").read_text())
    assert "no cassette" in card["models"]["er2"]["scenarios"][0]["error"]
    assert cli.main([*base, "--only", "nope", "--dry-run"]) == 2


@pytest.mark.parametrize(
    ("old", "new", "match"),
    [
        ("plant:", "description: x\n#", "needs plant: physics"),
        ("rubric: [in-persona]", "rubric: [nope]", "no rubrics/nope.md"),
        ("live:", "#", "only a scenario with 'live'"),
        ("{{kind: stop, min: 1}}", "{{knd: stop}}", "knd"),
    ],
)
def test_a_bad_live_block_is_refused(scenario, old, new, match):
    with pytest.raises(ScenarioError, match=match):
        scenario(body=LIVE.replace(old, new))


def test_the_diff_reports_changes_and_ignores_the_judge_s_noise(
    scenario, tmp_path, fake_twin_cmd
):
    old = matrix([scenario()], tmp_path, fake_twin_cmd)
    assert "No scenario changed" in diff(old, old)
    new = copy.deepcopy(old)
    entry = new["models"]["opus"]["scenarios"][0]
    entry["passed"] = True
    new["models"]["opus"]["summary"].update(passed=1, judge_mean=2.0, cost_usd=0.5)
    entry["judged"][0].update(scores=[2, 2, 2], mean=2)
    noisy = new["models"]["er2"]["scenarios"][0]["judged"][0]
    noisy.update(scores=[3, 4, 4], mean=3.67)
    new["complete"] = False
    text = diff(old, new)
    assert "| opus | 0/1 → 1/1 | 4.0 (0.0) → 2.0 (0.0) |" in text
    assert "`opus/live` passes now." in text
    assert "`opus/live` in-persona: 4.0 → 2." in text
    assert "er2/live" not in text
    assert "The new run stopped at a ceiling" in text
    assert "not calibrated: 0 of 20" in text


def test_the_diff_command_refuses_another_file(tmp_path, capsys):
    path = tmp_path / "x.json"
    path.write_text('{"version": 1}')
    assert cli.main(["diff", str(path), str(path)]) == 2
    assert "not a matrix scorecard" in capsys.readouterr().err


@pytest.mark.physics
def test_the_real_twin_accepts_a_claude_reply(tmp_path):
    """Firmware request -> Claude's API -> firmware parser, over a rendered frame."""

    def reply(sent):
        if "tools" not in sent:
            return 200, verdict(5)
        names = {t["name"] for t in sent["tools"]}
        calls = [tool_use("rotate", angle_deg=-90)]
        if "speak" in names:
            calls.append(tool_use("speak", text="Lattiaa riittää."))
        return 200, message(calls)

    stub = Claude(reply)
    guard = SpendGuard(20, 1_000_000)
    card = run_matrix(
        [load_scenario(TWIN / "scenarios" / "us-b1-wall-turns-into-view.yaml")],
        MODELS,
        guard,
        tmp_path / "cassettes",
        adapter=lambda spec: ClaudeAdapter(MODELS.models["opus"], client=stub.client),
        judge=Judge(MODELS.judge, 3, tmp_path / "j", guard, client=stub.client),
        out_dir=tmp_path / "out",
    )
    opus = card["models"]["opus"]
    assert opus["summary"]["passed"] == 1, opus["scenarios"]
    assert [j["mean"] for j in opus["scenarios"][0]["judged"]] == [5, 5]
    assert list((tmp_path / "out" / "evidence").glob("*.jpg"))
    planned = [r for r in stub.requests if "tools" in r]
    assert {"drive", "track", "rotate", "stop", "speak"} <= {
        t["name"] for t in planned[0]["tools"]
    }
