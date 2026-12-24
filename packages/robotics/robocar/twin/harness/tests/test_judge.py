"""Rubrics, the judge, its calibration, and rating by hand."""

import json

import pytest
from claude_stub import Claude, message, verdict
from robocar_twin.judge import (
    Judge,
    Rubric,
    RubricError,
    build_evidence,
    calibration,
    judge_id,
    judge_request,
    load_calibration,
    load_rubric,
)
from robocar_twin.live import Exchange
from robocar_twin.models import ModelSpec
from robocar_twin.ports import ModelRequest, ModelResponse
from robocar_twin.rate import rate
from robocar_twin.runner import default_twin_dir
from robocar_twin.scenario import build_body, load_scenario
from robocar_twin.spend import SpendGuard

SPEC = ModelSpec("judge", "claude", "claude-opus-5-6", 4784, 8000, 108, 700, "medium")
RUBRIC = Rubric("in-persona", 1, "Score the persona.")
TWIN = default_twin_dir()
JPEG = "/9j/AAAA"


def exchange(at_ms, reply, i=1):
    image = {"inlineData": {"mimeType": "image/jpeg", "data": JPEG}}
    body = json.dumps({"contents": [{"parts": [image, {"text": "You are Teuvo."}]}]})
    req = ModelRequest(i, at_ms, "plan", {}, f"k{i}", body)
    return Exchange(req, ModelResponse(200, 900, reply), (1, 1), False)


def evidence(said=(15900, "Hei."), n=1):
    scenario = load_scenario(TWIN / "scenarios" / "us-b1-wall-turns-into-view.yaml")
    trace = [{"t": "goal", "at_ms": 1}]
    if said:
        trace.append({"t": "utterance", "at_ms": said[0], "text": said[1]})
    exchanges = [
        exchange(15000 * (i + 1), build_body("drive", {"speed_pct": 9}, "Unheard."), i)
        for i in range(n)
    ]
    return build_evidence(scenario, trace, exchanges)


def make_judge(tmp_path, reply, *, guard=None, repeats=3, offline=False):
    stub = Claude(reply)
    guard = guard or SpendGuard(50, 1_000_000)
    judge = Judge(SPEC, repeats, tmp_path, guard, client=stub.client, offline=offline)
    return judge, stub, guard


def test_every_rubric_file_loads():
    names = [p.stem for p in (TWIN / "rubrics").glob("*.md")]
    assert names
    for name in names:
        assert load_rubric(TWIN / "rubrics", name).version >= 1


def test_a_rubric_whose_id_is_not_its_name_is_refused(tmp_path):
    (tmp_path / "a.md").write_text("---\nid: b\nversion: 1\n---\ntext\n")
    with pytest.raises(RubricError, match="id: a"):
        load_rubric(tmp_path, "a")
    (tmp_path / "c.md").write_text("no front matter")
    with pytest.raises(RubricError, match="front matter"):
        load_rubric(tmp_path, "c")


def test_evidence_holds_what_was_heard_and_not_what_the_model_wrote():
    (moment,) = evidence()["moments"]
    assert moment["said"] == ["Hei."]
    assert moment["calls"] == [{"name": "drive", "args": {"speed_pct": 9}}]
    assert "Unheard." not in json.dumps(evidence())
    assert evidence(said=None) is None


def test_the_moments_he_spoke_at_survive_the_frame_limit():
    ev = evidence(said=(15000 * 12 + 900, "Late."), n=12)
    assert len(ev["moments"]) == 8
    assert ev["moments_total"] == 12
    assert ev["moments"][-1]["said"] == ["Late."]


def test_the_judge_is_not_told_which_model_answered_and_sees_the_frame():
    args = judge_request(SPEC, RUBRIC, evidence())
    assert [b["type"] for b in args["messages"][0]["content"]] == [
        "text",
        "image",
        "text",
        "text",
    ]
    assert args["output_config"]["effort"] == "medium"
    assert "gemini" not in json.dumps(args).lower()


def test_repeats_give_a_mean_and_a_spread_and_are_cached(tmp_path):
    scores = iter([3, 5, 4])
    judge, stub, guard = make_judge(tmp_path, lambda _: (200, verdict(next(scores))))
    item = judge.score(RUBRIC, evidence())
    assert (item["scores"], item["mean"], item["spread"]) == ([3, 5, 4], 4, 2)
    assert guard.requests == len(stub.requests) == 3
    assert guard.tokens == 3 * 940
    offline, stub, _ = make_judge(tmp_path, None, offline=True)
    assert offline.score(RUBRIC, evidence()) == item
    assert stub.requests == []


def test_a_judge_that_gives_no_score_is_reported_and_not_cached(tmp_path):
    judge, _, _ = make_judge(tmp_path, lambda _: (200, message([], "refusal")))
    item = judge.score(RUBRIC, evidence())
    assert item["mean"] is None and item["scores"] == []
    assert len(item["errors"]) == 3 and "refusal" in item["errors"][0]
    assert list(tmp_path.iterdir()) == []


def test_the_ceiling_covers_the_judge(tmp_path):
    guard = SpendGuard(2, 1_000_000)
    judge, stub, _ = make_judge(tmp_path, lambda _: (200, verdict(4)), guard=guard)
    item = judge.score(RUBRIC, evidence())
    assert item["scores"] == [4, 4]
    assert len(stub.requests) == 2
    assert "request ceiling" in guard.refused


def test_a_refused_judge_request_is_sent_once(tmp_path):
    error = {"type": "error", "error": {"type": "authentication_error", "message": "x"}}
    judge, stub, guard = make_judge(tmp_path, lambda _: (401, error))
    assert len(judge.score(RUBRIC, evidence())["errors"]) == 3
    assert len(stub.requests) == 1
    assert guard.tokens == 0


def rating(judge_mean, given, version=1, judge=None):
    return {
        "rubric": "in-persona",
        "version": version,
        "judge": judge or judge_id(SPEC),
        "evidence": "e",
        "judge_mean": judge_mean,
        "rating": given,
    }


def test_twenty_ratings_of_this_judge_and_version_calibrate_it():
    ratings = [rating(4, 4)] * 15 + [rating(5, 3)] * 5
    result = calibration(ratings, SPEC, [RUBRIC])
    assert result["calibrated"] is True
    assert (result["mean_gap"], result["within_one"]) == (0.5, 0.75)
    others = [*ratings[1:], rating(4, 4, version=2), rating(4, 4, judge="other:high")]
    result = calibration(others, SPEC, [RUBRIC])
    assert result["ratings"] == 19 and result["calibrated"] is False


def test_rating_is_blind_and_resumes(tmp_path):
    for name, mean in (("a1", 4.33), ("b2", 2)):
        item = {
            "scenario": "s",
            "rubric": "in-persona",
            "version": 1,
            "rubric_text": "Score it.",
            "judge_mean": mean,
            "moments": [
                {"at_ms": 15000, "calls": [], "said": ["Hei."], "frame": "a1-0.jpg"}
            ],
        }
        (tmp_path / f"{name}.json").write_text(json.dumps(item))
    out = tmp_path / "calibration.yaml"
    said = []

    assert rate(tmp_path, out, "j", ask=iter_ask("7", "5", "q"), say=said.append) == 1
    shown = said.index("  the judge gave 4.33")
    assert not any("4.33" in s for s in said[:shown])
    assert rate(tmp_path, out, "j", ask=iter_ask("1"), say=said.append) == 2
    assert [r["rating"] for r in load_calibration(out)] == [5, 1]
    # Nothing is left to ask about.
    assert rate(tmp_path, out, "j", ask=iter_ask(), say=said.append) == 2


def iter_ask(*replies):
    queue = iter(replies)
    return lambda _: next(queue)
