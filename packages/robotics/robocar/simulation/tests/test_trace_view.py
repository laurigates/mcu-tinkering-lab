"""The trace viewer: a behaviour-twin trace and its scenario to one HTML page.

The viewer reads what the twin harness writes (``--traces``: one JSONL file per
scenario, named by its id) and the scenario's ``plant:`` key, and redraws the
sensors from the plant's own geometry (``Plant.sense``). Nothing here needs a
viz-extra package.
"""

import json
import re
from pathlib import Path

import pytest

from robocar_sim.plant import default_config
from robocar_sim.trace_view import (
    ViewError,
    build_view,
    environment,
    load_scenario,
    load_trace,
    main,
    render_html,
    render_index,
    robot_model,
)

CONFIG = default_config()
FRONT_SENSOR_CM = CONFIG["rangefinders"]["front"]["x_cm"]

WALL = {
    "floor": [[-50, -60], [100, -60], [100, 60], [-50, 60]],
    "walls": [{"from": [100, -60], "to": [100, 60]}],
}

SCENARIO = """\
id: us-x1-drive-at-wall
stories: [US-X1]
seed: 7
duration: 2s
world:
  - {at: 0s, console: status}
models:
  planner: inline
plant:
  physics:
    arena: arenas/wall.yaml
    start: {x_cm: 30, y_cm: 0, heading_deg: 0}
expect: []
"""

SCRIPTED = """\
id: us-x2-scripted
stories: [US-X2]
seed: 1
duration: 1s
world:
  - {at: 0s, range: {cm: 50}}
models:
  planner: inline
expect: []
"""

# Records in the order the harness writes them: the first pose comes before
# the tick-0 planner records it follows in time.
TRACE = [
    {"t": "pose", "at_ms": 33, "x_cm": 30.0, "y_cm": 0.0, "heading_deg": 0.0,
     "collided": False, "off_floor": False},
    {"t": "cycle", "at_ms": 0, "why": "Z", "requested": False},
    {"t": "goal", "at_ms": 500, "kind": "drive"},
    {"t": "wheels", "at_ms": 505, "left": {"drive": "forward", "duty": 1638},
     "right": {"drive": "forward", "duty": 1638}},
    {"t": "pose", "at_ms": 538, "x_cm": 31.0, "y_cm": 0.0, "heading_deg": 0.0,
     "collided": False, "off_floor": False},
    {"t": "pose", "at_ms": 1500, "x_cm": 80.0, "y_cm": 1.0, "heading_deg": 2.0,
     "collided": False, "off_floor": False},
    {"t": "done", "at_ms": 2000},
]  # fmt: skip


def write_twin(tmp_path: Path, trace=TRACE) -> tuple[Path, Path]:
    """A twin directory with one scenario, its arena and its trace."""
    (tmp_path / "scenarios").mkdir()
    (tmp_path / "arenas").mkdir()
    (tmp_path / "traces").mkdir()
    (tmp_path / "arenas" / "wall.yaml").write_text(json.dumps(WALL))
    scenario = tmp_path / "scenarios" / "us-x1-drive-at-wall.yaml"
    scenario.write_text(SCENARIO)
    (tmp_path / "traces" / "us-x1-drive-at-wall.jsonl").write_text(
        "".join(json.dumps(r) + "\n" for r in trace)
    )
    return scenario, tmp_path / "traces"


def embedded_view(html: str) -> dict:
    match = re.search(
        r'<script id="view" type="application/json">(.*?)</script>', html, re.S
    )
    assert match, "no embedded view"
    return json.loads(match.group(1))


# --- the robot -----------------------------------------------------------------


def test_robot_model_takes_the_plant_geometry():
    robot = robot_model(CONFIG)

    assert robot["chassis"] == CONFIG["chassis"]
    assert robot["wheels"] == CONFIG["wheels"]
    assert robot["rangefinders"]["front"] == CONFIG["rangefinders"]["front"]
    assert robot["rangefinders"]["rear"] == CONFIG["rangefinders"]["rear"]
    assert robot["rangefinders"]["max_cm"] == CONFIG["rangefinders"]["max_cm"]
    assert robot["floor_sensors"] == CONFIG["floor_sensors"]
    # The head and its camera come from plant.yaml too (ADR-041 section 4).
    assert robot["camera"] == CONFIG["camera"]


def test_robot_model_follows_a_changed_config():
    config = json.loads(json.dumps(CONFIG))
    config["floor_sensors"]["front"] = {"x_cm": 6.0, "y_cm": 4.0}

    assert robot_model(config)["floor_sensors"]["front"] == {"x_cm": 6.0, "y_cm": 4.0}


# --- loading -----------------------------------------------------------------


def test_load_trace_orders_records_by_time_and_keeps_ties_in_order(tmp_path):
    _, traces = write_twin(tmp_path)

    records = load_trace(traces / "us-x1-drive-at-wall.jsonl")

    assert [r["at_ms"] for r in records] == [0, 33, 500, 505, 538, 1500, 2000]
    assert [r["t"] for r in records][:2] == ["cycle", "pose"]


def test_load_trace_names_a_bad_line(tmp_path):
    path = tmp_path / "bad.jsonl"
    path.write_text('{"t": "done", "at_ms": 0}\nnot json\n')

    with pytest.raises(ViewError, match=r"bad.jsonl:2"):
        load_trace(path)


def test_load_scenario_resolves_the_arena_as_the_harness_does(tmp_path):
    scenario, _ = write_twin(tmp_path)

    spec = load_scenario(scenario)

    assert spec["id"] == "us-x1-drive-at-wall"
    assert spec["stories"] == ["US-X1"]
    assert spec["arena"] == WALL
    assert spec["start"] == {"x_cm": 30, "y_cm": 0, "heading_deg": 0}


def test_load_scenario_without_a_plant_has_no_arena(tmp_path):
    path = tmp_path / "us-x2-scripted.yaml"
    path.write_text(SCRIPTED)

    spec = load_scenario(path)

    assert spec["arena"] is None
    assert spec["start"] == {"x_cm": 0, "y_cm": 0, "heading_deg": 0}


# --- the view ------------------------------------------------------------------


def test_view_starts_at_the_start_pose_and_follows_each_pose_record(tmp_path):
    scenario, traces = write_twin(tmp_path)

    view = build_view(
        load_scenario(scenario), load_trace(traces / "us-x1-drive-at-wall.jsonl")
    )

    assert [(f["at_ms"], f["x_cm"]) for f in view["frames"]] == [
        (0, 30),
        (33, 30.0),
        (538, 31.0),
        (1500, 80.0),
    ]
    assert view["duration_ms"] == 2000


def test_view_redraws_the_rangefinders_from_the_plant(tmp_path):
    scenario, traces = write_twin(tmp_path)

    view = build_view(
        load_scenario(scenario), load_trace(traces / "us-x1-drive-at-wall.jsonl")
    )

    first, last = view["frames"][0], view["frames"][-1]
    assert first["range_cm"] == {
        "front": round(100 - 30 - FRONT_SENSOR_CM),
        "rear": None,
    }
    assert first["floor"] == {"front": True, "rear": True}
    # 80 cm along with a 2 degree heading: the ray is a little longer than 9 cm.
    assert last["range_cm"]["front"] == 9


def test_view_keeps_every_other_record_as_an_event(tmp_path):
    scenario, traces = write_twin(tmp_path)

    view = build_view(
        load_scenario(scenario), load_trace(traces / "us-x1-drive-at-wall.jsonl")
    )

    assert [e["t"] for e in view["events"]] == ["cycle", "goal", "wheels", "done"]
    assert view["meta"] == {
        "id": "us-x1-drive-at-wall",
        "stories": ["US-X1"],
        "seed": 7,
        "physics": True,
    }
    assert view["arena"] == WALL
    assert view["robot"] == robot_model(CONFIG)


def test_a_scripted_scenario_has_one_frame_and_no_ranges(tmp_path):
    path = tmp_path / "us-x2-scripted.yaml"
    path.write_text(SCRIPTED)
    trace = [{"t": "wheels", "at_ms": 0, "left": {"drive": "coast", "duty": 0},
              "right": {"drive": "coast", "duty": 0}}, {"t": "done", "at_ms": 1000}]  # fmt: skip

    view = build_view(load_scenario(path), trace)

    assert view["meta"]["physics"] is False
    assert view["arena"] is None
    assert view["frames"] == [
        {"at_ms": 0, "x_cm": 0, "y_cm": 0, "heading_deg": 0, "collided": False,
         "off_floor": False, "range_cm": None, "floor": None}
    ]  # fmt: skip


def test_view_without_a_done_record_ends_at_the_last_record(tmp_path):
    scenario, _ = write_twin(tmp_path)

    view = build_view(load_scenario(scenario), TRACE[:-1])

    assert view["duration_ms"] == 1500


# --- the page ------------------------------------------------------------------


def test_render_html_embeds_the_view_as_json(tmp_path):
    scenario, traces = write_twin(tmp_path)
    view = build_view(
        load_scenario(scenario), load_trace(traces / "us-x1-drive-at-wall.jsonl")
    )

    html = render_html(view)

    assert embedded_view(html) == json.loads(json.dumps(view))
    assert "<title>us-x1-drive-at-wall" in html
    assert "__VIEW_JSON__" not in html


def test_render_html_cannot_be_closed_early_by_trace_text(tmp_path):
    scenario, _ = write_twin(tmp_path)
    trace = [
        *TRACE[:-1],
        {"t": "utterance", "at_ms": 1600, "text": "</script><b>hi"},
        TRACE[-1],
    ]
    view = build_view(load_scenario(scenario), trace)

    html = render_html(view)

    assert "</script><b>" not in html
    assert embedded_view(html)["events"][-2]["text"] == "</script><b>hi"


def test_render_html_escapes_the_title():
    html = render_html({"meta": {"id": "<b>x</b>&"}})

    assert "<title>&lt;b&gt;x&lt;/b&gt;&amp; · twin trace</title>" in html


def test_render_html_inlines_every_part_of_the_page_script():
    html = render_html({"meta": {"id": "x"}})

    script = html.split('<script type="module">', 1)[1].split("</script>", 1)[0]
    parts = sorted(
        environment().list_templates(
            filter_func=lambda n: n.startswith("assets/trace_view/")
        )
    )
    assert parts, "the page script has parts"
    for name in parts:
        source = environment().loader.get_source(environment(), name)[0]
        assert source in script, name
    # Each part is inlined once, and the stylesheet with them.
    assert script.count("const V = JSON.parse(") == 1
    assert "#app { display: grid;" in html


def test_a_template_with_an_undefined_name_fails():
    import jinja2

    template = environment().from_string("{{ missing }}")
    with pytest.raises(jinja2.UndefinedError):
        template.render()


def test_the_index_links_each_page_and_escapes_its_text():
    html = render_index(
        [
            {
                "id": "us-x1-drive-at-wall",
                "stories": ["US-X1", "US-X2"],
                "physics": True,
            },
            {"id": "us-x2-<i>", "stories": ["A&B"], "physics": False},
        ]
    )

    assert (
        '<li><a href="us-x1-drive-at-wall.html">us-x1-drive-at-wall</a>'
        "<span>US-X1, US-X2 · physics</span></li>"
    ) in html
    assert (
        '<a href="us-x2-&lt;i&gt;.html">us-x2-&lt;i&gt;</a><span>A&amp;B</span>' in html
    )
    assert "<i>" not in html


PAGES = [
    {"id": "us-a1", "stories": ["US-A1"], "physics": False},
    {"id": "us-b2", "stories": ["US-B2", "US-B3"], "physics": True},
    {"id": "us-c3", "stories": ["US-C3"], "physics": False},
]


def _nav(html: str) -> str:
    match = re.search(r'<nav id="pages".*?</nav>', html, re.S)
    assert match, "no scenario selector"
    return match.group(0)


def test_the_scenario_selector_lists_every_page_and_marks_this_one():
    nav = _nav(render_html({"meta": {"id": "us-b2"}}, PAGES))

    options = re.findall(r'<option value="([^"]+)"( selected)?>([^<]*)</option>', nav)
    assert options == [
        ("us-a1", "", "us-a1 · US-A1"),
        ("us-b2", " selected", "us-b2 · US-B2, US-B3 · physics"),
        ("us-c3", "", "us-c3 · US-C3"),
    ]
    assert re.search(r'<button id="prev"[^>]* data-page="us-a1"', nav)
    assert re.search(r'<button id="next"[^>]* data-page="us-c3"', nav)


def test_the_selector_disables_the_button_past_each_end():
    first = _nav(render_html({"meta": {"id": "us-a1"}}, PAGES))
    last = _nav(render_html({"meta": {"id": "us-c3"}}, PAGES))

    assert re.search(r'<button id="prev"[^>]* disabled>', first)
    assert re.search(r'<button id="next"[^>]* data-page="us-b2"', first)
    assert re.search(r'<button id="next"[^>]* disabled>', last)


def test_a_page_written_alone_has_no_selector():
    for pages in ([], PAGES[:1]):
        html = render_html({"meta": {"id": "us-a1"}}, pages)
        assert 'id="pages"' not in html
        assert "[/] scenario" not in html


def test_a_page_missing_from_its_pages_is_an_error():
    with pytest.raises(ValueError, match="us-x9: not among the pages"):
        render_html({"meta": {"id": "us-x9"}}, PAGES)


def test_the_index_forwards_to_the_first_page_without_a_history_entry():
    html = render_index(PAGES)

    assert '<script>location.replace("us-a1.html");</script>' in html
    # Without script it still lists every page.
    assert html.count("<li>") == 3
    assert "location.replace" not in render_index([])


def test_the_page_pins_its_script_versions():
    html = render_html({"meta": {"id": "x"}})

    urls = re.findall(r'"(https://[^"]+)"', html)
    assert urls, "the page loads three.js"
    for url in urls:
        assert re.search(r"@\d+\.\d+\.\d+/", url), url


# --- the command ---------------------------------------------------------------


def test_main_writes_a_page_per_scenario_and_an_index(tmp_path):
    scenario, traces = write_twin(tmp_path)
    out = tmp_path / "view"

    assert main(["--traces", str(traces), "--out", str(out), str(scenario)]) == 0

    page = out / "us-x1-drive-at-wall.html"
    assert embedded_view(page.read_text())["meta"]["id"] == "us-x1-drive-at-wall"
    index = (out / "index.html").read_text()
    assert 'href="us-x1-drive-at-wall.html"' in index


def test_main_links_every_page_it_writes_to_the_others(tmp_path):
    scenario, traces = write_twin(tmp_path)
    scripted = tmp_path / "scenarios" / "us-x2-scripted.yaml"
    scripted.write_text(SCRIPTED)
    (traces / "us-x2-scripted.jsonl").write_text(
        json.dumps({"t": "done", "at_ms": 1000}) + "\n"
    )
    out = tmp_path / "view"

    assert (
        main(["--traces", str(traces), "--out", str(out), str(scenario), str(scripted)])
        == 0
    )

    for name, selected in (("us-x1-drive-at-wall", 0), ("us-x2-scripted", 1)):
        nav = _nav((out / f"{name}.html").read_text())
        values = re.findall(r'<option value="([^"]+)"', nav)
        assert values == ["us-x1-drive-at-wall", "us-x2-scripted"], name
        assert f'<option value="{values[selected]}" selected>' in nav
    assert (
        'location.replace("us-x1-drive-at-wall.html")'
        in (out / "index.html").read_text()
    )


def test_main_skips_a_scenario_with_no_trace_and_says_so(tmp_path, capsys):
    scenario, traces = write_twin(tmp_path)
    (traces / "us-x1-drive-at-wall.jsonl").unlink()

    assert (
        main(["--traces", str(traces), "--out", str(tmp_path / "view"), str(scenario)])
        == 1
    )

    assert "us-x1-drive-at-wall: no trace" in capsys.readouterr().err


def test_the_page_has_a_head_camera_inset_marked_as_an_estimate():
    html = render_html({"meta": {"id": "x"}})

    assert 'id="headcam"' in html
    assert "FOV estimated" in html
    # The field of view, the aspect and the head's offsets are plant.yaml's,
    # not constants of the page.
    assert "HEAD_FOV_DIAG_DEG = 66" not in html
    assert "R.camera.fov_diag_deg" in html
    assert "R.camera.pan_axis" in html
    # Pan is + = right (the firmware's sign), so the head turns clockwise.
    assert "pan.rotation.z = -(hs?.pan ?? 0)" in html


# --- surfaces --------------------------------------------------------------------


def _texels(t: dict):
    import base64

    import numpy as np

    raw = np.frombuffer(base64.b64decode(t["rgb"]), dtype=np.uint8)
    return raw.reshape(t["h"], t["w"], 3)


def test_a_scripted_scenario_has_no_surfaces(tmp_path):
    path = tmp_path / "us-x2-scripted.yaml"
    path.write_text(SCRIPTED)

    assert (
        build_view(load_scenario(path), [{"t": "done", "at_ms": 0}])["surfaces"] is None
    )


def test_the_page_draws_the_plant_s_own_texels():
    """The floor and each wall are baked with robocar_sim.texture, the functions
    the render uses, so the page shows the surfaces the planner's frames show."""
    import numpy as np

    from robocar_sim.arena import parse_arena
    from robocar_sim.texture import GRAIN_CM, face_colour, floor_colour
    from robocar_sim.trace_view import surface_textures

    data = dict(
        WALL,
        surfaces={
            "floor": {
                "rgb": [172, 126, 80],
                "pattern": "planks",
                "tile_cm": 14,
                "grain": 10,
            },
            "wall": {
                "rgb": [156, 78, 56],
                "pattern": "brick",
                "height_cm": 40,
                "grain": 6,
            },
            "obstacle": {"height_cm": 12},
        },
        obstacles=[
            {"cylinder": {"center": [40, 30], "radius_cm": 5}, "rgb": [40, 90, 160]}
        ],
    )
    arena = parse_arena(data)
    s = surface_textures(arena)

    floor = s["floor"]
    assert (floor["x0"], floor["y0"], floor["cm"]) == (-50, -60, GRAIN_CM)
    assert (floor["w"], floor["h"]) == (300, 240)
    texels = _texels(floor)
    # Row 0 is the floor's minimum y; texel (col, row) samples its centre.
    col, row = 37, 101
    want = floor_colour(
        arena.surfaces,
        arena.floor_rgb(),
        np.array(-50 + (col + 0.5) * GRAIN_CM),
        np.array(-60 + (row + 0.5) * GRAIN_CM),
    )
    assert list(texels[row, col]) == list(
        np.clip(np.floor(want + 0.5), 0, 255).astype(int)
    )

    (wall,) = s["walls"]
    assert (wall["w"], wall["h"]) == (240, 80)
    want = face_colour(
        (156, 78, 56), "brick", 24, 6, 0, np.array(10.25), np.array(3.25)
    )
    assert list(_texels(wall)[6, 20]) == list(
        np.clip(np.floor(want + 0.5), 0, 255).astype(int)
    )

    assert (s["wall_height_cm"], s["obstacle_height_cm"]) == (40.0, 12.0)
    assert s["obstacles"] == [[40, 90, 160]]


def test_a_large_surface_is_baked_coarser():
    from robocar_sim.arena import parse_arena
    from robocar_sim.trace_view import MAX_TEXELS, surface_textures

    big = parse_arena({"floor": [[0, 0], [2000, 0], [2000, 100], [0, 100]]})
    floor = surface_textures(big)["floor"]

    assert floor["w"] <= MAX_TEXELS and floor["cm"] == 2.0


def test_the_view_carries_the_surfaces(tmp_path):
    scenario, traces = write_twin(tmp_path)

    view = build_view(
        load_scenario(scenario), load_trace(traces / "us-x1-drive-at-wall.jsonl")
    )

    assert view["surfaces"]["floor"]["w"] == 300
    assert len(view["surfaces"]["walls"]) == 1
    html = render_html(view)
    assert "THREE.DataTexture" in html and "V.surfaces" in html
