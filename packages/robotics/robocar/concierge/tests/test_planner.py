"""Planning runs: the lease, what a run's outcome does to its order, and the
GitHub calls themselves."""

import json

import httpx
import pytest
from conftest import START
from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric import rsa

from teuvo_concierge.domain import State
from teuvo_concierge.github import GitHubApp, GitHubError, GitHubRefused, Run
from teuvo_concierge.planner import LOOK_EVERY, NO_RUN_AFTER, Planner

WAITING = Run(completed=False, conclusion=None, approved=False, started=False)
APPROVED = Run(completed=False, conclusion=None, approved=True, started=False)
RUNNING = Run(completed=False, conclusion=None, approved=True, started=True)


def ended(conclusion, *, approved=True, started=True):
    return Run(True, conclusion, approved, started)


class FakeRuns:
    def __init__(self):
        self.dispatched, self.cancelled = [], []
        self.state = WAITING
        self.pr = None
        self.gives_id = True
        self.error = self.not_ready = None
        self.listed = None

    def ready(self):
        if self.not_ready:
            raise self.not_ready

    def dispatch(self, code, category, summary):
        self.dispatched.append((code, category, summary))
        if self.error:
            raise self.error
        return 100 + len(self.dispatched) if self.gives_id else None

    def find_run(self, code, since):
        return self.listed

    def run(self, run_id):
        return self.state

    def cancel(self, run_id):
        self.cancelled.append(run_id)

    def plan_pr(self, code):
        return self.pr

    def run_url(self, run_id):
        return f"https://github.example/{run_id}"


@pytest.fixture
def runs(desk):
    runs = FakeRuns()
    desk.service.planner = Planner(desk.store, runs, monthly_cap=2, clock=desk.clock)
    return runs


def look(desk, runs, state=None):
    if state:
        runs.state = state
    desk.clock.advance(LOOK_EVERY)
    desk.tick()
    return desk.order(1)


def test_a_paid_order_becomes_a_plan(desk, runs):
    order = desk.paid()
    assert runs.dispatched == [(order["code"], "motion", "A small gripper")]
    assert "waits for your approval\nhttps://github.example/101" in desk.shown()
    assert look(desk, runs, WAITING)["state"] == State.PAID
    assert look(desk, runs, APPROVED)["state"] == State.APPROVED
    assert look(desk, runs, RUNNING)["state"] == State.PLANNING
    runs.pr = "https://github.example/pull/7"
    order = look(desk, runs, ended("success"))
    assert (order["state"], order["pr_url"]) == (State.PLAN_READY, runs.pr)
    assert desk.store.lease() is None
    look(desk, runs)
    assert len(runs.dispatched) == 1


def test_a_quick_run_passes_through_every_state(desk, runs):
    desk.paid()
    runs.pr = "https://github.example/pull/7"
    look(desk, runs, ended("success"))
    states = [t["target"] for t in desk.store.history(1)]
    assert states[-4:] == ["PAID", "APPROVED", "PLANNING", "PLAN_READY"]


@pytest.mark.parametrize(
    ("state", "after"),
    [
        (ended("success"), State.FAILED),  # Claude ended well and wrote nothing
        (ended("failure"), State.FAILED),
        (ended("timed_out"), State.FAILED),
        (ended("cancelled"), State.PAID),
        (ended("cancelled", started=False), State.PAID),
        (ended("failure", approved=False, started=False), State.PAID),  # rejected
        (ended("failure", started=False), State.PAID),
    ],
)
def test_a_run_without_a_plan_waits_for_lauri(desk, runs, state, after):
    order = desk.paid()
    assert look(desk, runs, state)["state"] == after
    assert desk.store.lease() is None
    assert f"rerun {order['code']}" in desk.shown()
    look(desk, runs)
    assert len(runs.dispatched) == 1
    desk.say(f"rerun {order['code']}")
    look(desk, runs)
    assert len(runs.dispatched) == 2


def test_an_open_pr_does_not_make_a_failed_run_a_plan(desk, runs):
    desk.paid()
    runs.pr = "https://github.example/pull/7"
    assert look(desk, runs, ended("failure"))["state"] == State.FAILED


def test_one_run_at_a_time_and_a_monthly_cap(desk, runs):
    for req_id in ("r1", "r2", "r3"):
        desk.paid(req_id)
    look(desk, runs)
    assert len(runs.dispatched) == 1
    look(desk, runs, ended("failure"))
    look(desk, runs, WAITING)
    assert [d[0] for d in runs.dispatched] == [
        desk.order(1)["code"],
        desk.order(2)["code"],
    ]
    look(desk, runs, ended("failure"))
    look(desk, runs)
    look(desk, runs)
    assert len(runs.dispatched) == 2
    assert desk.shown().count("2 planning runs are used") == 1


@pytest.mark.parametrize("line", ["cancel", "refunded"])
def test_an_exit_cancels_the_run_and_keeps_its_state(desk, runs, line):
    order = desk.paid()
    look(desk, runs, RUNNING)
    desk.say(f"{line} {order['code']}")
    left = desk.order(1)["state"]
    look(desk, runs)
    assert runs.cancelled == [101]
    assert desk.store.lease()  # held until the run has ended
    runs.pr = "https://github.example/pull/7"
    assert look(desk, runs, ended("success"))["state"] == left
    assert desk.store.lease() is None


def test_a_dispatch_with_no_answer_is_looked_for_and_not_repeated(desk, runs):
    runs.error = GitHubError("ReadTimeout")
    desk.paid()
    look(desk, runs)
    assert desk.store.lease()["run_id"] is None
    runs.listed = 555
    look(desk, runs)
    assert desk.store.lease()["run_id"] == 555
    assert len(runs.dispatched) == 1


def test_a_run_that_never_appears_is_given_up(desk, runs):
    runs.gives_id = False
    desk.paid()
    desk.clock.advance(NO_RUN_AFTER)
    desk.tick()
    assert desk.store.lease() is None
    assert "never appeared" in desk.shown()
    look(desk, runs)
    assert len(runs.dispatched) == 1


def test_a_refused_dispatch_is_told_and_held(desk, runs):
    runs.error = GitHubRefused("POST: 422")
    assert desk.paid()["state"] == State.PAID
    assert desk.store.lease() is None
    look(desk, runs)
    assert len(runs.dispatched) == 1
    assert "refused to start" in desk.shown()


def test_an_app_that_is_not_installed_uses_no_run(desk, runs):
    runs.not_ready = GitHubRefused("GET installation: 404")
    desk.paid()
    look(desk, runs)
    assert not runs.dispatched
    runs.not_ready = None
    look(desk, runs)
    assert len(runs.dispatched) == 1


def test_github_being_down_stops_nothing_else(desk, runs, monkeypatch):
    desk.paid()

    def down(run_id):
        raise GitHubError("ConnectError")

    monkeypatch.setattr(runs, "run", down)
    look(desk, runs)
    desk.ask("r9")
    assert len(desk.store.pending_requests()) == 1


# The GitHub calls


@pytest.fixture(scope="module")
def key():
    made = rsa.generate_private_key(public_exponent=65537, key_size=2048)
    return made.private_bytes(
        serialization.Encoding.PEM,
        serialization.PrivateFormat.PKCS8,
        serialization.NoEncryption(),
    ).decode()


class Server:
    def __init__(self, answers):
        self.answers = answers
        self.seen = []

    def __call__(self, request):
        path = request.url.path.removeprefix("/repos/o/r")
        self.seen.append(request)
        if path == "/installation":
            return httpx.Response(200, json={"id": 9})
        if path == "/app/installations/9/access_tokens":
            return httpx.Response(201, json={"token": "ghs_x"})
        answer = self.answers[path]
        if isinstance(answer, httpx.Response):
            return answer
        return httpx.Response(200, json=answer)


def app(key, answers, clock=lambda: START):
    server = Server(answers)
    return (
        GitHubApp(1, key, "o/r", transport=httpx.MockTransport(server), clock=clock),
        server,
    )


DISPATCH = "/actions/workflows/teuvo-plan.yml/dispatches"


def test_the_dispatch_is_on_main_with_a_token_for_one_repo(key):
    github, server = app(key, {DISPATCH: {"workflow_run_id": 42}})
    assert github.dispatch("K7Q2", "motion", "Tarttuja") == 42
    _, token, dispatch = server.seen
    assert json.loads(token.content) == {
        "repositories": ["r"],
        "permissions": {"actions": "write", "pull_requests": "read"},
    }
    body = json.loads(dispatch.content)
    assert body["ref"] == "main"
    assert body["inputs"]["summary"] == "Tarttuja"
    assert dispatch.headers["authorization"] == "Bearer ghs_x"


def test_the_token_is_kept_and_then_renewed(key):
    now = [START]
    github, server = app(key, {"/pulls": []}, lambda: now[0])
    github.plan_pr("K7Q2")
    github.plan_pr("K7Q2")
    assert len(server.seen) == 4
    now[0] += 3600
    github.plan_pr("K7Q2")
    assert len(server.seen) == 7


def test_an_empty_answer_to_a_dispatch_gives_no_id(key):
    github, _ = app(key, {DISPATCH: httpx.Response(204)})
    assert github.dispatch("K7Q2", "motion", "x") is None


@pytest.mark.parametrize(
    ("status", "headers", "error"),
    [
        (422, {}, GitHubRefused),
        (403, {}, GitHubRefused),
        (403, {"x-ratelimit-remaining": "0"}, GitHubError),
        (429, {}, GitHubError),
        (502, {}, GitHubError),
    ],
)
def test_a_refusal_and_a_failure_differ(key, status, headers, error):
    github, _ = app(key, {DISPATCH: httpx.Response(status, headers=headers)})
    with pytest.raises(GitHubError) as caught:
        github.dispatch("K7Q2", "motion", "x")
    assert type(caught.value) is error


def test_a_run_is_found_by_its_exact_name(key):
    listed = [
        {"id": 5, "display_title": "teuvo-plan K7Q2"},
        {"id": 8, "display_title": "teuvo-plan K7Q2"},
        {"id": 9, "display_title": "teuvo-plan K7Q3"},
    ]
    path = "/actions/workflows/teuvo-plan.yml/runs"
    github, server = app(key, {path: {"workflow_runs": listed}})
    assert github.find_run("K7Q2", START) == 8
    assert github.find_run("ZZZZ", START) is None
    assert server.seen[2].url.params["created"].startswith(">=2026-12-2")


@pytest.mark.parametrize(
    ("reviews", "jobs", "approved", "started"),
    [
        ([], [], False, False),
        (["rejected"], [{"name": "plan", "steps": []}], False, False),
        (["approved"], [{"name": "plan", "steps": []}], True, False),
        (["approved"], [{"name": "plan", "steps": [{}]}], True, True),
        ([], [{"name": "preflight", "steps": [{}]}], False, False),
    ],
)
def test_a_run_is_read_from_its_reviews_and_jobs(key, reviews, jobs, approved, started):
    base = "/actions/runs/42"
    answers = {
        base: {"status": "waiting", "conclusion": None},
        f"{base}/approvals": [
            {"state": s, "environments": [{"name": "teuvo-planning"}]} for s in reviews
        ],
        f"{base}/jobs": {"jobs": jobs},
    }
    github, _ = app(key, answers)
    assert github.run(42) == Run(False, None, approved, started)


def test_cancelling_an_ended_run_is_no_error(key):
    path = "/actions/runs/42/cancel"
    app(key, {path: httpx.Response(409)})[0].cancel(42)
    with pytest.raises(GitHubRefused):
        app(key, {path: httpx.Response(403)})[0].cancel(42)
