"""GitHub as the App `teuvo-concierge`: start a planning run and watch it.

The App may write Actions and read pull requests, on one repository. It can
start a run; only Lauri can approve the run's deployment.
"""

from __future__ import annotations

import time
from collections.abc import Callable
from dataclasses import dataclass
from datetime import UTC, datetime
from typing import Any

import httpx
import jwt

WORKFLOW = "teuvo-plan.yml"
ENVIRONMENT = "teuvo-planning"
CLAUDE_JOB = "plan"


class GitHubError(Exception):
    """GitHub could not be reached, or its answer was not usable. Whether it
    did what was asked is not known."""


class GitHubRefused(GitHubError):
    """GitHub answered no (4xx). Nothing was started."""


@dataclass(frozen=True)
class Run:
    """What GitHub says about one planning run."""

    completed: bool
    conclusion: str | None
    approved: bool  # Lauri approved the deployment
    started: bool  # the Claude job ran at least its first step


class GitHubApp:
    def __init__(
        self,
        app_id: int,
        key: str,
        repo: str,
        *,
        transport: httpx.BaseTransport | None = None,
        clock: Callable[[], float] = time.time,
    ) -> None:
        self._app_id = app_id
        self._key = key
        self._repo = repo
        self._clock = clock
        self._token = ""
        self._token_until = 0.0
        self._http = httpx.Client(
            base_url="https://api.github.com",
            timeout=10,
            transport=transport,
            headers={
                "Accept": "application/vnd.github+json",
                "X-GitHub-Api-Version": "2022-11-28",
            },
        )

    def _send(self, method: str, path: str, token: str, **kwargs: Any) -> Any:
        try:
            reply = self._http.request(
                method, path, headers={"Authorization": f"Bearer {token}"}, **kwargs
            )
        except httpx.HTTPError as err:
            raise GitHubError(f"{method} {path}: {type(err).__name__}") from err
        code = reply.status_code
        # 408 and 429 are GitHub asking for patience, and so is a 403 that
        # names a rate limit.
        limited = code == 403 and (
            "retry-after" in reply.headers
            or reply.headers.get("x-ratelimit-remaining") == "0"
        )
        if 400 <= code < 500 and code not in (408, 429) and not limited:
            raise GitHubRefused(f"{method} {path}: {code}")
        if not reply.is_success:
            raise GitHubError(f"{method} {path}: {code}")
        if not reply.content:
            return {}
        try:
            return reply.json()
        except ValueError:
            raise GitHubError(f"{method} {path}: not JSON") from None

    def _installation_token(self) -> str:
        """A token for this repository only; GitHub ends it after an hour."""
        now = self._clock()
        if now >= self._token_until:
            # Issued a minute back, so a host clock running ahead is accepted.
            claims = {"iat": int(now) - 60, "exp": int(now) + 540}
            app = jwt.encode(
                claims | {"iss": str(self._app_id)}, self._key, algorithm="RS256"
            )
            found = self._send("GET", f"/repos/{self._repo}/installation", app)
            reply = self._send(
                "POST",
                f"/app/installations/{found['id']}/access_tokens",
                app,
                json={
                    "repositories": [self._repo.split("/")[1]],
                    "permissions": {"actions": "write", "pull_requests": "read"},
                },
            )
            self._token, self._token_until = reply["token"], now + 3000
        return self._token

    def _call(self, method: str, path: str, **kwargs: Any) -> Any:
        token = self._installation_token()
        return self._send(method, f"/repos/{self._repo}{path}", token, **kwargs)

    def ready(self) -> None:
        """Raise unless a token can be had. Called before a run is counted."""
        self._installation_token()

    def dispatch(self, code: str, category: str, summary: str) -> int | None:
        """Start a run on main. Its id, or None if GitHub did not give one."""
        reply = self._call(
            "POST",
            f"/actions/workflows/{WORKFLOW}/dispatches",
            json={
                "ref": "main",
                "inputs": {"code": code, "category": category, "summary": summary},
                "return_run_details": True,
            },
        )
        return reply.get("workflow_run_id")

    def find_run(self, code: str, since: int) -> int | None:
        """The run of this order, by the name the workflow gives it."""
        start = datetime.fromtimestamp(since, UTC).strftime("%Y-%m-%dT%H:%M:%SZ")
        reply = self._call(
            "GET",
            f"/actions/workflows/{WORKFLOW}/runs",
            params={
                "event": "workflow_dispatch",
                "created": f">={start}",
                "per_page": 100,
            },
        )
        ids = [
            r["id"]
            for r in reply["workflow_runs"]
            if r["display_title"] == f"teuvo-plan {code}"
        ]
        return max(ids, default=None)

    def run(self, run_id: int) -> Run:
        base = f"/actions/runs/{run_id}"
        run = self._call("GET", base)
        reviews = self._call("GET", f"{base}/approvals")
        jobs = self._call("GET", f"{base}/jobs", params={"per_page": 100})["jobs"]
        return Run(
            completed=run["status"] == "completed",
            conclusion=run["conclusion"],
            approved=any(
                r["state"] == "approved"
                and any(e["name"] == ENVIRONMENT for e in r["environments"])
                for r in reviews
            ),
            # A job whose deployment was rejected is listed too, with no steps.
            started=any(j["name"] == CLAUDE_JOB and j.get("steps") for j in jobs),
        )

    def cancel(self, run_id: int) -> None:
        try:
            self._call("POST", f"/actions/runs/{run_id}/cancel")
        except GitHubRefused as err:
            # 409: it ended in the meantime, which the next look will show.
            if not str(err).endswith("409"):
                raise

    def plan_pr(self, code: str) -> str | None:
        """The address of the order's open plan PR."""
        owner = self._repo.split("/")[0]
        found = self._call(
            "GET",
            "/pulls",
            params={"head": f"{owner}:teuvo/plan-{code}", "state": "open"},
        )
        return found[0]["html_url"] if found else None

    def run_url(self, run_id: int) -> str:
        return f"https://github.com/{self._repo}/actions/runs/{run_id}"
