"""Planning runs: one paid order at a time through teuvo-plan.yml (FR-026).

The lease row is the whole memory of a run. It is written before the dispatch,
so after a crash at any point the next look finds the run by its name, or gives
up on it after a while. An order whose run ended without a plan is held until
Lauri asks for another: nothing here starts a second run by itself.
"""

from __future__ import annotations

import logging
import sqlite3
import sys
from collections.abc import Callable
from datetime import UTC, datetime
from typing import Protocol

from .domain import IN_PLANNING, Actor, State
from .github import GitHubError, GitHubRefused, Run
from .store import Store

log = logging.getLogger(__name__)

LOOK_EVERY = 60
NO_RUN_AFTER = 900  # seconds from a dispatch to giving up on finding its run
_CLOCK_SKEW = 120  # between this host and GitHub, when looking for a run


class Runs(Protocol):
    def ready(self) -> None: ...
    def dispatch(self, code: str, category: str, summary: str) -> int | None: ...
    def find_run(self, code: str, since: int) -> int | None: ...
    def run(self, run_id: int) -> Run: ...
    def cancel(self, run_id: int) -> None: ...
    def plan_pr(self, code: str) -> str | None: ...
    def run_url(self, run_id: int) -> str: ...


class Planner:
    def __init__(
        self,
        store: Store,
        runs: Runs,
        *,
        monthly_cap: int,
        clock: Callable[[], int],
    ) -> None:
        self._store = store
        self._runs = runs
        self._monthly_cap = monthly_cap
        self._clock = clock
        self._look_at = 0

    def tick(self) -> None:
        """Look at the running plan, or start the next one."""
        now = self._clock()
        if now < self._look_at:
            return
        lease = self._store.lease()
        try:
            if lease is None:
                if not self._start_next(now):
                    return  # nothing was asked of GitHub
            elif lease["run_id"] is None:
                self._find(lease, now)
            else:
                self._follow(lease, now)
        except GitHubError as err:
            log.warning("planning run: %s", err)
        except Exception as err:
            # An answer in an unknown shape must not stop the desk.
            log.error("planning run: %s", type(err).__name__)
        self._look_at = now + LOOK_EVERY

    def _start_next(self, now: int) -> bool:
        for order in self._store.paid_orders():
            blocker = self._store.dispatch_blocker(order["id"], now, self._monthly_cap)
            if blocker is None:
                self._start(order, now)
                return True
            if self._store.dispatch_blocker(order["id"], now, sys.maxsize) is None:
                # Only the cap is in the way, and nobody else would say so.
                month = datetime.fromtimestamp(now, UTC).strftime("%Y-%m")
                self._say(f"cap:{order['id']}:{month}", f"{order['code']} {blocker}")
        return False

    def _start(self, order: sqlite3.Row, now: int) -> None:
        # A missing or uninstalled App must not use up the month's runs.
        self._runs.ready()
        if not self._store.take_lease(order["id"], now, self._monthly_cap):
            return
        try:
            run_id = self._runs.dispatch(
                order["code"], order["category"], order["text"]
            )
        except GitHubRefused as err:
            self._end(order["id"], None, f"GitHub refused to start its run ({err})")
            return
        # Any other error leaves the lease: the run may have started.
        if run_id is not None:
            self._found(order["id"], order["code"], run_id)

    def _find(self, lease: sqlite3.Row, now: int) -> None:
        since = lease["dispatched_at"] - _CLOCK_SKEW
        run_id = self._runs.find_run(lease["code"], since)
        if run_id is not None:
            self._found(lease["order_id"], lease["code"], run_id)
        elif now >= lease["dispatched_at"] + NO_RUN_AFTER:
            self._end(lease["order_id"], None, "its planning run never appeared")

    def _found(self, order_id: int, code: str, run_id: int) -> None:
        with self._store.tx():
            self._store.set_run(order_id, run_id)
            self._say(
                f"run:{run_id}",
                f"{code}: the planning run waits for your approval\n"
                f"{self._runs.run_url(run_id)}",
            )

    def _follow(self, lease: sqlite3.Row, now: int) -> None:
        order_id, run_id = lease["order_id"], lease["run_id"]
        run = self._runs.run(run_id)
        if self._store.run_must_stop():
            if run.completed:
                self._store.release_lease(order_id)
            else:
                self._runs.cancel(run_id)
            return
        if run.approved:
            self._store.move(order_id, State.APPROVED, Actor.RUN, now)
            if run.started:
                self._store.move(order_id, State.PLANNING, Actor.RUN, now)
        if not run.completed:
            return
        where = self._runs.run_url(run_id)
        if run.conclusion == "cancelled":
            self._end(order_id, None, f"its planning run was cancelled\n{where}")
        elif not (run.approved and run.started):
            self._end(order_id, None, f"its planning run did not start\n{where}")
        else:
            # Claude can end well with nothing written, so the PR is the proof.
            pr_url = None
            if run.conclusion == "success":
                pr_url = self._runs.plan_pr(lease["code"])
            if pr_url:
                with self._store.tx():
                    self._end(
                        order_id, State.PLAN_READY, f"the plan is ready\n{pr_url}"
                    )
                    self._store.set_fields(order_id, pr_url=pr_url)
            else:
                self._end(order_id, State.FAILED, f"planning failed\n{where}")

    def _end(self, order_id: int, target: State | None, why: str) -> None:
        """Close the lease. With no target the order goes back to PAID and is
        held. An exit made meanwhile stays: no run moves an order out of it."""
        now = self._clock()
        with self._store.tx():
            order = self._store.order(order_id)
            self._store.release_lease(order_id)
            if target is None:
                if State(order["state"]) in IN_PLANNING:
                    self._store.move(order_id, State.PAID, Actor.RUN, now)
                self._store.set_fields(order_id, dispatch_hold=1)
            elif not self._store.move(order_id, target, Actor.RUN, now):
                return
            text = f"{order['code']}: {why}"
            if target is not State.PLAN_READY:
                text += f"\nTo try again: rerun {order['code']}"
            self._say(f"run-end:{order_id}:{now}", text)

    def _say(self, key: str, text: str) -> None:
        self._store.add_job("say", key, {"text": text}, self._clock())
