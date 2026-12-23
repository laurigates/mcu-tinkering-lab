"""The live model port: a real model answers the planner's requests.

Every reply that arrives is kept as ``<dir>/<key>.json``, and a request whose
cassette is there is answered from it, without a request and without cost
(PRD-017 H-6). The same file answers a scenario's ``replay:`` binding.
"""

from __future__ import annotations

import json
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

from .adapters import Adapter, token_bound, usage
from .models import ModelSpec
from .ports import (
    ModelPort,
    ModelPortError,
    ModelRequest,
    ModelResponse,
    read_cassette,
    write_cassette,
)
from .spend import SpendGuard

# GEMINI_TIMEOUT_MS in main/gemini_backend.c: the robot gives up on a planner
# request after this long, so a slower model fails here as it would there.
PLANNER_TIMEOUT_MS = 15000
# Statuses worth sending again later. Any other 4xx says that the request, the
# key or the model name is wrong, and the next request would get the same.
_TRANSIENT_4XX = (408, 409, 429)


@dataclass(frozen=True)
class Exchange:
    """One planner request and its reply, for the judge and the token count."""

    request: ModelRequest
    response: ModelResponse
    usage: tuple[int, int] | None
    cached: bool


class ExchangeLog:
    """A port that passes requests to another and keeps the exchanges."""

    name = "log"

    def __init__(self, port: ModelPort):
        self._port = port
        self.exchanges: list[Exchange] = []

    def respond(self, request: ModelRequest) -> ModelResponse:
        response = self._port.respond(request)
        used = usage(response.status, response.body)
        self.exchanges.append(Exchange(request, response, used, cached=False))
        return response


class LivePort:
    """One model behind a spend guard and a cassette directory.

    ``adapter`` is called on the first request that has no cassette, so a run
    answered from cassettes needs no key. ``None`` forbids sending: a missing
    cassette then fails the scenario.
    """

    name = "live"

    def __init__(
        self,
        spec: ModelSpec,
        directory: Path,
        guard: SpendGuard,
        adapter: Callable[[], Adapter] | None,
    ):
        self.spec = spec
        self.directory = Path(directory)
        self._guard = guard
        self._factory = adapter
        self._adapter: Adapter | None = None
        self._broken: str | None = None
        self.exchanges: list[Exchange] = []

    def _cassette(self, request: ModelRequest) -> ModelResponse | None:
        path = self.directory / f"{request.key}.json"
        if not path.is_file():
            return None
        # Recorded from another model or effort: not this model's answer.
        recorded_by = json.loads(path.read_text(encoding="utf-8")).get("model")
        return read_cassette(path) if recorded_by == self.spec.fingerprint else None

    def _send(self, request: ModelRequest, body: str) -> ModelResponse:
        if self._broken:
            raise ModelPortError(self._broken)
        if self._factory is None:
            raise ModelPortError(
                f"model {self.spec.name!r}: no cassette for request {request.id} at "
                f"{request.at_ms} ms (key {request.key}) in {self.directory}, and this "
                "run may not send"
            )
        if self._adapter is None:
            self._adapter = self._factory()
        bound = token_bound(self.spec, body)
        self._guard.reserve(bound)
        response = self._adapter.send(body)
        used = usage(response.status, response.body)
        self._guard.settle(bound, None if used is None else sum(used))
        if 400 <= response.status < 500 and response.status not in _TRANSIENT_4XX:
            self._broken = (
                f"model {self.spec.name!r} ({self.spec.model}) refused the request with "
                f"HTTP {response.status}, so nothing more is sent to it: "
                f"{response.body[:500]}"
            )
            raise ModelPortError(self._broken)
        if response.status == 200:
            write_cassette(self.directory, request, response, self.spec.fingerprint)
        return response

    def respond(self, request: ModelRequest) -> ModelResponse:
        if request.body is None:
            raise ModelPortError(
                f"request {request.id} at {request.at_ms} ms has no body to send: a "
                "scripted frame has no image, so only a scenario against the physics "
                "plant can be run live (ADR-041 section 7)"
            )
        response = self._cassette(request)
        cached = response is not None
        if response is None:
            response = self._send(request, request.body)
        used = usage(response.status, response.body)
        if response.latency_ms > PLANNER_TIMEOUT_MS:
            response = ModelResponse(-1, PLANNER_TIMEOUT_MS, "")
        elif response.status != 200:
            response = ModelResponse(response.status, response.latency_ms, "")
        self.exchanges.append(Exchange(request, response, used, cached))
        return response
