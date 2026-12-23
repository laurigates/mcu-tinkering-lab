"""The spend guard: one run's request and token ceilings (PRD-017 H-6).

A ceiling that is checked against what has been spent lets the request that
passes it go out. This one reserves the most a request can cost before it is
sent and refuses the request when the reservation does not fit, so the
ceiling holds as long as the reservation is an upper bound
(``adapters.token_bound``).
"""

from __future__ import annotations

from dataclasses import dataclass, field

from .ports import ModelPortError


class SpendExceeded(ModelPortError):
    """A request was not sent, because it could have passed a ceiling."""


@dataclass
class SpendGuard:
    max_requests: int
    max_tokens: int
    requests: int = 0
    tokens: int = 0
    # The message of the first refusal. A matrix stops when it is set.
    refused: str | None = field(default=None)

    def __post_init__(self) -> None:
        if self.max_requests < 0 or self.max_tokens < 0:
            raise ValueError("spend ceilings must be >= 0")

    def reserve(self, bound: int) -> None:
        """Count one request and ``bound`` tokens, or raise and count nothing."""
        why = None
        if self.requests + 1 > self.max_requests:
            why = f"request ceiling: {self.requests} of {self.max_requests} made"
        elif self.tokens + bound > self.max_tokens:
            why = (
                f"token ceiling: {self.tokens} of {self.max_tokens} spent, and the next "
                f"request can cost up to {bound}"
            )
        if why:
            self.refused = self.refused or why
            raise SpendExceeded(f"not sent, {why}")
        self.requests += 1
        self.tokens += bound

    def settle(self, bound: int, used: int | None) -> None:
        """Replace a reservation by what the reply says it used.

        ``None`` (no usage in the reply, or no reply) keeps the reservation:
        the provider may have charged for it.
        """
        if used is not None:
            self.tokens += used - bound
