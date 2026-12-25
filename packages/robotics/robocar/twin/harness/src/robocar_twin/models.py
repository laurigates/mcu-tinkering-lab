"""``models.yaml``: the models a matrix compares, the judge, and the ceilings."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

ADAPTERS = ("gemini", "claude")
EFFORTS = ("low", "medium", "high", "xhigh", "max")


class ModelsError(ValueError):
    """A models file that does not validate."""


@dataclass(frozen=True)
class Prices:
    """USD per million tokens, and the day somebody last checked them."""

    input: float
    output: float
    checked: str

    def cost(self, input_tokens: int, output_tokens: int) -> float:
        return (input_tokens * self.input + output_tokens * self.output) / 1e6


@dataclass(frozen=True)
class ModelSpec:
    name: str
    adapter: str
    model: str
    image_tokens: int
    max_output_tokens: int
    # What one request usually takes, for an estimate; never for the guard.
    typical_image: int
    typical_output: int
    effort: str | None = None
    prices: Prices | None = None

    @property
    def fingerprint(self) -> str:
        """What makes two replies to one request comparable; stored in a cassette."""
        return (
            f"{self.adapter}:{self.model}:{self.effort or '-'}:{self.max_output_tokens}"
        )


@dataclass(frozen=True)
class ModelsFile:
    models: dict[str, ModelSpec]
    judge: ModelSpec
    judge_repeats: int
    max_requests: int
    max_tokens: int


_SPEC_REQUIRED = {
    "adapter",
    "model",
    "image_tokens",
    "max_output_tokens",
    "typical",
    "prices",
}


def _keys(where: str, obj: Any, required: set[str], optional: set[str]) -> dict:
    if not isinstance(obj, dict):
        raise ModelsError(f"{where}: expected a mapping, got {obj!r}")
    if missing := required - set(obj):
        raise ModelsError(f"{where}: missing key(s) {sorted(missing)}")
    if unknown := set(obj) - required - optional:
        raise ModelsError(f"{where}: unknown key(s) {sorted(unknown)}")
    return obj


def _positive(where: str, value: Any) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise ModelsError(f"{where}: expected a positive integer, got {value!r}")
    return value


def _prices(where: str, raw: Any) -> Prices | None:
    if raw is None:
        return None
    d = _keys(where, raw, {"input", "output", "checked"}, set())
    for key in ("input", "output"):
        v = d[key]
        if isinstance(v, bool) or not isinstance(v, int | float) or v < 0:
            raise ModelsError(f"{where}.{key}: expected a price >= 0, got {v!r}")
    return Prices(float(d["input"]), float(d["output"]), str(d["checked"]))


def _spec(name: str, raw: Any, where: str, extra: set[str] | None = None) -> ModelSpec:
    d = _keys(where, raw, _SPEC_REQUIRED | (extra or set()), {"effort"})
    if d["adapter"] not in ADAPTERS:
        raise ModelsError(
            f"{where}.adapter: expected one of {ADAPTERS}, got {d['adapter']!r}"
        )
    effort = d.get("effort")
    if effort is not None and (d["adapter"] != "claude" or effort not in EFFORTS):
        raise ModelsError(
            f"{where}.effort: one of {EFFORTS}, and only for the claude adapter"
        )
    typical = _keys(f"{where}.typical", d["typical"], {"image", "output"}, set())
    return ModelSpec(
        name=name,
        adapter=d["adapter"],
        model=str(d["model"]),
        image_tokens=_positive(f"{where}.image_tokens", d["image_tokens"]),
        max_output_tokens=_positive(
            f"{where}.max_output_tokens", d["max_output_tokens"]
        ),
        typical_image=_positive(f"{where}.typical.image", typical["image"]),
        typical_output=_positive(f"{where}.typical.output", typical["output"]),
        effort=effort,
        prices=_prices(f"{where}.prices", d["prices"]),
    )


def load_models(path: Path) -> ModelsFile:
    try:
        raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise ModelsError(f"{path}: {exc}") from exc
    d = _keys(str(path), raw, {"models", "judge", "limits"}, set())
    if not isinstance(d["models"], dict) or not d["models"]:
        raise ModelsError(f"{path}: models: expected at least one model")
    limits = _keys(
        f"{path}: limits", d["limits"], {"max_requests", "max_tokens"}, set()
    )
    judge = _spec("judge", d["judge"], f"{path}: judge", {"repeats"})
    if judge.adapter != "claude":
        raise ModelsError(f"{path}: judge.adapter: only claude can judge")
    return ModelsFile(
        models={
            str(n): _spec(str(n), s, f"{path}: models.{n}")
            for n, s in d["models"].items()
        },
        judge=judge,
        judge_repeats=_positive(f"{path}: judge.repeats", d["judge"]["repeats"]),
        max_requests=_positive(f"{path}: limits.max_requests", limits["max_requests"]),
        max_tokens=_positive(f"{path}: limits.max_tokens", limits["max_tokens"]),
    )
