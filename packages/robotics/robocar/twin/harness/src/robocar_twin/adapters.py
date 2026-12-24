"""Model adapters: send the firmware's Gemini request body to a provider.

``GeminiAdapter`` sends the body byte for byte. ``ClaudeAdapter`` translates it
to the Messages API and the reply back to Gemini's ``generateContent`` shape,
so the firmware's ``gemini_parse.c`` reads both. The translation is lossy, and
a scorecard names the adapter for that reason (ADR-030 section 5):

- Gemini's ``toolConfig`` mode ANY forces a function call. Current Claude
  models refuse a forced ``tool_choice``, so the request says so in words.
- The firmware sends ``thinkingBudget: 0``. Claude's thinking cannot be turned
  off on the pinned model; ``effort`` in models.yaml is the nearest control.
- Audio parts have no equivalent, so a voice turn cannot be translated.

Neither adapter retries, because a retry is a second request that the spend
guard has not counted. No fallback model is configured on Claude either: a
reply from another model would be scored under the wrong name.
"""

from __future__ import annotations

import json
import os
import time
import urllib.error
import urllib.request
from collections.abc import Callable
from typing import Any, Protocol

from .models import ModelSpec
from .ports import ModelPortError, ModelResponse

GEMINI_ENDPOINT = (
    "https://generativelanguage.googleapis.com/v1beta/models/{model}:generateContent"
)
# Tokens a provider adds around a request: tool-use and structured-output
# preambles, role markers. Not published as a maximum, so this is generous.
OVERHEAD_TOKENS = 3000
HTTP_TIMEOUT_S = 60.0

CALL_A_TOOL = (
    "Answer only by calling the tools you are given. Call exactly one of the movement "
    "tools (drive, track, rotate, stop), and with it any of the others that the message "
    "asks for. Write no other text."
)

Transport = Callable[[str, bytes, dict[str, str]], tuple[int, str]]
Clock = Callable[[], float]


class Adapter(Protocol):
    spec: ModelSpec

    def send(self, body: str) -> ModelResponse: ...


def _urllib_transport(
    url: str, data: bytes, headers: dict[str, str]
) -> tuple[int, str]:
    req = urllib.request.Request(url, data=data, headers=headers, method="POST")
    try:
        with urllib.request.urlopen(req, timeout=HTTP_TIMEOUT_S) as resp:
            return resp.status, resp.read().decode("utf-8")
    except urllib.error.HTTPError as exc:
        return exc.code, exc.read().decode("utf-8", errors="replace")
    except (urllib.error.URLError, TimeoutError, ConnectionError):
        return -1, ""


def _parts(request: dict[str, Any]) -> list[dict[str, Any]]:
    return [p for c in request.get("contents", []) for p in c.get("parts", [])]


def bound(spec: ModelSpec, text_bytes: int, images: int, output: int) -> int:
    """Tokens a request cannot exceed: a token is at least one byte of text."""
    return text_bytes + images * spec.image_tokens + OVERHEAD_TOKENS + output


def typical(spec: ModelSpec, text_bytes: int, images: int) -> tuple[int, int]:
    """``(input, output)`` a request is likely to take, at four bytes a token."""
    return text_bytes // 4 + images * spec.typical_image, spec.typical_output


def request_size(body: str) -> tuple[int, int]:
    """``(bytes of everything but the images, number of images)`` of a request."""
    media = [p["inlineData"] for p in _parts(json.loads(body)) if "inlineData" in p]
    if any(not m["mimeType"].startswith("image/") for m in media):
        raise ModelPortError("only image parts have a token bound, not audio")
    return len(body.encode("utf-8")) - sum(len(m["data"]) for m in media), len(media)


def token_bound(spec: ModelSpec, body: str) -> int:
    """The most tokens this request can cost, input and output."""
    asked = json.loads(body).get("generationConfig", {}).get("maxOutputTokens")
    output = min(asked or spec.max_output_tokens, spec.max_output_tokens)
    return bound(spec, *request_size(body), output)


def usage(status: int, body: str) -> tuple[int, int] | None:
    """``(input, output)`` tokens of a reply, thinking counted as output.

    A refused request (4xx) is not billed, so it used none. ``None`` when the
    reply does not say, which is every failure on the provider's side.
    """
    if 400 <= status < 500:
        return 0, 0
    if status != 200:
        return None
    try:
        meta = json.loads(body)["usageMetadata"]
        total, prompt = meta["totalTokenCount"], meta["promptTokenCount"]
    except (json.JSONDecodeError, KeyError, TypeError):
        return None
    if type(total) is not int or type(prompt) is not int or not 0 <= prompt <= total:
        return None
    return prompt, total - prompt


class GeminiAdapter:
    """The body as the firmware built it, to the model models.yaml names."""

    def __init__(
        self,
        spec: ModelSpec,
        *,
        api_key: str | None = None,
        transport: Transport = _urllib_transport,
        clock: Clock = time.monotonic,
    ):
        key = api_key if api_key is not None else os.environ.get("GEMINI_API_KEY")
        if not key:
            raise ModelPortError(f"model {spec.name!r} needs GEMINI_API_KEY")
        self.spec = spec
        self._key = key
        self._transport = transport
        self._clock = clock

    def send(self, body: str) -> ModelResponse:
        headers = {"Content-Type": "application/json", "x-goog-api-key": self._key}
        start = self._clock()
        status, text = self._transport(
            GEMINI_ENDPOINT.format(model=self.spec.model), body.encode("utf-8"), headers
        )
        return ModelResponse(status, round((self._clock() - start) * 1000), text)


def _schema(node: dict[str, Any]) -> dict[str, Any]:
    """A Gemini parameter schema (OpenAPI flavour) as JSON Schema for a strict tool."""
    out: dict[str, Any] = {"type": node["type"].lower()}
    for key in ("description", "enum", "required"):
        if key in node:
            out[key] = node[key]
    if "items" in node:
        out["items"] = _schema(node["items"])
    if out["type"] == "object":
        out["properties"] = {
            k: _schema(v) for k, v in node.get("properties", {}).items()
        }
        out.setdefault("required", [])
        out["additionalProperties"] = False
    return out


def to_claude(spec: ModelSpec, body: str) -> dict[str, Any]:
    """``messages.create`` arguments for a Gemini planner request."""
    request = json.loads(body)
    content: list[dict[str, Any]] = []
    for part in _parts(request):
        if "text" in part:
            content.append({"type": "text", "text": part["text"]})
        elif "inlineData" in part:
            data = part["inlineData"]
            if not data["mimeType"].startswith("image/"):
                raise ModelPortError(
                    f"model {spec.name!r}: the claude adapter cannot send {data['mimeType']}"
                )
            source = {
                "type": "base64",
                "media_type": data["mimeType"],
                "data": data["data"],
            }
            content.append({"type": "image", "source": source})
        else:
            raise ModelPortError(
                f"model {spec.name!r}: no translation for a part with {sorted(part)}"
            )
    tools = [
        {
            "name": fn["name"],
            "description": fn["description"],
            "input_schema": _schema(fn.get("parameters") or {"type": "OBJECT"}),
            "strict": True,
        }
        for group in request.get("tools", [])
        for fn in group.get("functionDeclarations", [])
    ]
    system = [p["text"] for p in request.get("systemInstruction", {}).get("parts", [])]
    args: dict[str, Any] = {
        "model": spec.model,
        "max_tokens": spec.max_output_tokens,
        "messages": [{"role": "user", "content": content}],
    }
    if tools:
        args["tools"] = tools
        args["tool_choice"] = {"type": "auto"}
        system.append(CALL_A_TOOL)
    if system:
        args["system"] = "\n\n".join(system)
    if spec.effort:
        args["output_config"] = {"effort": spec.effort}
    return args


_FINISH = {
    "tool_use": "STOP",
    "end_turn": "STOP",
    "max_tokens": "MAX_TOKENS",
    "refusal": "SAFETY",
    "schema_enforcement_failed": "MALFORMED_FUNCTION_CALL",
}


def input_tokens(u: Any) -> int:
    return (
        u.input_tokens
        + (u.cache_creation_input_tokens or 0)
        + (u.cache_read_input_tokens or 0)
    )


def from_claude(message: Any) -> str:
    """A Messages API reply as the ``generateContent`` body gemini_parse.c reads."""
    parts: list[dict[str, Any]] = []
    # Any other stop reason can leave a call cut short, so its calls are dropped.
    if message.stop_reason in ("tool_use", "end_turn"):
        for block in message.content:
            if block.type == "tool_use":
                call = {"name": block.name, "args": block.input}
                parts.append({"functionCall": call})
            elif block.type == "text":
                parts.append({"text": block.text})
    prompt, output = input_tokens(message.usage), message.usage.output_tokens
    return json.dumps(
        {
            "candidates": [
                {
                    "content": {"role": "model", "parts": parts},
                    "finishReason": _FINISH.get(message.stop_reason, "OTHER"),
                }
            ],
            "usageMetadata": {
                "promptTokenCount": prompt,
                "candidatesTokenCount": output,
                "totalTokenCount": prompt + output,
            },
        },
        separators=(",", ":"),
        ensure_ascii=False,
    )


def claude_client() -> Any:
    """The SDK client, with its retries off (see the module docstring).

    Its credentials are the SDK's own: ANTHROPIC_API_KEY or an ``ant auth
    login`` profile.
    """
    try:
        import anthropic
    except ImportError as exc:
        raise ModelPortError(
            "the claude adapter needs the anthropic package: uv sync --group live"
        ) from exc
    return anthropic.Anthropic(max_retries=0, timeout=HTTP_TIMEOUT_S)


def claude_call(client: Any, args: dict[str, Any]) -> tuple[int, Any]:
    """``(status, message)``; the message is the error text unless status is 200."""
    import anthropic

    try:
        return 200, client.messages.create(**args)
    except anthropic.APIStatusError as exc:
        return exc.status_code, exc.message
    except anthropic.APIConnectionError as exc:
        return -1, str(exc)
    except (anthropic.AnthropicError, TypeError) as exc:
        # The SDK raises before sending when it finds no credentials.
        raise ModelPortError(f"claude request not sent: {exc}") from exc


class ClaudeAdapter:
    def __init__(
        self, spec: ModelSpec, *, client: Any = None, clock: Clock = time.monotonic
    ):
        self.spec = spec
        self._client = client if client is not None else claude_client()
        self._clock = clock

    def send(self, body: str) -> ModelResponse:
        args = to_claude(self.spec, body)
        start = self._clock()
        status, message = claude_call(self._client, args)
        latency = round((self._clock() - start) * 1000)
        text = from_claude(message) if status == 200 else str(message)
        return ModelResponse(status, latency, text)


def adapter_for(spec: ModelSpec) -> Adapter:
    return {"gemini": GeminiAdapter, "claude": ClaudeAdapter}[spec.adapter](spec)
