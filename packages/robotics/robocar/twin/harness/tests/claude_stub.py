"""The anthropic SDK over a canned transport: real request building and parsing."""

from __future__ import annotations

import json

import anthropic
import httpx2


def message(content, stop_reason="tool_use", input_tokens=900, output_tokens=40):
    return {
        "id": "msg_1",
        "type": "message",
        "role": "assistant",
        "model": "claude-opus-5-6",
        "content": content,
        "stop_reason": stop_reason,
        "stop_sequence": None,
        "usage": {"input_tokens": input_tokens, "output_tokens": output_tokens},
    }


def tool_use(name, **args):
    return {"type": "tool_use", "id": f"toolu_{name}", "name": name, "input": args}


def verdict(score, reason="because"):
    text = json.dumps({"reason": reason, "score": score})
    return message([{"type": "text", "text": text}], "end_turn")


class Claude:
    """``client`` answers each request with ``reply(request_json) -> (status, json)``."""

    def __init__(self, reply):
        self.requests = []

        def handle(request):
            sent = json.loads(request.content)
            self.requests.append(sent)
            answer = reply(sent)
            if isinstance(answer, Exception):
                raise answer
            status, payload = answer
            return httpx2.Response(status, json=payload)

        self.client = anthropic.Anthropic(
            api_key="test",
            max_retries=0,
            http_client=httpx2.Client(transport=httpx2.MockTransport(handle)),
        )
