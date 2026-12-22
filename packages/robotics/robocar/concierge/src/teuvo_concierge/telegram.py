"""The phone channel: a Telegram bot that talks to one person.

It asks Telegram for updates, so the home server opens no port. Request texts
pass through Telegram's servers; payer names, e-mails and order links do not.
"""

from __future__ import annotations

import logging
import re
from collections.abc import Callable
from typing import Any, Protocol

import httpx

from .commands import Message

log = logging.getLogger(__name__)

_REQUEST_LINE = re.compile(r"Request #([0-9]+) v[0-9]+")


class ChannelError(Exception):
    """The phone could not be reached. Worth another try."""


class Channel(Protocol):
    def send(self, message: Message) -> None: ...

    def poll(self, run: Callable[[str], Message]) -> None:
        """Run each new command from Lauri and show its outcome."""
        ...


class TelegramChannel:
    def __init__(
        self,
        token: str,
        user_id: int,
        *,
        base_url: str = "https://api.telegram.org",
        transport: httpx.BaseTransport | None = None,
    ) -> None:
        self._user_id = user_id
        self._offset = 0
        # httpx logs each URL at INFO, and the URL holds the bot token.
        logging.getLogger("httpx").setLevel(logging.WARNING)
        self._http = httpx.Client(
            base_url=f"{base_url}/bot{token}/", timeout=10, transport=transport
        )

    def _call(self, method: str, **params: Any) -> Any:
        try:
            reply = self._http.post(method, json=params).json()
        except (httpx.HTTPError, ValueError) as err:
            # Not the exception's text: it can hold the URL.
            raise ChannelError(f"{method}: {type(err).__name__}") from None
        if not isinstance(reply, dict) or not reply.get("ok"):
            raise ChannelError(f"{method}: refused")
        return reply["result"]

    def send(self, message: Message) -> None:
        params: dict[str, Any] = {
            # A private chat's id is the user's id. No parse_mode: the request
            # text is untrusted and stays plain.
            "chat_id": self._user_id,
            "text": message.text,
            "link_preview_options": {"is_disabled": True},
        }
        if message.buttons:
            params["reply_markup"] = {
                "inline_keyboard": [
                    [{"text": label, "callback_data": line}]
                    for label, line in message.buttons
                ]
            }
        self._call("sendMessage", **params)

    def poll(self, run: Callable[[str], Message]) -> None:
        updates = self._call(
            "getUpdates",
            offset=self._offset,
            timeout=0,
            allowed_updates=["message", "callback_query"],
        )
        for update in updates:
            line = self._line(update)
            if line is not None:
                outcome = run(line)
                try:
                    self.send(outcome)
                    if "callback_query" in update:
                        self._call(
                            "answerCallbackQuery",
                            callback_query_id=update["callback_query"]["id"],
                        )
                except ChannelError as err:
                    log.warning("outcome of a command not shown: %s", err)
            # Telegram drops an update once a later offset is asked for, so
            # one that was not handled comes again after a restart.
            self._offset = update["update_id"] + 1

    def _line(self, update: dict[str, Any]) -> str | None:
        """The command in an update, if Lauri sent it in the private chat."""
        press = update.get("callback_query")
        message = press.get("message") if press else update.get("message")
        sender = (press or message or {}).get("from", {}).get("id")
        chat = (message or {}).get("chat", {})
        if (
            sender != self._user_id
            or chat.get("id") != self._user_id
            or chat.get("type") != "private"
        ):
            log.warning("ignored a Telegram update from somebody else")
            return None
        if press:
            return press.get("data")
        text = message.get("text") if message else None
        if not message or not text:
            return None
        original = message.get("reply_to_message") or {}
        shown = _REQUEST_LINE.match(original.get("text", ""))
        if shown and original.get("from", {}).get("is_bot"):
            return f"edit {shown[1]} {text}"
        return text
