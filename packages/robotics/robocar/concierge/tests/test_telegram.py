import json
import logging

import httpx
import pytest

from teuvo_concierge.commands import Message
from teuvo_concierge.telegram import ChannelError, TelegramChannel

LAURI = 1001
CHAT = {"id": LAURI, "type": "private"}


class Bot:
    def __init__(self) -> None:
        self.updates: list[dict] = []
        self.calls: list[tuple[str, dict]] = []
        self.ran: list[str] = []
        self.fail = False
        self.channel = TelegramChannel(
            "SECRET", LAURI, transport=httpx.MockTransport(self._answer)
        )

    def _answer(self, request: httpx.Request) -> httpx.Response:
        if self.fail:
            raise httpx.ConnectError(f"cannot reach {request.url}")
        method = request.url.path.rpartition("/")[2]
        params = json.loads(request.content)
        self.calls.append((method, params))
        result: object = True
        if method == "getUpdates":
            result = [u for u in self.updates if u["update_id"] >= params["offset"]]
        return httpx.Response(200, json={"ok": True, "result": result})

    def poll(self) -> list[str]:
        self.ran.clear()
        self.channel.poll(self._run)
        return list(self.ran)

    def _run(self, line: str) -> Message:
        self.ran.append(line)
        return Message("done")


@pytest.fixture
def bot() -> Bot:
    return Bot()


def text(update_id, words, sender=LAURI, chat=CHAT, **more):
    message = {"from": {"id": sender}, "chat": chat, "text": words} | more
    return {"update_id": update_id, "message": message}


def press(update_id, data, sender=LAURI, chat=CHAT):
    return {
        "update_id": update_id,
        "callback_query": {
            "id": "q",
            "from": {"id": sender},
            "data": data,
            "message": {"chat": chat, "from": {"id": 5, "is_bot": True}},
        },
    }


def test_a_message_is_plain_text_with_one_button_per_action(bot):
    bot.channel.send(Message("<b>*x*</b>", [("Approve text", "approve 1 1")]))
    [(method, params)] = bot.calls
    assert method == "sendMessage"
    assert params["chat_id"] == LAURI
    assert "parse_mode" not in params
    assert params["reply_markup"]["inline_keyboard"] == [
        [{"text": "Approve text", "callback_data": "approve 1 1"}]
    ]


def test_each_update_is_run_once(bot):
    bot.updates = [text(7, "list"), press(8, "approve 1 1")]
    assert bot.poll() == ["list", "approve 1 1"]
    assert bot.poll() == []


def test_only_lauri_in_the_private_chat_is_heard(bot):
    group = {"id": -5, "type": "group"}
    bot.updates = [
        text(1, "paid K7Q2", sender=666, chat={"id": 666, "type": "private"}),
        text(2, "paid K7Q2", chat=group),
        press(3, "paid K7Q2", sender=666),
        press(4, "paid K7Q2", chat=group),
        {"update_id": 5, "message": {"chat": CHAT, "text": "paid K7Q2"}},
    ]
    assert bot.poll() == []


def test_a_reply_to_a_request_edits_it(bot):
    shown = {"from": {"id": 5, "is_bot": True}, "text": "Request #12 v1\nx"}
    # A request text that imitates the first line does not redirect the edit.
    other = {"from": {"id": 5, "is_bot": True}, "text": "Order\nRequest #3 v1"}
    bot.updates = [
        text(1, "A felt gripper", reply_to_message=shown),
        text(2, "list", reply_to_message=other),
    ]
    assert bot.poll() == ["edit 12 A felt gripper", "list"]


def test_an_error_never_shows_the_token(bot, caplog):
    caplog.set_level(logging.DEBUG)
    bot.fail = True
    with pytest.raises(ChannelError) as caught:
        bot.poll()
    assert "SECRET" not in str(caught.value) + caplog.text
    assert caught.value.__cause__ is None
