"""The service process: the broker connection around `Concierge.tick`."""

from __future__ import annotations

import logging
import queue
import signal
import threading
import time
from pathlib import Path

import paho.mqtt.client as mqtt
from paho.mqtt.enums import CallbackAPIVersion

from .config import Endpoint, ServiceConfig
from .github import GitHubApp
from .mailer import Mailer
from .payments import StripeRail
from .planner import Planner
from .service import Concierge
from .shared import Inbox, ProjectionFile
from .store import Store
from .telegram import TelegramChannel

log = logging.getLogger(__name__)

STATUS_TOPIC = "teuvo/concierge/status"
SUBSCRIPTIONS = [("teuvo/+/upgrade/request", 1), ("teuvo/+/status", 1)]
TICK_SECONDS = 2


def build(config: ServiceConfig, data: Path, shared: Path) -> Concierge:
    channel = None
    if config.telegram_token and config.telegram_user_id:
        channel = TelegramChannel(config.telegram_token, config.telegram_user_id)
    store = Store(data / "concierge.db")

    def clock() -> int:
        return int(time.time())

    planner = None
    if config.github:
        app = GitHubApp(config.github.app_id, config.github.key, config.github.repo)
        planner = Planner(store, app, monthly_cap=config.plans_per_month, clock=clock)
    else:
        log.info("no GitHub App key: paid orders wait, nothing is planned")
    return Concierge(
        store=store,
        rail=StripeRail(
            config.stripe_key,
            page_url=config.page_url,
            methods=config.payment_methods,
        ),
        mailer=Mailer(config.smtp, config.mail_from),
        channel=channel,
        inbox=Inbox(shared / "inbox.db"),
        projection=ProjectionFile(shared / "projection.json"),
        fees=config.fees,
        seller=config.seller,
        page_url=config.page_url,
        livemode=config.livemode,
        requests_per_day=config.requests_per_day,
        clock=clock,
        planner=planner,
    )


class Broker:
    """The MQTT session. It is persistent, and a message is acknowledged only
    after it was handled, so a request survives a crash of this process."""

    def __init__(self, server: Endpoint) -> None:
        self.received: queue.SimpleQueue[mqtt.MQTTMessage] = queue.SimpleQueue()
        self.connected_again = threading.Event()
        self.client = mqtt.Client(
            CallbackAPIVersion.VERSION2,
            client_id="concierge",
            clean_session=False,
            manual_ack=True,
        )
        if server.user:
            self.client.username_pw_set(server.user, server.password)
        if server.tls:
            self.client.tls_set()
        self.client.will_set(STATUS_TOPIC, "offline", qos=1, retain=True)
        self.client.on_connect = self._on_connect
        self.client.on_message = lambda _c, _u, message: self.received.put(message)
        self.client.connect_async(server.host, server.port)

    def _on_connect(self, client, _userdata, _flags, reason, _properties) -> None:
        if reason.is_failure:
            log.error("the broker refused the connection: %s", reason)
            return
        client.subscribe(SUBSCRIPTIONS)
        client.publish(STATUS_TOPIC, "online", qos=1, retain=True)
        self.connected_again.set()

    def handle_received(self, concierge: Concierge) -> None:
        while True:
            try:
                message = self.received.get_nowait()
            except queue.Empty:
                return
            concierge.on_message(message.topic, bytes(message.payload))
            self.client.ack(message.mid, message.qos)

    def stop(self) -> None:
        if self.client.is_connected():
            try:
                self.client.publish(
                    STATUS_TOPIC, "offline", qos=1, retain=True
                ).wait_for_publish(5)
            except (RuntimeError, ValueError) as err:
                log.warning("offline not published: %s", err)
        self.client.disconnect()
        self.client.loop_stop()


def run(config: ServiceConfig, data: Path, shared: Path) -> None:
    concierge = build(config, data, shared)
    broker = Broker(config.mqtt)
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    broker.client.loop_start()
    log.info("running, Stripe %s", "LIVE" if config.livemode else "sandbox")
    try:
        while not stop.is_set():
            broker.handle_received(concierge)
            concierge.tick()
            if broker.connected_again.is_set():
                broker.connected_again.clear()
                concierge.store.all_facts_due()
            if broker.client.is_connected():
                for topic, payload in concierge.facts():
                    broker.client.publish(topic, payload, qos=1)
            stop.wait(TICK_SECONDS)
    finally:
        # Also after a crash: the desk must not look open with nobody in it.
        broker.stop()
        concierge.store.close()
