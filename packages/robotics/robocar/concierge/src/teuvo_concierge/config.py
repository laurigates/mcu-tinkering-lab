"""Settings from the environment. The service and the order page each read
their own set, so the page's process never holds the service's credentials."""

from __future__ import annotations

import base64
import binascii
import os
import re
import tomllib
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path
from urllib.parse import unquote, urlsplit

from .domain import Category
from .texts import Seller


class ConfigError(Exception):
    pass


Env = Mapping[str, str]


def _need(env: Env, name: str) -> str:
    value = env.get(name, "").strip()
    if not value:
        raise ConfigError(f"{name} is not set")
    return value


def _count(env: Env, name: str, default: int) -> int:
    raw = env.get(name) or str(default)
    if not raw.isdecimal() or int(raw) < 1:
        raise ConfigError(f"{name} must be a whole number above 0")
    return int(raw)


def data_dir(env: Env) -> Path:
    return Path(env.get("TEUVO_DATA_DIR") or "data")


def shared_dir(env: Env) -> Path:
    return Path(env.get("TEUVO_SHARED_DIR") or "shared")


def make_private_dir(path: Path) -> Path:
    path.mkdir(mode=0o700, parents=True, exist_ok=True)
    return path


def page_url(env: Env) -> str:
    url = _need(env, "TEUVO_PAGE_URL").rstrip("/")
    parts = urlsplit(url)
    local = parts.scheme == "http" and parts.hostname in ("localhost", "127.0.0.1")
    if not (parts.scheme == "https" or local) or not parts.hostname or parts.query:
        raise ConfigError("TEUVO_PAGE_URL must be an https:// address")
    return url


def seller(env: Env) -> Seller:
    return Seller(
        name=_need(env, "TEUVO_SELLER_NAME"),
        address=_need(env, "TEUVO_SELLER_ADDRESS"),
        email=_need(env, "TEUVO_SELLER_EMAIL"),
        phone=_need(env, "TEUVO_SELLER_PHONE"),
    )


def load_fees(path: Path) -> dict[Category, int]:
    """Whole euros for every category, from the [fees] table."""
    try:
        table = tomllib.loads(path.read_text()).get("fees", {})
    except (OSError, tomllib.TOMLDecodeError) as err:
        raise ConfigError(f"cannot read the fee table {path}: {err}") from err
    if table.keys() != {c.value for c in Category}:
        raise ConfigError(f"{path}: [fees] must list exactly {', '.join(Category)}")
    for name, fee in table.items():
        # Four digits is what the facts document is sized for.
        if type(fee) is not int or not 1 <= fee <= 9999:
            raise ConfigError(f"{path}: {name} must be 1 to 9999 whole euros")
    return {Category(name): fee for name, fee in table.items()}


@dataclass(frozen=True)
class Endpoint:
    host: str
    port: int
    user: str | None
    password: str | None = field(repr=False)
    tls: bool


def _endpoint(env: Env, name: str, plain: str, secure: str, ports: dict) -> Endpoint:
    try:
        url = urlsplit(_need(env, name))
        port = url.port
    except ValueError:
        # `from None`: the original message can quote the password.
        raise ConfigError(f"{name} is not a valid URL") from None
    if url.scheme not in (plain, secure) or not url.hostname:
        raise ConfigError(f"{name} must be {plain}:// or {secure}://")
    return Endpoint(
        host=url.hostname,
        port=port or ports[url.scheme],
        user=unquote(url.username) if url.username else None,
        password=unquote(url.password) if url.password else None,
        tls=url.scheme == secure,
    )


@dataclass(frozen=True)
class GitHubSettings:
    app_id: int
    key: str = field(repr=False)
    repo: str


def _github(env: Env) -> GitHubSettings | None:
    """The App that starts planning runs. Without its key nothing is planned."""
    raw = env.get("TEUVO_GITHUB_KEY_BASE64")
    if not raw:
        return None
    try:
        key = base64.b64decode(raw, validate=True).decode("ascii")
    except (binascii.Error, ValueError):
        key = ""
    if "PRIVATE KEY-----" not in key:
        raise ConfigError("TEUVO_GITHUB_KEY_BASE64 is not a PEM key in base64")
    repo = _need(env, "TEUVO_GITHUB_REPO")
    if not re.fullmatch(r"[\w.-]+/[\w.-]+", repo, re.ASCII):
        raise ConfigError("TEUVO_GITHUB_REPO must be owner/name")
    _need(env, "TEUVO_GITHUB_APP_ID")
    return GitHubSettings(_count(env, "TEUVO_GITHUB_APP_ID", 1), key, repo)


@dataclass(frozen=True)
class ServiceConfig:
    page_url: str
    seller: Seller
    fees: dict[Category, int]
    mqtt: Endpoint
    smtp: Endpoint
    mail_from: str
    stripe_key: str = field(repr=False)
    livemode: bool
    payment_methods: list[str]
    telegram_token: str | None = field(repr=False)
    telegram_user_id: int | None
    requests_per_day: int
    github: GitHubSettings | None
    plans_per_month: int


def service_config(env: Env = os.environ) -> ServiceConfig:
    key = _need(env, "TEUVO_STRIPE_KEY")
    if not key.startswith(("rk_test_", "rk_live_")):
        raise ConfigError("TEUVO_STRIPE_KEY must be a restricted key (rk_…)")
    livemode = key.startswith("rk_live_")
    if livemode and env.get("TEUVO_TERMS_REVIEWED") != "1":
        raise ConfigError(
            "a live Stripe key needs TEUVO_TERMS_REVIEWED=1: the payer texts in"
            " texts.py are drafts until somebody has reviewed them (PRD-014)"
        )
    token = env.get("TEUVO_TELEGRAM_TOKEN") or None
    user_id = None
    if token:
        raw = _need(env, "TEUVO_TELEGRAM_USER_ID")
        if not raw.isdecimal():
            raise ConfigError("TEUVO_TELEGRAM_USER_ID must be your numeric user id")
        user_id = int(raw)
    methods = (env.get("TEUVO_PAYMENT_METHODS") or "card,mobilepay").split(",")
    if not set(methods) <= {"card", "mobilepay"}:
        # Both confirm at once; a delayed method would need more of the flow.
        raise ConfigError("TEUVO_PAYMENT_METHODS may name card and mobilepay only")
    return ServiceConfig(
        page_url=page_url(env),
        seller=seller(env),
        fees=load_fees(Path(_need(env, "TEUVO_FEES_FILE"))),
        mqtt=_endpoint(
            env, "TEUVO_MQTT_URL", "mqtt", "mqtts", {"mqtt": 1883, "mqtts": 8883}
        ),
        smtp=_endpoint(
            env, "TEUVO_SMTP_URL", "smtp", "smtps", {"smtp": 587, "smtps": 465}
        ),
        mail_from=_need(env, "TEUVO_MAIL_FROM"),
        stripe_key=key,
        livemode=livemode,
        payment_methods=methods,
        telegram_token=token,
        telegram_user_id=user_id,
        requests_per_day=_count(env, "TEUVO_REQUESTS_PER_DAY", 5),
        github=_github(env),
        plans_per_month=_count(env, "TEUVO_PLANS_PER_MONTH", 4),
    )


@dataclass(frozen=True)
class PageConfig:
    seller: Seller
    webhook_secret: str = field(repr=False)


def page_config(env: Env = os.environ) -> PageConfig:
    secret = _need(env, "TEUVO_STRIPE_WEBHOOK_SECRET")
    if not secret.startswith("whsec_"):
        raise ConfigError("TEUVO_STRIPE_WEBHOOK_SECRET must be a whsec_… value")
    for name in (
        "TEUVO_STRIPE_KEY",
        "TEUVO_TELEGRAM_TOKEN",
        "TEUVO_SMTP_URL",
        "TEUVO_GITHUB_KEY_BASE64",
    ):
        if env.get(name):
            raise ConfigError(f"{name} does not belong in the order page's process")
    return PageConfig(seller=seller(env), webhook_secret=secret)
