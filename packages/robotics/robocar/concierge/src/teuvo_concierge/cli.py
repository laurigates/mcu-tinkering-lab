"""teuvo-concierge: `run` the service, serve the `page`, or `ctl` an action."""

from __future__ import annotations

import argparse
import logging
import os
import sys
import time
from pathlib import Path

from . import config
from .store import Store


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="teuvo-concierge", description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("run", help="the service: broker, orders, phone, Stripe, mail")
    page = sub.add_parser("page", help="the public order page and webhook receiver")
    page.add_argument("--port", type=int, default=8080)
    ctl = sub.add_parser("ctl", help="a phone action, on the host (try: ctl help)")
    ctl.add_argument("line", nargs="+")
    backup = sub.add_parser("backup", help="copy the database while it runs")
    backup.add_argument("path", type=Path)
    args = parser.parse_args(argv)
    logging.basicConfig(
        level=logging.INFO, format="%(levelname)s %(name)s: %(message)s"
    )
    try:
        return _run(args)
    except config.ConfigError as err:
        print(f"teuvo-concierge: {err}", file=sys.stderr)
        return 2


def _run(args: argparse.Namespace) -> int:
    env = os.environ
    if args.command == "page":
        import uvicorn

        from .page import create_app

        settings = config.page_config(env)
        shared = config.make_private_dir(config.shared_dir(env))
        # Loopback only: the page trusts CF-Connecting-IP, which only the
        # tunnel connector on this host may set. No access log: order URLs
        # carry their token.
        uvicorn.run(
            create_app(settings, shared),
            host="127.0.0.1",
            port=args.port,
            access_log=False,
            proxy_headers=False,
            server_header=False,
        )
        return 0

    data = config.make_private_dir(config.data_dir(env))
    if args.command == "run":
        from .app import run

        shared = config.make_private_dir(config.shared_dir(env))
        run(config.service_config(env), data, shared)
        return 0

    store = Store(data / "concierge.db")
    try:
        if args.command == "backup":
            store.backup(args.path)
        else:
            from .commands import Commands

            fees = config.load_fees(Path(env.get("TEUVO_FEES_FILE") or "fees.toml"))
            commands = Commands(store, fees, lambda: int(time.time()))
            print(commands.run(" ".join(args.line)).text)
    finally:
        store.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
