"""Run inkscape-silhouette's sendto_silhouette.py with three guards.

    <venv python> tools/labels/sendto.py <sendto_silhouette.py> <driver args...>

cut.sh sends every job, live or dry, through here.

1. Wait for "ready". The driver starts a job when the cutter reports "ready"
   or "moving". On 2026-11-12 a job that started while the cutter said
   "moving" left the AutoBlade at 10 when asked for 1, and 31 stickers were cut
   through the liner (#1135). Here the job waits up to LABEL_READY_WAIT seconds
   (default 30) for "ready", and is refused if it does not come.
2. Exit non-zero on a driver error. The driver reports an aborted job ("No
   media is loaded", "Job aborted", a failed connection) and still exits 0.
3. In a dry run, never open the cutter (#1104). The driver probes USB in a dry
   run too: with a cutter attached it opens it, sends it the status and
   firmware queries, and reads the mark-search reply from it, which never
   comes because the search command was not sent. Here the probe finds
   nothing, which is the driver's own dry run with no cutter attached, so a
   dry run gives the same transcript whether a cutter is plugged in or not.
   With no cutter the driver answers the status, firmware and mark-search
   queries itself (inkscape-silhouette#399) and returns None for other reads.

Each guard replaces a driver method by name. A driver bump that renames one
would leave the guard patching an attribute nothing calls, so a missing method
stops the job before anything is sent (#1129).
"""

from __future__ import annotations

import os
import sys
import time
from collections.abc import Callable
from pathlib import Path

NO_DEVICE = "Crashtest Dummy Device"  # what the driver names a dry run with no cutter
DEFAULT_READY_WAIT_S = 30.0


def require_method(cls, name: str) -> None:
    if not callable(getattr(cls, name, None)):
        sys.exit(
            f"sendto.py: the driver's {cls.__name__} has no {name}(); "
            "re-check tools/labels/sendto.py against this driver revision"
        )


def wait_ready(
    status: Callable[[], object],
    timeout: float,
    poll: float = 1.0,
    sleep: Callable[[float], None] = time.sleep,
    now: Callable[[], float] = time.monotonic,
) -> str:
    """Poll status() until "ready"; raise ValueError if it does not come in time."""
    end = now() + timeout
    while True:
        state = status()
        if state == "ready":
            return state
        if state == "unloaded":
            raise ValueError("No media is loaded: load the sheet and try again.")
        if now() >= end:
            raise ValueError(
                f"The cutter still reports {state!r} after {timeout:g} s, not 'ready'. "
                "Job refused: a job started while the cutter was moving left the "
                "AutoBlade at the wrong depth (#1135). Wait for it to stop, read "
                "the blade window, and try again."
            )
        sleep(poll)


def guard_ready(sendto_cls, wait_s: float) -> None:
    """Make the driver's pre-job media check wait for "ready" before setup."""
    require_method(sendto_cls, "require_media_loaded")
    real = sendto_cls.require_media_loaded

    def require_media_loaded(self, dev):
        state = real(self, dev)
        if state != "ready" and not getattr(dev, "dry_run", False):
            self.report(f"status={state}; waiting up to {wait_s:g} s for ready", "log")
            state = wait_ready(dev.status, wait_s)
        return state

    sendto_cls.require_media_loaded = require_media_loaded


def count_errors(sendto_cls) -> list[str]:
    """Record every message the driver reports at level 'error'."""
    require_method(sendto_cls, "report")
    errors: list[str] = []
    real = sendto_cls.report

    def report(self, message, level):
        if level == "error":
            errors.append(str(message))
        return real(self, message, level)

    sendto_cls.report = report
    return errors


def no_usb_in_dry_run(cameo_cls) -> None:
    """Keep SilhouetteCameo off USB."""
    require_method(cameo_cls, "_find_usb_device")

    def find_no_usb_device(self):
        print(
            f"No USB probe in a dry run (tools/labels/sendto.py); {NO_DEVICE}",
            file=self.log,
        )
        self.hardware = {"name": NO_DEVICE}
        return None

    cameo_cls._find_usb_device = find_no_usb_device


def main() -> int:
    driver = Path(sys.argv[1]).resolve()
    args = sys.argv[2:]
    sys.path.insert(0, str(driver.parent))
    from silhouette import Graphtec  # the driver's own, beside sendto_silhouette.py

    if "--dry_run=True" in args:
        no_usb_in_dry_run(Graphtec.SilhouetteCameo)

    sys.argv = [str(driver), *args]
    namespace: dict = {"__name__": "sendto_silhouette", "__file__": str(driver)}
    exec(compile(driver.read_text(), str(driver), "exec"), namespace)
    sendto_cls = namespace.get("SendtoSilhouette")
    if sendto_cls is None:
        sys.exit("sendto.py: the driver defines no SendtoSilhouette")
    errors = count_errors(sendto_cls)
    guard_ready(
        sendto_cls, float(os.environ.get("LABEL_READY_WAIT", DEFAULT_READY_WAIT_S))
    )

    # The driver's own __main__, less its unconditional sys.exit(0).
    job = sendto_cls()
    try:
        start = time.time()
        job.run()
        job.report(f" done. {time.time() - start:.0f} s", "log")
    finally:
        stop = getattr(job, "stop_macos_sleep_inhibitor", None)
        if callable(stop):
            stop()
    if errors:
        print(
            f"sendto.py: the driver reported {len(errors)} error(s); exit 1",
            file=sys.stderr,
        )
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
