#!/usr/bin/env python3
"""Fetch the release-owned half of the live GitHub Pages site, or check it.

A Pages deploy replaces the whole site. build-firmware.yml owns the flasher
page, projects.json and firmware/ (which robots poll for OTA); deploy-docs.yml
only changes the project pages under docs/site/. So a docs deploy starts from
the release-owned files exactly as they are published now, and this script
gets them:

1. The `github-pages` artifact of the last successful deployment: the bytes
   that were deployed. Kept for 90 days.
2. Once that artifact has expired, the live site itself, file by file from
   projects.json and the manifests. Only when the deployment is over an hour
   old: Pages' edge cache can serve files from before a recent deploy (a
   2597 s old entry was seen, release-publish-verification.md section 4), and
   a mix of two releases must not be published.

Release-owned means the top-level files and firmware/. Every other top-level
directory is a project page, which the caller takes from main, so a page
deleted there disappears from the site too.

Either way the tree is refused unless every manifest names the same build
commit and every file a manifest lists is there.

Run:  python3 tools/pages-release-files.py fetch <site-url> <out-dir>
      python3 tools/pages-release-files.py verify <site-url> <dir>
`fetch` needs gh, GH_TOKEN and GITHUB_REPOSITORY. `verify` compares the size
of each release-owned file in <dir> with what <site-url> serves.
"""

from __future__ import annotations

import datetime as dt
import io
import json
import os
import re
import subprocess
import sys
import tarfile
import time
import urllib.error
import urllib.request
import zipfile
from pathlib import Path, PurePosixPath

ARTIFACT = "github-pages"
MIRROR_MIN_AGE = dt.timedelta(hours=1)
# The copy of firmware/robocar that build-firmware.yml publishes for robots on
# robocar-unified <= 0.2.23. projects.json does not list it (#1137).
LEGACY_OTA_DIR = "firmware/unified"
RUN_URL = re.compile(r"/actions/runs/(\d+)")


class PagesError(Exception):
    """The release-owned files cannot be had whole, so nothing may deploy."""


def gh_api(path: str) -> bytes:
    return subprocess.run(
        ["gh", "api", path], check=True, stdout=subprocess.PIPE
    ).stdout


def http_get(url: str, attempts: int = 5) -> bytes | None:
    """The body, or None on a 404. Any other failure is retried, then raised."""
    for attempt in range(1, attempts + 1):
        try:
            with urllib.request.urlopen(url, timeout=30) as response:
                return response.read()
        except urllib.error.HTTPError as err:
            if err.code == 404:
                return None
            error: Exception = err
        except OSError as err:
            error = err
        if attempt < attempts:
            time.sleep(attempt)
    raise PagesError(f"{url}: {error}")


def parse_time(text: str) -> dt.datetime:
    return dt.datetime.fromisoformat(text.replace("Z", "+00:00"))


def last_deployment(repo: str) -> tuple[str, dt.datetime]:
    """Run id and time of the newest successful Pages deployment. A failed one
    after it changed nothing on the site, so it is passed over."""
    deployments = json.loads(
        gh_api(f"repos/{repo}/deployments?environment=github-pages&per_page=30")
    )
    found = []
    for deployment in deployments:
        statuses = json.loads(
            gh_api(f"repos/{repo}/deployments/{deployment['id']}/statuses")
        )
        for status in statuses:
            run = RUN_URL.search(status.get("log_url") or "")
            if status["state"] == "success" and run:
                found.append((parse_time(status["created_at"]), run.group(1)))
        # Listed newest first by creation; two that overlapped can finish the
        # other way round, so look a few further before settling.
        if len(found) >= 5:
            break
    if not found:
        raise PagesError("no successful github-pages deployment found")
    when, run_id = max(found)
    return run_id, when


def deployed_artifact(repo: str, run_id: str, deployed: dt.datetime) -> int | None:
    """The artifact that deployment published; None once it has expired. A
    re-run can add a later one that never deployed, hence the time."""
    listing = json.loads(
        gh_api(
            f"repos/{repo}/actions/runs/{run_id}/artifacts?name={ARTIFACT}&per_page=100"
        )
    )
    candidates = [
        (parse_time(a["created_at"]), a["id"], a["expired"])
        for a in listing["artifacts"]
        if parse_time(a["created_at"]) <= deployed
    ]
    if not candidates:
        return None
    _, artifact_id, expired = max(candidates)
    return None if expired else artifact_id


def release_owned(name: str, is_dir: bool = False) -> bool:
    parts = PurePosixPath(name).parts
    if not parts:
        return False
    return parts[0] == "firmware" or (len(parts) == 1 and not is_dir)


def extract_artifact(data: bytes, out: Path) -> None:
    """Unpack upload-pages-artifact's artifact.tar, release-owned files only."""
    with zipfile.ZipFile(io.BytesIO(data)) as archive:
        tar_bytes = archive.read("artifact.tar")
    with tarfile.open(fileobj=io.BytesIO(tar_bytes)) as tar:
        members = [m for m in tar.getmembers() if release_owned(m.name, m.isdir())]
        tar.extractall(out, members=members, filter="data")


def manifest_parts(manifest: dict) -> list[str]:
    return [part["path"] for build in manifest["builds"] for part in build["parts"]]


def mirror(site: str, out: Path) -> None:
    """Copy the release-owned files from the live site."""

    def save(rel: str, required: bool = True) -> bytes | None:
        if PurePosixPath(rel).is_absolute() or ".." in PurePosixPath(rel).parts:
            raise PagesError(f"unsafe path in the published manifests: {rel}")
        body = http_get(f"{site}/{rel}")
        if body is None:
            if required:
                raise PagesError(f"{site}/{rel}: HTTP 404")
            return None
        target = out / rel
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(body)
        return body

    # docs/flasher/ holds index.html alone (tools/test_workflows.py).
    save("index.html")
    save("firmware/projects.json")
    projects = json.loads(save("projects.json") or b"")["projects"]
    manifests = [project["manifestPath"] for project in projects]
    for rel in [*manifests, f"{LEGACY_OTA_DIR}/manifest.json"]:
        body = save(rel, required=rel in manifests)
        if body is None:
            print(f"{rel} is not published, skipping it")
            continue
        for part in manifest_parts(json.loads(body)):
            save(str(PurePosixPath(rel).parent / part))


def check_tree(out: Path) -> None:
    """Refuse a tree with a file missing or with two builds mixed."""
    problems = []
    for rel in ("index.html", "projects.json", "firmware/projects.json"):
        if not (out / rel).is_file():
            problems.append(f"{rel} is missing")
    if not problems:
        projects = json.loads((out / "projects.json").read_text())["projects"]
        if not projects:
            problems.append("projects.json lists no project")
        for project in projects:
            if not (out / project["manifestPath"]).is_file():
                problems.append(f"{project['manifestPath']} is missing")
    builds: dict[str, list[str]] = {}
    for path in sorted((out / "firmware").glob("*/manifest.json")):
        manifest = json.loads(path.read_text())
        builds.setdefault(manifest.get("buildSha") or "none", []).append(
            path.parent.name
        )
        for part in manifest_parts(manifest):
            file = path.parent / part
            if not file.is_file() or file.stat().st_size == 0:
                problems.append(f"{file.relative_to(out)} is missing or empty")
    if len(builds) > 1:
        problems.append(f"manifests from more than one build: {builds}")
    if problems:
        raise PagesError(
            "the published release files are not whole:\n  " + "\n  ".join(problems)
        )
    print(f"{sum(map(len, builds.values()))} manifests, build {next(iter(builds))}")


def fetch(repo: str, site: str, out: Path) -> None:
    if out.exists() and any(out.iterdir()):
        raise PagesError(f"{out} is not empty")
    out.mkdir(parents=True, exist_ok=True)
    run_id, deployed = last_deployment(repo)
    artifact_id = deployed_artifact(repo, run_id, deployed)
    if artifact_id is not None:
        print(
            f"Taking the site deployed {deployed} from run {run_id}, artifact {artifact_id}"
        )
        extract_artifact(
            gh_api(f"repos/{repo}/actions/artifacts/{artifact_id}/zip"), out
        )
    else:
        age = dt.datetime.now(dt.UTC) - deployed
        if age < MIRROR_MIN_AGE:
            raise PagesError(
                f"run {run_id} deployed {age} ago and has no artifact; the live site may "
                "still be cached from before it. Re-run this job in an hour."
            )
        print(f"Run {run_id}'s artifact has expired, copying the live site {site}")
        mirror(site, out)
    check_tree(out)


def verify(site: str, tree: Path) -> None:
    """Every release-owned file is served at its size. A size check only: it
    does not see changed bytes of the same length."""
    problems = []
    files = [f for f in sorted(tree.rglob("*")) if f.is_file()]
    files = [f for f in files if release_owned(f.relative_to(tree).as_posix())]
    for file in files:
        rel = file.relative_to(tree).as_posix()
        body = http_get(f"{site}/{rel}")
        size = file.stat().st_size
        if body is None:
            problems.append(f"{rel}: HTTP 404")
        elif len(body) != size:
            problems.append(f"{rel}: {len(body)} bytes served, {size} deployed")
    if problems or not files:
        raise PagesError(
            "after the deploy:\n  " + "\n  ".join(problems or ["no files to check"])
        )
    print(f"{len(files)} release-owned files served")


def main(argv: list[str]) -> int:
    if len(argv) != 4 or argv[1] not in ("fetch", "verify"):
        print(__doc__, file=sys.stderr)
        return 2
    site, directory = argv[2].rstrip("/"), Path(argv[3])
    try:
        if argv[1] == "fetch":
            fetch(os.environ["GITHUB_REPOSITORY"], site, directory)
        else:
            verify(site, directory)
    except PagesError as err:
        print(f"::error::{str(err).replace(chr(10), '%0A')}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
