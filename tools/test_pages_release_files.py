"""Tests for pages-release-files.py.

    python3 -m unittest tools/test_pages_release_files.py

A local HTTP server stands in for GitHub Pages and a stub `gh_api` for the
GitHub API. The site served has the layout build-firmware.yml's "Assemble
Pages site" step writes.
"""

from __future__ import annotations

import contextlib
import datetime as dt
import functools
import http.server
import importlib.util
import io
import json
import shutil
import tarfile
import tempfile
import threading
import unittest
import zipfile
from pathlib import Path
from unittest import mock

_SPEC = importlib.util.spec_from_file_location(
    "pages_release_files", Path(__file__).with_name("pages-release-files.py")
)
pages = importlib.util.module_from_spec(_SPEC)
assert _SPEC.loader is not None
_SPEC.loader.exec_module(pages)

SHA = "a" * 40
REPO = "owner/repo"


def tree_of(root: Path) -> dict[str, bytes]:
    return {
        f.relative_to(root).as_posix(): f.read_bytes()
        for f in root.rglob("*")
        if f.is_file()
    }


class QuietHandler(http.server.SimpleHTTPRequestHandler):
    def log_message(self, *args):
        pass


class PagesReleaseFilesTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.live = Path(tmp.name) / "live"
        self.out = Path(tmp.name) / "_site"
        for project in ("robocar", "other"):
            self.write_project(project)
        shutil.copytree(self.live / "firmware/robocar", self.live / "firmware/unified")
        projects = {
            "projects": [
                {"id": p, "manifestPath": f"firmware/{p}/manifest.json"}
                for p in ("robocar", "other")
            ]
        }
        self.write("projects.json", json.dumps(projects))
        self.write("firmware/projects.json", json.dumps(projects))
        self.write("index.html", "flasher")
        self.write("radio/index.html", "old page")
        self.write("radio/img/deleted.jpg", "old photo")
        self.owned = {
            name: body
            for name, body in tree_of(self.live).items()
            if not name.startswith("radio/")
        }

        handler = functools.partial(QuietHandler, directory=str(self.live))
        server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), handler)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        self.site = f"http://127.0.0.1:{server.server_port}"

        self.now = dt.datetime.now(dt.UTC)
        self.deployments = [self.deployment(1, "100", hours=48)]
        self.artifacts = {"100": [self.artifact(7, hours=48.1)]}
        self.zips = {7: self.artifact_zip()}
        for patch in (
            mock.patch.object(pages, "gh_api", self.gh_api),
            mock.patch.object(pages.time, "sleep"),
        ):
            patch.start()
            self.addCleanup(patch.stop)

    # --- the published site and the API ---------------------------------

    def write(self, rel: str, text: str) -> None:
        (self.live / rel).parent.mkdir(parents=True, exist_ok=True)
        (self.live / rel).write_text(text)

    def write_project(self, project: str, sha: str = SHA) -> None:
        parts = [{"path": f"{project}.bin"}, {"path": "bootloader.bin"}]
        manifest = {"buildSha": sha, "builds": [{"parts": parts}]}
        self.write(f"firmware/{project}/manifest.json", json.dumps(manifest))
        for part in parts:
            self.write(f"firmware/{project}/{part['path']}", f"{project} image")

    def ago(self, hours: float) -> str:
        when = self.now - dt.timedelta(hours=hours)
        return when.strftime("%Y-%m-%dT%H:%M:%SZ")

    def deployment(self, number, run_id, hours, state="success"):
        log_url = f"https://github.com/{REPO}/actions/runs/{run_id}/job/1"
        status = {"state": state, "created_at": self.ago(hours), "log_url": log_url}
        return {"id": number, "statuses": [{**status, "state": "inactive"}, status]}

    def artifact(self, number, hours, expired=False):
        return {"id": number, "created_at": self.ago(hours), "expired": expired}

    def artifact_zip(self) -> bytes:
        """What upload-pages-artifact stores: a zip holding artifact.tar, its
        members named ./<path>."""
        tar_bytes, zip_bytes = io.BytesIO(), io.BytesIO()
        with tarfile.open(fileobj=tar_bytes, mode="w") as tar:
            tar.add(self.live, arcname=".")
        with zipfile.ZipFile(zip_bytes, "w") as archive:
            archive.writestr("artifact.tar", tar_bytes.getvalue())
        return zip_bytes.getvalue()

    def gh_api(self, path: str) -> bytes:
        prefix = f"repos/{REPO}/"
        self.assertTrue(path.startswith(prefix), path)
        parts = path.removeprefix(prefix).split("?")[0].split("/")
        if parts == ["deployments"]:
            return json.dumps([{"id": d["id"]} for d in self.deployments]).encode()
        if parts[0] == "deployments":
            (found,) = [d for d in self.deployments if str(d["id"]) == parts[1]]
            return json.dumps(found["statuses"]).encode()
        if parts[:2] == ["actions", "runs"]:
            return json.dumps({"artifacts": self.artifacts.get(parts[2], [])}).encode()
        return self.zips[int(parts[2])]

    def fetch(self) -> None:
        with contextlib.redirect_stdout(io.StringIO()):
            pages.fetch(REPO, self.site, self.out)

    def assert_refused(self, message: str) -> None:
        with self.assertRaisesRegex(pages.PagesError, message):
            self.fetch()

    # --- the artifact ---------------------------------------------------

    def test_the_artifact_gives_the_release_files_and_no_project_page(self):
        with mock.patch.object(pages, "http_get", side_effect=AssertionError):
            self.fetch()
        self.assertEqual(tree_of(self.out), self.owned)
        self.assertFalse((self.out / "radio").exists())

    def test_a_failed_newer_deployment_is_passed_over(self):
        self.deployments.insert(0, self.deployment(2, "200", 1, state="failure"))
        self.artifacts["200"] = [self.artifact(8, hours=1.1)]
        self.fetch()  # artifact 8 has no zip: reading it would fail
        self.assertEqual(tree_of(self.out), self.owned)

    def test_the_deployment_that_finished_last_wins(self):
        # 2026-12-25: three releases deployed within a minute.
        self.deployments.insert(0, self.deployment(2, "200", hours=49))
        self.assertEqual(pages.last_deployment(REPO)[0], "100")

    def test_an_artifact_from_after_the_deployment_is_not_used(self):
        self.artifacts["100"].insert(0, self.artifact(9, hours=2))
        self.fetch()
        self.assertEqual(tree_of(self.out), self.owned)

    # --- the live site --------------------------------------------------

    def test_an_expired_artifact_falls_back_to_the_live_site(self):
        for artifacts in ([], [self.artifact(7, hours=48.1, expired=True)]):
            with self.subTest(artifacts=artifacts):
                shutil.rmtree(self.out, ignore_errors=True)
                self.artifacts["100"] = artifacts
                self.fetch()
                self.assertEqual(tree_of(self.out), self.owned)

    def test_a_site_without_the_legacy_directory_is_copied(self):
        self.artifacts = {}
        shutil.rmtree(self.live / "firmware/unified")
        self.fetch()
        self.assertFalse((self.out / "firmware/unified").exists())

    def test_the_live_site_is_not_copied_soon_after_a_deploy(self):
        self.deployments = [self.deployment(1, "100", hours=0.5)]
        self.artifacts = {}
        self.assert_refused("Re-run this job in an hour")

    def test_a_part_the_site_does_not_serve_is_refused(self):
        self.artifacts = {}
        (self.live / "firmware/other/bootloader.bin").unlink()
        self.assert_refused("firmware/other/bootloader.bin: HTTP 404")

    def test_two_releases_mixed_are_refused(self):
        self.artifacts = {}
        self.write_project("other", sha="b" * 40)
        self.assert_refused("more than one build")

    def test_a_path_out_of_the_tree_is_refused(self):
        self.artifacts = {}
        manifest = {"buildSha": SHA, "builds": [{"parts": [{"path": "../../../x"}]}]}
        self.write("firmware/other/manifest.json", json.dumps(manifest))
        self.assert_refused("unsafe path")

    # --- both -----------------------------------------------------------

    def test_an_artifact_with_a_part_missing_is_refused(self):
        (self.live / "firmware/robocar/robocar.bin").write_text("")
        self.zips[7] = self.artifact_zip()
        self.assert_refused("firmware/robocar/robocar.bin is missing or empty")

    def test_no_deployment_is_refused(self):
        self.deployments = []
        self.assert_refused("no successful github-pages deployment")

    def test_verify_compares_what_is_served(self):
        self.fetch()
        (self.out / "radio").mkdir()
        (self.out / "radio/index.html").write_text("a new page, cached as the old one")
        with contextlib.redirect_stdout(io.StringIO()) as output:
            pages.verify(self.site, self.out)
        self.assertIn(f"{len(self.owned)} release-owned files", output.getvalue())

        self.write("firmware/robocar/robocar.bin", "short")
        (self.live / "firmware/other/other.bin").unlink()
        with self.assertRaises(pages.PagesError) as caught:
            pages.verify(self.site, self.out)
        self.assertIn("robocar.bin: 5 bytes served", str(caught.exception))
        self.assertIn("other.bin: HTTP 404", str(caught.exception))


if __name__ == "__main__":
    unittest.main()
