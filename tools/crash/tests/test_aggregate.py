"""Grouping, counting installations once, and comparing builds (aggregate.py), on summaries made by hand."""

from __future__ import annotations

import contextlib
import io
import json
import sys
import unittest
import zipfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import aggregate  # noqa: E402
from working_folder import working_folder  # noqa: E402


def report(crash: int, install: str | None, signature: str, sha: str = "aaaa1111", vendor: str = "nvidia",
           driver: str = "581.57", api: str = "vulkan", phase: str = "running", day: int = 1) -> dict:
    return {
        "crash_id": f"00000000-0000-4000-8000-{crash:012d}",
        "short_id": f"MSZ-{crash:05d}-AAAAA",
        "install_id": install,
        "kind": "crash",
        "created_utc": f"2026-12-{day:02d}T10:00:00Z",
        "build": {"git_sha": sha},
        "os": {"wine": None},
        "gpu": {"vendor": vendor, "driver": driver, "api": api},
        "phase": phase,
        "signature": signature,
        "in_our_code": True,
        "crash_module": "eu07.exe",
        "our_frames": signature.split(" | "),
    }


class AggregateTest(unittest.TestCase):
    def test_an_installation_counts_once_however_often_it_crashed(self) -> None:
        summaries = [report(index, "one", "TTrain::Update") for index in range(10)]
        summaries += [report(10, "two", "opengl_renderer::Render"), report(11, "three", "opengl_renderer::Render")]
        groups = aggregate.group(summaries)
        self.assertEqual([item.signature for item in groups], ["opengl_renderer::Render", "TTrain::Update"])
        self.assertEqual((len(groups[0].installs), len(groups[0].reports)), (2, 2))
        self.assertEqual((len(groups[1].installs), len(groups[1].reports)), (1, 10))

    def test_a_report_without_an_installation_counts_as_one_of_its_own(self) -> None:
        groups = aggregate.group([report(1, None, "x"), report(2, None, "x"), report(3, "a", "x")])
        self.assertEqual(len(groups[0].installs), 3)

    def test_what_the_crashes_of_a_signature_have_in_common(self) -> None:
        summaries = [
            report(1, "a", "vk", vendor="nvidia", driver="581.57", day=3),
            report(2, "a", "vk", vendor="nvidia", driver="581.57", day=1),
            report(3, "b", "vk", vendor="nvidia", driver="596.97", day=2),
            report(4, "c", "vk", vendor="amd", driver="25.10.1", api="opengl", phase="scenery_loading", day=5),
        ]
        info = aggregate.group(summaries)[0].describe()
        self.assertEqual(info["gpu_vendor"], {"nvidia": 2, "amd": 1})
        self.assertEqual(info["driver"], {"581.57": 1, "596.97": 1, "25.10.1": 1})
        self.assertEqual(info["renderer"], {"vulkan": 2, "opengl": 1})
        self.assertEqual((info["first_seen"], info["last_seen"]), ("2026-12-01T10:00:00Z", "2026-12-05T10:00:00Z"))
        self.assertEqual(info["examples"][0], "MSZ-00002-AAAAA", "the oldest first")

    def test_builds_are_compared_by_shares_of_their_installations(self) -> None:
        before = [report(index, f"b{index}", "old::Crash", sha="aaaa1111") for index in range(4)]
        before += [report(10 + index, f"b{index}", "common::Crash", sha="aaaa1111") for index in range(1)]
        after = [report(20 + index, f"a{index}", "new::Crash", sha="bbbb2222") for index in range(3)]
        after += [report(30 + index, f"a{index}", "common::Crash", sha="bbbb2222") for index in range(3)]
        result = aggregate.compare(before + after, "aaaa", "bbbb2222")
        changes = {row["signature"]: row["change"] for row in result["signatures"]}
        self.assertEqual(changes, {"new::Crash": "new", "common::Crash": "worse", "old::Crash": "gone"})
        self.assertEqual((result["installs_before"], result["installs_after"]), (4, 3))
        self.assertEqual(result["signatures"][0]["signature"], "new::Crash", "the new ones first")

    def test_the_markdown_table_escapes_the_signature(self) -> None:
        text = aggregate.markdown(aggregate.group([report(1, "a", "A::f | B::g")]), None, "Week 49")
        self.assertIn("# Week 49", text)
        self.assertIn("`A::f \\| B::g`", text)
        self.assertIn("1 reports from 1 installations, 1 signatures.", text)

    def test_the_command_reads_summaries_and_writes_both_outputs(self) -> None:
        with working_folder() as folder:
            root = Path(folder)
            (root / "in.json").write_text(json.dumps([report(1, "a", "x", sha="aaaa"), report(2, "b", "y", sha="bbbb")]))
            code = aggregate.main(["--summaries", str(root / "in.json"), "--compare", "aaaa", "bbbb",
                                   "--markdown", str(root / "out.md"), "--json", str(root / "out.json")])
            self.assertEqual(code, 0)
            data = json.loads((root / "out.json").read_text())
            self.assertEqual(len(data["groups"]), 2)
            self.assertEqual({row["change"] for row in data["comparison"]["signatures"]}, {"new", "gone"})
            self.assertIn("bbbb against aaaa", (root / "out.md").read_text())


class CollectTest(unittest.TestCase):
    """Reports read from files, without a dump, so without the walker."""

    def collect(self) -> list[dict]:
        with contextlib.redirect_stderr(io.StringIO()):
            return aggregate.collect(aggregate.parse_arguments(["reports", "--cache", "cache", "--no-microsoft"]))

    def test_a_damaged_package_is_left_out(self) -> None:
        with working_folder() as folder:
            (folder / "reports").mkdir()
            (folder / "reports/a.zip").write_bytes(b"not a zip")
            with zipfile.ZipFile(folder / "reports/b.zip", "w", zipfile.ZIP_DEFLATED) as package:
                package.writestr("crash.json", json.dumps({"crash_id": "x", "text": "y" * 5000}))
            damaged = bytearray((folder / "reports/b.zip").read_bytes())
            damaged[45:55] = b"\xff" * 10
            (folder / "reports/b.zip").write_bytes(damaged)
            (folder / "reports/bb").mkdir()
            (folder / "reports/bb/crash.json").write_text("[]")
            with zipfile.ZipFile(folder / "reports/c.zip", "w") as package:
                package.writestr("crash.json", json.dumps({"crash_id": report(1, None, "x")["crash_id"]}))
            self.assertEqual([item.get("crash_id") for item in self.collect()], [report(1, None, "x")["crash_id"]])

    def test_a_summary_is_kept_only_under_a_crash_id(self) -> None:
        good = report(1, None, "x")["crash_id"]
        with working_folder() as folder:
            for number, crash_id in enumerate([good, "x", good + "\n", 7, ["a"]]):
                (folder / f"reports/{number}").mkdir(parents=True)
                (folder / f"reports/{number}/crash.json").write_text(json.dumps({"crash_id": crash_id}))
            self.assertEqual(len(self.collect()), 5)
            self.assertEqual([path.name for path in (folder / "cache").rglob("*.json")], [f"{good}.json"])


if __name__ == "__main__":
    unittest.main()
