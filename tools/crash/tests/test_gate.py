"""The crash gate: P0 only by the project's decided threshold, unsupported cards apart, new and worse as P1."""

from __future__ import annotations

import io
import json
import sys
import unittest
from contextlib import redirect_stdout
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import gate  # noqa: E402
from test_aggregate import report  # noqa: E402
from working_folder import working_folder  # noqa: E402


def unsupported(item: dict) -> dict:
    item["gpu"]["unsupported"] = "kepler"
    return item


SUMMARIES = (
    [report(index, f"r{index}", "TTrain::Update", sha="cccc3333") for index in range(5)]
    + [report(10 + index, f"r{index}", "opengl_renderer::Render", sha="cccc3333") for index in range(2)]
    + [unsupported(report(20 + index, f"k{index}", "vk::Driver", sha="cccc3333")) for index in range(6)]
    + [report(30 + index, f"b{index}", "opengl_renderer::Render", sha="bbbb2222") for index in range(3)]
    + [report(40, "b0", "TTrain::Update", sha="bbbb2222")]
    + [report(50 + index, f"b{index + 3}", "gone::Crash", sha="bbbb2222") for index in range(3)]
)
UNDECIDED = {"p0_min_installs": None, "p0_min_share": None}


class GateTest(unittest.TestCase):
    def test_without_a_decided_threshold_nothing_is_p0_and_the_gate_passes(self) -> None:
        result = gate.classify(SUMMARIES, "cccc", "bbbb", UNDECIDED)
        self.assertFalse(result["decided"])
        self.assertTrue(result["passed"])
        self.assertNotIn("P0", {row["priority"] for row in result["rows"]})
        self.assertIn("not decided yet", gate.markdown(result))

    def test_a_decided_threshold_stops_the_candidate(self) -> None:
        result = gate.classify(SUMMARIES, "cccc", "bbbb", {"p0_min_installs": 5, "p0_min_share": None})
        rows = {row["signature"]: row for row in result["rows"]}
        self.assertEqual(rows["TTrain::Update"]["priority"], "P0")
        self.assertFalse(result["passed"])
        # six installations, but every one on a card the policy marks: not the simulator's P0
        self.assertEqual(rows["vk::Driver"]["priority"], "P2")
        self.assertEqual((rows["vk::Driver"]["installs"], rows["vk::Driver"]["installs_unsupported"]), (0, 6))

    def test_a_share_of_the_reporting_installations_can_be_the_threshold(self) -> None:
        result = gate.classify(SUMMARIES, "cccc", "bbbb", {"p0_min_installs": None, "p0_min_share": 0.4})
        self.assertEqual([row["signature"] for row in result["rows"] if row["priority"] == "P0"], ["TTrain::Update"])

    def test_new_and_worse_signatures_are_p1(self) -> None:
        result = gate.classify(SUMMARIES, "cccc", "bbbb", {"p0_min_installs": 100, "p0_min_share": None})
        rows = {row["signature"]: row for row in result["rows"]}
        self.assertEqual((rows["TTrain::Update"]["change"], rows["TTrain::Update"]["priority"]), ("worse", "P1"))
        self.assertEqual(rows["opengl_renderer::Render"]["priority"], "P2")
        self.assertTrue(result["passed"])

    def test_the_command_fails_on_p0(self) -> None:
        with working_folder() as folder:
            root = Path(folder)
            (root / "aggregate.json").write_text(json.dumps({"summaries": SUMMARIES}))
            (root / "triage.json").write_text(json.dumps({"p0_min_installs": 5, "p0_min_share": None}))
            with redirect_stdout(io.StringIO()):
                code = gate.main(["--summaries", str(root / "aggregate.json"), "--candidate", "cccc", "--baseline", "bbbb",
                                  "--triage", str(root / "triage.json"), "--json", str(root / "gate.json")])
            self.assertEqual(code, 1)
            self.assertFalse(json.loads((root / "gate.json").read_text())["passed"])

    def test_the_shipped_rules_leave_the_threshold_to_the_maintainers(self) -> None:
        triage = json.loads(gate.DEFAULT_TRIAGE.read_text())
        self.assertIsNone(triage["p0_min_installs"])
        self.assertIsNone(triage["p0_min_share"])


if __name__ == "__main__":
    unittest.main()
