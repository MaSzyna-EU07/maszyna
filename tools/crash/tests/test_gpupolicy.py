"""gpupolicy.py: the checks, the matching (the same cases as tests/unit/test_gpupolicy.cpp), signing with openssl."""

from __future__ import annotations

import io
import json
import re
import shutil
import sys
import unittest
from contextlib import redirect_stdout
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import gpupolicy  # noqa: E402
from working_folder import working_folder  # noqa: E402

POLICY = {
    "schema": "eu07.gpupolicy/1",
    "version": 4,
    "rules": [
        {"id": "maxwell-vulkan-old-driver", "match": {"vendor": "nvidia", "arch": ["maxwell"], "driver_below": "580.00", "renderer": "vulkan"},
         "action": "use_opengl"},
        {"id": "kepler", "match": {"vendor": "nvidia", "arch": ["kepler"]}, "action": "unsupported"},
        {"id": "one-card", "match": {"device_ids": ["0x1c82", "0x2200-0x22ff"], "os": "wine"}, "action": "warn"},
    ],
}


def strongest(vendor: int, device: int, driver: str, renderer: str, system: str) -> str:
    card = {"vendor_id": vendor, "device_id": device, "driver": driver, "renderer": renderer, "os": system}
    hits = [rule for rule in POLICY["rules"] if gpupolicy.matches(rule, card)]
    return max(hits, key=lambda rule: gpupolicy.ACTIONS[rule["action"]])["action"] if hits else "none"


class GpuPolicyTest(unittest.TestCase):
    def test_the_same_cases_as_the_simulator(self) -> None:
        self.assertEqual(strongest(0x10DE, 0x13C2, "576.02", "vulkan", "windows"), "use_opengl")
        self.assertEqual(strongest(0x10DE, 0x13C2, "581.57", "vulkan", "windows"), "none")
        self.assertEqual(strongest(0x10DE, 0x13C2, "576.02", "opengl", "windows"), "none")
        self.assertEqual(strongest(0x10DE, 0x13C2, "", "vulkan", "windows"), "none")
        self.assertEqual(strongest(0x10DE, 0x1004, "474.89", "opengl", "windows"), "unsupported")
        self.assertEqual(strongest(0x10DE, 0x1C82, "", "opengl", "wine"), "warn")
        self.assertEqual(strongest(0x1002, 0x2205, "", "vulkan", "wine"), "warn")
        self.assertEqual(strongest(0x10DE, 0x1C82, "", "opengl", "windows"), "none")

    def test_versions_compare_as_the_simulator_compares_them(self) -> None:
        cases = [("581.57", "580.00", 1), ("579.9", "580", -1), ("580", "580.00", 0), ("25.10.1", "25.9.2", 1),
                 ("", "1", -1), ("1.beta", "1.alpha", 1)]
        for left, right, order in cases:
            self.assertEqual(gpupolicy.compare_versions(left, right), order, (left, right))

    def test_what_the_simulator_would_refuse_is_refused_here(self) -> None:
        self.assertEqual(gpupolicy.check(POLICY), [])
        bad = json.loads(json.dumps(POLICY))
        bad["rules"][0]["action"] = "reboot"
        bad["rules"][1]["match"]["vram_below"] = 1
        bad["rules"][2]["match"]["device_ids"] = ["0x20-0x10"]
        bad["rules"].append({"id": "kepler", "match": {}, "action": "warn"})
        text = "\n".join(gpupolicy.check(bad))
        for expected in ("reboot", "vram_below", "0x20-0x10", "kepler twice"):
            self.assertIn(expected, text)
        self.assertTrue(gpupolicy.check({"schema": "eu07.gpupolicy/1", "version": 0, "rules": []}))

    def test_match_says_marked_and_moved_each_by_its_own_rule(self) -> None:
        policy = json.loads(json.dumps(POLICY))
        policy["rules"].append({"id": "kepler-vulkan", "match": {"vendor": "nvidia", "arch": ["kepler"], "renderer": "vulkan"},
                                "action": "use_opengl"})
        with working_folder():
            Path("policy.json").write_text(json.dumps(policy), encoding="utf-8")
            outputs = []
            for device, renderer in (("0x1004", "vulkan"), ("0x13C2", "vulkan"), ("0x1004", "opengl"), ("0x2805", "opengl")):
                output = io.StringIO()
                with redirect_stdout(output):
                    gpupolicy.main(["match", "policy.json", "--vendor-id", "0x10DE", "--device-id", device, "--driver", "576.02",
                                    "--renderer", renderer])
                outputs.append(output.getvalue().splitlines()[-1])
        self.assertEqual(outputs, ["=> unsupported (kepler), use_opengl (kepler-vulkan)", "=> use_opengl (maxwell-vulkan-old-driver)",
                                   "=> unsupported (kepler)", "=> none"])

    def test_a_text_field_of_another_type_is_refused_as_the_simulator_refuses_it(self) -> None:
        bad = json.loads(json.dumps(POLICY))
        bad["issued_utc"] = 20261204
        bad["rules"][0]["note"] = ["no"]
        bad["rules"][1]["link"] = 3
        text = "\n".join(gpupolicy.check(bad))
        for expected in ("issued_utc: text", "note: text", "link: text"):
            self.assertIn(expected, text)

    def test_the_tables_are_the_simulators(self) -> None:
        source = (ROOT.parent.parent / "utilities" / "crashdump_format.cpp").read_text(encoding="utf-8")
        ranges = [(int(low, 16), int(high, 16), name) for low, high, name in
                  re.findall(r'DeviceRange\{(0x[0-9A-Fa-f]+), (0x[0-9A-Fa-f]+), "(\w+)"\}', source)]
        self.assertEqual(ranges, gpupolicy.NVIDIA)

    def test_the_example_is_a_valid_policy(self) -> None:
        self.assertEqual(gpupolicy.check(json.loads((ROOT / "gpupolicy.example.json").read_text())), [])

    @unittest.skipUnless(shutil.which("openssl"), "no openssl")
    def test_a_signed_policy_verifies_and_a_changed_one_does_not(self) -> None:
        with working_folder() as folder:
            root = Path(folder)
            policy = root / "gpupolicy.json"
            policy.write_text(json.dumps(POLICY))
            with redirect_stdout(io.StringIO()):
                gpupolicy.main(["keygen", str(root / "key.pem")])
                gpupolicy.main(["sign", str(policy), "--key", str(root / "key.pem")])
                output = io.StringIO()
                with redirect_stdout(output):
                    gpupolicy.main(["verify", str(policy), "--public", str(root / "key.pub.pem")])
            self.assertIn("Verified OK", output.getvalue())
            policy.write_text(json.dumps(POLICY).replace("580.00", "590.00"))
            with redirect_stdout(io.StringIO()), self.assertRaises(SystemExit):
                gpupolicy.main(["verify", str(policy), "--public", str(root / "key.pub.pem")])


if __name__ == "__main__":
    unittest.main()
