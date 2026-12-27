"""The summary of a log (build.py --from-log): python3 -m unittest discover -s tools/agent"""

import contextlib
import io
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import build

FAILED_CHECK = "D:/eu07/tests/unit/test_brakes.cpp(12): ERROR: CHECK( pressure == 5 ) is NOT correct!"
CRASH = "D:/eu07/tests/unit/test_brakes.cpp(10): FATAL ERROR: test case CRASHED: SIGSEGV - Segmentation violation signal"


class FromLog(unittest.TestCase):
    """The lines of the tests as tests/unit/run_tests.cmake writes them."""

    def summary_of(self, *lines):
        output = io.StringIO()
        with tempfile.TemporaryDirectory() as folder:
            log = Path(folder) / "build.log"
            log.write_text("\n".join(lines), encoding="utf-8")
            with contextlib.redirect_stdout(output):
                code = build.sum_up_log(SimpleNamespace(from_log=log, limit=40))
        return code, output.getvalue()

    def test_a_build_with_its_tests_passed(self):
        code, output = self.summary_of("eu07.vcxproj -> eu07.exe", "Unit tests: 2210/2210 passed (90210 checks, 8 processes at once)")
        self.assertEqual(code, 0)
        self.assertNotIn("FAILED", output)

    def test_an_error_of_the_build(self):
        self.assertEqual(self.summary_of("a.cpp(1): error C2065: 'b': undeclared identifier")[0], 1)

    def test_a_failed_check_is_shown(self):
        code, output = self.summary_of(FAILED_CHECK, "Unit tests: 1 of 2210 FAILED, see above.")
        self.assertEqual(code, 1)
        self.assertIn("CHECK( pressure == 5 )", output)

    def test_a_crashed_test_is_shown(self):
        code, output = self.summary_of(CRASH, "Unit tests: didn't finish (8, ranges: 3), see above.")
        self.assertEqual(code, 1)
        self.assertIn("test case CRASHED", output)


if __name__ == "__main__":
    unittest.main()
