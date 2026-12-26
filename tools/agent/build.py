"""Builds the game and prints only what matters: the errors, the warnings (counted, each once) and the line of the unit tests.

The whole output goes to a log file, whose path is printed at the end.

  python tools/agent/build.py [--target eu07] [--jobs 8] [--build-dir build] [--config RelWithDebInfo]
  python tools/agent/build.py --from-log build/agent-build.log      # only sums up a log written before

Defaults: EU07_BUILD_DIR (build; relative to the checkout, so each worktree builds its own sources), EU07_BUILD_CONFIG (RelWithDebInfo), EU07_BUILD_JOBS (the number of processors), EU07_CMAKE.
"""

import argparse
import os
import re
import subprocess
import sys
import time
from collections import deque
from pathlib import Path

from agentcommon import REPO, find_cmake, setting, short

ERROR = re.compile(r"(\berror\b|\bfatal error\b|undefined reference|CMake Error|: FAILED|FAILED:)", re.IGNORECASE)
WARNING = re.compile(r"(\bwarning\b|CMake Warning)", re.IGNORECASE)
# the MSBuild summary ("0 Error(s)") and the names of files, not problems
NOT_A_PROBLEM = re.compile(r"(\b0 error|\b0 warning|errors?\.txt|error\.h\b|_error\.(cpp|h)\b)", re.IGNORECASE)
TESTS = re.compile(r"Unit tests:")
# the report of a failed doctest check: "file.cpp(12): ERROR: CHECK( ... ) is NOT correct!", then its values
DOCTEST = re.compile(r"\.(cpp|h)(\(\d+\)|:\d+):\s*(ERROR|FATAL ERROR):|^TEST CASE:")
PROJECT_SUFFIX = re.compile(r"\[[^\]]+\.vcxproj\]$")  # on a stripped line; the space before it goes with the strip after


def read_cache(build_dir):
    """The values of CMakeCache.txt, None when the folder isn't configured."""
    cache = build_dir / "CMakeCache.txt"
    if not cache.exists():
        return None
    values = {}
    for line in cache.read_text(encoding="utf-8", errors="replace").splitlines():
        key, sep, value = line.partition("=")
        if sep and not line.startswith(("#", "//")):
            values[key.split(":", 1)[0]] = value
    return values


def clean(line):
    """A line of the output without the project MSBuild adds and with the paths of the repository made relative."""
    line = PROJECT_SUFFIX.sub("", line.rstrip())
    return short(line.strip(), REPO).replace(str(REPO).replace("\\", "/") + "/", "")


class Summary:
    def __init__(self):
        self.errors = []
        self.warnings = {}
        self.tests = []
        self.test_details = []
        self.after_doctest = 0

    def take(self, raw):
        line = clean(raw)
        if not line:
            return
        if TESTS.search(line):
            self.tests.append(line)
            return
        if DOCTEST.search(line) or self.after_doctest > 0:
            self.test_details.append(line)
            self.after_doctest = 2 if DOCTEST.search(line) else self.after_doctest - 1
            return
        if NOT_A_PROBLEM.search(line):
            return
        if ERROR.search(line):
            if line not in self.errors:
                self.errors.append(line)
        elif WARNING.search(line):
            self.warnings[line] = self.warnings.get(line, 0) + 1

    def tests_failed(self):
        # as tests/unit/run_tests.cmake says it; "didn't finish" when a test crashed
        return any("FAILED" in t or "didn't run" in t or "didn't finish" in t for t in self.tests)

    def report(self, limit, failed=False, log_lines=()):
        tests_failed = self.tests_failed()
        if failed and not self.errors and not tests_failed:
            print("FAILED, and no error line recognised; the end of the log:")
            for line in list(log_lines)[-30:]:
                print("  " + clean(line))
        self._report_errors(limit)
        self._report_warnings(limit)
        if self.test_details and tests_failed:
            print("FAILED TESTS:")
            for line in self.test_details[: limit * 3]:
                print("  " + line)
        for line in self.tests:
            print(line)

    def _report_errors(self, limit):
        if not self.errors:
            return
        print(f"ERRORS ({len(self.errors)}):")
        for line in self.errors[:limit]:
            print("  " + line)
        if len(self.errors) > limit:
            print(f"  ... {len(self.errors) - limit} more in the log")

    def _report_warnings(self, limit):
        if not self.warnings:
            return
        print(f"WARNINGS ({len(self.warnings)} different):")
        for line, count in list(self.warnings.items())[:limit]:
            print("  " + line + (f"  (x{count})" if count > 1 else ""))
        if len(self.warnings) > limit:
            print(f"  ... {len(self.warnings) - limit} more in the log")


def sum_up_log(args):
    """The summary of a log written before; the exit code."""
    summary = Summary()
    # Sonar S8707: a false positive, the log the user names, read by a tool they run
    lines = Path(args.from_log).read_text(encoding="utf-8", errors="replace").splitlines()  # NOSONAR
    for line in lines:
        summary.take(line)
    summary.report(args.limit)
    return 1 if summary.errors or summary.tests_failed() else 0


def configured_build(given):
    """The build folder given, checked to build this checkout, and the generator it is configured with."""
    build_dir = Path(given)
    if not build_dir.is_absolute():
        build_dir = REPO / build_dir
    cache = read_cache(build_dir)
    if cache is None:
        sys.exit(f"{short(build_dir)} isn't configured (no CMakeCache.txt): configure it with cmake first")
    # an absolute EU07_BUILD_DIR would build the sources of another checkout from a worktree, and report them as these
    sources = Path(cache.get("CMAKE_HOME_DIRECTORY", "")).resolve()
    if sources != REPO:
        sys.exit(f"{build_dir} builds {sources}, not this checkout ({REPO}): give a build folder of this checkout "
                 "(EU07_BUILD_DIR relative, such as build)")
    return build_dir, cache.get("CMAKE_GENERATOR", "")


def build_command(args, build_dir, generator):
    """The command of the build and its environment."""
    command = [find_cmake(), "--build", str(build_dir), "--config", args.config]
    for target in args.target or []:
        command += ["--target", target]
    env = dict(os.environ)
    if generator.startswith("Visual Studio"):
        # one project at a time, the files of a project in parallel (the projects have /MP without a number, which
        # CL_MPCount fills): as many compilers as jobs, not jobs squared. English messages, plain ASCII in the pipe
        env["VSLANG"] = "1033"
        command += ["--", "-m:1", f"-p:CL_MPCount={args.jobs}", "-nologo", "-v:minimal"]
    else:
        command += ["--parallel", str(args.jobs)]
    return command, env


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--build-dir", default=setting("BUILD_DIR", "build"))
    parser.add_argument("--config", default=setting("BUILD_CONFIG", "RelWithDebInfo"))
    parser.add_argument("--jobs", type=int, default=int(setting("BUILD_JOBS", str(os.cpu_count() or 4))))
    parser.add_argument("--target", action="append", help="a target to build (more than one allowed); all when none")
    parser.add_argument("--log", help="where the whole output goes; <build dir>/agent-build.log when not given")
    parser.add_argument("--from-log", help="no build: only the summary of a log written before")
    parser.add_argument("--limit", type=int, default=40, help="the most errors and warnings listed")
    args = parser.parse_args()

    if args.from_log:
        return sum_up_log(args)

    build_dir, generator = configured_build(args.build_dir)
    command, env = build_command(args, build_dir, generator)

    summary = Summary()
    log_path = Path(args.log) if args.log else build_dir / "agent-build.log"
    started = time.monotonic()
    tail = deque(maxlen=30)
    # Sonar S8707 and S8705: false positives, the user's own log path, and cmake started as an argument list, with no shell
    with open(log_path, "w", encoding="utf-8", errors="replace") as log:  # NOSONAR
        process = subprocess.Popen(command, cwd=REPO, env=env, stdout=subprocess.PIPE,  # NOSONAR
                                   stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace")
        for line in process.stdout:
            log.write(line)
            tail.append(line)
            summary.take(line)
        result = process.wait()

    summary.report(args.limit, failed=result != 0, log_lines=tail)
    minutes, seconds = divmod(int(time.monotonic() - started), 60)
    state = "OK" if result == 0 else f"FAILED (exit {result})"
    print(f"Build {state} in {minutes}m{seconds:02d}s, {args.jobs} jobs, {generator}. Full log: {short(log_path)}")
    return result


if __name__ == "__main__":
    sys.exit(main())
