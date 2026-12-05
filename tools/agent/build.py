"""Builds the game and prints only what matters: the errors, the warnings (counted, each once) and the line of the unit tests.

The whole output goes to a log file, whose path is printed at the end.

  python tools/agent/build.py [--target eu07] [--jobs 8] [--build-dir build] [--config RelWithDebInfo]
  python tools/agent/build.py --from-log build/agent-build.log      # only sums up a log written before

Defaults: EU07_BUILD_DIR (build), EU07_BUILD_CONFIG (RelWithDebInfo), EU07_BUILD_JOBS (the number of processors), EU07_CMAKE.
"""

import argparse
import os
import re
import subprocess
import sys
import time
from pathlib import Path

from agentcommon import REPO, find_cmake, setting, short

ERROR = re.compile(r"(\berror\b|\bfatal error\b|undefined reference|CMake Error|: FAILED|FAILED:)", re.IGNORECASE)
WARNING = re.compile(r"(\bwarning\b|CMake Warning)", re.IGNORECASE)
NOT_A_PROBLEM = re.compile(r"(\b0 error|\b0 warning|-Werror|warnings? (as|being treated)|Wno-|/W[0-4]|errors?\.txt|error\.h\b|_error\.(cpp|h)\b)",
                           re.IGNORECASE)
TESTS = re.compile(r"Unit tests:")
DOCTEST = re.compile(r"(ERROR|FATAL ERROR|TEST CASE):|values:|\bwith\b expansion:")
PROJECT_SUFFIX = re.compile(r"\s*\[[^\]]+\.vcxproj\]\s*$")


def generator_of(build_dir):
    cache = build_dir / "CMakeCache.txt"
    if not cache.exists():
        return None
    for line in cache.read_text(encoding="utf-8", errors="replace").splitlines():
        if line.startswith("CMAKE_GENERATOR:"):
            return line.split("=", 1)[1]
    return ""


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

    def report(self, limit):
        if self.errors:
            print(f"ERRORS ({len(self.errors)}):")
            for line in self.errors[:limit]:
                print("  " + line)
            if len(self.errors) > limit:
                print(f"  ... {len(self.errors) - limit} more in the log")
        if self.warnings:
            print(f"WARNINGS ({len(self.warnings)} different):")
            for line, count in list(self.warnings.items())[:limit]:
                print("  " + line + (f"  (x{count})" if count > 1 else ""))
            if len(self.warnings) > limit:
                print(f"  ... {len(self.warnings) - limit} more in the log")
        if self.test_details and any("FAILED" in t or "didn't run" in t for t in self.tests):
            print("FAILED TESTS:")
            for line in self.test_details[: limit * 3]:
                print("  " + line)
        for line in self.tests:
            print(line)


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

    summary = Summary()
    if args.from_log:
        for line in Path(args.from_log).read_text(encoding="utf-8", errors="replace").splitlines():
            summary.take(line)
        summary.report(args.limit)
        return 1 if summary.errors else 0

    build_dir = Path(args.build_dir)
    if not build_dir.is_absolute():
        build_dir = REPO / build_dir
    generator = generator_of(build_dir)
    if generator is None:
        sys.exit(f"{short(build_dir)} isn't configured (no CMakeCache.txt): configure it with cmake first")

    command = [find_cmake(), "--build", str(build_dir), "--config", args.config]
    for target in args.target or []:
        command += ["--target", target]
    env = dict(os.environ)
    if generator.startswith("Visual Studio"):
        # one project at a time, the files of a project in parallel: as many compilers as jobs, not jobs squared
        env["CL"] = f"/MP{args.jobs}"
        command += ["--", "-m:1", "-nologo", "-v:minimal"]
    else:
        command += ["--parallel", str(args.jobs)]

    log_path = Path(args.log) if args.log else build_dir / "agent-build.log"
    started = time.monotonic()
    with open(log_path, "w", encoding="utf-8", errors="replace") as log:
        process = subprocess.Popen(command, cwd=REPO, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                   encoding="utf-8", errors="replace")
        for line in process.stdout:
            log.write(line)
            summary.take(line)
        result = process.wait()

    summary.report(args.limit)
    minutes, seconds = divmod(int(time.monotonic() - started), 60)
    state = "OK" if result == 0 else f"FAILED (exit {result})"
    print(f"Build {state} in {minutes}m{seconds:02d}s, {args.jobs} jobs, {generator}. Full log: {short(log_path)}")
    return result


if __name__ == "__main__":
    sys.exit(main())
