#!/usr/bin/env python3
"""What a crash report says, in one go: the build, the machine, where the run was, and the stack of the crash in our
own functions with their files and lines.

    analyze.py crashdumps/crash_2026-12-03_05-12-00_MSZ-7K3FQ-9QX2M
    analyze.py report.zip --symbols-url https://symbols.example/symbols
    EU07_CRASH_SERVER=https://crash.example EU07_CRASH_TOKEN=... analyze.py --id MSZ-7K3FQ-9QX2M
    analyze.py <report> --json              (for the aggregation and other tools)

The report and the local symbol stores are read inside the working folder only. The stack is walked by
minidump-stackwalk (cargo install --locked minidump-stackwalk, found on the PATH or in ~/crash-tools/bin) with the
symbols of the build:
a symbol store (tools/crash/symstore.py; EU07_SYMBOLS_URL or --symbols-url), a local folder of one (--symbols), and
Microsoft's for the system libraries. Without minidump-stackwalk, or without a dump, what crash.json says is shown
still, and the command cdb takes for a closer look.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import urllib.parse
import urllib.request
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from crashlib import (  # noqa: E402
    MICROSOFT_SYMBOLS,
    OUR_MODULES,
    Report,
    Walk,
    checked_report_id,
    checked_url,
    open_report,
    scratch_folder,
    server_from_environment,
    signature_of,
    signature_without_dump,
    stackwalk,
)

SHOWN_FRAMES = 24
SHOWN_LOG_LINES = 15


def fetch_report(server: str, report_id: str, token: str | None) -> Path:
    """Downloads the report the server keeps under its id, as the .zip the starter sent. The server is checked
    (checked_url: https), the id is a crash id or a short id, nothing else."""
    report_id = checked_report_id(report_id)
    request = urllib.request.Request(f"{checked_url(server)}/v1/reports/{urllib.parse.quote(report_id)}")
    if token:
        request.add_header("Authorization", f"Bearer {token}")
    target = scratch_folder() / f"{report_id}.zip"
    with urllib.request.urlopen(request, timeout=60) as response:
        target.write_bytes(response.read())
    return target


def line(label: str, value) -> str:
    return f"  {label:<18} {value if value not in (None, '') else '-'}"


def build_lines(get) -> list[str]:
    return [
        "build",
        line("version", get("build", "version")),
        line("commit", f"{get('build', 'git_sha', default='')} ({get('build', 'branch', default='')})"),
        line("channel", f"{get('build', 'channel', default='')}  run {get('build', 'ci_run', default='')}  dirty {get('build', 'dirty', default='')}"),
        line("image / pdb", f"{get('build', 'exe', default='')} {get('build', 'code_id', default='')}  {get('build', 'pdb', default='')} {get('build', 'debug_id', default='')}"),
    ]


def machine_lines(get) -> list[str]:
    out = [
        "machine",
        line("system", f"{get('os', 'version', default='')}{' (wine)' if get('os', 'wine') else ''}"),
        line("cpu", f"{get('cpu', 'brand', default='')}  avx2 {get('cpu', 'avx2', default='')}"),
        line("gpu", f"{get('gpu', 'name', default='')}  [{get('gpu', 'vendor', default='')} {get('gpu', 'arch', default='')}]"),
        line("driver", f"{get('gpu', 'driver', default='')}  ({get('gpu', 'driver_raw', default='')})"),
        line("api", f"{get('gpu', 'api', default='')} {get('gpu', 'api_version', default='')}"),
    ]
    if get("gpu", "fallback_reason"):
        out.append(line("fallback", get("gpu", "fallback_reason")))
    if get("gpu", "unsupported"):
        out.append(line("unsupported", f"GPU policy rule {get('gpu', 'unsupported')}"))
    out.append(line("memory", f"{get('memory', 'process_private_mb', default='?')} MB used, {get('memory', 'system_free_mb', default='?')} of {get('memory', 'system_total_mb', default='?')} MB free"))
    return out


def run_lines(get) -> list[str]:
    out = [
        "run",
        line("phase", f"{get('session', 'phase', default='')}  ({get('session', 'mode', default='')})"),
        line("time", f"{get('session', 'uptime_s', default='?')} s from the start, {get('session', 'since_first_frame_s', default='-')} s from the first frame"),
        line("scenery", get("session", "scenery")),
        line("vehicle", get("session", "vehicle")),
    ]
    for key, whose in (("activity", "the crashed thread"), ("activity_main", "the main thread")):
        slots = get("session", key, default={}) or {}
        out.extend(line(f"{slot} ({whose})", text) for slot, text in slots.items() if text and slot != "thread")
    out.append(line("launcher", get("session", "launcher")))
    return out


def failure_lines(get) -> list[str]:
    out = []
    if get("error"):
        out.extend(["error", line(get("error", "kind", default=""), get("error", "message"))])
    if not get("exception"):
        return out
    out.extend([
        "exception",
        line("code", f"{get('exception', 'code', default='')} {get('exception', 'name', default='')}"),
        line("at", f"{get('exception', 'module', default='?')}+{get('exception', 'offset', default='?')}"),
    ])
    if get("exception", "access"):
        out.append(line("access", f"{get('exception', 'access')} of {get('exception', 'access_address', default='')}"))
    if get("exception", "cpp"):
        out.append(line("c++", get("exception", "cpp").strip().replace("\n", "; ")))
    return out


def stack_lines(walk: Walk) -> list[str]:
    signature = signature_of(walk.frames)
    out = [f"signature  {signature.text}", f"crashed in {'our code' if signature.in_our_code else signature.crash_module}"]
    if signature.external_modules:
        out.append(f"modules above our frames: {', '.join(signature.external_modules)}")
    out.extend(["", f"stack of the crashed thread ({walk.crash_type} at {walk.crash_address}), * = ours"])
    out.extend(("* " if frame.ours else "  ") + frame.describe() for frame in walk.frames[:SHOWN_FRAMES])
    if len(walk.frames) > SHOWN_FRAMES:
        out.append(f"  ... {len(walk.frames) - SHOWN_FRAMES} more")
    ours_missing = [name for name in walk.missing_symbols if OUR_MODULES.match(Path(name.replace(chr(92), "/")).name)]
    if ours_missing:
        out.append(f"no symbols for our modules: {', '.join(ours_missing)} - is the build in the symbol store?")
    return out


def walk_lines(report: Report, walk: Walk | None, problem: str | None) -> list[str]:
    if walk is not None and walk.frames:
        return stack_lines(walk)
    if report.dump is None:
        return [f"signature  {signature_without_dump(report).text}", "no dump in the report"]
    return [f"the stack wasn't walked: {problem}"]


def closing_lines(report: Report) -> list[str]:
    out = []
    lines = report.get("log_tail", "lines", default=[]) or []
    if lines:
        out.extend(["", f"the last {min(len(lines), SHOWN_LOG_LINES)} lines of the log"])
        out.extend(f"  {text}" for text in lines[-SHOWN_LOG_LINES:])
    if report.dump is not None:
        store = os.environ.get("EU07_SYMBOLS_URL", "<symbol store>/symbols")
        out.extend(["", "a closer look in cdb (Debugging Tools for Windows):",
                    f'  cdb -z "{report.dump}" -y "srv*C:\\symcache*{store};srv*C:\\symcache*{MICROSOFT_SYMBOLS}" -c ".ecxr; kn 40; q"'])
    return out


def describe(report: Report, walk: Walk | None, problem: str | None) -> list[str]:
    get = report.get
    out = [f"crash {report.short_id or '(no id)'}  {get('kind', default='')}  {get('created_utc', default='')}", ""]
    out.extend(build_lines(get) + machine_lines(get) + run_lines(get) + failure_lines(get))
    out.append("")
    out.extend(walk_lines(report, walk, problem))
    out.extend(closing_lines(report))
    return out


def summary(report: Report, walk: Walk | None, problem: str | None) -> dict:
    """What --json prints: crash.json's facts the aggregation groups by, and the signature."""
    get = report.get
    if walk is not None and walk.frames:
        signature = signature_of(walk.frames)
    else:
        signature = signature_without_dump(report)
    return {
        "crash_id": get("crash_id"),
        "short_id": report.short_id,
        "kind": get("kind"),
        "created_utc": get("created_utc"),
        "install_id": get("install_id"),
        "build": {key: get("build", key) for key in ("version", "git_sha", "branch", "channel", "ci_run", "dirty", "exe", "debug_id")},
        "os": {"version": get("os", "version"), "build": get("os", "build"), "wine": get("os", "wine")},
        "gpu": {key: get("gpu", key) for key in ("vendor", "arch", "name", "driver", "api", "api_version", "unsupported")},
        "phase": get("session", "phase"),
        "uptime_s": get("session", "uptime_s"),
        "since_first_frame_s": get("session", "since_first_frame_s"),
        "tags": get("tags", default=[]) or [],
        "signature": signature.text,
        "crash_module": signature.crash_module,
        "in_our_code": signature.in_our_code,
        "our_frames": signature.our_frames,
        "external_modules": signature.external_modules,
        "walk_problem": problem,
    }


def parse_arguments(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("report", nargs="?", type=Path, help="a report folder, its crash.json, or a .zip of a report")
    parser.add_argument("--id", help="a report the server keeps, by its id (MSZ-... or the UUID); the server is EU07_CRASH_SERVER, its token EU07_CRASH_TOKEN")
    parser.add_argument("--symbols", action="append", default=[], help="a local symbol store, may be given more than once")
    parser.add_argument("--symbols-url", action="append", default=[], help="a symbol store over http, may be given more than once")
    parser.add_argument("--no-microsoft", action="store_true", help="without Microsoft's symbol server")
    parser.add_argument("--dump", choices=["full", "upload"], help="the dump to walk: crash.dmp, or crash.upload.dmp people send")
    parser.add_argument("--json", action="store_true", help="the summary as JSON")
    parser.add_argument("--expect-frame", action="append", default=[], help="fails unless a frame of ours names this function (the CI's test)")
    return parser.parse_args(argv)


def source_of(args: argparse.Namespace) -> Path | None:
    """The report to read: downloaded by its id, or the one given; None, with the reason printed, without either."""
    if args.id:
        server = server_from_environment()
        if server is None:
            print("--id needs the server in EU07_CRASH_SERVER (and its token in EU07_CRASH_TOKEN)", file=sys.stderr)
            return None
        return fetch_report(server[0], args.id, server[1])
    if args.report is None:
        print("give a report, or --id with the server in EU07_CRASH_SERVER", file=sys.stderr)
    return args.report


def walk_of(report: Report, args: argparse.Namespace) -> tuple[Walk | None, str | None]:
    """The stacks of the report's dump, or why they weren't walked."""
    if report.dump is None:
        return None, None
    urls = list(args.symbols_url)
    if os.environ.get("EU07_SYMBOLS_URL"):
        urls.append(os.environ["EU07_SYMBOLS_URL"])
    if not args.no_microsoft:
        urls.append(MICROSOFT_SYMBOLS)
    try:
        return stackwalk(report.dump, [str(path) for path in args.symbols], urls), None
    except (FileNotFoundError, RuntimeError, ValueError) as error:
        return None, str(error)


def missing_frames(walk: Walk | None, expected: list[str]) -> list[str]:
    functions = [frame.function for frame in (walk.frames if walk else []) if frame.ours]
    return [name for name in expected if not any(name in function for function in functions)]


def main(argv: list[str]) -> int:
    args = parse_arguments(argv)
    source = source_of(args)
    if source is None:
        return 2
    report = open_report(source, args.dump)
    if args.dump and report.dump is None:
        print(f"{source}: no {args.dump} dump in the report", file=sys.stderr)
        return 1
    walk, problem = walk_of(report, args)
    if args.json:
        print(json.dumps(summary(report, walk, problem), indent=2, ensure_ascii=False))
    else:
        print("\n".join(describe(report, walk, problem)))
    missing = missing_frames(walk, args.expect_frame)
    if missing:
        print(f"expected in the stack of ours and not found: {', '.join(missing)}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
