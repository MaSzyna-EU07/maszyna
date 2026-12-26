"""Sums up a log of the game: its errors and warnings grouped (the same message with other names or numbers once, counted),
then the last lines. Reads a log of 10 000 lines as a few dozen.

  python tools/agent/gamelog.py <log file or game folder> [--grep REGEX] [--since SECONDS] [--tail 15] [--limit 40]

A game folder means its newest log: logs/log (...).txt of a run with multiplelogs, or log.txt. Default: EU07_GAME_DIR.
"""

import argparse
import re
import sys
from pathlib import Path

from agentcommon import setting  # also makes the output UTF-8

STAMP = re.compile(r"^\[\s*([0-9.]+)\s*\](.*)$")  # the message is stripped where it is used
ERROR = re.compile(r"\b(error|failed|failure|fail|exception|crash|cannot|can't|couldn't|unable|not found|missing|invalid)\b", re.IGNORECASE)
WARNING = re.compile(r"\bwarning\b", re.IGNORECASE)
QUOTED = re.compile(r"\"[^\"]*\"|'[^']*'")
NUMBER = re.compile(r"-?\b\d+(\.\d+)?\b")


def newest_log(folder):
    candidates = list((folder / "logs").glob("log*.txt")) + [folder / "log.txt"]
    candidates = [path for path in candidates if path.exists()]
    if not candidates:
        sys.exit(f"no log.txt nor logs/log*.txt in {folder}")
    return max(candidates, key=lambda path: path.stat().st_mtime)


def shape(message):
    """The message with what changes from one occurrence to the next taken out, to group them."""
    return NUMBER.sub("#", QUOTED.sub('"…"', message))


def timed_lines(lines, since):
    """(line, time, message) of the lines of the log from the time on"""
    for line in lines:
        stamp = STAMP.match(line)
        if not stamp:
            continue  # the settings written out at the start, and the like
        time, message = float(stamp.group(1)), stamp.group(2).strip()
        if time < since:
            continue
        yield line, time, message


def grouped(lines, since):
    """The errors and the warnings by their shape: [count, time of the first, its message]"""
    groups = {"ERRORS": {}, "WARNINGS": {}}
    for _, time, message in timed_lines(lines, since):
        if WARNING.search(message):
            kind = "WARNINGS"
        elif ERROR.search(message):
            kind = "ERRORS"
        else:
            continue
        entry = groups[kind].setdefault(shape(message), [0, time, message])
        entry[0] += 1
    return groups


def print_matched(matched, limit):
    for line in matched[-limit:]:
        print("  " + line)
    print(f"{len(matched)} lines match" + (f", the last {limit} shown" if len(matched) > limit else ""))


def print_kind(kind, entries, limit):
    print(f"{kind} ({sum(e[0] for e in entries.values())} lines, {len(entries)} kinds):")
    ordered = sorted(entries.values(), key=lambda e: e[1])
    for count, time, message in ordered[:limit]:
        print(f"  [{time:9.3f}] {message}" + (f"  (x{count})" if count > 1 else ""))
    if len(ordered) > limit:
        print(f"  ... {len(ordered) - limit} more kinds")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("path", nargs="?", default=setting("GAME_DIR"))
    parser.add_argument("--grep", help="only the lines matching this (case ignored), listed as they are")
    parser.add_argument("--since", type=float, default=0.0, help="only from this time of the log on, in seconds")
    parser.add_argument("--tail", type=int, default=15)
    parser.add_argument("--limit", type=int, default=40, help="the most groups listed of each kind")
    args = parser.parse_args()
    if not args.path:
        sys.exit("give the log or the game folder, or set EU07_GAME_DIR")

    path = Path(args.path)
    if path.is_dir():
        path = newest_log(path)
    # Sonar S8707: a false positive, the log the user names, read by a tool they run
    lines = path.read_text(encoding="utf-8", errors="replace").splitlines()  # NOSONAR

    if args.grep:
        grep = re.compile(args.grep, re.IGNORECASE)
        matched = [line for line, _, message in timed_lines(lines, args.since) if grep.search(message)]
        print(f"{path} ({len(lines)} lines)")
        print_matched(matched, args.limit)
        return
    groups = grouped(lines, args.since)
    print(f"{path} ({len(lines)} lines)")
    for kind, entries in groups.items():
        if entries:
            print_kind(kind, entries, args.limit)
    if args.tail > 0:
        print("LAST LINES:")
        for line in lines[-args.tail:]:
            print("  " + line)


if __name__ == "__main__":
    main()
