#!/usr/bin/env python3
"""Many crash reports at once: grouped by the signature of the crash, ranked by how many installations it hits, with
what the crashes have in common (builds, graphics cards and drivers, renderer, phase, Wine), and how one build
compares with another.

    aggregate.py reports/                                   every report folder and .zip under it
    aggregate.py --server --days 14                         what the server received in the last two weeks
                                                            (EU07_CRASH_SERVER, its token in EU07_CRASH_TOKEN)
    aggregate.py reports/ --compare f4d31e78 9a0b1c2d       the build after against the build before
    aggregate.py reports/ --markdown triage.md --json triage.json

Every path is read and written inside the working folder. Each report is walked once (analyze.py's summary, cached by its crash id in --cache), so a second run over the same
reports takes seconds. An installation is counted once per signature however often it crashed: a hundred crashes of
one player weigh as one, which is what the ranking is for.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
import urllib.parse
import urllib.request
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from analyze import summary  # noqa: E402
from crashlib import MICROSOFT_SYMBOLS, UUID, checked_url, inside, open_report, server_from_environment, stackwalk  # noqa: E402

SHOWN_EXAMPLES = 5
SHOWN_VALUES = 4


@dataclass
class Group:
    """The reports of one signature."""

    signature: str
    reports: list[dict] = field(default_factory=list)

    @property
    def installs(self) -> set[str]:
        # a report without an installation id (sent by hand, an older starter) counts as an installation of its own
        return {str(report.get("install_id") or report.get("crash_id")) for report in self.reports}

    def spread(self, *path: str) -> Counter:
        """How the installations of the group spread over one field: each installation once per value."""
        seen: set[tuple[str, str]] = set()
        counts: Counter = Counter()
        for report in self.reports:
            value = report
            for key in path:
                value = value.get(key) if isinstance(value, dict) else None
            install = str(report.get("install_id") or report.get("crash_id"))
            text = "unknown" if value in (None, "") else str(value)
            if (install, text) not in seen:
                seen.add((install, text))
                counts[text] += 1
        return counts

    def first_seen(self) -> str:
        return min((str(report.get("created_utc") or "") for report in self.reports), default="")

    def last_seen(self) -> str:
        return max((str(report.get("created_utc") or "") for report in self.reports), default="")

    def describe(self) -> dict:
        first = self.reports[0]
        return {
            "signature": self.signature,
            "reports": len(self.reports),
            "installs": len(self.installs),
            "in_our_code": bool(first.get("in_our_code")),
            "crash_module": first.get("crash_module") or "",
            "our_frames": first.get("our_frames") or [],
            "first_seen": self.first_seen(),
            "last_seen": self.last_seen(),
            "builds": dict(self.spread("build", "git_sha").most_common()),
            "gpu_vendor": dict(self.spread("gpu", "vendor").most_common()),
            "gpu_arch": dict(self.spread("gpu", "arch").most_common()),
            "driver": dict(self.spread("gpu", "driver").most_common()),
            "renderer": dict(self.spread("gpu", "api").most_common()),
            "phase": dict(self.spread("phase").most_common()),
            "wine": dict(self.spread("os", "wine").most_common()),
            "kind": dict(self.spread("kind").most_common()),
            "examples": [report.get("short_id") or report.get("crash_id") for report in self.reports[:SHOWN_EXAMPLES]],
        }


def group(summaries: list[dict]) -> list[Group]:
    """The groups, the ones hitting most installations first, then most reports, then the signature."""
    groups: dict[str, Group] = {}
    for report in sorted(summaries, key=lambda item: str(item.get("created_utc") or "")):
        signature = report.get("signature") or "(no signature)"
        groups.setdefault(signature, Group(signature)).reports.append(report)
    return sorted(groups.values(), key=lambda item: (-len(item.installs), -len(item.reports), item.signature))


def build_of(report: dict) -> str:
    return str((report.get("build") or {}).get("git_sha") or "")


def matches(report: dict, build: str) -> bool:
    sha = build_of(report)
    return bool(sha) and bool(build) and sha.lower().startswith(build.lower())


def compare(summaries: list[dict], before: str, after: str) -> dict:
    """
    The signatures of two builds side by side, as shares of the installations that sent anything from each build:
    a build used by more players sends more of everything, so counts alone would mislead.
    """
    sides = {name: [report for report in summaries if matches(report, build)] for name, build in (("before", before), ("after", after))}
    totals = {name: len({str(r.get("install_id") or r.get("crash_id")) for r in reports}) for name, reports in sides.items()}
    rows = []
    for signature in sorted({report.get("signature") for reports in sides.values() for report in reports}):
        counts = {
            name: len({str(r.get("install_id") or r.get("crash_id")) for r in reports if r.get("signature") == signature})
            for name, reports in sides.items()
        }
        shares = {name: (counts[name] / totals[name]) if totals[name] else 0.0 for name in sides}
        if counts["before"] == 0:
            change = "new"
        elif counts["after"] == 0:
            change = "gone"
        elif shares["after"] >= 2 * shares["before"]:
            change = "worse"
        elif shares["after"] * 2 <= shares["before"]:
            change = "better"
        else:
            change = "same"
        rows.append({"signature": signature, "installs_before": counts["before"], "installs_after": counts["after"],
                     "share_before": round(shares["before"], 4), "share_after": round(shares["after"], 4), "change": change})
    order = {"new": 0, "worse": 1, "same": 2, "better": 3, "gone": 4}
    rows.sort(key=lambda row: (order[row["change"]], -row["installs_after"], row["signature"]))
    return {"before": before, "after": after, "installs_before": totals["before"], "installs_after": totals["after"], "signatures": rows}


def top(counts: dict, limit: int = SHOWN_VALUES) -> str:
    items = list(counts.items())
    text = ", ".join(f"{value} ({count})" for value, count in items[:limit])
    return text + (f", +{len(items) - limit}" if len(items) > limit else "")


def markdown(groups: list[Group], comparison: dict | None, title: str) -> str:
    """For an issue, a Discord post or the release gate's summary."""
    total_installs = len({install for item in groups for install in item.installs})
    lines = [f"# {title}", "",
             f"{sum(len(item.reports) for item in groups)} reports from {total_installs} installations, {len(groups)} signatures.", ""]
    lines += ["| # | Installs | Reports | Signature | GPU | Driver | Renderer | Phase | Builds | Examples |",
              "|---|---|---|---|---|---|---|---|---|---|"]
    for index, item in enumerate(groups, 1):
        info = item.describe()
        signature = info["signature"].replace("|", "\\|")
        lines.append(f"| {index} | {info['installs']} | {info['reports']} | `{signature}` | {top(info['gpu_vendor'])} | "
                     f"{top(info['driver'])} | {top(info['renderer'])} | {top(info['phase'])} | {top(info['builds'])} | "
                     f"{', '.join(str(example) for example in info['examples'])} |")
    if comparison:
        lines += ["", f"## {comparison['after']} against {comparison['before']}", "",
                  f"Installations that sent reports: {comparison['installs_before']} before, {comparison['installs_after']} after.", "",
                  "| Change | Signature | Installs before | Installs after | Share before | Share after |", "|---|---|---|---|---|---|"]
        for row in comparison["signatures"]:
            signature = row["signature"].replace("|", "\\|")
            lines.append(f"| {row['change']} | `{signature}` | {row['installs_before']} | {row['installs_after']} | "
                         f"{row['share_before']:.1%} | {row['share_after']:.1%} |")
    return "\n".join(lines) + "\n"


# collecting the reports


def local_sources(paths: list[Path]) -> list[Path]:
    sources: list[Path] = []
    for path in paths:
        if path.is_file():
            sources.append(path)
            continue
        sources += sorted(path.rglob("*.zip"))
        sources += sorted({json_file.parent for name in ("crash.json", "report.json") for json_file in path.rglob(name)})
    return sources


def server_sources(server: str, token: str, days: int, cache: Path) -> list[Path]:
    """The packages the server received in the last days, downloaded once into the cache. The server is checked
    (https), and a crash id the server lists is used only when it is a UUID."""
    since = int(time.time()) - days * 86400
    base = checked_url(server)
    headers = {"Authorization": f"Bearer {token}"}
    query = urllib.parse.urlencode({"since": since})
    with urllib.request.urlopen(urllib.request.Request(f"{base}/v1/reports?{query}", headers=headers), timeout=60) as response:
        notes = json.load(response)["reports"]
    folder = cache / "packages"
    folder.mkdir(parents=True, exist_ok=True)
    sources = []
    for note in notes:
        crash_id = str(note.get("crash_id", ""))
        if not UUID.match(crash_id):
            print(f"the server listed {crash_id!r}, which is no crash id: skipped", file=sys.stderr)
            continue
        target = folder / f"{crash_id}.zip"
        if not target.is_file():
            request = urllib.request.Request(f"{base}/v1/reports/{urllib.parse.quote(crash_id)}", headers=headers)
            with urllib.request.urlopen(request, timeout=120) as response:
                target.write_bytes(response.read())
        sources.append(target)
    return sources


def summarize(source: Path, cache: Path, symbol_paths: list[str], symbol_urls: list[str]) -> dict | None:
    report = open_report(source)
    # kept under its crash id only when that is one; any other report is walked each time
    crash_id = str(report.get("crash_id") or "")
    cached = cache / "summaries" / f"{crash_id}.json" if UUID.match(crash_id) else None
    if cached is not None and cached.is_file():
        return json.loads(cached.read_text(encoding="utf-8"))
    walk, problem = None, None
    if report.dump is not None:
        try:
            walk = stackwalk(report.dump, symbol_paths, symbol_urls)
        except (FileNotFoundError, RuntimeError, ValueError) as error:
            problem = str(error)
    result = summary(report, walk, problem)
    if problem and report.dump is not None:
        # not walked: grouped by where the exception was, which holds within a build at least
        result["signature"] = "unwalked: {} at {}+{}".format(report.get("exception", "code", default="?"),
                                                             report.get("exception", "module", default="?"),
                                                             report.get("exception", "offset", default="?"))
    # only a walked report is kept: one that failed is tried again with the symbols that may be there next time
    if cached is not None and not problem:
        cached.parent.mkdir(parents=True, exist_ok=True)
        cached.write_text(json.dumps(result), encoding="utf-8")
    return result


def parse_arguments(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("reports", nargs="*", type=Path, help="report folders, .zip packages, or folders of them")
    parser.add_argument("--server", action="store_true", help="also what the report server received (EU07_CRASH_SERVER, its token EU07_CRASH_TOKEN)")
    parser.add_argument("--days", type=int, default=14, help="from the server: the reports of the last days")
    parser.add_argument("--cache", type=Path, default=Path(".crash-cache"), help="downloaded packages and walked summaries")
    parser.add_argument("--summaries", type=Path, help="a JSON list of summaries instead of reports (another run's --json)")
    parser.add_argument("--compare", nargs=2, metavar=("BEFORE", "AFTER"), help="two builds by their commit (a prefix will do)")
    parser.add_argument("--symbols", action="append", default=[])
    parser.add_argument("--symbols-url", action="append", default=[])
    parser.add_argument("--no-microsoft", action="store_true")
    parser.add_argument("--json", type=Path, help="write the groups, the comparison and the summaries as JSON")
    parser.add_argument("--markdown", type=Path, help="write the table as Markdown (printed when not given)")
    parser.add_argument("--title", default="Crash reports")
    return parser.parse_args(argv)


def collect(args: argparse.Namespace) -> list[dict]:
    if args.summaries:
        data = json.loads(inside(args.summaries).read_text(encoding="utf-8"))
        return data["summaries"] if isinstance(data, dict) else data
    sources = local_sources([inside(path) for path in args.reports])
    if args.server:
        server = server_from_environment()
        if server is None or not server[1]:
            raise SystemExit("--server needs EU07_CRASH_SERVER and EU07_CRASH_TOKEN")
        sources += server_sources(server[0], server[1], args.days, inside(args.cache))
    urls = list(args.symbols_url) + ([os.environ["EU07_SYMBOLS_URL"]] if os.environ.get("EU07_SYMBOLS_URL") else [])
    if not args.no_microsoft:
        urls.append(MICROSOFT_SYMBOLS)
    summaries, seen = [], set()
    for source in sources:
        try:
            result = summarize(source, inside(args.cache), [str(path) for path in args.symbols], urls)
        except (OSError, ValueError) as error:
            print(f"{source}: {error}", file=sys.stderr)
            continue
        key = str(result.get("crash_id") or source)
        if key not in seen:
            seen.add(key)
            summaries.append(result)
    return summaries


def main(argv: list[str]) -> int:
    args = parse_arguments(argv)
    if not args.reports and not args.server and not args.summaries:
        print("give report folders or packages, --server, or --summaries", file=sys.stderr)
        return 2
    summaries = collect(args)
    groups = group(summaries)
    comparison = compare(summaries, *args.compare) if args.compare else None
    text = markdown(groups, comparison, args.title)
    if args.markdown:
        inside(args.markdown).write_text(text, encoding="utf-8")
    else:
        print(text)
    if args.json:
        inside(args.json).write_text(json.dumps({"groups": [item.describe() for item in groups], "comparison": comparison,
                                         "summaries": summaries}, indent=2, ensure_ascii=False), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
