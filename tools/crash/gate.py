#!/usr/bin/env python3
"""The crash gate before a release candidate goes out: the signatures of the candidate's crash reports, sorted into
P0, P1 and P2 by the rules of tools/crash/triage.json, against the build before it.

    gate.py --summaries aggregate.json --candidate <commit> --baseline <commit> [--triage triage.json] [--markdown gate.md]

The input is aggregate.py's --json (its "summaries"). The exit code is 1 when the candidate has a P0 and the rules
for P0 are decided; with the threshold of P0 still undecided (null in triage.json) the gate shows what it sees and
passes, and says so: a number picked here would be a guess, not the project's decision.

P0  crashes of the candidate that hit at least p0_min_installs installations (or p0_min_share of the candidate's
    reporting installations), on cards the GPU policy doesn't mark as unsupported
P1  signatures new in the candidate, or worse than in the baseline (twice the share of installations), below P0
P2  the rest: the same as before, better, or seen only on unsupported cards
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from aggregate import compare, group, matches  # noqa: E402
from crashlib import inside  # noqa: E402

DEFAULT_TRIAGE = Path(__file__).resolve().parent / "triage.json"


def supported(report: dict) -> bool:
    return not (report.get("gpu") or {}).get("unsupported") and "gpu_unsupported" not in (report.get("tags") or [])


def install_of(report: dict) -> str:
    return str(report.get("install_id") or report.get("crash_id"))


def at_p0(counted: int, share: float, min_installs: int | None, min_share: float | None) -> bool:
    """Whether a signature reaches the decided threshold of P0, by installations or by their share."""
    if counted == 0:
        return False
    return (min_installs is not None and counted >= min_installs) or (min_share is not None and share >= min_share)


def priority_of(p0: bool, counted: int, change: str) -> str:
    if p0:
        return "P0"
    if counted and change in ("new", "worse"):
        return "P1"
    return "P2"


def classify(summaries: list[dict], candidate: str, baseline: str | None, triage: dict) -> dict:
    ours = [report for report in summaries if matches(report, candidate)]
    reporting = {install_of(report) for report in ours}
    changes = {}
    if baseline:
        changes = {row["signature"]: row["change"] for row in compare(summaries, baseline, candidate)["signatures"]}
    min_installs, min_share = triage.get("p0_min_installs"), triage.get("p0_min_share")
    decided = min_installs is not None or min_share is not None
    rows = []
    for item in group(ours):
        counted = {install_of(report) for report in item.reports if supported(report)}
        share = len(counted) / len(reporting) if reporting else 0.0
        change = changes.get(item.signature, "new" if baseline else "unknown")
        priority = priority_of(decided and at_p0(len(counted), share, min_installs, min_share), len(counted), change)
        info = item.describe()
        rows.append({"priority": priority, "signature": item.signature, "installs": len(counted),
                     "installs_unsupported": len(item.installs) - len(counted), "share": round(share, 4), "change": change,
                     "reports": info["reports"], "gpu_vendor": info["gpu_vendor"], "driver": info["driver"],
                     "renderer": info["renderer"], "phase": info["phase"], "examples": info["examples"]})
    rows.sort(key=lambda row: (row["priority"], -row["installs"], row["signature"]))
    passed = not any(row["priority"] == "P0" for row in rows)
    return {"candidate": candidate, "baseline": baseline, "reporting_installs": len(reporting), "reports": len(ours),
            "decided": decided, "p0_min_installs": min_installs, "p0_min_share": min_share,
            "passed": passed, "rows": rows}


def markdown(result: dict) -> str:
    lines = [f"# Crash gate: {result['candidate']}" + (f" against {result['baseline']}" if result["baseline"] else ""), ""]
    lines.append(f"{result['reports']} reports from {result['reporting_installs']} installations of the candidate.")
    if not result["decided"]:
        lines += ["", "**The threshold of P0 is not decided yet** (`p0_min_installs` / `p0_min_share` in "
                  "`tools/crash/triage.json`): the gate shows the signatures and passes."]
    elif result["passed"]:
        lines += ["", "**Passed**: no P0."]
    else:
        lines += ["", f"**Stopped**: {sum(row['priority'] == 'P0' for row in result['rows'])} P0."]
    lines += ["", "| Priority | Installs | Unsupported GPU | Change | Signature | Driver | Renderer | Phase | Examples |",
              "|---|---|---|---|---|---|---|---|---|"]
    for row in result["rows"]:
        signature = row["signature"].replace("|", "\\|")
        drivers = ", ".join(f"{name} ({count})" for name, count in list(row["driver"].items())[:3])
        renderers = ", ".join(row["renderer"])
        phases = ", ".join(row["phase"])
        lines.append(f"| {row['priority']} | {row['installs']} | {row['installs_unsupported']} | {row['change']} | `{signature}` | "
                     f"{drivers} | {renderers} | {phases} | {', '.join(str(example) for example in row['examples'])} |")
    return "\n".join(lines) + "\n"


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--summaries", type=Path, required=True, help="aggregate.py --json")
    parser.add_argument("--candidate", required=True, help="the commit of the release candidate (a prefix will do)")
    parser.add_argument("--baseline", help="the commit of the release before")
    parser.add_argument("--triage", type=Path, help="the rules, tools/crash/triage.json when not given")
    parser.add_argument("--markdown", type=Path)
    parser.add_argument("--json", type=Path)
    args = parser.parse_args(argv)

    # every path given is read and written inside the working folder
    data = json.loads(inside(args.summaries).read_text(encoding="utf-8"))
    summaries = data["summaries"] if isinstance(data, dict) else data
    triage_path = inside(args.triage) if args.triage else DEFAULT_TRIAGE
    triage = json.loads(triage_path.read_text(encoding="utf-8"))
    result = classify(summaries, args.candidate, args.baseline, triage)
    text = markdown(result)
    if args.markdown:
        inside(args.markdown).write_text(text, encoding="utf-8")
    print(text)
    if args.json:
        inside(args.json).write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
