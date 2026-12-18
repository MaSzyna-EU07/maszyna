"""Sums up the gpu time of the passes of a frame from the `perf` lines of editor self-test logs, one column per log, so that
two builds or two settings can be compared on the same views.

  python tools/agent/gpuperf.py <log> [<log> ...] [--views]

Run the views with selftest.py first, once per build or setting, on the same scenery:

  python tools/agent/selftest.py --script tools/agent/gpuviews.txt --scenery <file> --out <folder> [--ini <settings>]

gpuviews.txt turns the camera of the scenery's start to five directions and logs `perf <view>` six times in each. For each
view the median of its samples is taken (a texture made or a bank streamed in one sample doesn't move it), and the table
gives the mean of the views; --views adds the frame and the gpu total of each view. Both renderers write their passes into
the perf line: Vulkan its "gpu frame parts" (a pass which didn't run in the last frames, such as the noise of the clouds, is
left out), OpenGL the gpu column of "cpu / gpu by part" (a part there holds the time the gpu waited for the cpu too). Don't
compare runs whose window was hidden (EU07_EDITOR_SELFTEST_HIDDEN): the gpu isn't kept busy then and the times swing 2x.
Another program using the gpu (a game, a video) makes every time longer.
"""

import argparse
import re
import statistics
from pathlib import Path

import agentcommon  # noqa: F401 - makes the output UTF-8

PERF = re.compile(r"SELFTEST perf (\S+): (\d+) frames, ([\d.]+) ms per frame.*?\| (.*)")
VULKAN = re.compile(r"^\s+(.+?)\s+([\d.]+) ms$")
OPENGL = re.compile(r"^\s?(\S.*?)\s+([\d.-]+)\s+([\d.-]+)$")


def passes(text):
    """The gpu times of the passes in the text the renderer gives (its lines joined by ';')."""
    values = {}
    mode = None
    for line in text.split(";"):
        if line.startswith("gpu frame parts:"):
            mode = "vulkan"
            continue
        if line.startswith("Render: cpu / gpu by part:"):
            mode = "opengl"
            continue
        if mode == "vulkan":
            match = VULKAN.match(line)
            if match is None:
                # a pass which ran once or now and then ("... ms when it ran, N frames ago") is left out
                if "when it ran" in line:
                    continue
                mode = None
                continue
            values[match.group(1)] = float(match.group(2))
        elif mode == "opengl":
            if line.startswith("part"):
                continue
            match = OPENGL.match(line)
            if match is None:
                mode = None
                continue
            values[match.group(1)] = float(match.group(3))
        elif line.startswith("gpu frame (query)"):
            values["gpu frame (query)"] = float(line.split()[-1])
    return values


def views(path):
    """{view: {pass: median ms}} of the perf lines of a log; the lines of the views named settle or ending in _warm left out."""
    samples = {}
    with open(path, encoding="utf-8", errors="replace") as log:
        for line in log:
            match = PERF.search(line)
            if match is None or match.group(1) == "settle" or match.group(1).endswith("_warm"):
                continue
            values = passes(match.group(4))
            values["frame"] = float(match.group(3))
            samples.setdefault(match.group(1), []).append(values)
    result = {}
    for view, entries in samples.items():
        keys = dict.fromkeys(key for entry in entries for key in entry)
        result[view] = {key: statistics.median([entry[key] for entry in entries if key in entry]) for key in keys}
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("logs", nargs="+", type=Path)
    parser.add_argument("--views", action="store_true", help="the frame and the gpu total of each view too")
    arguments = parser.parse_args()
    tables = [views(path) for path in arguments.logs]
    order = []
    for table in tables:
        for view in table.values():
            order += [key for key in view if key not in order]
    names = [path.stem[-14:] for path in arguments.logs]
    print(f"{'ms, mean of the views':34}" + "".join(f"{name:>15}" for name in names))
    for key in order:
        row = []
        for table in tables:
            values = [view[key] for view in table.values() if key in view]
            row.append(sum(values) / len(values) if values else None)
        if all(value is None or abs(value) < 0.0005 for value in row):
            continue
        print(f"  {key[:32]:32}" + "".join(f"{value:15.3f}" if value is not None else f"{'-':>15}" for value in row))
    if arguments.views:
        for view in dict.fromkeys(view for table in tables for view in table):
            cells = []
            for table in tables:
                entry = table.get(view, {})
                total = entry.get("total", entry.get("gpu frame (query)"))
                cells.append(f"{entry.get('frame', float('nan')):7.2f}/{total if total is not None else float('nan'):6.2f}")
            print(f"  {view:32}" + "".join(f"{cell:>15}" for cell in cells) + "   (frame / gpu)")


if __name__ == "__main__":
    main()
