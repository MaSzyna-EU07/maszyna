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
GPU_QUERY = "gpu frame (query)"


def number(text):
    """The float of the text, None when it isn't one."""
    try:
        return float(text)
    except ValueError:
        return None


def vulkan_pass(line):
    """(name, ms) of a line of the "gpu frame parts" of Vulkan ("  <name>  <ms> ms"), None when the line isn't one."""
    if not line[:1].isspace():
        return None
    fields = line.split()
    if len(fields) < 3 or fields[-1] != "ms":
        return None
    value = number(fields[-2])
    if value is None or value < 0:
        return None
    return " ".join(fields[:-2]), value


def opengl_pass(line):
    """(name, gpu ms) of a line of the "cpu / gpu by part" of OpenGL ("<name>  <cpu>  <gpu>"), None when the line isn't one."""
    if line[:2].isspace() or not line.strip():
        return None
    fields = line.split()
    if len(fields) < 3 or number(fields[-2]) is None or number(fields[-1]) is None:
        return None
    return " ".join(fields[:-2]), number(fields[-1])


def passes(text):
    """The gpu times of the passes in the text the renderer gives (its lines joined by ';')."""
    values = {}
    mode = None
    for line in text.split(";"):
        if line.startswith("gpu frame parts:"):
            mode = "vulkan"
        elif line.startswith("Render: cpu / gpu by part:"):
            mode = "opengl"
        elif mode == "vulkan":
            # a pass which ran once or now and then ("... ms when it ran, N frames ago") is left out
            mode = take_pass(values, vulkan_pass(line), mode, "when it ran" in line)
        elif mode == "opengl":
            mode = take_pass(values, opengl_pass(line), mode, line.startswith("part"))
        elif line.startswith(GPU_QUERY):
            values[GPU_QUERY] = float(line.split()[-1])
    return values


def take_pass(values, found, mode, skipped):
    """Notes the pass of a line of a table; the mode the next line is read in: none past the end of the table."""
    if found is not None:
        values[found[0]] = found[1]
        return mode
    return mode if skipped else None


def views(path):
    """{view: {pass: median ms}} of the perf lines of a log; the lines of the views named settle or ending in _warm left out."""
    samples = {}
    # Sonar S8707: a false positive, the log the user names, read by a tool they run
    with open(path, encoding="utf-8", errors="replace") as log:  # NOSONAR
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


def print_table(tables, names):
    """The mean of the views of each log, a row a pass."""
    order = []
    for table in tables:
        for view in table.values():
            order += [key for key in view if key not in order]
    print(f"{'ms, mean of the views':34}" + "".join(f"{name:>15}" for name in names))
    for key in order:
        row = []
        for table in tables:
            values = [view[key] for view in table.values() if key in view]
            row.append(sum(values) / len(values) if values else None)
        if all(value is None or abs(value) < 0.0005 for value in row):
            continue
        print(f"  {key[:32]:32}" + "".join(f"{value:15.3f}" if value is not None else f"{'-':>15}" for value in row))


def print_views(tables):
    """The frame and the gpu total of each view, a column a log."""
    for view in dict.fromkeys(view for table in tables for view in table):
        cells = []
        for table in tables:
            entry = table.get(view, {})
            total = entry.get("total", entry.get(GPU_QUERY))
            cells.append(f"{entry.get('frame', float('nan')):7.2f}/{total if total is not None else float('nan'):6.2f}")
        print(f"  {view:32}" + "".join(f"{cell:>15}" for cell in cells) + "   (frame / gpu)")


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("logs", nargs="+", type=Path)
    parser.add_argument("--views", action="store_true", help="the frame and the gpu total of each view too")
    arguments = parser.parse_args()
    tables = [views(path) for path in arguments.logs]
    print_table(tables, [path.stem[-14:] for path in arguments.logs])
    if arguments.views:
        print_views(tables)


if __name__ == "__main__":
    main()
