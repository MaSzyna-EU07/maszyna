#!/usr/bin/env python3
"""Checks a run of the acceptance test of step 7 of docs/world-format-eu07.md (the scenery of world_equator_loop.py) from its
black box and, if given, the working set of the simulator sampled while it ran.

    python world_equator_check.py physicslog/equator20k_<date>.blackbox --radius 20000 --laps 3 --memory memory.csv

What it looks at, in the positions of the train recorded every second (docs/blackbox_doc.md, record 0x21):

- the laps: the longitude of the train, unwrapped, over 2 pi;
- the loop closes: the distance the train went in each lap, its speed summed over the time, against the length of the equator;
  a loop whose tracks didn't meet, or whose lengths the physics read wrong, gives another distance or stops the train;
- the edges of the faces of the cube sphere, at the longitudes 45, 135, 225 and 315 degrees: each passed once a lap, the speed
  not jumping there more than anywhere else, the train staying on the equator and at the same height above the centre;
- no derailment (record 0x38);
- with --memory, the private memory of the simulator once the first quarter of the run is over: it is to stay the same over the laps.

Exit code 0 when everything holds. Python 3.8 or later, no other packages.
"""
import argparse
import csv
import math
import os
import pathlib
import struct
import sys

EDGES = [math.radians(degrees) for degrees in (45.0, 135.0, 225.0, 315.0)]


def text(data, at):
    length = 0
    shift = 0
    while True:
        byte = data[at]
        at += 1
        length |= (byte & 0x7F) << shift
        shift += 7
        if byte < 0x80:
            break
    return data[at:at + length].decode("utf-8", "replace"), at + length


def inside_working_folder(path, suffixes):
    """The path resolved, refused when it leads out of the working folder (the game folder the tool is run from) or doesn't end
    in one of the suffixes, so a wrong argument can't touch a file elsewhere."""
    folder = os.path.realpath(os.getcwd())
    resolved = os.path.realpath(path)
    if os.path.commonpath([folder, resolved]) != folder:
        raise SystemExit(f"{path}: not inside the working folder {folder}")
    if not resolved.lower().endswith(suffixes):
        raise SystemExit(f"{path}: expected a file ending in {' or '.join(suffixes)}")
    return resolved


def read_blackbox(path):
    """The names of the vehicles, the samples (t, number, x, y, z, speed) and the derailments of a black box."""
    # Sonar S8707 is a false positive here: the tool is run by hand from the game folder, and inside_working_folder() has
    # resolved the path and refused one outside that folder or with another extension before it is opened.
    with open(inside_working_folder(path, (".blackbox",)), "rb") as source:  # NOSONAR
        data = source.read()
    if data[:7] != b"EU07BBX":
        raise ValueError(f"{path} is not a black box")
    names = {}
    samples = []
    derailments = []
    at = 12
    while at + 5 <= len(data):
        kind, length = struct.unpack_from("<BI", data, at)
        at += 5
        if at + length > len(data):
            break
        content = data[at:at + length]
        at += length
        if kind == 0x12:
            number = struct.unpack_from("<I", content, 0)[0]
            names[number], _ = text(content, 4)
        elif kind == 0x21:
            time, _, count = struct.unpack_from("<dBI", content, 0)
            for index in range(count):
                number, x, y, z, _, speed, _ = struct.unpack_from("<I3fffB", content, 13 + 25 * index)
                samples.append((time, number, x, y, z, speed))
        elif kind == 0x38:
            derailments.append(struct.unpack_from("<dI", content, 0))
        elif kind == 0x3F:
            break
    return names, samples, derailments


def check_memory(path):
    rows = []
    with path.open(newline="") as source:
        for row in csv.DictReader(source):
            # a sample taken as the simulator closed reads 0
            if float(row["private_mb"]) > 0.0:
                rows.append((float(row["seconds"]), float(row["private_mb"])))
    return rows


def go_round(track):
    """How far the train turned round the centre, in radians, and the indices of the samples at which a lap ended and an edge of
    the faces was passed, by the unwrapped longitude"""
    longitude = math.atan2(track[0][3], track[0][2])
    turned = 0.0
    lap_ends = []
    edges = []
    previous = longitude
    for index, (_, _, x, y, _, _) in enumerate(track[1:], start=1):
        here = math.atan2(y, x)
        step = math.remainder(here - previous, 2.0 * math.pi)
        before = turned
        turned += step
        previous = here
        if math.floor(abs(turned) / (2.0 * math.pi)) > math.floor(abs(before) / (2.0 * math.pi)):
            lap_ends.append(index)
        # an edge passed between the two samples: one of its longitudes, a whole number of turns apart, lies between them
        low, high = sorted((longitude + before, longitude + turned))
        edges += [index for edge in EDGES if math.floor((high - edge) / (2.0 * math.pi)) > math.floor((low - edge) / (2.0 * math.pi))]
    return turned, lap_ends, edges


def check_distances(track, lap_ends, radius):
    """The distance of each lap against the length of the equator; what is wrong with them"""
    failures = []
    equator = 2.0 * math.pi * radius
    start = 0
    compared = 0
    for end in lap_ends:
        distance = sum(0.5 * (track[i][5] + track[i - 1][5]) / 3.6 * (track[i][0] - track[i - 1][0]) for i in range(start + 1, end + 1))
        # the lap ended between the sample before the end and the end: the part of the last step past the start of the lap
        print(f"lap ending at {track[end][0]:.0f} s: {distance / 1000.0:.3f} km by the speed, the equator {equator / 1000.0:.3f} km ({(distance - equator) / equator:+.2e})")
        if start > 0:
            compared += 1
            if abs(distance - equator) / equator > 1e-3:
                failures.append(f"the lap ending at {track[end][0]:.0f} s went {distance:.1f} m, the equator is {equator:.1f} m")
        start = end
    if compared == 0:
        failures.append("no whole lap from start to end to compare with the equator")
    return failures


def check_heights(track, radius):
    """The train on the equator, at the same distance from the centre; what is wrong with it"""
    heights = [math.sqrt(x * x + y * y + z * z) - radius for _, _, x, y, z, _ in track]
    north = max(abs(z) for _, _, _, _, z, _ in track)
    # the black box keeps the positions as 32-bit floats: on a sphere of the size of the Earth their step is half a metre
    step = 2.0 ** (math.floor(math.log2(radius)) - 23)
    tolerance = max(0.1, 2.0 * step)
    print(f"above the sphere {min(heights):.3f} .. {max(heights):.3f} m, off the equator at most {north:.3f} m (allowed {tolerance:.3f} m)")
    if max(heights) - min(heights) > tolerance or north > tolerance:
        return ["the train left the equator or the height it runs at"]
    return []


def check_edges(track, edges, laps):
    """The speed at the edges of the faces against the speed elsewhere, and the edges passed; what is wrong with them"""
    failures = []
    jumps = [abs(track[i][5] - track[i - 1][5]) / max(track[i][0] - track[i - 1][0], 1e-6) for i in range(1, len(track))]
    near = set()
    for index in edges:
        near.update(range(max(index - 3, 1), min(index + 4, len(track))))
    at_edges = max((jumps[i - 1] for i in near), default=0.0)
    elsewhere = sorted(jumps[i - 1] for i in range(1, len(track)) if i not in near)
    typical = elsewhere[int(0.999 * (len(elsewhere) - 1))] if elsewhere else 0.0
    print(f"the change of the speed at the edges of the faces at most {at_edges:.3f} km/h/s, elsewhere {typical:.3f} (99.9 %)")
    if at_edges > max(2.0 * typical, 0.5):
        failures.append("the speed jumps at an edge of a face")
    if len(edges) < 4 * math.floor(laps):
        failures.append(f"{len(edges)} edges of faces passed in {laps:.2f} laps")
    return failures


def check_growth(rows):
    """The private memory over the laps; what is wrong with it"""
    # the run after its first quarter: the scenery is loaded and the first lap is under way
    later = [mb for seconds, mb in rows if seconds >= 0.25 * rows[-1][0]]
    third = len(later) // 3
    if third > 0:
        # a leak shows as a rise from the first third of the rest to the last one; the samples between them swing by a few
        # per cent as the allocator takes and gives back memory
        first = sum(later[:third]) / third
        last = sum(later[-third:]) / third
        growth = (last - first) / first
        print(f"private memory after the first quarter of the run {min(later):.0f} .. {max(later):.0f} MB, "
              f"the last third against the first {growth:+.1%}")
        if growth > 0.02:
            return [f"the memory grew by {growth:.1%} over the laps"]
    return []


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("blackbox", type=pathlib.Path)
    parser.add_argument("--radius", type=float, required=True, help="radius of the sphere the scenery was written for, metres")
    # the first lap starts wherever the train stands, so only the laps after it are compared with the equator: two at least
    parser.add_argument("--laps", type=float, default=2.0, help="the laps the train is to go round at least, two or more")
    parser.add_argument("--vehicle", default="ST44-324", help="the name of the vehicle to follow")
    parser.add_argument("--memory", type=pathlib.Path, help="memory.csv of the run: seconds, workingset_mb, private_mb")
    arguments = parser.parse_args()

    names, samples, derailments = read_blackbox(arguments.blackbox)
    numbers = [number for number, name in names.items() if name.lower() == arguments.vehicle.lower()]
    if not numbers:
        print(f"no vehicle {arguments.vehicle} in the black box: {sorted(names.values())}")
        return 1
    track = [sample for sample in samples if sample[1] == numbers[0]]
    if len(track) < 10:
        print(f"only {len(track)} samples of {arguments.vehicle}")
        return 1
    failures = []

    turned, lap_ends, edges = go_round(track)
    laps = abs(turned) / (2.0 * math.pi)
    print(f"laps: {laps:.3f} in {track[-1][0] - track[0][0]:.0f} s of the simulation, {len(edges)} edges of faces passed")
    if laps < arguments.laps:
        failures.append(f"{laps:.3f} laps, fewer than {arguments.laps}")
    failures += check_distances(track, lap_ends, arguments.radius)
    failures += check_heights(track, arguments.radius)
    failures += check_edges(track, edges, laps)

    if derailments:
        failures.append(f"{len(derailments)} derailments")
    print(f"derailments: {len(derailments)}")

    if arguments.memory is not None:
        failures += check_growth(check_memory(arguments.memory))

    for failure in failures:
        print(f"FAILED: {failure}")
    print("passed" if not failures else "failed")
    return 0 if not failures else 1


if __name__ == "__main__":
    sys.exit(main())
