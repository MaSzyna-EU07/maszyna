#!/usr/bin/env python3
"""Writes the scenery of the acceptance test of step 7 of docs/world-format-eu07.md: a track all the way round the equator of the
fictional planet, made in the coordinates of the planet (ECEF metres, read with world.planet.ecef), and a train on it driven by
the AI, which goes round without end. The train starts standing (at 0.1 km/h, which tells the AI to start the engine and drive),
and eight signals a lap give it the way at the speed of the tracks.

    python world_equator_loop.py scenery/equator.scn --radius 20000
    python world_equator_loop.py scenery/equator.scn --radius 6378137 --segment 1000 --start 44

The test runs with world.planet yes, world.planet.ecef yes and world.planet.radius <the same radius> in the eu07.ini. On a
sphere of 20 km a lap is 125.7 km; the full planet (40 075 km) is one lap in 250 hours of the simulation at 160 km/h, so there
--start puts the train just before an edge of a face.

Each track is an arc of a great circle between two points of the equator: its control vectors run along the equator at its ends,
4/3 tan(angle / 4) of the radius long, which keeps the Bezier curve within a millionth of the radius of the circle. The points
are written to the micrometre, and the last track ends at the point the first one starts at (both from the same longitude), so
the loop closes exactly. The equator crosses four faces of the cube sphere, at the longitudes 45, 135, 225 and 315 degrees: the
test goes over their edges once a lap each. Python 3.8 or later, no other packages.
"""
import argparse
import math
import os
import pathlib

TRACK_HEAD = "node -1 0 {name} track normal {length:.3f} 1.435 0.25 25.0 20 0 flat vis"
TRACK_LOOK = " rail_screw_used1 6 1435mm/tpbps-new2 0.2 0.5 1.1"
TRAIN = "node -1 0 ST44-324 dynamic pkp\\st44_v2 ST44-324 ST44-324 0 headdriver 39 0 enddynamic"


def text(values):
    return " ".join(f"{value:.6f}" for value in values)


class Loop:
    """The tracks round the equator: count of them, the first starting at the longitude start (radians), going east."""

    def __init__(self, radius, count, start, velocity):
        self.radius = radius
        self.count = count
        self.start = start
        self.velocity = velocity

    def longitude(self, index):
        # the count-th track starts where the first one does, from the very same number
        return self.start + 2.0 * math.pi * (index % self.count) / self.count

    def point(self, index):
        """The point of the equator at the start of the track index, in metres."""
        angle = self.longitude(index)
        return (self.radius * math.cos(angle), self.radius * math.sin(angle), 0.0)

    def tangent(self, index):
        """The direction of the equator to the east at the start of the track index."""
        angle = self.longitude(index)
        return (-math.sin(angle), math.cos(angle), 0.0)

    def signalled(self, index):
        """Whether the track index has a signal at its start: eight a lap, the first on the track after the one the train starts on."""
        return index % max(self.count // 8, 1) == 1

    def signal(self, index):
        """What the AI reads of a signal giving the way at the speed: a memory cell with SetVelocity and the event that reads it."""
        name = f"equator_sem{index:06d}"
        return "\n".join([
            f"node -1 0 {name}_mem memcell {text(self.point(index))} SetVelocity {self.velocity:.1f} {self.velocity:.1f} none endmemcell",
            f"event {name}_info getvalues 0.0 {name}_mem endevent",
            "",
        ])

    def track(self, index):
        angle = 2.0 * math.pi / self.count
        reach = 4.0 / 3.0 * math.tan(angle / 4.0) * self.radius
        lines = [
            TRACK_HEAD.format(name=f"equator{index:06d}", length=self.radius * angle),
            TRACK_LOOK,
            f"{text(self.point(index))} 0.0",
            text(tuple(reach * value for value in self.tangent(index))),
            text(tuple(-reach * value for value in self.tangent(index + 1))),
            f"{text(self.point(index + 1))} 0.0",
            "0",
        ]
        if self.signalled(index):
            # read by the AI going either way
            lines.extend([f"event1 equator_sem{index:06d}_info", f"event2 equator_sem{index:06d}_info"])
        lines.extend([f"velocity {self.velocity:.0f}", "endtrack", ""])
        return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("output", type=pathlib.Path)
    parser.add_argument("--radius", type=float, default=20000.0, help="radius of the sphere, metres (world.planet.radius)")
    parser.add_argument("--segment", type=float, default=250.0, help="the longest track, metres")
    parser.add_argument("--velocity", type=float, default=100.0, help="the speed limit of the tracks, km/h")
    parser.add_argument("--start", type=float, default=0.0, help="the longitude the first track and the train start at, degrees")
    arguments = parser.parse_args()
    count = math.ceil(2.0 * math.pi * arguments.radius / arguments.segment)
    loop = Loop(arguments.radius, count, math.radians(arguments.start), arguments.velocity)
    parts = [
        "// the acceptance test of step 7 of docs/world-format-eu07.md, written by tools/world_equator_loop.py:",
        f"// a loop of {count} tracks round the equator of a sphere of {arguments.radius:.0f} m from the longitude {arguments.start:g},",
        f"// in the coordinates of the planet (world.planet yes, world.planet.ecef yes, world.planet.radius {arguments.radius:.0f})",
        "",
        "sky skydome_clouds.t3d endsky",
        "atmo 0 0 0 1000 2000 0 0 0 endatmo",
        "time 10:30 06:30 19:00 endtime",
        "",
    ]
    parts.extend(loop.track(index) for index in range(count))
    parts.extend(loop.signal(index) for index in range(count) if loop.signalled(index))
    parts.extend([
        "FirstInit",
        "",
        "trainset none equator000000 10 0.1",
        TRAIN,
        "endtrainset",
        "",
    ])
    output = inside_working_folder(arguments.output, (".scn",))
    # Sonar S8707 is a false positive here: the tool is run by hand from the game folder, and inside_working_folder() has
    # resolved the path and refused one outside that folder or with another extension before it is opened.
    with open(output, "w", encoding="ascii", newline="\r\n") as scenery:  # NOSONAR
        scenery.write("\n".join(parts))
    print(f"{arguments.output}: {count} tracks of {2.0 * math.pi * arguments.radius / count:.3f} m, a lap of {2.0 * math.pi * arguments.radius / 1000.0:.3f} km")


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


if __name__ == "__main__":
    main()
