#!/usr/bin/env python3
"""Writes a synthetic scenery of the size of Poland, for measuring what the streaming of step 3 of docs/world-format-eu07.md
would save: a connected railway network over the area of the country, with signals and decoration along it.

    python world_country_network.py scenery/country.scn --length 18000 --models-per-km 20

The network is one closed line through towns placed at random inside a rough outline of Poland (about 690 km by 650 km), as
long as --length km. With --double (the default) it has a second track beside the first, so each of the two tracks is a closed
loop a train can go round without end, through every part of the country. The line is a Catmull-Rom spline through the towns
(centripetal, so it makes no loops), cut into tracks of at most --segment metres: each track is a cubic Bezier whose control
vectors follow the tangents of the spline, so the tracks meet end to end with the same direction and the AI can drive through.
The towns are visited in the order of a Hilbert curve, which the 2-opt then shortens, so the line doesn't cross itself much.

The scenery is flat (height 0), in the plane: x to the east and z to the north, in metres from 52 N 19.25 E, which needs
world.binary 1 (the classic region is 500 km across). Every --signal-spacing metres of each track a memory cell and an event
give the AI the speed limit, as a signal of an automatic block would. --models-per-km decoration models (trees and grass, as
Glinojeck uses) stand beside the line; Glinojeck has about 2000 a km of track, so its density can be measured at a lower one
and scaled. A train of an ST44 stands at the start, driven by the AI, and the camera follows it. Python 3.8 or later, no other
packages.
"""
import argparse
import bisect
import math
import os
import pathlib
import random

# a rough outline of Poland, longitude and latitude in degrees, going clockwise from Świnoujście
OUTLINE = [
    (14.22, 53.90), (15.50, 54.17), (16.50, 54.55), (17.60, 54.78), (18.40, 54.84), (18.60, 54.42), (19.60, 54.45),
    (20.50, 54.38), (21.80, 54.33), (22.80, 54.36), (23.50, 54.20), (23.90, 53.90), (23.90, 53.10), (23.60, 52.60),
    (23.20, 52.30), (23.60, 51.60), (24.10, 50.85), (23.60, 50.40), (22.70, 49.60), (22.60, 49.10), (22.00, 49.20),
    (21.30, 49.40), (20.30, 49.40), (19.80, 49.20), (19.20, 49.40), (18.80, 49.50), (18.00, 50.00), (17.60, 50.27),
    (16.90, 50.45), (16.20, 50.60), (15.40, 50.80), (15.00, 51.00), (14.80, 51.50), (14.70, 52.10), (14.60, 52.60),
    (14.15, 52.85), (14.40, 53.30),
]
EARTH = 6371000.0
ORIGIN = (19.25, 52.0)

TRACK_HEAD = "node -1 0 {name} track normal {length:.3f} 1.435 0.25 25.0 20 0 flat vis"
TRACK_LOOK = "1435mm/rail-screw-used 4 1435mm/tpb-stone4-old2 0.6 0.9 0.9"
TREES = ["l61_plants/krzak4", "l61_plants/krzak512b"]
GRASS = ["grass_l61/20.t3d", "grass_l61/1.t3d", "grass_l61/19.t3d"]
TRAIN = "node -1 0 ST44-324 dynamic pkp\\st44_v2 ST44-324 ST44-324 0 headdriver 39 0 enddynamic"


def project(longitude, latitude):
    """Metres from the origin: x to the east, z to the north (equirectangular, enough for a synthetic scenery)."""
    x = EARTH * math.radians(longitude - ORIGIN[0]) * math.cos(math.radians(ORIGIN[1]))
    z = EARTH * math.radians(latitude - ORIGIN[1])
    return (x, z)


def inside(point, polygon):
    x, z = point
    result = False
    for (x1, z1), (x2, z2) in zip(polygon, polygon[1:] + polygon[:1]):
        if (z1 > z) != (z2 > z) and x < x1 + (z - z1) * (x2 - x1) / (z2 - z1):
            result = not result
    return result


def area(polygon):
    return 0.5 * abs(sum(x1 * z2 - x2 * z1 for (x1, z1), (x2, z2) in zip(polygon, polygon[1:] + polygon[:1])))


def hilbert(order, x, z):
    """The index of the cell (x, z) on a Hilbert curve over 2^order cells a side."""
    index = 0
    side = 1 << (order - 1)
    while side > 0:
        rx = 1 if x & side else 0
        rz = 1 if z & side else 0
        index += side * side * ((3 * rx) ^ rz)
        if rz == 0:
            if rx == 1:
                x = side - 1 - x
                z = side - 1 - z
            x, z = z, x
        side >>= 1
    return index


def towns(polygon, count, generator):
    xs = [x for x, _ in polygon]
    zs = [z for _, z in polygon]
    found = []
    while len(found) < count:
        point = (generator.uniform(min(xs), max(xs)), generator.uniform(min(zs), max(zs)))
        if inside(point, polygon):
            found.append(point)
    # visited in the order of a Hilbert curve
    low = (min(xs), min(zs))
    span = max(max(xs) - min(xs), max(zs) - min(zs))
    cells = 1 << 16
    found.sort(key=lambda p: hilbert(16, min(int((p[0] - low[0]) / span * cells), cells - 1),
                                     min(int((p[1] - low[1]) / span * cells), cells - 1)))
    return found


def shorten(tour, window, passes):
    """2-opt over pairs of edges no more than window apart in the tour, which removes most of what the Hilbert order leaves."""
    count = len(tour)
    for _ in range(passes):
        improved = False
        for i in range(count - 1):
            a, b = tour[i], tour[i + 1]
            for j in range(i + 2, min(i + window, count - 1)):
                c, d = tour[j], tour[j + 1]
                if math.dist(a, c) + math.dist(b, d) < math.dist(a, b) + math.dist(c, d) - 1e-6:
                    tour[i + 1:j + 1] = reversed(tour[i + 1:j + 1])
                    b = tour[i + 1]
                    improved = True
        if not improved:
            break
    return tour


def tour_length(tour):
    return sum(math.dist(a, b) for a, b in zip(tour, tour[1:] + tour[:1]))


class Spline:
    """A closed centripetal Catmull-Rom spline through the points."""

    def __init__(self, points):
        self.points = points

    def span(self, index):
        count = len(self.points)
        p = [self.points[(index + k - 1) % count] for k in range(4)]
        t = [0.0]
        for a, b in zip(p, p[1:]):
            t.append(t[-1] + max(math.dist(a, b), 1e-3) ** 0.5)
        return p, t

    @staticmethod
    def evaluate(p, t, s):
        """The point and the derivative (by s) of the span at s, between t[1] and t[2] (Barry and Goldman)."""
        def lerp(a, b, ta, tb, value):
            wa = (tb - value) / (tb - ta)
            wb = (value - ta) / (tb - ta)
            return tuple(wa * x + wb * y for x, y in zip(a, b))

        def dlerp(a, b, da, db, ta, tb, value):
            wa = (tb - value) / (tb - ta)
            wb = (value - ta) / (tb - ta)
            return tuple((y - x) / (tb - ta) + wa * dx + wb * dy for x, y, dx, dy in zip(a, b, da, db))

        zero = (0.0, 0.0)
        a1 = lerp(p[0], p[1], t[0], t[1], s); d1 = dlerp(p[0], p[1], zero, zero, t[0], t[1], s)
        a2 = lerp(p[1], p[2], t[1], t[2], s); d2 = dlerp(p[1], p[2], zero, zero, t[1], t[2], s)
        a3 = lerp(p[2], p[3], t[2], t[3], s); d3 = dlerp(p[2], p[3], zero, zero, t[2], t[3], s)
        b1 = lerp(a1, a2, t[0], t[2], s); e1 = dlerp(a1, a2, d1, d2, t[0], t[2], s)
        b2 = lerp(a2, a3, t[1], t[3], s); e2 = dlerp(a2, a3, d2, d3, t[1], t[3], s)
        return lerp(b1, b2, t[1], t[2], s), dlerp(b1, b2, e1, e2, t[1], t[2], s)


def pieces(spline, segment):
    """The tracks of the line: (start, start vector, end vector, end) of each Bezier, vectors relative to their points."""
    result = []
    for index in range(len(spline.points)):
        p, t = spline.span(index)
        count = max(1, math.ceil(math.dist(p[1], p[2]) * 1.1 / segment))
        values = [t[1] + (t[2] - t[1]) * k / count for k in range(count + 1)]
        # the last value of a span is the first of the next, from the same point, so the tracks meet exactly
        samples = [spline.evaluate(p, t, value) for value in values]
        samples[0] = (p[1], samples[0][1])
        samples[-1] = (p[2], samples[-1][1])
        for (a, da), (b, db), s0, s1 in zip(samples, samples[1:], values, values[1:]):
            h = (s1 - s0) / 3.0
            result.append((a, (da[0] * h, da[1] * h), (-db[0] * h, -db[1] * h), b))
    return result


def offset(piece, distance):
    """The piece moved to the side (right of the way) by distance: each end along its own normal."""
    a, va, vb, b = piece

    def normal(vector):
        length = math.hypot(*vector) or 1.0
        return (vector[1] / length, -vector[0] / length)

    na = normal(va)
    nb = normal((-vb[0], -vb[1]))
    return ((a[0] + na[0] * distance, a[1] + na[1] * distance), va, vb, (b[0] + nb[0] * distance, b[1] + nb[1] * distance))


def bezier_length(piece):
    a, va, vb, b = piece
    c1 = (a[0] + va[0], a[1] + va[1])
    c2 = (b[0] + vb[0], b[1] + vb[1])
    total = 0.0
    last = a
    for k in range(1, 9):
        s = k / 8.0
        u = 1.0 - s
        point = tuple(u ** 3 * p0 + 3 * u * u * s * p1 + 3 * u * s * s * p2 + s ** 3 * p3 for p0, p1, p2, p3 in zip(a, c1, c2, b))
        total += math.dist(last, point)
        last = point
    return total


def xyz(point):
    # the scenery's x, height, z
    return f"{point[0]:.4f} 0.0000 {point[1]:.4f}"


class Writer:
    def __init__(self, arguments, generator):
        self.arguments = arguments
        self.generator = generator
        self.lines = []
        self.counts = {"tracks": 0, "signals": 0, "models": 0}
        self.length = 0.0

    def track(self, name, piece, signal):
        a, va, vb, b = piece
        self.lines.extend([
            TRACK_HEAD.format(name=name, length=bezier_length(piece)),
            TRACK_LOOK,
            f"{xyz(a)} 0.0",
            f"{va[0]:.4f} 0.0000 {va[1]:.4f}",
            f"{vb[0]:.4f} 0.0000 {vb[1]:.4f}",
            f"{xyz(b)} 0.0",
            "0",
        ])
        if signal:
            self.lines.extend([f"event1 {signal}_info", f"event2 {signal}_info"])
        self.lines.extend([f"velocity {self.arguments.velocity:.0f}", "endtrack"])
        self.counts["tracks"] += 1

    def signal(self, name, point):
        velocity = self.arguments.velocity
        self.lines.append(f"node -1 0 {name}_mem memcell {xyz(point)} SetVelocity {velocity:.1f} {velocity:.1f} none endmemcell")
        self.lines.append(f"event {name}_info getvalues 0.0 {name}_mem endevent")
        self.counts["signals"] += 1

    def models(self, piece, length):
        """Decoration beside the piece, on both sides, 8 to 40 m from the axis."""
        a, va, vb, b = piece
        expected = self.arguments.models_per_km * length / 1000.0
        count = int(expected) + (1 if self.generator.random() < expected - int(expected) else 0)
        direction = (b[0] - a[0], b[1] - a[1])
        span = math.hypot(*direction) or 1.0
        side = (direction[1] / span, -direction[0] / span)
        for _ in range(count):
            along = self.generator.random()
            away = self.generator.uniform(8.0, 40.0) * self.generator.choice((-1.0, 1.0))
            point = (a[0] + direction[0] * along + side[0] * away, a[1] + direction[1] * along + side[1] * away)
            angle = self.generator.uniform(0.0, 360.0)
            if self.generator.random() < 0.5:
                texture = self.generator.choice(TREES)
                self.lines.append(f"node 2000 0 none model {xyz(point)} {angle:.1f} tree.t3d {texture} scale 0.2 0.3 0.2 endmodel")
            else:
                self.lines.append(f"node 2000 0 none model {xyz(point)} {angle:.1f} {self.generator.choice(GRASS)} none endmodel")
            self.counts["models"] += 1

    def loop(self, prefix, line):
        spacing = self.arguments.signal_spacing
        travelled = 0.0
        next_signal = spacing
        signals = []
        for index, piece in enumerate(line):
            length = bezier_length(piece)
            name = None
            if travelled + length >= next_signal:
                name = f"{prefix}_sem{index:07d}"
                signals.append((name, piece[0]))
                next_signal += spacing
            self.track(f"{prefix}{index:07d}", piece, name)
            self.models(piece, length)
            travelled += length
        for name, point in signals:
            self.signal(name, point)
        self.length += travelled


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("output", type=pathlib.Path)
    parser.add_argument("--length", type=float, default=18000.0, help="length of the line, km (PKP has about 18 500 km)")
    parser.add_argument("--segment", type=float, default=150.0, help="the longest track, metres")
    parser.add_argument("--single", action="store_true", help="one track, not two")
    parser.add_argument("--signal-spacing", type=float, default=2000.0, help="metres between the signals of a track")
    parser.add_argument("--models-per-km", type=float, default=20.0, help="decoration models per km of track")
    parser.add_argument("--velocity", type=float, default=100.0, help="the speed limit, km/h")
    parser.add_argument("--seed", type=int, default=516)
    arguments = parser.parse_args()
    generator = random.Random(arguments.seed)
    polygon = [project(*point) for point in OUTLINE]
    # a tour of n random points in an area A is about 0.75 sqrt(n A) long; the spline adds a little
    count = max(16, int((arguments.length * 1000.0 / 0.75) ** 2 / area(polygon)))
    tour = []
    for _ in range(3):
        tour = shorten(towns(polygon, count, random.Random(arguments.seed)), 40, 4)
        count = max(16, int(count * (arguments.length * 1000.0 / tour_length(tour)) ** 2))
    line = pieces(Spline(tour), arguments.segment)
    writer = Writer(arguments, generator)
    writer.loop("pl_a", line)
    if not arguments.single:
        writer.loop("pl_b", [offset(piece, 4.5) for piece in line])
    start = line[0][0]
    head = [
        "// a synthetic scenery of the size of Poland, written by tools/world_country_network.py for measuring the streaming",
        f"// of step 3 of docs/world-format-eu07.md: {len(tour)} towns, {writer.length / 1000.0:.0f} km of track,"
        f" {writer.counts['tracks']} tracks, {writer.counts['signals']} signals, {writer.counts['models']} models; world.binary 1",
        "",
        "atmo 0.423 0.702 1.0 1700 2000 0.70 0.80 0.9 endatmo",
        "sky skydome_clouds.t3d endsky",
        "time 10:30 06:30 19:00 endtime",
        "",
    ]
    tail = [
        "",
        f"camera {start[0]:.1f} 6.0 {start[1] - 30.0:.1f} -10.0 0.0 0.0 0 endcamera",
        "FirstInit",
        "",
        "trainset none pl_a0000000 10 0.1",
        TRAIN,
        "endtrainset",
        "",
    ]
    output = inside_working_folder(arguments.output, (".scn",))
    # Sonar S8707 is a false positive here: the tool is run by hand from the game folder, and inside_working_folder() has
    # resolved the path and refused one outside that folder or with another extension before it is opened.
    with open(output, "w", encoding="ascii", newline="\r\n") as scenery:  # NOSONAR
        scenery.write("\n".join(head + writer.lines + tail))
    print(f"{arguments.output}: {len(tour)} towns, {writer.length / 1000.0:.0f} km of track, {writer.counts['tracks']} tracks,"
          f" {writer.counts['signals']} signals, {writer.counts['models']} models, area {area(polygon) / 1e6:.0f} km2")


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
