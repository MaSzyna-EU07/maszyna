#!/usr/bin/env python3
"""Finds the tracks of the game data which are run without power by the indicators We beside them (Ie-1 par. 17 ust. 20).

usage: powerless_sections.py <data root> [<folder for the changed files>]

The indicators We tell the trains nothing by themselves: the AI goes by the attribute overhead of the tracks, 0 for no current (We8
to We9), above 0 with the pantographs down (We2 to We3). Each We8 or We2 is matched with the first We9 or We3 ahead of it on its
track, and the tracks over the section between them are listed; those with no attribute yet get it in copies of their files, where a
folder for them is given. The data are only read. What can't be matched is reported.
"""

import collections
import math
import os
import re
import sys
from concurrent.futures import ProcessPoolExecutor

SIGN = re.compile(rb'include[\s;,]+(?:\S*?/)?we([2389])([a-c]?)[a-z0-9_]*\.inc[\s;,]+([^\r\n]*?)\bend\b', re.I)
TRACK = re.compile(rb'node[ \t]+\S+[ \t]+\S+[ \t]+(\S+)[ \t]+track[ \t]+(?:normal|switch)[ \t].*?endtrack', re.I | re.S)
POINT = re.compile(rb'^[ \t]*(-?\d[\d.]*(?:e-?\d+)?)[ \t]+(-?\d[\d.]*(?:e-?\d+)?)[ \t]+(-?\d[\d.]*(?:e-?\d+)?)', re.M | re.I)
ENDS = {'8': '9', '2': '3'}
VALUE = {'8': '0', '2': '60'}
# [m] how far the end of a section is looked for, and how far aside of the track an indicator stands
REACH = {'8': 600.0, '2': 1500.0}
ASIDE = 6.0
# [m] the least distance of the indicators from the place itself: We8 before it, We9b and We3b past it
MARGIN = 30.0


def read(path):
    # Sonar S8707: a false positive, a file of the game data the user names, read by a tool they run
    with open(path, 'rb') as file:  # NOSONAR
        data = file.read()
    lower = data.lower()
    has_signs, has_tracks = b'we' in lower and b'include' in lower, b'endtrack' in lower
    signs, tracks = [], []
    if has_signs:
        for found in SIGN.finditer(re.sub(rb'//[^\n]*', b'', data)):
            words = re.split(rb'[\s;,]+', found[3].strip())
            try:
                x, _, z, turn = (float(word) for word in words[1:5])
            except ValueError:
                continue
            signs.append((found[1].decode(), found[2].decode().lower(), x, z, turn % 360))
    if has_tracks:
        for found in TRACK.finditer(data):
            points = POINT.findall(re.sub(rb'//[^\n]*', b'', found[0].split(b'\n', 2)[-1]))
            if len(points) >= 4:
                ends = [(float(points[at][0]), float(points[at][2])) for at in (0, 3)]
                tracks.append((found[1].decode('cp1250', 'replace'), ends, found.end(), b'overhead' in found[0].lower()))
    return path, signs, tracks


def ahead(sign, x, z):
    """How far ahead of the sign the place is, the way of the trains it's for, and how far aside"""
    turn = math.radians(sign[4])
    dx, dz = x - sign[2], z - sign[3]
    return dx * math.sin(turn) + dz * math.cos(turn), abs(dx * math.cos(turn) - dz * math.sin(turn))


def end_of(sign, signs):
    """The nearest indicator which ends the section: that of the locomotives, where it stands behind that of the longer trains"""
    found = []
    for other in signs:
        along, aside = ahead(sign, other[2], other[3])
        turned = abs((other[4] - sign[4] + 180) % 360 - 180)
        if other[0] == ENDS[sign[0]] and 10 < along < REACH[sign[0]] and aside < 5 + along * 0.03 and turned < 12:
            found.append((along, other[1]))
    return min(found, default=None)


def tracks_of(sign, length, tracks):
    """The tracks under the wire at the place itself, between the indicators"""
    found = []
    first, last = MARGIN, max(MARGIN + 5, length - MARGIN)
    for track in tracks:
        (from_along, from_aside), (to_along, to_aside) = (ahead(sign, *end) for end in track[1][1])
        low, high = min(from_along, to_along), max(from_along, to_along)
        if high <= first or low >= last or high - low < 1:
            continue
        middle = (max(low, first) + min(high, last)) / 2
        aside = from_aside + (to_aside - from_aside) * (middle - from_along) / (to_along - from_along)
        if aside < ASIDE:
            found.append((aside, track))
    if not found:
        return []
    nearest = min(aside for aside, _ in found)
    return [track for aside, track in found if aside < nearest + 1.5]


def group_of(root, path):
    return os.path.relpath(path, root).replace('\\', '/').split('/')[0].lower()


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    root = os.path.join(sys.argv[1], 'scenery')
    paths = []
    for folder, folders, names in os.walk(root):
        folders[:] = [name for name in folders if name != '.svn']
        paths += [os.path.join(folder, name) for name in names if name.lower().endswith(('.scn', '.scm', '.inc'))]
    paths.sort(key=os.path.getsize, reverse=True)
    with ProcessPoolExecutor(6) as pool:
        files = [entry for entry in pool.map(read, paths, chunksize=8) if entry[1] or entry[2]]
    signs, tracks = collections.defaultdict(dict), collections.defaultdict(list)
    for path, found, laid in files:
        group = group_of(root, path)
        for sign in found:
            signs[group].setdefault((sign[0] + sign[1], round(sign[2]), round(sign[3]), round(sign[4] / 10)), sign)
        tracks[group] += [(path, track) for track in laid]
    changes, counts = collections.defaultdict(dict), collections.Counter()
    for group, placed in sorted(signs.items()):
        for sign in placed.values():
            if sign[0] in ENDS:
                section(group, sign, placed.values(), tracks[group], changes, counts)
    for name, count in sorted(counts.items()):
        print('%5d %s' % (count, name))
    print('%d tracks in %d files get the attribute' % (sum(len(found) for found in changes.values()), len(changes)))
    if len(sys.argv) > 2:
        write(root, changes, sys.argv[2])
    return 0


def section(group, sign, placed, tracks, changes, counts):
    where = '%s We%s%s at %.0f %.0f' % (group, sign[0], sign[1], sign[2], sign[3])
    end = end_of(sign, placed)
    if end is None:
        counts['We%s with no end ahead' % sign[0]] += 1
        print('no end     ' + where)
        return
    under = tracks_of(sign, end[0], tracks)
    if not under:
        counts['We%s with no track' % sign[0]] += 1
        print('no track   ' + where)
        return
    counts['We%s matched' % sign[0]] += 1
    names = sorted({track[0] for _, track in under})
    print('section    %s, We%s%s %.0f m on: %s' % (where, ENDS[sign[0]], end[1], end[0], ' '.join(names)))
    for path, track in under:
        if track[3]:
            counts['tracks which have the attribute already'] += 1
        else:
            changes[path][track[2]] = VALUE[sign[0]]


def write(root, changes, out):
    # Sonar S8707: false positives, the game data and the folder for the result the user names, in a tool they run
    for path, places in changes.items():
        with open(path, 'rb') as file:  # NOSONAR
            data = file.read()
        newline = b'\r\n' if b'\r\n' in data else b'\n'
        for place in sorted(places, reverse=True):
            at = place - len(b'endtrack')
            data = data[:at] + b'overhead ' + places[place].encode() + newline + data[at:]
        copy = os.path.join(out, os.path.relpath(path, root))
        os.makedirs(os.path.dirname(copy), exist_ok=True)  # NOSONAR
        with open(copy, 'wb') as file:  # NOSONAR
            file.write(data)


if __name__ == '__main__':
    sys.exit(main())
