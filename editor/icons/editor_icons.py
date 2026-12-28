#!/usr/bin/env python3
# draws the icons of the scenery editor into editor_icons.png, next to this script: white shapes on a transparent ground,
# 64 x 64 pixels each, 8 in a row, in the order of editor_icons::icon (editor/editorIcons.hpp).
# the editor tints them as it draws them; the png is built into the executable by CMake, see CMakeLists.txt.
# needs Pillow: python3 editor_icons.py
import math
import os

from PIL import Image, ImageDraw

CELL = 64
SUPER = 4  # drawn this many times bigger, then scaled down for smooth edges
S = CELL * SUPER
W = 18  # width of the lines, at the bigger size
COLUMNS = 8


def p(x, y):
    # coordinates given on a 64 x 64 grid
    return (x * SUPER, y * SUPER)


def line(d, points, width=W):
    pts = [p(*q) for q in points]
    d.line(pts, fill=255, width=width, joint="curve")
    for q in (pts[0], pts[-1]):
        r = width / 2
        d.ellipse((q[0] - r, q[1] - r, q[0] + r, q[1] + r), fill=255)


def poly(d, points, outline=False, width=W):
    pts = [p(*q) for q in points]
    if outline:
        line(d, points + [points[0]], width)
    else:
        d.polygon(pts, fill=255)


def circle(d, x, y, r, outline=False, width=W):
    box = (p(x - r, y - r), p(x + r, y + r))
    if outline:
        d.ellipse(box, outline=255, width=width)
    else:
        d.ellipse(box, fill=255)


def rect(d, x0, y0, x1, y1, outline=False, width=W, radius=0):
    box = (p(x0, y0), p(x1, y1))
    if outline:
        d.rounded_rectangle(box, radius=radius * SUPER, outline=255, width=width)
    else:
        d.rounded_rectangle(box, radius=radius * SUPER, fill=255)


def arrowhead(d, x, y, angle, size=9):
    # filled head pointing at angle (degrees, 0 = right, 90 = down)
    a = math.radians(angle)
    tip = (x + math.cos(a) * size * 0.6, y + math.sin(a) * size * 0.6)
    left = (x + math.cos(a + 2.5) * size, y + math.sin(a + 2.5) * size)
    right = (x + math.cos(a - 2.5) * size, y + math.sin(a - 2.5) * size)
    poly(d, [tip, left, right])


def arc(d, x, y, r, start, end, width=W):
    box = (p(x - r, y - r), p(x + r, y + r))
    d.arc(box, start, end, fill=255, width=width)


def dashed(d, a, b, dash=6, gap=4, width=W):
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    if length == 0:
        return
    ux, uy = (b[0] - a[0]) / length, (b[1] - a[1]) / length
    t = 0.0
    while t < length:
        e = min(t + dash, length)
        line(d, [(a[0] + ux * t, a[1] + uy * t), (a[0] + ux * e, a[1] + uy * e)], width)
        t = e + gap


# the icons, in the order of editor_icons::icon


def select(d):
    poly(d, [(16, 8), (16, 50), (26, 40), (33, 56), (40, 53), (33, 37), (47, 37)])


def insert(d):
    # a box, with a plus over its corner
    poly(d, [(8, 26), (28, 16), (48, 26), (28, 36)], outline=True)
    line(d, [(8, 26), (8, 46), (28, 56), (48, 46), (48, 26)])
    line(d, [(28, 36), (28, 56)])
    circle(d, 48, 14, 11)


def brush(d):
    line(d, [(52, 8), (30, 32)], W + 4)
    poly(d, [(26, 30), (34, 38), (24, 52), (8, 56), (12, 42)])
    for x, y in ((44, 40), (52, 30), (50, 50)):
        circle(d, x, y, 3)


def area_fill(d):
    outline = [(8, 18), (34, 8), (56, 24), (50, 54), (16, 52)]
    for i in range(len(outline)):
        dashed(d, outline[i], outline[(i + 1) % len(outline)], 6, 5, W - 4)
    for x, y in ((24, 38), (38, 30), (36, 44)):
        poly(d, [(x, y - 9), (x + 6, y + 4), (x - 6, y + 4)])


def copy_to_bank(d):
    rect(d, 18, 6, 46, 26, outline=True, radius=3)
    line(d, [(32, 26), (32, 40)])
    arrowhead(d, 32, 42, 90, 12)
    line(d, [(8, 40), (8, 56), (56, 56), (56, 40)])


def translate(d):
    line(d, [(32, 10), (32, 54)])
    line(d, [(10, 32), (54, 32)])
    arrowhead(d, 32, 8, 270, 13)
    arrowhead(d, 32, 56, 90, 13)
    arrowhead(d, 8, 32, 180, 13)
    arrowhead(d, 56, 32, 0, 13)


def rotate(d):
    # turning clockwise, the gap at the top
    arc(d, 32, 34, 21, 300, 225)
    a = math.radians(225)
    arrowhead(d, 32 + math.cos(a) * 21, 34 + math.sin(a) * 21, 315, 15)
    circle(d, 32, 34, 4)


def scale(d):
    rect(d, 8, 30, 34, 56, radius=2)
    for a, b in (((8, 8), (56, 8)), ((56, 8), (56, 56)), ((8, 8), (8, 22)), ((42, 56), (56, 56))):
        dashed(d, a, b, 6, 5, W - 6)
    line(d, [(30, 34), (48, 16)])
    arrowhead(d, 50, 14, 315, 14)


def local_space(d):
    # the axes turned with the model
    o = (22, 42)
    for angle, length in ((-20, 34), (-110, 30), (150, 18)):
        a = math.radians(angle)
        e = (o[0] + math.cos(a) * length, o[1] + math.sin(a) * length)
        line(d, [o, e], W - 2)
        arrowhead(d, e[0], e[1], angle, 11)
    circle(d, o[0], o[1], 5)


def ortho(d):
    # the plan seen from over it: a grid without perspective
    rect(d, 8, 8, 56, 56, outline=True, width=W - 2)
    for t in (24, 40):
        line(d, [(t, 8), (t, 56)], W - 8)
        line(d, [(8, t), (56, t)], W - 8)


def perspective(d):
    # the grid going away
    poly(d, [(20, 14), (44, 14), (58, 54), (6, 54)], outline=True, width=W - 2)
    line(d, [(28, 14), (24, 54)], W - 8)
    line(d, [(36, 14), (40, 54)], W - 8)
    line(d, [(15, 30), (49, 30)], W - 8)


def sculpt(d):
    poly(d, [(4, 56), (22, 26), (32, 38), (42, 22), (60, 56)])
    line(d, [(50, 18), (50, 4)], W - 4)
    arrowhead(d, 50, 3, 270, 11)


def smooth(d):
    pts = [(x, 40 - 12 * math.sin((x - 6) / 52 * math.pi)) for x in range(6, 59, 2)]
    line(d, pts)
    line(d, [(6, 54), (58, 54)], W - 6)
    circle(d, 32, 28, 14, outline=True, width=W - 8)


def chunks(d):
    for x, y in ((6, 6), (33, 6), (6, 33)):
        rect(d, x, y, x + 25, y + 25, radius=3)
    rect(d, 33, 33, 58, 58, outline=True, width=W - 6, radius=3)
    line(d, [(45.5, 39), (45.5, 52)], W - 8)
    line(d, [(39, 45.5), (52, 45.5)], W - 8)


def orthophoto(d):
    rect(d, 6, 10, 58, 54, outline=True, radius=4)
    poly(d, [(10, 50), (26, 28), (36, 40), (42, 34), (54, 50)])
    circle(d, 44, 21, 5)


def road(d):
    line(d, [(24, 8), (8, 56)])
    line(d, [(40, 8), (56, 56)])
    dashed(d, (32, 8), (32, 56), 8, 6, W - 4)


def place(d):
    # a pin standing on the place
    poly(d, [(32, 58), (18, 34), (46, 34)])
    circle(d, 32, 26, 15)


def lanes(d):
    for x in (14, 50):
        line(d, [(x, 6), (x, 58)], W - 4)
    dashed(d, (32, 6), (32, 58), 7, 6, W - 6)
    line(d, [(23, 52), (23, 22)], W - 6)
    arrowhead(d, 23, 18, 270, 10)
    line(d, [(41, 12), (41, 42)], W - 6)
    arrowhead(d, 41, 46, 90, 10)


def lay_track(d):
    # two rails on sleepers, going up to the right
    for t in range(0, 6):
        x, y = 10 + t * 9, 54 - t * 9
        line(d, [(x - 8, y - 8), (x + 8, y + 8)], W - 8)
    line(d, [(4, 50), (50, 4)], W - 4)
    line(d, [(14, 60), (60, 14)], W - 4)


def switch(d):
    line(d, [(18, 60), (18, 4)], W - 2)
    line(d, [(34, 60), (34, 4)], W - 2)
    pts = [(18 + 30 * (1 - math.cos(t / 20 * math.pi / 2)), 52 - t * 2.4) for t in range(0, 21)]
    line(d, pts, W - 2)
    pts = [(34 + 22 * (1 - math.cos(t / 20 * math.pi / 2)), 60 - t * 2.4) for t in range(0, 21)]
    line(d, pts, W - 2)


def straight(d):
    line(d, [(12, 52), (52, 12)])
    rect(d, 4, 44, 20, 60, radius=2)
    rect(d, 44, 4, 60, 20, radius=2)


def curve(d):
    arc(d, 56, 56, 44, 180, 270)
    dashed(d, (56, 56), (25, 25), 5, 4, W - 8)
    circle(d, 12, 56, 6)
    circle(d, 56, 12, 6)
    circle(d, 25, 25, 6)


def signal(d):
    line(d, [(32, 34), (32, 60)], W - 2)
    line(d, [(20, 60), (44, 60)], W - 2)
    rect(d, 20, 4, 44, 38, radius=10)


def objects(d):
    # a post by the track with a board on it
    line(d, [(24, 30), (24, 60)], W - 2)
    rect(d, 10, 6, 38, 30, radius=3)
    line(d, [(42, 60), (60, 60)], W - 6)
    line(d, [(48, 52), (60, 52)], W - 6)


def vehicle(d):
    poly(d, [(4, 22), (50, 22), (60, 32), (60, 46), (4, 46)])
    circle(d, 16, 52, 6)
    circle(d, 46, 52, 6)
    line(d, [(4, 58), (60, 58)], W - 8)


def profile(d):
    pts = [(6, 46), (22, 30), (38, 36), (58, 14)]
    line(d, pts)
    for q in pts:
        circle(d, q[0], q[1], 5)
    line(d, [(6, 58), (58, 58)], W - 8)


def speed(d):
    arc(d, 32, 40, 24, 180, 360)
    for a in (200, 240, 280, 320):
        r = math.radians(a)
        line(d, [(32 + math.cos(r) * 15, 40 + math.sin(r) * 15), (32 + math.cos(r) * 20, 40 + math.sin(r) * 20)], W - 8)
    line(d, [(32, 40), (46, 24)], W - 2)
    circle(d, 32, 40, 6)


def joints(d):
    line(d, [(4, 26), (26, 26)])
    line(d, [(38, 26), (60, 26)])
    line(d, [(4, 40), (26, 40)])
    line(d, [(38, 44), (60, 44)])
    rect(d, 28, 14, 36, 54, outline=True, width=W - 10, radius=2)


def infra(d):
    # a catenary mast with its arm and the wire hanging from it
    line(d, [(14, 60), (14, 6)], W + 2)
    line(d, [(14, 12), (54, 12)], W - 4)
    line(d, [(14, 26), (46, 12)], W - 8)
    line(d, [(44, 12), (44, 28)], W - 8)
    pts = [(x, 30 + 0.012 * (x - 36) ** 2) for x in range(14, 61, 2)]
    line(d, pts, W - 6)


def gauge(d):
    # the outline of the structure gauge over the rails
    line(d, [(12, 52), (12, 22), (22, 8), (42, 8), (52, 22), (52, 52)], W - 4)
    line(d, [(4, 56), (60, 56)], W - 6)
    for x in (24, 40):
        rect(d, x - 3, 48, x + 3, 56)


def turntable(d):
    # the pit with its bridge, and the tracks leading out of it
    circle(d, 32, 32, 20, outline=True, width=W - 4)
    line(d, [(18, 46), (46, 18)], W)
    for a in (-90, -30, 30):
        r = math.radians(a)
        line(d, [(32 + math.cos(r) * 24, 32 + math.sin(r) * 24), (32 + math.cos(r) * 31, 32 + math.sin(r) * 31)], W - 4)


def parallel(d):
    # a track and a second one beside it, with the spacing between them
    for x in (8, 22):
        line(d, [(x, 60), (x, 4)], W - 6)
    for x in (42, 56):
        dashed(d, (x, 60), (x, 4), 8, 6, W - 6)
    line(d, [(26, 32), (38, 32)], W - 8)
    arrowhead(d, 40, 32, 0, 10)


def station(d):
    # two tracks of a station with a crossover between them, and the insulated joints of its track circuits
    line(d, [(4, 22), (60, 22)], W - 6)
    line(d, [(4, 46), (60, 46)], W - 6)
    line(d, [(14, 46), (32, 22)], W - 6)
    line(d, [(46, 12), (46, 32)], W - 10)
    line(d, [(46, 36), (46, 56)], W - 10)


def kilometrage(d):
    # a hectometre post by the track with its digits, and the way the km rise along the track
    rect(d, 16, 4, 36, 40, outline=True, width=W - 6, radius=3)
    line(d, [(22, 15), (30, 15)], W - 8)
    line(d, [(22, 28), (30, 28)], W - 8)
    line(d, [(26, 40), (26, 48)], W - 6)
    line(d, [(4, 56), (48, 56)], W - 6)
    arrowhead(d, 54, 56, 0, 12)


def more(d):
    for x in (12, 32, 52):
        circle(d, x, 32, 6)


def catenary(d):
    # a lattice pole with a swinging cantilever, the wire under its end
    line(d, [(10, 60), (12, 6)], W - 8)
    line(d, [(22, 60), (20, 6)], W - 8)
    for y0 in (8, 26, 44):
        line(d, [(11, y0), (21, y0 + 16)], W - 12)
        line(d, [(21, y0), (11, y0 + 16)], W - 12)
    line(d, [(22, 12), (56, 12)], W - 8)
    line(d, [(22, 40), (54, 14)], W - 6)
    line(d, [(46, 20), (46, 36)], W - 10)
    line(d, [(30, 38), (62, 38)], W - 6)


# the fields of work of the editor, in the row over the toolbar


def work_surroundings(d):
    # a tree and a house by it
    poly(d, [(18, 4), (32, 30), (4, 30)])
    poly(d, [(18, 14), (34, 44), (2, 44)])
    line(d, [(18, 44), (18, 60)], W - 2)
    poly(d, [(36, 34), (49, 22), (62, 34)])
    rect(d, 39, 34, 59, 60)


def work_tracks(d):
    # the track going away, rails on sleepers
    line(d, [(8, 60), (26, 4)], W - 4)
    line(d, [(56, 60), (38, 4)], W - 4)
    for y, half in ((54, 28), (40, 22), (28, 17), (18, 13), (10, 10)):
        line(d, [(32 - half, y), (32 + half, y)], W - 8 if y > 20 else W - 10)


def work_roads(d):
    # a car seen from its side
    poly(d, [(4, 44), (4, 34), (14, 30), (22, 18), (44, 18), (52, 30), (60, 34), (60, 44)])
    circle(d, 17, 46, 8)
    circle(d, 47, 46, 8)


def work_terrain(d):
    # the mesh of the ground over a hill
    def at(u, v):
        # u across 0..1, v from the back (0) to the front (1)
        half = 18 + 12 * v
        x = 32 + (u - 0.5) * 2 * half
        hill = 18 * math.exp(-((u - 0.5) ** 2) / 0.07 - ((v - 0.35) ** 2) / 0.15)
        return (x, 24 + 34 * v - hill)
    steps = [i / 12 for i in range(13)]
    for v in (0.0, 0.33, 0.66, 1.0):
        line(d, [at(u, v) for u in steps], W - 6)
    for u in (0.0, 0.33, 0.66, 1.0):
        line(d, [at(u, v) for v in steps], W - 6)


def station_signals(d):
    # a signal and the sparkles of the automatic: the signals of a whole station placed at once
    line(d, [(22, 34), (22, 60)], W - 2)
    line(d, [(12, 60), (32, 60)], W - 2)
    rect(d, 12, 4, 32, 38, radius=9)
    poly(d, [(48, 6), (51, 15), (60, 18), (51, 21), (48, 30), (45, 21), (36, 18), (45, 15)])
    poly(d, [(50, 39), (52, 44), (57, 46), (52, 48), (50, 53), (48, 48), (43, 46), (48, 44)])


def line_block(d):
    # two block signals along the track of a line and the joint of the block section between them
    line(d, [(4, 54), (60, 54)], W - 6)
    for x in (16, 46):
        line(d, [(x, 24), (x, 54)], W - 6)
        circle(d, x, 16, 9)
    line(d, [(31, 44), (31, 62)], W - 10)


def hole(d):
    # a hill with the portal of a tunnel cut in it (the opening is in cutouts())
    poly(d, [(2, 58), (2, 40), (14, 22), (28, 12), (42, 16), (54, 30), (62, 42), (62, 58)])


def grass(d):
    # blades growing from the ground, leaning either way
    line(d, [(4, 58), (60, 58)], W - 8)
    for x, lean, height in ((10, -6, 30), (20, 4, 44), (31, -3, 52), (42, 7, 40), (53, -5, 30)):
        pts = [(x + lean * t * t, 56 - height * t) for t in (i / 10 for i in range(11))]
        line(d, pts, W - 8)


def work_catenary(d):
    # a pole with its cantilever and the span of the catenary going off from it: the messenger sagging, the droppers, the contact wire
    def sag(x):
        return 12 + 14 * (1 - ((x - 42) / 20.0) ** 2)
    line(d, [(8, 60), (8, 6)], W - 2)
    line(d, [(8, 12), (24, 12)], W - 8)
    line(d, [(8, 30), (24, 12)], W - 8)
    line(d, [(x, sag(x)) for x in range(22, 63, 2)], W - 8)
    for x in (30, 42, 54):
        line(d, [(x, sag(x)), (x, 36)], W - 12)
    line(d, [(22, 38), (62, 38)], W - 6)
    line(d, [(2, 60), (34, 60)], W - 8)


def gantry(d):
    # two lattice masts and the beam over the tracks, a drop with the wire under it
    for x in (8, 56):
        line(d, [(x, 60), (x, 8)], W - 2)
    rect(d, 8, 8, 56, 18, outline=True, width=W - 8)
    for x0 in (14, 26, 38):
        line(d, [(x0, 18), (x0 + 12, 8)], W - 12)
    line(d, [(32, 18), (32, 34)], W - 8)
    line(d, [(18, 40), (46, 40)], W - 6)


def wires(d):
    # one span: the messenger sagging between its points, the droppers and the contact wire under it
    def sag(x):
        return 10 + 20 * (1 - ((x - 32) / 28.0) ** 2)
    line(d, [(x, sag(x)) for x in range(4, 61, 2)], W - 6)
    for x in (14, 23, 32, 41, 50):
        line(d, [(x, sag(x)), (x, 46)], W - 12)
    line(d, [(4, 48), (60, 48)], W - 4)


def work_models(d):
    # a box seen from a corner: the outline and the three edges meeting in the near corner
    poly(d, [(32, 4), (58, 18), (58, 46), (32, 60), (6, 46), (6, 18)], outline=True, width=W - 6)
    line(d, [(6, 18), (32, 32), (58, 18)], W - 6)
    line(d, [(32, 32), (32, 60)], W - 6)


def light(d):
    # a bulb: the glass, the neck and the cap
    circle(d, 32, 24, 18)
    rect(d, 24, 40, 40, 48)
    rect(d, 27, 51, 37, 58, radius=2)


def pantograph(d):
    # the roof, the crossed arms of the frame and the head on top
    line(d, [(8, 58), (56, 58)], W - 6)
    line(d, [(18, 58), (42, 34), (24, 12)], W - 8)
    line(d, [(46, 58), (22, 34), (40, 12)], W - 8)
    line(d, [(8, 10), (56, 10)], W - 4)


def parts_tree(d):
    # a part and the parts under it, as a tree
    rect(d, 6, 6, 24, 20, radius=2)
    line(d, [(14, 20), (14, 50)], W - 10)
    line(d, [(14, 32), (30, 32)], W - 10)
    line(d, [(14, 50), (30, 50)], W - 10)
    rect(d, 32, 25, 58, 39, radius=2)
    rect(d, 32, 43, 58, 57, radius=2)


def animation(d):
    # play in a ring
    circle(d, 32, 32, 26, outline=True, width=W - 6)
    poly(d, [(25, 19), (25, 45), (47, 32)])


# the pages of the catenary with no icon of their own before (the user 2026-12-13), at the end so the other cells stay where they were

def semi_gantry(d):
    # one lattice mast with the beam reaching out from its top over the track, a drop with the wire under its end
    line(d, [(10, 60), (10, 8)], W - 2)
    rect(d, 10, 8, 58, 18, outline=True, width=W - 8)
    for x0 in (16, 28, 40):
        line(d, [(x0, 18), (x0 + 12, 8)], W - 12)
    line(d, [(44, 18), (44, 34)], W - 8)
    line(d, [(30, 40), (60, 40)], W - 6)


def anchor(d):
    # a pole, the wire running off to the pulley on it and the stack of weights hanging under the pulley
    line(d, [(12, 60), (12, 4)], W - 2)
    line(d, [(62, 14), (30, 14)], W - 8)
    circle(d, 26, 18, 8, outline=True, width=W - 8)
    line(d, [(20, 22), (20, 32)], W - 10)
    for y in (34, 42, 50):
        rect(d, 13, y, 27, y + 6, radius=1)
    line(d, [(4, 60), (28, 60)], W - 8)


def earthing(d):
    # the earthing rope over the tops of two poles, and the earth under the near one
    line(d, [(14, 46), (14, 12)], W - 4)
    line(d, [(50, 46), (50, 12)], W - 4)
    line(d, [(2, 12), (62, 12)], W - 8)
    line(d, [(4, 48), (24, 48)], W - 6)
    line(d, [(8, 55), (20, 55)], W - 8)
    line(d, [(11, 61), (17, 61)], W - 10)
    line(d, [(40, 48), (60, 48)], W - 6)


def power(d):
    # a lightning bolt
    poly(d, [(38, 2), (12, 36), (30, 36), (22, 62), (52, 24), (34, 24), (44, 2)])


ICONS = [select, insert, brush, area_fill, copy_to_bank, translate, rotate, scale,
         local_space, ortho, perspective, sculpt, smooth, chunks, orthophoto, road,
         place, lanes, lay_track, switch, straight, curve, signal, objects,
         vehicle, profile, speed, joints, infra, gauge, turntable, parallel, station, kilometrage, more, work_surroundings,
         work_tracks, work_roads, work_terrain, station_signals, line_block, hole, grass, catenary,
         work_catenary, gantry, wires, work_models, light, pantograph, parts_tree, animation,
         semi_gantry, anchor, earthing, power]


# the commands of the editor (editor/editorCommands.hpp), each its own picture


def help(d):
    circle(d, 32, 32, 26, outline=True, width=W - 6)
    arc(d, 32, 24, 10, 180, 30, W - 6)
    line(d, [(40, 30), (32, 36), (32, 40)], W - 6)
    circle(d, 32, 49, 4)


def log(d):
    # a page with the lines written on it
    rect(d, 12, 4, 52, 60, outline=True, width=W - 6, radius=3)
    for y in (16, 26, 36, 46):
        line(d, [(20, y), (44 if y != 46 else 34, y)], W - 8)


def quit(d):
    # the power sign
    arc(d, 32, 34, 22, 300, 240, W - 4)
    line(d, [(32, 6), (32, 32)], W - 4)


def leave_editor(d):
    # a door standing open in its frame
    line(d, [(10, 58), (10, 6), (50, 6), (50, 58)], W - 8)
    poly(d, [(10, 6), (34, 14), (34, 62), (10, 58)])
    line(d, [(4, 58), (60, 58)], W - 8)


def minimap(d):
    # a folded map with a pin
    line(d, [(4, 14), (22, 6), (42, 14), (60, 6), (60, 50), (42, 58), (22, 50), (4, 58), (4, 14)], W - 8)
    line(d, [(22, 6), (22, 50)], W - 10)
    line(d, [(42, 14), (42, 58)], W - 10)
    circle(d, 32, 30, 6)


def export_dump(d):
    # a page and the arrow taking it out
    line(d, [(40, 22), (40, 6), (6, 6), (6, 58), (40, 58), (40, 44)], W - 6)
    line(d, [(18, 33), (52, 33)], W - 4)
    arrowhead(d, 57, 33, 0, 14)


def debug_mode(d):
    # a bug
    poly(d, [(32, 18), (44, 24), (46, 40), (40, 54), (32, 58), (24, 54), (18, 40), (20, 24)])
    circle(d, 32, 14, 7)
    for y, dx in ((28, 14), (40, 16), (52, 12)):
        line(d, [(32 - dx - 2, y - 4), (20, y)], W - 10)
        line(d, [(32 + dx + 2, y - 4), (44, y)], W - 10)


def save(d):
    # the floppy disk
    poly(d, [(6, 6), (48, 6), (58, 16), (58, 58), (6, 58)], outline=True, width=W - 6)
    rect(d, 16, 6, 42, 22, outline=True, width=W - 8)
    rect(d, 16, 36, 48, 58, outline=True, width=W - 8)


def undo(d):
    arc(d, 34, 36, 18, 200, 90, W - 4)
    arrowhead(d, 14, 26, 270, 14)


def redo(d):
    arc(d, 30, 36, 18, 90, 340, W - 4)
    arrowhead(d, 50, 26, 270, 14)


def copy(d):
    rect(d, 6, 6, 38, 42, outline=True, width=W - 6, radius=3)
    rect(d, 24, 22, 58, 58, radius=3)


def paste(d):
    # the clipboard
    rect(d, 10, 10, 54, 60, outline=True, width=W - 6, radius=4)
    rect(d, 22, 4, 42, 16, radius=3)
    for y in (30, 42):
        line(d, [(20, y), (44, y)], W - 8)


def delete_selection(d):
    # the bin
    line(d, [(8, 14), (56, 14)], W - 4)
    line(d, [(24, 14), (26, 6), (38, 6), (40, 14)], W - 8)
    poly(d, [(14, 20), (50, 20), (46, 60), (18, 60)], outline=True, width=W - 6)
    for x in (26, 38):
        line(d, [(x, 28), (x, 52)], W - 10)


def group(d):
    # two shapes in one dashed frame
    for a, b in (((4, 4), (60, 4)), ((60, 4), (60, 60)), ((60, 60), (4, 60)), ((4, 60), (4, 4))):
        dashed(d, a, b, 7, 5, W - 10)
    rect(d, 14, 14, 30, 30, radius=2)
    circle(d, 42, 42, 9)


def ungroup(d):
    # the two shapes going apart
    rect(d, 4, 4, 22, 22, radius=2)
    circle(d, 50, 50, 10)
    line(d, [(26, 26), (38, 38)], W - 8)
    arrowhead(d, 22, 22, 225, 12)
    arrowhead(d, 42, 42, 45, 12)


def fly_to(d):
    # the arrow flying into the middle of a target
    circle(d, 40, 40, 18, outline=True, width=W - 8)
    circle(d, 40, 40, 6)
    line(d, [(6, 6), (30, 30)], W - 6)
    arrowhead(d, 33, 33, 45, 14)


def drop_to_ground(d):
    rect(d, 20, 4, 44, 24, radius=2)
    line(d, [(32, 28), (32, 44)], W - 6)
    arrowhead(d, 32, 48, 90, 14)
    line(d, [(4, 58), (60, 58)], W - 4)


def docks(d):
    # the window with the panels docked at its sides
    rect(d, 4, 6, 60, 58, outline=True, width=W - 8, radius=3)
    rect(d, 4, 6, 18, 58, radius=2)
    rect(d, 46, 6, 60, 58, radius=2)


def ride(d):
    # the eye riding over the rails going away
    line(d, [(10, 62), (28, 34)], W - 6)
    line(d, [(54, 62), (36, 34)], W - 6)
    line(d, [(18, 50), (46, 50)], W - 10)
    poly(d, [(8, 16), (32, 4), (56, 16), (32, 28)], outline=True, width=W - 8)
    circle(d, 32, 16, 6)


def download_first(d):
    # the cloud and the arrow down out of it, the first of the queue
    arc(d, 22, 22, 12, 150, 300, W - 8)
    arc(d, 38, 18, 14, 200, 340, W - 8)
    arc(d, 48, 28, 8, 270, 90, W - 8)
    line(d, [(12, 34), (48, 34)], W - 8)
    line(d, [(32, 24), (32, 50)], W - 4)
    arrowhead(d, 32, 54, 90, 14)
    line(d, [(10, 60), (54, 60)], W - 6)


def screenshot(d):
    # the camera
    rect(d, 4, 16, 60, 56, outline=True, width=W - 6, radius=6)
    rect(d, 20, 8, 38, 16, radius=2)
    circle(d, 32, 36, 11, outline=True, width=W - 6)


def new_scenery(d):
    line(d, [(36, 6), (8, 6), (8, 58), (48, 58), (48, 18), (36, 6), (36, 18), (48, 18)], W - 8)
    line(d, [(28, 28), (28, 48)], W - 6)
    line(d, [(18, 38), (38, 38)], W - 6)


def open_scenery(d):
    # the folder
    poly(d, [(4, 12), (24, 12), (30, 18), (58, 18), (58, 56), (4, 56)], outline=True, width=W - 6)
    poly(d, [(4, 56), (14, 30), (62, 30), (56, 56)])


def tutorial(d):
    # an open book
    poly(d, [(32, 16), (6, 8), (6, 52), (32, 60)], outline=True, width=W - 8)
    poly(d, [(32, 16), (58, 8), (58, 52), (32, 60)], outline=True, width=W - 8)
    for y in (24, 34):
        line(d, [(12, y), (24, y + 3)], W - 12)
        line(d, [(40, y + 3), (52, y)], W - 12)


def settings(d):
    # the gear
    for i in range(8):
        a = math.radians(i * 45)
        line(d, [(32 + math.cos(a) * 18, 32 + math.sin(a) * 18), (32 + math.cos(a) * 27, 32 + math.sin(a) * 27)], W + 2)
    circle(d, 32, 32, 19)


def history(d):
    # the clock with the arrow going back round it
    arc(d, 32, 32, 24, 230, 180, W - 6)
    arrowhead(d, 9, 28, 270, 13)
    line(d, [(32, 18), (32, 32), (42, 40)], W - 6)


def weather(d):
    # the sun behind a cloud
    circle(d, 22, 20, 12)
    for i in range(6):
        a = math.radians(150 + i * 40)
        line(d, [(22 + math.cos(a) * 16, 20 + math.sin(a) * 16), (22 + math.cos(a) * 21, 20 + math.sin(a) * 21)], W - 8)
    poly(d, [(14, 56), (8, 48), (14, 38), (24, 36), (32, 28), (46, 28), (54, 38), (60, 46), (56, 56)])


def layers(d):
    for y in (36, 24, 12):
        poly(d, [(6, y + 8), (32, y - 4), (58, y + 8), (32, y + 20)], outline=True, width=W - 8)


def scene(d):
    # the tree of the objects
    line(d, [(10, 8), (10, 52)], W - 8)
    for y in (22, 38, 52):
        line(d, [(10, y), (22, y)], W - 8)
        rect(d, 26, y - 6, 58, y + 6, radius=3)
    rect(d, 4, 2, 18, 12, radius=2)


def node_bank(d):
    # boxes standing on a shelf
    line(d, [(2, 58), (62, 58)], W - 6)
    line(d, [(2, 32), (62, 32)], W - 6)
    rect(d, 8, 38, 24, 54, radius=2)
    rect(d, 30, 40, 44, 54, radius=2)
    rect(d, 48, 36, 58, 54, radius=2)
    rect(d, 10, 12, 30, 28, radius=2)
    rect(d, 38, 16, 54, 28, radius=2)


def model_sets(d):
    # trees of three kinds, one of them picked at random
    for x, h in ((12, 26), (32, 38), (52, 30)):
        poly(d, [(x, 58 - h - 10), (x + 9, 54 - 8), (x - 9, 54 - 8)])
        line(d, [(x, 50), (x, 60)], W - 8)


def include_database(d):
    # the cylinder of a database: its top, and the rims of its layers
    def ellipse_arc(y, start, end):
        d.arc((p(8, y - 8), p(56, y + 8)), start, end, fill=255, width=W - 8)
    ellipse_arc(12, 0, 360)
    ellipse_arc(32, 0, 180)
    ellipse_arc(50, 0, 180)
    line(d, [(8, 12), (8, 50)], W - 8)
    line(d, [(56, 12), (56, 50)], W - 8)


def memory_cells(d):
    # a chip with its pins
    rect(d, 14, 14, 50, 50, outline=True, width=W - 6, radius=3)
    for t in (22, 32, 42):
        line(d, [(t, 4), (t, 12)], W - 10)
        line(d, [(t, 52), (t, 60)], W - 10)
        line(d, [(4, t), (12, t)], W - 10)
        line(d, [(52, t), (60, t)], W - 10)
    rect(d, 24, 24, 40, 40, radius=2)


def reset_layout(d):
    # the window and the arrow turning it back
    rect(d, 4, 6, 40, 40, outline=True, width=W - 8, radius=3)
    line(d, [(4, 16), (40, 16)], W - 10)
    arc(d, 42, 44, 16, 120, 30, W - 6)
    arrowhead(d, 56, 52, 90, 12)


def tool_options(d):
    # three sliders
    for y, knob in ((14, 40), (32, 20), (50, 46)):
        line(d, [(6, y), (58, y)], W - 10)
        circle(d, knob, y, 7)


def inspector(d):
    # i in a circle
    circle(d, 32, 32, 26, outline=True, width=W - 6)
    circle(d, 32, 18, 4)
    line(d, [(32, 28), (32, 48)], W - 2)


def track_labels(d):
    # a label tied on
    poly(d, [(4, 32), (20, 12), (60, 12), (60, 52), (20, 52)], outline=True, width=W - 6)
    circle(d, 20, 32, 5)
    line(d, [(32, 26), (50, 26)], W - 10)
    line(d, [(32, 38), (46, 38)], W - 10)


def cursor_capture(d):
    # the cursor in a frame being recorded
    rect(d, 4, 8, 60, 56, outline=True, width=W - 10, radius=4)
    poly(d, [(20, 18), (20, 46), (27, 39), (32, 50), (37, 48), (32, 37), (42, 37)])
    circle(d, 50, 18, 5)


def track_colours(d):
    # a palette
    poly(d, [(32, 4), (52, 10), (60, 28), (56, 46), (42, 58), (24, 58), (12, 50), (16, 40), (8, 32), (10, 16)])


def ortho_tracks(d):
    # two tracks seen from straight above, in the frame of the top view
    rect(d, 4, 4, 60, 60, outline=True, width=W - 10, radius=3)
    for x in (18, 26, 38, 46):
        line(d, [(x, 10), (x, 54)], W - 12)
    for y in (16, 28, 40, 52):
        line(d, [(14, y), (30, y)], W - 14)


def ascii_names(d):
    # A with a mark over it
    line(d, [(10, 58), (28, 18), (46, 58)], W - 4)
    line(d, [(18, 44), (38, 44)], W - 6)
    line(d, [(44, 4), (54, 12)], W - 6)
    poly(d, [(44, 60), (52, 52), (60, 60)])


def logging(d):
    # a page with a pen writing on it
    rect(d, 4, 8, 40, 60, outline=True, width=W - 8, radius=3)
    for y in (20, 30, 40):
        line(d, [(12, y), (30, y)], W - 10)
    line(d, [(60, 8), (34, 46)], W)
    poly(d, [(30, 40), (38, 46), (30, 54)])


def drop_instances(d):
    # boxes of one model, each put down onto the ground
    for x in (12, 32, 52):
        rect(d, x - 7, 4, x + 7, 18, radius=2)
        line(d, [(x, 24), (x, 38)], W - 10)
        arrowhead(d, x, 42, 90, 11)
    line(d, [(2, 56), (62, 56)], W - 4)


def orthophoto_settings(d):
    # the photo and a slider of its settings
    rect(d, 4, 4, 52, 40, outline=True, width=W - 8, radius=3)
    poly(d, [(8, 36), (22, 18), (34, 30), (40, 24), (48, 36)])
    line(d, [(6, 54), (58, 54)], W - 10)
    circle(d, 40, 54, 7)


def bend_along(d):
    # the posts of a fence standing along a curve
    arc(d, 60, 64, 48, 180, 270, W - 8)
    for a in (190, 215, 240, 262):
        r = math.radians(a)
        x, y = 60 + math.cos(r) * 48, 64 + math.sin(r) * 48
        line(d, [(x, y), (x, y - 14)], W - 6)


def find_track(d):
    # the magnifying glass
    circle(d, 26, 26, 17, outline=True, width=W - 4)
    line(d, [(38, 38), (58, 58)], W + 2)


def tape_measure(d):
    # a ruler with its marks
    rect(d, 2, 22, 62, 44, outline=True, width=W - 8, radius=2)
    for x, h in ((10, 10), (18, 6), (26, 10), (34, 6), (42, 10), (50, 6)):
        line(d, [(x, 24), (x, 24 + h)], W - 12)


def throw_switch(d):
    # the switch and the arrow of its blades going over
    line(d, [(4, 58), (4, 32)], W - 8)
    line(d, [(4, 32), (4, 6)], W - 8)
    line(d, [(4, 36), (24, 10)], W - 8)
    arc(d, 30, 34, 18, 300, 60, W - 6)
    arrowhead(d, 40, 50, 135, 12)
    arrowhead(d, 40, 18, 225, 12)


def split(d):
    # the scissors
    circle(d, 14, 48, 9, outline=True, width=W - 8)
    circle(d, 14, 16, 9, outline=True, width=W - 8)
    line(d, [(21, 42), (60, 10)], W - 6)
    line(d, [(21, 22), (60, 54)], W - 6)


def take_properties(d):
    # the dropper
    line(d, [(10, 54), (36, 28)], W - 6)
    poly(d, [(32, 20), (44, 32), (38, 38), (26, 26)])
    rect(d, 40, 6, 58, 24, radius=6)
    circle(d, 8, 56, 4)


def paste_properties(d):
    # the paint roller
    rect(d, 4, 6, 50, 22, radius=4)
    line(d, [(50, 14), (58, 14), (58, 32), (32, 32), (32, 42)], W - 6)
    rect(d, 26, 42, 38, 62, radius=3)


def ride_way(d):
    # the way forking and the arrow choosing one
    line(d, [(32, 62), (32, 36)], W - 4)
    line(d, [(32, 36), (12, 10)], W - 8)
    line(d, [(32, 36), (52, 10)], W - 4)
    arrowhead(d, 54, 8, 300, 14)


def no_gizmo(d):
    # the gizmo hidden: its arrows struck through
    line(d, [(32, 14), (32, 50)], W - 8)
    line(d, [(14, 32), (50, 32)], W - 8)
    circle(d, 32, 32, 27, outline=True, width=W - 8)
    line(d, [(13, 13), (51, 51)], W - 4)


def chain_continue(d):
    # links of a chain and the arrow it goes on along
    for x in (6, 22):
        rect(d, x, 22, x + 22, 40, outline=True, width=W - 8, radius=8)
    line(d, [(46, 31), (56, 31)], W - 6)
    arrowhead(d, 60, 31, 0, 12)


def cantilever_swap(d):
    # a short and a long arm and the arrows swapping them
    line(d, [(6, 6), (6, 58)], W - 4)
    line(d, [(6, 16), (30, 16)], W - 6)
    line(d, [(6, 48), (54, 48)], W - 6)
    line(d, [(44, 12), (44, 38)], W - 10)
    arrowhead(d, 44, 40, 90, 11)
    line(d, [(56, 40), (56, 14)], W - 10)
    arrowhead(d, 56, 12, 270, 11)


def span_step(d):
    # two poles and the span measured between them
    for x in (8, 56):
        line(d, [(x, 4), (x, 60)], W - 4)
    line(d, [(16, 32), (48, 32)], W - 8)
    arrowhead(d, 14, 32, 180, 12)
    arrowhead(d, 50, 32, 0, 12)


def road_profile(d):
    # the road going over a hill, its grade line drawn above
    line(d, [(4, 54), (20, 54), (40, 30), (60, 30)], W - 6)
    dashed(d, (4, 44), (20, 44), 5, 4, W - 12)
    dashed(d, (22, 42), (38, 22), 5, 4, W - 12)
    for x, y in ((20, 54), (40, 30)):
        circle(d, x, y, 6)


def road_split(d):
    # a road and the cut across it
    line(d, [(4, 18), (26, 18)], W - 6)
    line(d, [(4, 46), (26, 46)], W - 6)
    line(d, [(38, 18), (60, 18)], W - 6)
    line(d, [(38, 46), (60, 46)], W - 6)
    dashed(d, (6, 32), (24, 32), 6, 5, W - 12)
    dashed(d, (40, 32), (58, 32), 6, 5, W - 12)
    line(d, [(32, 4), (32, 60)], W - 8)


def track_presets(d):
    # cards of a set, one behind another, a piece of track on the front one
    line(d, [(14, 10), (54, 10), (54, 44)], W - 8)
    rect(d, 6, 18, 46, 58, outline=True, width=W - 6, radius=6)
    for y in (28, 38, 48):
        line(d, [(14, y), (38, y)], W - 12)
    line(d, [(20, 24), (20, 52)], W - 10)
    line(d, [(32, 24), (32, 52)], W - 10)


def terrain_paint(d):
    # a paint roller: the roller, its frame and handle, a painted strip under it
    rect(d, 8, 6, 50, 22, radius=5)
    line(d, [(50, 14), (58, 14), (58, 30), (32, 30), (32, 40)], W - 8)
    rect(d, 27, 38, 37, 58, radius=3)
    line(d, [(6, 52), (20, 52)], W - 4)


def terrain_level(d):
    # rough ground on the left led down to a flat target line on the right
    line(d, [(4, 40), (12, 28), (20, 36), (28, 24)], W - 8)
    line(d, [(28, 46), (60, 46)], W - 6)
    line(d, [(4, 56), (60, 56)], W - 10)
    line(d, [(44, 10), (44, 30)], W - 8)
    arrowhead(d, 44, 34, 90, 11)


def terrain_water(d):
    # a drop over two waves
    poly(d, [(32, 4), (42, 22), (22, 22)])
    circle(d, 32, 25, 10)
    for y in (44, 56):
        pts = [(4 + i * 4, y + 4 * math.sin(i * 0.9)) for i in range(15)]
        line(d, pts, W - 8)


def terrain_fill(d):
    # an outlined area with stripes across it
    poly(d, [(6, 18), (40, 6), (58, 30), (46, 58), (12, 50)], outline=True, width=W - 8)
    for x in (18, 30, 42):
        line(d, [(x, 16), (x - 8, 48)], W - 12)


def terrain_fields(d):
    # a field seen at a slant: its outline and the furrows along it
    poly(d, [(4, 54), (18, 14), (60, 14), (46, 54)], outline=True, width=W - 8)
    for t in (0.25, 0.5, 0.75):
        line(d, [(4 + 42 * t, 54), (18 + 42 * t, 14)], W - 12)


def terrain_restore(d):
    # an arrow turning back over the ground as the tracks shape it, the touch-up over it dashed
    line(d, [(4, 52), (24, 52), (32, 46), (40, 52), (60, 52)], W - 8)
    dashed(d, (24, 52), (32, 40), width=W - 12)
    dashed(d, (32, 40), (40, 52), width=W - 12)
    arc(d, 32, 22, 14, 200, 470, W - 8)
    arrowhead(d, 32 + 14 * math.cos(math.radians(200)), 22 + 14 * math.sin(math.radians(200)), 110, 12)


def wireframe(d):
    # a box drawn as its edges only, the hidden ones too
    poly(d, [(8, 22), (40, 22), (40, 56), (8, 56)], outline=True, width=W - 8)
    poly(d, [(24, 8), (56, 8), (56, 42), (24, 42)], outline=True, width=W - 10)
    for a, b in (((8, 22), (24, 8)), ((40, 22), (56, 8)), ((40, 56), (56, 42)), ((8, 56), (24, 42))):
        line(d, [a, b], W - 10)
    line(d, [(8, 56), (40, 22)], W - 12)



def work_power(d):
    # a bolt of lightning: the power lines as a field of work
    poly(d, [(38, 2), (12, 36), (30, 36), (22, 62), (52, 24), (34, 24), (44, 2)])


def work_geotools(d):
    # a folded map with a pin over it
    poly(d, [(4, 24), (20, 18), (20, 56), (4, 62)], outline=True, width=W - 8)
    line(d, [(20, 18), (26, 20)], W - 8)
    line(d, [(20, 56), (44, 62), (60, 56), (60, 34)], W - 8)
    line(d, [(44, 62), (44, 42)], W - 8)
    circle(d, 42, 14, 12)
    poly(d, [(31, 19), (53, 19), (42, 38)])


def map_layers(d):
    # sheets of a map one over another
    poly(d, [(32, 4), (60, 18), (32, 32), (4, 18)])
    line(d, [(4, 32), (32, 46), (60, 32)], W - 6)
    line(d, [(4, 46), (32, 60), (60, 46)], W - 6)


def map_insert(d):
    # a sheet of the map with an arrow down to the ground
    poly(d, [(6, 6), (58, 6), (58, 26), (6, 26)], outline=True, width=W - 8)
    line(d, [(32, 16), (32, 44)], W - 2)
    poly(d, [(18, 36), (46, 36), (32, 54)])
    line(d, [(6, 60), (58, 60)], W - 6)


def field_photos(d):
    # a photo on a pin
    poly(d, [(6, 4), (58, 4), (58, 42), (6, 42)], outline=True, width=W - 6)
    poly(d, [(12, 38), (26, 18), (36, 30), (42, 24), (54, 38)])
    circle(d, 46, 14, 4)
    poly(d, [(22, 44), (42, 44), (32, 62)])


def green_strips(d):
    # a track with the grass standing beside it
    line(d, [(8, 4), (8, 60)], W - 6)
    line(d, [(24, 4), (24, 60)], W - 6)
    for y in (12, 26, 40, 54):
        line(d, [(4, y), (28, y)], W - 8)
    for y in (26, 58):
        line(d, [(46, y), (36, y - 16)], W - 8)
        line(d, [(48, y), (48, y - 22)], W - 8)
        line(d, [(50, y), (60, y - 16)], W - 8)


def power_low(d):
    # a low voltage line: a pole with the bundle hung on its bracket, sagging off to both sides
    line(d, [(32, 60), (32, 6)], W - 2)
    line(d, [(32, 14), (40, 14)], W - 10)
    line(d, [(2, 30), (14, 24), (28, 18), (40, 16)], W - 8)
    line(d, [(40, 16), (50, 20), (62, 28)], W - 8)
    line(d, [(22, 60), (42, 60)], W - 8)


def power_medium(d):
    # a medium voltage line: a pole with a crossarm and the three insulators on it
    line(d, [(32, 60), (32, 6)], W - 2)
    line(d, [(8, 16), (56, 16)], W - 6)
    for x in (10, 32, 54):
        line(d, [(x, 16), (x, 6)], W - 8)
    line(d, [(32, 28), (18, 16)], W - 12)
    line(d, [(32, 28), (46, 16)], W - 12)
    line(d, [(22, 60), (42, 60)], W - 8)


def power_high(d):
    # a high voltage line: a lattice tower narrowing upwards, two arms with the strings of insulators hanging from them
    def leg(y, left):
        t = (62 - y) / 56.0
        return 14 + 12 * t if left else 50 - 12 * t
    line(d, [(14, 62), (26, 6)], W - 6)
    line(d, [(50, 62), (38, 6)], W - 6)
    for y0, y1 in ((60, 44), (44, 30), (30, 18)):
        line(d, [(leg(y0, True), y0), (leg(y1, False), y1)], W - 12)
        line(d, [(leg(y0, False), y0), (leg(y1, True), y1)], W - 12)
    line(d, [(4, 20), (60, 20)], W - 8)
    line(d, [(10, 34), (54, 34)], W - 8)
    for x, y in ((6, 20), (58, 20), (12, 34), (52, 34)):
        line(d, [(x, y), (x, y + 8)], W - 12)


def power_pole(d):
    # a pole standing on the ground, a plus beside it: a pole put down
    poly(d, [(18, 58), (22, 6), (30, 6), (34, 58)])
    line(d, [(26, 14), (40, 14)], W - 10)
    line(d, [(6, 60), (46, 60)], W - 8)
    line(d, [(52, 34), (52, 54)], W - 8)
    line(d, [(42, 44), (62, 44)], W - 8)


def power_wire(d):
    # a conductor sagging between the tops of two poles
    def sag(x):
        return 14 + 18 * (1 - ((x - 32) / 22.0) ** 2)
    for x in (8, 56):
        line(d, [(x, 60), (x, 10)], W - 4)
    line(d, [(x, sag(x)) for x in range(10, 55, 2)], W - 6)
    circle(d, 10, 14, 5)
    circle(d, 54, 14, 5)


def save_version(d):
    # the floppy disk with a clock: a save with its time stamp, a version in the changelog
    poly(d, [(4, 4), (36, 4), (44, 12), (44, 30), (30, 30), (30, 44), (4, 44)], outline=True, width=W - 8)
    rect(d, 12, 4, 30, 16, outline=True, width=W - 10)
    circle(d, 46, 46, 15, outline=True, width=W - 8)
    line(d, [(46, 46), (46, 37)], W - 12)
    line(d, [(46, 46), (53, 49)], W - 12)


def repository(d):
    # a graph of commits: the line of the versions with a branch joining it, the files of the scenery in a repository
    line(d, [(18, 14), (18, 50)], W - 8)
    line(d, [(46, 18), (46, 26), (18, 42)], W - 8)
    circle(d, 18, 12, 8)
    circle(d, 18, 52, 8)
    circle(d, 46, 16, 8)


def context_card(d):
    # a card of two columns by the cursor which opened it
    rect(d, 22, 6, 60, 46, outline=True, width=W - 8, radius=4)
    line(d, [(41, 8), (41, 44)], W - 10)
    line(d, [(28, 18), (35, 18)], W - 10)
    line(d, [(28, 28), (35, 28)], W - 10)
    line(d, [(47, 18), (54, 18)], W - 10)
    poly(d, [(4, 30), (4, 58), (11, 51), (16, 62), (21, 60), (16, 49), (26, 49)])


def norms(d):
    # a curve of the track and a set square: its geometry measured against the norms
    arc(d, 60, 60, 46, 180, 270)
    poly(d, [(8, 34), (8, 58), (32, 58)], outline=True, width=W - 6)


def project_setup(d):
    # a sheet with its values set: lines with a slider on each
    rect(d, 10, 4, 54, 60, outline=True, width=W - 6, radius=3)
    for y, x in ((18, 26), (32, 38), (46, 22)):
        line(d, [(18, y), (46, y)], W - 10)
        circle(d, x, y, 5)


COMMAND_ICONS = [help, log, quit, leave_editor, minimap, export_dump, debug_mode, save, undo, redo, copy, paste,
                 delete_selection, group, ungroup, fly_to, drop_to_ground, docks, ride, download_first, screenshot,
                 new_scenery, open_scenery, tutorial, settings, history, weather, layers, scene, node_bank, model_sets,
                 include_database, memory_cells, reset_layout, tool_options, inspector, track_labels, cursor_capture,
                 track_colours, ortho_tracks, ascii_names, logging, drop_instances, orthophoto_settings, bend_along,
                 find_track, tape_measure, throw_switch, split, take_properties, paste_properties, ride_way, no_gizmo,
                 chain_continue, cantilever_swap, span_step, road_profile, road_split,
                 track_presets, terrain_paint, terrain_level, terrain_water, terrain_fill, terrain_fields, terrain_restore, wireframe,
                 work_power, power_low, power_medium, power_high, power_pole, power_wire, save_version, repository, context_card,
                 norms, project_setup,
                 work_geotools, map_layers, map_insert, field_photos, green_strips]
ICONS += COMMAND_ICONS


def cutouts(name, d):
    # the parts drawn in the colour of the ground: the plus of the insert, the hole of the pin, the lights of the signal
    if name == "insert":
        line(d, [(48, 8), (48, 20)], W - 8)
        line(d, [(42, 14), (54, 14)], W - 8)
    elif name == "place":
        circle(d, 32, 26, 6)
    elif name == "signal":
        circle(d, 32, 14, 5)
        circle(d, 32, 28, 5)
    elif name == "station_signals":
        circle(d, 22, 14, 5)
        circle(d, 22, 28, 5)
    elif name == "line_block":
        circle(d, 16, 16, 4)
        circle(d, 46, 16, 4)
    elif name == "vehicle":
        rect(d, 10, 27, 20, 35)
        rect(d, 26, 27, 36, 35)
        rect(d, 42, 27, 50, 35)
    elif name == "work_surroundings":
        # the door and the gap between the crowns of the tree
        rect(d, 46, 46, 52, 60)
        line(d, [(9, 31), (27, 31)], 8)
    elif name == "hole":
        # the opening of the portal, an arch on the ground
        poly(d, [(20, 60), (20, 42)] + [(32 + 12 * math.cos(math.radians(180 - a)), 42 - 12 * math.sin(math.radians(180 - a))) for a in range(0, 181, 10)] + [(44, 60)])
    elif name == "track_colours":
        for x, y in ((22, 18), (40, 16), (50, 32), (24, 40)):
            circle(d, x, y, 5)
        circle(d, 40, 46, 6)
    elif name == "screenshot":
        circle(d, 32, 36, 4)
    elif name == "settings":
        circle(d, 32, 32, 8)
    elif name == "debug_mode":
        line(d, [(32, 22), (32, 56)], 6)
    elif name == "work_roads":
        # the windows, and the gaps around the wheels
        poly(d, [(25, 22), (31, 22), (31, 30), (19, 30)])
        poly(d, [(35, 22), (42, 22), (47, 30), (35, 30)])
        circle(d, 17, 46, 11, outline=True, width=12)
        circle(d, 47, 46, 11, outline=True, width=12)
        circle(d, 17, 46, 3)
        circle(d, 47, 46, 3)


def main():
    rows = (len(ICONS) + COLUMNS - 1) // COLUMNS
    atlas = Image.new("RGBA", (COLUMNS * CELL, rows * CELL), (255, 255, 255, 0))
    for index, draw in enumerate(ICONS):
        mask = Image.new("L", (S, S), 0)
        d = ImageDraw.Draw(mask)
        draw(d)
        holes = Image.new("L", (S, S), 0)
        cutouts(draw.__name__, ImageDraw.Draw(holes))
        mask.paste(0, (0, 0), holes)
        mask = mask.resize((CELL, CELL), Image.LANCZOS)
        icon = Image.new("RGBA", (CELL, CELL), (255, 255, 255, 0))
        icon.putalpha(mask)
        atlas.paste(icon, ((index % COLUMNS) * CELL, (index // COLUMNS) * CELL))
    atlas.save(os.path.join(os.path.dirname(os.path.abspath(__file__)), "editor_icons.png"), optimize=True)


if __name__ == "__main__":
    main()
