"""
Place the labels of the memory arrows after dot laid out the graph.

A label sits to the left of its arrow, its right edge just before the
line, near the end of the arrow its 'labelend' names; beside a line that
runs sideways it sits above it.  Of the spots along the arrow it takes the
one that covers no box and no other label and the fewest lines, preferring
spots near that end.  So a label belongs to the arrow that starts just
right of its end.
"""
import re

import numpy as np

from donkeycar.assembly.loop_graph.laid import (
    ATTRIBUTES, attribute, curve_points, edges, flat, matched_value, nodes,
    point, value)
from donkeycar.assembly.loop_graph.source import EDGE, KEYS

FONT = float(EDGE['fontsize'])  # the font size of the arrow labels
CHAR = 0.56         # mean width of a character, per pt of font size
LINE = 1.2          # height of a label line, per pt of font size
GAP = 2.0           # pt between a label and its arrow
STEP = 2.0          # pt between the points along an arrow
PER_PIECE = 20      # points tried on each piece of an arrow
BLOCKED = 1000      # the cost of covering a box or another label
PER_POINT = 5       # the cost of each point of a line a label covers
SHIFTS = range(5, 400, 5)   # pt a label moves sideways as a last resort

Box = tuple[float, float, float, float]


def label_box(label: str, x: float, y: float, font: float = FONT) -> Box:
    """ The box a label centred at x, y covers.  dot keeps a line break as
    a backslash and n or as a real line break. """
    lines = re.split(r'\\n|\n', label)
    half_width = max(len(line) for line in lines) * CHAR * font / 2 + 1
    half_height = len(lines) * LINE * font / 2
    return (x - half_width, y - half_height, x + half_width, y + half_height)


def overlap(a: Box, b: Box) -> bool:
    return a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]


def covered(box: Box, points: list) -> int:
    """ How many of the points lie in the box. """
    return sum(box[0] - 1 <= x <= box[2] + 1 and box[1] - 1 <= y <= box[3] + 1
               for x, y in points)


def along(ctrl: list) -> list[tuple[float, float]]:
    """ Points along a piecewise cubic curve, about STEP pt apart. """
    pts = [tuple(p) for part in curve_points(ctrl, PER_PIECE, False)
           for p in part]
    out = pts[:1]
    for p in pts[1:]:
        if np.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) < STEP:
            continue
        out.append(p)
    return out


def curves(text: str) -> dict[int, list]:
    """ The points along every drawn arrow, by where its '[' is in the
    text. """
    return {edge.span[0] - 1: along(edge.ctrl) for edge in edges(text)}


def placed_by_dot(text: str) -> list[Box]:
    """ The boxes of the labels dot placed itself, like 'part argument'
    and the title. """
    found = []
    for m in re.finditer(ATTRIBUTES, text):
        attrs = m.group(0)
        label, lp = value(attrs, 'label'), value(attrs, 'lp')
        if not (label and lp):
            continue
        font = float(value(attrs, 'fontsize') or FONT)
        found.append(label_box(label, *point(lp), font))
    return found


class LabelPlacer:
    """ Places the labels one after the other, each clear of the boxes,
    of the labels placed before it or by dot and, if it can, of the
    lines. """
    def __init__(self, text: str) -> None:
        self.boxes = [n.box() for n in nodes(text).values()]
        self.labels: list[Box] = placed_by_dot(text)
        self.curves = curves(text)
        self.points = [(k, p) for k, pts in self.curves.items()
                       for p in pts]

    def place(self, m: re.Match) -> str:
        """ The attributes of an arrow with its keys as a placed label. """
        attrs = m.group(0)
        found = attribute(attrs, KEYS)
        pts = self.curves.get(m.start())
        if not (found and pts):
            return attrs
        keys = matched_value(found)
        if value(attrs, 'labelend') == 'head':
            pts = pts[::-1]
        others = [p for k, p in self.points if k != m.start()]
        _, box, x, y = self.best(keys, pts, others)
        self.labels.append(box)
        return attrs.replace(found.group(0),
                             f'label="{keys}", lp="{x:.2f},{y:.2f}"')

    def best(self, keys: str, pts: list, others: list) -> tuple:
        """ The cost, box and centre of the best spot for a label: near
        the end first, then along the whole arrow, then moved sideways
        until it covers no box and no label. """
        n = len(pts)
        # the first two fifths of the arrow, from its end
        near = [k for k in range(3, max(6, n * 2 // 5)) if k < n]
        found = self.search(keys, pts, others, near or [0])
        if found[0] >= BLOCKED:
            wider = self.search(keys, pts, others,
                                list(range(3, n - 3)) or list(range(n)))
            found = min(found, wider, key=lambda f: f[0])
        if found[0] >= BLOCKED:
            found = self.sideways(keys, found)
        return found

    def search(self, keys: str, pts: list, others: list,
               indices: list[int]) -> tuple:
        """ The cheapest spot beside the points at indices, the first of
        equal ones; each index further costs one more. """
        return min((self.rated(keys, pts, k, others, i)
                    for i, k in enumerate(indices)), key=lambda f: f[0])

    def rated(self, keys: str, pts: list, k: int, others: list,
              rank: int) -> tuple:
        """ The cost, box and centre of the spot beside point k. """
        x, y = self.spot(keys, pts, k)
        box = label_box(keys, x, y)
        cost = (BLOCKED * self.blocking(box)
                + PER_POINT * covered(box, others) + rank)
        return cost, box, x, y

    def blocking(self, box: Box) -> int:
        """ How many boxes and labels the box covers. """
        return sum(overlap(box, b) for b in self.boxes + self.labels)

    @staticmethod
    def spot(keys: str, pts: list, k: int) -> tuple[float, float]:
        """ The label centre beside point k of the arrow: left of a line
        that runs up or down, above a line that runs sideways. """
        x, y = pts[k]
        a, b = pts[max(k - 1, 0)], pts[min(k + 1, len(pts) - 1)]
        tx, ty = b[0] - a[0], b[1] - a[1]
        norm = max((tx * tx + ty * ty) ** 0.5, 1e-9)
        _, _, half_width, half_height = label_box(keys, 0, 0)
        if abs(tx) / norm > 0.8:
            return x, y + half_height + GAP
        return x - half_width - GAP, y

    def sideways(self, keys: str, found: tuple) -> tuple:
        """ A short arrow between boxes: the label moved left, then right,
        until it covers no box and no other label. """
        for shift in (s * d for s in SHIFTS for d in (-1, 1)):
            x = found[2] + shift
            box = label_box(keys, x, found[3])
            if not self.blocking(box):
                return (0, box, x, found[3])
        return found


def place_labels(laid: str) -> str:
    """ The laid out graph with a label for every arrow with keys. """
    text = flat(laid)
    placer = LabelPlacer(text)
    return re.sub(ATTRIBUTES, placer.place, text)
