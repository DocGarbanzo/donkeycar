"""
Read a graph that dot has laid out (dot -Tdot): the boxes and the arrows
with the points of their curves, and write changed curves back; and the
geometry of those curves.
"""
import re
from dataclasses import dataclass, field

import numpy as np

from donkeycar.assembly.loop_graph.source import NODE

QUOTED = r'"(?:[^"\\]|\\.)*"'
NAME = rf'({QUOTED}|[\w.]+)(?::\w+)?'
# the attributes in brackets; a ] in a quoted value does not end them
INSIDE = rf'(?:[^\]"]|{QUOTED})*'
ATTRIBUTES = rf'\[({INSIDE})\]'
EDGE = NAME + r'\s*->\s*' + NAME + r'\s*' + ATTRIBUTES
NODE_LINE = r'^\s*' + NAME + r'\s*' + ATTRIBUTES
SAMPLES = 24        # points on each cubic piece of a curve
NEAR = 3.0          # pt: closer than this counts as touching
POINTS_PER_INCH = 72


def flat(laid: str) -> str:
    """ The laid out graph without the line continuations of dot. """
    return laid.replace('\\\n', '')


def attribute(attrs: str, name: str) -> re.Match | None:
    """ An attribute and its value, quoted or a plain word. """
    return re.search(rf'\b{name}=("((?:[^"\\]|\\.)*)"|[^,\]\s]+)', attrs)


def matched_value(found: re.Match) -> str:
    """ The value of a found attribute, without its quotes. """
    return found.group(2) if found.group(2) is not None else found.group(1)


def value(attrs: str, name: str) -> str | None:
    """ The value of an attribute, or None. """
    found = attribute(attrs, name)
    return matched_value(found) if found else None


def point(text: str) -> np.ndarray:
    """ A point written as x,y. """
    return np.array(tuple(map(float, text.split(','))))


def invisible(attrs: str) -> bool:
    """ Whether the style of a box or an arrow makes it invisible. """
    return 'invis' in (value(attrs, 'style') or '').split(',')


def control_points(pos: str) -> list[np.ndarray]:
    """ The control points of a curve, without its arrowhead points. """
    return [point(t) for t in pos.split() if not t.startswith(('e,', 's,'))]


@dataclass
class Node:
    """ A box: its centre and half its width and height, in points. """
    x: float
    y: float
    half_width: float
    half_height: float

    def box(self) -> tuple[float, float, float, float]:
        return (self.x - self.half_width, self.y - self.half_height,
                self.x + self.half_width, self.y + self.half_height)


def nodes(text: str) -> dict[str, Node]:
    """ The visible boxes of a flat laid out graph, by name.  A box
    without its own height has the default of the graph. """
    found = {}
    for m in re.finditer(NODE_LINE, text, re.M):
        attrs = m.group(2)
        pos, width = value(attrs, 'pos'), value(attrs, 'width')
        if not (pos and width) or invisible(attrs) or ' ' in pos:
            continue
        x, y = point(pos)
        height = float(value(attrs, 'height') or NODE['height'])
        found[m.group(1).strip('"')] = Node(
            x, y, float(width) * POINTS_PER_INCH / 2,
            height * POINTS_PER_INCH / 2)
    return found


@dataclass
class Edge:
    """ A drawn arrow: its ends as laid out, its attributes and the
    control points of its curve.  start and tip are the arrowhead points
    dot writes as s,x,y and e,x,y. """
    tail: str
    head: str
    span: tuple[int, int]         # where its attributes are in the text
    attrs: str
    pos: str
    color: str
    back: bool                    # laid out from reader to writer
    ctrl: list = field(default_factory=list)
    start: list = field(default_factory=list)
    tip: list = field(default_factory=list)

    def ends(self) -> tuple[str, str]:
        """ The part that writes and the part that reads, as drawn. """
        return (self.head, self.tail) if self.back else \
            (self.tail, self.head)

    def leaves_at(self, start: bool) -> bool:
        """ Whether the drawn arrow leaves its box at the start of its
        curve, or at its end. """
        return start != self.back


def edges(text: str) -> list[Edge]:
    """ The visible arrows of a flat laid out graph, in text order. """
    found = []
    for m in re.finditer(EDGE, text):
        attrs = m.group(3)
        pos = value(attrs, 'pos')
        if invisible(attrs) or not pos:
            continue
        tokens = pos.split()
        found.append(Edge(
            m.group(1).strip('"'), m.group(2).strip('"'), m.span(3), attrs,
            pos, value(attrs, 'color') or '', value(attrs, 'dir') == 'back',
            control_points(pos), [t for t in tokens if t.startswith('s,')],
            [t for t in tokens if t.startswith('e,')]))
    return found


def pos_text(edge: Edge) -> str:
    """ The pos attribute of an edge from its points. """
    return ' '.join(edge.start + edge.tip +
                    ['%.2f,%.2f' % tuple(c) for c in edge.ctrl])


def with_edges(text: str, changed: list[Edge]) -> str:
    """ The flat laid out graph with the pos of each changed edge. """
    out, last = [], 0
    for edge in sorted(changed, key=lambda e: e.span[0]):
        attrs = edge.attrs.replace(f'pos="{edge.pos}"',
                                   f'pos="{pos_text(edge)}"')
        out.append(text[last:edge.span[0]] + attrs)
        last = edge.span[1]
    return ''.join(out) + text[last:]


def cubic(p0, p1, p2, p3, t):
    """ The point at parameter t of a cubic Bezier piece. """
    return ((1 - t) ** 3 * p0 + 3 * (1 - t) ** 2 * t * p1
            + 3 * (1 - t) * t ** 2 * p2 + t ** 3 * p3)


def pieces(ctrl) -> int:
    """ The number of cubic pieces of a curve. """
    return (len(ctrl) - 1) // 3


def piece(ctrl, seg: int):
    """ The four control points of one piece of a curve. """
    return ctrl[3 * seg:3 * seg + 4]


def curve_points(ctrl, count: int, endpoint: bool = True) -> list:
    """ For each piece of a curve, its points at count parameters evenly
    spaced from 0 to 1, with 1 or without. """
    t = np.linspace(0, 1, count, endpoint=endpoint)[:, None]
    ctrl = np.asarray(ctrl)
    return [cubic(*piece(ctrl, seg), t) for seg in range(pieces(ctrl))]


def sample(ctrl) -> np.ndarray:
    """ Points along a piecewise cubic Bezier curve. """
    out = curve_points(ctrl, SAMPLES)
    return np.vstack(out) if out else np.asarray(ctrl)


def run_length(points: np.ndarray) -> np.ndarray:
    """ The length of a line from its first point to each point. """
    seg = np.linalg.norm(np.diff(points, axis=0), axis=1)
    return np.concatenate([[0], np.cumsum(seg)])


def dense(points: np.ndarray, step: float = 1.0) -> np.ndarray:
    """ The line through points, with points about step pt apart. """
    run = run_length(points)
    at = np.arange(0, run[-1], step)
    return np.column_stack([np.interp(at, run, points[:, 0]),
                            np.interp(at, run, points[:, 1])])


def segment_hits(a: np.ndarray, b: np.ndarray) -> tuple:
    """ For each segment of line a and each of line b, where on each the
    two lines meet, as fractions of the segments; they cross where both
    lie between 0 and 1. """
    p, r = a[:-1], a[1:] - a[:-1]
    q, s = b[:-1], b[1:] - b[:-1]
    cross = r[:, None, 0] * s[None, :, 1] - r[:, None, 1] * s[None, :, 0]
    d = q[None] - p[:, None]
    with np.errstate(divide='ignore', invalid='ignore'):
        u = (d[..., 0] * s[None, :, 1] - d[..., 1] * s[None, :, 0]) / cross
        v = (d[..., 0] * r[:, None, 1] - d[..., 1] * r[:, None, 0]) / cross
    return u, v, (u > 0) & (u < 1) & (v > 0) & (v < 1)


def width(laid: str) -> float:
    """ The width of the laid out graph in points. """
    box = re.search(r'bb="([-\d.]+),([-\d.]+),([-\d.]+),([-\d.]+)"', laid)
    return float(box.group(3)) - float(box.group(1))
